#include "firmware_runner.hpp"

#include <cstdio>

#include "app/telemetry.hpp"
#include "config/app_config.hpp"
#include "config/board_config.hpp"

namespace mdf::zephyr_app {

namespace {

K_THREAD_STACK_DEFINE(g_control_stack, 4096);
K_THREAD_STACK_DEFINE(g_display_stack, 4096);

} // namespace

FirmwareRunner::FirmwareRunner(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                               drivers::IDisplay& display, hal::IWatchdog& watchdog,
                               hal::IStatusLed& led) noexcept
    : imu_(imu), doppler_(doppler), display_(display), watchdog_(watchdog), led_(led)
{
}

void FirmwareRunner::start() noexcept
{
    k_msgq_init(&display_q_, reinterpret_cast<char*>(display_q_buf_.data()),
                sizeof(DisplaySnapshot), 2U);
    display_alive_ms_.store(k_uptime_get_32(), std::memory_order_release);

    (void)watchdog_.start();

    k_thread_create(&display_thread_, g_display_stack, K_THREAD_STACK_SIZEOF(g_display_stack),
                    &FirmwareRunner::displayEntry, this, nullptr, nullptr, kDisplayPriority, 0,
                    K_NO_WAIT);
    k_thread_name_set(&display_thread_, "mdf_display");

    k_thread_create(&control_thread_, g_control_stack, K_THREAD_STACK_SIZEOF(g_control_stack),
                    &FirmwareRunner::controlEntry, this, nullptr, nullptr, kControlPriority, 0,
                    K_NO_WAIT);
    k_thread_name_set(&control_thread_, "mdf_control");
}

void FirmwareRunner::controlEntry(void* p1, void* p2, void* p3) noexcept
{
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<FirmwareRunner*>(p1)->controlLoop();
}

void FirmwareRunner::displayEntry(void* p1, void* p2, void* p3) noexcept
{
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<FirmwareRunner*>(p1)->displayLoop();
}

void FirmwareRunner::publishSnapshot(bool heartbeat) noexcept
{
    DisplaySnapshot snap{};
    snap.dyn = dynamics_.output();
    snap.speed = speed_tracker_.snapshot();
    snap.status.radar_ok = doppler_.isReady() && doppler_.isAlive() && snap.speed.valid;
    snap.status.imu_ok = imu_.isHealthy() && snap.dyn.valid;
    snap.status.heartbeat = heartbeat;

    if (k_msgq_put(&display_q_, &snap, K_NO_WAIT) != 0) {
        DisplaySnapshot stale{};
        (void)k_msgq_get(&display_q_, &stale, K_NO_WAIT);
        (void)k_msgq_put(&display_q_, &snap, K_NO_WAIT);
    }
}

void FirmwareRunner::controlLoop() noexcept
{
    int64_t next_ms = k_uptime_get();
    uint32_t t_ctrl = k_cycle_get_32();
    uint32_t tick = 0U;
    uint32_t last_health_ms = 0U;
    std::array<drivers::ImuRawSample, config::kImuBatchSize> raw_batch{};
    std::array<char, 96> telemetry_line{};

    for (;;) {
        next_ms += 1;
        const int64_t now64 = k_uptime_get();
        if (next_ms > now64) {
            k_sleep(K_MSEC(next_ms - now64));
        } else if (next_ms < now64 - 10) {
            next_ms = now64; // resynchronize after large overrun
        }

        const uint32_t now_ms = k_uptime_get_32();
        ++tick;

        // 1 kHz: drain IMU FIFO batch and poll UART ring if applicable.
        if (imu_.isHealthy()) {
            if (const auto n = imu_.readBatch(raw_batch); n.has_value()) {
                for (size_t i = 0U; i < *n; ++i) {
                    decimator_.push(raw_batch[i]);
                }
            }
        }
        doppler_.pollFast(now_ms);

        // 100 Hz: attitude and linear acceleration estimator.
        if ((tick % config::kControlDiv) == 0U) {
            const uint32_t t_now = k_cycle_get_32();
            if (imu_.isHealthy()) {
                if (const auto sample = decimator_.pop(); sample.has_value()) {
                    const float dt =
                        static_cast<float>(k_cyc_to_us_floor32(t_now - t_ctrl)) * 1e-6f;
                    const auto spd = speed_tracker_.snapshot();
                    dynamics_.update(*sample, spd.speed_kmh / 3.6f, spd.valid, dt);
                }
            }
            t_ctrl = t_now;
        }

        // 10 Hz: radar speed tracking, peak-hold update, display publication, CSV telemetry.
        if ((tick % config::kUpdateDiv) == 0U) {
            const auto doppler_sample = doppler_.takeSample(now_ms);
            const drivers::RadarMeasurement* meas_ptr =
                doppler_sample.has_sample ? &doppler_sample.measurement : nullptr;
            const float last_snr =
                doppler_sample.has_sample ? doppler_sample.measurement.snr_db : 0.0f;

            speed_tracker_.update(meas_ptr, now_ms, 0.1f);
            dynamics_.updatePeaks(0.1f);

            const bool heartbeat = ((tick / config::kUpdateDiv) & 1U) != 0U;
            publishSnapshot(heartbeat);

            (void)app::TelemetryFormatter::formatCsvLine(telemetry_line, now_ms,
                                                         speed_tracker_.snapshot(),
                                                         dynamics_.output(), last_snr);
            std::fputs(telemetry_line.data(), stdout);
        }

        // 1 Hz: heartbeat LED and IMU fault recovery.
        if ((now_ms - last_health_ms) >= config::kHealthPeriodMs) {
            last_health_ms = now_ms;
            led_.toggle();
            if (!imu_.isHealthy() || imu_.errorCount() > config::kImuMaxErrorsBeforeReinit) {
                imu_.markUnhealthy();
                if (imu_.init()) {
                    dynamics_.reset();
                    decimator_.reset();
                }
            }
        }

        // Watchdog fed only while both control and display threads stay alive.
        const uint32_t disp_ms = display_alive_ms_.load(std::memory_order_acquire);
        if (static_cast<int32_t>(now_ms - disp_ms) <
            static_cast<int32_t>(config::kDisplayAliveTimeoutMs)) {
            watchdog_.feed();
        }
    }
}

void FirmwareRunner::displayLoop() noexcept
{
    for (;;) {
        DisplaySnapshot msg{};
        if (k_msgq_get(&display_q_, &msg, K_SECONDS(2)) != 0) {
            continue;
        }

        app::DashboardRenderer::render(frame_buffer_, msg.status, msg.dyn, msg.speed);
        if (!display_.flush(frame_buffer_.bytes())) {
            (void)display_.init();
        }
        display_alive_ms_.store(k_uptime_get_32(), std::memory_order_release);
    }
}

} // namespace mdf::zephyr_app
