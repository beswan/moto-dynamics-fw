#include "firmware_runner.hpp"

#include <array>
#include <cstdio>

#include "app/telemetry.hpp"
#include "config/app_config.hpp"

namespace mdf::zephyr_app {

namespace {

K_THREAD_STACK_DEFINE(g_control_stack, 4096);
K_THREAD_STACK_DEFINE(g_display_stack, 4096);

} // namespace

FirmwareRunner::FirmwareRunner(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                               drivers::IDisplay& display, hal::IWatchdog& watchdog,
                               hal::IStatusLed& led, const app::ControlConfig& cfg) noexcept
    : display_(display), coordinator_(imu, doppler, watchdog, led, *this, cfg)
{
}

void FirmwareRunner::publish(const app::DisplaySnapshot& snap) noexcept
{
    display_q_.pushOverwriteOldest(snap);
}

void FirmwareRunner::start() noexcept
{
    if (started_) {
        return;
    }
    started_ = true;

    display_q_.init();
    display_alive_ms_.store(k_uptime_get_32(), std::memory_order_release);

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

void FirmwareRunner::controlLoop() noexcept
{
    int64_t next_ms = k_uptime_get();
    uint32_t prev_cyc = k_cycle_get_32();

    for (;;) {
        next_ms += 1;
        const int64_t now64 = k_uptime_get();
        if (next_ms > now64) {
            k_sleep(K_MSEC(next_ms - now64));
        } else if (next_ms < now64 - 10) {
            next_ms = now64;
        }

        const uint32_t now_cyc = k_cycle_get_32();
        const uint32_t step_us = k_cyc_to_us_floor32(now_cyc - prev_cyc);
        prev_cyc = now_cyc;

        coordinator_.stepTick(k_uptime_get_32(), step_us,
                              display_alive_ms_.load(std::memory_order_acquire));
    }
}

void FirmwareRunner::displayLoop() noexcept
{
    std::array<char, 96> telemetry_line{};
    bool reinit_attempted = false;
    uint32_t last_reinit_ms = 0U;

    for (;;) {
        app::DisplaySnapshot msg{};
        if (!display_q_.pop(msg, K_SECONDS(2))) {
            continue;
        }

        app::DashboardRenderer::render(frame_buffer_, msg.status, msg.dyn, msg.speed);
        if (!display_.flush(frame_buffer_.bytes())) {
            const uint32_t now_ms = k_uptime_get_32();
            if (!reinit_attempted ||
                static_cast<int32_t>(now_ms - last_reinit_ms) >=
                    static_cast<int32_t>(config::kDisplayReinitBackoffMs)) {
                reinit_attempted = true;
                last_reinit_ms = now_ms;
                (void)display_.init();
            }
        } else {
            reinit_attempted = false;
        }

        // Emit 10 Hz CSV telemetry on the display thread so console UART never stalls control.
        if (app::TelemetryFormatter::formatCsvLine(telemetry_line, msg.timestamp_ms, msg.speed,
                                                   msg.dyn, msg.last_snr_db)) {
            std::fputs(telemetry_line.data(), stdout);
        }

        display_alive_ms_.store(k_uptime_get_32(), std::memory_order_release);
    }
}

} // namespace mdf::zephyr_app
