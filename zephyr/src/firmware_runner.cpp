#include "firmware_runner.hpp"

#include <array>
#include <cstdio>

#include "app/telemetry.hpp"
#include "config/app_config.hpp"

namespace mdf::zephyr_app {

namespace {

constexpr uint32_t kLoopPeriodMs = 1000U / config::kLoopHz;
static_assert(kLoopPeriodMs >= 1U && (1000U % config::kLoopHz) == 0U,
              "Loop frequency must divide 1000 ms evenly");

K_THREAD_STACK_DEFINE(g_control_stack, 3072);
K_THREAD_STACK_DEFINE(g_display_stack, 3072);
K_THREAD_STACK_DEFINE(g_telemetry_stack, 2048);

} // namespace

FirmwareRunner::FirmwareRunner(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                               drivers::IDisplay& display, hal::IWatchdog& watchdog,
                               hal::IStatusLed& led, const app::ControlConfig& cfg) noexcept
    : display_supervisor_(display, config::kDisplayReinitBackoffMs),
      coordinator_(imu, doppler, watchdog, led, publisher_, cfg)
{
}

void FirmwareRunner::start() noexcept
{
    if (started_) {
        return;
    }
    started_ = true;

    publisher_.init();
    display_supervisor_.reset();
    display_alive_ms_.store(k_uptime_get_32(), std::memory_order_release);

    k_thread_create(&telemetry_thread_, g_telemetry_stack,
                    K_THREAD_STACK_SIZEOF(g_telemetry_stack), &FirmwareRunner::telemetryEntry,
                    this, nullptr, nullptr, kTelemetryPriority, 0, K_NO_WAIT);
    k_thread_name_set(&telemetry_thread_, "mdf_telemetry");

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

void FirmwareRunner::telemetryEntry(void* p1, void* p2, void* p3) noexcept
{
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);
    static_cast<FirmwareRunner*>(p1)->telemetryLoop();
}

void FirmwareRunner::controlLoop() noexcept
{
    int64_t next_ms = k_uptime_get();
    uint32_t prev_cyc = k_cycle_get_32();

    for (;;) {
        next_ms += static_cast<int64_t>(kLoopPeriodMs);
        const int64_t now64 = k_uptime_get();
        if (next_ms > now64) {
            k_sleep(K_MSEC(next_ms - now64));
        } else {
            // Skip missed deadline cleanly rather than burst free-running after a stall.
            next_ms = now64;
        }

        const uint32_t now_cyc = k_cycle_get_32();
        const uint32_t step_us = k_cyc_to_us_floor32(now_cyc - prev_cyc);
        prev_cyc = now_cyc;

        coordinator_.stepTick(k_uptime_get_32(), step_us,
                              display_alive_ms_.load(std::memory_order_acquire),
                              display_supervisor_.faultCount());
    }
}

void FirmwareRunner::displayLoop() noexcept
{
    for (;;) {
        app::DisplaySnapshot msg{};
        if (!publisher_.popDisplay(msg, K_SECONDS(2))) {
            continue;
        }

        app::DashboardRenderer::render(frame_buffer_, msg.status, msg.dyn, msg.speed);
        (void)display_supervisor_.flushOrRecover(frame_buffer_.bytes(), k_uptime_get_32());
        display_alive_ms_.store(k_uptime_get_32(), std::memory_order_release);
    }
}

void FirmwareRunner::telemetryLoop() noexcept
{
    std::array<char, 96> telemetry_line{};
    for (;;) {
        app::DisplaySnapshot msg{};
        if (!publisher_.popTelemetry(msg, K_SECONDS(2))) {
            continue;
        }

        if (app::TelemetryFormatter::formatCsvLine(telemetry_line, msg.timestamp_ms, msg.speed,
                                                   msg.dyn, msg.last_snr_db)) {
            std::fputs(telemetry_line.data(), stdout);
        }
    }
}

} // namespace mdf::zephyr_app
