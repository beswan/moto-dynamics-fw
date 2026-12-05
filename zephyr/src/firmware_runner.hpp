/*
 * firmware_runner.hpp - thin Zephyr RTOS thread & queue shell driving app::ControlCoordinator.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include <zephyr/kernel.h>

#include "app/control_coordinator.hpp"
#include "app/fault_supervisor.hpp"
#include "app/render.hpp"
#include "drivers/sensor_interfaces.hpp"
#include "hal/interfaces.hpp"
#include "zephyr_msg_queue.hpp"

namespace mdf::zephyr_app {

/// Dedicated fan-out adapter decoupling display rendering from low-priority CSV console telemetry.
class FanoutSnapshotPublisher final : public app::ISnapshotPublisher {
public:
    FanoutSnapshotPublisher() noexcept = default;

    void init() noexcept
    {
        display_queue_.init();
        telemetry_queue_.init();
    }
    void publish(const app::DisplaySnapshot& snap) noexcept override
    {
        display_queue_.pushOverwriteOldest(snap);
        telemetry_queue_.pushOverwriteOldest(snap);
    }
    [[nodiscard]] bool popDisplay(app::DisplaySnapshot& out, k_timeout_t timeout) noexcept
    {
        return display_queue_.pop(out, timeout);
    }
    [[nodiscard]] bool popTelemetry(app::DisplaySnapshot& out, k_timeout_t timeout) noexcept
    {
        return telemetry_queue_.pop(out, timeout);
    }

private:
    zephyr_rtos::ZephyrMsgQueue<app::DisplaySnapshot, 3U> display_queue_{};
    zephyr_rtos::ZephyrMsgQueue<app::DisplaySnapshot, 3U> telemetry_queue_{};
};

class FirmwareRunner {
public:
    static constexpr int kControlPriority = 3;
    static constexpr int kDisplayPriority = 4;
    static constexpr int kTelemetryPriority = 6;

    FirmwareRunner(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                   drivers::IDisplay& display, hal::IWatchdog& watchdog,
                   hal::IStatusLed& led, const app::ControlConfig& cfg) noexcept;

    FirmwareRunner(const FirmwareRunner&) = delete;
    FirmwareRunner& operator=(const FirmwareRunner&) = delete;
    FirmwareRunner(FirmwareRunner&&) = delete;
    FirmwareRunner& operator=(FirmwareRunner&&) = delete;

    void start() noexcept;

private:
    static void controlEntry(void* p1, void* p2, void* p3) noexcept;
    static void displayEntry(void* p1, void* p2, void* p3) noexcept;
    static void telemetryEntry(void* p1, void* p2, void* p3) noexcept;

    void controlLoop() noexcept;
    void displayLoop() noexcept;
    void telemetryLoop() noexcept;

    app::DisplaySupervisor display_supervisor_;
    FanoutSnapshotPublisher publisher_{};
    app::ControlCoordinator coordinator_;
    app::FrameBuffer frame_buffer_{};

    struct k_thread control_thread_{};
    struct k_thread display_thread_{};
    struct k_thread telemetry_thread_{};
    std::atomic<uint32_t> display_alive_ms_{0U};
    bool started_{false};
};

} // namespace mdf::zephyr_app
