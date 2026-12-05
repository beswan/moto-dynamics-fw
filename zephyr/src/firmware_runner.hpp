/*
 * firmware_runner.hpp - orchestrates control (1 kHz / 100 Hz / 10 Hz) and display threads.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include <zephyr/kernel.h>

#include "app/dynamics.hpp"
#include "app/imu_decimator.hpp"
#include "app/render.hpp"
#include "app/speed_tracker.hpp"
#include "drivers/sensor_interfaces.hpp"
#include "hal/interfaces.hpp"

namespace mdf::zephyr_app {

struct DisplaySnapshot {
    app::DynamicsOutput dyn{};
    app::SpeedSnapshot speed{};
    app::RenderStatus status{};
};

class FirmwareRunner {
public:
    static constexpr int kControlPriority = 3;
    static constexpr int kDisplayPriority = 4;

    FirmwareRunner(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                   drivers::IDisplay& display, hal::IWatchdog& watchdog,
                   hal::IStatusLed& led) noexcept;

    FirmwareRunner(const FirmwareRunner&) = delete;
    FirmwareRunner& operator=(const FirmwareRunner&) = delete;
    FirmwareRunner(FirmwareRunner&&) = delete;
    FirmwareRunner& operator=(FirmwareRunner&&) = delete;

    void start() noexcept;

private:
    static void controlEntry(void* p1, void* p2, void* p3) noexcept;
    static void displayEntry(void* p1, void* p2, void* p3) noexcept;

    void controlLoop() noexcept;
    void displayLoop() noexcept;
    void publishSnapshot(bool heartbeat) noexcept;

    drivers::IImuSensor& imu_;
    drivers::IDopplerSensor& doppler_;
    drivers::IDisplay& display_;
    hal::IWatchdog& watchdog_;
    hal::IStatusLed& led_;

    app::ImuDecimator decimator_{};
    app::DynamicsEstimator dynamics_{};
    app::SpeedTracker speed_tracker_{};
    app::FrameBuffer frame_buffer_{};

    alignas(alignof(DisplaySnapshot))
        std::array<uint8_t, sizeof(DisplaySnapshot) * 2U> display_q_buf_{};
    struct k_msgq display_q_{};
    struct k_thread control_thread_{};
    struct k_thread display_thread_{};
    std::atomic<uint32_t> display_alive_ms_{0U};
};

} // namespace mdf::zephyr_app
