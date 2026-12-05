/*
 * fault_supervisor.hpp - 1 Hz sensor health monitoring, recovery policy, and fault aggregation.
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <span>

#include "drivers/sensor_interfaces.hpp"
#include "hal/interfaces.hpp"

namespace mdf::app {

struct SupervisionConfig {
    uint32_t health_period_ms{1000U};
    uint32_t imu_max_errors_per_period{20U};
    uint32_t imu_max_stale_periods{2U};
    uint32_t radar_fault_ms{1500U};
    uint32_t max_radar_reinit_attempts{3U}; ///< 0 = unlimited recovery attempts
};

struct SupervisionResult {
    bool imu_reinitialized{false};
    bool radar_reinitialized{false};
};

struct SensorHealthSnapshot {
    bool imu_ok{false};
    bool radar_ready{false};
    bool radar_healthy{false};
    bool radar_alive{false};
};

class FaultSupervisor {
public:
    FaultSupervisor(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                    hal::IStatusLed& led, const SupervisionConfig& cfg = {}) noexcept;

    FaultSupervisor(const FaultSupervisor&) = delete;
    FaultSupervisor& operator=(const FaultSupervisor&) = delete;
    FaultSupervisor(FaultSupervisor&&) = delete;
    FaultSupervisor& operator=(FaultSupervisor&&) = delete;

    void reset() noexcept;
    void setDisplayFaults(uint32_t display_faults) noexcept { external_display_faults_ = display_faults; }
    [[nodiscard]] SupervisionResult tick(uint32_t now_ms) noexcept;
    [[nodiscard]] SensorHealthSnapshot evaluateSensorHealth(bool imu_data_fresh) const noexcept;
    [[nodiscard]] uint32_t totalFaultEvents() const noexcept;

private:
    drivers::IImuSensor& imu_;
    drivers::IDopplerSensor& doppler_;
    hal::IStatusLed& led_;
    SupervisionConfig cfg_{};

    bool started_{false};
    uint32_t last_health_ms_{0U};
    uint32_t prev_imu_errors_{0U};
    uint32_t prev_imu_samples_{0U};
    uint32_t imu_stale_ticks_{0U};
    bool radar_fault_pending_{false};
    uint32_t radar_fault_since_ms_{0U};
    uint32_t radar_reinit_streak_{0U};
    uint32_t reinit_count_{0U};
    uint32_t external_display_faults_{0U};
};

/// Owns OLED flush error handling, exponential-free reinit backoff, and atomic fault accounting.
class DisplaySupervisor {
public:
    explicit DisplaySupervisor(drivers::IDisplay& display, uint32_t backoff_ms = 1000U) noexcept;

    DisplaySupervisor(const DisplaySupervisor&) = delete;
    DisplaySupervisor& operator=(const DisplaySupervisor&) = delete;
    DisplaySupervisor(DisplaySupervisor&&) = delete;
    DisplaySupervisor& operator=(DisplaySupervisor&&) = delete;

    void reset() noexcept;
    [[nodiscard]] bool flushOrRecover(
        std::span<const uint8_t, core::kDisplayFrameBytes> fb, uint32_t now_ms) noexcept;
    [[nodiscard]] uint32_t faultCount() const noexcept;

private:
    drivers::IDisplay& display_;
    uint32_t backoff_ms_{1000U};
    bool reinit_attempted_{false};
    uint32_t last_reinit_ms_{0U};
    std::atomic<uint32_t> reinit_count_{0U};
};

} // namespace mdf::app
