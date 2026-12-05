/*
 * fault_supervisor.hpp - 1 Hz sensor health monitoring, recovery policy, and fault aggregation.
 */
#pragma once

#include <cstdint>

#include "drivers/sensor_interfaces.hpp"
#include "hal/interfaces.hpp"

namespace mdf::app {

struct SupervisionConfig {
    uint32_t health_period_ms{1000U};
    uint32_t imu_max_errors_per_period{20U};
    uint32_t radar_fault_ms{1500U};
};

struct SupervisionResult {
    bool imu_reinitialized{false};
    bool radar_reinitialized{false};
    uint32_t total_fault_events{0U};
};

class FaultSupervisor {
public:
    FaultSupervisor(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                    hal::IStatusLed& led, const SupervisionConfig& cfg = {}) noexcept;

    void reset() noexcept;
    [[nodiscard]] SupervisionResult tick(uint32_t now_ms) noexcept;
    [[nodiscard]] uint32_t totalFaultEvents() const noexcept;

private:
    drivers::IImuSensor& imu_;
    drivers::IDopplerSensor& doppler_;
    hal::IStatusLed& led_;
    SupervisionConfig cfg_{};

    bool started_{false};
    uint32_t last_health_ms_{0U};
    uint32_t prev_imu_errors_{0U};
    bool radar_fault_pending_{false};
    uint32_t radar_fault_since_ms_{0U};
    uint32_t reinit_count_{0U};
};

} // namespace mdf::app
