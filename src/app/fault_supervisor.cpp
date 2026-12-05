#include "app/fault_supervisor.hpp"

namespace mdf::app {

FaultSupervisor::FaultSupervisor(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                                 hal::IStatusLed& led, const SupervisionConfig& cfg) noexcept
    : imu_(imu), doppler_(doppler), led_(led), cfg_(cfg)
{
    if (cfg_.health_period_ms == 0U) {
        cfg_.health_period_ms = 1000U;
    }
    reset();
}

void FaultSupervisor::reset() noexcept
{
    started_ = false;
    last_health_ms_ = 0U;
    prev_imu_errors_ = imu_.errorCount();
    radar_fault_pending_ = false;
    radar_fault_since_ms_ = 0U;
}

uint32_t FaultSupervisor::totalFaultEvents() const noexcept
{
    return imu_.errorCount() + imu_.overrunCount() + doppler_.faultCount() + reinit_count_;
}

SupervisionResult FaultSupervisor::tick(uint32_t now_ms) noexcept
{
    SupervisionResult res{};
    res.total_fault_events = totalFaultEvents();

    if (!started_) {
        started_ = true;
        last_health_ms_ = now_ms;
        prev_imu_errors_ = imu_.errorCount();
        return res;
    }

    if (static_cast<int32_t>(now_ms - last_health_ms_) <
        static_cast<int32_t>(cfg_.health_period_ms)) {
        return res;
    }
    last_health_ms_ = now_ms;

    led_.toggle();

    const uint32_t cur_imu_errors = imu_.errorCount();
    const uint32_t delta_imu_errors = cur_imu_errors - prev_imu_errors_;
    prev_imu_errors_ = cur_imu_errors;

    // Runs synchronously on control thread to preserve single-thread I2C bus ownership;
    // step_us accumulation absorbs any recovery latency cleanly.
    if (!imu_.isHealthy() || delta_imu_errors > cfg_.imu_max_errors_per_period) {
        if (imu_.init()) {
            res.imu_reinitialized = true;
            prev_imu_errors_ = 0U;
            ++reinit_count_;
        }
    }

    if (!doppler_.isReady()) {
        if (!radar_fault_pending_) {
            radar_fault_pending_ = true;
            radar_fault_since_ms_ = now_ms;
        } else if (static_cast<int32_t>(now_ms - radar_fault_since_ms_) >=
                   static_cast<int32_t>(cfg_.radar_fault_ms)) {
            if (doppler_.init()) {
                res.radar_reinitialized = true;
                radar_fault_pending_ = false;
                ++reinit_count_;
            } else {
                radar_fault_since_ms_ = now_ms;
            }
        }
    } else {
        radar_fault_pending_ = false;
    }

    res.total_fault_events = totalFaultEvents();
    return res;
}

} // namespace mdf::app
