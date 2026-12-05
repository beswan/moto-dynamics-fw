#include "app/control_coordinator.hpp"

#include <algorithm>

namespace mdf::app {

namespace {

inline constexpr uint32_t kMaxStepAccumUs = 500000U;

} // namespace

ControlCoordinator::ControlCoordinator(drivers::IImuSensor& imu, drivers::IDopplerSensor& doppler,
                                       hal::IWatchdog& watchdog, hal::IStatusLed& led,
                                       ISnapshotPublisher& publisher,
                                       const ControlConfig& cfg) noexcept
    : imu_(imu),
      doppler_(doppler),
      watchdog_(watchdog),
      led_(led),
      publisher_(publisher),
      cfg_(cfg),
      decimator_(cfg.imu_axis_map, imu.scale()),
      dynamics_(cfg.dynamics_cfg),
      speed_tracker_(cfg.speed_cfg)
{
    if (cfg_.control_div == 0U) {
        cfg_.control_div = 10U;
    }
    if (cfg_.update_period_ms == 0U) {
        cfg_.update_period_ms = 100U;
    }
    if (cfg_.health_period_ms == 0U) {
        cfg_.health_period_ms = 1000U;
    }
}

void ControlCoordinator::reset() noexcept
{
    decimator_.configure(cfg_.imu_axis_map, imu_.scale());
    dynamics_.reset();
    speed_tracker_.reset();
    tick_ = 0U;
    ctrl_accum_us_ = 0U;
    ctrl_started_ = false;
    update_started_ = false;
    last_update_ms_ = 0U;
    health_started_ = false;
    last_health_ms_ = 0U;
    radar_fault_pending_ = false;
    radar_fault_since_ms_ = 0U;
    heartbeat_toggle_ = 0U;
}

void ControlCoordinator::drainImuAndPollDoppler(uint32_t now_ms) noexcept
{
    if (imu_.isHealthy()) {
        if (const auto n = imu_.readBatch(raw_batch_); n.has_value()) {
            for (size_t i = 0U; i < *n; ++i) {
                decimator_.push(raw_batch_[i]);
            }
        }
    }
    doppler_.pollFast(now_ms);
}

void ControlCoordinator::stepAttitudeEstimator() noexcept
{
    if (!imu_.isHealthy()) {
        return;
    }
    if (const auto sample = decimator_.pop(); sample.has_value()) {
        const float nominal_dt = 1.0f / cfg_.dynamics_cfg.control_hz;
        const float dt_s =
            ctrl_started_ ? (static_cast<float>(ctrl_accum_us_) * 1e-6f) : nominal_dt;
        ctrl_started_ = true;
        ctrl_accum_us_ = 0U;
        const auto spd = speed_tracker_.snapshot();
        dynamics_.update(*sample, spd.speed_kmh / 3.6f, spd.valid, dt_s);
    }
}

void ControlCoordinator::stepTelemetryAndSpeed(uint32_t now_ms) noexcept
{
    if (!update_started_) {
        update_started_ = true;
        last_update_ms_ = now_ms;
        return;
    }

    const int32_t elapsed_ms = static_cast<int32_t>(now_ms - last_update_ms_);
    if (elapsed_ms < static_cast<int32_t>(cfg_.update_period_ms)) {
        return;
    }

    const float dt_s = static_cast<float>(elapsed_ms) * 1e-3f;
    last_update_ms_ = now_ms;

    const auto doppler_sample = doppler_.takeSample(now_ms);
    const core::RadarMeasurement* meas_ptr =
        doppler_sample.has_sample ? &doppler_sample.measurement : nullptr;
    const float last_snr =
        (doppler_sample.has_sample && doppler_sample.measurement.valid)
            ? doppler_sample.measurement.snr_db
            : 0.0f;

    speed_tracker_.update(meas_ptr, now_ms, dt_s);
    dynamics_.updatePeaks(dt_s);
    ++heartbeat_toggle_;

    DisplaySnapshot snap{};
    snap.dyn = dynamics_.output();
    snap.speed = speed_tracker_.snapshot();
    snap.status.radar_ok = doppler_.isReady() && doppler_.isAlive() && snap.speed.valid;
    snap.status.imu_ok = imu_.isHealthy();
    snap.status.attitude_ok = snap.dyn.valid;
    snap.status.heartbeat = (heartbeat_toggle_ & 1U) != 0U;
    snap.timestamp_ms = now_ms;
    snap.last_snr_db = last_snr;
    publisher_.publish(snap);
}

void ControlCoordinator::stepHealthSupervision(uint32_t now_ms) noexcept
{
    if (!health_started_) {
        health_started_ = true;
        last_health_ms_ = now_ms;
        return;
    }

    if (static_cast<int32_t>(now_ms - last_health_ms_) <
        static_cast<int32_t>(cfg_.health_period_ms)) {
        return;
    }
    last_health_ms_ = now_ms;

    led_.toggle();

    if (!imu_.isHealthy() || imu_.errorCount() > cfg_.imu_max_errors) {
        if (imu_.init()) {
            decimator_.configure(cfg_.imu_axis_map, imu_.scale());
            dynamics_.reset();
            ctrl_started_ = false;
            ctrl_accum_us_ = 0U;
        }
    }

    if (!doppler_.isReady()) {
        if (!radar_fault_pending_) {
            radar_fault_pending_ = true;
            radar_fault_since_ms_ = now_ms;
        } else if (static_cast<int32_t>(now_ms - radar_fault_since_ms_) >=
                   static_cast<int32_t>(cfg_.radar_fault_ms)) {
            if (doppler_.init()) {
                radar_fault_pending_ = false;
                speed_tracker_.reset();
            } else {
                radar_fault_since_ms_ = now_ms;
            }
        }
    } else {
        radar_fault_pending_ = false;
    }
}

void ControlCoordinator::stepTick(uint32_t now_ms, uint32_t step_us,
                                  uint32_t display_alive_ms) noexcept
{
    ++tick_;
    const uint32_t capped = std::min(step_us, kMaxStepAccumUs);
    ctrl_accum_us_ = std::min(ctrl_accum_us_ + capped, kMaxStepAccumUs);

    drainImuAndPollDoppler(now_ms);

    if ((tick_ % cfg_.control_div) == 0U) {
        stepAttitudeEstimator();
    }

    stepTelemetryAndSpeed(now_ms);
    stepHealthSupervision(now_ms);

    if (static_cast<int32_t>(now_ms - display_alive_ms) <
        static_cast<int32_t>(cfg_.display_alive_timeout_ms)) {
        watchdog_.feed();
    }
}

} // namespace mdf::app
