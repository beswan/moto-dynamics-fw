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
      publisher_(publisher),
      cfg_(cfg),
      decimator_(cfg.imu_axis_map, imu.scale()),
      dynamics_(cfg.dynamics_cfg),
      speed_tracker_(cfg.speed_cfg),
      supervisor_(imu, doppler, led, cfg.supervision_cfg)
{
    if (cfg_.control_div == 0U) {
        cfg_.control_div = 10U;
    }
    if (cfg_.update_period_ms == 0U) {
        cfg_.update_period_ms = 100U;
    }
    if (cfg_.imu_batch_size == 0U || cfg_.imu_batch_size > kMaxImuBatchCapacity) {
        cfg_.imu_batch_size = 8U;
    }
}

void ControlCoordinator::reset() noexcept
{
    decimator_.configure(cfg_.imu_axis_map, imu_.scale());
    dynamics_.reset();
    speed_tracker_.reset();
    supervisor_.reset();
    sub_tick_ = 0U;
    ctrl_accum_us_ = 0U;
    ctrl_started_ = false;
    update_started_ = false;
    last_update_ms_ = 0U;
    heartbeat_toggle_ = 0U;
}

void ControlCoordinator::drainImuAndPollDoppler(uint32_t now_ms) noexcept
{
    if (imu_.isHealthy()) {
        const auto batch_span =
            std::span<core::ImuRawSample>(raw_batch_.data(), cfg_.imu_batch_size);
        if (const auto n = imu_.readBatch(batch_span); n.has_value()) {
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
        dynamics_.markInvalid();
        ctrl_started_ = false;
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

    const bool sensor_alive = doppler_.isReady() && doppler_.isAlive();
    speed_tracker_.update(meas_ptr, sensor_alive, now_ms, dt_s);
    dynamics_.updatePeaks(dt_s);
    ++heartbeat_toggle_;

    DisplaySnapshot snap{};
    snap.dyn = dynamics_.output();
    snap.speed = speed_tracker_.snapshot();
    snap.status.radar_ok = sensor_alive && snap.speed.valid;
    snap.status.imu_ok = imu_.isHealthy();
    snap.status.attitude_ok = imu_.isHealthy() && snap.dyn.valid;
    snap.status.heartbeat = (heartbeat_toggle_ & 1U) != 0U;
    snap.timestamp_ms = now_ms;
    snap.last_snr_db = last_snr;
    snap.fault_count = supervisor_.totalFaultEvents();
    publisher_.publish(snap);
}

void ControlCoordinator::stepTick(uint32_t now_ms, uint32_t step_us,
                                  uint32_t display_alive_ms) noexcept
{
    const uint32_t capped = std::min(step_us, kMaxStepAccumUs);
    ctrl_accum_us_ = std::min(ctrl_accum_us_ + capped, kMaxStepAccumUs);

    drainImuAndPollDoppler(now_ms);

    if (++sub_tick_ >= cfg_.control_div) {
        sub_tick_ = 0U;
        stepAttitudeEstimator();
    }

    stepTelemetryAndSpeed(now_ms);

    const auto sup = supervisor_.tick(now_ms);
    if (sup.imu_reinitialized) {
        decimator_.configure(cfg_.imu_axis_map, imu_.scale());
        dynamics_.reset();
        ctrl_started_ = false;
        ctrl_accum_us_ = 0U;
    }
    if (sup.radar_reinitialized) {
        speed_tracker_.reset();
    }

    if (static_cast<int32_t>(now_ms - display_alive_ms) <
        static_cast<int32_t>(cfg_.display_alive_timeout_ms)) {
        watchdog_.feed();
    }
}

} // namespace mdf::app
