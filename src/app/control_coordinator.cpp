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
    imu_sample_seen_ = false;
    imu_clock_started_ = false;
    imu_window_start_ms_ = 0U;
    last_imu_sample_ms_ = 0U;
    update_started_ = false;
    last_update_ms_ = 0U;
    heartbeat_toggle_ = 0U;
}

bool ControlCoordinator::isImuDataFresh(uint32_t now_ms) const noexcept
{
    if (!imu_sample_seen_) {
        if (!imu_clock_started_) {
            return true;
        }
        return static_cast<int32_t>(now_ms - imu_window_start_ms_) <=
               static_cast<int32_t>(cfg_.imu_stale_ms);
    }
    return static_cast<int32_t>(now_ms - last_imu_sample_ms_) <=
           static_cast<int32_t>(cfg_.imu_stale_ms);
}

void ControlCoordinator::drainImuAndPollDoppler(uint32_t now_ms) noexcept
{
    if (!imu_clock_started_) {
        imu_clock_started_ = true;
        imu_window_start_ms_ = now_ms;
    }
    if (imu_.isHealthy()) {
        const auto batch_span =
            std::span<core::ImuRawSample>(raw_batch_.data(), cfg_.imu_batch_size);
        if (const auto n = imu_.readBatch(batch_span); n.has_value()) {
            if (*n > 0U) {
                imu_sample_seen_ = true;
                last_imu_sample_ms_ = now_ms;
            }
            for (size_t i = 0U; i < *n; ++i) {
                decimator_.push(raw_batch_[i]);
            }
        }
    }
    doppler_.pollFast(now_ms);
}

void ControlCoordinator::stepAttitudeEstimator(uint32_t now_ms) noexcept
{
    if (!imu_.isHealthy() || !isImuDataFresh(now_ms)) {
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

    const auto health = supervisor_.evaluateSensorHealth(isImuDataFresh(now_ms));
    speed_tracker_.update(meas_ptr, health.radar_alive, now_ms, dt_s);
    dynamics_.updatePeaks(dt_s);
    ++heartbeat_toggle_;

    DisplaySnapshot snap{};
    snap.dyn = dynamics_.output();
    snap.speed = speed_tracker_.snapshot();
    snap.status.radar_ok = health.radar_alive && snap.speed.valid;
    snap.status.imu_ok = health.imu_ok;
    snap.status.attitude_ok = health.imu_ok && snap.dyn.valid;
    snap.status.heartbeat = (heartbeat_toggle_ & 1U) != 0U;
    snap.timestamp_ms = now_ms;
    snap.last_snr_db = last_snr;
    snap.fault_count = supervisor_.totalFaultEvents();
    publisher_.publish(snap);
}

void ControlCoordinator::stepTick(uint32_t now_ms, uint32_t step_us, uint32_t display_alive_ms,
                                  uint32_t display_fault_count) noexcept
{
    supervisor_.setDisplayFaults(display_fault_count);

    const uint32_t capped = std::min(step_us, kMaxStepAccumUs);
    ctrl_accum_us_ = std::min(ctrl_accum_us_ + capped, kMaxStepAccumUs);

    drainImuAndPollDoppler(now_ms);

    if (++sub_tick_ >= cfg_.control_div) {
        sub_tick_ = 0U;
        stepAttitudeEstimator(now_ms);
    }

    stepTelemetryAndSpeed(now_ms);

    const bool display_alive = static_cast<int32_t>(now_ms - display_alive_ms) <
                               static_cast<int32_t>(cfg_.display_alive_timeout_ms);
    if (display_alive) {
        watchdog_.feed();
    }

    const auto sup = supervisor_.tick(now_ms);
    if (sup.imu_reinitialized) {
        decimator_.configure(cfg_.imu_axis_map, imu_.scale());
        dynamics_.reset();
        ctrl_started_ = false;
        ctrl_accum_us_ = 0U;
        imu_sample_seen_ = false;
        imu_clock_started_ = true;
        imu_window_start_ms_ = now_ms;
        last_imu_sample_ms_ = now_ms;
    }
    if (sup.radar_reinitialized) {
        speed_tracker_.reset();
    }

    if (display_alive && (sup.imu_reinitialized || sup.radar_reinitialized)) {
        watchdog_.feed();
    }
}

} // namespace mdf::app
