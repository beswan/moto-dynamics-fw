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
    prev_imu_samples_ = imu_.sampleCount();
    imu_stale_ticks_ = 0U;
    radar_fault_pending_ = false;
    radar_fault_since_ms_ = 0U;
    radar_reinit_streak_ = 0U;
    reinit_count_ = 0U;
    external_display_faults_ = 0U;
}

uint32_t FaultSupervisor::totalFaultEvents() const noexcept
{
    return imu_.errorCount() + imu_.overrunCount() + doppler_.faultCount() + reinit_count_ +
           external_display_faults_;
}

SensorHealthSnapshot FaultSupervisor::evaluateSensorHealth(bool imu_data_fresh) const noexcept
{
    const bool ready = doppler_.isReady();
    const bool healthy = doppler_.isHealthy();
    return SensorHealthSnapshot{
        .imu_ok = imu_.isHealthy() && imu_data_fresh,
        .radar_ready = ready,
        .radar_healthy = healthy,
        .radar_alive = ready && healthy && doppler_.isAlive(),
    };
}

SupervisionResult FaultSupervisor::tick(uint32_t now_ms) noexcept
{
    SupervisionResult res{};

    if (!started_) {
        started_ = true;
        last_health_ms_ = now_ms;
        prev_imu_errors_ = imu_.errorCount();
        prev_imu_samples_ = imu_.sampleCount();
        imu_stale_ticks_ = 0U;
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

    const uint32_t cur_imu_samples = imu_.sampleCount();
    const uint32_t delta_imu_samples =
        (cur_imu_samples >= prev_imu_samples_) ? (cur_imu_samples - prev_imu_samples_)
                                               : cur_imu_samples;
    prev_imu_samples_ = cur_imu_samples;
    if (imu_.isHealthy() && delta_imu_samples == 0U) {
        ++imu_stale_ticks_;
    } else {
        imu_stale_ticks_ = 0U;
    }
    const bool imu_starved =
        cfg_.imu_max_stale_periods > 0U && imu_stale_ticks_ >= cfg_.imu_max_stale_periods;

    // Runs synchronously on control thread to preserve single-thread I2C bus ownership;
    // init() enforces a tight bus-error budget and never stacks Doppler recovery in the same tick.
    bool attempted_imu_recovery = false;
    if (!imu_.isHealthy() || delta_imu_errors > cfg_.imu_max_errors_per_period || imu_starved) {
        attempted_imu_recovery = true;
        if (imu_.init()) {
            res.imu_reinitialized = true;
            prev_imu_errors_ = imu_.errorCount();
            imu_stale_ticks_ = 0U;
            ++reinit_count_;
        }
        prev_imu_samples_ = imu_.sampleCount();
    }

    if (doppler_.isReady() && doppler_.isHealthy()) {
        radar_fault_pending_ = false;
        radar_reinit_streak_ = 0U;
    } else {
        const bool attempts_remaining = cfg_.max_radar_reinit_attempts == 0U ||
                                        radar_reinit_streak_ < cfg_.max_radar_reinit_attempts;
        if (attempts_remaining) {
            if (!radar_fault_pending_) {
                radar_fault_pending_ = true;
                radar_fault_since_ms_ = now_ms;
            } else if (!attempted_imu_recovery &&
                       static_cast<int32_t>(now_ms - radar_fault_since_ms_) >=
                           static_cast<int32_t>(cfg_.radar_fault_ms)) {
                ++radar_reinit_streak_;
                if (doppler_.init()) {
                    res.radar_reinitialized = true;
                    radar_fault_pending_ = false;
                    ++reinit_count_;
                } else {
                    radar_fault_since_ms_ = now_ms;
                }
            }
        }
    }

    return res;
}

DisplaySupervisor::DisplaySupervisor(drivers::IDisplay& display, uint32_t backoff_ms) noexcept
    : display_(display), backoff_ms_(backoff_ms)
{
}

void DisplaySupervisor::reset() noexcept
{
    reinit_attempted_ = false;
    last_reinit_ms_ = 0U;
    reinit_count_.store(0U, std::memory_order_relaxed);
}

bool DisplaySupervisor::flushOrRecover(
    std::span<const uint8_t, core::kDisplayFrameBytes> fb, uint32_t now_ms) noexcept
{
    if (display_.flush(fb)) {
        reinit_attempted_ = false;
        return true;
    }

    if (!reinit_attempted_ ||
        static_cast<int32_t>(now_ms - last_reinit_ms_) >= static_cast<int32_t>(backoff_ms_)) {
        reinit_attempted_ = true;
        last_reinit_ms_ = now_ms;
        if (display_.init()) {
            reinit_count_.fetch_add(1U, std::memory_order_relaxed);
        }
    }
    return false;
}

uint32_t DisplaySupervisor::faultCount() const noexcept
{
    return display_.errorCount() + reinit_count_.load(std::memory_order_relaxed);
}

} // namespace mdf::app
