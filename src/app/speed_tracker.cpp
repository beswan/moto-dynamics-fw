#include "app/speed_tracker.hpp"

#include <cmath>

#include "core/filter.hpp"

namespace mdf::app {

SpeedTracker::SpeedTracker(const SpeedConfig& cfg) noexcept
{
    configure(cfg);
}

void SpeedTracker::configure(const SpeedConfig& cfg) noexcept
{
    cfg_ = cfg;
    if (!std::isfinite(cfg_.tau_s) || cfg_.tau_s <= 1e-4f) {
        cfg_.tau_s = 0.20f;
    }
    reset();
}

void SpeedTracker::reset() noexcept
{
    speed_kmh_ = 0.0f;
    accel_mps2_ = 0.0f;
    valid_ = false;
    stationary_ = false;
    hist_.fill(0.0f);
    hist_n_ = 0;
    last_valid_ms_ = 0U;
    n_rejected_ = 0U;
    initialized_ = false;
}

void SpeedTracker::update(const core::RadarMeasurement* meas, uint32_t now_ms,
                          float dt_s) noexcept
{
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) {
        dt_s = 0.1f;
    } else {
        dt_s = core::clampValue(dt_s, 1e-3f, 0.5f);
    }

    if (meas != nullptr && meas->valid && std::isfinite(meas->speed_kmh)) {
        // Push raw reading BEFORE taking median-of-3 so m(t) participates immediately.
        hist_[0] = hist_[1];
        hist_[1] = hist_[2];
        hist_[2] = meas->speed_kmh;
        if (hist_n_ < 3) {
            ++hist_n_;
        }
        const float v = (hist_n_ >= 3) ? core::median3(hist_[0], hist_[1], hist_[2]) : meas->speed_kmh;
        last_valid_ms_ = now_ms;

        if (!initialized_ || !valid_) {
            // Power-on or reacquisition after signal loss: start cleanly at measured speed.
            initialized_ = true;
            speed_kmh_ = meas->speed_kmh;
            accel_mps2_ = 0.0f;
            valid_ = true;
        }

        const float pred = speed_kmh_ + accel_mps2_ * 3.6f * dt_s;
        float r = v - pred;
        const float gate = cfg_.max_accel_mps2 * 3.6f * dt_s + 1.0f;
        if (std::fabs(r) > gate) {
            r = core::signValue(r) * gate;
            ++n_rejected_;
        }
        const float alpha = 1.0f - std::exp(-dt_s / cfg_.tau_s);
        const float beta = alpha * alpha / (2.0f - alpha);
        speed_kmh_ = pred + alpha * r;
        accel_mps2_ += beta * r / (3.6f * dt_s);
        valid_ = true;
    } else {
        const uint32_t age = now_ms - last_valid_ms_;
        if (static_cast<float>(age) > cfg_.hold_ms) {
            if (speed_kmh_ < cfg_.settle_kmh) {
                // Stationary targets emit no Doppler tone: report 0 km/h.
                speed_kmh_ = 0.0f;
                accel_mps2_ = 0.0f;
                valid_ = true;
            } else {
                valid_ = false;
                hist_n_ = 0; // discard stale pre-dropout history
                hist_.fill(0.0f);
            }
        }
        if (valid_) {
            speed_kmh_ += accel_mps2_ * 3.6f * dt_s;
            accel_mps2_ *= 0.9f;
        }
    }

    if (!valid_) {
        stationary_ = false;
        return;
    }
    if (speed_kmh_ <= 0.0f) {
        speed_kmh_ = 0.0f;
        accel_mps2_ *= 0.5f;
    }

    const bool slow_reading =
        (meas != nullptr && meas->valid && meas->speed_kmh < cfg_.snap_kmh);
    stationary_ =
        speed_kmh_ < cfg_.snap_kmh && (slow_reading || std::fabs(accel_mps2_) < 0.6f);
    if (stationary_) {
        speed_kmh_ = 0.0f;
        accel_mps2_ = 0.0f;
        hist_n_ = 0;
    }
}

} // namespace mdf::app
