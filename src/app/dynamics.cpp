#include "app/dynamics.hpp"

#include <cmath>

namespace mdf::app {

namespace {

void trackPeak(float& peak, float value, float decay) noexcept
{
    if (std::fabs(value) >= std::fabs(peak)) {
        peak = value;
    } else if (peak > 0.0f) {
        peak -= decay;
        if (peak < 0.0f) {
            peak = 0.0f;
        }
    } else if (peak < 0.0f) {
        peak += decay;
        if (peak > 0.0f) {
            peak = 0.0f;
        }
    }
}

void trackMin(float& min_val, float value, float decay) noexcept
{
    if (value <= min_val) {
        min_val = value;
    } else if (min_val < 0.0f) {
        min_val += decay;
        if (min_val > 0.0f) {
            min_val = 0.0f;
        }
    }
}

[[nodiscard]] float sanitizePositive(float v, float fallback) noexcept
{
    return (std::isfinite(v) && v > 1e-4f) ? v : fallback;
}

[[nodiscard]] bool isSampleFinite(const ImuSample& s) noexcept
{
    return std::isfinite(s.ax) && std::isfinite(s.ay) && std::isfinite(s.az) &&
           std::isfinite(s.p) && std::isfinite(s.q) && std::isfinite(s.r);
}

} // namespace

DynamicsEstimator::DynamicsEstimator(const DynamicsConfig& cfg) noexcept
{
    configure(cfg);
}

void DynamicsEstimator::configure(const DynamicsConfig& cfg) noexcept
{
    cfg_ = cfg;
    cfg_.control_hz = sanitizePositive(cfg.control_hz, 100.0f);
    cfg_.tau_acc_s = sanitizePositive(cfg.tau_acc_s, 0.5f);
    cfg_.tau_dyn_s = sanitizePositive(cfg.tau_dyn_s, 2.5f);
    cfg_.tau_bias_s = sanitizePositive(cfg.tau_bias_s, 2.0f);
    cfg_.tau_trim_s = sanitizePositive(cfg.tau_trim_s, 60.0f);
    cfg_.tau_err_s = sanitizePositive(cfg.tau_err_s, 20.0f);
    cfg_.still_rate = sanitizePositive(cfg.still_rate, 0.04f);
    cfg_.roll_limit = core::clampValue(sanitizePositive(cfg.roll_limit, 1.2f), 0.1f, 1.5f);
    cfg_.accel_lpf_hz =
        core::clampValue(sanitizePositive(cfg.accel_lpf_hz, 6.0f), 0.5f, 0.45f * cfg_.control_hz);
    if (!std::isfinite(cfg_.v_low_mps) || cfg_.v_low_mps < 0.0f) {
        cfg_.v_low_mps = 1.5f;
    }
    if (!std::isfinite(cfg_.v_high_mps) || cfg_.v_high_mps <= cfg_.v_low_mps) {
        cfg_.v_high_mps = cfg_.v_low_mps + 0.5f;
    }
    if (!std::isfinite(cfg_.max_gyro_bias) || cfg_.max_gyro_bias <= 0.0f) {
        cfg_.max_gyro_bias = 0.2f;
    }
    reset();
}

void DynamicsEstimator::reset() noexcept
{
    roll_ = 0.0f;
    pitch_ = 0.0f;
    bias_.fill(0.0f);
    axf_.configure(cfg_.accel_lpf_hz, cfg_.control_hz);
    ayf_.configure(cfg_.accel_lpf_hz, cfg_.control_hz);
    azf_.configure(cfg_.accel_lpf_hz, cfg_.control_hz);
    rf_.configure(5.0f, cfg_.control_hz);
    t_run_ = 0.0f;
    err_lpf_ = 0.0f;
    aligned_ = false;
    out_ = DynamicsOutput{};
}

void DynamicsEstimator::markInvalid() noexcept
{
    out_.valid = false;
    out_.still = false;
}

void DynamicsEstimator::update(const ImuSample& s, float speed_mps, bool speed_valid,
                               float dt_s) noexcept
{
    if (!isSampleFinite(s)) {
        markInvalid();
        return;
    }
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) {
        dt_s = 1.0f / cfg_.control_hz;
    } else {
        dt_s = core::clampValue(dt_s, 1e-4f, 0.1f);
    }
    if (speed_valid && !std::isfinite(speed_mps)) {
        speed_valid = false;
        speed_mps = 0.0f;
    }

    // Bias-corrected body rates.
    const float p = s.p - bias_[0];
    const float q = s.q - bias_[1];
    const float r = s.r - bias_[2];

    // Low-pass filtered specific force (vibration suppression).
    const float ax = axf_.step(s.ax);
    const float ay = ayf_.step(s.ay);
    const float az = azf_.step(s.az);
    const float amag = std::sqrt(ax * ax + ay * ay + az * az);

    // Motion detection from IMU alone (used when no speed is available).
    const bool near_1g = std::fabs(amag - kGravityMps2) < 0.15f * kGravityMps2;
    const bool quiet = std::fabs(p) < cfg_.still_rate && std::fabs(q) < cfg_.still_rate &&
                       std::fabs(r) < cfg_.still_rate && near_1g;

    float w_low = 0.0f;
    float w_high = 0.0f;
    if (speed_valid) {
        const float v = std::fabs(speed_mps);
        w_low = core::clampValue((cfg_.v_high_mps - v) / (cfg_.v_high_mps - cfg_.v_low_mps),
                                 0.0f, 1.0f);
        w_high = 1.0f - w_low;
    } else {
        // Without speed, trust accel fully when quiet and apply weak tilt pull near 1g.
        w_low = quiet ? 1.0f : (near_1g ? 0.15f : 0.0f);
        w_high = 0.0f;
    }
    const bool still = quiet && (!speed_valid || std::fabs(speed_mps) < 0.5f * cfg_.v_low_mps);

    // Strap-down integration.
    roll_ += p * dt_s;
    pitch_ += q * dt_s;

    // Measurement 1: gravity direction from accelerometers.
    const float roll_acc = std::atan2(ay, az);
    const float pitch_acc = std::atan2(ax, std::sqrt(ay * ay + az * az));

    // Measurement 2: steady-state cornering relation tan(roll) = v * yaw_rate / g.
    float roll_dyn = 0.0f;
    if (speed_valid) {
        roll_dyn = std::atan2(speed_mps * r, kGravityMps2);
    }

    t_run_ += dt_s;
    if (!aligned_) {
        if (still) {
            roll_ = roll_acc;
            pitch_ = pitch_acc;
            aligned_ = true;
        } else if (t_run_ > 2.0f) {
            // Never seen stationary (powered on while riding): initialize from best available estimate.
            roll_ = speed_valid ? (w_low * roll_acc + w_high * roll_dyn) : roll_acc;
            pitch_ = pitch_acc;
            aligned_ = true;
        }
    } else {
        const float k_acc = 1.0f - std::exp(-dt_s / cfg_.tau_acc_s);
        const float k_dyn = 1.0f - std::exp(-dt_s / cfg_.tau_dyn_s);
        roll_ += k_acc * w_low * (roll_acc - roll_) + k_dyn * w_high * (roll_dyn - roll_);
        pitch_ += k_acc * w_low * (pitch_acc - pitch_);
    }

    roll_ = core::clampValue(roll_, -cfg_.roll_limit, cfg_.roll_limit);
    pitch_ = core::clampValue(pitch_, -0.8f, 0.8f);

    // Gyro bias learning with saturation clamp: zero-rate update when still, slow trim while cornering.
    if (still) {
        const float kb = 1.0f - std::exp(-dt_s / cfg_.tau_bias_s);
        bias_[0] = core::clampValue(bias_[0] + kb * p, -cfg_.max_gyro_bias, cfg_.max_gyro_bias);
        bias_[1] = core::clampValue(bias_[1] + kb * q, -cfg_.max_gyro_bias, cfg_.max_gyro_bias);
        bias_[2] = core::clampValue(bias_[2] + kb * r, -cfg_.max_gyro_bias, cfg_.max_gyro_bias);
    } else if (w_high > 0.5f) {
        const float res = roll_dyn - roll_;
        err_lpf_ += (dt_s / cfg_.tau_err_s) * (res - err_lpf_);
        bias_[0] = core::clampValue(bias_[0] - (dt_s / (cfg_.tau_trim_s * cfg_.tau_dyn_s)) * err_lpf_,
                                    -cfg_.max_gyro_bias, cfg_.max_gyro_bias);
    }

    // Linear acceleration expressed in vehicle frame.
    const float cr = std::cos(roll_);
    const float g_long = (ax - kGravityMps2 * std::sin(pitch_)) / kGravityMps2;
    const float g_lat =
        (kGravityMps2 * std::sin(roll_) - ay) / (kGravityMps2 * (cr < 0.5f ? 0.5f : cr));

    out_.roll_deg = roll_ * core::kRadToDeg;
    out_.pitch_deg = pitch_ * core::kRadToDeg;
    out_.roll_rate_dps = p * core::kRadToDeg;
    out_.yaw_rate_dps = rf_.step(r) * core::kRadToDeg;
    out_.g_long = g_long;
    out_.g_lat = g_lat;
    out_.g_mag = amag / kGravityMps2;
    out_.g_dir_deg = std::atan2(-ay, az) * core::kRadToDeg;
    out_.still = still;
    out_.valid = aligned_ && amag > 0.3f * kGravityMps2 && amag < 3.0f * kGravityMps2 &&
                 std::isfinite(out_.roll_deg) && std::isfinite(out_.pitch_deg);
}

void DynamicsEstimator::updatePeaks(float dt_s) noexcept
{
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) {
        dt_s = 0.1f;
    } else {
        dt_s = core::clampValue(dt_s, 1e-3f, 0.5f);
    }
    trackPeak(out_.roll_peak_deg, out_.roll_deg, 15.0f * dt_s);
    trackPeak(out_.g_long_max, (out_.g_long > 0.0f) ? out_.g_long : 0.0f, 0.5f * dt_s);
    trackMin(out_.g_long_min, out_.g_long, 0.5f * dt_s);
    trackPeak(out_.g_lat_max, (out_.g_lat > 0.0f) ? out_.g_lat : 0.0f, 0.5f * dt_s);
    trackMin(out_.g_lat_min, out_.g_lat, 0.5f * dt_s);
}

} // namespace mdf::app
