#include "drivers/analog_doppler_proc.hpp"

#include <cmath>

#include "core/filter.hpp"

namespace mdf::drivers {

template <size_t FftN>
bool AnalogDopplerProcessor<FftN>::configure(const AnalogDopplerConfig& cfg) noexcept
{
    cfg_ = cfg;
    last_ = core::DopplerResult{};
    rms_v_ = 0.0f;
    alive_ = false;
    n_blocks_ = 0U;
    n_valid_ = 0U;
    n_saturated_ = 0U;
    n_dead_ = 0U;
    n_timing_invalid_ = 0U;

    const bool valid =
        std::isfinite(cfg.fs_hz) && cfg.fs_hz > 0.0f &&
        std::isfinite(cfg.full_scale_v) && cfg.full_scale_v > 0.0f &&
        std::isfinite(cfg.hz_per_kmh) && cfg.hz_per_kmh > 0.0f &&
        std::isfinite(cfg.mount_angle_deg) && std::fabs(cfg.mount_angle_deg) < 85.0f &&
        cfg.band.f_min_hz >= 0.0f && cfg.band.f_max_hz > cfg.band.f_min_hz &&
        cfg.band.f_max_hz < 0.5f * cfg.fs_hz;

    config_valid_ = valid;
    cos_mount_ = valid ? std::cos(cfg.mount_angle_deg * core::kDegToRad) : 1.0f;
    return valid;
}

template <size_t FftN>
core::RadarMeasurement AnalogDopplerProcessor<FftN>::processBlock(std::span<const uint16_t> samples,
                                                                  float measured_fs_hz,
                                                                  uint32_t adc_errors,
                                                                  uint32_t now_ms) noexcept
{
    core::RadarMeasurement meas{};
    meas.t_ms = now_ms;
    ++n_blocks_;

    if (!config_valid_ || samples.empty()) {
        rms_v_ = 0.0f;
        alive_ = false;
        ++n_dead_;
        return meas;
    }

    // Connected front-end delivers noise/signal; disconnected input sits flat.
    const float lsb_v = cfg_.full_scale_v / 4095.0f;
    float acc = 0.0f;
    for (const uint16_t s : samples) {
        const float x = (static_cast<float>(s) - 2048.0f) * lsb_v;
        acc += x * x;
    }
    rms_v_ = std::sqrt(acc / static_cast<float>(samples.size()));
    alive_ = rms_v_ > cfg_.alive_rms_threshold_v;
    if (!alive_) {
        ++n_dead_;
    }

    const bool saturated = core::isAdcSaturated(samples);
    if (saturated) {
        ++n_saturated_;
    }

    // Reject block when ADC conversions failed at >5% rate or timing jitter exceeded tolerance.
    const bool excessive_adc_err =
        static_cast<size_t>(adc_errors) * 20U > samples.size();
    float eff_fs = cfg_.fs_hz;
    bool timing_ok = true;
    if (measured_fs_hz > 0.0f) {
        const float rel_err = std::fabs(measured_fs_hz - cfg_.fs_hz) / cfg_.fs_hz;
        if (!std::isfinite(rel_err) || rel_err > cfg_.max_fs_deviation_ratio) {
            timing_ok = false;
            ++n_timing_invalid_;
        } else {
            eff_fs = measured_fs_hz;
        }
    }

    last_ = core::DopplerResult{};
    if (saturated || excessive_adc_err || !timing_ok) {
        return meas;
    }

    if (estimator_.estimate(samples, eff_fs, cfg_.full_scale_v, cfg_.band, last_)) {
        const float kmh = core::dopplerHzToKmh(last_.freq_hz, cfg_.hz_per_kmh, cos_mount_);
        if (std::isfinite(kmh) && kmh >= 0.0f && kmh <= core::kMaxValidSpeedKmh) {
            meas.valid = true;
            meas.speed_kmh = kmh;
            meas.snr_db = last_.snr_db;
            ++n_valid_;
        }
    }
    return meas;
}

template class AnalogDopplerProcessor<2048U>;

} // namespace mdf::drivers
