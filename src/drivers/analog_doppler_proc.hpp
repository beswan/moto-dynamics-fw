/*
 * analog_doppler_proc.hpp - hardware-independent signal processor for analog Doppler IF blocks.
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <span>

#include "core/dsp.hpp"
#include "core/filter.hpp"
#include "core/types.hpp"

namespace mdf::drivers {

struct AnalogDopplerConfig {
    float fs_hz{0.0f};
    float full_scale_v{0.0f};
    float hz_per_kmh{0.0f};
    float mount_angle_deg{0.0f};
    float alive_rms_threshold_v{0.003f};
    float max_fs_deviation_ratio{0.15f};
    uint32_t max_sample_gap_us{5000U};
    core::DopplerBand band{};
};

/// Processes 12-bit ADC sample blocks into speed measurements and front-end health metrics.
template <size_t FftN = 2048U>
class AnalogDopplerProcessor {
public:
    AnalogDopplerProcessor() noexcept = default;
    explicit AnalogDopplerProcessor(const AnalogDopplerConfig& cfg) noexcept { (void)configure(cfg); }

    [[nodiscard]] bool configure(const AnalogDopplerConfig& cfg) noexcept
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
            std::isfinite(cfg.alive_rms_threshold_v) && cfg.alive_rms_threshold_v >= 0.0f &&
            std::isfinite(cfg.max_fs_deviation_ratio) && cfg.max_fs_deviation_ratio > 0.0f &&
            cfg.band.f_min_hz >= 0.0f && cfg.band.f_max_hz > cfg.band.f_min_hz &&
            cfg.band.f_max_hz < 0.5f * cfg.fs_hz;

        config_valid_ = valid;
        cos_mount_ = valid ? std::cos(cfg.mount_angle_deg * core::kDegToRad) : 1.0f;
        return valid;
    }

    [[nodiscard]] core::RadarMeasurement processBlock(std::span<const uint16_t> samples,
                                                      float measured_fs_hz,
                                                      uint32_t max_sample_gap_us,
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

        const bool excessive_adc_err =
            static_cast<size_t>(adc_errors) * 20U > samples.size();
        const bool excessive_gap =
            (cfg_.max_sample_gap_us > 0U && max_sample_gap_us > cfg_.max_sample_gap_us);
        float eff_fs = cfg_.fs_hz;
        bool timing_ok = !excessive_gap;
        if (timing_ok && measured_fs_hz > 0.0f) {
            const float rel_err = std::fabs(measured_fs_hz - cfg_.fs_hz) / cfg_.fs_hz;
            if (!std::isfinite(rel_err) || rel_err > cfg_.max_fs_deviation_ratio) {
                timing_ok = false;
            } else {
                eff_fs = measured_fs_hz;
            }
        }
        if (!timing_ok) {
            ++n_timing_invalid_;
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

    [[nodiscard]] bool isConfigured() const noexcept { return config_valid_; }
    [[nodiscard]] bool isAlive() const noexcept { return alive_; }
    [[nodiscard]] float rmsVolts() const noexcept { return rms_v_; }
    [[nodiscard]] float sampleRateHz() const noexcept { return cfg_.fs_hz; }
    [[nodiscard]] const core::DopplerResult& lastResult() const noexcept { return last_; }
    [[nodiscard]] uint32_t blockCount() const noexcept { return n_blocks_; }
    [[nodiscard]] uint32_t validCount() const noexcept { return n_valid_; }
    [[nodiscard]] uint32_t saturatedCount() const noexcept { return n_saturated_; }
    [[nodiscard]] uint32_t deadCount() const noexcept { return n_dead_; }
    [[nodiscard]] uint32_t timingInvalidCount() const noexcept { return n_timing_invalid_; }

private:
    AnalogDopplerConfig cfg_{};
    bool config_valid_{false};
    float cos_mount_{1.0f};
    core::DopplerSpectrumEstimator<FftN> estimator_{};
    core::DopplerResult last_{};
    float rms_v_{0.0f};
    bool alive_{false};
    uint32_t n_blocks_{0U};
    uint32_t n_valid_{0U};
    uint32_t n_saturated_{0U};
    uint32_t n_dead_{0U};
    uint32_t n_timing_invalid_{0U};
};

} // namespace mdf::drivers
