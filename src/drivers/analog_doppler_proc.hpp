/*
 * analog_doppler_proc.hpp - hardware-independent signal processor for analog Doppler IF blocks.
 */
#pragma once

#include <algorithm>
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

struct AnalogBlockHealth {
    float rms_v{0.0f};
    bool alive{false};
    bool saturated{false};
    bool excessive_adc_err{false};
    bool timing_ok{false};
    float effective_fs_hz{0.0f};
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
        last_health_ = AnalogBlockHealth{};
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

    [[nodiscard]] AnalogBlockHealth evaluateBlockHealth(std::span<const uint16_t> samples,
                                                        float measured_fs_hz,
                                                        uint32_t measured_max_gap_us,
                                                        uint32_t adc_errors) noexcept
    {
        AnalogBlockHealth h{};
        h.effective_fs_hz = cfg_.fs_hz;

        if (!config_valid_ || samples.empty()) {
            ++n_dead_;
            last_health_ = h;
            return h;
        }

        // Connected front-end delivers noise/signal; disconnected input sits flat.
        const float lsb_v = cfg_.full_scale_v / 4095.0f;
        float acc = 0.0f;
        for (const uint16_t s : samples) {
            const float x = (static_cast<float>(s) - 2048.0f) * lsb_v;
            acc += x * x;
        }
        h.rms_v = std::sqrt(acc / static_cast<float>(samples.size()));
        h.alive = h.rms_v > cfg_.alive_rms_threshold_v;
        if (!h.alive) {
            ++n_dead_;
        }

        h.saturated = core::isAdcSaturated(samples);
        if (h.saturated) {
            ++n_saturated_;
        }

        h.excessive_adc_err = static_cast<size_t>(adc_errors) * 20U > samples.size();
        const bool excessive_gap =
            (cfg_.max_sample_gap_us > 0U && measured_max_gap_us > cfg_.max_sample_gap_us);
        h.timing_ok =
            !excessive_gap && std::isfinite(measured_fs_hz) && measured_fs_hz > 0.0f;
        if (h.timing_ok) {
            const float rel_err = std::fabs(measured_fs_hz - cfg_.fs_hz) / cfg_.fs_hz;
            if (!std::isfinite(rel_err) || rel_err > cfg_.max_fs_deviation_ratio) {
                h.timing_ok = false;
            } else {
                h.effective_fs_hz = measured_fs_hz;
            }
        }
        if (!h.timing_ok) {
            ++n_timing_invalid_;
        }

        last_health_ = h;
        return h;
    }

    [[nodiscard]] core::RadarMeasurement processBlock(std::span<const uint16_t> samples,
                                                      float measured_fs_hz,
                                                      uint32_t measured_max_gap_us,
                                                      uint32_t adc_errors,
                                                      uint32_t now_ms) noexcept
    {
        core::RadarMeasurement meas{};
        meas.t_ms = now_ms;
        ++n_blocks_;

        const AnalogBlockHealth h =
            evaluateBlockHealth(samples, measured_fs_hz, measured_max_gap_us, adc_errors);

        last_ = core::DopplerResult{};
        if (!config_valid_ || samples.empty() || h.saturated || h.excessive_adc_err || !h.timing_ok) {
            return meas;
        }

        core::DopplerBand eff_band = cfg_.band;
        eff_band.f_max_hz = std::min(eff_band.f_max_hz, 0.49f * h.effective_fs_hz);
        if (eff_band.f_max_hz > eff_band.f_min_hz &&
            estimator_.estimate(samples, h.effective_fs_hz, cfg_.full_scale_v, eff_band, last_)) {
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
    [[nodiscard]] bool isAlive() const noexcept { return last_health_.alive; }
    [[nodiscard]] float rmsVolts() const noexcept { return last_health_.rms_v; }
    [[nodiscard]] float sampleRateHz() const noexcept { return cfg_.fs_hz; }
    [[nodiscard]] const core::DopplerResult& lastResult() const noexcept { return last_; }
    [[nodiscard]] const AnalogBlockHealth& lastHealth() const noexcept { return last_health_; }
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
    AnalogBlockHealth last_health_{};
    uint32_t n_blocks_{0U};
    uint32_t n_valid_{0U};
    uint32_t n_saturated_{0U};
    uint32_t n_dead_{0U};
    uint32_t n_timing_invalid_{0U};
};

} // namespace mdf::drivers
