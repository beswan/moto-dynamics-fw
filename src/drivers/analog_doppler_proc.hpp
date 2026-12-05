/*
 * analog_doppler_proc.hpp - hardware-independent signal processor for analog Doppler IF blocks.
 */
#pragma once

#include <cstdint>
#include <span>

#include "core/dsp.hpp"
#include "core/types.hpp"

namespace mdf::drivers {

struct AnalogDopplerConfig {
    float fs_hz{0.0f};
    float full_scale_v{0.0f};
    float hz_per_kmh{0.0f};
    float mount_angle_deg{0.0f};
    float alive_rms_threshold_v{0.003f};
    float max_fs_deviation_ratio{0.15f};
    core::DopplerBand band{};
};

/// Processes 12-bit ADC sample blocks into speed measurements and front-end health metrics.
template <size_t FftN = 2048U>
class AnalogDopplerProcessor {
public:
    AnalogDopplerProcessor() noexcept = default;
    explicit AnalogDopplerProcessor(const AnalogDopplerConfig& cfg) noexcept { configure(cfg); }

    bool configure(const AnalogDopplerConfig& cfg) noexcept;

    [[nodiscard]] core::RadarMeasurement processBlock(std::span<const uint16_t> samples,
                                                      float measured_fs_hz,
                                                      uint32_t adc_errors,
                                                      uint32_t now_ms) noexcept;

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
