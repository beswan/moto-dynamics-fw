/*
 * analog_doppler_proc.hpp - hardware-independent signal processor for analog Doppler IF blocks.
 */
#pragma once

#include <cstdint>
#include <span>

#include "core/dsp.hpp"
#include "drivers/sensor_interfaces.hpp"

namespace mdf::drivers {

struct AnalogDopplerConfig {
    float fs_hz{10000.0f};
    float full_scale_v{3.3f};
    float hz_per_kmh{19.49f};
    float mount_angle_deg{35.0f};
    core::DopplerBand band{};
};

/// Processes 12-bit ADC sample blocks into speed measurements and front-end health metrics.
class AnalogDopplerProcessor {
public:
    explicit AnalogDopplerProcessor(const AnalogDopplerConfig& cfg = {}) noexcept;

    void configure(const AnalogDopplerConfig& cfg) noexcept;

    [[nodiscard]] RadarMeasurement processBlock(std::span<const uint16_t> samples,
                                                uint32_t now_ms) noexcept;

    [[nodiscard]] bool isAlive() const noexcept { return alive_; }
    [[nodiscard]] float rmsVolts() const noexcept { return rms_v_; }
    [[nodiscard]] float sampleRateHz() const noexcept { return cfg_.fs_hz; }
    [[nodiscard]] const core::DopplerResult& lastResult() const noexcept { return last_; }
    [[nodiscard]] uint32_t blockCount() const noexcept { return n_blocks_; }
    [[nodiscard]] uint32_t validCount() const noexcept { return n_valid_; }
    [[nodiscard]] uint32_t saturatedCount() const noexcept { return n_saturated_; }
    [[nodiscard]] uint32_t deadCount() const noexcept { return n_dead_; }

private:
    AnalogDopplerConfig cfg_{};
    float cos_mount_{1.0f};
    core::DopplerSpectrumEstimator estimator_{};
    core::DopplerResult last_{};
    float rms_v_{0.0f};
    bool alive_{false};
    uint32_t n_blocks_{0U};
    uint32_t n_valid_{0U};
    uint32_t n_saturated_{0U};
    uint32_t n_dead_{0U};
};

} // namespace mdf::drivers
