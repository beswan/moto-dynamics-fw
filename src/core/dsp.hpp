/*
 * dsp.hpp - Doppler frequency estimation (fixed-size FFT, zero dynamic allocation).
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "config/board_config.hpp"
#include "core/filter.hpp"

namespace mdf::core {

struct DopplerBand {
    float f_min_hz{30.0f};
    float f_max_hz{4500.0f};
    float min_snr_db{8.0f};
    float min_amp_v{0.02f};
};

struct DopplerResult {
    float freq_hz{0.0f};
    float snr_db{0.0f};
    float amp_v{0.0f};
    int peak_bin{0};
    float floor_amp_v{0.0f};
};

/// Converts a Doppler frequency to ground speed [km/h].
[[nodiscard]] constexpr float dopplerHzToKmh(float freq_hz, float hz_per_kmh,
                                             float cos_mount_angle) noexcept
{
    const float denom = hz_per_kmh * cos_mount_angle;
    return (denom > 0.0f) ? (freq_hz / denom) : 0.0f;
}

/// True when more than 2 % of samples touch the 12-bit ADC rails.
[[nodiscard]] bool isAdcSaturated(std::span<const uint16_t> raw) noexcept;

/// Fixed-size iterative radix-2 Cooley-Tukey FFT processor (zero heap allocation).
template <size_t N>
class FftProcessor {
    static_assert(N >= 2 && (N & (N - 1)) == 0, "FftProcessor size must be power of two");

public:
    static constexpr size_t kSize = N;

    FftProcessor() noexcept
    {
        for (size_t i = 0; i < N / 2U; ++i) {
            const float angle = kTwoPi * static_cast<float>(i) / static_cast<float>(N);
            cos_tab_[i] = std::cos(angle);
            sin_tab_[i] = -std::sin(angle); // forward FFT uses e^{-j..}
        }
        size_t bits = 0U;
        while ((size_t{1} << bits) < N) {
            ++bits;
        }
        for (size_t i = 0; i < N; ++i) {
            size_t r = 0U;
            for (size_t b = 0; b < bits; ++b) {
                r = (r << 1U) | ((i >> b) & 1U);
            }
            bit_rev_[i] = static_cast<uint16_t>(r);
        }
    }

    /// In-place forward FFT on caller-provided buffers (reentrant/const).
    void forward(std::span<float, N> re, std::span<float, N> im) const noexcept
    {
        for (size_t i = 0; i < N; ++i) {
            const size_t j = bit_rev_[i];
            if (j > i) {
                float tmp = re[i];
                re[i] = re[j];
                re[j] = tmp;
                tmp = im[i];
                im[i] = im[j];
                im[j] = tmp;
            }
        }
        for (size_t len = 2U; len <= N; len <<= 1U) {
            const size_t half = len >> 1U;
            const size_t step = N / len;
            for (size_t i = 0; i < N; i += len) {
                for (size_t k = 0; k < half; ++k) {
                    const size_t t = k * step;
                    const float wr = cos_tab_[t];
                    const float wi = sin_tab_[t];
                    const size_t a = i + k;
                    const size_t b = a + half;
                    const float xr = re[b] * wr - im[b] * wi;
                    const float xi = re[b] * wi + im[b] * wr;
                    re[b] = re[a] - xr;
                    im[b] = im[a] - xi;
                    re[a] += xr;
                    im[a] += xi;
                }
            }
        }
    }

private:
    std::array<float, N / 2U> cos_tab_{};
    std::array<float, N / 2U> sin_tab_{};
    std::array<uint16_t, N> bit_rev_{};
};

/// Stateful FFT workspace for estimating the dominant Doppler tone in 12-bit ADC blocks.
class DopplerSpectrumEstimator {
public:
    static constexpr size_t kFftSize = config::kDopplerFftSize;

    DopplerSpectrumEstimator() noexcept = default;

    DopplerSpectrumEstimator(const DopplerSpectrumEstimator&) = delete;
    DopplerSpectrumEstimator& operator=(const DopplerSpectrumEstimator&) = delete;
    DopplerSpectrumEstimator(DopplerSpectrumEstimator&&) = delete;
    DopplerSpectrumEstimator& operator=(DopplerSpectrumEstimator&&) = delete;

    [[nodiscard]] bool estimate(std::span<const uint16_t> raw, float fs_hz, float full_scale_v,
                                const DopplerBand& band, DopplerResult& out) noexcept;

    [[nodiscard]] const FftProcessor<kFftSize>& fft() const noexcept { return fft_; }

private:
    FftProcessor<kFftSize> fft_{};
    std::array<float, kFftSize> re_{};
    std::array<float, kFftSize> im_{};
    std::array<float, 512> mag_scratch_{};
};

} // namespace mdf::core
