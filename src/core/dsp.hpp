/*
 * dsp.hpp - Doppler frequency estimation (fixed-size FFT, zero dynamic allocation).
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>

#include "core/filter.hpp"

namespace mdf::core {

struct DopplerBand {
    float f_min_hz{0.0f};
    float f_max_hz{0.0f};
    float min_snr_db{0.0f};
    float min_amp_v{0.0f};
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

/// Estimates dominant Doppler tone from an already-transformed complex FFT buffer.
[[nodiscard]] bool estimateDopplerSpectrumFromFft(std::span<const float> re,
                                                  std::span<const float> im,
                                                  std::span<float> mag_scratch,
                                                  float fs_hz,
                                                  float wsum,
                                                  const DopplerBand& band,
                                                  DopplerResult& out) noexcept;

/// Fixed-size iterative radix-2 Cooley-Tukey FFT processor (zero heap allocation).
template <size_t N>
class FftProcessor {
    static_assert(N >= 2 && N <= 65536U && (N & (N - 1U)) == 0U,
                  "FftProcessor size must be a power of two in [2, 65536]");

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

    FftProcessor(const FftProcessor&) = delete;
    FftProcessor& operator=(const FftProcessor&) = delete;
    FftProcessor(FftProcessor&&) = delete;
    FftProcessor& operator=(FftProcessor&&) = delete;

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

/// Parameterized FFT workspace for estimating the dominant Doppler tone in 12-bit ADC blocks.
template <size_t FftN = 2048U>
class DopplerSpectrumEstimator {
public:
    static constexpr size_t kFftSize = FftN;

    DopplerSpectrumEstimator() noexcept = default;

    DopplerSpectrumEstimator(const DopplerSpectrumEstimator&) = delete;
    DopplerSpectrumEstimator& operator=(const DopplerSpectrumEstimator&) = delete;
    DopplerSpectrumEstimator(DopplerSpectrumEstimator&&) = delete;
    DopplerSpectrumEstimator& operator=(DopplerSpectrumEstimator&&) = delete;

    [[nodiscard]] bool estimate(std::span<const uint16_t> raw, float fs_hz, float full_scale_v,
                                const DopplerBand& band, DopplerResult& out) noexcept
    {
        out = DopplerResult{};
        if (raw.size() < 2U || raw.size() > FftN || fs_hz <= 0.0f || full_scale_v <= 0.0f ||
            band.f_max_hz <= band.f_min_hz) {
            return false;
        }

        // Remove DC, apply cached Hann window, and zero-pad up to FftN.
        const size_t n = raw.size();
        if (n != cached_n_) {
            float wsum = 0.0f;
            for (size_t i = 0; i < n; ++i) {
                const float w =
                    0.5f -
                    0.5f * std::cos(kTwoPi * static_cast<float>(i) / static_cast<float>(n - 1U));
                hann_[i] = w;
                wsum += w;
            }
            hann_sum_ = wsum;
            cached_n_ = n;
        }
        if (hann_sum_ <= 0.0f) {
            return false;
        }

        const float scale = full_scale_v / 4095.0f;

        float mean = 0.0f;
        for (const uint16_t s : raw) {
            mean += static_cast<float>(s);
        }
        mean /= static_cast<float>(n);

        for (size_t i = 0; i < n; ++i) {
            re_[i] = (static_cast<float>(raw[i]) - mean) * scale * hann_[i];
            im_[i] = 0.0f;
        }
        for (size_t i = n; i < FftN; ++i) {
            re_[i] = 0.0f;
            im_[i] = 0.0f;
        }

        fft_.forward(re_, im_);
        return estimateDopplerSpectrumFromFft(re_, im_, mag_scratch_, fs_hz, hann_sum_, band, out);
    }

    [[nodiscard]] const FftProcessor<FftN>& fft() const noexcept { return fft_; }

private:
    FftProcessor<FftN> fft_{};
    std::array<float, FftN> hann_{};
    float hann_sum_{0.0f};
    size_t cached_n_{0U};
    std::array<float, FftN> re_{};
    std::array<float, FftN> im_{};
    std::array<float, FftN / 2U> mag_scratch_{};
};

} // namespace mdf::core
