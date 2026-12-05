#include "core/dsp.hpp"

#include <algorithm>
#include <cmath>

namespace mdf::core {

bool isAdcSaturated(std::span<const uint16_t> raw) noexcept
{
    if (raw.empty()) {
        return false;
    }
    size_t rails = 0U;
    for (const uint16_t sample : raw) {
        if (sample <= 5U || sample >= 4090U) {
            ++rails;
        }
    }
    return rails * 50U > raw.size(); // > 2 %
}

bool DopplerSpectrumEstimator::estimate(std::span<const uint16_t> raw, float fs_hz,
                                        float full_scale_v, const DopplerBand& band,
                                        DopplerResult& out) noexcept
{
    if (raw.size() < 2U || raw.size() > kFftSize || fs_hz <= 0.0f || full_scale_v <= 0.0f) {
        return false;
    }

    const size_t n = raw.size();
    const float scale = full_scale_v / 4095.0f;

    float mean = 0.0f;
    for (const uint16_t s : raw) {
        mean += static_cast<float>(s);
    }
    mean /= static_cast<float>(n);

    // Remove DC, apply a Hann window, zero-pad to kFftSize.
    float wsum = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        const float w =
            0.5f - 0.5f * std::cos(kTwoPi * static_cast<float>(i) / static_cast<float>(n - 1U));
        re_[i] = (static_cast<float>(raw[i]) - mean) * scale * w;
        im_[i] = 0.0f;
        wsum += w;
    }
    if (wsum <= 0.0f) {
        return false;
    }
    for (size_t i = n; i < kFftSize; ++i) {
        re_[i] = 0.0f;
        im_[i] = 0.0f;
    }

    fft_.forward(re_, im_);

    const int k_lo_raw = static_cast<int>(band.f_min_hz * static_cast<float>(kFftSize) / fs_hz);
    const int k_lo = (k_lo_raw < 1) ? 1 : k_lo_raw;
    int k_hi = static_cast<int>(band.f_max_hz * static_cast<float>(kFftSize) / fs_hz);
    const int max_bin = static_cast<int>(kFftSize / 2U) - 2;
    if (k_hi > max_bin) {
        k_hi = max_bin;
    }
    if (k_hi - k_lo < 4) {
        return false;
    }

    // Robust noise floor: O(N) median magnitude inside the search band.
    const int nb = k_hi - k_lo + 1;
    const int stride = (nb > 512) ? (nb + 511) / 512 : 1;
    size_t nm = 0U;
    for (int k = k_lo; k <= k_hi && nm < mag_scratch_.size(); k += stride) {
        mag_scratch_[nm++] = std::sqrt(re_[static_cast<size_t>(k)] * re_[static_cast<size_t>(k)] +
                                       im_[static_cast<size_t>(k)] * im_[static_cast<size_t>(k)]);
    }
    if (nm == 0U) {
        return false;
    }
    const size_t mid = nm / 2U;
    std::nth_element(mag_scratch_.begin(), mag_scratch_.begin() + static_cast<std::ptrdiff_t>(mid),
                     mag_scratch_.begin() + static_cast<std::ptrdiff_t>(nm));
    const float floor_mag = mag_scratch_[mid];

    int kp = k_lo;
    float peak = 0.0f;
    for (int k = k_lo; k <= k_hi; ++k) {
        const float m = std::sqrt(re_[static_cast<size_t>(k)] * re_[static_cast<size_t>(k)] +
                                  im_[static_cast<size_t>(k)] * im_[static_cast<size_t>(k)]);
        if (m > peak) {
            peak = m;
            kp = k;
        }
    }
    if (peak <= 0.0f || floor_mag <= 0.0f) {
        return false;
    }

    // Amplitude of a sinusoid under a Hann window: 2|X| / sum(w).
    const float amp = 2.0f * peak / wsum;
    const float snr_db = 20.0f * std::log10(peak / floor_mag);
    out.floor_amp_v = 2.0f * floor_mag / wsum;
    out.peak_bin = kp;
    out.amp_v = amp;
    out.snr_db = snr_db;
    if (snr_db < band.min_snr_db || amp < band.min_amp_v) {
        return false;
    }

    // Parabolic interpolation on log magnitude for sub-bin resolution.
    const float mag_prev =
        std::sqrt(re_[static_cast<size_t>(kp - 1)] * re_[static_cast<size_t>(kp - 1)] +
                  im_[static_cast<size_t>(kp - 1)] * im_[static_cast<size_t>(kp - 1)]);
    const float mag_next =
        std::sqrt(re_[static_cast<size_t>(kp + 1)] * re_[static_cast<size_t>(kp + 1)] +
                  im_[static_cast<size_t>(kp + 1)] * im_[static_cast<size_t>(kp + 1)]);
    const float la = std::log((mag_prev > 1e-12f) ? mag_prev : 1e-12f);
    const float lb = std::log(peak);
    const float lc = std::log((mag_next > 1e-12f) ? mag_next : 1e-12f);
    float delta = 0.0f;
    const float den = la - 2.0f * lb + lc;
    if (den < -1e-9f) {
        delta = clampValue(0.5f * (la - lc) / den, -0.5f, 0.5f);
    }
    out.freq_hz = (static_cast<float>(kp) + delta) * fs_hz / static_cast<float>(kFftSize);
    return out.freq_hz >= band.f_min_hz && out.freq_hz <= band.f_max_hz;
}

} // namespace mdf::core
