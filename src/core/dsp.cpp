#include "core/dsp.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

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

bool estimateDopplerSpectrumFromFft(std::span<const float> re, std::span<const float> im,
                                    std::span<float> mag_scratch, float fs_hz, float wsum,
                                    const DopplerBand& band, DopplerResult& out) noexcept
{
    out = DopplerResult{};
    const size_t fft_n = re.size();
    if (fft_n < 16U || im.size() != fft_n || mag_scratch.empty() || fs_hz <= 0.0f ||
        wsum <= 0.0f || band.f_max_hz <= band.f_min_hz) {
        return false;
    }

    const int k_lo_raw = static_cast<int>(band.f_min_hz * static_cast<float>(fft_n) / fs_hz);
    const int k_lo = (k_lo_raw < 1) ? 1 : k_lo_raw;
    int k_hi = static_cast<int>(band.f_max_hz * static_cast<float>(fft_n) / fs_hz);
    const int max_bin = static_cast<int>(fft_n / 2U) - 2;
    if (k_hi > max_bin) {
        k_hi = max_bin;
    }
    if (k_hi - k_lo < 4) {
        return false;
    }

    // Median magnitude across the full search band up to scratch size (all bins for N<=2048).
    const int nb = k_hi - k_lo + 1;
    const int max_scratch = static_cast<int>(mag_scratch.size());
    const int stride = (nb > max_scratch) ? ((nb + max_scratch - 1) / max_scratch) : 1;

    size_t nm = 0U;
    for (int k = k_lo; k <= k_hi && nm < mag_scratch.size(); k += stride) {
        const size_t idx = static_cast<size_t>(k);
        mag_scratch[nm++] = std::sqrt(re[idx] * re[idx] + im[idx] * im[idx]);
    }
    if (nm == 0U) {
        return false;
    }
    const size_t mid = nm / 2U;
    std::nth_element(mag_scratch.begin(),
                     mag_scratch.begin() + static_cast<std::ptrdiff_t>(mid),
                     mag_scratch.begin() + static_cast<std::ptrdiff_t>(nm));
    const float floor_mag = mag_scratch[mid];

    int kp = k_lo;
    float peak = 0.0f;
    for (int k = k_lo; k <= k_hi; ++k) {
        const size_t idx = static_cast<size_t>(k);
        const float m = std::sqrt(re[idx] * re[idx] + im[idx] * im[idx]);
        if (m > peak) {
            peak = m;
            kp = k;
        }
    }
    if (peak <= 0.0f || floor_mag <= 0.0f) {
        return false;
    }

    const float amp = 2.0f * peak / wsum;
    const float snr_db = 20.0f * std::log10(peak / floor_mag);
    out.floor_amp_v = 2.0f * floor_mag / wsum;
    out.peak_bin = kp;
    out.amp_v = amp;
    out.snr_db = snr_db;
    if (snr_db < band.min_snr_db || amp < band.min_amp_v) {
        return false;
    }

    const size_t km1 = static_cast<size_t>(kp - 1);
    const size_t kp1 = static_cast<size_t>(kp + 1);
    const float mag_prev = std::sqrt(re[km1] * re[km1] + im[km1] * im[km1]);
    const float mag_next = std::sqrt(re[kp1] * re[kp1] + im[kp1] * im[kp1]);
    const float la = std::log((mag_prev > 1e-12f) ? mag_prev : 1e-12f);
    const float lb = std::log(peak);
    const float lc = std::log((mag_next > 1e-12f) ? mag_next : 1e-12f);
    float delta = 0.0f;
    const float den = la - 2.0f * lb + lc;
    if (den < -1e-9f) {
        delta = clampValue(0.5f * (la - lc) / den, -0.5f, 0.5f);
    }
    out.freq_hz = (static_cast<float>(kp) + delta) * fs_hz / static_cast<float>(fft_n);
    return out.freq_hz >= band.f_min_hz && out.freq_hz <= band.f_max_hz;
}

} // namespace mdf::core
