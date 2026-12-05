#include "core/filter.hpp"

#include <cmath>

namespace mdf::core {

float median3(float a, float b, float c) noexcept
{
    if (a > b) {
        const float tmp = a;
        a = b;
        b = tmp;
    }
    if (b > c) {
        b = c;
    }
    if (a > b) {
        b = a;
    }
    return b;
}

BiquadLowPass::BiquadLowPass(float fc_hz, float fs_hz) noexcept
{
    configure(fc_hz, fs_hz);
}

void BiquadLowPass::configure(float fc_hz, float fs_hz) noexcept
{
    if (fs_hz <= 0.0f || fc_hz <= 0.0f || fc_hz >= 0.49f * fs_hz) {
        b0_ = 1.0f;
        b1_ = 0.0f;
        b2_ = 0.0f;
        a1_ = 0.0f;
        a2_ = 0.0f;
        z1_ = 0.0f;
        z2_ = 0.0f;
        return;
    }
    const float k = std::tan(kPi * fc_hz / fs_hz);
    constexpr float q = 0.70710678f; // Butterworth
    const float k2 = k * k;
    const float norm = 1.0f / (1.0f + k / q + k2);

    b0_ = k2 * norm;
    b1_ = 2.0f * b0_;
    b2_ = b0_;
    // H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2)
    a1_ = 2.0f * (k2 - 1.0f) * norm;
    a2_ = (1.0f - k / q + k2) * norm;
    z1_ = 0.0f;
    z2_ = 0.0f;
}

void BiquadLowPass::reset(float steady_y) noexcept
{
    // Steady state of TDF-II for constant input steady_y (DC gain = 1).
    z1_ = steady_y * (b1_ - a1_ + b2_ - a2_);
    z2_ = steady_y * (b2_ - a2_);
}

} // namespace mdf::core
