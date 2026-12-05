#include "app/imu_decimator.hpp"

#include <cstddef>

#include "core/filter.hpp"

namespace mdf::app {

namespace {

[[nodiscard]] float axisMapDetSign(const ImuDecimator::AxisMap& m) noexcept
{
    const float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                      m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                      m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    return (det < 0.0f) ? -1.0f : 1.0f;
}

} // namespace

ImuDecimator::ImuDecimator(const AxisMap& axis_map, const core::ImuScale& scale) noexcept
    : axis_map_(axis_map), scale_(scale)
{
}

void ImuDecimator::configure(const AxisMap& axis_map, const core::ImuScale& scale) noexcept
{
    axis_map_ = axis_map;
    scale_ = scale;
    reset();
}

void ImuDecimator::reset() noexcept
{
    sum_.fill(0.0f);
    count_ = 0;
    dropped_samples_ = 0U;
    for (auto& slot : hist_) {
        slot.fill(0.0f);
    }
    hist_n_ = 0;
}

void ImuDecimator::push(const core::ImuRawSample& raw) noexcept
{
    if (count_ >= kMaxWindowSamples) {
        ++dropped_samples_;
        return;
    }
    for (size_t i = 0; i < 3U; ++i) {
        sum_[i] += static_cast<float>(raw.gyro[i]) * scale_.gyro_rad_s_per_lsb;
        sum_[3U + i] += static_cast<float>(raw.accel[i]) * scale_.accel_mps2_per_lsb;
    }
    ++count_;
}

std::optional<ImuSample> ImuDecimator::pop() noexcept
{
    if (count_ <= 0) {
        return std::nullopt;
    }

    std::array<float, 6> raw_mean{};
    const float inv_count = 1.0f / static_cast<float>(count_);
    for (size_t i = 0; i < 6U; ++i) {
        raw_mean[i] = sum_[i] * inv_count;
    }
    sum_.fill(0.0f);
    count_ = 0;

    // Non-recursive median-of-3 across raw window averages rejects single-tick
    // vibration spikes without locking onto the initial sample range.
    hist_[0] = hist_[1];
    hist_[1] = hist_[2];
    hist_[2] = raw_mean;
    if (hist_n_ < 3) {
        ++hist_n_;
    }

    std::array<float, 6> filtered = raw_mean;
    if (hist_n_ >= 3) {
        for (size_t i = 0; i < 6U; ++i) {
            filtered[i] = core::median3(hist_[0][i], hist_[1][i], hist_[2][i]);
        }
    }

    // Raw sensor axes -> right-handed FLU body frame (x forward, y left, z up).
    // Gyroscope angular velocity is an axial vector, so multiply by det sign on reflections.
    const float gyro_sign = axisMapDetSign(axis_map_);
    std::array<float, 3> g{};
    std::array<float, 3> a{};
    for (size_t i = 0; i < 3U; ++i) {
        g[i] = gyro_sign * (axis_map_[i][0] * filtered[0] + axis_map_[i][1] * filtered[1] +
                            axis_map_[i][2] * filtered[2]);
        a[i] = axis_map_[i][0] * filtered[3] + axis_map_[i][1] * filtered[4] +
               axis_map_[i][2] * filtered[5];
    }

    // Convert right-handed FLU angular rates (g) to vehicle display Euler rate sign convention:
    // FLU +y (left wing) pitches nose down, so q (+ nose up) = -g[1];
    // FLU +z (up) yaws nose left, so r (+ right) = -g[2].
    ImuSample out{};
    out.ax = a[0];
    out.ay = a[1];
    out.az = a[2];
    out.p = g[0];
    out.q = -g[1];
    out.r = -g[2];
    return out;
}

} // namespace mdf::app
