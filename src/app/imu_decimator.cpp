#include "app/imu_decimator.hpp"

#include <cstddef>

#include "core/filter.hpp"
#include "drivers/lsm6ds3.hpp"

namespace mdf::app {

ImuDecimator::ImuDecimator(const AxisMap& axis_map) noexcept : axis_map_(axis_map) {}

void ImuDecimator::reset() noexcept
{
    sum_.fill(0.0f);
    count_ = 0;
    for (auto& slot : hist_) {
        slot.fill(0.0f);
    }
    hist_n_ = 0;
}

void ImuDecimator::push(const drivers::ImuRawSample& raw) noexcept
{
    for (size_t i = 0; i < 3U; ++i) {
        sum_[i] += static_cast<float>(raw.gyro[i]) * drivers::Lsm6ds3Imu::kGyroScale;
        sum_[3U + i] += static_cast<float>(raw.accel[i]) * drivers::Lsm6ds3Imu::kAccelScale;
    }
    ++count_;
}

std::optional<ImuSample> ImuDecimator::pop() noexcept
{
    if (count_ <= 0) {
        return std::nullopt;
    }

    std::array<float, 6> mean{};
    const float inv_count = 1.0f / static_cast<float>(count_);
    for (size_t i = 0; i < 6U; ++i) {
        mean[i] = sum_[i] * inv_count;
    }
    sum_.fill(0.0f);
    count_ = 0;

    // Median-of-3 across control ticks rejects single-tick vibration bursts.
    if (hist_n_ >= 3) {
        for (size_t i = 0; i < 6U; ++i) {
            mean[i] = core::median3(hist_[0][i], hist_[1][i], mean[i]);
        }
    }
    hist_[0] = hist_[1];
    hist_[1] = hist_[2];
    hist_[2] = mean;
    if (hist_n_ < 3) {
        ++hist_n_;
    }

    // Raw sensor axes -> vehicle body frame (x forward, y left, z up).
    std::array<float, 3> g{};
    std::array<float, 3> a{};
    for (size_t i = 0; i < 3U; ++i) {
        g[i] = axis_map_[i][0] * mean[0] + axis_map_[i][1] * mean[1] + axis_map_[i][2] * mean[2];
        a[i] = axis_map_[i][0] * mean[3] + axis_map_[i][1] * mean[4] + axis_map_[i][2] * mean[5];
    }

    ImuSample out{};
    out.ax = a[0];
    out.ay = a[1];
    out.az = a[2];
    out.p = g[0];  // roll rate, + right
    out.q = -g[1]; // pitch rate, + nose up
    out.r = -g[2]; // yaw rate, + right
    return out;
}

} // namespace mdf::app
