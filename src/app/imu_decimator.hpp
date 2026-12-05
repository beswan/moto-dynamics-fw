/*
 * imu_decimator.hpp - decimates high-ODR raw IMU bursts into body-frame samples
 * with non-recursive median-of-3 spike rejection across consecutive windows.
 */
#pragma once

#include <array>
#include <optional>

#include "core/types.hpp"

namespace mdf::app {

struct ImuSample {
    float ax{0.0f};
    float ay{0.0f};
    float az{0.0f};
    float p{0.0f}; // roll rate (+ right) [rad/s]
    float q{0.0f}; // pitch rate (+ nose up) [rad/s]
    float r{0.0f}; // yaw rate (+ right) [rad/s]
};

class ImuDecimator {
public:
    /// Mapping matrix from raw sensor axes to right-handed FLU body frame (x forward, y left, z up).
    /// Determinant sign preserves axial-vector (gyro) handedness across improper reflections.
    using AxisMap = std::array<std::array<float, 3>, 3>;
    static constexpr int kMaxWindowSamples = 64;

    ImuDecimator(const AxisMap& axis_map, const core::ImuScale& scale) noexcept;

    void configure(const AxisMap& axis_map, const core::ImuScale& scale) noexcept;
    void push(const core::ImuRawSample& raw) noexcept;
    [[nodiscard]] std::optional<ImuSample> pop() noexcept;
    void reset() noexcept;

    [[nodiscard]] int pendingCount() const noexcept { return count_; }
    [[nodiscard]] uint32_t droppedCount() const noexcept { return dropped_samples_; }

private:
    AxisMap axis_map_{{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
    core::ImuScale scale_{};
    std::array<float, 6> sum_{};
    int count_{0};
    uint32_t dropped_samples_{0U};
    std::array<std::array<float, 6>, 3> hist_{};
    int hist_n_{0};
};

} // namespace mdf::app
