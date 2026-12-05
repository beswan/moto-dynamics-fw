/*
 * imu_decimator.hpp - decimates 833 Hz raw IMU bursts into 100 Hz body-frame samples
 * with per-channel median-of-3 spike rejection.
 */
#pragma once

#include <array>
#include <optional>

#include "config/board_config.hpp"
#include "drivers/sensor_interfaces.hpp"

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
    using AxisMap = std::array<std::array<float, 3>, 3>;

    explicit ImuDecimator(const AxisMap& axis_map = config::kImuAxisMap) noexcept;

    void push(const drivers::ImuRawSample& raw) noexcept;
    [[nodiscard]] std::optional<ImuSample> pop() noexcept;
    void reset() noexcept;

    [[nodiscard]] int pendingCount() const noexcept { return count_; }

private:
    AxisMap axis_map_{};
    std::array<float, 6> sum_{};
    int count_{0};
    std::array<std::array<float, 6>, 3> hist_{};
    int hist_n_{0};
};

} // namespace mdf::app
