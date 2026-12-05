/*
 * dynamics.hpp - motorcycle attitude and acceleration estimator.
 *
 * Body frame (right-handed, fixed to the motorcycle):
 *   x : forward
 *   y : left
 *   z : up
 */
#pragma once

#include <array>

#include "app/imu_decimator.hpp"
#include "core/filter.hpp"

namespace mdf::app {

inline constexpr float kGravityMps2 = 9.80665f;

struct DynamicsConfig {
    float control_hz{100.0f}; // expected attitude update frequency
    float tau_acc_s{0.5f};    // correction time constant, accelerometer tilt
    float tau_dyn_s{2.5f};    // correction time constant, cornering relation
    float tau_bias_s{2.0f};   // gyro bias learning time constant
    float tau_trim_s{60.0f};  // slow roll-gyro bias trim while cornering
    float tau_err_s{20.0f};   // averaging time of the lean error feeding the trim
    float v_low_mps{1.5f};    // <= this : accelerometer tilt is fully trusted
    float v_high_mps{4.0f};   // >= this : cornering relation is fully trusted
    float still_rate{0.04f};  // |gyro| below this [rad/s] counts as not rotating
    float accel_lpf_hz{6.0f};
    float roll_limit{1.2f};   // rad, sanity clamp
    float max_gyro_bias{0.2f};// rad/s, bias clamp
};

struct DynamicsOutput {
    float roll_deg{0.0f};
    float pitch_deg{0.0f};
    float yaw_rate_dps{0.0f};
    float roll_rate_dps{0.0f};
    float g_long{0.0f};    // longitudinal acceleration, + forward [g]
    float g_lat{0.0f};     // lateral acceleration, + right [g]
    float g_mag{0.0f};     // |gravity + linear acceleration| [g]
    float g_dir_deg{0.0f}; // atan2(-ay, az) [deg]: direction of measured specific force from +z toward -y
    bool valid{false};
    bool still{false};
    float roll_peak_deg{0.0f};
    float g_long_max{0.0f};
    float g_long_min{0.0f}; // signed minimum (<= 0 during braking)
    float g_lat_max{0.0f};
    float g_lat_min{0.0f};  // signed minimum (<= 0 during left cornering)
};

class DynamicsEstimator {
public:
    explicit DynamicsEstimator(const DynamicsConfig& cfg = {}) noexcept;

    void configure(const DynamicsConfig& cfg) noexcept;
    void reset() noexcept;

    /// Called with every decimated IMU sample (100 Hz nominal).
    void update(const ImuSample& s, float speed_mps, bool speed_valid, float dt_s) noexcept;

    /// Refreshes peak-hold decay at the display rate (10 Hz nominal).
    void updatePeaks(float dt_s) noexcept;

    /// Invalidates attitude solution immediately when IMU data is unavailable.
    void markInvalid() noexcept;

    [[nodiscard]] const DynamicsOutput& output() const noexcept { return out_; }
    [[nodiscard]] std::array<float, 3> gyroBias() const noexcept { return bias_; }

private:
    DynamicsConfig cfg_{};
    float roll_{0.0f};
    float pitch_{0.0f};
    std::array<float, 3> bias_{};
    core::BiquadLowPass axf_{};
    core::BiquadLowPass ayf_{};
    core::BiquadLowPass azf_{};
    core::BiquadLowPass rf_{};
    float t_run_{0.0f};
    float err_lpf_{0.0f};
    bool aligned_{false};
    DynamicsOutput out_{};
};

} // namespace mdf::app
