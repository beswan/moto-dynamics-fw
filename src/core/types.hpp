/*
 * types.hpp - hardware-independent shared value types and display geometry constants.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace mdf::core {

inline constexpr int kDisplayWidth = 128;
inline constexpr int kDisplayHeight = 64;
inline constexpr size_t kDisplayFrameBytes =
    static_cast<size_t>(kDisplayWidth * kDisplayHeight / 8);

inline constexpr float kMaxValidSpeedKmh = 400.0f;

struct ImuScale {
    float gyro_rad_s_per_lsb{0.0f};
    float accel_mps2_per_lsb{0.0f};
};

struct ImuRawSample {
    std::array<int16_t, 3> gyro{};
    std::array<int16_t, 3> accel{};
};

struct RadarMeasurement {
    float speed_kmh{0.0f};
    bool valid{false};
    float snr_db{0.0f};
    uint32_t t_ms{0U};
};

struct DopplerTickSample {
    bool has_sample{false};
    RadarMeasurement measurement{};
};

} // namespace mdf::core
