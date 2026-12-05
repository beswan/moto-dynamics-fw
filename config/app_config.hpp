/*
 * app_config.hpp - application-level tuning parameters independent of board wiring.
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace mdf::config {

inline constexpr uint32_t kLoopHz = 1000U;
inline constexpr uint32_t kControlHz = 100U;
inline constexpr uint32_t kUpdateHz = 10U;
inline constexpr uint32_t kControlDiv = kLoopHz / kControlHz;
inline constexpr uint32_t kUpdatePeriodMs = 1000U / kUpdateHz;
inline constexpr size_t kImuBatchSize = 8U;

// Doppler search band (keep kDopplerBandFmaxHz below Nyquist).
inline constexpr float kDopplerBandFminHz = 30.0f;
inline constexpr float kDopplerBandFmaxHz = 4500.0f;
inline constexpr float kDopplerMinSnrDb = 8.0f;
inline constexpr float kDopplerMinAmpV = 0.02f;

inline constexpr uint32_t kRadarFaultMs = 1500U;
inline constexpr uint32_t kDisplayReinitBackoffMs = 1000U;

} // namespace mdf::config
