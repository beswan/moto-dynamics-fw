/*
 * board_config.hpp - board-specific constants for Seeed Studio XIAO RP2350.
 *
 * Devicetree handles (i2c0, i2c1, uart0, adc, wdt0, led0) are resolved in the
 * Zephyr composition root so that configuration remains portable across hosts
 * and RTOS targets.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "config/app_config.hpp"

namespace mdf::config {

inline constexpr const char* kFirmwareName = "moto-dynamics-fw";
inline constexpr const char* kFirmwareVersion = "v0.2.1";

// External IMU: LSM6DS3TR-C / LSM6DS3 on I2C0 (D14 SDA / D13 SCL; wired to bottom pads)
inline constexpr uint32_t kImuI2cBaud = 400000U;
inline constexpr float kImuOdrHz = 833.0f;
inline constexpr std::array<uint8_t, 2> kImuCandidateAddrs{0x6AU, 0x6BU};

// Raw sensor axis -> vehicle frame mapping (x: forward, y: left, z: up)
inline constexpr std::array<std::array<float, 3>, 3> kImuAxisMap{{
    {1.0f, 0.0f, 0.0f},
    {0.0f, 1.0f, 0.0f},
    {0.0f, 0.0f, 1.0f},
}};

// OLED: SSD1306 128x64 on I2C1 (D4 SDA / D5 SCL)
inline constexpr uint32_t kOledI2cBaud = 400000U;
inline constexpr uint8_t kOledI2cAddr = 0x3CU;

// Analog Doppler front end: ADC channel 0 (GPIO26 / D0), 10 kHz, 80 ms blocks
inline constexpr uint8_t kDopplerAdcChannelId = 0U;
inline constexpr float kDopplerSampleHz = 10000.0f;
inline constexpr size_t kDopplerBlockSamples = 800U;
inline constexpr size_t kDopplerFftSize = 2048U;
inline constexpr float kDopplerAdcFullScaleV = 3.3f;
inline constexpr float kDopplerHzPerKmh = 19.49f;
inline constexpr float kDopplerMountAngleDeg = 35.0f;

static_assert(kDopplerBandFmaxHz < 0.5f * kDopplerSampleHz,
              "Doppler upper search frequency must remain strictly below Nyquist");
static_assert(kDopplerBlockSamples <= kDopplerFftSize,
              "ADC block size must not exceed FFT size");

// Digital Doppler module over UART0 (D6 TX / D7 RX, 115200 8N1)
inline constexpr uint32_t kDopplerUartBaud = 115200U;
inline constexpr float kDopplerUartUnitToKmh = 1.0f; // 3.6f for m/s, 1.609344f for mph
inline constexpr uint32_t kDopplerUartTimeoutMs = 300U;
inline constexpr uint32_t kDopplerUartAliveMs = 1000U;

// Watchdog & housekeeping
inline constexpr uint32_t kWatchdogTimeoutMs = 500U;
inline constexpr uint32_t kWatchdogFallbackMaxMs = 8000U;
inline constexpr uint32_t kDisplayAliveTimeoutMs = 1000U;
inline constexpr uint32_t kHealthPeriodMs = 1000U;
inline constexpr uint32_t kImuMaxErrorsBeforeReinit = 20U;

} // namespace mdf::config
