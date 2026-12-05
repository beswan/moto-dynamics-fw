/*
 * lsm6ds3.hpp - LSM6DS3TR-C 6-axis IMU driver using I2C FIFO batch reads.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "core/filter.hpp"
#include "drivers/sensor_interfaces.hpp"
#include "hal/interfaces.hpp"

namespace mdf::drivers {

class Lsm6ds3Imu final : public IImuSensor {
public:
    static constexpr float kGyroScale = 17.5e-3f * core::kDegToRad;     // rad/s/LSB at +-500 dps
    static constexpr float kAccelScale = (0.122f / 1000.0f) * 9.80665f; // m/s^2/LSB at +-4 g

    explicit Lsm6ds3Imu(hal::II2cBus& bus) noexcept;

    [[nodiscard]] bool init() noexcept override;
    [[nodiscard]] std::optional<size_t> readBatch(std::span<ImuRawSample> out) noexcept override;

    [[nodiscard]] bool isHealthy() const noexcept override { return ok_; }
    void markUnhealthy() noexcept override { ok_ = false; }
    [[nodiscard]] uint32_t errorCount() const noexcept override { return n_errors_; }
    [[nodiscard]] uint8_t address() const noexcept override { return addr_; }

    [[nodiscard]] uint32_t sampleCount() const noexcept { return n_samples_; }
    [[nodiscard]] uint32_t overrunCount() const noexcept { return n_overrun_; }

private:
    [[nodiscard]] bool readByte(uint8_t reg, uint8_t& val) noexcept;
    [[nodiscard]] bool writeByte(uint8_t reg, uint8_t val) noexcept;

    hal::II2cBus& bus_;
    uint8_t addr_{0U};
    bool ok_{false};
    uint32_t n_samples_{0U};
    uint32_t n_errors_{0U};
    uint32_t n_overrun_{0U};
};

} // namespace mdf::drivers
