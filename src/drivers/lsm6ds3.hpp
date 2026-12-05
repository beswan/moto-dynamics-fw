/*
 * lsm6ds3.hpp - LSM6DS3TR-C / LSM6DS3 6-axis IMU driver using I2C FIFO batch reads.
 */
#pragma once

#include <array>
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
    static constexpr float kOdrHz = 833.0f;
    static constexpr float kGyroScale = 17.5e-3f * core::kDegToRad;     // rad/s/LSB at +/-500 dps
    static constexpr float kAccelScale = (0.122f / 1000.0f) * 9.80665f; // m/s^2/LSB at +/-4 g

    static constexpr uint8_t kWhoAmIPlain = 0x69U;
    static constexpr uint8_t kWhoAmITrC = 0x6AU;
    static constexpr std::array<uint8_t, 2> kDefaultCandidateAddrs{0x6AU, 0x6BU};

    explicit Lsm6ds3Imu(hal::II2cBus& bus,
                        std::array<uint8_t, 2> candidate_addrs = kDefaultCandidateAddrs) noexcept;

    [[nodiscard]] bool init() noexcept override;
    [[nodiscard]] std::optional<size_t> readBatch(
        std::span<core::ImuRawSample> out) noexcept override;

    [[nodiscard]] bool isHealthy() const noexcept override { return ok_ && !bus_.isBroken(); }
    [[nodiscard]] uint32_t sampleCount() const noexcept override { return n_samples_; }
    [[nodiscard]] uint32_t errorCount() const noexcept override { return n_errors_; }
    [[nodiscard]] uint32_t overrunCount() const noexcept override { return n_overrun_; }
    [[nodiscard]] uint8_t address() const noexcept override { return addr_; }
    [[nodiscard]] uint8_t whoAmI() const noexcept override { return who_am_i_; }
    [[nodiscard]] core::ImuScale scale() const noexcept override
    {
        return core::ImuScale{kGyroScale, kAccelScale};
    }

private:
    struct ExpectedRegs {
        uint8_t fth_lo;
        uint8_t fth_hi;
        uint8_t fifo_ctrl4;
        uint8_t ctrl1_xl;
        uint8_t ctrl4_c;
        uint8_t ctrl6_c;
    };

    [[nodiscard]] bool readByte(uint8_t reg, uint8_t& val) noexcept;
    [[nodiscard]] bool writeByte(uint8_t reg, uint8_t val) noexcept;
    [[nodiscard]] bool resyncFifo() noexcept;
    [[nodiscard]] bool verifyRegisters(const ExpectedRegs& expected, uint32_t start_errs) noexcept;

    hal::II2cBus& bus_;
    std::array<uint8_t, 2> candidate_addrs_;
    uint8_t addr_{0U};
    uint8_t who_am_i_{0U};
    bool ok_{false};
    uint32_t n_samples_{0U};
    uint32_t n_errors_{0U};
    uint32_t n_overrun_{0U};
    uint32_t consecutive_read_errors_{0U};
    uint32_t partial_only_streak_{0U};
};

} // namespace mdf::drivers
