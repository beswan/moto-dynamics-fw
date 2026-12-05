/*
 * zephyr_i2c_bus.hpp - Zephyr I2C implementation of mdf::hal::II2cBus.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>

#include "hal/interfaces.hpp"

namespace mdf::zephyr_hal {

struct I2cRecoveryPins {
    struct gpio_dt_spec sda{};
    struct gpio_dt_spec scl{};
    const struct pinctrl_dev_config* pcfg{nullptr};
};

class ZephyrI2cBus final : public hal::II2cBus {
public:
    static constexpr uint32_t kMaxConsecutiveFailures = 5U;

    ZephyrI2cBus(const struct device* dev, uint32_t baud_hz = 400000U,
                 const I2cRecoveryPins& recovery_pins = {}) noexcept;

    [[nodiscard]] bool writeReg(uint8_t addr, uint8_t reg,
                                std::span<const uint8_t> data) noexcept override;
    [[nodiscard]] bool readReg(uint8_t addr, uint8_t reg,
                               std::span<uint8_t> out) noexcept override;
    [[nodiscard]] bool readBurstNoRetry(uint8_t addr, uint8_t reg,
                                        std::span<uint8_t> out) noexcept override;
    [[nodiscard]] bool writeRaw(uint8_t addr, std::span<const uint8_t> data) noexcept override;
    [[nodiscard]] bool writeRawNoRetry(uint8_t addr,
                                       std::span<const uint8_t> data) noexcept override;
    [[nodiscard]] bool probe(uint8_t addr) noexcept override;
    void recover() noexcept override;

    [[nodiscard]] bool isBroken() const noexcept override { return broken_; }
    [[nodiscard]] uint32_t errorCount() const noexcept override { return n_errors_; }
    [[nodiscard]] uint32_t recoverCount() const noexcept override { return n_recovers_; }

private:
    [[nodiscard]] bool isBusFault(int rc) const noexcept;
    [[nodiscard]] bool transferOnce(uint8_t addr, std::span<const uint8_t> w,
                                    std::span<uint8_t> r, int& rc_out) noexcept;
    [[nodiscard]] bool attempt(uint8_t addr, std::span<const uint8_t> w,
                               std::span<uint8_t> r, bool allow_retry) noexcept;
    void recordResult(bool ok) noexcept;

    const struct device* dev_{nullptr};
    uint32_t baud_hz_{400000U};
    I2cRecoveryPins recovery_pins_{};
    uint32_t n_errors_{0U};
    uint32_t n_recovers_{0U};
    uint32_t consecutive_fail_{0U};
    bool broken_{false};
};

} // namespace mdf::zephyr_hal
