#include "zephyr_i2c_bus.hpp"

#include <array>
#include <cerrno>
#include <cstring>

#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

namespace mdf::zephyr_hal {

static_assert(!IS_ENABLED(CONFIG_SMP),
              "ZephyrI2cBus::recover() k_sched_lock assumes single-core RP2350 build");

ZephyrI2cBus::ZephyrI2cBus(const struct device* dev, uint32_t baud_hz,
                           const I2cRecoveryPins& recovery_pins) noexcept
    : dev_(dev), baud_hz_(baud_hz), recovery_pins_(recovery_pins)
{
}

void ZephyrI2cBus::recover() noexcept
{
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        return;
    }

    // DesignWare I2C has no generic recovery callback on RP2350, so pulse up to
    // 9 open-drain SCL clocks + STOP on GPIO before rebinding pinctrl to I2C.
    bool bus_cleared = false;
    if (recovery_pins_.pcfg != nullptr && gpio_is_ready_dt(&recovery_pins_.sda) &&
        gpio_is_ready_dt(&recovery_pins_.scl)) {
        // Brief sched lock (<100 us) protects shared gpio0 single_ended_mask across
        // mdf_control (i2c0) and mdf_display (i2c1) threads without blocking ADC ISRs.
        k_sched_lock();
        const int sda_cfg_rc = gpio_pin_configure_dt(
            &recovery_pins_.sda, GPIO_INPUT | GPIO_PULL_UP);
        const int scl_cfg_rc = gpio_pin_configure_dt(
            &recovery_pins_.scl, GPIO_OUTPUT_HIGH | GPIO_OPEN_DRAIN | GPIO_PULL_UP);
        if (sda_cfg_rc == 0 && scl_cfg_rc == 0) {
            for (int pulse = 0; pulse < 9; ++pulse) {
                if (gpio_pin_get_dt(&recovery_pins_.sda) > 0) {
                    break;
                }
                (void)gpio_pin_set_dt(&recovery_pins_.scl, 0);
                k_busy_wait(5U);
                (void)gpio_pin_set_dt(&recovery_pins_.scl, 1);
                k_busy_wait(5U);
            }
            // Pull SCL low first before driving SDA low so STOP never begins with a bogus START.
            (void)gpio_pin_set_dt(&recovery_pins_.scl, 0);
            k_busy_wait(5U);
            if (gpio_pin_configure_dt(
                    &recovery_pins_.sda, GPIO_OUTPUT_LOW | GPIO_OPEN_DRAIN | GPIO_PULL_UP) == 0) {
                (void)gpio_pin_set_dt(&recovery_pins_.sda, 0);
                k_busy_wait(5U);
                (void)gpio_pin_set_dt(&recovery_pins_.scl, 1);
                k_busy_wait(5U);
                (void)gpio_pin_set_dt(&recovery_pins_.sda, 1);
                k_busy_wait(5U);
            }
            (void)gpio_pin_configure_dt(&recovery_pins_.sda, GPIO_INPUT | GPIO_PULL_UP);
            bus_cleared = (gpio_pin_get_dt(&recovery_pins_.sda) > 0);
        }
        if (pinctrl_apply_state(recovery_pins_.pcfg, PINCTRL_STATE_DEFAULT) != 0) {
            bus_cleared = false;
        }
        k_sched_unlock();
    }

    const uint32_t speed = (baud_hz_ >= 400000U) ? I2C_SPEED_FAST : I2C_SPEED_STANDARD;
    const int cfg_rc = i2c_configure(dev_, I2C_MODE_CONTROLLER | I2C_SPEED_SET(speed));
    if (bus_cleared && cfg_rc == 0) {
        ++n_recovers_;
    }
}

bool ZephyrI2cBus::isBusFault(int rc) const noexcept
{
    if (rc == -ETIME || rc == -ETIMEDOUT || rc == -EBUSY) {
        return true;
    }
    if (recovery_pins_.pcfg != nullptr) {
        if (gpio_is_ready_dt(&recovery_pins_.sda) && gpio_pin_get_dt(&recovery_pins_.sda) == 0) {
            return true;
        }
        if (gpio_is_ready_dt(&recovery_pins_.scl) && gpio_pin_get_dt(&recovery_pins_.scl) == 0) {
            return true;
        }
    }
    return false;
}

bool ZephyrI2cBus::transferOnce(uint8_t addr, std::span<const uint8_t> w,
                                std::span<uint8_t> r, int& rc_out) noexcept
{
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        rc_out = -ENODEV;
        return false;
    }
    int rc = -EINVAL;
    if (!w.empty() && !r.empty()) {
        rc = i2c_write_read(dev_, addr, w.data(), w.size(), r.data(), r.size());
    } else if (!w.empty()) {
        rc = i2c_write(dev_, w.data(), w.size(), addr);
    } else if (!r.empty()) {
        rc = i2c_read(dev_, r.data(), r.size(), addr);
    }
    rc_out = rc;
    return rc == 0;
}

void ZephyrI2cBus::recordResult(bool ok) noexcept
{
    if (!ok) {
        ++n_errors_;
        ++consecutive_fail_;
    } else {
        consecutive_fail_ = 0U;
    }

    if (consecutive_fail_ > kMaxConsecutiveFailures) {
        broken_ = true;
    } else if (consecutive_fail_ == 0U) {
        broken_ = false;
    }
}

bool ZephyrI2cBus::attempt(uint8_t addr, std::span<const uint8_t> w, std::span<uint8_t> r,
                           bool allow_retry) noexcept
{
    int rc = 0;
    bool ok = transferOnce(addr, w, r, rc);
    if (!ok) {
        recordResult(false);
        if (isBusFault(rc)) {
            recover();
        }
        if (allow_retry) {
            ok = transferOnce(addr, w, r, rc);
            recordResult(ok);
        }
    } else {
        recordResult(true);
    }
    return ok;
}

bool ZephyrI2cBus::writeReg(uint8_t addr, uint8_t reg, std::span<const uint8_t> data) noexcept
{
    std::array<uint8_t, 64> buf{};
    if (data.size() > buf.size() - 1U) {
        return false;
    }
    buf[0] = reg;
    if (!data.empty()) {
        std::memcpy(buf.data() + 1U, data.data(), data.size());
    }
    return attempt(addr, std::span<const uint8_t>(buf.data(), data.size() + 1U), {}, true);
}

bool ZephyrI2cBus::readReg(uint8_t addr, uint8_t reg, std::span<uint8_t> out) noexcept
{
    return attempt(addr, std::span<const uint8_t>(&reg, 1U), out, true);
}

bool ZephyrI2cBus::readBurstNoRetry(uint8_t addr, uint8_t reg, std::span<uint8_t> out) noexcept
{
    return attempt(addr, std::span<const uint8_t>(&reg, 1U), out, false);
}

bool ZephyrI2cBus::writeRaw(uint8_t addr, std::span<const uint8_t> data) noexcept
{
    return attempt(addr, data, {}, true);
}

bool ZephyrI2cBus::writeRawNoRetry(uint8_t addr, std::span<const uint8_t> data) noexcept
{
    return attempt(addr, data, {}, false);
}

bool ZephyrI2cBus::probe(uint8_t addr) noexcept
{
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        recordResult(false);
        return false;
    }
    uint8_t dummy = 0U;
    const int rc = i2c_read(dev_, &dummy, 1U, addr);
    if (rc != 0) {
        // DW returns -ETIME on SDA/SCL stuck lines; also verify physical bus levels before
        // treating an error as an unpopulated candidate address NACK.
        if (isBusFault(rc)) {
            recordResult(false);
            recover();
        }
        return false;
    }
    recordResult(true);
    return true;
}

} // namespace mdf::zephyr_hal
