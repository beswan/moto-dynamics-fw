#include "zephyr_i2c_bus.hpp"

#include <array>
#include <cstring>

#include <zephyr/drivers/i2c.h>

namespace mdf::zephyr_hal {

ZephyrI2cBus::ZephyrI2cBus(const struct device* dev) noexcept : dev_(dev) {}

void ZephyrI2cBus::recover() noexcept
{
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        return;
    }
    if (i2c_recover_bus(dev_) == 0) {
        ++n_recovers_;
    }
}

bool ZephyrI2cBus::transferOnce(uint8_t addr, std::span<const uint8_t> w,
                                std::span<uint8_t> r) noexcept
{
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        return false;
    }
    int rc = -1;
    if (!w.empty() && !r.empty()) {
        rc = i2c_write_read(dev_, addr, w.data(), w.size(), r.data(), r.size());
    } else if (!w.empty()) {
        rc = i2c_write(dev_, w.data(), w.size(), addr);
    } else if (!r.empty()) {
        rc = i2c_read(dev_, r.data(), r.size(), addr);
    }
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
    bool ok = transferOnce(addr, w, r);
    if (!ok) {
        ++n_errors_;
        ++consecutive_fail_;
        recover();
        if (allow_retry) {
            ok = transferOnce(addr, w, r);
            if (!ok) {
                ++consecutive_fail_;
            } else {
                consecutive_fail_ = 0U;
            }
        }
    } else {
        consecutive_fail_ = 0U;
    }

    if (consecutive_fail_ > kMaxConsecutiveFailures) {
        broken_ = true;
    } else if (consecutive_fail_ == 0U) {
        broken_ = false;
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

bool ZephyrI2cBus::probe(uint8_t addr) noexcept
{
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        recordResult(false);
        return false;
    }
    const uint8_t probe_byte = 0U;
    if (i2c_write(dev_, &probe_byte, 1U, addr) != 0) {
        recover();
        return false;
    }
    recordResult(true);
    return true;
}

} // namespace mdf::zephyr_hal
