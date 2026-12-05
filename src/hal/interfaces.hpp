/*
 * interfaces.hpp - hardware abstraction interfaces (HAL).
 */
#pragma once

#include <cstdint>
#include <span>

namespace mdf::hal {

/// Abstract bidirectional I2C bus with health accounting and recovery.
/// Threading contract: each bus instance is owned by a single client thread (or externally synchronized).
class II2cBus {
public:
    virtual ~II2cBus() = default;

    II2cBus(const II2cBus&) = delete;
    II2cBus& operator=(const II2cBus&) = delete;
    II2cBus(II2cBus&&) = delete;
    II2cBus& operator=(II2cBus&&) = delete;

    [[nodiscard]] virtual bool writeReg(uint8_t addr, uint8_t reg,
                                        std::span<const uint8_t> data) noexcept = 0;
    [[nodiscard]] virtual bool readReg(uint8_t addr, uint8_t reg,
                                       std::span<uint8_t> out) noexcept = 0;
    /// Non-idempotent streaming register read (e.g. FIFO_DATA): never retried automatically.
    [[nodiscard]] virtual bool readBurstNoRetry(uint8_t addr, uint8_t reg,
                                                std::span<uint8_t> out) noexcept = 0;
    [[nodiscard]] virtual bool writeRaw(uint8_t addr,
                                        std::span<const uint8_t> data) noexcept = 0;
    /// Non-idempotent raw write (e.g. sequential display RAM chunks): never retried automatically.
    [[nodiscard]] virtual bool writeRawNoRetry(uint8_t addr,
                                               std::span<const uint8_t> data) noexcept = 0;
    /// Non-destructive 1-byte read discovery check; NACK on unpopulated addresses is normal
    /// and excluded from errorCount().
    [[nodiscard]] virtual bool probe(uint8_t addr) noexcept = 0;
    virtual void recover() noexcept = 0;

    [[nodiscard]] virtual bool isBroken() const noexcept = 0;
    [[nodiscard]] virtual uint32_t errorCount() const noexcept = 0;
    [[nodiscard]] virtual uint32_t recoverCount() const noexcept = 0;

protected:
    II2cBus() = default;
};

/// Abstract hardware watchdog interface.
class IWatchdog {
public:
    virtual ~IWatchdog() = default;

    IWatchdog(const IWatchdog&) = delete;
    IWatchdog& operator=(const IWatchdog&) = delete;
    IWatchdog(IWatchdog&&) = delete;
    IWatchdog& operator=(IWatchdog&&) = delete;

    [[nodiscard]] virtual bool start() noexcept = 0;
    virtual void feed() noexcept = 0;
    [[nodiscard]] virtual bool isActive() const noexcept = 0;
    [[nodiscard]] virtual uint32_t effectiveTimeoutMs() const noexcept { return 0U; }

protected:
    IWatchdog() = default;
};

/// Abstract status indicator LED.
class IStatusLed {
public:
    virtual ~IStatusLed() = default;

    IStatusLed(const IStatusLed&) = delete;
    IStatusLed& operator=(const IStatusLed&) = delete;
    IStatusLed(IStatusLed&&) = delete;
    IStatusLed& operator=(IStatusLed&&) = delete;

    [[nodiscard]] virtual bool init() noexcept = 0;
    virtual void toggle() noexcept = 0;

protected:
    IStatusLed() = default;
};

} // namespace mdf::hal
