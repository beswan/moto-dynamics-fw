/*
 * zephyr_housekeeping.hpp - Zephyr watchdog and status LED adapters.
 */
#pragma once

#include <cstdint>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>

#include "config/board_config.hpp"
#include "hal/interfaces.hpp"

namespace mdf::zephyr_hal {

class ZephyrWatchdog final : public hal::IWatchdog {
public:
    explicit ZephyrWatchdog(const struct device* dev,
                            uint32_t timeout_ms = config::kWatchdogTimeoutMs,
                            uint32_t fallback_max_ms = config::kWatchdogFallbackMaxMs) noexcept;

    [[nodiscard]] bool start() noexcept override;
    void feed() noexcept override;
    [[nodiscard]] bool isActive() const noexcept override { return channel_ >= 0; }
    [[nodiscard]] uint32_t effectiveTimeoutMs() const noexcept override
    {
        return effective_timeout_ms_;
    }

private:
    const struct device* dev_{nullptr};
    uint32_t timeout_ms_;
    uint32_t fallback_max_ms_;
    uint32_t effective_timeout_ms_{0U};
    int channel_{-1};
};

class ZephyrGpioLed final : public hal::IStatusLed {
public:
    explicit ZephyrGpioLed(struct gpio_dt_spec spec) noexcept;

    [[nodiscard]] bool init() noexcept override;
    void toggle() noexcept override;

private:
    struct gpio_dt_spec spec_;
    bool ready_{false};
};

} // namespace mdf::zephyr_hal
