#include "zephyr_housekeeping.hpp"

#include <zephyr/drivers/watchdog.h>
#include <zephyr/sys/printk.h>

namespace mdf::zephyr_hal {

ZephyrWatchdog::ZephyrWatchdog(const struct device* dev, uint32_t timeout_ms,
                               uint32_t fallback_max_ms) noexcept
    : dev_(dev), timeout_ms_(timeout_ms), fallback_max_ms_(fallback_max_ms)
{
}

bool ZephyrWatchdog::start() noexcept
{
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        printk("watchdog: not ready, running without it\n");
        return false;
    }

    struct wdt_timeout_cfg cfg{};
    cfg.window.min = 0U;
    cfg.window.max = timeout_ms_;
    cfg.callback = nullptr;
    cfg.flags = WDT_FLAG_RESET_SOC;

    channel_ = wdt_install_timeout(dev_, &cfg);
    if (channel_ < 0) {
        // The RP2350 WDT rounds the timeout; retry with maximum supported window.
        cfg.window.max = fallback_max_ms_;
        channel_ = wdt_install_timeout(dev_, &cfg);
    }
    if (channel_ >= 0 && wdt_setup(dev_, 0) != 0) {
        channel_ = -1;
    }
    return channel_ >= 0;
}

void ZephyrWatchdog::feed() noexcept
{
    if (channel_ >= 0 && dev_ != nullptr) {
        wdt_feed(dev_, channel_);
    }
}

ZephyrGpioLed::ZephyrGpioLed(struct gpio_dt_spec spec) noexcept : spec_(spec) {}

bool ZephyrGpioLed::init() noexcept
{
    if (!gpio_is_ready_dt(&spec_)) {
        printk("LED device not ready\n");
        ready_ = false;
        return false;
    }
    ready_ = gpio_pin_configure_dt(&spec_, GPIO_OUTPUT_INACTIVE) == 0;
    return ready_;
}

void ZephyrGpioLed::toggle() noexcept
{
    if (ready_) {
        gpio_pin_toggle_dt(&spec_);
    }
}

} // namespace mdf::zephyr_hal
