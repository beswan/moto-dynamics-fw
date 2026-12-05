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
    if (channel_ >= 0) {
        return true;
    }
    if (dev_ == nullptr || !device_is_ready(dev_)) {
        printk("watchdog: not ready, running without it\n");
        return false;
    }

    struct wdt_timeout_cfg cfg{};
    cfg.window.min = 0U;
    cfg.window.max = timeout_ms_;
    cfg.callback = nullptr;
    cfg.flags = WDT_FLAG_RESET_SOC;

    int ch = wdt_install_timeout(dev_, &cfg);
    if (ch < 0) {
        // Fall back to maximum configured window if the watchdog driver rejects timeout_ms_.
        cfg.window.max = fallback_max_ms_;
        ch = wdt_install_timeout(dev_, &cfg);
    }
    if (ch < 0) {
        printk("watchdog: timeout install failed\n");
        return false;
    }
    if (wdt_setup(dev_, 0) != 0) {
        printk("watchdog: setup failed\n");
        return false;
    }
    effective_timeout_ms_ = cfg.window.max;
    channel_ = ch;
    return true;
}

void ZephyrWatchdog::feed() noexcept
{
    if (channel_ >= 0 && dev_ != nullptr) {
        (void)wdt_feed(dev_, channel_);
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
