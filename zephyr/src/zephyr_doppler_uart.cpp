#include "zephyr_doppler_uart.hpp"

#include <array>

#include <zephyr/drivers/uart.h>

namespace mdf::zephyr_drivers {

ZephyrUartDopplerSensor::ZephyrUartDopplerSensor(const struct device* uart_dev, float unit_to_kmh,
                                                 uint32_t timeout_ms) noexcept
    : uart_dev_(uart_dev), unit_to_kmh_(unit_to_kmh), timeout_ms_(timeout_ms)
{
}

bool ZephyrUartDopplerSensor::init() noexcept
{
    parser_.reset();
    rx_ring_.clear();
    pending_ = drivers::RadarMeasurement{};
    has_pending_ = false;
    seen_byte_ = false;
    alive_ = false;
    n_bytes_ = 0U;
    last_byte_ms_ = 0U;

    if (uart_dev_ == nullptr || !device_is_ready(uart_dev_)) {
        ready_ = false;
        return false;
    }

    uart_irq_callback_user_data_set(uart_dev_, &ZephyrUartDopplerSensor::isrEntry, this);
    uart_irq_rx_enable(uart_dev_);
    ready_ = true;
    return true;
}

void ZephyrUartDopplerSensor::isrEntry(const struct device* dev, void* user_data) noexcept
{
    auto* self = static_cast<ZephyrUartDopplerSensor*>(user_data);
    if (self != nullptr) {
        self->handleRxIsr(dev);
    }
}

void ZephyrUartDopplerSensor::handleRxIsr(const struct device* dev) noexcept
{
    uart_irq_update(dev);
    while (uart_irq_rx_ready(dev)) {
        std::array<uint8_t, 32> chunk{};
        const int n = uart_fifo_read(dev, chunk.data(), static_cast<int>(chunk.size()));
        if (n <= 0) {
            break;
        }
        for (int i = 0; i < n; ++i) {
            // Overflow bytes are dropped cleanly; radar lines repeat continuously.
            (void)rx_ring_.push(chunk[static_cast<size_t>(i)]);
        }
    }
}

void ZephyrUartDopplerSensor::pollFast(uint32_t now_ms) noexcept
{
    if (!ready_) {
        return;
    }
    uint8_t byte = 0U;
    while (rx_ring_.pop(byte)) {
        seen_byte_ = true;
        last_byte_ms_ = now_ms;
        ++n_bytes_;
        if (const auto kmh = parser_.feed(static_cast<char>(byte), unit_to_kmh_);
            kmh.has_value()) {
            pending_.speed_kmh = *kmh;
            pending_.valid = true;
            pending_.snr_db = 0.0f;
            pending_.t_ms = now_ms;
            has_pending_ = true;
        }
    }
}

drivers::DopplerTickSample ZephyrUartDopplerSensor::takeSample(uint32_t now_ms) noexcept
{
    drivers::DopplerTickSample out{};
    alive_ = seen_byte_ && (now_ms - last_byte_ms_) < config::kDopplerUartAliveMs;
    if (!has_pending_) {
        return out;
    }
    has_pending_ = false;
    if ((now_ms - pending_.t_ms) > timeout_ms_) {
        return out;
    }
    out.has_sample = true;
    out.measurement = pending_;
    return out;
}

} // namespace mdf::zephyr_drivers
