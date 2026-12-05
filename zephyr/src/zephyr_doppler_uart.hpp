/*
 * zephyr_doppler_uart.hpp - interrupt-driven UART Doppler radar sensor adapter.
 */
#pragma once

#include <atomic>
#include <cstdint>

#include <zephyr/device.h>

#include "config/board_config.hpp"
#include "core/filter.hpp"
#include "drivers/radar_parser.hpp"
#include "drivers/sensor_interfaces.hpp"

namespace mdf::zephyr_drivers {

class ZephyrUartDopplerSensor final : public drivers::IDopplerSensor {
public:
    ZephyrUartDopplerSensor(const struct device* uart_dev, float unit_to_kmh,
                            uint32_t timeout_ms) noexcept;

    [[nodiscard]] const char* sourceName() const noexcept override { return "uart"; }
    [[nodiscard]] bool init() noexcept override;
    void pollFast(uint32_t now_ms) noexcept override;
    [[nodiscard]] core::DopplerTickSample takeSample(uint32_t now_ms) noexcept override;

    [[nodiscard]] bool isReady() const noexcept override { return ready_; }
    [[nodiscard]] bool isHealthy() const noexcept override
    {
        return ready_ && !uart_fault_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool isAlive() const noexcept override { return alive_; }
    [[nodiscard]] uint32_t faultCount() const noexcept override
    {
        return fault_offset_ + droppedByteCount() + parser_.linesBad() +
               uart_errs_.load(std::memory_order_relaxed);
    }

    [[nodiscard]] uint32_t byteCount() const noexcept { return n_bytes_; }
    [[nodiscard]] uint32_t droppedByteCount() const noexcept
    {
        return dropped_bytes_.load(std::memory_order_relaxed);
    }

private:
    static void isrEntry(const struct device* dev, void* user_data) noexcept;
    void handleRxIsr(const struct device* dev) noexcept;

    const struct device* uart_dev_{nullptr};
    float unit_to_kmh_{1.0f};
    uint32_t timeout_ms_{config::kDopplerUartTimeoutMs};
    core::SpscRingBuffer<uint8_t, 1024U> rx_ring_{};
    drivers::RadarFrameParser parser_{};
    core::RadarMeasurement pending_{};
    std::atomic<bool> rx_overflow_{false};
    std::atomic<bool> uart_fault_{false};
    std::atomic<uint32_t> dropped_bytes_{0U};
    std::atomic<uint32_t> uart_errs_{0U};
    std::atomic<uint32_t> consecutive_rx_errs_{0U};
    bool has_pending_{false};
    bool ready_{false};
    bool seen_byte_{false};
    bool alive_{false};
    uint32_t n_bytes_{0U};
    uint32_t last_byte_ms_{0U};
    uint32_t fault_offset_{0U};
};

} // namespace mdf::zephyr_drivers
