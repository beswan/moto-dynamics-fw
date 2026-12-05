/*
 * ssd1306.hpp - SSD1306 128x64 OLED driver over I2C.
 * Translates row-major 1-bpp frame buffers into SSD1306 GDDRAM page strips with dirty-span flushing.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <span>

#include "drivers/sensor_interfaces.hpp"
#include "hal/interfaces.hpp"

namespace mdf::drivers {

class Ssd1306Display final : public IDisplay {
public:
    static constexpr size_t kWidth = core::kDisplayWidth;
    static constexpr size_t kPages = static_cast<size_t>(core::kDisplayHeight / 8);

    Ssd1306Display(hal::II2cBus& bus, uint8_t addr) noexcept;

    [[nodiscard]] size_t frameBytes() const noexcept override { return core::kDisplayFrameBytes; }
    [[nodiscard]] bool init() noexcept override;
    [[nodiscard]] bool flush(
        std::span<const uint8_t, core::kDisplayFrameBytes> row_major_fb) noexcept override;
    [[nodiscard]] uint32_t errorCount() const noexcept override
    {
        return n_err_.load(std::memory_order_relaxed);
    }

    [[nodiscard]] uint32_t flushCount() const noexcept { return n_flush_; }
    [[nodiscard]] uint32_t bytesSent() const noexcept { return n_bytes_sent_; }

private:
    [[nodiscard]] bool sendCmd(uint8_t cmd, uint8_t arg, bool has_arg) noexcept;
    static void packPageFromRowMajor(
        std::span<const uint8_t, core::kDisplayFrameBytes> row_major_fb, size_t page,
        std::span<uint8_t, kWidth> page_out) noexcept;

    hal::II2cBus& bus_;
    uint8_t addr_;
    std::array<uint8_t, core::kDisplayFrameBytes> shadow_{};
    bool shadow_valid_{false};
    uint32_t n_flush_{0U};
    std::atomic<uint32_t> n_err_{0U};
    uint32_t n_bytes_sent_{0U};
};

} // namespace mdf::drivers
