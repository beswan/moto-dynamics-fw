/*
 * render.hpp - 128x64 monochrome FrameBuffer (SSD1306 page layout) and DashboardRenderer.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "app/dynamics.hpp"
#include "app/speed_tracker.hpp"
#include "core/types.hpp"

namespace mdf::app {

class FrameBuffer {
public:
    static constexpr int kWidth = core::kDisplayWidth;
    static constexpr int kHeight = core::kDisplayHeight;
    static constexpr size_t kByteSize = core::kDisplayFrameBytes;

    void clear() noexcept;
    void setPixel(int x, int y) noexcept;
    void drawHLine(int x0, int x1, int y) noexcept;
    void drawVLine(int x, int y0, int y1) noexcept;
    void drawRect(int x, int y, int w, int h) noexcept;
    void fillRect(int x, int y, int w, int h) noexcept;
    void drawText(int x, int y, std::string_view s, int scale) noexcept;

    [[nodiscard]] std::span<const uint8_t, kByteSize> bytes() const noexcept { return buf_; }

private:
    std::array<uint8_t, kByteSize> buf_{};
};

struct RenderStatus {
    bool radar_ok{false};
    bool imu_ok{false};
    bool attitude_ok{false};
    bool heartbeat{false};
};

class DashboardRenderer {
public:
    static void render(FrameBuffer& fb, const RenderStatus& st, const DynamicsOutput& dyn,
                       const SpeedSnapshot& spd) noexcept;
};

} // namespace mdf::app
