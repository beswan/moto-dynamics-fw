/*
 * render.hpp - hardware-agnostic 128x64 monochrome FrameBuffer and DashboardRenderer.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "app/dynamics.hpp"
#include "app/speed_tracker.hpp"
#include "core/mono_bitmap.hpp"

namespace mdf::app {

class FrameBuffer {
public:
    static constexpr int kWidth = core::MonoBitmap::kWidth;
    static constexpr int kHeight = core::MonoBitmap::kHeight;
    static constexpr size_t kByteSize = core::MonoBitmap::kByteSize;

    void clear() noexcept { bitmap_.clear(); }
    void setPixel(int x, int y) noexcept { bitmap_.setPixel(x, y); }
    [[nodiscard]] bool getPixel(int x, int y) const noexcept { return bitmap_.getPixel(x, y); }
    void drawHLine(int x0, int x1, int y) noexcept;
    void drawVLine(int x, int y0, int y1) noexcept;
    void drawRect(int x, int y, int w, int h) noexcept;
    void fillRect(int x, int y, int w, int h) noexcept;
    void drawText(int x, int y, std::string_view s, int scale) noexcept;

    [[nodiscard]] std::span<const uint8_t, kByteSize> bytes() const noexcept
    {
        return bitmap_.bytes();
    }

private:
    core::MonoBitmap bitmap_{};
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
