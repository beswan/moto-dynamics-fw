#include "app/render.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "app/font5x7.hpp"
#include "core/filter.hpp"

namespace mdf::app {

namespace {

void drawCenteredBar(FrameBuffer& fb, int x, int y, int w, int h, float value) noexcept
{
    if (w < 6 || h < 3) {
        return;
    }
    const int cx = x + w / 2;
    fb.drawRect(x, y, w, h);
    fb.drawVLine(cx, y, y + h - 1);

    value = core::clampValue(value, -1.0f, 1.0f);
    const int left_max = cx - (x + 1);
    const int right_max = (x + w - 2) - cx;
    if (value > 0.0f) {
        const int len =
            std::min(static_cast<int>(value * static_cast<float>(right_max)), right_max);
        if (len > 0) {
            fb.fillRect(cx + 1, y + 1, len, h - 2);
        }
    } else if (value < 0.0f) {
        const int len =
            std::min(static_cast<int>(-value * static_cast<float>(left_max)), left_max);
        if (len > 0) {
            fb.fillRect(cx - len, y + 1, len, h - 2);
        }
    }
}

void formatSigned(std::span<char> out, float v, int width, int decimals) noexcept
{
    if (out.empty()) {
        return;
    }
    float half_lsb = 0.5f;
    for (int i = 0; i < decimals; ++i) {
        half_lsb *= 0.1f;
    }
    if (std::fabs(v) < half_lsb) {
        v = 0.0f; // prevent "-0" or "-0.00"
    }
    const int n =
        std::snprintf(out.data(), out.size(), "%+*.*f", width, decimals, static_cast<double>(v));
    if (n < 0 || static_cast<size_t>(n) >= out.size()) {
        std::snprintf(out.data(), out.size(), "--");
    }
}

[[nodiscard]] const char* imuStatusLabel(const RenderStatus& st) noexcept
{
    if (!st.imu_ok) {
        return "IMU --";
    }
    return st.attitude_ok ? "IMU OK" : "IMU AL";
}

} // namespace

void FrameBuffer::drawHLine(int x0, int x1, int y) noexcept
{
    for (int x = x0; x <= x1; ++x) {
        setPixel(x, y);
    }
}

void FrameBuffer::drawVLine(int x, int y0, int y1) noexcept
{
    for (int y = y0; y <= y1; ++y) {
        setPixel(x, y);
    }
}

void FrameBuffer::drawRect(int x, int y, int w, int h) noexcept
{
    if (w <= 0 || h <= 0) {
        return;
    }
    drawHLine(x, x + w - 1, y);
    drawHLine(x, x + w - 1, y + h - 1);
    drawVLine(x, y, y + h - 1);
    drawVLine(x + w - 1, y, y + h - 1);
}

void FrameBuffer::fillRect(int x, int y, int w, int h) noexcept
{
    for (int yy = y; yy < y + h; ++yy) {
        for (int xx = x; xx < x + w; ++xx) {
            setPixel(xx, yy);
        }
    }
}

void FrameBuffer::drawText(int x, int y, std::string_view s, int scale) noexcept
{
    if (scale <= 0) {
        return;
    }
    for (const char ch : s) {
        const auto glyph = Font5x7::glyph(ch);
        if (!glyph.empty()) {
            for (int col = 0; col < Font5x7::kGlyphWidth; ++col) {
                for (int row = 0; row < Font5x7::kGlyphHeight; ++row) {
                    if ((glyph[static_cast<size_t>(col)] & (1U << row)) != 0U) {
                        for (int dy = 0; dy < scale; ++dy) {
                            for (int dx = 0; dx < scale; ++dx) {
                                setPixel(x + col * scale + dx, y + row * scale + dy);
                            }
                        }
                    }
                }
            }
        }
        x += (Font5x7::kGlyphWidth + 1) * scale;
    }
}

void DashboardRenderer::render(FrameBuffer& fb, const RenderStatus& st, const DynamicsOutput& dyn,
                               const SpeedSnapshot& spd) noexcept
{
    fb.clear();

    // Row 0..6: status bar (zero overlap with main telemetry rows)
    fb.drawText(0, 0, st.radar_ok ? "RADAR OK" : "RADAR --", 1);
    fb.drawText(66, 0, imuStatusLabel(st), 1);
    if (st.heartbeat) {
        fb.fillRect(122, 1, 5, 5);
    }

    // Left block (y=8..37): large right-aligned 3-digit speed (scale 3: 51x21 px) + KM/H label
    std::array<char, 48> buf{};
    if (spd.valid) {
        const unsigned v = static_cast<unsigned>(spd.speed_kmh + 0.5f);
        std::snprintf(buf.data(), buf.size(), "%3u", (v > 999U) ? 999U : v);
    } else {
        std::snprintf(buf.data(), buf.size(), "--");
    }
    const std::string_view speed_sv(buf.data());
    const int sx = 64 - Font5x7::textWidth(speed_sv, 3);
    fb.drawText(sx, 8, speed_sv, 3);
    fb.drawText(20, 31, "KM/H", 1);

    const bool show_dyn = st.attitude_ok && dyn.valid;

    // Right block (y=8..41): LEAN header, roll angle, bar, and pitch/yaw-rate
    fb.drawText(74, 8, "LEAN", 1);
    if (show_dyn) {
        std::array<char, 16> deg_buf{};
        formatSigned(deg_buf, core::clampValue(dyn.roll_deg, -99.0f, 99.0f), 3, 0);
        std::snprintf(buf.data(), buf.size(), "%s%s", deg_buf.data(), Font5x7::kDegreeStr);
    } else {
        std::snprintf(buf.data(), buf.size(), "--");
    }
    fb.drawText(74, 16, buf.data(), 2);

    // Lean bar (y=30..33): +-60 deg full scale with peak marker
    {
        constexpr int bx = 74;
        constexpr int bw = 54;
        constexpr int by = 30;
        constexpr int bh = 4;
        constexpr int cx = bx + bw / 2;
        constexpr int left_max = cx - (bx + 1);
        constexpr int right_max = (bx + bw - 2) - cx;
        fb.drawRect(bx, by, bw, bh);
        fb.drawVLine(cx, by, by + bh - 1);
        const float v = core::clampValue(show_dyn ? (dyn.roll_deg / 60.0f) : 0.0f, -1.0f, 1.0f);
        if (v > 0.0f) {
            const int len =
                std::min(static_cast<int>(v * static_cast<float>(right_max)), right_max);
            if (len > 0) {
                fb.fillRect(cx + 1, by + 1, len, bh - 2);
            }
        } else if (v < 0.0f) {
            const int len =
                std::min(static_cast<int>(-v * static_cast<float>(left_max)), left_max);
            if (len > 0) {
                fb.fillRect(cx - len, by + 1, len, bh - 2);
            }
        }
        if (show_dyn && std::fabs(dyn.roll_peak_deg) > 1.0f) {
            const float peak_norm = core::clampValue(dyn.roll_peak_deg / 60.0f, -1.0f, 1.0f);
            const int peak_half = (peak_norm >= 0.0f) ? right_max : left_max;
            const int px = std::clamp(cx + static_cast<int>(peak_norm * static_cast<float>(peak_half)),
                                      bx + 1, bx + bw - 2);
            fb.drawVLine(px, by, by + bh - 1);
        }
    }

    // Pitch / yaw-rate readout (y=35..41)
    if (show_dyn) {
        std::array<char, 16> p{};
        std::array<char, 16> yw{};
        formatSigned(p, core::clampValue(dyn.pitch_deg, -99.0f, 99.0f), 3, 0);
        formatSigned(yw, core::clampValue(dyn.yaw_rate_dps, -99.0f, 99.0f), 3, 0);
        std::snprintf(buf.data(), buf.size(), "P%.3s Y%.3s", p.data(), yw.data());
    } else {
        std::snprintf(buf.data(), buf.size(), "P--- Y---");
    }
    fb.drawText(74, 35, buf.data(), 1);

    // Combined acceleration row (y=43..49)
    if (show_dyn) {
        std::array<char, 12> gbuf{};
        std::array<char, 12> dir{};
        std::array<char, 12> cbuf{};
        std::snprintf(gbuf.data(), gbuf.size(), "%.2f",
                      static_cast<double>(core::clampValue(dyn.g_mag, 0.0f, 9.99f)));
        formatSigned(dir, core::clampValue(dyn.g_dir_deg, -99.0f, 99.0f), 2, 0);
        formatSigned(cbuf, core::clampValue(dyn.g_lat, -9.99f, 9.99f), 4, 2);
        std::snprintf(buf.data(), buf.size(), "G %s %s%s C %s", gbuf.data(), dir.data(),
                      Font5x7::kDegreeStr, cbuf.data());
    } else {
        std::snprintf(buf.data(), buf.size(), "G --.- --%s C --.-", Font5x7::kDegreeStr);
    }
    fb.drawText(0, 43, buf.data(), 1);

    // Non-overlapping, unclipped acceleration bars (L: y=50..56, C: y=57..63)
    fb.drawText(0, 50, "L", 1);
    drawCenteredBar(fb, 8, 51, 120, 5, show_dyn ? (dyn.g_long / 1.5f) : 0.0f);
    fb.drawText(0, 57, "C", 1);
    drawCenteredBar(fb, 8, 58, 120, 5, show_dyn ? (dyn.g_lat / 1.5f) : 0.0f);
}

} // namespace mdf::app
