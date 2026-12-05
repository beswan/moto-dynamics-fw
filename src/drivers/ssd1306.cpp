#include "drivers/ssd1306.hpp"

#include <algorithm>
#include <array>
#include <cstring>

namespace mdf::drivers {

namespace {

inline constexpr uint8_t kControlCmd = 0x00U;
inline constexpr uint8_t kControlData = 0x40U;
inline constexpr size_t kMaxChunk = 32U;

struct InitStep {
    uint8_t cmd;
    uint8_t arg;
    bool has_arg;
};

inline constexpr std::array<InitStep, 17> kInitSequence{{
    {0xAEU, 0x00U, false}, // display off
    {0xD5U, 0x80U, true},  // clock divide
    {0xA8U, 0x3FU, true},  // multiplex 64
    {0xD3U, 0x00U, true},  // display offset 0
    {0x40U, 0x00U, false}, // start line 0
    {0x8DU, 0x14U, true},  // charge pump on
    {0x20U, 0x02U, true},  // page addressing mode
    {0xA1U, 0x00U, false}, // segment remap
    {0xC8U, 0x00U, false}, // COM scan direction remapped
    {0xDAU, 0x12U, true},  // COM pins for 128x64
    {0x81U, 0xCFU, true},  // contrast
    {0xD9U, 0xF1U, true},  // pre-charge period
    {0xDBU, 0x40U, true},  // VCOMH
    {0xA4U, 0x00U, false}, // display follows RAM
    {0xA6U, 0x00U, false}, // normal (not inverted)
    {0x2EU, 0x00U, false}, // deactivate scroll
    {0xAFU, 0x00U, false}, // display on
}};

} // namespace

Ssd1306Display::Ssd1306Display(hal::II2cBus& bus, uint8_t addr) noexcept
    : bus_(bus), addr_(addr)
{
}

bool Ssd1306Display::sendCmd(uint8_t cmd, uint8_t arg, bool has_arg) noexcept
{
    const std::array<uint8_t, 3> buf{kControlCmd, cmd, arg};
    return bus_.writeRaw(addr_, std::span<const uint8_t>(buf.data(), has_arg ? 3U : 2U));
}

bool Ssd1306Display::init() noexcept
{
    shadow_valid_ = false;
    for (const auto& step : kInitSequence) {
        if (!sendCmd(step.cmd, step.arg, step.has_arg)) {
            ++n_err_;
            return false;
        }
    }
    return true;
}

bool Ssd1306Display::flush(std::span<const uint8_t> fb) noexcept
{
    if (fb.size() != core::kDisplayFrameBytes) {
        ++n_err_;
        return false;
    }

    for (size_t p = 0U; p < kPages; ++p) {
        const uint8_t* row = fb.data() + p * kWidth;
        uint8_t* sh = shadow_.data() + p * kWidth;
        if (shadow_valid_ && std::memcmp(row, sh, kWidth) == 0) {
            continue;
        }

        size_t c0 = 0U;
        size_t c1 = kWidth - 1U;
        if (shadow_valid_) {
            while (c0 <= c1 && row[c0] == sh[c0]) {
                ++c0;
            }
            if (c0 > c1) {
                continue;
            }
            while (c1 > c0 && row[c1] == sh[c1]) {
                --c1;
            }
        }

        const std::array<uint8_t, 4> addr_cmd{
            kControlCmd,
            static_cast<uint8_t>(0xB0U | p),
            static_cast<uint8_t>(0x00U | (c0 & 0x0FU)),
            static_cast<uint8_t>(0x10U | (c0 >> 4U)),
        };
        if (!bus_.writeRaw(addr_, addr_cmd)) {
            ++n_err_;
            shadow_valid_ = false;
            return false;
        }
        n_bytes_sent_ += static_cast<uint32_t>(addr_cmd.size());

        for (size_t c = c0; c <= c1;) {
            const size_t n = std::min(c1 - c + 1U, kMaxChunk);
            std::array<uint8_t, kMaxChunk + 1U> buf{};
            buf[0] = kControlData;
            std::memcpy(buf.data() + 1U, row + c, n);
            if (!bus_.writeRaw(addr_, std::span<const uint8_t>(buf.data(), n + 1U))) {
                ++n_err_;
                shadow_valid_ = false;
                return false;
            }
            n_bytes_sent_ += static_cast<uint32_t>(n + 1U);
            c += n;
        }

        std::memcpy(sh, row, kWidth);
    }

    shadow_valid_ = true;
    ++n_flush_;
    return true;
}

} // namespace mdf::drivers
