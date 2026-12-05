/*
 * font5x7.hpp - minimal 5x7 column-major bitmap font (ASCII 0x20..0x5F plus
 * custom glyphs 0x01 = degree sign, 0x02 = middle dot).
 */
#pragma once

#include <cstdint>
#include <span>
#include <string_view>

namespace mdf::app {

class Font5x7 {
public:
    static constexpr uint8_t kFirstCode = 0x01U;
    static constexpr uint8_t kLastCode = 0x5FU;
    static constexpr int kGlyphWidth = 5;
    static constexpr int kGlyphHeight = 7;
    static constexpr char kDegreeChar = '\x01';
    static constexpr const char* kDegreeStr = "\x01";
    static constexpr char kMidDotChar = '\x02';

    /// Returns a 5-byte column bitmap view for `c`, or an empty span if unmapped.
    [[nodiscard]] static std::span<const uint8_t> glyph(char c) noexcept;

    /// Computes rendered width in pixels of the first line of `s` at integer `scale`.
    [[nodiscard]] static int textWidth(std::string_view s, int scale) noexcept;
};

} // namespace mdf::app
