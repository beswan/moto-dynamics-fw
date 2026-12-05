/*
 * mono_bitmap.hpp - hardware-independent row-major 1-bpp monochrome bitmap.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "core/types.hpp"

namespace mdf::core {

/// Row-major 1-bpp bitmap (bit (x & 7) of byte y * (Width / 8) + (x >> 3)).
class MonoBitmap {
public:
    static constexpr int kWidth = kDisplayWidth;
    static constexpr int kHeight = kDisplayHeight;
    static constexpr size_t kStrideBytes = static_cast<size_t>(kWidth / 8);
    static constexpr size_t kByteSize = kDisplayFrameBytes;

    void clear() noexcept { data_.fill(0U); }

    void setPixel(int x, int y) noexcept
    {
        if (static_cast<unsigned>(x) < static_cast<unsigned>(kWidth) &&
            static_cast<unsigned>(y) < static_cast<unsigned>(kHeight)) {
            const size_t idx =
                static_cast<size_t>(y) * kStrideBytes + static_cast<size_t>(x >> 3);
            data_[idx] |= static_cast<uint8_t>(1U << (x & 7));
        }
    }

    [[nodiscard]] bool getPixel(int x, int y) const noexcept
    {
        if (static_cast<unsigned>(x) >= static_cast<unsigned>(kWidth) ||
            static_cast<unsigned>(y) >= static_cast<unsigned>(kHeight)) {
            return false;
        }
        const size_t idx =
            static_cast<size_t>(y) * kStrideBytes + static_cast<size_t>(x >> 3);
        return (data_[idx] & static_cast<uint8_t>(1U << (x & 7))) != 0U;
    }

    [[nodiscard]] std::span<const uint8_t, kByteSize> bytes() const noexcept { return data_; }

private:
    std::array<uint8_t, kByteSize> data_{};
};

} // namespace mdf::core
