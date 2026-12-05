/*
 * radar_parser.hpp - line parser for digital (UART) Doppler radar modules.
 *
 * Accepts: "87.3", "V=24.2", "$RDR,87.3*7A" (strict NMEA XOR checksum on '$' sentences).
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "core/types.hpp"

namespace mdf::drivers {

class RadarFrameParser {
public:
    static constexpr size_t kLineMax = 80U;

    RadarFrameParser() noexcept = default;

    void reset() noexcept;
    /// Drops the partial line in progress (e.g. after RX ring overflow) until next delimiter.
    void discardCurrentLine() noexcept;

    /// Feeds one byte; returns converted ground speed [km/h] upon a complete valid line.
    [[nodiscard]] std::optional<float> feed(char c, float unit_to_kmh) noexcept;

    [[nodiscard]] uint32_t linesOk() const noexcept { return lines_ok_; }
    [[nodiscard]] uint32_t linesBad() const noexcept { return lines_bad_; }

private:
    [[nodiscard]] static bool verifyChecksum(std::string_view line) noexcept;

    std::array<char, kLineMax> buf_{};
    uint8_t len_{0U};
    bool discarding_{false};
    uint32_t lines_ok_{0U};
    uint32_t lines_bad_{0U};
};

} // namespace mdf::drivers
