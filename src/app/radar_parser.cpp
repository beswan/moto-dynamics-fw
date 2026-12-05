#include "app/radar_parser.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>

namespace mdf::app {

void RadarFrameParser::reset() noexcept
{
    buf_.fill('\0');
    len_ = 0U;
    discarding_ = false;
    lines_ok_ = 0U;
    lines_bad_ = 0U;
}

void RadarFrameParser::discardCurrentLine() noexcept
{
    len_ = 0U;
    discarding_ = true;
}

bool RadarFrameParser::verifyChecksum(std::string_view line) noexcept
{
    if (line.empty() || line.front() != '$') {
        return true;
    }
    const size_t star = line.find('*');
    if (star == std::string_view::npos || star + 2U >= line.size()) {
        return false;
    }
    const auto h0 = static_cast<unsigned char>(line[star + 1U]);
    const auto h1 = static_cast<unsigned char>(line[star + 2U]);
    if (!std::isxdigit(h0) || !std::isxdigit(h1)) {
        return false;
    }

    uint8_t x = 0U;
    for (size_t i = 1U; i < star; ++i) {
        x ^= static_cast<uint8_t>(line[i]);
    }

    const char hex[3]{static_cast<char>(h0), static_cast<char>(h1), '\0'};
    char* end = nullptr;
    const long v = std::strtol(hex, &end, 16);
    return end == (hex + 2) && v == static_cast<long>(x);
}

std::optional<float> RadarFrameParser::feed(char c, float unit_to_kmh) noexcept
{
    if (c == '\r') {
        return std::nullopt;
    }
    if (c != '\n') {
        if (discarding_) {
            return std::nullopt;
        }
        if (len_ < kLineMax - 1U) {
            buf_[len_++] = c;
        } else {
            len_ = static_cast<uint8_t>(kLineMax); // mark overflow
        }
        return std::nullopt;
    }

    if (discarding_) {
        discarding_ = false;
        len_ = 0U;
        ++lines_bad_;
        return std::nullopt;
    }

    const uint8_t len = len_;
    len_ = 0U;
    if (len == 0U || len >= kLineMax) {
        if (len != 0U) {
            ++lines_bad_;
        }
        return std::nullopt;
    }

    buf_[len] = '\0';
    const std::string_view line(buf_.data(), len);
    if (!verifyChecksum(line)) {
        ++lines_bad_;
        return std::nullopt;
    }

    const char* q = buf_.data();
    while (*q != '\0' && !(*q >= '0' && *q <= '9') && *q != '-' && *q != '+') {
        ++q;
    }
    if (*q == '\0') {
        ++lines_bad_;
        return std::nullopt;
    }

    char* end = nullptr;
    const float v = std::strtof(q, &end);
    const float speed_kmh = v * unit_to_kmh;
    if (end == q || !std::isfinite(speed_kmh) || v < 0.0f || unit_to_kmh <= 0.0f ||
        speed_kmh > core::kMaxValidSpeedKmh) {
        ++lines_bad_;
        return std::nullopt;
    }

    ++lines_ok_;
    return speed_kmh;
}

} // namespace mdf::app
