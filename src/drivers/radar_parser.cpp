#include "drivers/radar_parser.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace mdf::drivers {

namespace {

[[nodiscard]] std::string_view extractSpeedPayload(std::string_view line) noexcept
{
    std::string_view payload{};
    if (!line.empty() && line.front() == '$') {
        const size_t star = line.find('*');
        if (star == std::string_view::npos) {
            return {};
        }
        const std::string_view body = line.substr(0U, star);
        const size_t comma = body.find(',');
        if (comma == std::string_view::npos) {
            return {};
        }
        payload = body.substr(comma + 1U);
        const size_t next_comma = payload.find(',');
        if (next_comma != std::string_view::npos) {
            payload = payload.substr(0U, next_comma);
        }
    } else if (const size_t delim = line.find_first_of("=:");
               delim != std::string_view::npos) {
        payload = line.substr(delim + 1U);
    } else {
        payload = line;
    }

    while (!payload.empty() && (payload.front() == ' ' || payload.front() == '\t')) {
        payload.remove_prefix(1U);
    }
    return payload;
}

[[nodiscard]] bool hasValidUnitSuffix(std::string_view tail) noexcept
{
    for (const char ch : tail) {
        const auto uc = static_cast<unsigned char>(ch);
        if (ch != ' ' && ch != '\t' && ch != '/' && !std::isalpha(uc)) {
            return false;
        }
    }
    return true;
}

} // namespace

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
    if (c != '\r' && c != '\n') {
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

    const std::string_view payload = extractSpeedPayload(line);
    if (payload.empty() || payload.size() >= kLineMax) {
        ++lines_bad_;
        return std::nullopt;
    }
    const char first = payload.front();
    if (!((first >= '0' && first <= '9') || first == '+')) {
        ++lines_bad_;
        return std::nullopt;
    }

    std::array<char, kLineMax> tmp{};
    std::memcpy(tmp.data(), payload.data(), payload.size());
    tmp[payload.size()] = '\0';

    char* end = nullptr;
    const float v = std::strtof(tmp.data(), &end);
    const size_t consumed = static_cast<size_t>(end - tmp.data());
    const float speed_kmh = v * unit_to_kmh;
    if (end == tmp.data() || !hasValidUnitSuffix(payload.substr(consumed)) ||
        !std::isfinite(speed_kmh) || v < 0.0f || unit_to_kmh <= 0.0f ||
        speed_kmh > core::kMaxValidSpeedKmh) {
        ++lines_bad_;
        return std::nullopt;
    }

    ++lines_ok_;
    return speed_kmh;
}

} // namespace mdf::drivers
