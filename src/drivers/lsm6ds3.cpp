#include "drivers/lsm6ds3.hpp"

#include <algorithm>
#include <array>

#include "config/board_config.hpp"

namespace mdf::drivers {

namespace {

enum Reg : uint8_t {
    kRegFifoCtrl1 = 0x06U,
    kRegFifoCtrl2 = 0x07U,
    kRegFifoCtrl3 = 0x08U,
    kRegFifoCtrl4 = 0x09U,
    kRegFifoCtrl5 = 0x0AU,
    kRegWhoAmI = 0x0FU,
    kRegCtrl1Xl = 0x10U,
    kRegCtrl2G = 0x11U,
    kRegCtrl3C = 0x12U,
    kRegCtrl4C = 0x13U,
    kRegCtrl6C = 0x15U,
    kRegFifoStatus1 = 0x3AU,
    kRegFifoData = 0x3EU,
};

inline constexpr uint8_t kWhoAmIValue = 0x69U;
inline constexpr uint8_t kCtrl1XlVal = 0x7BU;   // ODR 833 Hz, FS +/-4 g, LPF1 50 Hz
inline constexpr uint8_t kCtrl2GVal = 0x78U;    // ODR 833 Hz, FS +/-500 dps
inline constexpr uint8_t kCtrl3CVal = 0x44U;    // IF_INC, BDU
inline constexpr uint8_t kCtrl4CVal = 0x01U;    // STOP_ON_FTH
inline constexpr uint8_t kFifoCtrl5Val = 0x06U; // continuous mode
inline constexpr uint16_t kFifoDepthWords = 1536U;
inline constexpr size_t kChunkPatterns = 8U;
inline constexpr size_t kBytesPerPattern = 12U;

[[nodiscard]] int16_t decodeLe16(uint8_t lo, uint8_t hi) noexcept
{
    return static_cast<int16_t>(static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8U));
}

} // namespace

Lsm6ds3Imu::Lsm6ds3Imu(hal::II2cBus& bus) noexcept : bus_(bus) {}

bool Lsm6ds3Imu::readByte(uint8_t reg, uint8_t& val) noexcept
{
    return bus_.readReg(addr_, reg, std::span<uint8_t>(&val, 1U));
}

bool Lsm6ds3Imu::writeByte(uint8_t reg, uint8_t val) noexcept
{
    return bus_.writeReg(addr_, reg, std::span<const uint8_t>(&val, 1U));
}

bool Lsm6ds3Imu::init() noexcept
{
    addr_ = 0U;
    ok_ = false;
    n_samples_ = 0U;
    n_errors_ = 0U;
    n_overrun_ = 0U;

    for (const uint8_t candidate : config::kImuCandidateAddrs) {
        if (bus_.probe(candidate)) {
            addr_ = candidate;
            uint8_t who = 0U;
            if (readByte(kRegWhoAmI, who) && who == kWhoAmIValue) {
                ok_ = true;
                break;
            }
        }
    }
    if (!ok_) {
        addr_ = 0U;
        return false;
    }

    // Soft reset and wait for completion.
    if (!writeByte(kRegCtrl3C, 0x01U)) {
        ok_ = false;
        return false;
    }
    uint8_t ctrl3 = 0U;
    int tries = 0;
    do {
        if (!readByte(kRegCtrl3C, ctrl3)) {
            ok_ = false;
            return false;
        }
    } while ((ctrl3 & 0x01U) != 0U && ++tries < 20);

    bool ok = true;
    ok = ok && writeByte(kRegCtrl3C, kCtrl3CVal);
    ok = ok && writeByte(kRegFifoCtrl1, static_cast<uint8_t>(kFifoDepthWords & 0xFFU));
    ok = ok && writeByte(kRegFifoCtrl2, static_cast<uint8_t>((kFifoDepthWords >> 8U) & 0x0FU));
    ok = ok && writeByte(kRegFifoCtrl3, 0x00U); // no decimation
    ok = ok && writeByte(kRegFifoCtrl4, 0x00U);
    ok = ok && writeByte(kRegCtrl6C, 0x00U);    // high-performance mode
    ok = ok && writeByte(kRegCtrl4C, kCtrl4CVal);
    ok = ok && writeByte(kRegCtrl1Xl, kCtrl1XlVal);
    ok = ok && writeByte(kRegCtrl2G, kCtrl2GVal);
    ok = ok && writeByte(kRegFifoCtrl5, kFifoCtrl5Val);
    ok_ = ok;
    return ok_;
}

std::optional<size_t> Lsm6ds3Imu::readBatch(std::span<ImuRawSample> out) noexcept
{
    if (!ok_ || out.empty()) {
        return size_t{0};
    }

    std::array<uint8_t, 2> st{};
    if (!bus_.readReg(addr_, kRegFifoStatus1, st)) {
        ++n_errors_;
        return std::nullopt;
    }

    const uint16_t words =
        static_cast<uint16_t>(st[0] | (static_cast<uint16_t>(st[1] & 0x0FU) << 8U));
    if (words == 0U) {
        return size_t{0};
    }

    // Each FIFO pattern is 6 words: gyro XYZ then accel XYZ.
    size_t patterns = static_cast<size_t>(words) / 6U;
    std::array<uint8_t, kChunkPatterns * kBytesPerPattern> buf{};

    if (patterns > out.size()) {
        ++n_overrun_;
        size_t skip = patterns - out.size();
        patterns = out.size();
        while (skip > 0U) {
            const size_t chunk = std::min(skip, kChunkPatterns);
            if (!bus_.readReg(addr_, kRegFifoData,
                              std::span<uint8_t>(buf.data(), chunk * kBytesPerPattern))) {
                ++n_errors_;
                return std::nullopt;
            }
            skip -= chunk;
        }
    }

    size_t n = 0U;
    while (n < patterns) {
        const size_t chunk = std::min(patterns - n, kChunkPatterns);
        if (!bus_.readReg(addr_, kRegFifoData,
                          std::span<uint8_t>(buf.data(), chunk * kBytesPerPattern))) {
            ++n_errors_;
            return (n > 0U) ? std::optional<size_t>(n) : std::nullopt;
        }
        for (size_t k = 0U; k < chunk; ++k, ++n) {
            const uint8_t* p = buf.data() + k * kBytesPerPattern;
            for (size_t a = 0U; a < 3U; ++a) {
                out[n].gyro[a] = decodeLe16(p[a * 2U], p[a * 2U + 1U]);
                out[n].accel[a] = decodeLe16(p[6U + a * 2U], p[6U + a * 2U + 1U]);
            }
        }
    }

    n_samples_ += static_cast<uint32_t>(n);
    return n;
}

} // namespace mdf::drivers
