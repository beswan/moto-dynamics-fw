#include "drivers/lsm6ds3.hpp"

#include <algorithm>
#include <array>

namespace mdf::drivers {

namespace {

enum class Reg : uint8_t {
    kFifoCtrl1 = 0x06U,
    kFifoCtrl2 = 0x07U,
    kFifoCtrl3 = 0x08U,
    kFifoCtrl4 = 0x09U,
    kFifoCtrl5 = 0x0AU,
    kWhoAmI = 0x0FU,
    kCtrl1Xl = 0x10U,
    kCtrl2G = 0x11U,
    kCtrl3C = 0x12U,
    kCtrl4C = 0x13U,
    kCtrl6C = 0x15U,
    kFifoStatus1 = 0x3AU,
    kFifoData = 0x3EU,
};

[[nodiscard]] constexpr uint8_t regAddr(Reg r) noexcept
{
    return static_cast<uint8_t>(r);
}

// Register field encodings verified against ST LSM6DS3TR-C / LSM6DSL & LSM6DS3 datasheets:
// - CTRL1_XL: ODR_XL=0111 (833 Hz), FS_XL=10 (+/-4 g, 0.122 mg/LSB).
//   On TR-C (0x6A), bit 1 (LPF1_BW_SEL)=1 selects the narrower digital LPF1 bandwidth option;
//   bit 0 (BW0_XL)=0 applies only at ODR >= 1.67 kHz.
//   On plain LSM6DS3 (0x69), CTRL4_C[7]=1 (XL_BW_SCAL_ODR) enables CTRL1_XL[1:0]=11 (50 Hz LPF).
inline constexpr uint8_t kCtrl1XlPlain = 0x7BU;
inline constexpr uint8_t kCtrl1XlTrC = 0x7AU;
// - CTRL2_G: ODR_G=0111 (833 Hz), FS_G=01 (+/-500 dps, 17.5 mdps/LSB).
inline constexpr uint8_t kCtrl2G500Dps = 0x74U;
// - CTRL3_C: BDU (bit 6) | IF_INC (bit 2).
inline constexpr uint8_t kCtrl3CVal = 0x44U;
// - FIFO_CTRL3: DEC_FIFO_GYRO=001 (no decimation), DEC_FIFO_XL=001 (no decimation).
inline constexpr uint8_t kFifoCtrl3NoDecim = 0x09U;
// - FIFO_CTRL5: ODR_FIFO=0111 (833 Hz, bits [6:3]) | FIFO_MODE=110 (continuous, bits [2:0]) on both
//   LSM6DS3TR-C (DocID030071) and plain LSM6DS3 (DocID026899 / lsm6ds3_reg.h).
inline constexpr uint8_t kFifoCtrl5Bypass = 0x00U;
inline constexpr uint8_t kFifoCtrl5Continuous833Hz = 0x3EU;
// Watermark = 768 words (128 patterns, divisible by 6; safely inside TR-C 2048-word / DS3 4096-word FIFO).
inline constexpr uint16_t kFifoWatermarkWords = 768U;

inline constexpr size_t kChunkPatterns = 8U;
inline constexpr size_t kMaxSkipPatterns = 4U;
inline constexpr size_t kBytesPerPattern = 12U;
inline constexpr uint32_t kMaxConsecutiveReadErrors = 5U;
inline constexpr uint32_t kMaxInitBusErrors = 2U;
inline constexpr uint32_t kMaxPartialOnlyStreak = 5U;

struct RegPair {
    Reg reg;
    uint8_t val;
};

[[nodiscard]] constexpr bool isSupportedWhoAmI(uint8_t who) noexcept
{
    return who == Lsm6ds3Imu::kWhoAmITrC || who == Lsm6ds3Imu::kWhoAmIPlain;
}

[[nodiscard]] int16_t decodeLe16(uint8_t lo, uint8_t hi) noexcept
{
    return static_cast<int16_t>(static_cast<uint16_t>(lo) |
                                (static_cast<uint16_t>(hi) << 8U));
}

} // namespace

Lsm6ds3Imu::Lsm6ds3Imu(hal::II2cBus& bus, std::array<uint8_t, 2> candidate_addrs) noexcept
    : bus_(bus), candidate_addrs_(candidate_addrs)
{
}

bool Lsm6ds3Imu::readByte(uint8_t reg, uint8_t& val) noexcept
{
    return bus_.readReg(addr_, reg, std::span<uint8_t>(&val, 1U));
}

bool Lsm6ds3Imu::writeByte(uint8_t reg, uint8_t val) noexcept
{
    return bus_.writeReg(addr_, reg, std::span<const uint8_t>(&val, 1U));
}

bool Lsm6ds3Imu::resyncFifo() noexcept
{
    return writeByte(regAddr(Reg::kFifoCtrl5), kFifoCtrl5Bypass) &&
           writeByte(regAddr(Reg::kFifoCtrl5), kFifoCtrl5Continuous833Hz);
}

bool Lsm6ds3Imu::verifyRegisters(const ExpectedRegs& expected, uint32_t start_errs) noexcept
{
    const std::array<RegPair, 10> checks{{
        {Reg::kFifoCtrl1, expected.fth_lo},
        {Reg::kFifoCtrl2, expected.fth_hi},
        {Reg::kFifoCtrl3, kFifoCtrl3NoDecim},
        {Reg::kFifoCtrl4, expected.fifo_ctrl4},
        {Reg::kFifoCtrl5, kFifoCtrl5Continuous833Hz},
        {Reg::kCtrl1Xl, expected.ctrl1_xl},
        {Reg::kCtrl2G, kCtrl2G500Dps},
        {Reg::kCtrl3C, kCtrl3CVal},
        {Reg::kCtrl4C, expected.ctrl4_c},
        {Reg::kCtrl6C, expected.ctrl6_c},
    }};

    for (const auto& check : checks) {
        if ((bus_.errorCount() - start_errs) >= kMaxInitBusErrors) {
            return false;
        }
        uint8_t val = 0U;
        if (!readByte(regAddr(check.reg), val) || val != check.val) {
            return false;
        }
    }
    return true;
}

bool Lsm6ds3Imu::init() noexcept
{
    addr_ = 0U;
    who_am_i_ = 0U;
    ok_ = false;
    n_samples_ = 0U;
    consecutive_read_errors_ = 0U;
    partial_only_streak_ = 0U;

    const uint32_t start_errs = bus_.errorCount();
    const auto withinBudget = [&]() noexcept {
        return (bus_.errorCount() - start_errs) < kMaxInitBusErrors;
    };

    for (const uint8_t candidate : candidate_addrs_) {
        if (!withinBudget()) {
            break;
        }
        if (bus_.probe(candidate)) {
            addr_ = candidate;
            uint8_t who = 0U;
            if (readByte(regAddr(Reg::kWhoAmI), who) && isSupportedWhoAmI(who)) {
                who_am_i_ = who;
                ok_ = true;
                break;
            }
        }
    }
    if (!ok_) {
        addr_ = 0U;
        return false;
    }

    // Soft reset with bounded bus-error budget and strictly verify completion.
    if (!withinBudget() || !writeByte(regAddr(Reg::kCtrl3C), 0x01U)) {
        ok_ = false;
        return false;
    }
    uint8_t ctrl3 = 0U;
    int tries = 0;
    do {
        if (!withinBudget() || !readByte(regAddr(Reg::kCtrl3C), ctrl3)) {
            ok_ = false;
            return false;
        }
    } while ((ctrl3 & 0x01U) != 0U && ++tries < 10);
    if ((ctrl3 & 0x01U) != 0U) {
        ok_ = false;
        return false;
    }

    const bool is_trc = (who_am_i_ == kWhoAmITrC);
    const ExpectedRegs expected{
        // LSM6DS3TR-C (DocID030071): 11-bit FTH, STOP_ON_FTH = FIFO_CTRL4[7].
        // Plain LSM6DS3 (DocID026899 / lsm6ds3_reg.h): 12-bit FTH, CTRL4_C[7]=XL_BW_SCAL_ODR | CTRL4_C[0]=STOP_ON_FTH (SIM is CTRL3_C[3]).
        .fth_lo = static_cast<uint8_t>(kFifoWatermarkWords & 0xFFU),
        .fth_hi = static_cast<uint8_t>((kFifoWatermarkWords >> 8U) & (is_trc ? 0x07U : 0x0FU)),
        .fifo_ctrl4 = static_cast<uint8_t>(is_trc ? 0x80U : 0x00U),
        .ctrl1_xl = is_trc ? kCtrl1XlTrC : kCtrl1XlPlain,
        .ctrl4_c = static_cast<uint8_t>(is_trc ? 0x00U : 0x81U),
        .ctrl6_c = 0x00U,
    };

    const std::array<RegPair, 11> writes{{
        {Reg::kFifoCtrl5, kFifoCtrl5Bypass},
        {Reg::kCtrl3C, kCtrl3CVal},
        {Reg::kFifoCtrl1, expected.fth_lo},
        {Reg::kFifoCtrl2, expected.fth_hi},
        {Reg::kFifoCtrl3, kFifoCtrl3NoDecim},
        {Reg::kFifoCtrl4, expected.fifo_ctrl4},
        {Reg::kCtrl6C, expected.ctrl6_c},
        {Reg::kCtrl4C, expected.ctrl4_c},
        {Reg::kCtrl1Xl, expected.ctrl1_xl},
        {Reg::kCtrl2G, kCtrl2G500Dps},
        {Reg::kFifoCtrl5, kFifoCtrl5Continuous833Hz},
    }};

    for (const auto& entry : writes) {
        if (!withinBudget() || !writeByte(regAddr(entry.reg), entry.val)) {
            ok_ = false;
            return false;
        }
    }

    ok_ = verifyRegisters(expected, start_errs);
    return ok_;
}

std::optional<size_t> Lsm6ds3Imu::readBatch(std::span<core::ImuRawSample> out) noexcept
{
    if (!isHealthy()) {
        return std::nullopt;
    }
    if (out.empty()) {
        return size_t{0};
    }

    std::array<uint8_t, 2> st{};
    if (!bus_.readReg(addr_, regAddr(Reg::kFifoStatus1), st)) {
        ++n_errors_;
        if (++consecutive_read_errors_ >= kMaxConsecutiveReadErrors) {
            ok_ = false;
        }
        return std::nullopt;
    }

    const uint16_t hi_mask = (who_am_i_ == kWhoAmITrC) ? 0x07U : 0x0FU;
    const uint16_t words =
        static_cast<uint16_t>(st[0] | (static_cast<uint16_t>(st[1] & hi_mask) << 8U));
    if (words == 0U) {
        consecutive_read_errors_ = 0U;
        partial_only_streak_ = 0U;
        return size_t{0};
    }

    // Floor to complete 6-word patterns; leave transient partial words untouched in FIFO so
    // interleaved gyro/accel updates complete cleanly, and resync only on sustained stalls or backlog.
    const size_t patterns = static_cast<size_t>(words) / 6U;
    if (patterns == 0U) {
        consecutive_read_errors_ = 0U;
        if (++partial_only_streak_ >= kMaxPartialOnlyStreak) {
            partial_only_streak_ = 0U;
            ++n_overrun_;
            if (!resyncFifo()) {
                ++n_errors_;
                if (++consecutive_read_errors_ >= kMaxConsecutiveReadErrors) {
                    ok_ = false;
                }
                return std::nullopt;
            }
        }
        return size_t{0};
    }

    partial_only_streak_ = 0U;
    if (patterns > (out.size() + kMaxSkipPatterns)) {
        ++n_overrun_;
        if (!resyncFifo()) {
            ++n_errors_;
            if (++consecutive_read_errors_ >= kMaxConsecutiveReadErrors) {
                ok_ = false;
            }
            return std::nullopt;
        }
        consecutive_read_errors_ = 0U;
        return size_t{0};
    }

    const size_t target = std::min(patterns, out.size());
    std::array<uint8_t, kChunkPatterns * kBytesPerPattern> buf{};

    if (patterns > out.size()) {
        ++n_overrun_;
        size_t skip = patterns - out.size();
        while (skip > 0U) {
            const size_t chunk = std::min(skip, kChunkPatterns);
            if (!bus_.readBurstNoRetry(addr_, regAddr(Reg::kFifoData),
                                       std::span<uint8_t>(buf.data(), chunk * kBytesPerPattern))) {
                ++n_errors_;
                if (++consecutive_read_errors_ >= kMaxConsecutiveReadErrors) {
                    ok_ = false;
                }
                (void)resyncFifo();
                return std::nullopt;
            }
            skip -= chunk;
        }
    }

    size_t n = 0U;
    while (n < target) {
        const size_t chunk = std::min(target - n, kChunkPatterns);
        if (!bus_.readBurstNoRetry(addr_, regAddr(Reg::kFifoData),
                                   std::span<uint8_t>(buf.data(), chunk * kBytesPerPattern))) {
            ++n_errors_;
            if (++consecutive_read_errors_ >= kMaxConsecutiveReadErrors) {
                ok_ = false;
            }
            (void)resyncFifo();
            n_samples_ += static_cast<uint32_t>(n);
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

    consecutive_read_errors_ = 0U;
    n_samples_ += static_cast<uint32_t>(n);
    return n;
}

} // namespace mdf::drivers
