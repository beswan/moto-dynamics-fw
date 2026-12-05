/*
 * Host unit tests for the C++20 hardware-independent modules and I2C drivers.
 * Build and run with tools/run_tests.sh (C++20 compiler).
 */
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <queue>
#include <vector>

#include "app/dynamics.hpp"
#include "app/imu_decimator.hpp"
#include "app/radar_parser.hpp"
#include "app/render.hpp"
#include "app/speed_tracker.hpp"
#include "app/telemetry.hpp"
#include "core/dsp.hpp"
#include "core/filter.hpp"
#include "drivers/analog_doppler_proc.hpp"
#include "drivers/font5x7.hpp"
#include "drivers/lsm6ds3.hpp"
#include "drivers/ssd1306.hpp"
#include "hal/interfaces.hpp"

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                                           \
    do {                                                                                      \
        ++g_checks;                                                                           \
        if (!(cond)) {                                                                        \
            ++g_failures;                                                                     \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                     \
        }                                                                                     \
    } while (false)

#define CHECK_NEAR(a, b, tol)                                                                 \
    do {                                                                                      \
        ++g_checks;                                                                           \
        const float _a = static_cast<float>(a);                                               \
        const float _b = static_cast<float>(b);                                               \
        if (std::fabs(_a - _b) > static_cast<float>(tol)) {                                   \
            ++g_failures;                                                                     \
            std::printf("  FAIL %s:%d: %s = %.4f, expected %.4f (tol %.4f)\n", __FILE__,      \
                        __LINE__, #a, static_cast<double>(_a), static_cast<double>(_b),       \
                        static_cast<double>(tol));                                            \
        }                                                                                     \
    } while (false)

uint32_t g_lcg = 12345U;
float frand() noexcept
{
    g_lcg = g_lcg * 1664525U + 1013904223U;
    return static_cast<float>((g_lcg >> 8U) & 0xFFFFU) / 65535.0f - 0.5f;
}

void genTone(std::span<uint16_t> raw, float fs, float f, float amp_v, float noise_v,
             float offset_v) noexcept
{
    for (size_t i = 0U; i < raw.size(); ++i) {
        const float v =
            offset_v +
            amp_v * std::sin(mdf::core::kTwoPi * f * static_cast<float>(i) / fs) +
            noise_v * frand();
        int s = static_cast<int>(v / 3.3f * 4095.0f);
        if (s < 0) {
            s = 0;
        }
        if (s > 4095) {
            s = 4095;
        }
        raw[i] = static_cast<uint16_t>(s);
    }
}

void testFftAndDoppler()
{
    std::printf("testFftAndDoppler\n");
    mdf::core::DopplerSpectrumEstimator estimator{};
    const auto& fft = estimator.fft();

    std::array<float, 2048> re{};
    std::array<float, 2048> im{};
    re[0] = 1.0f;
    fft.forward(re, im);
    for (size_t k = 0U; k < 2048U; k += 37U) {
        CHECK_NEAR(re[k], 1.0f, 1e-4f);
        CHECK_NEAR(im[k], 0.0f, 1e-4f);
    }

    for (size_t i = 0U; i < 2048U; ++i) {
        re[i] = std::cos(mdf::core::kTwoPi * 10.0f * static_cast<float>(i) / 2048.0f);
        im[i] = 0.0f;
    }
    fft.forward(re, im);
    CHECK_NEAR(std::sqrt(re[10] * re[10] + im[10] * im[10]), 1024.0f, 0.5f);
    CHECK(std::sqrt(re[11] * re[11] + im[11] * im[11]) < 1.0f);

    const mdf::core::DopplerBand band{30.0f, 4500.0f, 8.0f, 0.02f};
    std::array<uint16_t, 1000> raw{};
    mdf::core::DopplerResult res{};
    constexpr float fs = 10000.0f;

    constexpr std::array<float, 3> freqs{97.0f, 1234.5f, 3900.0f};
    for (const float freq : freqs) {
        genTone(raw, fs, freq, 0.5f, 0.02f, 1.65f);
        CHECK(estimator.estimate(raw, fs, 3.3f, band, res));
        CHECK_NEAR(res.freq_hz, freq, 3.0f);
        CHECK_NEAR(res.amp_v, 0.5f, 0.08f);
        CHECK(res.snr_db > 20.0f);
    }

    // Pure noise
    genTone(raw, fs, 0.0f, 0.0f, 0.2f, 1.65f);
    CHECK(!estimator.estimate(raw, fs, 3.3f, band, res));
    // Tone outside band (> 4.5 kHz)
    genTone(raw, fs, 4900.0f, 0.5f, 0.0f, 1.65f);
    CHECK(!estimator.estimate(raw, fs, 3.3f, band, res));
    // Too quiet
    genTone(raw, fs, 1000.0f, 0.005f, 0.0f, 1.65f);
    CHECK(!estimator.estimate(raw, fs, 3.3f, band, res));
    // DC only
    raw.fill(2048U);
    CHECK(!estimator.estimate(raw, fs, 3.3f, band, res));

    CHECK(!mdf::core::isAdcSaturated(raw));
    for (size_t i = 0U; i < raw.size(); ++i) {
        raw[i] = ((i % 200U) == 0U) ? 4095U : 2048U;
    }
    CHECK(!mdf::core::isAdcSaturated(raw));
    for (size_t i = 0U; i < raw.size(); ++i) {
        raw[i] = ((i % 20U) == 0U) ? 4095U : (((i % 20U) == 10U) ? 0U : 2048U);
    }
    CHECK(mdf::core::isAdcSaturated(raw));

    CHECK_NEAR(mdf::core::dopplerHzToKmh(1949.0f, 19.49f, 1.0f), 100.0f, 0.01f);
    const float cos35 = std::cos(35.0f * mdf::core::kDegToRad);
    CHECK_NEAR(mdf::core::dopplerHzToKmh(1949.0f * cos35, 19.49f, cos35), 100.0f, 0.01f);
}

void testFilterAndRingBuffer()
{
    std::printf("testFilterAndRingBuffer\n");
    mdf::core::BiquadLowPass f(6.0f, 100.0f);
    float y = 0.0f;
    for (int i = 0; i < 2000; ++i) {
        y = f.step(1.0f);
    }
    CHECK_NEAR(y, 1.0f, 1e-3f);
    f.reset(0.5f);
    y = f.step(0.5f);
    CHECK_NEAR(y, 0.5f, 1e-4f);

    CHECK_NEAR(mdf::core::median3(3.0f, 1.0f, 2.0f), 2.0f, 0.0f);
    CHECK_NEAR(mdf::core::median3(-5.0f, 100.0f, 7.0f), 7.0f, 0.0f);
    CHECK_NEAR(mdf::core::clampValue(5.0f, 0.0f, 1.0f), 1.0f, 0.0f);

    mdf::core::SpscRingBuffer<uint8_t, 4U> ring{};
    CHECK(ring.empty());
    uint8_t out = 0U;
    CHECK(!ring.pop(out));
    CHECK(ring.push(10U));
    CHECK(ring.push(20U));
    CHECK(ring.push(30U));
    CHECK(!ring.push(40U)); // Capacity - 1 = 3 usable slots
    CHECK(ring.pop(out) && out == 10U);
    CHECK(ring.push(40U));  // wraps around cleanly
    CHECK(ring.pop(out) && out == 20U);
    CHECK(ring.pop(out) && out == 30U);
    CHECK(ring.pop(out) && out == 40U);
    CHECK(ring.empty());
    CHECK(ring.push(99U));
    ring.clear();
    CHECK(ring.empty());
}

void testRadarParser()
{
    std::printf("testRadarParser\n");
    mdf::app::RadarFrameParser parser{};

    auto feedStr = [&](const char* str, float unit_to_kmh, float& val_out) {
        bool got = false;
        for (const char* c = str; *c != '\0'; ++c) {
            if (const auto res = parser.feed(*c, unit_to_kmh); res.has_value()) {
                val_out = *res;
                got = true;
            }
        }
        return got;
    };

    float v = 0.0f;
    CHECK(feedStr("87.3\n", 1.0f, v) && std::fabs(v - 87.3f) < 0.05f);
    CHECK(feedStr("V=24.2\r\n", 1.0f, v) && std::fabs(v - 24.2f) < 0.05f);

    uint8_t x = 0U;
    for (const char* c = "RDR,12.5"; *c != '\0'; ++c) {
        x ^= static_cast<uint8_t>(*c);
    }
    std::array<char, 32> nmea{};
    std::snprintf(nmea.data(), nmea.size(), "$RDR,12.5*%02X\n", x);
    CHECK(feedStr(nmea.data(), 1.0f, v) && std::fabs(v - 12.5f) < 0.05f);

    CHECK(!feedStr("$RDR,12.5*00\n", 1.0f, v));
    CHECK(feedStr("speed: 5.0 m/s\n", 3.6f, v) && std::fabs(v - 18.0f) < 0.05f);
    CHECK(!feedStr("\n\nhello\n-5\n9999\n", 1.0f, v));

    bool overflow_got = false;
    for (int i = 0; i < 200; ++i) {
        overflow_got |= parser.feed('x', 1.0f).has_value();
    }
    overflow_got |= parser.feed('\n', 1.0f).has_value();
    CHECK(!overflow_got);

    CHECK(feedStr("3\n", 1.0f, v) && std::fabs(v - 3.0f) < 0.05f);
    CHECK(parser.linesBad() == 5U);

    // Non-finite and post-conversion overflow guards
    CHECK(!feedStr("+nan\n", 1.0f, v));
    CHECK(!feedStr("+inf\n", 1.0f, v));
    CHECK(!feedStr("120.0\n", 3.6f, v)); // 432 km/h > 400 km/h
    CHECK(parser.linesBad() == 8U);
}

void feedSpeed(mdf::app::SpeedTracker& s, uint32_t& t, float kmh, bool valid, int n)
{
    for (int i = 0; i < n; ++i) {
        const mdf::drivers::RadarMeasurement m{kmh, valid, 20.0f, t};
        s.update(valid ? &m : nullptr, t, 0.1f);
        t += 100U;
    }
}

void testSpeedTracker()
{
    std::printf("testSpeedTracker\n");
    mdf::app::SpeedTracker s{};
    uint32_t t = 1000U;
    s.update(nullptr, t, 0.1f);
    CHECK(s.isValid() && s.isStationary());

    feedSpeed(s, t, 60.0f, true, 1);
    CHECK(s.isValid() && std::fabs(s.speedKmh() - 60.0f) < 0.5f);
    feedSpeed(s, t, 60.0f, true, 30);
    CHECK(s.isValid() && !s.isStationary());
    CHECK_NEAR(s.speedKmh(), 60.0f, 0.5f);

    // One glitch block
    feedSpeed(s, t, 150.0f, true, 1);
    CHECK(s.speedKmh() < 70.0f);
    feedSpeed(s, t, 60.0f, true, 5);
    CHECK_NEAR(s.speedKmh(), 60.0f, 1.0f);

    // Dropout while moving: hold for 500 ms, then report invalid
    feedSpeed(s, t, 0.0f, false, 3);
    CHECK(s.isValid());
    feedSpeed(s, t, 0.0f, false, 4);
    CHECK(!s.isValid());

    // Signal back
    feedSpeed(s, t, 60.0f, true, 10);
    CHECK(s.isValid() && !s.isStationary());

    // Braking to a stop
    for (int i = 0; i < 20; ++i) {
        feedSpeed(s, t, 60.0f - 4.0f * static_cast<float>(i), true, 1);
    }
    feedSpeed(s, t, 0.8f, true, 10);
    CHECK(s.isValid() && s.isStationary() && s.speedKmh() == 0.0f);

    // No tone at standstill remains valid
    feedSpeed(s, t, 0.0f, false, 10);
    CHECK(s.isValid() && s.isStationary());
}

mdf::app::ImuSample levelSample() noexcept
{
    return mdf::app::ImuSample{0.0f, 0.0f, mdf::app::kGravityMps2, 0.0f, 0.0f, 0.0f};
}

void runDynamics(mdf::app::DynamicsEstimator& d, const mdf::app::ImuSample& s, float v, int steps)
{
    for (int i = 0; i < steps; ++i) {
        d.update(s, v, v >= 0.0f, 0.01f);
    }
}

void testDynamicsStatic()
{
    std::printf("testDynamicsStatic\n");
    mdf::app::DynamicsEstimator d{};
    runDynamics(d, levelSample(), 0.0f, 300);
    CHECK(d.output().valid && d.output().still);
    CHECK_NEAR(d.output().roll_deg, 0.0f, 0.1f);
    CHECK_NEAR(d.output().pitch_deg, 0.0f, 0.1f);
    CHECK_NEAR(d.output().g_long, 0.0f, 0.01f);
    CHECK_NEAR(d.output().g_lat, 0.0f, 0.01f);
    CHECK_NEAR(d.output().g_mag, 1.0f, 0.02f);
    CHECK_NEAR(d.output().g_dir_deg, 0.0f, 1.0f);

    // Parked leaning 20 deg to the right
    const float phi = 20.0f * mdf::core::kDegToRad;
    const mdf::app::ImuSample leaned{0.0f, mdf::app::kGravityMps2 * std::sin(phi),
                                     mdf::app::kGravityMps2 * std::cos(phi), 0.0f, 0.0f, 0.0f};
    runDynamics(d, leaned, 0.0f, 300);
    CHECK_NEAR(d.output().roll_deg, 20.0f, 0.5f);
    CHECK_NEAR(d.output().g_mag, 1.0f, 0.02f);
    CHECK_NEAR(d.output().g_dir_deg, -20.0f, 1.0f);

    // Parked nose-up 5 deg on a slope
    const float th = 5.0f * mdf::core::kDegToRad;
    const mdf::app::ImuSample pitched{mdf::app::kGravityMps2 * std::sin(th), 0.0f,
                                      mdf::app::kGravityMps2 * std::cos(th), 0.0f, 0.0f, 0.0f};
    runDynamics(d, pitched, 0.0f, 300);
    CHECK_NEAR(d.output().pitch_deg, 5.0f, 0.5f);
    CHECK_NEAR(d.output().g_long, 0.0f, 0.02f);

    // Gyro bias learning while stationary
    mdf::app::DynamicsEstimator d2{};
    auto biased = levelSample();
    biased.p = 0.01f;
    biased.q = -0.02f;
    biased.r = 0.005f;
    runDynamics(d2, biased, 0.0f, 2000);
    CHECK_NEAR(d2.output().roll_deg, 0.0f, 0.5f);
    const auto bias = d2.gyroBias();
    CHECK_NEAR(bias[0], 0.01f, 0.002f);
    CHECK_NEAR(bias[1], -0.02f, 0.002f);
    CHECK_NEAR(bias[2], 0.005f, 0.002f);

    // Accelerometer dropout invalidates output
    const mdf::app::ImuSample zero{};
    runDynamics(d2, zero, 0.0f, 10);
    CHECK(!d2.output().valid);
}

void testDynamicsCornering()
{
    std::printf("testDynamicsCornering\n");
    const float phi = 30.0f * mdf::core::kDegToRad;
    constexpr float v = 20.0f;
    const float a_lat = mdf::app::kGravityMps2 * std::tan(phi);
    const mdf::app::ImuSample s{
        0.0f,
        0.0f,
        mdf::app::kGravityMps2 * std::cos(phi) + a_lat * std::sin(phi),
        0.0f,
        0.0f,
        a_lat / v,
    };
    mdf::app::DynamicsEstimator d{};
    runDynamics(d, s, v, 1500);
    CHECK(d.output().valid);
    CHECK_NEAR(d.output().roll_deg, 30.0f, 1.0f);
    CHECK_NEAR(d.output().g_lat, a_lat / mdf::app::kGravityMps2, 0.03f);
    CHECK_NEAR(d.output().yaw_rate_dps, (a_lat / v) * mdf::core::kRadToDeg, 0.5f);
    CHECK_NEAR(d.output().g_dir_deg, 0.0f, 1.5f);
    CHECK_NEAR(d.output().g_mag, std::cos(phi) + std::sin(phi) * std::sin(phi) / std::cos(phi),
               0.02f);

    d.updatePeaks(0.1f);
    CHECK_NEAR(d.output().roll_peak_deg, d.output().roll_deg, 0.01f);
    CHECK(d.output().g_lat_max > 0.5f);

    // Leaned left
    mdf::app::ImuSample left = s;
    left.r = -a_lat / v;
    runDynamics(d, left, v, 1500);
    CHECK_NEAR(d.output().roll_deg, -30.0f, 1.0f);

    // Accelerometer reports level during a right corner: cornering relation wins
    runDynamics(d, s, v, 1500);
    mdf::app::ImuSample false_level = s;
    false_level.ay = 0.0f;
    false_level.az = mdf::app::kGravityMps2;
    runDynamics(d, false_level, v, 1000);
    CHECK_NEAR(d.output().roll_deg, 30.0f, 1.5f);
}

int countPixels(const mdf::app::FrameBuffer& fb) noexcept
{
    int n = 0;
    for (const uint8_t byte : fb.bytes()) {
        n += __builtin_popcount(byte);
    }
    return n;
}

void testRenderAndTelemetry()
{
    std::printf("testRenderAndTelemetry\n");
    mdf::app::FrameBuffer fb{};
    const mdf::app::RenderStatus st{true, true, true};
    mdf::app::DynamicsOutput dyn{};
    dyn.valid = true;
    dyn.roll_deg = -12.0f;
    dyn.pitch_deg = 2.0f;
    dyn.yaw_rate_dps = 8.0f;
    dyn.g_long = -0.4f;
    dyn.g_lat = 0.3f;
    dyn.g_mag = 1.12f;
    dyn.g_dir_deg = -12.0f;
    mdf::app::SpeedSnapshot spd{87.0f, true, false};

    mdf::app::DashboardRenderer::render(fb, st, dyn, spd);
    const int n = countPixels(fb);
    CHECK(n > 200 && n < 4096);

    const auto bytes = fb.bytes();
    int grow = 0;
    for (int p = 5; p <= 6; ++p) {
        for (int c = 0; c < 120; ++c) {
            grow += __builtin_popcount(bytes[static_cast<size_t>(p * 128 + c)]);
        }
    }
    CHECK(grow > 30);

    int bars = 0;
    for (int p = 6; p <= 7; ++p) {
        for (int c = 8; c < 128; ++c) {
            bars += __builtin_popcount(bytes[static_cast<size_t>(p * 128 + c)]);
        }
    }
    CHECK(bars > 100);

    dyn.g_mag = 1.37f;
    dyn.g_dir_deg = 6.0f;
    mdf::app::FrameBuffer fbg{};
    mdf::app::DashboardRenderer::render(fbg, st, dyn, spd);
    CHECK(std::memcmp(fb.bytes().data(), fbg.bytes().data(), fb.bytes().size()) != 0);

    dyn.g_mag = 1.12f;
    dyn.g_dir_deg = -12.0f;
    int left = 0;
    for (int p = 1; p <= 4; ++p) {
        for (int c = 0; c < 72; ++c) {
            left += __builtin_popcount(bytes[static_cast<size_t>(p * 128 + c)]);
        }
    }
    CHECK(left > 150);

    spd.speed_kmh = 12.0f;
    mdf::app::FrameBuffer fb2{};
    mdf::app::DashboardRenderer::render(fb2, st, dyn, spd);
    CHECK(std::memcmp(fb.bytes().data(), fb2.bytes().data(), fb.bytes().size()) != 0);

    const mdf::app::RenderStatus bad{false, false, false};
    dyn.valid = false;
    spd.valid = false;
    mdf::app::DashboardRenderer::render(fb2, bad, dyn, spd);
    CHECK(countPixels(fb2) > 100);

    fb.clear();
    fb.drawText(0, 0, "A", 1);
    CHECK(countPixels(fb) == 18);
    fb.clear();
    fb.fillRect(10, 10, 4, 4);
    CHECK(countPixels(fb) == 16);
    CHECK(mdf::drivers::Font5x7::textWidth("KM/H", 1) == 23);
    CHECK(mdf::drivers::Font5x7::textWidth("999", 4) == 68);
    CHECK(!mdf::drivers::Font5x7::glyph('\x01').empty() &&
          mdf::drivers::Font5x7::glyph('\x7F').empty());

    std::array<char, 96> csv{};
    const size_t len = mdf::app::TelemetryFormatter::formatCsvLine(
        csv, 1234U, mdf::app::SpeedSnapshot{65.4f, true, false}, dyn, 18.5f);
    CHECK(len > 10U && std::strncmp(csv.data(), "1234,65.4,1,", 12U) == 0);
}

void testImuDecimatorAndAnalogProcessor()
{
    std::printf("testImuDecimatorAndAnalogProcessor\n");
    constexpr mdf::app::ImuDecimator::AxisMap swapped{{
        {0.0f, -1.0f, 0.0f},
        {1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
    }};
    mdf::app::ImuDecimator dec(swapped);
    CHECK(!dec.pop().has_value());

    const int16_t one_g_lsb =
        static_cast<int16_t>(mdf::app::kGravityMps2 / mdf::drivers::Lsm6ds3Imu::kAccelScale);
    for (int tick = 0; tick < 4; ++tick) {
        const mdf::drivers::ImuRawSample spike{
            {0, 0, 0},
            {static_cast<int16_t>(tick == 3 ? 25000 : 1000), 0, one_g_lsb},
        };
        dec.push(spike);
        const auto s = dec.pop();
        CHECK(s.has_value());
        if (tick == 3 && s.has_value()) {
            // Median-of-3 across ticks rejects the single-tick spike on accel[0] -> ay.
            const float expected_ay = 1000.0f * mdf::drivers::Lsm6ds3Imu::kAccelScale;
            CHECK_NEAR(s->ay, expected_ay, 0.05f);
            CHECK_NEAR(s->az, mdf::app::kGravityMps2, 0.05f);
        }
    }

    mdf::drivers::AnalogDopplerProcessor proc(mdf::drivers::AnalogDopplerConfig{
        .fs_hz = 10000.0f,
        .full_scale_v = 3.3f,
        .hz_per_kmh = 19.49f,
        .mount_angle_deg = 35.0f,
        .band = mdf::core::DopplerBand{30.0f, 4500.0f, 8.0f, 0.02f},
    });
    std::array<uint16_t, 1000> samples{};
    samples.fill(2048U);
    const auto dead_meas = proc.processBlock(samples, 500U);
    CHECK(!dead_meas.valid && !proc.isAlive() && proc.deadCount() == 1U);

    const float target_hz = 19.49f * 100.0f * std::cos(35.0f * mdf::core::kDegToRad);
    genTone(samples, 10000.0f, target_hz, 0.5f, 0.01f, 1.65f);
    const auto live_meas = proc.processBlock(samples, 600U);
    CHECK(live_meas.valid && proc.isAlive() && proc.validCount() == 1U);
    CHECK_NEAR(live_meas.speed_kmh, 100.0f, 1.0f);
}

class MockI2cBus final : public mdf::hal::II2cBus {
public:
    struct WriteRecord {
        uint8_t addr{0U};
        std::vector<uint8_t> data{};
    };

    uint8_t imu_addr{0x6BU};
    std::array<uint8_t, 256> regs{};
    std::queue<std::vector<uint8_t>> fifo_reads{};
    std::vector<WriteRecord> raw_writes{};
    int fail_after_ops{-1};
    int total_ops{0};
    bool force_fail{false};

    bool writeReg(uint8_t addr, uint8_t reg, std::span<const uint8_t> data) noexcept override
    {
        if (!checkAllowed(addr)) {
            return false;
        }
        if (data.size() == 1U) {
            uint8_t val = data[0];
            if (reg == 0x12U && (val & 0x01U) != 0U) {
                val &= static_cast<uint8_t>(~0x01U); // self-clearing SW reset bit
            }
            regs[reg] = val;
        }
        return true;
    }

    bool readReg(uint8_t addr, uint8_t reg, std::span<uint8_t> out) noexcept override
    {
        if (!checkAllowed(addr)) {
            return false;
        }
        if (reg == 0x3EU && !fifo_reads.empty()) {
            const auto& pkt = fifo_reads.front();
            for (size_t i = 0U; i < out.size() && i < pkt.size(); ++i) {
                out[i] = pkt[i];
            }
            fifo_reads.pop();
            return true;
        }
        for (size_t i = 0U; i < out.size(); ++i) {
            out[i] = regs[(reg + i) & 0xFFU];
        }
        return true;
    }

    bool writeRaw(uint8_t addr, std::span<const uint8_t> data) noexcept override
    {
        if (!checkAllowed(addr)) {
            return false;
        }
        raw_writes.push_back(WriteRecord{addr, std::vector<uint8_t>(data.begin(), data.end())});
        return true;
    }

    bool probe(uint8_t addr) noexcept override { return !force_fail && addr == imu_addr; }
    void recover() noexcept override { ++n_recovers_; }
    bool isBroken() const noexcept override { return false; }
    uint32_t errorCount() const noexcept override { return n_errors_; }
    uint32_t recoverCount() const noexcept override { return n_recovers_; }

private:
    bool checkAllowed(uint8_t addr) noexcept
    {
        ++total_ops;
        if (force_fail || (fail_after_ops >= 0 && total_ops > fail_after_ops)) {
            ++n_errors_;
            return false;
        }
        return addr == imu_addr || addr == 0x3CU;
    }

    uint32_t n_errors_{0U};
    uint32_t n_recovers_{0U};
};

void testMockedDrivers()
{
    std::printf("testMockedDrivers\n");

    // Test Lsm6ds3Imu init on alternate 0x6B address + FIFO read + overrun + bus error
    MockI2cBus imu_bus{};
    imu_bus.imu_addr = 0x6BU;
    imu_bus.regs[0x0FU] = 0x69U; // WHO_AM_I
    mdf::drivers::Lsm6ds3Imu imu(imu_bus);
    CHECK(imu.init());
    CHECK(imu.isHealthy() && imu.address() == 0x6BU);
    CHECK(imu_bus.regs[0x10U] == 0x7BU); // CTRL1_XL configured
    CHECK(imu_bus.regs[0x11U] == 0x78U); // CTRL2_G configured

    // Push 3 patterns (18 words) when caller requests 2 -> skips 1 oldest pattern, reads 2
    imu_bus.regs[0x3AU] = 18U;
    imu_bus.regs[0x3BU] = 0U;
    auto makePattern = [](int16_t gx, int16_t az) {
        std::vector<uint8_t> p(12U, 0U);
        p[0] = static_cast<uint8_t>(gx & 0xFF);
        p[1] = static_cast<uint8_t>((gx >> 8) & 0xFF);
        p[10] = static_cast<uint8_t>(az & 0xFF);
        p[11] = static_cast<uint8_t>((az >> 8) & 0xFF);
        return p;
    };
    imu_bus.fifo_reads.push(makePattern(100, 1000)); // skipped oldest
    auto kept = makePattern(250, 8192);
    auto second = makePattern(-40, 8190);
    kept.insert(kept.end(), second.begin(), second.end());
    imu_bus.fifo_reads.push(std::move(kept));

    std::array<mdf::drivers::ImuRawSample, 2> batch{};
    const auto count = imu.readBatch(batch);
    CHECK(count.has_value() && *count == 2U);
    CHECK(imu.overrunCount() == 1U && imu.sampleCount() == 2U);
    CHECK(batch[0].gyro[0] == 250 && batch[0].accel[2] == 8192);
    CHECK(batch[1].gyro[0] == -40 && batch[1].accel[2] == 8190);

    imu_bus.force_fail = true;
    CHECK(!imu.readBatch(batch).has_value());
    CHECK(imu.errorCount() == 1U);

    // Test Ssd1306Display dirty-page/dirty-column flushing & error cache invalidation
    MockI2cBus oled_bus{};
    mdf::drivers::Ssd1306Display oled(oled_bus, 0x3CU);
    CHECK(oled.init());
    CHECK(oled_bus.raw_writes.size() == 17U);

    oled_bus.raw_writes.clear();
    mdf::app::FrameBuffer fb{};
    fb.clear();
    CHECK(oled.flush(fb.bytes()));
    const uint32_t first_bytes = oled.bytesSent();
    CHECK(first_bytes == 8U * (4U + 4U * 33U));

    // Identical flush transmits zero bytes
    CHECK(oled.flush(fb.bytes()));
    CHECK(oled.bytesSent() == first_bytes);

    // Single pixel flip sends only 1 address command (4 B) + 1 data byte chunk (2 B) = 6 B
    fb.setPixel(15, 16);
    CHECK(oled.flush(fb.bytes()));
    CHECK(oled.bytesSent() == first_bytes + 6U);

    // Failed flush invalidates cache so next flush repaints all 8 pages
    oled_bus.force_fail = true;
    fb.setPixel(16, 16);
    CHECK(!oled.flush(fb.bytes()));
    CHECK(oled.errorCount() == 1U);

    oled_bus.force_fail = false;
    const uint32_t before_recover_bytes = oled.bytesSent();
    CHECK(oled.flush(fb.bytes()));
    CHECK(oled.bytesSent() - before_recover_bytes == first_bytes);
}

} // namespace

int main()
{
    testFftAndDoppler();
    testFilterAndRingBuffer();
    testRadarParser();
    testSpeedTracker();
    testDynamicsStatic();
    testDynamicsCornering();
    testRenderAndTelemetry();
    testImuDecimatorAndAnalogProcessor();
    testMockedDrivers();

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
