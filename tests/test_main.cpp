/*
 * Host unit tests for the C++20 hardware-independent modules, drivers, and coordinator.
 * Build and run with tools/run_tests.sh (C++20 compiler with -Wconversion -Wshadow).
 */
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <queue>
#include <vector>

#include "app/control_coordinator.hpp"
#include "app/dynamics.hpp"
#include "app/fault_supervisor.hpp"
#include "app/font5x7.hpp"
#include "app/imu_decimator.hpp"
#include "app/render.hpp"
#include "app/speed_tracker.hpp"
#include "app/telemetry.hpp"
#include "core/dsp.hpp"
#include "core/filter.hpp"
#include "core/mono_bitmap.hpp"
#include "core/triple_buffer.hpp"
#include "drivers/analog_doppler_proc.hpp"
#include "drivers/lsm6ds3.hpp"
#include "drivers/radar_parser.hpp"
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
    mdf::core::DopplerSpectrumEstimator<2048U> estimator{};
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

    genTone(raw, fs, 0.0f, 0.0f, 0.2f, 1.65f);
    CHECK(!estimator.estimate(raw, fs, 3.3f, band, res));
    genTone(raw, fs, 4900.0f, 0.5f, 0.0f, 1.65f);
    CHECK(!estimator.estimate(raw, fs, 3.3f, band, res));
    genTone(raw, fs, 1000.0f, 0.005f, 0.0f, 1.65f);
    CHECK(!estimator.estimate(raw, fs, 3.3f, band, res));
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
    CHECK(!ring.push(40U));
    CHECK(ring.pop(out) && out == 10U);
    CHECK(ring.push(40U));
    CHECK(ring.pop(out) && out == 20U);
    CHECK(ring.pop(out) && out == 30U);
    CHECK(ring.pop(out) && out == 40U);
    CHECK(ring.empty());
    CHECK(ring.push(99U));
    ring.clear();
    CHECK(ring.empty());

    // TripleBuffer lock-free 3-slot mailbox: overwrite latest without tearing active reads
    mdf::core::TripleBuffer<uint32_t> tb{};
    uint32_t tb_out = 0U;
    CHECK(!tb.hasPending() && !tb.consume(tb_out));
    tb.producerSlot() = 11U;
    tb.publish();
    tb.producerSlot() = 22U;
    tb.publish(); // overwrites unconsumed 11U cleanly
    CHECK(tb.hasPending() && tb.consume(tb_out) && tb_out == 22U);
    CHECK(!tb.hasPending() && !tb.consume(tb_out));
    for (uint32_t i = 100U; i < 120U; ++i) {
        tb.producerSlot() = i;
        tb.publish();
        CHECK(tb.consume(tb_out) && tb_out == i);
    }
    tb.reset(77U);
    CHECK(!tb.hasPending());
}

void testRadarParser()
{
    std::printf("testRadarParser\n");
    mdf::drivers::RadarFrameParser parser{};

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
    CHECK(feedStr("61.5\r", 1.0f, v) && std::fabs(v - 61.5f) < 0.05f); // CR-only terminator

    auto makeNmea = [](const char* body) {
        uint8_t csum = 0U;
        for (const char* p = body; *p != '\0'; ++p) {
            csum ^= static_cast<uint8_t>(*p);
        }
        std::array<char, 64> out{};
        std::snprintf(out.data(), out.size(), "$%s*%02X\n", body, csum);
        return out;
    };
    CHECK(feedStr(makeNmea("RDR,12.5").data(), 1.0f, v) && std::fabs(v - 12.5f) < 0.05f);
    CHECK(feedStr(makeNmea("RDR2,21.5,A").data(), 1.0f, v) && std::fabs(v - 21.5f) < 0.05f);
    CHECK(!feedStr(makeNmea("RDR").data(), 1.0f, v));
    CHECK(!feedStr(makeNmea("RDR,").data(), 1.0f, v));
    CHECK(!feedStr(makeNmea("RDR2").data(), 1.0f, v));

    CHECK(!feedStr("$RDR,12.5*00\n", 1.0f, v));
    CHECK(!feedStr("$RDR,12.5\n", 1.0f, v));
    CHECK(!feedStr("$RDR,12.5*+A\n", 1.0f, v));
    CHECK(!feedStr("ERR 42\n", 1.0f, v));
    CHECK(!feedStr("12.5 99\n", 1.0f, v));
    CHECK(feedStr("speed: 5.0 m/s\n", 3.6f, v) && std::fabs(v - 18.0f) < 0.05f);
    CHECK(!feedStr("\n\nhello\n-5\n9999\n", 1.0f, v));

    bool overflow_got = false;
    for (int i = 0; i < 200; ++i) {
        overflow_got |= parser.feed('x', 1.0f).has_value();
    }
    overflow_got |= parser.feed('\n', 1.0f).has_value();
    CHECK(!overflow_got);

    CHECK(feedStr("3\n", 1.0f, v) && std::fabs(v - 3.0f) < 0.05f);

    CHECK(!feedStr("+nan\n", 1.0f, v));
    CHECK(!feedStr("+inf\n", 1.0f, v));
    CHECK(!feedStr("120.0\n", 3.6f, v));

    CHECK(feedStr("12", 1.0f, v) == false);
    parser.discardCurrentLine();
    CHECK(!feedStr(".5\n", 1.0f, v));
    CHECK(feedStr("45.0\n", 1.0f, v) && std::fabs(v - 45.0f) < 0.05f);
}

void feedSpeed(mdf::app::SpeedTracker& s, uint32_t& t, float kmh, bool valid, int n,
               bool sensor_alive = true)
{
    for (int i = 0; i < n; ++i) {
        const mdf::core::RadarMeasurement m{kmh, valid, 20.0f, t};
        s.update(valid ? &m : nullptr, sensor_alive, t, 0.1f);
        t += 100U;
    }
}

void testSpeedTracker()
{
    std::printf("testSpeedTracker\n");
    mdf::app::SpeedTracker s{};
    uint32_t t = 1000U;

    // Before first valid radar measurement, silent radar must NOT fabricate valid 0 km/h!
    s.update(nullptr, true, t, 0.1f);
    CHECK(!s.isValid() && !s.isStationary());
    s.update(nullptr, false, t + 1000U, 0.1f);
    CHECK(!s.isValid() && !s.isStationary());

    // First valid reading initializes speed immediately
    feedSpeed(s, t, 60.0f, true, 1);
    CHECK(s.isValid() && std::fabs(s.speedKmh() - 60.0f) < 0.5f);
    feedSpeed(s, t, 60.0f, true, 30);
    CHECK(s.isValid() && !s.isStationary());
    CHECK_NEAR(s.speedKmh(), 60.0f, 0.5f);

    // Single glitch tick absorbed by median-of-3
    feedSpeed(s, t, 150.0f, true, 1);
    CHECK(s.speedKmh() < 65.0f);
    feedSpeed(s, t, 60.0f, true, 5);
    CHECK_NEAR(s.speedKmh(), 60.0f, 1.0f);

    // Dropout while moving: hold for 500 ms, then report invalid
    feedSpeed(s, t, 0.0f, false, 3);
    CHECK(s.isValid());
    feedSpeed(s, t, 0.0f, false, 4);
    CHECK(!s.isValid());

    // After dropout, valid 72 km/h resumes immediately
    feedSpeed(s, t, 72.0f, true, 1);
    CHECK(s.isValid() && std::fabs(s.speedKmh() - 72.0f) < 0.5f);
    feedSpeed(s, t, 60.0f, true, 20);

    // Braking to a stop
    for (int i = 0; i < 20; ++i) {
        feedSpeed(s, t, 60.0f - 4.0f * static_cast<float>(i), true, 1);
    }
    feedSpeed(s, t, 0.8f, true, 10);
    CHECK(s.isValid() && s.isStationary() && s.speedKmh() == 0.0f);

    // Live radar at standstill stays valid 0 km/h, whereas dead sensor invalidates after hold_ms
    feedSpeed(s, t, 0.0f, false, 10, true);
    CHECK(s.isValid() && s.isStationary());
    feedSpeed(s, t, 0.0f, false, 10, false);
    CHECK(!s.isValid() && !s.isStationary());
}

mdf::app::ImuSample levelSample() noexcept
{
    return mdf::app::ImuSample{0.0f, 0.0f, mdf::app::kGravityMps2, 0.0f, 0.0f, 0.0f};
}

void runDynamics(mdf::app::DynamicsEstimator& d, const mdf::app::ImuSample& s, float v, int steps,
                 bool speed_valid = true)
{
    for (int i = 0; i < steps; ++i) {
        d.update(s, v, speed_valid, 0.01f);
    }
}

void testDynamicsStaticAndCornering()
{
    std::printf("testDynamicsStaticAndCornering\n");
    mdf::app::DynamicsEstimator d{};
    runDynamics(d, levelSample(), 0.0f, 300);
    CHECK(d.output().valid && d.output().still);
    CHECK_NEAR(d.output().roll_deg, 0.0f, 0.1f);
    CHECK_NEAR(d.output().pitch_deg, 0.0f, 0.1f);
    CHECK_NEAR(d.output().g_long, 0.0f, 0.01f);
    CHECK_NEAR(d.output().g_lat, 0.0f, 0.01f);
    CHECK_NEAR(d.output().g_mag, 1.0f, 0.02f);
    CHECK_NEAR(d.output().g_dir_deg, 0.0f, 1.0f);

    const float phi20 = 20.0f * mdf::core::kDegToRad;
    const mdf::app::ImuSample leaned{0.0f, mdf::app::kGravityMps2 * std::sin(phi20),
                                     mdf::app::kGravityMps2 * std::cos(phi20), 0.0f, 0.0f, 0.0f};
    runDynamics(d, leaned, 0.0f, 300);
    CHECK_NEAR(d.output().roll_deg, 20.0f, 0.5f);
    CHECK_NEAR(d.output().g_mag, 1.0f, 0.02f);
    CHECK_NEAR(d.output().g_dir_deg, -20.0f, 1.0f);

    const float th = 5.0f * mdf::core::kDegToRad;
    const mdf::app::ImuSample pitched{mdf::app::kGravityMps2 * std::sin(th), 0.0f,
                                      mdf::app::kGravityMps2 * std::cos(th), 0.0f, 0.0f, 0.0f};
    runDynamics(d, pitched, 0.0f, 300);
    CHECK_NEAR(d.output().pitch_deg, 5.0f, 0.5f);
    CHECK_NEAR(d.output().g_long, 0.0f, 0.02f);

    // Moving alignment without radar (!speed_valid) still seeds from accel tilt rather than 0
    mdf::app::DynamicsEstimator d_noradar{};
    mdf::app::ImuSample moving_tilted = leaned;
    moving_tilted.p = 0.08f; // above still_rate while near 1g
    runDynamics(d_noradar, moving_tilted, 0.0f, 250, false);
    CHECK(d_noradar.output().valid);
    CHECK(std::fabs(d_noradar.output().roll_deg) > 10.0f);

    d.markInvalid();
    CHECK(!d.output().valid);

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

    const mdf::app::ImuSample zero{};
    runDynamics(d2, zero, 0.0f, 10);
    CHECK(!d2.output().valid);

    mdf::app::ImuSample nan_sample = levelSample();
    nan_sample.ax = std::numeric_limits<float>::quiet_NaN();
    d2.update(nan_sample, 0.0f, true, 0.01f);
    CHECK(!d2.output().valid);

    // Cornering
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
    mdf::app::DynamicsEstimator dc{};
    runDynamics(dc, s, v, 1500);
    CHECK(dc.output().valid);
    CHECK_NEAR(dc.output().roll_deg, 30.0f, 1.0f);
    CHECK_NEAR(dc.output().g_lat, a_lat / mdf::app::kGravityMps2, 0.03f);
    CHECK_NEAR(dc.output().yaw_rate_dps, (a_lat / v) * mdf::core::kRadToDeg, 0.5f);
    CHECK_NEAR(dc.output().g_dir_deg, 0.0f, 1.5f);
    CHECK_NEAR(dc.output().g_mag, std::cos(phi) + std::sin(phi) * std::sin(phi) / std::cos(phi),
               0.02f);

    dc.updatePeaks(0.1f);
    CHECK_NEAR(dc.output().roll_peak_deg, dc.output().roll_deg, 0.01f);
    CHECK(dc.output().g_lat_max > 0.5f);

    mdf::app::ImuSample left = s;
    left.r = -a_lat / v;
    runDynamics(dc, left, v, 1500);
    dc.updatePeaks(0.1f);
    CHECK_NEAR(dc.output().roll_deg, -30.0f, 1.0f);
    CHECK(dc.output().g_lat_min < -0.5f);

    runDynamics(dc, s, v, 1500);
    mdf::app::ImuSample false_level = s;
    false_level.ay = 0.0f;
    false_level.az = mdf::app::kGravityMps2;
    runDynamics(dc, false_level, v, 1000);
    CHECK_NEAR(dc.output().roll_deg, 30.0f, 1.5f);
}

int countPixels(const mdf::app::FrameBuffer& fb) noexcept
{
    int n = 0;
    for (const uint8_t byte : fb.bytes()) {
        n += __builtin_popcount(byte);
    }
    return n;
}

int countRowPixels(const mdf::app::FrameBuffer& fb, int y_start, int y_end, int x_start = 0,
                   int x_end = 127) noexcept
{
    int n = 0;
    for (int y = y_start; y <= y_end; ++y) {
        for (int x = x_start; x <= x_end; ++x) {
            if (fb.getPixel(x, y)) {
                ++n;
            }
        }
    }
    return n;
}

void testRenderAndTelemetry()
{
    std::printf("testRenderAndTelemetry\n");
    mdf::app::FrameBuffer fb{};
    const mdf::app::RenderStatus st{true, true, true, true};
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

    // Verify clean non-overlapping separator rows (y=7, y=42)
    CHECK(countRowPixels(fb, 7, 7) == 0);
    CHECK(countRowPixels(fb, 42, 42) == 0);
    CHECK(countRowPixels(fb, 0, 6) > 30);
    CHECK(countRowPixels(fb, 8, 37, 0, 66) > 80);   // speed + KM/H
    CHECK(countRowPixels(fb, 43, 49) > 30);         // G line
    CHECK(countRowPixels(fb, 50, 56, 8, 127) > 30); // L bar
    CHECK(countRowPixels(fb, 57, 63, 8, 127) > 30); // C bar

    // Distinct IMU aligning ("IMU AL") vs IMU absent ("IMU --") vs IMU OK states,
    // AND unhealthy attitude_ok=false hides stale dyn values on display.
    mdf::app::FrameBuffer fb_al{};
    const mdf::app::RenderStatus st_align{true, true, false, false};
    mdf::app::DashboardRenderer::render(fb_al, st_align, dyn, spd);
    mdf::app::FrameBuffer fb_no_imu{};
    const mdf::app::RenderStatus st_no_imu{true, false, false, false};
    mdf::app::DashboardRenderer::render(fb_no_imu, st_no_imu, dyn, spd);
    CHECK(std::memcmp(fb_al.bytes().data(), fb_no_imu.bytes().data(), fb_al.bytes().size()) != 0);
    // Row bands of G line on fb_al (attitude_ok=false) must differ from live fb
    CHECK(countRowPixels(fb_al, 43, 49) != countRowPixels(fb, 43, 49));

    dyn.g_mag = 1.37f;
    dyn.g_dir_deg = 6.0f;
    mdf::app::FrameBuffer fbg{};
    mdf::app::DashboardRenderer::render(fbg, st, dyn, spd);
    CHECK(std::memcmp(fb.bytes().data(), fbg.bytes().data(), fb.bytes().size()) != 0);

    spd.speed_kmh = 12.0f;
    mdf::app::FrameBuffer fb2{};
    mdf::app::DashboardRenderer::render(fb2, st, dyn, spd);
    CHECK(std::memcmp(fb.bytes().data(), fb2.bytes().data(), fb.bytes().size()) != 0);

    const mdf::app::RenderStatus bad{false, false, false, false};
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
    CHECK(mdf::app::Font5x7::textWidth("KM/H", 1) == 23);
    CHECK(mdf::app::Font5x7::textWidth("999", 3) == 51);
    CHECK(!mdf::app::Font5x7::glyph('\x01').empty() &&
          mdf::app::Font5x7::glyph('\x7F').empty());

    std::array<char, 96> csv{};
    size_t len = 0U;
    CHECK(mdf::app::TelemetryFormatter::formatCsvLine(
        csv, 1234U, mdf::app::SpeedSnapshot{65.4f, true, false}, dyn, 18.5f, &len));
    CHECK(len > 10U && std::strncmp(csv.data(), "1234,65.4,1,", 12U) == 0);
    std::array<char, 8> tiny{};
    CHECK(!mdf::app::TelemetryFormatter::formatCsvLine(
        tiny, 1234U, mdf::app::SpeedSnapshot{65.4f, true, false}, dyn, 18.5f));

    // Full-scale bars must fill inner columns up to 126 without corrupting left/right borders
    mdf::app::FrameBuffer fb_bars{};
    mdf::app::DynamicsOutput full_dyn{};
    full_dyn.valid = true;
    full_dyn.roll_deg = 60.0f;
    full_dyn.roll_peak_deg = 60.0f;
    full_dyn.g_long = 2.0f;
    full_dyn.g_lat = -2.0f;
    mdf::app::DashboardRenderer::render(fb_bars, st, full_dyn, spd);
    CHECK(fb_bars.getPixel(126, 31));
    CHECK(fb_bars.getPixel(127, 31));
    CHECK(!fb_bars.getPixel(73, 31));
    CHECK(fb_bars.getPixel(126, 53));
    CHECK(fb_bars.getPixel(9, 60));
    CHECK(!fb_bars.getPixel(126, 60));
}

void testImuDecimatorStepAndAnalogProcessor()
{
    std::printf("testImuDecimatorStepAndAnalogProcessor\n");
    constexpr mdf::app::ImuDecimator::AxisMap swapped{{
        {0.0f, -1.0f, 0.0f},
        {1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
    }};
    const mdf::core::ImuScale scale{mdf::drivers::Lsm6ds3Imu::kGyroScale,
                                    mdf::drivers::Lsm6ds3Imu::kAccelScale};
    mdf::app::ImuDecimator dec(swapped, scale);
    CHECK(!dec.pop().has_value());

    const int16_t one_g_lsb =
        static_cast<int16_t>(mdf::app::kGravityMps2 / mdf::drivers::Lsm6ds3Imu::kAccelScale);

    for (int tick = 0; tick < 4; ++tick) {
        const int16_t ax_lsb =
            (tick == 3) ? static_cast<int16_t>(25000) : static_cast<int16_t>(1000);
        dec.push(mdf::core::ImuRawSample{{0, 0, 0}, {ax_lsb, 0, one_g_lsb}});
        const auto s = dec.pop();
        CHECK(s.has_value());
        if (tick == 3 && s.has_value()) {
            CHECK_NEAR(s->ay, 1000.0f * scale.accel_mps2_per_lsb, 0.05f);
        }
    }

    std::optional<mdf::app::ImuSample> stepped{};
    for (int tick = 0; tick < 3; ++tick) {
        dec.push(mdf::core::ImuRawSample{{0, 0, 0}, {3000, 0, one_g_lsb}});
        stepped = dec.pop();
    }
    CHECK(stepped.has_value());
    if (stepped.has_value()) {
        CHECK_NEAR(stepped->ay, 3000.0f * scale.accel_mps2_per_lsb, 0.05f);
        CHECK_NEAR(stepped->az, mdf::app::kGravityMps2, 0.05f);
    }

    for (int i = 0; i < mdf::app::ImuDecimator::kMaxWindowSamples + 5; ++i) {
        dec.push(mdf::core::ImuRawSample{{0, 0, 0}, {0, 0, one_g_lsb}});
    }
    CHECK(dec.droppedCount() == 5U);
    dec.reset();
    CHECK(dec.droppedCount() == 0U);

    mdf::drivers::AnalogDopplerProcessor<2048U> proc(mdf::drivers::AnalogDopplerConfig{
        .fs_hz = 10000.0f,
        .full_scale_v = 3.3f,
        .hz_per_kmh = 19.49f,
        .mount_angle_deg = 35.0f,
        .band = mdf::core::DopplerBand{30.0f, 4500.0f, 8.0f, 0.02f},
    });
    CHECK(proc.isConfigured());

    std::array<uint16_t, 1000> samples{};
    samples.fill(2048U);
    const auto dead_meas = proc.processBlock(samples, 10000.0f, 100U, 0U, 500U);
    CHECK(!dead_meas.valid && !proc.isAlive() && proc.deadCount() == 1U);

    const float target_hz = 19.49f * 100.0f * std::cos(35.0f * mdf::core::kDegToRad);
    genTone(samples, 10000.0f, target_hz, 0.5f, 0.01f, 1.65f);
    const auto live_meas = proc.processBlock(samples, 10000.0f, 120U, 0U, 600U);
    CHECK(live_meas.valid && proc.isAlive() && proc.validCount() == 1U);
    CHECK_NEAR(live_meas.speed_kmh, 100.0f, 1.0f);

    const auto err_meas = proc.processBlock(samples, 10000.0f, 120U, 60U, 700U);
    CHECK(!err_meas.valid && err_meas.snr_db == 0.0f);

    const auto jit_meas = proc.processBlock(samples, 7000.0f, 120U, 0U, 800U);
    CHECK(!jit_meas.valid && proc.timingInvalidCount() == 1U);

    const auto gap_meas = proc.processBlock(samples, 10000.0f, 8000U, 0U, 850U);
    CHECK(!gap_meas.valid && proc.timingInvalidCount() == 2U);

    // Zero or invalid measured sample rate must fail closed instead of assuming nominal rate
    const auto zero_fs_meas = proc.processBlock(samples, 0.0f, 100U, 0U, 875U);
    CHECK(!zero_fs_meas.valid && proc.timingInvalidCount() == 3U);

    // Lowered measured fs clamps upper search band below 0.49*measured_fs (above 4214 Hz rejected)
    genTone(samples, 8600.0f, 4260.0f, 0.5f, 0.005f, 1.65f);
    const auto nyq_clamp_meas = proc.processBlock(samples, 8600.0f, 100U, 0U, 890U);
    CHECK(!nyq_clamp_meas.valid);

    for (size_t i = 0U; i < samples.size(); ++i) {
        if ((i % 10U) == 0U) {
            samples[i] = 4095U;
        }
    }
    const auto sat_meas = proc.processBlock(samples, 10000.0f, 100U, 0U, 900U);
    CHECK(!sat_meas.valid && proc.saturatedCount() >= 1U);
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
    bool force_fail{false};
    bool stick_sw_reset{false};
    uint32_t no_retry_read_calls{0U};
    uint32_t no_retry_write_calls{0U};

    bool writeReg(uint8_t addr, uint8_t reg, std::span<const uint8_t> data) noexcept override
    {
        if (!checkAllowed(addr)) {
            return false;
        }
        if (data.size() == 1U) {
            uint8_t val = data[0];
            if (!stick_sw_reset && reg == 0x12U && (val & 0x01U) != 0U) {
                val &= static_cast<uint8_t>(~0x01U);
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
        for (size_t i = 0U; i < out.size(); ++i) {
            out[i] = regs[(reg + i) & 0xFFU];
        }
        return true;
    }

    bool readBurstNoRetry(uint8_t addr, uint8_t reg, std::span<uint8_t> out) noexcept override
    {
        ++no_retry_read_calls;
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
        return readReg(addr, reg, out);
    }

    bool writeRaw(uint8_t addr, std::span<const uint8_t> data) noexcept override
    {
        if (!checkAllowed(addr)) {
            return false;
        }
        raw_writes.push_back(WriteRecord{addr, std::vector<uint8_t>(data.begin(), data.end())});
        return true;
    }

    bool writeRawNoRetry(uint8_t addr, std::span<const uint8_t> data) noexcept override
    {
        ++no_retry_write_calls;
        return writeRaw(addr, data);
    }

    bool probe(uint8_t addr) noexcept override { return !force_fail && addr == imu_addr; }
    void recover() noexcept override { ++n_recovers_; }
    bool isBroken() const noexcept override { return broken_; }
    uint32_t errorCount() const noexcept override { return n_errors_; }
    uint32_t recoverCount() const noexcept override { return n_recovers_; }

    bool broken_{false};

private:
    bool checkAllowed(uint8_t addr) noexcept
    {
        if (force_fail) {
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

    MockI2cBus trc_bus{};
    trc_bus.imu_addr = 0x6AU;
    trc_bus.regs[0x0FU] = 0x6AU; // LSM6DS3TR-C
    mdf::drivers::Lsm6ds3Imu trc_imu(trc_bus);
    CHECK(trc_imu.init());
    CHECK(trc_imu.isHealthy() && trc_imu.address() == 0x6AU && trc_imu.whoAmI() == 0x6AU);
    CHECK(trc_bus.regs[0x10U] == 0x7AU);
    CHECK(trc_bus.regs[0x11U] == 0x74U);
    CHECK(trc_bus.regs[0x12U] == 0x44U);
    CHECK(trc_bus.regs[0x13U] == 0x00U);
    CHECK(trc_bus.regs[0x15U] == 0x00U);
    CHECK(trc_bus.regs[0x06U] == 0x00U && trc_bus.regs[0x07U] == 0x03U);
    CHECK(trc_bus.regs[0x08U] == 0x09U);
    CHECK(trc_bus.regs[0x09U] == 0x80U);
    CHECK(trc_bus.regs[0x0AU] == 0x3EU);

    // Transient partial FIFO words floor to complete patterns without flushing live data;
    // sustained partial-only reads (5x) or huge backlog (> out.size() + 4) trigger fast resync.
    trc_bus.regs[0x3AU] = 7U;
    trc_bus.regs[0x3BU] = 0U;
    std::array<mdf::core::ImuRawSample, 4> trc_batch{};
    const auto partial_ok = trc_imu.readBatch(trc_batch);
    CHECK(partial_ok.has_value() && *partial_ok == 1U && trc_imu.overrunCount() == 0U);
    CHECK(trc_bus.no_retry_read_calls == 1U);

    trc_bus.regs[0x3AU] = 3U; // partial-only (< 6 words)
    for (int i = 0; i < 4; ++i) {
        const auto p = trc_imu.readBatch(trc_batch);
        CHECK(p.has_value() && *p == 0U && trc_imu.overrunCount() == 0U);
    }
    const auto sustained_partial = trc_imu.readBatch(trc_batch);
    CHECK(sustained_partial.has_value() && *sustained_partial == 0U && trc_imu.overrunCount() == 1U);

    trc_bus.no_retry_read_calls = 0U;
    trc_bus.regs[0x3AU] = 120U; // 20 patterns > 4 + 4 max skip -> resync immediately
    const auto huge_backlog = trc_imu.readBatch(trc_batch);
    CHECK(huge_backlog.has_value() && *huge_backlog == 0U && trc_imu.overrunCount() == 2U);
    CHECK(trc_bus.no_retry_read_calls == 0U);

    MockI2cBus imu_bus{};
    imu_bus.imu_addr = 0x6BU;
    imu_bus.regs[0x0FU] = 0x69U;
    mdf::drivers::Lsm6ds3Imu imu(imu_bus);
    CHECK(imu.init());
    CHECK(imu.whoAmI() == 0x69U);
    CHECK(imu_bus.regs[0x10U] == 0x7BU);
    CHECK(imu_bus.regs[0x13U] == 0x81U); // CTRL4_C: XL_BW_SCAL_ODR (bit 7) | STOP_ON_FTH (bit 0)

    imu_bus.broken_ = true;
    CHECK(!imu.isHealthy());
    imu_bus.broken_ = false;
    CHECK(imu.isHealthy());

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
    imu_bus.fifo_reads.push(makePattern(100, 1000));
    auto kept = makePattern(250, 8192);
    auto second = makePattern(-40, 8190);
    kept.insert(kept.end(), second.begin(), second.end());
    imu_bus.fifo_reads.push(std::move(kept));

    std::array<mdf::core::ImuRawSample, 2> batch{};
    const auto count = imu.readBatch(batch);
    CHECK(count.has_value() && *count == 2U);
    CHECK(imu.overrunCount() == 1U && imu.sampleCount() == 2U);
    CHECK(batch[0].gyro[0] == 250 && batch[0].accel[2] == 8192);
    CHECK(batch[1].gyro[0] == -40 && batch[1].accel[2] == 8190);
    CHECK(imu_bus.no_retry_read_calls == 2U);

    imu_bus.stick_sw_reset = true;
    CHECK(!imu.init());
    imu_bus.stick_sw_reset = false;
    CHECK(imu.init());

    imu_bus.force_fail = true;
    for (int i = 0; i < 5; ++i) {
        CHECK(!imu.readBatch(batch).has_value());
    }
    CHECK(!imu.isHealthy());
    CHECK(!imu.readBatch(batch).has_value()); // unhealthy -> std::nullopt per IImuSensor contract
    const uint32_t err_before_reinit = imu.errorCount();
    CHECK(!imu.init());
    CHECK(imu.errorCount() == err_before_reinit); // cumulative errors stay monotonic across failed init

    // SSD1306 row-major -> page-packing translation + writeRawNoRetry verification
    MockI2cBus oled_bus{};
    mdf::drivers::Ssd1306Display oled(oled_bus, 0x3CU);
    CHECK(oled.frameBytes() == mdf::core::kDisplayFrameBytes);
    CHECK(oled.init());
    CHECK(oled_bus.raw_writes.size() == 17U);

    oled_bus.raw_writes.clear();
    oled_bus.no_retry_write_calls = 0U;
    mdf::app::FrameBuffer fb{};
    fb.clear();
    CHECK(oled.flush(fb.bytes()));
    const uint32_t first_bytes = oled.bytesSent();
    CHECK(first_bytes == 8U * (4U + 4U * 33U));
    CHECK(oled_bus.no_retry_write_calls == 8U * 4U);

    CHECK(oled.flush(fb.bytes()));
    CHECK(oled.bytesSent() == first_bytes);

    // Pixel (x=15, y=18) lives in page 2 (y=16..23), bit (18 - 16) = bit 2 = 0x04 at column 15!
    oled_bus.raw_writes.clear();
    oled_bus.no_retry_write_calls = 0U;
    fb.setPixel(15, 18);
    CHECK(oled.flush(fb.bytes()));
    CHECK(oled.bytesSent() == first_bytes + 6U);
    CHECK(oled_bus.no_retry_write_calls == 1U);
    CHECK(oled_bus.raw_writes.size() == 2U);
    CHECK(oled_bus.raw_writes[0].data[1] == static_cast<uint8_t>(0xB0U | 2U)); // page 2
    CHECK(oled_bus.raw_writes[0].data[2] == 0x0FU && oled_bus.raw_writes[0].data[3] == 0x10U);
    CHECK(oled_bus.raw_writes[1].data[0] == 0x40U && oled_bus.raw_writes[1].data[1] == 0x04U);

    oled_bus.force_fail = true;
    fb.setPixel(16, 18);
    CHECK(!oled.flush(fb.bytes()));
    CHECK(oled.errorCount() == 1U);

    oled_bus.force_fail = false;
    const uint32_t before_recover_bytes = oled.bytesSent();
    CHECK(oled.flush(fb.bytes()));
    CHECK(oled.bytesSent() - before_recover_bytes == first_bytes);

    // DisplaySupervisor backoff and fault aggregation check
    mdf::app::DisplaySupervisor disp_sup(oled, 1000U);
    oled_bus.force_fail = true;
    fb.setPixel(20, 20);
    CHECK(!disp_sup.flushOrRecover(fb.bytes(), 100U)); // flush fail + init attempt
    const uint32_t errs_after_first = oled.errorCount();
    CHECK(!disp_sup.flushOrRecover(fb.bytes(), 500U)); // within backoff -> skip init (only flush err +1)
    CHECK(oled.errorCount() == errs_after_first + 1U);
    CHECK(!disp_sup.flushOrRecover(fb.bytes(), 1200U)); // after backoff -> retries init (+flush +init)
    CHECK(oled.errorCount() > errs_after_first + 2U);
    oled_bus.force_fail = false;
    CHECK(disp_sup.flushOrRecover(fb.bytes(), 1300U));
    CHECK(disp_sup.faultCount() == oled.errorCount());
}

class FakeImu final : public mdf::drivers::IImuSensor {
public:
    bool healthy{true};
    bool stall_fifo{false};
    uint32_t samples{0U};
    uint32_t errors{0U};
    uint32_t overruns{0U};
    uint32_t init_calls{0U};
    bool init_result{true};

    bool init() noexcept override
    {
        ++init_calls;
        healthy = init_result;
        if (init_result) {
            errors = 0U;
            stall_fifo = false;
            samples = 0U;
        }
        return init_result;
    }

    std::optional<size_t> readBatch(std::span<mdf::core::ImuRawSample> out) noexcept override
    {
        if (!healthy) {
            return std::nullopt;
        }
        if (out.empty() || stall_fifo) {
            return size_t{0};
        }
        out[0] = mdf::core::ImuRawSample{
            {0, 0, 0},
            {0, 0, static_cast<int16_t>(mdf::app::kGravityMps2 / mdf::drivers::Lsm6ds3Imu::kAccelScale)},
        };
        ++samples;
        return size_t{1};
    }

    bool isHealthy() const noexcept override { return healthy; }
    uint32_t sampleCount() const noexcept override { return samples; }
    uint32_t errorCount() const noexcept override { return errors; }
    uint32_t overrunCount() const noexcept override { return overruns; }
    uint8_t address() const noexcept override { return 0x6AU; }
    uint8_t whoAmI() const noexcept override { return 0x6AU; }
    mdf::core::ImuScale scale() const noexcept override
    {
        return mdf::core::ImuScale{mdf::drivers::Lsm6ds3Imu::kGyroScale,
                                   mdf::drivers::Lsm6ds3Imu::kAccelScale};
    }
};

class FakeDoppler final : public mdf::drivers::IDopplerSensor {
public:
    bool ready{true};
    bool healthy{true};
    bool alive{true};
    uint32_t faults{0U};
    uint32_t init_calls{0U};
    uint32_t poll_calls{0U};
    float next_speed_kmh{48.0f};

    const char* sourceName() const noexcept override { return "fake"; }
    bool init() noexcept override
    {
        ++init_calls;
        ready = true;
        healthy = true;
        return true;
    }
    void pollFast(uint32_t /*now_ms*/) noexcept override { ++poll_calls; }
    mdf::core::DopplerTickSample takeSample(uint32_t now_ms) noexcept override
    {
        return mdf::core::DopplerTickSample{
            true, mdf::core::RadarMeasurement{next_speed_kmh, true, 18.0f, now_ms}};
    }
    bool isReady() const noexcept override { return ready; }
    bool isHealthy() const noexcept override { return ready && healthy; }
    bool isAlive() const noexcept override { return alive; }
    uint32_t faultCount() const noexcept override { return faults; }
};

class FakeWatchdog final : public mdf::hal::IWatchdog {
public:
    bool active{true};
    uint32_t feeds{0U};

    bool start() noexcept override { return active; }
    void feed() noexcept override { ++feeds; }
    bool isActive() const noexcept override { return active; }
};

class FakeLed final : public mdf::hal::IStatusLed {
public:
    uint32_t toggles{0U};
    bool init() noexcept override { return true; }
    void toggle() noexcept override { ++toggles; }
};

class FakePublisher final : public mdf::app::ISnapshotPublisher {
public:
    std::vector<mdf::app::DisplaySnapshot> snaps{};
    void publish(const mdf::app::DisplaySnapshot& snap) noexcept override { snaps.push_back(snap); }
};

void testSupervisorAndCoordinator()
{
    std::printf("testSupervisorAndCoordinator\n");
    FakeImu imu{};
    FakeDoppler doppler{};
    FakeWatchdog watchdog{};
    FakeLed led{};
    FakePublisher pub{};

    mdf::app::ControlConfig cfg{};
    cfg.control_div = 10U;
    cfg.update_period_ms = 100U;
    cfg.display_alive_timeout_ms = 1000U;
    cfg.imu_batch_size = 8U;
    cfg.supervision_cfg.health_period_ms = 1000U;
    cfg.supervision_cfg.imu_max_errors_per_period = 20U;
    cfg.supervision_cfg.radar_fault_ms = 1500U;

    mdf::app::ControlCoordinator coord(imu, doppler, watchdog, led, pub, cfg);

    uint32_t display_alive_ms = 0U;
    for (uint32_t ms = 0U; ms <= 3500U; ++ms) {
        if ((ms % 100U) == 0U) {
            display_alive_ms = ms;
        }
        coord.stepTick(ms, 1000U, display_alive_ms);
    }
    CHECK(doppler.poll_calls == 3501U);
    CHECK(pub.snaps.size() == 35U);
    CHECK(pub.snaps.back().status.radar_ok);
    CHECK(pub.snaps.back().status.imu_ok);
    CHECK(pub.snaps.back().status.attitude_ok);
    CHECK_NEAR(pub.snaps.back().speed.speed_kmh, 48.0f, 1.0f);
    CHECK(led.toggles == 3U);

    const uint32_t feeds_before_stall = watchdog.feeds;
    coord.stepTick(5000U, 1000U, 3000U);
    CHECK(watchdog.feeds == feeds_before_stall);

    // If IMU goes unhealthy, next control step invalidates stale attitude in snapshots!
    imu.healthy = false;
    coord.stepTick(5009U, 1000U, 5009U);
    coord.stepTick(5019U, 1000U, 5019U);
    // Let 100 ms stage emit while imu.healthy is false (before 6000 ms supervision re-inits)
    for (uint32_t ms = 5020U; ms <= 5100U; ++ms) {
        coord.stepTick(ms, 1000U, ms);
    }
    CHECK(!pub.snaps.back().status.imu_ok);
    CHECK(!pub.snaps.back().status.attitude_ok);
    CHECK(!pub.snaps.back().dyn.valid);

    // 1 Hz supervision at 6000 ms recovers IMU (since imu.healthy == false) and starts radar fault timer
    doppler.ready = false;
    coord.stepTick(6000U, 1000U, 6000U);
    CHECK(imu.init_calls == 1U && imu.healthy && doppler.init_calls == 0U);
    coord.stepTick(7000U, 1000U, 7000U); // 1000 ms < 1500 ms radar_fault_ms
    CHECK(doppler.init_calls == 0U);
    coord.stepTick(8000U, 1000U, 8000U); // >= 1500 ms -> radar re-inits!
    CHECK(doppler.init_calls == 1U && doppler.ready);

    // FaultSupervisor delta-error rule: <= 20 errors/sec does NOT trigger gratuitous reinit
    imu.errors = 15U;
    coord.stepTick(9000U, 1000U, 9000U);
    CHECK(imu.init_calls == 1U);
    imu.errors = 40U; // +25 errors within one 1 s window -> triggers reinit!
    coord.stepTick(10000U, 1000U, 10000U);
    CHECK(imu.init_calls == 2U);

    // FIFO data starvation while bus ACKs (healthy == true, words == 0) must invalidate attitude
    // within imu_stale_ms (250 ms) and trigger 1 Hz supervision recovery after 2 periods!
    for (uint32_t ms = 10001U; ms <= 12200U; ++ms) {
        coord.stepTick(ms, 1000U, ms);
    }
    CHECK(pub.snaps.back().status.attitude_ok);
    imu.stall_fifo = true;
    for (uint32_t ms = 12201U; ms <= 12500U; ++ms) {
        coord.stepTick(ms, 1000U, ms);
    }
    CHECK(!pub.snaps.back().status.imu_ok);
    CHECK(!pub.snaps.back().status.attitude_ok);
    CHECK(!pub.snaps.back().dyn.valid);
    for (uint32_t ms = 12501U; ms <= 17200U; ++ms) {
        coord.stepTick(ms, 1000U, ms);
    }
    CHECK(imu.init_calls == 3U && !imu.stall_fifo);
    CHECK(pub.snaps.back().status.attitude_ok);

    // Runtime Doppler unhealthy (while ready == true) triggers FaultSupervisor recovery + display faults propagate
    doppler.healthy = false;
    coord.stepTick(18000U, 1000U, 18000U, 7U);
    CHECK(doppler.init_calls == 1U);
    CHECK(pub.snaps.back().fault_count >= 7U);
    coord.stepTick(20000U, 1000U, 20000U, 7U);
    CHECK(doppler.init_calls == 2U && doppler.isHealthy());

    // Boot-before-first-sample starvation: zero samples past imu_stale_ms drops imu_ok even before 2 s reinit
    FakeImu dry_imu{};
    dry_imu.stall_fifo = true;
    FakeDoppler ok_doppler{};
    ok_doppler.init_calls = 0U;
    FakeWatchdog wdt2{};
    FakeLed led2{};
    FakePublisher pub2{};
    mdf::app::ControlCoordinator coord2(dry_imu, ok_doppler, wdt2, led2, pub2, cfg);
    for (uint32_t ms = 0U; ms <= 400U; ++ms) {
        coord2.stepTick(ms, 1000U, ms);
    }
    CHECK(!pub2.snaps.back().status.imu_ok);

    // Permanently wedged radar stops spamming init() after max_radar_reinit_attempts (3)
    for (uint32_t sec = 1U; sec <= 10U; ++sec) {
        ok_doppler.healthy = false;
        coord2.stepTick(sec * 1000U, 1000U, sec * 1000U);
    }
    CHECK(ok_doppler.init_calls <= cfg.supervision_cfg.max_radar_reinit_attempts);
}

} // namespace

int main()
{
    testFftAndDoppler();
    testFilterAndRingBuffer();
    testRadarParser();
    testSpeedTracker();
    testDynamicsStaticAndCornering();
    testRenderAndTelemetry();
    testImuDecimatorStepAndAnalogProcessor();
    testMockedDrivers();
    testSupervisorAndCoordinator();

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
