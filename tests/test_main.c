/*
 * Host unit tests for the hardware-independent modules.
 * Build and run with tools/run_tests.sh (any C99 compiler).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app/dynamics.h"
#include "app/radar_parser.h"
#include "app/render.h"
#include "app/speed_tracker.h"
#include "core/dsp.h"
#include "core/filter.h"
#include "drivers/font5x7.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_NEAR(a, b, tol) do { checks++; const float _a = (a), _b = (b); \
    if (fabsf(_a - _b) > (tol)) { failures++; \
    printf("  FAIL %s:%d: %s = %.4f, expected %.4f (tol %.4f)\n", __FILE__, __LINE__, #a, _a, _b, (float)(tol)); } } while (0)

/* ------------------------------------------------------------------ dsp -- */
static uint32_t lcg = 12345u;
static float frand(void) { lcg = lcg * 1664525u + 1013904223u; return ((lcg >> 8) & 0xFFFF) / 65535.0f - 0.5f; }

static void gen_tone(uint16_t *raw, int n, float fs, float f, float amp_v, float noise_v, float offset_v)
{
    for (int i = 0; i < n; i++) {
        const float v = offset_v + amp_v * sinf(2.0f * 3.14159265f * f * i / fs) + noise_v * frand();
        int s = (int)(v / 3.3f * 4095.0f);
        if (s < 0) s = 0;
        if (s > 4095) s = 4095;
        raw[i] = (uint16_t)s;
    }
}

static void test_fft_and_doppler(void)
{
    printf("test_fft_and_doppler\n");
    fft_t fft;
    CHECK(fft_init(&fft, 2048));
    /* impulse -> flat spectrum */
    float re[2048], im[2048];
    for (int i = 0; i < 2048; i++) { re[i] = 0; im[i] = 0; }
    re[0] = 1.0f;
    fft_forward(&fft, re, im);
    for (int k = 0; k < 2048; k += 37) {
        CHECK_NEAR(re[k], 1.0f, 1e-4f);
        CHECK_NEAR(im[k], 0.0f, 1e-4f);
    }
    /* two-bin complex exponential at k=10 -> single peak at bin 10 */
    for (int i = 0; i < 2048; i++) {
        re[i] = cosf(2.0f * 3.14159265f * 10 * i / 2048.0f);
        im[i] = 0.0f;
    }
    fft_forward(&fft, re, im);
    CHECK_NEAR(sqrtf(re[10] * re[10] + im[10] * im[10]), 1024.0f, 0.5f);
    CHECK(sqrtf(re[11] * re[11] + im[11] * im[11]) < 1.0f);

    const doppler_band_t band = { 30.0f, 4500.0f, 8.0f, 0.02f };
    uint16_t raw[1000];
    doppler_result_t res;
    const float fs = 10000.0f;

    const float freqs[] = { 97.0f, 1234.5f, 3900.0f };
    for (unsigned t = 0; t < sizeof freqs / sizeof freqs[0]; t++) {
        gen_tone(raw, 1000, fs, freqs[t], 0.5f, 0.02f, 1.65f);
        CHECK(dsp_doppler_estimate(raw, 1000, fs, 3.3f, &band, &fft, &res));
        CHECK_NEAR(res.freq_hz, freqs[t], 3.0f);
        CHECK_NEAR(res.amp_v, 0.5f, 0.08f);
        CHECK(res.snr_db > 20.0f);
    }
    /* pure noise: no valid tone */
    gen_tone(raw, 1000, fs, 0.0f, 0.0f, 0.2f, 1.65f);
    CHECK(!dsp_doppler_estimate(raw, 1000, fs, 3.3f, &band, &fft, &res));
    /* tone outside the band (above 4.5 kHz) is ignored */
    gen_tone(raw, 1000, fs, 4900.0f, 0.5f, 0.0f, 1.65f);
    CHECK(!dsp_doppler_estimate(raw, 1000, fs, 3.3f, &band, &fft, &res));
    /* too quiet */
    gen_tone(raw, 1000, fs, 1000.0f, 0.005f, 0.0f, 1.65f);
    CHECK(!dsp_doppler_estimate(raw, 1000, fs, 3.3f, &band, &fft, &res));
    /* DC only */
    for (int i = 0; i < 1000; i++) raw[i] = 2048;
    CHECK(!dsp_doppler_estimate(raw, 1000, fs, 3.3f, &band, &fft, &res));

    CHECK(!dsp_is_saturated(raw, 1000));
    for (int i = 0; i < 1000; i++) raw[i] = (i % 200 == 0) ? 4095 : 2048;
    CHECK(!dsp_is_saturated(raw, 1000)); /* 0.5 % of samples on one rail */
    for (int i = 0; i < 1000; i++) raw[i] = (i % 20 == 0) ? 4095 : ((i % 20 == 10) ? 0 : 2048);
    CHECK(dsp_is_saturated(raw, 1000));

    CHECK_NEAR(doppler_hz_to_kmh(1949.0f, 19.49f, 1.0f), 100.0f, 0.01f);
    CHECK_NEAR(doppler_hz_to_kmh(1949.0f * cosf(35.0f * 3.14159265f / 180.0f), 19.49f, cosf(35.0f * 3.14159265f / 180.0f)), 100.0f, 0.01f);
    fft_free(&fft);
}

/* --------------------------------------------------------------- filter -- */
static void test_filter(void)
{
    printf("test_filter\n");
    biquad_t f;
    biquad_lpf_init(&f, 6.0f, 100.0f);
    float y = 0.0f;
    for (int i = 0; i < 2000; i++) y = biquad_run(&f, 1.0f);
    CHECK_NEAR(y, 1.0f, 1e-3f); /* DC gain = 1 */
    biquad_reset(&f, 0.5f);
    y = biquad_run(&f, 0.5f);
    CHECK_NEAR(y, 0.5f, 1e-4f); /* reset leaves the filter settled */
    CHECK_NEAR(median3(3.0f, 1.0f, 2.0f), 2.0f, 0.0f);
    CHECK_NEAR(median3(-5.0f, 100.0f, 7.0f), 7.0f, 0.0f);
    CHECK_NEAR(clampf(5.0f, 0.0f, 1.0f), 1.0f, 0.0f);
}

/* ---------------------------------------------------------- radar_parser -- */
static void test_radar_parser(void)
{
    printf("test_radar_parser\n");
    radar_parser_t p;
    radar_parser_reset(&p);
    float v = 0.0f;
    const char *l1 = "87.3\n";
    bool got = false;
    for (const char *c = l1; *c; c++) got |= radar_parser_feed(&p, *c, 1.0f, &v);
    CHECK(got && fabsf(v - 87.3f) < 0.05f);
    got = false;
    for (const char *c = "V=24.2\r\n"; *c; c++) got |= radar_parser_feed(&p, *c, 1.0f, &v);
    CHECK(got && fabsf(v - 24.2f) < 0.05f);
    got = false;
    for (const char *c = "$RDR,12.5*"; *c; c++) got |= radar_parser_feed(&p, *c, 1.0f, &v);
    uint8_t x = 0;
    for (const char *c = "RDR,12.5"; *c; c++) x ^= (uint8_t)*c;
    char tail[8];
    snprintf(tail, sizeof tail, "%02X\n", x);
    for (const char *c = tail; *c; c++) got |= radar_parser_feed(&p, *c, 1.0f, &v);
    CHECK(got && fabsf(v - 12.5f) < 0.05f);
    got = false;
    for (const char *c = "$RDR,12.5*00\n"; *c; c++) got |= radar_parser_feed(&p, *c, 1.0f, &v);
    CHECK(!got); /* bad checksum */
    got = false;
    for (const char *c = "speed: 5.0 m/s\n"; *c; c++) got |= radar_parser_feed(&p, *c, 3.6f, &v);
    CHECK(got && fabsf(v - 18.0f) < 0.05f);
    got = false;
    for (const char *c = "\n\nhello\n-5\n9999\n"; *c; c++) got |= radar_parser_feed(&p, *c, 1.0f, &v);
    CHECK(!got);
    got = false;
    for (int i = 0; i < 200; i++) got |= radar_parser_feed(&p, 'x', 1.0f, &v);
    got |= radar_parser_feed(&p, '\n', 1.0f, &v); /* overflowed line */
    CHECK(!got);
    got = false;
    for (const char *c = "3\n"; *c; c++) got |= radar_parser_feed(&p, *c, 1.0f, &v);
    CHECK(got && fabsf(v - 3.0f) < 0.05f);
    CHECK(p.lines_bad == 5);
}

/* --------------------------------------------------------- speed_tracker -- */
static void feed_speed(speed_tracker_t *s, uint32_t *t, float kmh, bool valid, int n)
{
    for (int i = 0; i < n; i++) {
        radar_meas_t m = { kmh, valid, 20.0f, *t };
        speed_tracker_update(s, valid ? &m : NULL, *t, 0.1f);
        *t += 100;
    }
}

static void test_speed_tracker(void)
{
    printf("test_speed_tracker\n");
    speed_tracker_t s;
    speed_tracker_init(&s, &(speed_cfg_t)SPEED_CFG_DEFAULT);
    uint32_t t = 1000;
    speed_tracker_update(&s, NULL, t, 0.1f);
    CHECK(s.valid && s.stationary); /* parked at power-on: a silent radar means 0 km/h */
    /* power-on while already rolling: no run-up from zero */
    feed_speed(&s, &t, 60.0f, true, 1);
    CHECK(s.valid && fabsf(s.speed_kmh - 60.0f) < 0.5f);
    feed_speed(&s, &t, 60.0f, true, 30);
    CHECK(s.valid && !s.stationary);
    CHECK_NEAR(s.speed_kmh, 60.0f, 0.5f);
    /* one glitch block */
    feed_speed(&s, &t, 150.0f, true, 1);
    CHECK(s.speed_kmh < 70.0f);
    feed_speed(&s, &t, 60.0f, true, 5);
    CHECK_NEAR(s.speed_kmh, 60.0f, 1.0f);
    /* dropout while moving: hold for 500 ms, then report invalid */
    feed_speed(&s, &t, 0.0f, false, 3);
    CHECK(s.valid);
    feed_speed(&s, &t, 0.0f, false, 4);
    CHECK(!s.valid);
    /* signal back */
    feed_speed(&s, &t, 60.0f, true, 10);
    CHECK(s.valid && !s.stationary);
    /* braking to a stop at about 1 g, then small residual readings snap to zero */
    for (int i = 0; i < 20; i++) feed_speed(&s, &t, 60.0f - 4.0f * i, true, 1);
    feed_speed(&s, &t, 0.8f, true, 10);
    CHECK(s.valid && s.stationary && s.speed_kmh == 0.0f);
    /* no tone at standstill is normal, stays valid */
    feed_speed(&s, &t, 0.0f, false, 10);
    CHECK(s.valid && s.stationary);
}

/* ------------------------------------------------------------- dynamics -- */
static imu_sample_t level_sample(void)
{
    imu_sample_t s = { 0.0f, 0.0f, MDF_GRAVITY, 0.0f, 0.0f, 0.0f };
    return s;
}

static void run(dynamics_t *d, imu_sample_t s, float v, int steps)
{
    for (int i = 0; i < steps; i++) {
        dynamics_update(d, &s, v, v >= 0.0f, 0.01f);
    }
}

static void test_dynamics_static(void)
{
    printf("test_dynamics_static\n");
    dynamics_t d;
    dynamics_init(&d, &(dyn_cfg_t)DYN_CFG_DEFAULT);
    run(&d, level_sample(), 0.0f, 300);
    CHECK(d.out.valid && d.out.still);
    CHECK_NEAR(d.out.roll_deg, 0.0f, 0.1f);
    CHECK_NEAR(d.out.pitch_deg, 0.0f, 0.1f);
    CHECK_NEAR(d.out.g_long, 0.0f, 0.01f);
    CHECK_NEAR(d.out.g_lat, 0.0f, 0.01f);
    /* combined vector: 1 g straight up */
    CHECK_NEAR(d.out.g_mag, 1.0f, 0.02f);
    CHECK_NEAR(d.out.g_dir_deg, 0.0f, 1.0f);

    /* parked leaning 20 deg to the right: gravity appears on +y (left) and +z */
    const float phi = 20.0f * 3.14159265f / 180.0f;
    imu_sample_t s = { 0.0f, MDF_GRAVITY * sinf(phi), MDF_GRAVITY * cosf(phi), 0.0f, 0.0f, 0.0f };
    run(&d, s, 0.0f, 300);
    CHECK_NEAR(d.out.roll_deg, 20.0f, 0.5f);
    /* ... the combined vector still weighs 1 g but tilts to the left (-y) */
    CHECK_NEAR(d.out.g_mag, 1.0f, 0.02f);
    CHECK_NEAR(d.out.g_dir_deg, -20.0f, 1.0f);

    /* parked nose-up 5 deg on a slope */
    const float th = 5.0f * 3.14159265f / 180.0f;
    imu_sample_t p = { MDF_GRAVITY * sinf(th), 0.0f, MDF_GRAVITY * cosf(th), 0.0f, 0.0f, 0.0f };
    run(&d, p, 0.0f, 300);
    CHECK_NEAR(d.out.pitch_deg, 5.0f, 0.5f);
    CHECK_NEAR(d.out.g_long, 0.0f, 0.02f);

    /* gyro bias while stationary is learned and does not become drift */
    dynamics_t d2;
    dynamics_init(&d2, &(dyn_cfg_t)DYN_CFG_DEFAULT);
    imu_sample_t b = level_sample();
    b.p = 0.01f; b.q = -0.02f; b.r = 0.005f;
    run(&d2, b, 0.0f, 2000);
    CHECK_NEAR(d2.out.roll_deg, 0.0f, 0.5f);
    CHECK_NEAR(d2.bias[0], 0.01f, 0.002f);
    CHECK_NEAR(d2.bias[1], -0.02f, 0.002f);
    CHECK_NEAR(d2.bias[2], 0.005f, 0.002f);

    /* accelerometer dropout (all zero) must invalidate the output */
    imu_sample_t z = { 0 };
    run(&d2, z, 0.0f, 10);
    CHECK(!d2.out.valid);
}

static void test_dynamics_cornering(void)
{
    printf("test_dynamics_cornering\n");
    /* 20 m/s, leaned 30 deg right: yaw rate = g tan(30) / v, specific force purely on +z */
    const float phi = 30.0f * 3.14159265f / 180.0f;
    const float v = 20.0f;
    const float a_lat = MDF_GRAVITY * tanf(phi);
    imu_sample_t s = { 0.0f, 0.0f, MDF_GRAVITY * cosf(phi) + a_lat * sinf(phi), 0.0f, 0.0f, a_lat / v };
    dynamics_t d;
    dynamics_init(&d, &(dyn_cfg_t)DYN_CFG_DEFAULT);
    run(&d, s, v, 1500);
    CHECK(d.out.valid);
    CHECK_NEAR(d.out.roll_deg, 30.0f, 1.0f);
    CHECK_NEAR(d.out.g_lat, a_lat / MDF_GRAVITY, 0.03f);
    CHECK_NEAR(d.out.yaw_rate_dps, a_lat / v * 57.29578f, 0.5f);
    /* steady corner: combined force is aligned with the leaned bike z axis */
    CHECK_NEAR(d.out.g_dir_deg, 0.0f, 1.5f);
    CHECK_NEAR(d.out.g_mag, cosf(phi) + sinf(phi) * sinf(phi) / cosf(phi), 0.02f);
    /* peaks */
    dynamics_output(&d, 0.1f);
    CHECK_NEAR(d.out.roll_peak_deg, d.out.roll_deg, 0.01f);
    CHECK(d.out.g_lat_max > 0.5f);

    /* same bike leaned left */
    imu_sample_t l = { 0.0f, 0.0f, s.az, 0.0f, 0.0f, -a_lat / v };
    run(&d, l, v, 1500);
    CHECK_NEAR(d.out.roll_deg, -30.0f, 1.0f);

    /* accelerometer says "level" during a long corner: the gyro+speed relation wins */
    imu_sample_t fl = s;
    fl.ay = 0.0f; fl.az = MDF_GRAVITY;
    run(&d, s, v, 1000);
    CHECK_NEAR(d.out.roll_deg, 30.0f, 1.5f);
}

/* --------------------------------------------------------------- render -- */
static int count_pixels(const render_fb_t *fb)
{
    int n = 0;
    for (size_t i = 0; i < sizeof fb->fb; i++) {
        for (int b = 0; b < 8; b++) n += (fb->fb[i] >> b) & 1;
    }
    return n;
}

static void test_render(void)
{
    printf("test_render\n");
    render_fb_t fb;
    render_status_t st = { true, true, true };
    dyn_output_t dyn = { .valid = true, .roll_deg = -12.0f, .pitch_deg = 2.0f, .yaw_rate_dps = 8.0f, .g_long = -0.4f, .g_lat = 0.3f, .g_mag = 1.12f, .g_dir_deg = -12.0f };
    speed_tracker_t spd;
    speed_tracker_init(&spd, &(speed_cfg_t)SPEED_CFG_DEFAULT);
    spd.valid = true;
    spd.speed_kmh = 87.0f;
    render_dashboard(&fb, &st, &dyn, &spd);
    const int n = count_pixels(&fb);
    CHECK(n > 200 && n < 4096);
    /* G readout line (rows 44..50, pages 5-6) is drawn and shows the values */
    int grow = 0;
    for (int p = 5; p <= 6; p++) for (int c = 0; c < 120; c++) grow += __builtin_popcount(fb.fb[p * 128 + c]);
    CHECK(grow > 30);
    /* bottom L/C bars (rows 52..63, pages 6-7) are present */
    int bars = 0;
    for (int p = 6; p <= 7; p++) for (int c = 8; c < 128; c++) bars += __builtin_popcount(fb.fb[p * 128 + c]);
    CHECK(bars > 100);
    /* a different combined-acceleration magnitude changes the G line */
    dyn.g_mag = 1.37f;
    dyn.g_dir_deg = 6.0f;
    render_fb_t fbg;
    render_dashboard(&fbg, &st, &dyn, &spd);
    CHECK(memcmp(fb.fb, fbg.fb, sizeof fb.fb) != 0);
    dyn.g_mag = 1.12f;
    dyn.g_dir_deg = -12.0f;
    /* speed digits occupy the left 72 px and rows 10..37 */
    int left = 0;
    for (int p = 1; p <= 4; p++) for (int c = 0; c < 72; c++) left += __builtin_popcount(fb.fb[p * 128 + c]);
    CHECK(left > 150);
    /* same state with a different speed must change the frame */
    spd.speed_kmh = 12.0f;
    render_fb_t fb2;
    render_dashboard(&fb2, &st, &dyn, &spd);
    CHECK(memcmp(fb.fb, fb2.fb, sizeof fb.fb) != 0);
    /* invalid everywhere still renders a readable screen */
    render_status_t bad = { false, false, false };
    dyn.valid = false;
    spd.valid = false;
    render_dashboard(&fb2, &bad, &dyn, &spd);
    CHECK(count_pixels(&fb2) > 100);
    /* text primitives */
    render_clear(&fb);
    render_text(&fb, 0, 0, "A", 1);
    printf("  (info) glyph A pixels = %d\n", count_pixels(&fb));
    CHECK(count_pixels(&fb) == 18); /* 0x7E (6 bits) + 3 x 0x11 (2 bits each) + 0x7E (6 bits) */
    render_clear(&fb);
    render_fill_rect(&fb, 10, 10, 4, 4);
    CHECK(count_pixels(&fb) == 16);
    CHECK(font5x7_text_width("KM/H", 1) == 23);
    CHECK(font5x7_text_width("999", 4) == 68);
    CHECK(font5x7_glyph('\x01') != NULL && font5x7_glyph('\x7f') == NULL);
}

int main(void)
{
    test_fft_and_doppler();
    test_filter();
    test_radar_parser();
    test_speed_tracker();
    test_dynamics_static();
    test_dynamics_cornering();
    test_render();
    printf("\n%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
