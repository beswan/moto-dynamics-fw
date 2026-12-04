/*
 * main.c - Zephyr port of the motorcycle dynamics display firmware for the
 * Seeed Studio XIAO RP2350.
 *
 * Pipeline (identical to the Pico SDK original, but split across threads):
 *
 *   LSM6DS3 IMU  --I2C0--> FIFO (833 Hz) --averaged to 100 Hz--> attitude /
 *   g estimator                     [control thread, 1 kHz paced]
 *   Doppler radar --ADC (paced 10 kHz, sampler thread) or UART0 (IRQ)-->
 *   speed tracker                   [control thread, 10 Hz stage]
 *   SSD1306 OLED  <--I2C1-- dashboard renderer, refreshed at 10 Hz
 *                                    [display thread]
 *
 * The control thread is paced with absolute deadlines so a slow display
 * transfer no longer delays the estimator, and the hardware watchdog is
 * only fed while both the control AND the display thread are actually
 * cycling (the original firmware fed it from its single main loop).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/sys/printk.h>

#include "board_config.h"
#include "app_config.h"

#include "app/dynamics.h"
#include "app/render.h"
#include "app/speed_tracker.h"
#include "core/dsp.h"
#include "drivers/doppler_analog.h"
#include "drivers/doppler_uart.h"
#include "drivers/lsm6ds3.h"
#include "drivers/ssd1306.h"
#include "hal/i2c_bus.h"

#define LOOP_HZ 1000
#define CONTROL_DIV (LOOP_HZ / APP_CONTROL_HZ)
#define UPDATE_DIV (LOOP_HZ / APP_UPDATE_HZ)
#define IMU_BATCH 8

/* Thread priorities: lower number = higher priority. The control thread
 * must preempt the display thread; the busy-waiting radar sampler is the
 * lowest and is preempted by everything. */
#define PRIO_CONTROL 3
#define PRIO_DISPLAY 4
#define PRIO_SAMPLER 5

typedef struct {
    float sum[6];
    int count;
    float hist[3][6];
    int hist_n;
} imu_decimator_t;

/* Snapshot handed from the control thread to the display thread. */
typedef struct {
    dyn_output_t dyn;
    float speed_kmh;
    bool speed_valid;
    bool radar_ok;
    bool imu_ok;
    bool heartbeat;
} display_msg_t;

static i2c_bus_t imu_bus, oled_bus;
static lsm6ds3_t imu;
static ssd1306_t oled;
static dynamics_t dyn;
static speed_tracker_t spd;
static imu_decimator_t dec;

#if CFG_DOPPLER_SOURCE_ANALOG
static uint16_t doppler_buf[CFG_DOPPLER_BLOCK_SAMPLES];
static doppler_analog_t doppler;
#elif CFG_DOPPLER_SOURCE_UART
static doppler_uart_t doppler;
#else
#error "select CFG_DOPPLER_SOURCE_ANALOG or CFG_DOPPLER_SOURCE_UART"
#endif

static const speed_cfg_t speed_cfg = SPEED_CFG_DEFAULT;
static const dyn_cfg_t dyn_cfg = DYN_CFG_DEFAULT;
static const float axis_map[3][3] = CFG_IMU_AXIS_MAP;

/* K_MSGQ_DEFINE creates a file-scope symbol; the queue is private to this
 * file, so use K_MSGQ_DEFINE_STATIC (same definition, private linkage). */
K_MSGQ_DEFINE_STATIC(display_q, sizeof(display_msg_t), 2, 4);

/* Set by the display thread after every completed OLED flush; the control
 * thread only feeds the watchdog while this is recent. */
static volatile uint32_t display_alive_ms;

static const struct device *const wdt_dev = DEVICE_DT_GET(DT_ALIAS(watchdog0));
static int wdt_channel = -1;

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static bool doppler_ok;

/* ------------------------- IMU decimation (as in the Pico main) ---------- */

static void imu_decimator_push(imu_decimator_t *d, const imu_raw_t *r)
{
    float v[6];
    for (int i = 0; i < 3; i++) {
        v[i] = (float)r->gyro[i] * LSM6DS3_GYRO_SCALE;
        v[3 + i] = (float)r->accel[i] * LSM6DS3_ACCEL_SCALE;
    }
    for (int i = 0; i < 6; i++) {
        d->sum[i] += v[i];
    }
    d->count++;
}

/* Produces the decimated, spike-filtered sample for this control tick. */
static bool imu_decimator_pop(imu_decimator_t *d, imu_sample_t *out)
{
    if (d->count == 0) {
        return false;
    }
    float mean[6];
    for (int i = 0; i < 6; i++) {
        mean[i] = d->sum[i] / (float)d->count;
        d->sum[i] = 0.0f;
    }
    d->count = 0;

    /* Median-of-3 across control ticks rejects single-tick vibration bursts. */
    if (d->hist_n >= 3) {
        for (int i = 0; i < 6; i++) {
            mean[i] = median3(d->hist[0][i], d->hist[1][i], mean[i]);
        }
    }
    memmove(d->hist[0], d->hist[1], sizeof d->hist[0]);
    memmove(d->hist[1], d->hist[2], sizeof d->hist[1]);
    memcpy(d->hist[2], mean, sizeof d->hist[2]);
    if (d->hist_n < 3) {
        d->hist_n++;
    }

    /* Raw sensor axes -> vehicle frame (x forward, y left, z up). */
    float g[3], a[3];
    for (int i = 0; i < 3; i++) {
        g[i] = axis_map[i][0] * mean[0] + axis_map[i][1] * mean[1] + axis_map[i][2] * mean[2];
        a[i] = axis_map[i][0] * mean[3] + axis_map[i][1] * mean[4] + axis_map[i][2] * mean[5];
    }
    out->ax = a[0];
    out->ay = a[1];
    out->az = a[2];
    out->p = g[0];        /* roll rate, + right */
    out->q = -g[1];       /* pitch rate, + nose up */
    out->r = -g[2];       /* yaw rate, + right */
    return true;
}

/* median3() is provided by src/core/filter.h (host-tested). */

/* ------------------------------- watchdog -------------------------------- */

static void watchdog_start(void)
{
    if (!device_is_ready(wdt_dev)) {
        printk("watchdog: not ready, running without it\n");
        return;
    }
    struct wdt_timeout_cfg cfg = {
        .window = { .min = 0, .max = CFG_WATCHDOG_MS },
        .callback = NULL, /* plain reset */
        .flags = WDT_FLAG_RESET_SOC,
    };
    wdt_channel = wdt_install_timeout(wdt_dev, &cfg);
    if (wdt_channel < 0) {
        /* The RP2350 WDT rounds the timeout; retry with the maximum. */
        cfg.window.max = 8000;
        wdt_channel = wdt_install_timeout(wdt_dev, &cfg);
    }
    if (wdt_channel >= 0 && wdt_setup(wdt_dev, 0) != 0) {
        wdt_channel = -1;
    }
}

static void watchdog_feed(void)
{
    if (wdt_channel >= 0) {
        wdt_feed(wdt_dev, wdt_channel);
    }
}

/* ---------------------------- control thread ----------------------------- */

static void control_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    int64_t next = k_uptime_get();
    uint32_t t_ctrl = k_cycle_get_32();
    uint32_t tick = 0;
    uint32_t last_health_ms = 0;

    for (;;) {
        next += 1;
        const int64_t now64 = k_uptime_get();
        if (next > now64) {
            k_sleep(K_MSEC(next - now64));
        } else if (next < now64 - 10) {
            next = now64; /* fell far behind: resynchronise */
        }
        const uint32_t now_ms = k_uptime_get_32();
        tick++;

        /* ---- 1 kHz: drain the IMU FIFO (batched by the sensor itself). ---- */
        if (imu.ok) {
            static imu_raw_t raw[IMU_BATCH];
            int n = lsm6ds3_read(&imu, raw, IMU_BATCH);
            for (int i = 0; i < n; i++) {
                imu_decimator_push(&dec, &raw[i]);
            }
        }
#if CFG_DOPPLER_SOURCE_UART
        doppler_uart_poll(&doppler, now_ms);
#endif

        /* ---- 100 Hz: attitude estimator. ---- */
        if (tick % CONTROL_DIV == 0) {
            const uint32_t t = k_cycle_get_32();
            imu_sample_t s;
            if (imu.ok && imu_decimator_pop(&dec, &s)) {
                const float dt = (float)k_cyc_to_us_floor32(t - t_ctrl) * 1e-6f;
                dynamics_update(&dyn, &s, spd.speed_kmh / 3.6f, spd.valid, dt);
            }
            t_ctrl = t;
        }

        /* ---- 10 Hz: speed, display publication, telemetry. ---- */
        if (tick % UPDATE_DIV == 0) {
            radar_meas_t m;
            bool have = false;
            float last_snr = 0.0f;
#if CFG_DOPPLER_SOURCE_ANALOG
            if (doppler_ok) {
                if (doppler_analog_ready(&doppler)) {
                    doppler_analog_result(&doppler, &m, now_ms);
                    last_snr = m.snr_db;
                    have = true;
                } else {
                    doppler.n_late++;
                }
            }
#else
            have = doppler_uart_take(&doppler, &m, now_ms);
            last_snr = have ? m.snr_db : 0.0f;
#endif
            speed_tracker_update(&spd, have ? &m : NULL, now_ms, 0.1f);
            dynamics_output(&dyn, 0.1f);

            display_msg_t msg = {
                .dyn = dyn.out,
                .speed_kmh = spd.speed_kmh,
                .speed_valid = spd.valid,
                .radar_ok = doppler_ok && doppler.alive && spd.valid,
                .imu_ok = imu.ok && dyn.out.valid,
                .heartbeat = (tick / UPDATE_DIV) & 1,
            };
            if (k_msgq_put(&display_q, &msg, K_NO_WAIT) != 0) {
                /* queue full: drop the oldest snapshot and retry */
                display_msg_t stale;
                k_msgq_get(&display_q, &stale, K_NO_WAIT);
                k_msgq_put(&display_q, &msg, K_NO_WAIT);
            }

            printf("%lu,%.1f,%d,%.1f,%.1f,%.1f,%.3f,%.3f,%.1f\n", (unsigned long)now_ms,
                   (double)spd.speed_kmh, spd.valid ? 1 : 0, (double)dyn.out.roll_deg,
                   (double)dyn.out.pitch_deg, (double)dyn.out.yaw_rate_dps,
                   (double)dyn.out.g_long, (double)dyn.out.g_lat, (double)last_snr);
        }

        /* ---- 1 Hz: health checks and re-initialisation. ---- */
        if (now_ms - last_health_ms >= 1000) {
            last_health_ms = now_ms;
            gpio_pin_toggle_dt(&led);
            if (!imu.ok || imu.n_errors > 20) {
                imu.ok = false;
                if (lsm6ds3_init(&imu, &imu_bus)) {
                    dynamics_init(&dyn, &dyn_cfg);
                    memset(&dec, 0, sizeof dec);
                }
            }
        }

        /* ---- watchdog: fed only while control AND display are alive. ---- */
        if (now_ms - display_alive_ms < 1000) {
            watchdog_feed();
        }
    }
}

K_THREAD_DEFINE(mdf_control, 4096, control_thread_fn, NULL, NULL, NULL,
                PRIO_CONTROL, 0, SYS_FOREVER_MS);

/* ---------------------------- display thread ----------------------------- */

static void display_thread_fn(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    static render_fb_t fb;

    for (;;) {
        display_msg_t msg;
        const int rc = k_msgq_get(&display_q, &msg, K_SECONDS(2));
        if (rc != 0) {
            continue; /* nothing new: the control thread is checked by the WDT */
        }

        render_status_t st = {
            .radar_ok = msg.radar_ok,
            .imu_ok = msg.imu_ok,
            .heartbeat = msg.heartbeat,
        };
        speed_tracker_t spd_view = {
            .speed_kmh = msg.speed_kmh,
            .valid = msg.speed_valid,
        };
        render_dashboard(&fb, &st, &msg.dyn, &spd_view);
        if (!ssd1306_flush(&oled, fb.fb)) {
            /* Display errors are handled here: this thread owns the OLED. */
            if (ssd1306_init(&oled, &oled_bus, CFG_OLED_ADDR)) {
                oled.shadow_valid = false;
            }
        }
        display_alive_ms = k_uptime_get_32();
    }
}

K_THREAD_DEFINE(mdf_display, 4096, display_thread_fn, NULL, NULL, NULL,
                PRIO_DISPLAY, 0, SYS_FOREVER_MS);

/* --------------------------------- main ---------------------------------- */

static void print_banner(bool imu_ok, bool oled_ok)
{
    printf("\n# %s %s (zephyr)\n", CFG_FW_NAME, CFG_FW_VERSION);
    printf("# board: %s\n", CONFIG_BOARD);
    printf("# doppler: %s, hz_per_kmh=%.2f, mount=%.0f deg\n",
#if CFG_DOPPLER_SOURCE_ANALOG
           "analog",
#else
           "uart",
#endif
           (double)CFG_DOPPLER_HZ_PER_KMH, (double)CFG_DOPPLER_MOUNT_ANGLE_DEG);
    printf("# imu: %s (addr 0x%02X), oled: %s\n", imu_ok ? "ok" : "NOT FOUND", imu.addr,
           oled_ok ? "ok" : "NOT FOUND");
    printf("# telemetry: t_ms,speed_kmh,speed_valid,roll_deg,pitch_deg,yaw_dps,g_long,g_lat,snr_db\n");
}

int main(void)
{
    if (!gpio_is_ready_dt(&led)) {
        printk("LED device not ready\n");
    } else {
        gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
    }

    i2cb_init(&imu_bus, CFG_IMU_I2C, CFG_IMU_SDA_GPIO, CFG_IMU_SCL_GPIO, CFG_IMU_I2C_BAUD);
    i2cb_init(&oled_bus, CFG_OLED_I2C, CFG_OLED_SDA_GPIO, CFG_OLED_SCL_GPIO, CFG_OLED_I2C_BAUD);

    bool imu_ok = lsm6ds3_init(&imu, &imu_bus);
    bool oled_ok = ssd1306_init(&oled, &oled_bus, CFG_OLED_ADDR);

    doppler_ok = true;
#if CFG_DOPPLER_SOURCE_ANALOG
    const doppler_band_t band = {
        DOPPLER_BAND_FMIN_HZ, DOPPLER_BAND_FMAX_HZ, DOPPLER_MIN_SNR_DB, DOPPLER_MIN_AMP_V
    };
    doppler_ok = doppler_analog_init(&doppler, doppler_buf, CFG_DOPPLER_BLOCK_SAMPLES,
                                     CFG_DOPPLER_SAMPLE_HZ, CFG_DOPPLER_FFT_SIZE,
                                     CFG_DOPPLER_HZ_PER_KMH, CFG_DOPPLER_MOUNT_ANGLE_DEG, &band);
    if (doppler_ok) {
        doppler_analog_start(&doppler);
    }
#else
    doppler_uart_init(&doppler, CFG_DOPPLER_UART, CFG_DOPPLER_UART_TX_GPIO, CFG_DOPPLER_UART_RX_GPIO,
                      CFG_DOPPLER_UART_BAUD, CFG_DOPPLER_UART_UNIT_TO_KMH,
                      CFG_DOPPLER_UART_TIMEOUT_MS);
#endif

    speed_tracker_init(&spd, &speed_cfg);
    dynamics_init(&dyn, &dyn_cfg);
    memset(&dec, 0, sizeof dec);

    print_banner(imu_ok, oled_ok);

    display_alive_ms = k_uptime_get_32(); /* one second of grace at boot */
    watchdog_start();

    k_thread_start(mdf_display);
    k_thread_start(mdf_control);
    return 0;
}
