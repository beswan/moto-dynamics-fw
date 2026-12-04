/*
 * doppler_analog_zephyr.c - analog Doppler IF capture on the Zephyr ADC API.
 *
 * The Pico SDK backend samples the radar IF signal with a free-running ADC +
 * DMA at 10 kHz. The Zephyr RP2350 ADC driver exposes no equivalent hardware
 * pacing, so this backend captures the block in a dedicated low-priority
 * sampling thread that is paced with absolute deadlines (k_cycle_get_32):
 * each sample is taken, then the thread busy-waits the remainder of the
 * 100 us period. Higher-priority threads (control, display) preempt the
 * sampler, so the sampling jitter is bounded but the CPU is fully loaded
 * while a block is in flight — acceptable for this always-on vehicle
 * display. A PIO- or timer-triggered FIFO capture is the natural follow-up
 * if power consumption matters.
 *
 * Block ownership follows the original design: capture and estimation never
 * overlap. The sampler waits on capture_start, fills the block, raises
 * "ready"; the 10 Hz loop processes the block and re-arms the capture.
 */
#include "drivers/doppler_analog.h"

#include <math.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>

#define ADC_CHANNEL_ID 0 /* GPIO26 / D0 / A0, matches CFG_DOPPLER_ADC_GPIO */

static const struct device *adc_dev;
static doppler_analog_t *sampler_target;
static struct adc_channel_cfg adc_cfg = {
    .channel_id = ADC_CHANNEL_ID,
    .gain = ADC_GAIN_1,
    .reference = ADC_REF_INTERNAL,
    .acquisition_time = ADC_ACQ_TIME_DEFAULT,
    /* Since Zephyr v4.x the sample resolution is configured in
     * struct adc_sequence (see adc_read_one), not here. */
};

static K_SEM_DEFINE(capture_start, 0, 1);
static K_SEM_DEFINE(capture_done, 0, 1);
static volatile bool block_ready;

static int adc_read_one(uint16_t *out)
{
    int32_t raw = 0;
    struct adc_sequence seq = {
        .channels = BIT(ADC_CHANNEL_ID),
        .buffer = &raw,
        .buffer_size = sizeof raw,
        .resolution = 12,
        .oversampling = 0,
        .calibrate = false,
    };
    const int rc = adc_read(adc_dev, &seq);
    if (rc == 0) {
        *out = (uint16_t)raw;
    }
    return rc;
}

static void sampler_thread_fn(void *p1, void *p2, void *p3)
{
    doppler_analog_t *d = sampler_target;
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    for (;;) {
        k_sem_take(&capture_start, K_FOREVER);
        block_ready = false;

        const uint32_t period_cyc = k_us_to_cyc_ceil32(
            (uint32_t)(1000000.0f / d->fs_hz + 0.5f));
        uint32_t next = k_cycle_get_32();

        for (int i = 0; i < d->n; i++) {
            uint16_t sample = 0;
            if (adc_read_one(&sample) != 0) {
                sample = 2048; /* mid-rail on a failed conversion */
            }
            d->buf[i] = sample;
            next += period_cyc;
            const int32_t remaining = (int32_t)(next - k_cycle_get_32());
            if (remaining > 0) {
                k_busy_wait(k_cyc_to_us_ceil32((uint32_t)remaining));
            }
        }

        block_ready = true;
        k_sem_give(&capture_done);
    }
}

K_THREAD_DEFINE(mdf_sampler, 1536, sampler_thread_fn, NULL, NULL, NULL,
                5, 0, SYS_FOREVER_MS);

bool doppler_analog_init(doppler_analog_t *d, uint16_t *buf, int n, float fs_hz, int fft_size,
                         float hz_per_kmh, float mount_angle_deg, const doppler_band_t *band)
{
    for (int i = 0; i < n; i++) {
        buf[i] = 0;
    }
    *d = (doppler_analog_t){ 0 };
    d->buf = buf;
    d->n = n;
    d->fs_hz = fs_hz;
    d->hz_per_kmh = hz_per_kmh;
    d->cos_mount = cosf(mount_angle_deg * 3.14159265f / 180.0f);
    d->band = *band;
    if (!fft_init(&d->fft, fft_size)) {
        return false;
    }

    adc_dev = DEVICE_DT_GET(DT_NODELABEL(adc));
    if (!device_is_ready(adc_dev)) {
        return false;
    }
    if (adc_channel_setup(adc_dev, &adc_cfg) != 0) {
        return false;
    }

    sampler_target = d;
    k_thread_start(mdf_sampler);
    return true;
}

void doppler_analog_start(doppler_analog_t *d)
{
    d->running = true;
    block_ready = false;
    k_sem_give(&capture_start);
}

bool doppler_analog_ready(doppler_analog_t *d)
{
    return d->running && block_ready;
}

void doppler_analog_result(doppler_analog_t *d, radar_meas_t *m, uint32_t now_ms)
{
    doppler_analog_process_block(d, m, now_ms);
    doppler_analog_start(d);
}
