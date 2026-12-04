#include "doppler_analog.h"

#include <math.h>

#ifndef MDF_ZEPHYR_PORT
#include "hardware/adc.h"
#include "hardware/dma.h"

#include "../../config/board_config.h"
#endif

/*
 * Block estimation is hardware independent (shared by the Pico SDK build and
 * the Zephyr port); only the capture (init/start/ready) below is backend
 * specific.
 */
void doppler_analog_process_block(doppler_analog_t *d, radar_meas_t *m, uint32_t now_ms)
{
    d->n_blocks++;
    m->t_ms = now_ms;
    m->snr_db = 0.0f;
    /* Sensor health: a connected front-end always delivers some noise; a
     * disconnected or unpowered sensor leaves a flat ADC reading. */
    float acc = 0.0f;
    for (int i = 0; i < d->n; i++) {
        const float x = ((float)d->buf[i] - 2048.0f) * (3.3f / 4095.0f);
        acc += x * x;
    }
    d->rms_v = sqrtf(acc / (float)d->n);
    d->alive = d->rms_v > 0.003f;
    if (!d->alive) {
        d->n_dead++;
    }
    if (dsp_is_saturated(d->buf, d->n)) {
        d->n_saturated++;
    }
    if (dsp_doppler_estimate(d->buf, d->n, d->fs_hz, 3.3f, &d->band, &d->fft, &d->last)) {
        m->valid = true;
        m->speed_kmh = doppler_hz_to_kmh(d->last.freq_hz, d->hz_per_kmh, d->cos_mount);
        d->n_valid++;
    } else {
        m->valid = false;
        m->speed_kmh = 0.0f;
    }
    m->snr_db = d->last.snr_db;
}

#ifndef MDF_ZEPHYR_PORT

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

    adc_init();
    adc_gpio_init(CFG_DOPPLER_ADC_GPIO);
    adc_set_clkdiv(48000000.0f / fs_hz - 1.0f);
    adc_select_input(0);
    adc_fifo_setup(true, true, 1, false, false);

    d->dma_ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(d->dma_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    dma_channel_configure(d->dma_ch, &c, buf, &adc_hw->fifo, (uint)n, false);
    return true;
}

void doppler_analog_start(doppler_analog_t *d)
{
    adc_run(false);
    adc_fifo_drain();
    dma_channel_set_write_addr(d->dma_ch, d->buf, false);
    dma_channel_set_trans_count(d->dma_ch, (uint)d->n, false);
    dma_channel_start(d->dma_ch);
    adc_run(true);
    d->running = true;
    d->ready = false;
}

bool doppler_analog_ready(doppler_analog_t *d)
{
    return d->running && !dma_channel_is_busy(d->dma_ch);
}

void doppler_analog_result(doppler_analog_t *d, radar_meas_t *m, uint32_t now_ms)
{
    doppler_analog_process_block(d, m, now_ms);
    doppler_analog_start(d);
}

#endif /* !MDF_ZEPHYR_PORT */
