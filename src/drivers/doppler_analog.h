/*
 * doppler_analog.h - analog Doppler IF input: ADC + DMA block capture and
 * frequency estimation. Conversion to ground speed uses the Doppler constant
 * (Hz per km/h) and the mounting angle.
 */
#ifndef MDF_DRIVERS_DOPPLER_ANALOG_H
#define MDF_DRIVERS_DOPPLER_ANALOG_H

#include <stdbool.h>
#include <stdint.h>

#include "../app/speed_tracker.h"
#include "../core/dsp.h"

typedef struct {
    uint16_t *buf;
    int n;
    float fs_hz;
    float hz_per_kmh;
    float cos_mount;     /* cos(mounting angle) */
    fft_t fft;
    doppler_band_t band;
    int dma_ch;
    bool running;
    bool ready;
    uint32_t n_blocks;
    uint32_t n_valid;
    uint32_t n_saturated;
    uint32_t n_late;     /* update tick found the block unfinished */
    uint32_t n_dead;     /* blocks with no signal at all (sensor disconnected / unpowered) */
    bool alive;          /* signal (tone or noise) seen in the latest block */
    float rms_v;
    doppler_result_t last;
} doppler_analog_t;

bool doppler_analog_init(doppler_analog_t *d, uint16_t *buf, int n, float fs_hz, int fft_size,
                         float hz_per_kmh, float mount_angle_deg, const doppler_band_t *band);

void doppler_analog_start(doppler_analog_t *d);

/* True when the current block has been captured completely. */
bool doppler_analog_ready(doppler_analog_t *d);

/* Estimates the tone in the captured block, writes a measurement and starts the next block. */
void doppler_analog_result(doppler_analog_t *d, radar_meas_t *m, uint32_t now_ms);

/* Hardware-independent estimation of a fully captured block (no restart).
 * Shared by all capture backends. */
void doppler_analog_process_block(doppler_analog_t *d, radar_meas_t *m, uint32_t now_ms);

#endif /* MDF_DRIVERS_DOPPLER_ANALOG_H */
