/*
 * dsp.h - Doppler frequency estimation (FFT based, hardware independent).
 */
#ifndef MDF_CORE_DSP_H
#define MDF_CORE_DSP_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int n;
    float *cos_tab; /* n/2 entries */
    float *sin_tab; /* n/2 entries */
    uint16_t *bit_rev;
    float *re;
    float *im;
} fft_t;

bool fft_init(fft_t *f, int n); /* n must be a power of two */
void fft_free(fft_t *f);
/* In-place forward FFT of length f->n on caller-provided buffers. */
void fft_forward(const fft_t *f, float *re, float *im);

typedef struct {
    float f_min_hz;     /* lowest Doppler frequency considered */
    float f_max_hz;     /* highest Doppler frequency considered */
    float min_snr_db;   /* peak must exceed the noise floor by this much */
    float min_amp_v;    /* peak amplitude must exceed this (volts at the ADC pin) */
} doppler_band_t;

typedef struct {
    float freq_hz;
    float snr_db;
    float amp_v;
    int peak_bin;
    float floor_amp_v;
} doppler_result_t;

/*
 * Estimates the dominant Doppler tone in one block of raw 12-bit ADC samples.
 * Returns true when a tone passes the SNR and amplitude thresholds.
 * `full_scale_v` is the ADC reference voltage (3.3f on the XIAO RP2350).
 */
bool dsp_doppler_estimate(const uint16_t *raw, int n, float fs_hz, float full_scale_v,
                          const doppler_band_t *band, const fft_t *fft, doppler_result_t *out);

/* Converts a Doppler frequency to ground speed [km/h]. */
static inline float doppler_hz_to_kmh(float freq_hz, float hz_per_kmh, float cos_mount_angle)
{
    return freq_hz / (hz_per_kmh * cos_mount_angle);
}

/* True when more than 2 % of the samples touch the ADC rails (front-end saturation). */
bool dsp_is_saturated(const uint16_t *raw, int n);

#endif /* MDF_CORE_DSP_H */
