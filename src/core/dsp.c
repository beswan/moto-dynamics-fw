#include "dsp.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define TWO_PI 6.28318530718f

bool fft_init(fft_t *f, int n)
{
    if (n < 2 || (n & (n - 1)) != 0) {
        return false;
    }
    memset(f, 0, sizeof(*f));
    f->n = n;
    f->cos_tab = malloc(sizeof(float) * (n / 2));
    f->sin_tab = malloc(sizeof(float) * (n / 2));
    f->bit_rev = malloc(sizeof(uint16_t) * n);
    f->re = malloc(sizeof(float) * n);
    f->im = malloc(sizeof(float) * n);
    if (!f->cos_tab || !f->sin_tab || !f->bit_rev || !f->re || !f->im) {
        fft_free(f);
        return false;
    }
    for (int i = 0; i < n / 2; i++) {
        f->cos_tab[i] = cosf(TWO_PI * i / n);
        f->sin_tab[i] = -sinf(TWO_PI * i / n); /* forward FFT uses e^{-j..} */
    }
    int bits = 0;
    while ((1 << bits) < n) {
        bits++;
    }
    for (int i = 0; i < n; i++) {
        int r = 0;
        for (int b = 0; b < bits; b++) {
            r = (r << 1) | ((i >> b) & 1);
        }
        f->bit_rev[i] = (uint16_t)r;
    }
    return true;
}

void fft_free(fft_t *f)
{
    free(f->cos_tab);
    free(f->sin_tab);
    free(f->bit_rev);
    free(f->re);
    free(f->im);
    memset(f, 0, sizeof(*f));
}

/* Iterative radix-2 Cooley-Tukey FFT, decimation in time. */
void fft_forward(const fft_t *f, float *re, float *im)
{
    const int n = f->n;
    for (int i = 0; i < n; i++) {
        const int j = f->bit_rev[i];
        if (j > i) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        const int half = len >> 1;
        const int step = n / len;
        for (int i = 0; i < n; i += len) {
            for (int k = 0; k < half; k++) {
                const int t = k * step;
                const float wr = f->cos_tab[t];
                const float wi = f->sin_tab[t];
                const int a = i + k;
                const int b = a + half;
                const float xr = re[b] * wr - im[b] * wi;
                const float xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr;
                im[b] = im[a] - xi;
                re[a] += xr;
                im[a] += xi;
            }
        }
    }
}

static int cmpf(const void *a, const void *b)
{
    const float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

bool dsp_is_saturated(const uint16_t *raw, int n)
{
    int rails = 0;
    for (int i = 0; i < n; i++) {
        if (raw[i] <= 5 || raw[i] >= 4090) {
            rails++;
        }
    }
    return rails * 50 > n; /* > 2 % */
}

bool dsp_doppler_estimate(const uint16_t *raw, int n, float fs_hz, float full_scale_v,
                          const doppler_band_t *band, const fft_t *fft, doppler_result_t *out)
{
    const int nf = fft->n;
    const float scale = full_scale_v / 4095.0f;
    float mean = 0.0f;
    for (int i = 0; i < n; i++) {
        mean += (float)raw[i];
    }
    mean /= (float)n;

    /* Remove DC, apply a Hann window, zero-pad to the FFT length. */
    float wsum = 0.0f;
    for (int i = 0; i < n; i++) {
        const float w = 0.5f - 0.5f * cosf(TWO_PI * i / (float)(n - 1));
        fft->re[i] = ((float)raw[i] - mean) * scale * w;
        fft->im[i] = 0.0f;
        wsum += w;
    }
    for (int i = n; i < nf; i++) {
        fft->re[i] = 0.0f;
        fft->im[i] = 0.0f;
    }
    fft_forward(fft, fft->re, fft->im);

    const int k_lo = (int)(band->f_min_hz * nf / fs_hz);
    int k_hi = (int)(band->f_max_hz * nf / fs_hz);
    if (k_hi > nf / 2 - 2) {
        k_hi = nf / 2 - 2;
    }
    if (k_hi - k_lo < 4) {
        return false;
    }

    /* Robust noise floor: median magnitude inside the search band. */
    const int nb = k_hi - k_lo + 1;
    float mag[512];
    const int stride = (nb > 512) ? (nb + 511) / 512 : 1;
    int nm = 0;
    for (int k = k_lo; k <= k_hi && nm < 512; k += stride) {
        mag[nm++] = sqrtf(fft->re[k] * fft->re[k] + fft->im[k] * fft->im[k]);
    }
    qsort(mag, nm, sizeof(float), cmpf);
    const float floor_mag = mag[nm / 2];

    int kp = k_lo;
    float peak = 0.0f;
    for (int k = k_lo; k <= k_hi; k++) {
        const float m = sqrtf(fft->re[k] * fft->re[k] + fft->im[k] * fft->im[k]);
        if (m > peak) {
            peak = m;
            kp = k;
        }
    }
    if (peak <= 0.0f || floor_mag <= 0.0f) {
        return false;
    }

    /* Amplitude of a sinusoid under a Hann window: 2|X| / sum(w). */
    const float amp = 2.0f * peak / wsum;
    const float snr_db = 20.0f * log10f(peak / floor_mag);
    out->floor_amp_v = 2.0f * floor_mag / wsum;
    out->peak_bin = kp;
    out->amp_v = amp;
    out->snr_db = snr_db;
    if (snr_db < band->min_snr_db || amp < band->min_amp_v) {
        return false;
    }

    /* Parabolic interpolation on log magnitude for sub-bin resolution. */
    const float la = logf(sqrtf(fft->re[kp - 1] * fft->re[kp - 1] + fft->im[kp - 1] * fft->im[kp - 1]));
    const float lb = logf(peak);
    const float lc = logf(sqrtf(fft->re[kp + 1] * fft->re[kp + 1] + fft->im[kp + 1] * fft->im[kp + 1]));
    float delta = 0.0f;
    const float den = la - 2.0f * lb + lc;
    if (den < -1e-9f) {
        delta = 0.5f * (la - lc) / den;
        if (delta > 0.5f) delta = 0.5f;
        if (delta < -0.5f) delta = -0.5f;
    }
    out->freq_hz = ((float)kp + delta) * fs_hz / (float)nf;
    return out->freq_hz >= band->f_min_hz && out->freq_hz <= band->f_max_hz;
}
