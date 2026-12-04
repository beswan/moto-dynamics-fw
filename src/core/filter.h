/*
 * filter.h - hardware-independent scalar filters used by the dynamics pipeline.
 *
 * Everything in src/core is plain C99 with no SDK dependencies so that it can
 * be unit-tested on the host (see tests/).
 */
#ifndef MDF_CORE_FILTER_H
#define MDF_CORE_FILTER_H

#include <stdbool.h>

typedef struct {
    float b0, b1, b2, a1, a2;
    float z1, z2;
} biquad_t;

/* Second-order Butterworth low-pass (transposed direct form II). */
void biquad_lpf_init(biquad_t *f, float fc_hz, float fs_hz);
void biquad_reset(biquad_t *f, float y);

static inline float biquad_run(biquad_t *f, float x)
{
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float signf(float v)
{
    return (v > 0.0f) - (v < 0.0f);
}

float median3(float a, float b, float c);

#endif /* MDF_CORE_FILTER_H */
