#include "filter.h"

#include <math.h>

void biquad_lpf_init(biquad_t *f, float fc_hz, float fs_hz)
{
    const float k = tanf(3.14159265f * fc_hz / fs_hz);
    const float q = 0.70710678f; /* Butterworth */
    const float k2 = k * k;
    const float norm = 1.0f / (1.0f + k / q + k2);

    f->b0 = k2 * norm;
    f->b1 = 2.0f * f->b0;
    f->b2 = f->b0;
    /* H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2) */
    f->a1 = 2.0f * (k2 - 1.0f) * norm;
    f->a2 = (1.0f - k / q + k2) * norm;
    f->z1 = 0.0f;
    f->z2 = 0.0f;
}

void biquad_reset(biquad_t *f, float y)
{
    /* Steady state of TDF-II for a constant input equal to y (DC gain = 1). */
    f->z1 = y * (f->b1 - f->a1 + f->b2 - f->a2);
    f->z2 = y * (f->b2 - f->a2);
}

float median3(float a, float b, float c)
{
    float m;
    if (a > b) { m = a; a = b; b = m; }
    if (b > c) { b = c; }
    if (a > b) { b = a; }
    return b;
}
