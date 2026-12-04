#include "speed_tracker.h"

#include <math.h>
#include <string.h>

#include "../core/filter.h"

void speed_tracker_init(speed_tracker_t *s, const speed_cfg_t *cfg)
{
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
}

void speed_tracker_update(speed_tracker_t *s, const radar_meas_t *m, uint32_t now_ms, float dt_s)
{
    if (dt_s <= 0.0f || dt_s > 0.5f) {
        dt_s = 0.1f;
    }

    if (m && m->valid) {
        /* Median-of-3 removes single-block outliers (e.g. a vibrational burst). */
        float v = m->speed_kmh;
        if (s->hist_n >= 3) {
            v = median3(s->hist[0], s->hist[1], s->hist[2]);
        }
        s->hist[0] = s->hist[1];
        s->hist[1] = s->hist[2];
        s->hist[2] = m->speed_kmh;
        if (s->hist_n < 3) {
            s->hist_n++;
        }
        s->last_valid_ms = now_ms;

        if (!s->initialized) {
            /* Power-on while already rolling: start from the measurement, not from zero. */
            s->initialized = true;
            s->speed_kmh = m->speed_kmh;
            s->accel_mps2 = 0.0f;
            s->valid = true;
        }

        const float pred = s->speed_kmh + s->accel_mps2 * 3.6f * dt_s;
        float r = v - pred;
        const float gate = s->cfg.max_accel_mps2 * 3.6f * dt_s + 1.0f;
        if (fabsf(r) > gate) {
            /* Accept only up to the gate: large jumps are treated as glitches. */
            r = signf(r) * gate;
            s->n_rejected++;
        }
        const float alpha = 1.0f - expf(-dt_s / s->cfg.tau_s);
        const float beta = alpha * alpha / (2.0f - alpha);
        s->speed_kmh = pred + alpha * r;
        s->accel_mps2 += beta * r / (3.6f * dt_s);
        s->valid = true;
    } else {
        const uint32_t age = now_ms - s->last_valid_ms;
        if (age > s->cfg.hold_ms) {
            if (s->speed_kmh < s->cfg.settle_kmh) {
                /* A radar sees no tone from a stationary target: report stop. */
                s->speed_kmh = 0.0f;
                s->accel_mps2 = 0.0f;
                s->valid = true;
            } else {
                s->valid = false;
            }
        }
        if (s->valid) {
            /* coast on the last known acceleration while bridging */
            s->speed_kmh += s->accel_mps2 * 3.6f * dt_s;
            s->accel_mps2 *= 0.9f;
        }
    }

    if (!s->valid) {
        s->stationary = false;
        return;
    }
    if (s->speed_kmh <= 0.0f) {
        s->speed_kmh = 0.0f;
        s->accel_mps2 *= 0.5f;
    }
    /* A radar reading below the snap threshold is direct evidence of a standstill,
     * even while the acceleration state is still settling after hard braking. */
    const bool slow_reading = m && m->valid && m->speed_kmh < s->cfg.snap_kmh;
    s->stationary = s->speed_kmh < s->cfg.snap_kmh && (slow_reading || fabsf(s->accel_mps2) < 0.6f);
    if (s->stationary) {
        s->speed_kmh = 0.0f;
        s->accel_mps2 = 0.0f;
        /* Drop the median history so a restart is not delayed by stale zeros. */
        s->hist_n = 0;
    }
}
