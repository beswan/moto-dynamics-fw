#include "dynamics.h"

#include <math.h>
#include <string.h>

#define RAD_TO_DEG 57.29577951f

void dynamics_init(dynamics_t *d, const dyn_cfg_t *cfg)
{
    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
    const float fs = 100.0f; /* decimated IMU rate */
    biquad_lpf_init(&d->axf, cfg->accel_lpf_hz, fs);
    biquad_lpf_init(&d->ayf, cfg->accel_lpf_hz, fs);
    biquad_lpf_init(&d->azf, cfg->accel_lpf_hz, fs);
    biquad_lpf_init(&d->rf, 5.0f, fs);
    d->aligned = false;
    d->out.valid = false;
}

void dynamics_update(dynamics_t *d, const imu_sample_t *s, float speed_mps,
                     bool speed_valid, float dt_s)
{
    const dyn_cfg_t *c = &d->cfg;
    if (dt_s <= 0.0f || dt_s > 0.1f) {
        dt_s = 0.01f;
    }

    /* Bias-corrected body rates. */
    const float p = s->p - d->bias[0];
    const float q = s->q - d->bias[1];
    const float r = s->r - d->bias[2];

    /* Low-pass filtered specific force (vibration suppression). */
    const float ax = biquad_run(&d->axf, s->ax);
    const float ay = biquad_run(&d->ayf, s->ay);
    const float az = biquad_run(&d->azf, s->az);
    const float amag = sqrtf(ax * ax + ay * ay + az * az);

    /* Motion detection from the IMU alone (used when no speed is available). */
    const bool quiet = fabsf(p) < c->still_rate && fabsf(q) < c->still_rate &&
                       fabsf(r) < c->still_rate && fabsf(amag - MDF_GRAVITY) < 0.15f * MDF_GRAVITY;

    /* Weighting between accelerometer tilt (slow) and cornering relation (fast). */
    float w_low, w_high;
    if (speed_valid) {
        const float v = fabsf(speed_mps);
        w_low = clampf((c->v_high_mps - v) / (c->v_high_mps - c->v_low_mps), 0.0f, 1.0f);
        w_high = 1.0f - w_low;
    } else {
        w_low = quiet ? 1.0f : 0.0f;
        w_high = 0.0f;
    }
    const bool still = quiet && (!speed_valid || fabsf(speed_mps) < 0.5f * c->v_low_mps);

    /* Strap-down integration. */
    d->roll += p * dt_s;
    d->pitch += q * dt_s;

    /* Measurement 1: gravity direction from the accelerometers. */
    const float roll_acc = atan2f(ay, az);
    const float pitch_acc = atan2f(ax, sqrtf(ay * ay + az * az));

    /* Measurement 2: steady-state cornering, tan(roll) = v * yaw_rate / g. */
    float roll_dyn = 0.0f;
    if (speed_valid) {
        roll_dyn = atan2f(speed_mps * r, MDF_GRAVITY);
    }

    d->t_run += dt_s;
    if (!d->aligned) {
        if (still) {
            d->roll = roll_acc;
            d->pitch = pitch_acc;
            d->aligned = true;
        } else if (d->t_run > 2.0f) {
            /* Never seen stationary (powered on while riding): start from the best blend. */
            d->roll = w_low * roll_acc + w_high * roll_dyn;
            d->pitch = w_low * pitch_acc;
            d->aligned = true;
        }
    } else {
        const float k_acc = 1.0f - expf(-dt_s / c->tau_acc_s);
        const float k_dyn = 1.0f - expf(-dt_s / c->tau_dyn_s);
        d->roll += k_acc * w_low * (roll_acc - d->roll) + k_dyn * w_high * (roll_dyn - d->roll);
        d->pitch += k_acc * w_low * (pitch_acc - d->pitch);
    }
    d->roll = clampf(d->roll, -c->roll_limit, c->roll_limit);
    d->pitch = clampf(d->pitch, -0.8f, 0.8f);

    /* Gyro bias learning: zero-rate update when still, slow trim when cornering. */
    if (still) {
        const float kb = 1.0f - expf(-dt_s / c->tau_bias_s);
        d->bias[0] += kb * p;
        d->bias[1] += kb * q;
        d->bias[2] += kb * r;
    } else if (w_high > 0.5f) {
        /* Persistent lean error means the roll-rate gyro bias is off: trim it,
         * but only on the long-term average so that lean-in transients (where
         * the integrated angle legitimately lags the steady-state relation)
         * leave no permanent offset. */
        const float res = roll_dyn - d->roll;
        d->err_lpf += (dt_s / c->tau_err_s) * (res - d->err_lpf);
        d->bias[0] -= (dt_s / (c->tau_trim_s * c->tau_dyn_s)) * d->err_lpf;
    }

    /* Linear acceleration = specific force + gravity (expressed in the body frame). */
    /* Horizontal-plane lateral acceleration (v * yaw_rate / g in a steady turn). */
    const float cr = cosf(d->roll);
    const float g_long = (ax - MDF_GRAVITY * sinf(d->pitch)) / MDF_GRAVITY;
    const float g_lat = (MDF_GRAVITY * sinf(d->roll) - ay) / (MDF_GRAVITY * (cr < 0.5f ? 0.5f : cr));

    dyn_output_t *o = &d->out;
    o->roll_deg = d->roll * RAD_TO_DEG;
    o->pitch_deg = d->pitch * RAD_TO_DEG;
    o->roll_rate_dps = p * RAD_TO_DEG;
    o->yaw_rate_dps = biquad_run(&d->rf, r) * RAD_TO_DEG;
    o->g_long = g_long;
    o->g_lat = g_lat;
    /* Combined acceleration vector (gravity + linear acceleration = what the
     * accelerometer measures): magnitude and direction. Displayed on the
     * dashboard as the "G" readout; direction is the tilt of the vector from
     * the bike's vertical axis, + = pushed to the right (outward in a left
     * turn), 0 deg = aligned with the bike z axis. */
    o->g_mag = amag / MDF_GRAVITY;
    o->g_dir_deg = atan2f(-ay, az) * RAD_TO_DEG;
    o->still = still;
    /* The attitude solution is meaningless if the accelerometers are saturated
     * or dead (e.g. 0 g when falling / disconnected). */
    o->valid = d->aligned && amag > 0.3f * MDF_GRAVITY && amag < 3.0f * MDF_GRAVITY;
}

static void track_peak(float *peak, float v, float decay)
{
    const float mag = fabsf(v);
    if (mag >= fabsf(*peak)) {
        *peak = v;
    } else if (*peak > 0.0f) {
        *peak -= decay;
        if (*peak < 0.0f) *peak = 0.0f;
    } else if (*peak < 0.0f) {
        *peak += decay;
        if (*peak > 0.0f) *peak = 0.0f;
    }
}

void dynamics_output(dynamics_t *d, float dt_s)
{
    if (dt_s <= 0.0f || dt_s > 0.5f) {
        dt_s = 0.1f;
    }
    dyn_output_t *o = &d->out;
    track_peak(&o->roll_peak_deg, o->roll_deg, 15.0f * dt_s);
    track_peak(&o->g_long_max, o->g_long, 0.5f * dt_s);
    track_peak(&o->g_long_min, -o->g_long, 0.5f * dt_s);
    track_peak(&o->g_lat_max, o->g_lat, 0.5f * dt_s);
    track_peak(&o->g_lat_min, -o->g_lat, 0.5f * dt_s);
}
