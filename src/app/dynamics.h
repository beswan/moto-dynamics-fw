/*
 * dynamics.h - motorcycle attitude and acceleration estimator.
 *
 * Body frame (right-handed, fixed to the motorcycle):
 *   x : forward
 *   y : left
 *   z : up
 * A level, stationary bike therefore measures (ax, ay, az) ~= (0, 0, +g).
 *
 * Lean (roll) of a single-track vehicle cannot be read from the accelerometer
 * while cornering: gravity and centripetal acceleration cancel laterally.
 * The estimator integrates the roll-rate gyro and corrects it with
 *   - accelerometer tilt when the bike is slow or stationary
 *   - the steady-cornering relation  tan(roll) = v * yaw_rate / g  when moving.
 */
#ifndef MDF_APP_DYNAMICS_H
#define MDF_APP_DYNAMICS_H

#include <stdbool.h>
#include <stdint.h>

#include "../core/filter.h"

#define MDF_GRAVITY 9.80665f

typedef struct {
    float ax, ay, az; /* specific force [m/s^2] */
    float p, q, r;    /* roll rate (+right) [rad/s], pitch rate (+nose up), yaw rate (+right) */
} imu_sample_t;

typedef struct {
    float tau_acc_s;   /* correction time constant, accelerometer tilt */
    float tau_dyn_s;   /* correction time constant, cornering relation */
    float tau_bias_s;  /* gyro bias learning time constant */
    float tau_trim_s;  /* slow roll-gyro bias trim while cornering */
    float tau_err_s;   /* averaging time of the lean error feeding the trim */
    float v_low_mps;   /* <= this : accelerometer tilt is fully trusted */
    float v_high_mps;  /* >= this : cornering relation is fully trusted */
    float still_rate;  /* |gyro| below this [rad/s] counts as "not rotating" */
    float accel_lpf_hz;
    float roll_limit;  /* rad, sanity clamp */
} dyn_cfg_t;

#define DYN_CFG_DEFAULT { 0.5f, 2.5f, 2.0f, 60.0f, 20.0f, 1.5f, 4.0f, 0.04f, 6.0f, 1.2f }

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_rate_dps;
    float roll_rate_dps;
    float g_long;      /* longitudinal acceleration, + forward [g] */
    float g_lat;       /* + to the right [g] */
    float g_mag;       /* |gravity + linear acceleration| (measured specific force) [g] */
    float g_dir_deg;   /* direction of that vector: tilt from the body +z (up) axis,
                          + = tilted to the right (-y), 0 = straight "up" [deg] */
    bool valid;
    bool still;
    /* peak-hold values, decay slowly */
    float roll_peak_deg;
    float g_long_max, g_long_min;
    float g_lat_max, g_lat_min;
} dyn_output_t;

typedef struct {
    dyn_cfg_t cfg;
    float roll, pitch;   /* rad */
    float bias[3];       /* gyro bias [rad/s], raw gyro axes */
    biquad_t axf, ayf, azf;
    biquad_t rf;         /* yaw rate display filter */
    float accel_mag_lpf;
    float t_run;
    float err_lpf;
    bool aligned;
    dyn_output_t out;
} dynamics_t;

void dynamics_init(dynamics_t *d, const dyn_cfg_t *cfg);

/*
 * Called with every decimated IMU sample (100 Hz). `speed_mps` is the ground
 * speed; when `speed_valid` is false the estimator relies on its own
 * motion detection only.
 */
void dynamics_update(dynamics_t *d, const imu_sample_t *s, float speed_mps,
                     bool speed_valid, float dt_s);

/* Refreshes the output struct (call at the display rate). */
void dynamics_output(dynamics_t *d, float dt_s);

#endif /* MDF_APP_DYNAMICS_H */
