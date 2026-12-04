/*
 * speed_tracker.h - turns raw Doppler speed measurements into a smooth,
 * glitch-resistant speed with a validity flag. Hardware independent.
 */
#ifndef MDF_APP_SPEED_TRACKER_H
#define MDF_APP_SPEED_TRACKER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float speed_kmh;   /* raw measurement */
    bool valid;        /* false when the radar saw no acceptable tone */
    float snr_db;
    uint32_t t_ms;     /* measurement time */
} radar_meas_t;

typedef struct {
    float snap_kmh;      /* below this the bike is considered stopped */
    float hold_ms;       /* how long a lost signal is bridged */
    float settle_kmh;    /* after hold: slow enough to assume stopped */
    float tau_s;         /* tracker time constant */
    float max_accel_mps2;/* innovation gate */
} speed_cfg_t;

#define SPEED_CFG_DEFAULT { 1.0f, 500.0f, 3.0f, 0.20f, 12.0f }

typedef struct {
    speed_cfg_t cfg;
    float speed_kmh;
    float accel_mps2;
    bool valid;
    bool stationary;
    float hist[3];
    int hist_n;
    uint32_t last_valid_ms;
    uint32_t n_rejected;
    bool initialized;
} speed_tracker_t;

void speed_tracker_init(speed_tracker_t *s, const speed_cfg_t *cfg);

/*
 * Called at the 10 Hz update rate. `m` is the newest measurement since the
 * previous call (NULL when the radar produced nothing new or nothing valid).
 */
void speed_tracker_update(speed_tracker_t *s, const radar_meas_t *m, uint32_t now_ms, float dt_s);

#endif /* MDF_APP_SPEED_TRACKER_H */
