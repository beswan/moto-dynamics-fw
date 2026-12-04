/*
 * app_config.h - tuning parameters that do not depend on the board wiring.
 */
#ifndef MDF_APP_CONFIG_H
#define MDF_APP_CONFIG_H

#define APP_CONTROL_HZ      100   /* attitude estimator rate */
#define APP_UPDATE_HZ       10    /* radar / display / telemetry rate (requirement) */

/* Doppler search band. Keep f_max below the Nyquist frequency. */
#define DOPPLER_BAND_FMIN_HZ    30.0f     /* ~1.5 km/h with a 10.525 GHz sensor */
#define DOPPLER_BAND_FMAX_HZ    4500.0f
#define DOPPLER_MIN_SNR_DB      8.0f      /* peak vs. median noise floor */
#define DOPPLER_MIN_AMP_V       0.02f     /* 20 mV at the ADC pin */

/* Radar is considered failed after this long without a valid tone while moving. */
#define RADAR_FAULT_MS          1500

#endif /* MDF_APP_CONFIG_H */
