/*
 * lsm6ds3.h - LSM6DS3TR-C driver (I2C) using the FIFO for vibration-tolerant
 * batch reads at a high ODR (anti-aliasing is done by the sensor's LPF1 and
 * by averaging the samples in the application).
 */
#ifndef MDF_DRIVERS_LSM6DS3_H
#define MDF_DRIVERS_LSM6DS3_H

#include <stdbool.h>
#include <stdint.h>

#include "../hal/i2c_bus.h"

typedef struct {
    int16_t gyro[3]; /* raw counts */
    int16_t accel[3];
} imu_raw_t;

typedef struct {
    i2c_bus_t *bus;
    uint8_t addr;
    bool ok;
    uint32_t n_samples;
    uint32_t n_errors;
    uint32_t n_overrun;
} lsm6ds3_t;

#define LSM6DS3_GYRO_SCALE (17.5e-3f * 3.14159265f / 180.0f) /* rad/s per LSB at +/-500 dps */
#define LSM6DS3_ACCEL_SCALE (0.122f / 1000.0f * 9.80665f)    /* m/s^2 per LSB at +/-4 g */

/* Probes 0x6A / 0x6B, configures the sensor and enables the FIFO. */
bool lsm6ds3_init(lsm6ds3_t *imu, i2c_bus_t *bus);

/* Drains the FIFO; returns the number of samples written to out (0..max). */
int lsm6ds3_read(lsm6ds3_t *imu, imu_raw_t *out, int max);

#endif /* MDF_DRIVERS_LSM6DS3_H */
