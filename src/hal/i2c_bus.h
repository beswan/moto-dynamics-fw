/*
 * i2c_bus.h - I2C wrapper with timeouts, automatic bus recovery and statistics.
 */
#ifndef MDF_HAL_I2C_BUS_H
#define MDF_HAL_I2C_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/i2c.h"

typedef struct {
    i2c_inst_t *inst;
    uint sda_gpio;
    uint scl_gpio;
    uint baud;
    uint32_t n_errors;    /* failed transactions */
    uint32_t n_recovers;  /* bus recoveries */
    bool broken;          /* too many consecutive failures: caller may re-init device */
    uint32_t consecutive_fail;
} i2c_bus_t;

void i2cb_init(i2c_bus_t *b, i2c_inst_t *inst, uint sda_gpio, uint scl_gpio, uint baud);

/* Writes `len` bytes to register `reg` (register address first, then data). */
bool i2cb_write(i2c_bus_t *b, uint8_t addr, uint8_t reg, const uint8_t *data, size_t len);

/* Writes the register address, then reads `len` bytes with a repeated start. */
bool i2cb_read(i2c_bus_t *b, uint8_t addr, uint8_t reg, uint8_t *buf, size_t len);

/* Raw write without a register byte (display data). */
bool i2cb_write_raw(i2c_bus_t *b, uint8_t addr, const uint8_t *data, size_t len);

bool i2cb_probe(i2c_bus_t *b, uint8_t addr);

/* Clocks SCL until the slave releases SDA, then re-initialises the peripheral. */
void i2cb_recover(i2c_bus_t *b);

#endif /* MDF_HAL_I2C_BUS_H */
