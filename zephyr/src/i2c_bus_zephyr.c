/*
 * i2c_bus_zephyr.c - Zephyr implementation of the i2c_bus wrapper
 * (error accounting, automatic bus recovery and statistics).
 *
 * Differences to the Pico SDK backend:
 *  - pin muxing and bitrate come from the devicetree (board definition),
 *  - bus recovery uses the Zephyr i2c_recover() API when the controller
 *    driver supports it,
 *  - the Zephyr I2C API has no per-transfer timeout argument; a wedged
 *    transfer is bounded by the hardware watchdog of the application
 *    (same safety net as the original firmware).
 */
#include "hal/i2c_bus.h"

#include <errno.h>

#include <zephyr/drivers/i2c.h>

#define I2CB_MAX_CONSECUTIVE 5

void i2cb_init(i2c_bus_t *b, i2c_inst_t *inst, uint sda_gpio, uint scl_gpio, uint baud)
{
    b->inst = inst;
    b->sda_gpio = sda_gpio; /* informational only: muxing comes from the DT */
    b->scl_gpio = scl_gpio;
    b->baud = baud;
    b->n_errors = 0;
    b->n_recovers = 0;
    b->consecutive_fail = 0;
    b->broken = false;
}

void i2cb_recover(i2c_bus_t *b)
{
    /* Nine STOP+clock pulses are issued by the controller driver itself. */
    if (i2c_recover_bus(b->inst) == 0) {
        b->n_recovers++;
    }
}

static bool attempt(i2c_bus_t *b, uint8_t addr, const uint8_t *w, size_t wl, uint8_t *r, size_t rl)
{
    int rc = -EIO;

    if (wl && rl) {
        rc = i2c_write_read(b->inst, addr, w, wl, r, rl);
    } else if (wl) {
        rc = i2c_write(b->inst, w, wl, addr);
    } else if (rl) {
        rc = i2c_read(b->inst, r, rl, addr);
    }

    bool ok = rc == 0;
    if (!ok) {
        b->n_errors++;
        b->consecutive_fail++;
        i2cb_recover(b);
        /* One retry after recovery (mirrors the Pico backend). */
        if (wl && rl) {
            rc = i2c_write_read(b->inst, addr, w, wl, r, rl);
        } else if (wl) {
            rc = i2c_write(b->inst, w, wl, addr);
        } else if (rl) {
            rc = i2c_read(b->inst, r, rl, addr);
        }
        ok = rc == 0;
        if (!ok) {
            b->consecutive_fail++;
        } else {
            b->consecutive_fail = 0;
        }
    } else {
        b->consecutive_fail = 0;
    }
    if (b->consecutive_fail > I2CB_MAX_CONSECUTIVE) {
        b->broken = true;
    } else if (b->consecutive_fail == 0) {
        b->broken = false;
    }
    return ok;
}

bool i2cb_write(i2c_bus_t *b, uint8_t addr, uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[64];
    if (len > sizeof buf - 1) {
        return false;
    }
    buf[0] = reg;
    for (size_t i = 0; i < len; i++) {
        buf[1 + i] = data[i];
    }
    return attempt(b, addr, buf, len + 1, NULL, 0);
}

bool i2cb_read(i2c_bus_t *b, uint8_t addr, uint8_t reg, uint8_t *buf, size_t len)
{
    return attempt(b, addr, &reg, 1, buf, len);
}

bool i2cb_write_raw(i2c_bus_t *b, uint8_t addr, const uint8_t *data, size_t len)
{
    return attempt(b, addr, data, len, NULL, 0);
}

bool i2cb_probe(i2c_bus_t *b, uint8_t addr)
{
    /* Same convention as the Pico backend: a single 0-valued byte write. */
    const uint8_t probe = 0;
    if (i2c_write(b->inst, &probe, 1, addr) != 0) {
        i2cb_recover(b);
        return false;
    }
    return true;
}