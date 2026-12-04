/*
 * Pico SDK API compatibility shim for the Zephyr port of moto-dynamics-fw.
 *
 * The shared drivers (the files in src/drivers and config/board_config.h) refer to the Pico
 * SDK types i2c_inst_t / i2c0 / i2c1. In the Zephyr build the include path
 * picks this header first, so those names resolve to Zephyr devicetree
 * devices and the transport is implemented on top of the Zephyr I2C API
 * (zephyr/src/i2c_bus_zephyr.c). The Pico SDK build is unaffected.
 */
#ifndef MDF_ZEPHYR_I2C_SHIM_H
#define MDF_ZEPHYR_I2C_SHIM_H

#include <zephyr/device.h>
#include <zephyr/devicetree.h>

typedef const struct device i2c_inst_t;
typedef unsigned int uint;    /* Pico SDK type used by the shared headers */

/* Same expansion trick the Pico SDK uses: the inner label token is not
 * re-expanded (C99 6.10.3.4 "blue paint" rule), so DT_NODELABEL() receives
 * the plain node label name. */
#define i2c0 DEVICE_DT_GET(DT_NODELABEL(i2c0))
#define i2c1 DEVICE_DT_GET(DT_NODELABEL(i2c1))

#endif /* MDF_ZEPHYR_I2C_SHIM_H */
