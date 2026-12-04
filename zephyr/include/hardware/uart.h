/*
 * Pico SDK API compatibility shim for the Zephyr port of moto-dynamics-fw.
 * See hardware/i2c.h for the rationale. The transport is implemented on top
 * of the interrupt-driven Zephyr UART API (zephyr/src/doppler_uart_zephyr.c).
 */
#ifndef MDF_ZEPHYR_UART_SHIM_H
#define MDF_ZEPHYR_UART_SHIM_H

#include <zephyr/device.h>
#include <zephyr/devicetree.h>

typedef const struct device uart_inst_t;
typedef unsigned int uint;    /* Pico SDK type used by the shared headers */

#define uart0 DEVICE_DT_GET(DT_NODELABEL(uart0))
#define uart1 DEVICE_DT_GET(DT_NODELABEL(uart1))

#endif /* MDF_ZEPHYR_UART_SHIM_H */
