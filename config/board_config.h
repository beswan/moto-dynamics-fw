/*
 * board_config.h - pin map and electrical configuration for the target board.
 *
 * Target: Seeed Studio XIAO RP2350 (RP2350A, 16 MB flash, onboard LSM6DS3TR-C IMU).
 * Pin numbers are RP2350A GPIO numbers as documented in the Seeed pin map:
 *   D0/D1/D2 = GPIO26/27/28 (ADC0/1/2)
 *   D4/D5    = GPIO6/7       (I2C1, XIAO-standard I2C)
 *   D6/D7    = GPIO0/1       (UART0 TX/RX)
 *   D13/D14  = GPIO17/16     (I2C0, onboard IMU)
 *   USER LED = GPIO25
 */
#ifndef MDF_BOARD_CONFIG_H
#define MDF_BOARD_CONFIG_H

#include "hardware/i2c.h"
#include "hardware/uart.h"

#define CFG_FW_NAME "moto-dynamics-fw"
#define CFG_FW_VERSION "0.1.0"

/* ---------------- Onboard IMU: LSM6DS3TR-C on I2C0 (D14 SDA / D13 SCL) -------- */
#define CFG_IMU_I2C            i2c0
#define CFG_IMU_SDA_GPIO       16
#define CFG_IMU_SCL_GPIO       17
#define CFG_IMU_I2C_BAUD       400000
#define CFG_IMU_ODR_HZ         833.0f
/* Raw sensor axis -> vehicle axis mapping (x forward, y left, z up).
 * The XIAO RP2350 is normally mounted flat with its USB-C connector pointing
 * forward (sensor +x forward, +y left, +z up). Adjust after checking the
 * "IMU raw" line printed at boot while the bike stands level. */
#define CFG_IMU_AXIS_MAP \
    { { 1, 0, 0 }, \
      { 0, 1, 0 }, \
      { 0, 0, 1 } }

/* ---------------- OLED: SSD1306 128x64 on I2C1 (D4 SDA / D5 SCL) --------------- */
#define CFG_OLED_I2C           i2c1
#define CFG_OLED_SDA_GPIO      6
#define CFG_OLED_SCL_GPIO      7
#define CFG_OLED_I2C_BAUD      400000
#define CFG_OLED_ADDR          0x3C

/* ---------------- Doppler radar ------------------------------------------------ */
/* Select the source with the CMake option -DMDF_DOPPLER_SOURCE=analog|uart
 * (default: analog). */
#if defined(MDF_DOPPLER_SOURCE_UART)
#define CFG_DOPPLER_SOURCE_ANALOG 0
#define CFG_DOPPLER_SOURCE_UART   1  /* digital module sending speed as text */
#else
#define CFG_DOPPLER_SOURCE_ANALOG 1  /* analog IF output sampled by the ADC */
#define CFG_DOPPLER_SOURCE_UART   0
#endif

/* Analog front end: ADC input, sampling, block length (100 ms => 10 Hz update). */
#define CFG_DOPPLER_ADC_GPIO        26 /* D0 / A0 */
#define CFG_DOPPLER_SAMPLE_HZ       10000.0f
#define CFG_DOPPLER_BLOCK_SAMPLES   1000
#define CFG_DOPPLER_FFT_SIZE        2048
/* Doppler constant: f_d [Hz] = v [km/h] * HZ_PER_KMH.
 *   10.525 GHz (HB100, RCWL-0516 IF) : 19.49    24.125 GHz : 44.68
 *   60 GHz                          : 111.2    77 GHz     : 142.6          */
#define CFG_DOPPLER_HZ_PER_KMH      19.49f
/* Angle between the radar beam axis and the direction of travel (0 = straight ahead). */
#define CFG_DOPPLER_MOUNT_ANGLE_DEG 35.0f

/* Digital module: UART0 on the front header (D7 = RX). Console is on USB / UART1. */
#define CFG_DOPPLER_UART                uart0
#define CFG_DOPPLER_UART_TX_GPIO        0
#define CFG_DOPPLER_UART_RX_GPIO        1
#define CFG_DOPPLER_UART_BAUD           115200
#define CFG_DOPPLER_UART_UNIT_TO_KMH    1.0f  /* 3.6f for m/s, 1.609344f for mph */
#define CFG_DOPPLER_UART_TIMEOUT_MS     300

/* ---------------- Housekeeping ------------------------------------------------- */
#define CFG_LED_GPIO          25
#define CFG_WATCHDOG_MS       500
#define CFG_CONSOLE_UART1     /* debug console also on UART1 (D11/D12 back pads) */

#endif /* MDF_BOARD_CONFIG_H */
