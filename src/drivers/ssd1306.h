/*
 * ssd1306.h - SSD1306 128x64 OLED driver (I2C) with dirty-page flushing.
 */
#ifndef MDF_DRIVERS_SSD1306_H
#define MDF_DRIVERS_SSD1306_H

#include <stdbool.h>
#include <stdint.h>

#include "../hal/i2c_bus.h"

#define SSD1306_FB_SIZE 1024

typedef struct {
    i2c_bus_t *bus;
    uint8_t addr;
    uint8_t shadow[SSD1306_FB_SIZE];
    bool shadow_valid;
    uint32_t n_flush;
    uint32_t n_err;
    uint32_t n_bytes_sent;
} ssd1306_t;

/* Returns true when the display acknowledged its configuration. */
bool ssd1306_init(ssd1306_t *d, i2c_bus_t *bus, uint8_t addr);

/* Sends only the 8-pixel rows that changed since the previous flush. */
bool ssd1306_flush(ssd1306_t *d, const uint8_t *fb);

#endif /* MDF_DRIVERS_SSD1306_H */
