#include "ssd1306.h"

#include <string.h>

#define SSD1306_CMD 0x00
#define SSD1306_DATA 0x40
#define SSD1306_WIDTH 128
#define SSD1306_PAGES 8
#define SSD1306_CHUNK 32

static bool cmd(ssd1306_t *d, uint8_t a, uint8_t b, bool has_b)
{
    const uint8_t buf[3] = { SSD1306_CMD, a, b };
    return i2cb_write_raw(d->bus, d->addr, buf, has_b ? 3 : 2);
}

bool ssd1306_init(ssd1306_t *d, i2c_bus_t *bus, uint8_t addr)
{
    if (d->bus != bus || d->addr != addr) {
        memset(d, 0, sizeof *d);
        d->bus = bus;
        d->addr = addr;
    }
    static const uint8_t seq[][3] = {
        { 0xAE, 0, 0 },   /* display off */
        { 0xD5, 0x80, 1 },/* clock divide */
        { 0xA8, 0x3F, 1 },/* multiplex 64 */
        { 0xD3, 0x00, 1 },/* display offset 0 */
        { 0x40, 0, 0 },   /* start line 0 */
        { 0x8D, 0x14, 1 },/* charge pump on */
        { 0x20, 0x02, 1 },/* page addressing mode */
        { 0xA1, 0, 0 },   /* segment remap */
        { 0xC8, 0, 0 },   /* COM scan direction remapped */
        { 0xDA, 0x12, 1 },/* COM pins for 128x64 */
        { 0x81, 0xCF, 1 },/* contrast */
        { 0xD9, 0xF1, 1 },/* pre-charge period */
        { 0xDB, 0x40, 1 },/* VCOMH */
        { 0xA4, 0, 0 },   /* display follows RAM */
        { 0xA6, 0, 0 },   /* normal (not inverted) */
        { 0x2E, 0, 0 },   /* deactivate scroll */
        { 0xAF, 0, 0 },   /* display on */
    };
    for (size_t i = 0; i < sizeof seq / sizeof seq[0]; i++) {
        if (!cmd(d, seq[i][0], seq[i][1], seq[i][2] != 0)) {
            d->n_err++;
            return false;
        }
    }
    d->shadow_valid = false;
    return true;
}

bool ssd1306_flush(ssd1306_t *d, const uint8_t *fb)
{
    d->n_flush++;
    for (int p = 0; p < SSD1306_PAGES; p++) {
        const uint8_t *row = fb + p * SSD1306_WIDTH;
        uint8_t *sh = d->shadow + p * SSD1306_WIDTH;
        if (d->shadow_valid && memcmp(row, sh, SSD1306_WIDTH) == 0) {
            continue;
        }
        int c0 = 0, c1 = SSD1306_WIDTH - 1;
        if (d->shadow_valid) {
            while (c0 <= c1 && row[c0] == sh[c0]) c0++;
            while (c1 >= c0 && row[c1] == sh[c1]) c1--;
        }
        if (c0 > c1) {
            continue;
        }
        const uint8_t addr_cmd[4] = {
            SSD1306_CMD, 0xB0 | (uint8_t)p,
            0x00 | (uint8_t)(c0 & 0x0F), 0x10 | (uint8_t)(c0 >> 4)
        };
        if (!i2cb_write_raw(d->bus, d->addr, addr_cmd, sizeof addr_cmd)) {
            d->n_err++;
            d->shadow_valid = false;
            return false;
        }
        for (int c = c0; c <= c1;) {
            int n = SSD1306_WIDTH - c;
            if (n > c1 - c + 1) n = c1 - c + 1;
            if (n > SSD1306_CHUNK) n = SSD1306_CHUNK;
            uint8_t buf[SSD1306_CHUNK + 1];
            buf[0] = SSD1306_DATA;
            memcpy(buf + 1, row + c, (size_t)n);
            if (!i2cb_write_raw(d->bus, d->addr, buf, (size_t)n + 1)) {
                d->n_err++;
                d->shadow_valid = false;
                return false;
            }
            d->n_bytes_sent += (uint32_t)n + 4u;
            c += n;
        }
        memcpy(sh, row, SSD1306_WIDTH);
    }
    d->shadow_valid = true;
    return true;
}
