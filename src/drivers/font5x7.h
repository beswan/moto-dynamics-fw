/*
 * font5x7.h - minimal 5x7 column-major bitmap font (ASCII 0x20..0x5F plus
 * custom glyphs 0x01 = degree sign, 0x02 = middle dot).
 */
#ifndef MDF_DRIVERS_FONT5X7_H
#define MDF_DRIVERS_FONT5X7_H

#include <stdint.h>

#define FONT5X7_FIRST 0x01
#define FONT5X7_LAST 0x5F

/* Returns a pointer to 5 column bytes (bit 0 = top row), or NULL. */
const uint8_t *font5x7_glyph(char c);
int font5x7_text_width(const char *s, int scale);

#endif /* MDF_DRIVERS_FONT5X7_H */
