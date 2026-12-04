/*
 * radar_parser.h - parser for digital (UART) Doppler radar modules.
 *
 * The module is expected to emit one line per measurement containing the
 * ground speed as the first decimal number, for example:
 *
 *     87.3
 *     V=24.2
 *     $RDR,87.3*7A        (NMEA style, checksum verified when present)
 *
 * Hardware independent; feed it characters as they arrive.
 */
#ifndef MDF_APP_RADAR_PARSER_H
#define MDF_APP_RADAR_PARSER_H

#include <stdbool.h>
#include <stdint.h>

#define RADAR_PARSER_LINE_MAX 80u

typedef struct {
    char buf[RADAR_PARSER_LINE_MAX];
    uint8_t len;
    uint32_t lines_ok;
    uint32_t lines_bad;
} radar_parser_t;

void radar_parser_reset(radar_parser_t *p);

/*
 * Feeds one character. Returns true when a complete, valid line has been
 * parsed; the speed in km/h is then written to *speed_kmh. `unit_to_kmh`
 * converts the module's unit (1.0f for km/h, 3.6f for m/s, 1.609344f for mph).
 */
bool radar_parser_feed(radar_parser_t *p, char c, float unit_to_kmh, float *speed_kmh);

#endif /* MDF_APP_RADAR_PARSER_H */
