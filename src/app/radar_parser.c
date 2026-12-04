#include "radar_parser.h"

#include <stdlib.h>
#include <string.h>

void radar_parser_reset(radar_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

/* Validates "$....*hh" sentences. Returns false only on a checksum mismatch. */
static bool checksum_ok(const char *line, uint8_t len)
{
    const char *star = memchr(line, '*', len);
    if (line[0] != '$' || !star || star == line) {
        return true;
    }
    uint8_t x = 0;
    for (const char *q = line + 1; q < star; q++) {
        x ^= (uint8_t)*q;
    }
    const char *h = star + 1;
    if (h + 1 >= line + len) {
        return false;
    }
    char hex[3] = { h[0], h[1], 0 };
    char *end;
    long v = strtol(hex, &end, 16);
    return end == hex + 2 && v == x;
}

bool radar_parser_feed(radar_parser_t *p, char c, float unit_to_kmh, float *speed_kmh)
{
    if (c == '\r') {
        return false;
    }
    if (c != '\n') {
        if (p->len < RADAR_PARSER_LINE_MAX - 1u) {
            p->buf[p->len++] = c;
        } else {
            p->len = RADAR_PARSER_LINE_MAX; /* mark overflow */
        }
        return false;
    }
    const uint8_t len = p->len;
    p->len = 0;
    if (len == 0 || len >= RADAR_PARSER_LINE_MAX) {
        if (len != 0) {
            p->lines_bad++;
        }
        return false;
    }
    p->buf[len] = 0;
    if (!checksum_ok(p->buf, len)) {
        p->lines_bad++;
        return false;
    }

    const char *q = p->buf;
    while (*q && !(*q >= '0' && *q <= '9') && *q != '-' && *q != '+') {
        q++;
    }
    if (!*q) {
        p->lines_bad++;
        return false;
    }
    char *end;
    const float v = strtof(q, &end);
    if (end == q || v < 0.0f || v > 400.0f * unit_to_kmh) {
        p->lines_bad++;
        return false;
    }
    p->lines_ok++;
    *speed_kmh = v * unit_to_kmh;
    return true;
}
