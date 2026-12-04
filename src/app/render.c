#include "render.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../drivers/font5x7.h"

void render_clear(render_fb_t *fb)
{
    memset(fb->fb, 0, sizeof(fb->fb));
}

static void put_pixel(render_fb_t *fb, int x, int y)
{
    if ((unsigned)x < RENDER_WIDTH && (unsigned)y < RENDER_HEIGHT) {
        fb->fb[(y >> 3) * RENDER_WIDTH + x] |= (uint8_t)(1u << (y & 7));
    }
}

void render_text(render_fb_t *fb, int x, int y, const char *s, int scale)
{
    for (; *s; s++) {
        const uint8_t *g = font5x7_glyph(*s);
        if (g) {
            for (int col = 0; col < 5; col++) {
                for (int row = 0; row < 7; row++) {
                    if (g[col] & (1u << row)) {
                        for (int dy = 0; dy < scale; dy++) {
                            for (int dx = 0; dx < scale; dx++) {
                                put_pixel(fb, x + col * scale + dx, y + row * scale + dy);
                            }
                        }
                    }
                }
            }
        }
        x += (5 + 1) * scale;
    }
}

void render_hline(render_fb_t *fb, int x0, int x1, int y)
{
    for (int x = x0; x <= x1; x++) {
        put_pixel(fb, x, y);
    }
}

void render_vline(render_fb_t *fb, int x, int y0, int y1)
{
    for (int y = y0; y <= y1; y++) {
        put_pixel(fb, x, y);
    }
}

void render_rect(render_fb_t *fb, int x, int y, int w, int h)
{
    render_hline(fb, x, x + w - 1, y);
    render_hline(fb, x, x + w - 1, y + h - 1);
    render_vline(fb, x, y, y + h - 1);
    render_vline(fb, x + w - 1, y, y + h - 1);
}

void render_fill_rect(render_fb_t *fb, int x, int y, int w, int h)
{
    for (int yy = y; yy < y + h; yy++) {
        for (int xx = x; xx < x + w; xx++) {
            put_pixel(fb, xx, yy);
        }
    }
}

/* Center-referenced bar: value in [-1, 1] fills from the center to the right (+) or left (-). */
static void centered_bar(render_fb_t *fb, int x, int y, int w, int h, float value, float center_tick)
{
    const int cx = x + w / 2;
    render_rect(fb, x, y, w, h);
    render_vline(fb, cx, y, y + h - 1);
    if (center_tick > 0.0f) {
        render_vline(fb, cx + (int)(center_tick * (w / 2)), y, y + h - 1);
        render_vline(fb, cx - (int)(center_tick * (w / 2)), y, y + h - 1);
    }
    if (value > 1.0f) value = 1.0f;
    if (value < -1.0f) value = -1.0f;
    if (value > 0.0f) {
        render_fill_rect(fb, cx + 1, y + 1, (int)(value * (w / 2 - 1)), h - 2);
    } else if (value < 0.0f) {
        const int len = (int)(-value * (w / 2 - 1));
        render_fill_rect(fb, cx - len, y + 1, len, h - 2);
    }
}

static void fmt_signed(char *buf, size_t n, float v, int width, int decimals)
{
    snprintf(buf, n, "%+*.*f", width, decimals, v);
}

void render_dashboard(render_fb_t *fb, const render_status_t *st, const dyn_output_t *dyn,
                      const speed_tracker_t *spd)
{
    render_clear(fb);

    /* Status line */
    render_text(fb, 0, 0, st->radar_ok ? "RADAR OK" : "RADAR --", 1);
    render_text(fb, 66, 0, st->imu_ok ? "IMU OK" : "IMU --", 1);
    if (st->heartbeat) {
        render_fill_rect(fb, 122, 1, 5, 5);
    }

    /* Speed: large digits, three places right-aligned. */
    char buf[24]; /* worst line: "G -9.99 -99\x01 C -9.99" + NUL = 21 */
    if (spd->valid) {
        const unsigned v = (unsigned)(spd->speed_kmh + 0.5f);
        snprintf(buf, sizeof buf, "%3u", v > 999 ? 999 : v);
    } else {
        snprintf(buf, sizeof buf, "--");
    }
    const int sx = 3 * 24 - font5x7_text_width(buf, 4);
    render_text(fb, sx, 10, buf, 4);
    render_text(fb, 2, 41, "KM/H", 1);

    /* Lean angle */
    render_text(fb, 74, 10, "LEAN", 1);
    if (dyn->valid) {
        fmt_signed(buf, sizeof buf, dyn->roll_deg, 3, 0);
        strcat(buf, "\x01");
    } else {
        snprintf(buf, sizeof buf, "--");
    }
    render_text(fb, 74, 20, buf, 2);
    {
        /* Lean bar: +-60 deg full scale. */
        const int bx = 74, bw = 54, by = 35, bh = 5;
        render_rect(fb, bx, by, bw, bh);
        render_vline(fb, bx + bw / 2, by, by + bh - 1);
        float v = dyn->valid ? dyn->roll_deg / 60.0f : 0.0f;
        if (v > 1.0f) v = 1.0f;
        if (v < -1.0f) v = -1.0f;
        const int half = bw / 2 - 1;
        if (v > 0.0f) {
            render_fill_rect(fb, bx + bw / 2 + 1, by + 1, (int)(v * half), bh - 2);
        } else if (v < 0.0f) {
            const int len = (int)(-v * half);
            render_fill_rect(fb, bx + bw / 2 - len, by + 1, len, bh - 2);
        }
        /* peak marker */
        if (dyn->valid && fabsf(dyn->roll_peak_deg) > 1.0f) {
            const int px = bx + bw / 2 + (int)(dyn->roll_peak_deg / 60.0f * half);
            render_vline(fb, px, by, by + bh - 1);
        }
    }
    /* Pitch / yaw-rate readout */
    if (dyn->valid) {
        char p[12], yw[12];
        fmt_signed(p, sizeof p, dyn->pitch_deg, 3, 0);
        fmt_signed(yw, sizeof yw, clampf(dyn->yaw_rate_dps, -99.0f, 99.0f), 3, 0);
        snprintf(buf, sizeof buf, "P%.3s Y%.3s", p, yw);
    } else {
        snprintf(buf, sizeof buf, "P--- Y---");
    }
    render_text(fb, 74, 41, buf, 1);

    /* Combined acceleration (gravity + linear, as measured by the IMU):
     * magnitude in g and direction as the tilt from the bike's vertical. */
    if (dyn->valid) {
        char gbuf[10], dir[8], cbuf[10];
        snprintf(gbuf, sizeof gbuf, "%.2f", (double)dyn->g_mag);
        fmt_signed(dir, sizeof dir, clampf(dyn->g_dir_deg, -99.0f, 99.0f), 2, 0);
        fmt_signed(cbuf, sizeof cbuf, clampf(dyn->g_lat, -9.99f, 9.99f), 4, 2);
        snprintf(buf, sizeof buf, "G %s %s\x01 C %s", gbuf, dir, cbuf);
    } else {
        snprintf(buf, sizeof buf, "G --.- --\x01 C --.-");
    }
    render_text(fb, 0, 44, buf, 1);

    /* Acceleration bars: L = longitudinal (+ right = accelerating), C = cornering (+ right). */
    render_text(fb, 0, 52, "L", 1);
    centered_bar(fb, 8, 52, 120, 5, dyn->valid ? dyn->g_long / 1.5f : 0.0f, 0.0f);
    render_text(fb, 0, 59, "C", 1);
    centered_bar(fb, 8, 59, 120, 5, dyn->valid ? dyn->g_lat / 1.5f : 0.0f, 0.0f);
}
