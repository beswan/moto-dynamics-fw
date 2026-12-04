/*
 * render.h - draws the dashboard into a 128x64 monochrome frame buffer.
 * Hardware independent (page format of the SSD1306: 8 pages x 128 columns,
 * bit 0 of a byte is the top pixel of the page).
 */
#ifndef MDF_APP_RENDER_H
#define MDF_APP_RENDER_H

#include <stdint.h>

#include "dynamics.h"
#include "speed_tracker.h"

#define RENDER_WIDTH 128
#define RENDER_HEIGHT 64
#define RENDER_FB_SIZE (RENDER_WIDTH * RENDER_HEIGHT / 8)

typedef struct {
    uint8_t fb[RENDER_FB_SIZE];
} render_fb_t;

void render_clear(render_fb_t *fb);
void render_text(render_fb_t *fb, int x, int y, const char *s, int scale);
void render_hline(render_fb_t *fb, int x0, int x1, int y);
void render_vline(render_fb_t *fb, int x, int y0, int y1);
void render_rect(render_fb_t *fb, int x, int y, int w, int h);
void render_fill_rect(render_fb_t *fb, int x, int y, int w, int h);

typedef struct {
    bool radar_ok;
    bool imu_ok;
    bool heartbeat; /* toggles once per update */
} render_status_t;

void render_dashboard(render_fb_t *fb, const render_status_t *st, const dyn_output_t *dyn,
                      const speed_tracker_t *spd);

#endif /* MDF_APP_RENDER_H */
