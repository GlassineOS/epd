/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* glassine-epd-show IMAGE.pgm [waveform_mode [BAR TEXT]]
 * Show an 8-bit binary PGM (P5) on the Note Air 1 e-ink panel through glassine-epdd-desktop's
 * userspace engine (epd-engine.c + epd-drm.c; the waveform and the temperature from the
 * device adapter, epd-adapter.h): an INIT flash to white, then a full update in the given
 * mode; the panel levels are left in /run/glassine-epdd-desktop.levels. It must finish
 * before glassine-epdd-desktop opens the panel.
 * The panel is landscape 1872x1404. A portrait 1404x1872 PGM is rotated
 * 90 deg (direction: GLASSINE_EPD_ROT=cw|ccw, default ccw, confirmed upright on HW).
 * waveform_mode default 2 (GC16). BAR TEXT: a black bar with that text (capitals,
 * epd-glyphs.h) across the bottom of the picture as seen, like glassine-epdd-desktop's
 * SLEEPING bar; glassine-splash's shutdown screen says POWERED OFF with it. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "epd-engine.h"
#include "epd-drm.h"
#include "epd-adapter.h"
#include "epd-glyphs.h"

#define W 1872
#define H 1404

static uint8_t *read_pgm(const char *path, int *w, int *h)
{
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return NULL; }
    int maxv;
    if (fscanf(f, "P5 %d %d %d", w, h, &maxv) != 3 || maxv != 255) {
        fprintf(stderr, "%s: need binary 8-bit PGM (P5, maxval 255)\n", path);
        fclose(f); return NULL;
    }
    fgetc(f);
    size_t n = (size_t)*w * *h;
    uint8_t *p = malloc(n);
    if (!p || fread(p, 1, n, f) != n) { fprintf(stderr, "%s: short read\n", path); fclose(f); free(p); return NULL; }
    fclose(f);
    return p;
}

/* the bar across the bottom of the image as seen (portrait: its last rows) */
#define BAR_H 72
static void draw_bar(uint8_t *img, int w, int h, const char *text)
{
    int len = (int)strlen(text);
    for (int y = h - BAR_H; y < h; y++)
        for (int x = 0; x < w; x++)
            img[(size_t)y * w + x] = epd_bar_ink(text, len, 6, w, BAR_H, x, y - (h - BAR_H)) ? 0xff : 0x00;
}

/* panel pixel (x, y) of the image, the portrait image rotated */
static uint8_t px(const uint8_t *img, int portrait, int ccw, int x, int y)
{
    if (!portrait) return img[y * W + x];
    return ccw ? img[y + (W - 1 - x) * H] : img[(H - 1 - y) + x * H];
}

static int show_engine(const uint8_t *img, int portrait, int ccw, int mode)
{
    const char *hv = getenv("GLASSINE_EPDD_HV");
    char wbf[256];
    epd_adapter ad;                     /* no file: the defaults (epd-adapter.h) */
    epd_adapter_load(&ad, EPD_ADAPTER_CONF);
    epd_stream *s = epd_stream_open(epd_adapter_waveform(&ad, wbf, sizeof wbf), epd_adapter_celsius(&ad, NULL), hv ? atoi(hv) : 1);
    if (!s) { fprintf(stderr, "glassine-epd-show: the engine did not open (the Onyx kernel's /dev/ebc is no longer supported)\n"); return 1; }
    uint8_t *g = malloc((size_t)W * H);
    if (!g) return 1;
    epd_rect r = { 0, 0, W, H };
    memset(g, 0xff, (size_t)W * H);
    epd_stream_set_content(s, g, W);    /* (every update's content) */
    epd_stream_submit(s, r, EPD_INIT, 1);
    epd_stream_wait_idle(s);            /* (the INIT drawn from white before g changes) */
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) g[y * W + x] = px(img, portrait, ccw, x, y);
    epd_stream_submit(s, r, mode, 1);
    epd_stream_save_levels(s, "/run/glassine-epdd-desktop.levels");      /* waits for both */
    epd_stream_close(s);
    free(g);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s IMAGE.pgm [waveform_mode [BAR TEXT]]\n", argv[0]); return 2; }
    int mode = argc > 2 ? atoi(argv[2]) : 2;
    const char *rot = getenv("GLASSINE_EPD_ROT");
    int ccw = !(rot && !strcmp(rot, "cw"));
    int iw, ih;
    uint8_t *img = read_pgm(argv[1], &iw, &ih);
    if (!img) return 1;
    int portrait = (iw == H && ih == W);
    if (!portrait && !(iw == W && ih == H)) {
        fprintf(stderr, "image must be %dx%d or %dx%d, got %dx%d\n", W, H, H, W, iw, ih);
        return 1;
    }
    if (argc > 3) draw_bar(img, iw, ih, argv[3]);

    return show_engine(img, portrait, ccw, mode);
}
