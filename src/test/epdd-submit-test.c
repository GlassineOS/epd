/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright GlassineOS contributors
 * glassine-epdd's submits: the content plane it registers
 * (epd_stream_set_content) is its grey in panel coordinates (grey[y * stride
 * + x] for the panel's pixels: the plane's base, stride W), set before the
 * first submit, and every submit's rect, read through that plane the
 * engine's way, holds what the client drew (a rect away from the origin
 * too). The daemon is included with its stream calls stubbed. */
#define main epdd_main
#include "../glassine-epdd.c"
#undef main

static int fails, subs, nset;
static uint8_t want[W * H];
static const uint8_t *g;               /* the content plane as registered */
static int stride;

void epd_stream_set_content(epd_stream *s, const uint8_t *plane, int st)
{
    (void)s;
    nset++;
    g = plane; stride = st;
    if (plane != grey || st != W) {     /* (the daemon's grey: its base, in panel coordinates) */
        fprintf(stderr, "epdd-submit: content plane %p stride %d, want grey's base %p stride %d\n",
                (const void *)plane, st, (const void *)grey, W);
        fails++;
    }
}
uint32_t epd_stream_submit(epd_stream *s, epd_rect r, int mode, int full)
{
    (void)s; (void)mode; (void)full;
    subs++;
    if (!g) { fprintf(stderr, "epdd-submit: a submit before the content plane was set\n"); fails++; return 0; }
    long bad = 0;
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++)
            bad += g[(size_t)y * stride + x] != want[(size_t)y * W + x];
    if (bad) { fprintf(stderr, "epdd-submit: rect %d,%d %dx%d: %ld pixels read wrong\n", r.x, r.y, r.w, r.h, bad); fails++; }
    return 1;
}
void epd_stream_wait_idle(epd_stream *s) { (void)s; }
void epd_stream_park(epd_stream *s, int on) { (void)s; (void)on; }
epd_stream *epd_stream_open(const char *wbf, int celsius, int hv) { (void)wbf; (void)celsius; (void)hv; return NULL; }
void epd_stream_set_temp(epd_stream *s, int celsius) { (void)s; (void)celsius; }

int main(void)
{
    /* the daemon's start: the content plane set once, before its first submit (INIT, white) */
    memset(want, 0xff, sizeof want);
    panel_start(NULL);
    if (nset != 1 || subs != 1) { fprintf(stderr, "epdd-submit: start: %d content planes, %d submits (want 1, 1)\n", nset, subs); fails++; }
    subs = 0;
    /* the client's buffer: XRGB, the panel's size, no rotation */
    static uint8_t px[W * H * 4];
    ad.rot = EPD_ROT_NONE;
    bufs[0] = (struct buf){ .live = 1, .map = px, .len = sizeof px, .w = W, .h = H, .stride = W * 4 };
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv)) return 1;
    struct { int x, y, w, h; } rs[] = { { 0, 0, 40, 30 }, { 300, 200, 64, 48 }, { W - 50, H - 40, 50, 40 }, { 17, H / 2 + 3, 101, 77 } };
    for (unsigned k = 0; k < sizeof rs / sizeof rs[0]; k++) {
        for (int y = rs[k].y; y < rs[k].y + rs[k].h; y++)
            for (int x = rs[k].x; x < rs[k].x + rs[k].w; x++) {
                uint8_t v = (uint8_t)(x * 7 + y * 13 + k * 31) | 1;    /* never 0: every pixel changes */
                uint8_t *p = px + (size_t)y * W * 4 + (size_t)x * 4;
                p[0] = p[1] = p[2] = v;
                want[(size_t)y * W + x] = (uint8_t)((77 * v + 150 * v + 29 * v) >> 8);
            }
        struct glassine_epd_msg m = { .type = GLASSINE_EPD_FRAME, .id = 0, .nrect = 1 };
        m.rect[0] = (struct glassine_epd_rect){ rs[k].x, rs[k].y, rs[k].w, rs[k].h };
        frame(NULL, sv[0], &m);
    }
    /* the asleep bar: the bottom rows, far from the origin */
    snprintf(ad.sleep_text, sizeof ad.sleep_text, "%s", "PRESS POWER");
    memcpy(want, grey, sizeof want);
    int sw = (int)surf_w(), sh = (int)surf_h();
    for (int v = sh - BAR_H; v < sh; v++)
        for (int u = 0; u < sw; u++) {
            int x, y;
            to_panel(u, v, &x, &y);
            want[(size_t)y * W + x] = epd_bar_ink(ad.sleep_text, (int)strlen(ad.sleep_text), 6, sw, BAR_H, u, v - (sh - BAR_H)) ? 0xff : 0x00;
        }
    sleep_panel(NULL);
    if (nset != 1) { fprintf(stderr, "epdd-submit: the content plane set %d times, want once\n", nset); fails++; }
    if (subs != 5) { fprintf(stderr, "epdd-submit: %d submits, want 5\n", subs); fails++; }
    printf("epdd-submit: %s (%d submits, %d failures)\n", fails ? "FAIL" : "ok", subs, fails);
    return fails != 0;
}
