/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-gpureset-test — a GPU reset that drops one of our jobs (epd-drm.c gpu_reset: "the panel is
 * unknown: assumed white, a full flash follows") always ends in ONE full flash, and updates go on
 * normally after it. The stream on the fake DRM device, the device configuration (lanes, ctl 4), the
 * host GPU; the reset is made by epd_stream_host_gpu_reset (the device reads the kernel's fault count).
 * The daemon's part is played here: epd_stream_levels_lost -> a full GC16 over the panel.
 * 2026-12-08, the device: after the reset every update waited for its lines ("stagger: an exact update
 * ... waits for its lines (armed or evicting)") and the panel never reached the new image.
 *
 * epd-gpureset-test <eink_waveform.wbf>
 *
 * Scenes (each: reset, the flash, then the panel must show the plane within SETTLE_S and every line be
 * PARKED without WANT; the flash counted):
 *   motion    the reset in a moving window (A2/2 steps, lines armed), the motion stops
 *   moving    the same, but the steps go on for 4 s after the flash was asked (what a page that keeps painting does)
 *   still     the reset with the lanes parked (a quiet panel)
 *   clock     a small update every 300 ms after the reset (a clock tick beside the flash)
 *   twice     two resets in a row, the second while the first one's flash waits
 * Exit 0 ok, 1 a failure, 77 no device configuration here */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "../epd-drm.h"

static uint8_t grey[EPD_W * EPD_H];
static volatile int nflip;
static void on_flip(uint32_t fb, const uint32_t *w, int lines) { (void)fb; (void)w; (void)lines; __atomic_add_fetch(&nflip, 1, __ATOMIC_RELEASE); }
static int flips(void) { return __atomic_load_n(&nflip, __ATOMIC_ACQUIRE); }
static const epd_rect WIN = { 2, 0, 1786, 1402 }, ALL = { 0, 0, EPD_W, EPD_H };
#define SETTLE_S 12
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fprintf(stderr, "epd-gpureset: FAIL " __VA_ARGS__); fprintf(stderr, "\n"); fails++; } } while (0)
static unsigned hash(unsigned a, unsigned b) { unsigned h = a * 2654435761u ^ b * 2246822519u; h ^= h >> 15; h *= 3266489917u; return h ^ h >> 13; }
static int ph;
static void game(int i)
{
    for (int y = WIN.y; y < WIN.y + WIN.h; y++)
        for (int x = WIN.x; x < WIN.x + WIN.w; x++) {
            unsigned b = (unsigned)(y / 64 * 64 + x / 64), k = hash(b, 7) % 100;
            int s = (int)k < 35 ? i : (int)k < 80 ? (i + (int)(hash(b, 13) % 64)) / (8 + (int)(hash(b, 11) % 52)) : 0;
            grey[(size_t)y * EPD_W + x] = (int)(hash((unsigned)(x / 5 + s * 3), (unsigned)(y / 7) ^ b) & 15) > 7 ? 0xff : 0;
        }
}
static void step(epd_stream *s)
{
    int f = flips();
    game(ph++);
    epd_stream_submit(s, WIN, EPD_MODE_A2LEN(EPD_A2, 2), 0);
    for (int k = 0; k < 400 && flips() - f < 3; k++) usleep(250);
}
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static void tick(epd_stream *s, int k)
{
    epd_rect c = { 1812, 700, 40, 20 };
    for (int y = c.y; y < c.y + c.h; y++)
        for (int x = c.x; x < c.x + c.w; x++) grey[(size_t)y * EPD_W + x] = (hash((unsigned)(x / 6), (unsigned)(y / 5 + k * 9)) & 3) ? 0xff : 0;
    epd_stream_submit(s, c, EPD_DU, 0);
}
/* the daemon's part: levels lost -> the full flash (once per reset) */
static int flashes;
static void panel_daemon(epd_stream *s)
{
    if (epd_stream_levels_lost(s)) { flashes++; epd_stream_submit(s, ALL, EPD_GC16, 1); }
}
static long plane_diff(epd_stream *s, long n[4], long w[4])
{
    static int16_t dc[EPD_W * EPD_H];
    static uint8_t lv[EPD_W * EPD_H];
    int r;
    long np = 0;
    epd_stream_line_counts(s, ALL, 0, n);
    epd_stream_line_counts(s, ALL, 1, w);
    epd_stream_dc_map(s, dc, lv, NULL, &r);
    for (size_t i = 0; i < sizeof lv; i++) np += lv[i] != (grey[i] & 0xF0) >> 3;
    return np;
}
/* resets (the count) happen in the drive thread after the next GPU frame; the flash asked as the daemon does; the scene's
 * `during` runs while it waits (moving / clock) */
static void scene(epd_stream *s, const char *name, int motion_before, int motion_during, int clock, int resets, int kind)
{
    epd_stats a, b;
    flashes = 0;
    epd_stream_stats(s, &a);
    for (int i = 0; i < motion_before; i++) step(s);
    if (kind == 1) {            /* a frame after the flag, lanes parked: a small update */
        epd_stream_wait_idle(s);
        usleep(600000);
        tick(s, 99);
    }
    if (kind == 2) {            /* a GC16 running (lanes parked) when the flag is taken, then motion over it */
        epd_stream_wait_idle(s);
        usleep(600000);
        epd_rect r = { 300, 300, 900, 700 };
        for (int y = r.y; y < r.y + r.h; y++)
            for (int x = r.x; x < r.x + r.w; x++) grey[(size_t)y * EPD_W + x] = (uint8_t)(((x / 9 + y / 7) & 15) << 4);
        epd_stream_submit(s, r, EPD_GC16, 0);
    }
    __atomic_store_n(&epd_stream_host_gpu_reset, 1, __ATOMIC_RELEASE);
    if (kind == 2) for (int i = 0; i < 12; i++) step(s);
    double t0 = now_s(), last = 0;
    int k = 0, done = 0, n2 = resets - 1;
    long n[4], w[4], np = -1;
    for (;;) {
        if (motion_during && now_s() - t0 < motion_during) step(s);
        else usleep(20000);
        if (clock && now_s() - last > 0.3) { last = now_s(); tick(s, k++); }
        panel_daemon(s);
        if (n2 > 0 && flashes) { n2--; usleep(30000); __atomic_store_n(&epd_stream_host_gpu_reset, 1, __ATOMIC_RELEASE); for (int i = 0; i < 3; i++) step(s); }
        double t = now_s() - t0;
        if (flashes == resets && t > (motion_during ? motion_during + 0.5 : 1.0) && !(clock && t < 3)) {
            np = plane_diff(s, n, w);
            if (!np && n[1] + n[2] + w[0] + w[1] + w[2] == 0) { done = 1; break; }
        }
        if (t > SETTLE_S + motion_during) break;
    }
    if (np < 0 || !done) np = plane_diff(s, n, w);
    epd_stream_stats(s, &b);
    fprintf(stderr, "epd-gpureset: %s: %s after %.1f s; resets %llu, flashes asked %d, %ld pixels not the plane's, lines armed %ld evicting %ld WANT %ld, waits for lines %llu\n",
            name, done ? "settled" : "NOT SETTLED", now_s() - t0, (unsigned long long)(b.gpu_resets - a.gpu_resets), flashes, np, n[1], n[2], w[0] + w[1] + w[2],
            (unsigned long long)(b.wait_lines - a.wait_lines));
    CHECK(b.gpu_resets - a.gpu_resets == (unsigned)resets, "%s: %llu resets seen, wanted %d", name, (unsigned long long)(b.gpu_resets - a.gpu_resets), resets);
    CHECK(flashes == resets, "%s: %d flashes asked for %d resets", name, flashes, resets);
    CHECK(done, "%s: %ld pixels not the plane's, %ld lines armed, %ld evicting, %ld WANT after %d s", name, np, n[1], n[2], w[0] + w[1] + w[2], SETTLE_S);
    /* normal updates after it: a small one lands */
    if (done) {
        epd_rect c = { 600, 600, 200, 100 };
        for (int y = c.y; y < c.y + c.h; y++) memset(grey + (size_t)y * EPD_W + c.x, (ph & 1) ? 0 : 0xff, (size_t)c.w);
        ph++;
        epd_stream_submit(s, c, EPD_GC16, 0);
        double t1 = now_s();
        long np2 = 1;
        while (now_s() - t1 < 6 && (np2 = plane_diff(s, n, w))) usleep(100000);
        CHECK(!np2, "%s: an update after the flash did not land in 6 s (%ld pixels)", name, np2);
    }
}
int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    setenv("GLASSINE_CLAIM_STATE", "packed", 0);
    epd_stream_inbox = 1;
    epd_stream_qos = -2;
    epd_stream_host_flip = on_flip;
    epd_stream_gpu = 1;
    epd_stream_stagger = 1;
    epd_stream_stag_ctl = 4;
    epd_stream_stag_payrule = 1;
    epd_stream_stag_cap = 3;
    epd_stream_stag_stripe = 0;
    memset(grey, 0xff, sizeof grey);
    epd_stream *s = epd_stream_open(argv[1], 24, 1);
    if (!s) return 1;
    epd_stream_set_content(s, grey, EPD_W);
    if (epd_stream_gpu_dead(s)) { printf("skip: no GPU drive frames\n"); return 77; }
    epd_rect w = { 1800, 1380, 40, 20 };
    for (int y = w.y; y < w.y + w.h; y++) memset(grey + (size_t)y * EPD_W + w.x, 0, (size_t)w.w);
    epd_stream_submit(s, w, EPD_DU, 0);
    epd_stream_wait_idle(s);
    epd_stats st;
    for (int i = 0; i < 6; i++) step(s);
    epd_stream_stats(s, &st);
    if (!st.stag_lane_arms) { printf("skip: no lanes (no device configuration)\n"); epd_stream_close(s); return 77; }
    const char *only = getenv("RESET_ONLY");
#define SC(nm, ...) if (!only || !strcmp(only, nm)) scene(s, nm, __VA_ARGS__)
    SC("motion", 20, 0, 0, 1, 0);
    SC("moving", 20, 4, 0, 1, 0);
    SC("still", 0, 0, 0, 1, 1);
    SC("clock", 20, 0, 1, 1, 0);
    SC("twice", 20, 0, 0, 2, 0);
    SC("gc16", 0, 0, 0, 1, 2);
    SC("gc16moving", 0, 4, 0, 1, 2);
    epd_stream_close(s);
    fprintf(stderr, "epd-gpureset: %s (%d failures)\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
