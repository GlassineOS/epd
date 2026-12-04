/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-hammer-test — hammer_dc: the rail hammer's DC rule on ctl 4's CPU twin (epd-bp4.h).
 *
 *   off     epd_stag_par.hdc 0 gives the frames of the engine before the rule (a frozen hash of
 *           a scripted scroll; HAMMER_REC=1 prints the hash, HAMMER_OLD builds against sources
 *           without the field), and so does a rule that never triggers (T 126 on a short run)
 *   bound   thin glyph edges scrolling over a white background (every background pixel reverses
 *           at white: a short pass of black, then back): without the rule the record drifts
 *           white-ward without end, with it |dc| stays near T + the hammer's frames
 *   flags   FW / FB are dc > T / dc < -T of the record at the visit's fold, and a lane armed
 *           from D has them from its dc (T 1, 8, 126; the borders T, T + 1, -T, -T - 1)
 * (the GPU's passes against the twin: epd-stagger-test STAG_CTL4=1 STAG_HDC=T) */
#include "epd-engine.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../epd-bp4.h"

#define ROWS 64
static uint32_t tpl[EPD_WORDS], words[EPD_WORDS];
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL " __VA_ARGS__); printf("\n"); } else { printf("ok   " __VA_ARGS__); printf("\n"); } } while (0)

static epd_stag_par mkpar(int hdc)
{
    epd_stag_par p = { .G = 2, .n = 1, .ctl = 4, .K = 8, .payrule = 1, .pcap = 3, .htop = 2, .dither = 0, .R = 9 };
#ifndef HAMMER_OLD
    p.hdc = hdc;
#else
    (void)hdc;
#endif
    return p;
}

/* a pixel's dc from the planes (before the fold's accumulator: after a final visit) */
static int dc_of(const bp4_state *s, int y, int x)
{
    size_t o = (size_t)y * BP_NK + x / 32;
    int sh = 31 - x % 32, dc = 0;
    for (int i = 0; i < 8; i++) dc |= (int)((s->dc[i][o] >> sh) & 1) << i;
    return (int8_t)dc;
}

/* the scripted scroll: rows 0..ROWS, white, thin black edges (EDGE px, period 40) moving 1 px a cycle */
typedef struct { unsigned long long hash; int maxdc, mindc; long sum; long nfw, nfb; } scroll_res;
static scroll_res scroll(int hdc, int cycles, int edge, int vm)
{
    epd_stag_par p = mkpar(hdc);
    bp4_state s;
    bp_masks m;
    if (bp4_alloc(&s) || bp_masks_make(&m, &p)) { printf("no memory\n"); exit(2); }
    s.kidle = 1;
    bp4_lane_park(&s);
    for (int y = 0; y < ROWS; y++)                      /* (every lane loaded, white at its rail) */
        for (int k = 0; k < BP_NK; k++) {
            size_t o = (size_t)y * BP_NK + k;
            uint32_t all = k == BP_NK - 1 ? 0xFFFF0000u : 0xFFFFFFFFu;
            s.lw[o] = all; s.tb[o] = all; s.park[o] = 0;
        }
    scroll_res r = { 1469598103934665603ull, -128, 127, 0, 0, 0 };
    for (int c = 0; c < cycles; c++) {
        for (int y = 0; y < ROWS; y++)
            for (int k = 0; k < BP_NK; k++) {
                uint32_t tb = 0;
                for (int j = 0; j < 32 && 32 * k + j < EPD_W; j++)
                    if (((32 * k + j + c + y) % 40) >= edge) tb |= 0x80000000u >> j;   /* (white but the edge) */
                s.tb[(size_t)y * BP_NK + k] = tb;
            }
        for (int h = 0; h < 2; h++) {
            bp4_rows(&s, &m, &p, vm, 2 * (uint32_t)c + (uint32_t)h, tpl, words, 0, ROWS);
            if (c < 1500)                               /* (the frames of the first cycles: the hash) */
                for (int y = 0; y < ROWS; y++)
                    for (int w = 0; w < BP_GW; w++) { r.hash ^= words[bp4_wo(y) + w]; r.hash *= 1099511628211ull; }
        }
    }
    for (int y = 0; y < ROWS; y++)                      /* the last fold */
        for (int k = 0; k < BP_NK; k++) bp4_visit_word(&s, &p, (size_t)y * BP_NK + k);
    for (int y = 0; y < ROWS; y++)
        for (int x = 0; x < EPD_W; x++) {
            int d = dc_of(&s, y, x);
            if (d > r.maxdc) r.maxdc = d;
            if (d < r.mindc) r.mindc = d;
            r.sum += d;
            size_t o = (size_t)y * BP_NK + x / 32;
            uint32_t bit = 1u << (31 - x % 32);
#ifndef HAMMER_OLD
            int fw = (s.fw[o] & bit) != 0, fb = (s.fb[o] & bit) != 0;
            if (hdc > 0 && (fw != (d > hdc) || fb != (d < -hdc))) r.nfw++;     /* (flags vs record, after the last fold) */
            if (hdc <= 0 && (fw || fb)) r.nfb++;
#else
            (void)o; (void)bit;
#endif
        }
    bp_masks_free(&m);
    bp4_free(&s);
    return r;
}

/* the frozen hash of 1500 cycles of the scroll (edge 2, M 4) on the engine before the rule */
static const unsigned long long FROZEN_OFF = 8775329867920826289ull;

int main(void)
{
    scroll_res off = scroll(0, 1500, 2, 4);
    if (getenv("HAMMER_REC")) { printf("hammer-hash %llu\n", off.hash); return 0; }
    CHECK(off.hash == FROZEN_OFF, "off: the frames of 1500 cycles of a scripted scroll are those before the rule (%llx)", off.hash);
    CHECK(!off.nfb, "off: no flag is ever set");
#ifndef HAMMER_OLD
    scroll_res wide = scroll(126, 1500, 2, 4);
    scroll_res on8 = scroll(8, 1500, 2, 4);
    CHECK(wide.hash == off.hash && on8.hash != off.hash, "T 126 (the record stays below it for 1500 cycles): the frames equal the off frames; T 8 changes them");

    /* the bound: thin edges over white, dc after 3000 cycles */
    scroll_res a = scroll(0, 3000, 2, 4), b = scroll(8, 3000, 2, 4);
    printf("     scroll 3000 cycles: off dc %d..%d mean %.1f; hammer_dc 8: dc %d..%d mean %.1f\n", a.mindc, a.maxdc,
           (double)a.sum / (ROWS * EPD_W), b.mindc, b.maxdc, (double)b.sum / (ROWS * EPD_W));
    CHECK(a.maxdc >= 40, "off: the record drifts white-ward (max %d)", a.maxdc);
    CHECK(b.maxdc <= 8 + 10, "T 8: |dc| stays near T + a few hammer frames (max %d <= 18)", b.maxdc);
    CHECK(b.mindc >= -(8 + 10), "T 8: and black-ward too (min %d)", b.mindc);
    CHECK(!b.nfw, "T 8: the flags equal dc > T / dc < -T of the record after the last fold (%ld pixels differ)", b.nfw);
    scroll_res c1 = scroll(8, 3000, 2, 1), c2 = scroll(8, 3000, 2, 8);
    CHECK(c1.maxdc <= 8 + 10 && c2.maxdc <= 8 + 10, "T 8 with the visit every cycle (max %d) and every 8th (max %d, the flag's lag)", c1.maxdc, c2.maxdc);
    scroll_res e3 = scroll(8, 3000, 3, 4);
    CHECK(e3.maxdc <= 8 + 10, "T 8, 3 px edges (max %d)", e3.maxdc);

    /* the flags of an armed lane: from its dc, the borders of T */
    static const int Ts[3] = { 1, 8, 126 };
    for (int t = 0; t < 3; t++) {
        epd_stag_par p = mkpar(Ts[t]);
        bp4_state s;
        if (bp4_alloc(&s)) exit(2);
        static uint32_t D[(size_t)EPD_PK_S * EPD_H];
        int T = Ts[t], vals[] = { -127, -T - 1, -T, -1, 0, 1, T, T + 1, 127 }, nv = sizeof vals / sizeof *vals;
        for (int x = 0; x < EPD_W; x++) D[x] = epd_stag_cold(x & 1 ? 30 : 0, 0, 0, vals[x % nv]);
        for (int k = 0; k < BP_NK; k++) bp4_lane_arm(&s, &p, k, 0, k, k == BP_NK - 1 ? 0xFFFF0000u : 0xFFFFFFFFu, D);
        long bad = 0;
        for (int x = 0; x < EPD_W; x++) {
            int d = vals[x % nv];
            uint32_t bit = 1u << (31 - x % 32);
            size_t o = (size_t)x / 32;
            bad += ((s.fw[o] & bit) != 0) != (d > T) || ((s.fb[o] & bit) != 0) != (d < -T);
        }
        CHECK(!bad, "arm: T %d, the flags of a lane come from its dc (%ld pixels wrong)", T, bad);
        /* an evict clears them */
        uint32_t *Dout = D;
        for (int k = 0; k < BP_NK; k++) bp4_lane_evict(&s, &p, k, 0, k, k == BP_NK - 1 ? 0xFFFF0000u : 0xFFFFFFFFu, Dout);
        bad = 0;
        for (int k = 0; k < BP_NK; k++) bad += s.fw[k] != 0 || s.fb[k] != 0;
        CHECK(!bad, "evict: T %d, the flags are cleared", T);
        bp4_free(&s);
    }
#endif
    printf("%s\n", fails ? "epd-hammer-test: FAIL" : "epd-hammer-test: ok");
    return fails != 0;
}
