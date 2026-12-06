/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-melt — the "own curves" of a one-way partial drive and DBK, the way a motion run ends:
 * the dithered picture of an A2 run melts into its greys with no flash. Shared by the
 * engine (EPD_MELT, epd-engine.c) and glassine-epdlab (the suites that chose it).
 *
 * The own curves (photo-measured at 24 C, GC16 levels, 30 = white; points n frames -> level):
 * n black frames from the calibrated white, n white frames from black. Linear between the
 * points, the last two (8 frames) extended by a guess. They are approximate on purpose. */
#ifndef EPD_MELT_H
#define EPD_MELT_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static const double epd_cur_from_white[][2] = { { 0, 30 }, { 1, 30 }, { 2, 26 }, { 4, 17 }, { 6, 10 }, { 8, 7 } };
static const double epd_cur_from_black[][2] = { { 0, 0 }, { 1, 12 }, { 2, 17 }, { 4, 25 }, { 6, 28 }, { 8, 29 } };
#define EPD_NCUR 6
#define EPD_MELT_NMAX 8
/* DBK: a grey level up to this one is "dark" (see docs/epdlab.md, "DBK as the run end") */
#define EPD_MELT_DARK_MAX 22

static inline double epd_own_level(int rail, int n)
{
    const double (*c)[2] = rail ? epd_cur_from_white : epd_cur_from_black;
    if (n <= 0) return c[0][1];
    if (n >= c[EPD_NCUR - 1][0]) return c[EPD_NCUR - 1][1];
    for (int i = 1; i < EPD_NCUR; i++)
        if (n <= c[i][0]) return c[i - 1][1] + (c[i][1] - c[i - 1][1]) * (n - c[i - 1][0]) / (c[i][0] - c[i - 1][0]);
    return c[EPD_NCUR - 1][1];
}

static inline double epd_melt_abs(double v) { return v < 0 ? -v : v; }

/* the frame count that lands nearest the level (ties: fewer frames) */
static inline int epd_own_n(int rail, int level)
{
    int best = 0;
    for (int n = 1; n <= EPD_MELT_NMAX; n++)
        if (epd_melt_abs(epd_own_level(rail, n) - level) < epd_melt_abs(epd_own_level(rail, best) - level) - 1e-9) best = n;
    return best;
}

/* The DBK table: the frames of a GC16 table (gc, ng frames of 1024 phases, [frame][new * 32 + old])
 * with the cells of a grey target (an even level 2..28) from a rail (old 0 or 30) replaced by the
 * melt: from black n white frames (n = the own-curve count of the target), from white n black frames;
 * a dark target (<= EPD_MELT_DARK_MAX) from white first goes to black with the panel's own A2 (a2,
 * na frames, its uncut white -> black transition) and then the black rail's count of white frames.
 * Every other cell is the GC16's (black/white targets, a grey from a grey, the same level). The
 * phases are the waveform's own codes (1 black, 2 white). Returns the frames (malloc'd, at least ng)
 * in *nout, NULL if out of memory. */
static inline uint8_t *epd_melt_table(const uint8_t *gc, int ng, const uint8_t *a2, int na, int *nout)
{
    int nf = ng;
    for (int lv = 2; lv <= 28; lv += 2) {
        int w = (lv <= EPD_MELT_DARK_MAX ? na : 0) + (lv <= EPD_MELT_DARK_MAX ? epd_own_n(0, lv) : epd_own_n(1, lv));
        int b = epd_own_n(0, lv);
        if (w > nf) nf = w;
        if (b > nf) nf = b;
    }
    uint8_t *t = calloc((size_t)nf, 1024);
    if (!t) return NULL;
    memcpy(t, gc, (size_t)ng * 1024);
    for (int lv = 2; lv <= 28; lv += 2)
        for (int rail = 0; rail < 2; rail++) {
            const int old = rail ? 30 : 0, idx = lv << 5 | old;
            for (int k = 0; k < nf; k++) t[(size_t)k * 1024 + idx] = 0;
            int k = 0;
            if (!rail) { for (int i = epd_own_n(0, lv); i > 0; i--) t[(size_t)k++ * 1024 + idx] = 2; continue; }
            if (lv <= EPD_MELT_DARK_MAX) {
                for (int i = 0; i < na; i++) t[(size_t)k++ * 1024 + idx] = a2[(size_t)i * 1024 + (0 << 5 | 30)] & 3;
                for (int i = epd_own_n(0, lv); i > 0; i--) t[(size_t)k++ * 1024 + idx] = 2;
            } else
                for (int i = epd_own_n(1, lv); i > 0; i--) t[(size_t)k++ * 1024 + idx] = 1;
        }
    *nout = nf;
    return t;
}

#endif
