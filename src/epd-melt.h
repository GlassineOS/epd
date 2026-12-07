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
 * phases are the waveform's own codes (1 black, 2 white).
 *
 * rn > 0 (melt_rail, 1..EPD_MELT_NMAX) also replaces the black/white target cells whose old level is
 * a rail: from the same rail (old = new, the diagonal: only when the table has it, diag, i.e. a table
 * of a full or flash update; a partial one never drives an unchanged pixel) rn frames toward that rail
 * (white: rn white frames, black: rn black frames), the pixel does not leave it; from the opposite rail
 * the panel's own uncut A2 transition (a2 frames), a full swing without the GC16's flash. Cells from a
 * grey level keep the GC16's.
 *
 * Returns the frames (malloc'd, at least ng) in *nout, NULL if out of memory. */
static inline uint8_t *epd_melt_table_r(const uint8_t *gc, int ng, const uint8_t *a2, int na, int rn, int diag, int *nout)
{
    int nf = ng;
    if (rn < 0) rn = 0;
    if (rn > EPD_MELT_NMAX) rn = EPD_MELT_NMAX;
    for (int lv = 2; lv <= 28; lv += 2) {
        int w = (lv <= EPD_MELT_DARK_MAX ? na : 0) + (lv <= EPD_MELT_DARK_MAX ? epd_own_n(0, lv) : epd_own_n(1, lv));
        int b = epd_own_n(0, lv);
        if (w > nf) nf = w;
        if (b > nf) nf = b;
    }
    if (rn && na > nf) nf = na;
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
    if (rn)
        for (int nw = 0; nw <= 30; nw += 30)
            for (int old = 0; old <= 30; old += 30) {
                const int idx = nw << 5 | old;
                if (nw == old && !diag) continue;
                for (int k = 0; k < nf; k++) t[(size_t)k * 1024 + idx] = 0;
                if (nw == old) { for (int k = 0; k < rn; k++) t[(size_t)k * 1024 + idx] = nw ? 2 : 1; continue; }
                for (int k = 0; k < na; k++) t[(size_t)k * 1024 + idx] = a2[(size_t)k * 1024 + idx] & 3;
            }
    *nout = nf;
    return t;
}

static inline uint8_t *epd_melt_table(const uint8_t *gc, int ng, const uint8_t *a2, int na, int *nout)
{
    return epd_melt_table_r(gc, ng, a2, na, 0, 1, nout);
}

/* Is the cell (new, old) one the melt table replaced (rn as in epd_melt_table_r, diag: the table has the
 * diagonal)? */
static inline int epd_melt_cell(int nw, int old, int rn, int diag)
{
    if ((old == 0 || old == 30) && nw >= 2 && nw <= 28 && !(nw & 1)) return 1;
    return rn > 0 && (nw == 0 || nw == 30) && (old == 0 || old == 30) && (nw != old || diag);
}

/* The DC payback of the melt table's own cells (a pixel pays its white-ward surplus with extra black
 * frames where it already sits at black: dc_pay_melt, epd-engine.c pay_tab). Returns 1 if the cell can
 * pay, *ins = the frame the extra black frames go before:
 *   a grey from black      before the first white frame (frame 0): the pixel is on the black rail;
 *   a dark grey from white after the A2's na frames, the pixel is at black there, before the white melt;
 *   a light grey from white never: it is white, black frames would darken it (it only drives black);
 *   black from black (rn)  before the rn black frames: more black on black;
 *   white from white, the cells from the opposite rail (rn): never (white drive on white cannot pay;
 *                          the A2 swing is the panel's own and a pixel on black pays at the next GC16).
 * Not a melt cell: the caller's GC16 rule. */
static inline int epd_melt_pay_cell(int nw, int old, int na, int rn, int diag, int *ins)
{
    *ins = 0;
    if ((old == 0 || old == 30) && nw >= 2 && nw <= 28 && !(nw & 1)) {
        if (old == 0) return 1;
        if (nw <= EPD_MELT_DARK_MAX) { *ins = na; return 1; }
        return 0;
    }
    return rn > 0 && nw == 0 && old == 0 && diag;
}

/* The black-ward debt's payback (dc_pay_white): extra WHITE frames where the pixel sits at white. Every melt cell that
 * starts from white can pay it, before frame 0: the light and dark greys from white (white frames, then the black melt
 * or the A2 to black), white on white (rn), the A2 swing from white to black (rn). Returns 1 if the cell can */
static inline int epd_melt_payw_cell(int nw, int old, int rn, int diag)
{
    return old == 30 && epd_melt_cell(nw, old, rn, diag);
}

/* The payback class a surplus pays with the cap dc_pay_melt (the engine's ladder, epd-engine.c pay_pass): the
 * largest of 1, 2, 4, ... and the cap itself that is within min(surplus, cap); 0 for no surplus */
static inline int epd_melt_pay_class(int surplus, int cap)
{
    if (surplus <= 0 || cap <= 0) return 0;
    int w = surplus < cap ? surplus : cap, k = 0;
    for (int c = 1; c < cap; c *= 2) if (c <= w) k = c;
    return cap <= w ? cap : k;
}

#endif
