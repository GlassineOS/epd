/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The target phase's body before the ARMED fast path (epd_line_place as it was), kept as
 * epd_line_place_ref: the oracle of epd-place-test and the "before" of epd-place-bench.
 * Frozen: never edit it to make a test pass. */
#include <stdlib.h>
#include <string.h>
#include "ln-place-ref.h"

static epd_rect clip(epd_rect r)
{
    if (r.x < 0) { r.w += r.x; r.x = 0; }
    if (r.y < 0) { r.h += r.y; r.y = 0; }
    if (r.x + r.w > EPD_W) r.w = EPD_W - r.x;
    if (r.y + r.h > EPD_H) r.h = EPD_H - r.y;
    if (r.w < 0) r.w = 0;
    if (r.h < 0) r.h = 0;
    return r;
}


static long resolve_chunk(uint32_t *restrict d, uint16_t *restrict w, const uint8_t *restrict t, int n)
{
    long c = 0;
    for (int i = 0; i < n; i++) c += w[i] == EPD_PK_FIN;
    if (!c) return 0;
    for (int i = 0; i < n; i++) {
        uint32_t m = (uint32_t)-(uint32_t)(w[i] == EPD_PK_FIN);
        d[i] = (d[i] & ~(m & 31u)) | (t[i] & 31u & m);
        w[i] = (uint16_t)((w[i] & ~m) | (EPD_PK_IDLE & m));
    }
    return c;
}


/* the lines of r (16-px aligned, clipped): [*l0, *l1) */
static int ln_cols(epd_rect r, int *l0, int *l1)
{
    r = clip(r);
    if (r.w <= 0 || r.h <= 0) return 0;
    *l0 = r.x / EPD_LN_PX;
    *l1 = (r.x + r.w + EPD_LN_PX - 1) / EPD_LN_PX;
    return 1;
}

static inline void ln_owe(epd_ln_part *o, int x, int y)
{
    if (!o->owed) { o->ob[0] = x; o->ob[2] = x + 1; o->ob[1] = y; o->ob[3] = y + 1; }
    else {
        if (x < o->ob[0]) o->ob[0] = x;
        if (x + 1 > o->ob[2]) o->ob[2] = x + 1;
        if (y < o->ob[1]) o->ob[1] = y;
        if (y + 1 > o->ob[3]) o->ob[3] = y + 1;
    }
    o->owed++;
}

static inline void ln_rows(int *a, int *b, int y)
{
    if (y < *a) *a = y;
    if (y + 1 > *b) *b = y + 1;
}

/* the level the plane's byte asks for (the claim's levels_of: (g >> 4) << 1) */
static inline unsigned ln_lev(uint8_t g) { return (unsigned)(g & 0xF0) >> 3; }

void epd_line_place_ref(epd_engine *e, epd_lines *L, const uint8_t *g, int gs, epd_rect pr, int y0, int y1, int mark, int wopen, unsigned dbands, int chk,
                    epd_ln_part *o)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    memset(o, 0, sizeof *o);
    o->dy0 = o->ty0 = EPD_H;
    int l0, l1;
    if (!ln_cols(pr, &l0, &l1)) return;
    if (y0 < pr.y) y0 = pr.y;
    if (y1 > pr.y + pr.h) y1 = pr.y + pr.h;
    for (int y = y0; y < y1; y++) {
        uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        size_t q = (size_t)y * EPD_PK_S;
        const uint8_t *gr = g + (size_t)y * gs;
        if (dbands >> (y / EPD_LN_BAND) & 1) ln_rows(&o->dy0, &o->dy1, y);
        for (int lx = l0; lx < l1; lx++) {
            unsigned b = lr[lx], st = b & EPD_LN_STATE;
            if (!mark && !(b & EPD_LN_WANT)) continue;
            int x0 = lx * EPD_LN_PX;
            uint8_t *t = k->T + q + x0;
            const uint8_t *gp = gr + x0;
            if (st == EPD_LN_EVICTING) {        /* (not the CPU's yet: placed after its takeover) */
                epd_ln_put(&o->d, y, lr + lx, b | EPD_LN_WANT);
                o->waiting++;
                continue;
            }
            if (st == EPD_LN_ARMED) {           /* the target write: black/white where it differs, greys owed */
                int ch = 0;
                for (int i = 0; i < EPD_LN_PX; i++) {
                    unsigned gl = ln_lev(gp[i]), old = t[i] & 31u;
                    if (gl == old) continue;
                    if (gl == 0 || gl == 30) { t[i] = (uint8_t)(gl | EPD_PK_ARM); ch = 1; }
                    else ln_owe(o, x0 + i, y);
                }
                if (chk) {
                    const uint16_t *w = k->W + q + x0;
                    for (int i = 0; i < EPD_LN_PX; i++) o->finarmed += w[i] == EPD_PK_FIN;
                }
                if (ch) { ln_rows(&o->ty0, &o->ty1, y); o->targeted++; }
                epd_ln_put(&o->d, y, lr + lx, ch ? (b & ~(EPD_LN_WANT | 0xF8u)) : (b & ~EPD_LN_WANT));
                continue;
            }
            /* PARKED: place */
            uint16_t *w = k->W + q + x0;
            uint32_t *d = k->D + q + x0;
            int busy = 0, fin = 0, fit = 0, ev = 0;
            uint8_t lvs[EPD_LN_PX];
            for (int i = 0; i < EPD_LN_PX; i++) {
                busy |= w[i] != EPD_PK_IDLE && w[i] != EPD_PK_FIN;
                fin |= w[i] == EPD_PK_FIN;
                ev |= t[i] & EPD_PK_EVICT;
            }
            if (ev) {                           /* (in an evict's box, its words not acked yet: an arm would clear the request, the word never acks; placed after the takeover) */
                epd_ln_put(&o->d, y, lr + lx, b | EPD_LN_WANT);
                o->waiting++;
                continue;
            }
            if (busy) {                         /* (a LUT update runs here: it finishes first, I5) */
                epd_ln_put(&o->d, y, lr + lx, b | EPD_LN_WANT);
                o->busy++;
                continue;
            }
            for (int i = 0; i < EPD_LN_PX; i++) {
                unsigned gl = ln_lev(gp[i]), lv = (unsigned)epd_pk_lev(d[i], w[i], t[i]);
                int bw = gl == 0 || gl == 30;
                lvs[i] = (uint8_t)lv;
                fit |= bw && gl != lv;
                if (!bw && gl != lv) ln_owe(o, x0 + i, y);     /* (a grey that differs: owed, whether the line arms or not) */
            }
            if (!fit) {                         /* (no black/white pixel differs: not armed, done; its greys owed) */
                if (b & EPD_LN_WANT) epd_ln_put(&o->d, y, lr + lx, b & ~EPD_LN_WANT);
                continue;
            }
            if (fin) {
                if (!wopen) { epd_pk_w_rows(e, y, y + 1); wopen = -1; }
                else if (wopen < 0) epd_pk_w_rows(e, y, y + 1);
                resolve_chunk(d, w, t, 16);
                o->wrote_w = 1;
            }
            for (int i = 0; i < EPD_LN_PX; i++) {      /* (I9: a grey of the plane never a target; the pixel's own level, its rail on the lane, the takeover's WANT gives the grey back) */
                unsigned gl = ln_lev(gp[i]);
                t[i] = (uint8_t)((gl == 0 || gl == 30 ? gl : lvs[i]) | EPD_PK_ARM);
            }
            epd_ln_put(&o->d, y, lr + lx, EPD_LN_ARMED);           /* (WANT cleared, age 0) */
            ln_rows(&o->dy0, &o->dy1, y);
            ln_rows(&o->ty0, &o->ty1, y);
            o->armed++;
        }
    }
}

