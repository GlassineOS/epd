/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-stagger — staggered cut steps: the CPU reference (epd-stagger.h) */
#include <stdlib.h>
#include <string.h>
#include "epd-stagger.h"
#include "epd-bluenoise.h"
#include "epd-dither.h"
#ifdef __aarch64__
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

uint8_t epd_stag_dqt[64][64];
unsigned epd_stag_dgen;
void epd_stag_dither_set(int pattern)
{
    for (int y = 0; y < 64; y++)
        for (int x = 0; x < 64; x++) epd_stag_dqt[y][x] = (uint8_t)epd_stag_dq(epd_dither_rank(x, y, pattern));
    epd_stag_dgen++;
}

int epd_stag_cells_ok(int w, int h)
{
    return (w == 8 || w == 16 || w == 32 || w == 64) && h >= 1 && h <= 64 && !(h & (h - 1)) && (64 / w) * (64 / h) >= 2;
}

int epd_stag_cells_parse(const char *s, int *w, int *h)
{
    if (strncmp(s, "cells", 5)) return -1;
    s += 5;
    int a = 8, b;
    if (*s >= '0' && *s <= '9') a = (int)strtol(s, (char **)&s, 10);
    b = a;
    if (*s == 'x' && s[1] >= '0' && s[1] <= '9') b = (int)strtol(s + 1, (char **)&s, 10);
    if (!epd_stag_cells_ok(a, b)) return -1;
    *w = a, *h = b;
    return 0;
}

static const uint16_t *cell_tabs[2][4][7];      /* [ord][log2 w - 3][log2 h] */

/* the key cell k (j << tx | i, row j, column i) of tile (px, py) is sorted
 * by: blue noise its rank; wbayer the top 4 bits of the Bayer index of its
 * (cell column, cell row), then k (raster order: consecutive places stay
 * near each other in a class) */
static int cell_key(int ord, int px, int py, int tx, int ty, int k)
{
    int cx = px << tx | (k & ((1 << tx) - 1)), cy = py << ty | k >> tx;
    if (ord == EPD_STAG_CORD_WBAYER) return (epd_stag_brank(cx, cy) >> 8) << 9 | k;
    return epd_bn_rank[cy][cx];
}

const uint16_t *epd_stag_cells(int w, int h, int cord)
{
    if (!epd_stag_cells_ok(w, h) || cord < 0 || cord > EPD_STAG_CORD_WBAYER) return NULL;
    int wl = __builtin_ctz((unsigned)w), hl = __builtin_ctz((unsigned)h);
    const uint16_t **slot = &cell_tabs[cord][wl - 3][hl];
    const uint16_t *t = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
    if (t) return t;
    uint16_t *n = malloc(2 * 4096 * sizeof *n);
    if (!n) return NULL;
    int tx = 6 - wl, ty = 6 - hl, nc = 1 << (tx + ty);      /* cells a tile: 1 << tx across, 1 << ty down */
    for (int py = 0; py < 1 << hl; py++)                    /* the tiles of the 64 x 64 cell period */
        for (int px = 0; px < 1 << wl; px++) {
            int ord[512];
            for (int k = 0; k < nc; k++) {                  /* the tile's cells by their keys (insertion sort; keys unique) */
                int key = cell_key(cord, px, py, tx, ty, k), m = k;
                while (m > 0 && cell_key(cord, px, py, tx, ty, ord[m - 1]) > key) {
                    ord[m] = ord[m - 1];
                    m--;
                }
                ord[m] = k;
            }
            for (int s = 0; s < nc; s++) {
                int k = ord[s];
                n[(py << ty | k >> tx) * 64 + (px << tx | (k & ((1 << tx) - 1)))] = (uint16_t)(s << (wl + hl));   /* s << (12 - log2 nc) */
                n[4096 + (py << ty | s >> tx) * 64 + (px << tx | (s & ((1 << tx) - 1)))] = (uint16_t)k;
            }
        }
    const uint16_t *exp = NULL;
    if (!__atomic_compare_exchange_n(slot, &exp, n, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        free(n);                                            /* (another thread's first) */
        return exp;
    }
    return n;
}

#define NPX ((size_t)EPD_W * EPD_H)

int epd_stag_init(epd_stag *s)
{
    memset(s, 0, sizeof *s);
    s->hot = calloc(NPX, sizeof *s->hot);
    s->cold = calloc(NPX, sizeof *s->cold);
    s->tgt = calloc(NPX, 1);
    s->ld = calloc(NPX, 1);
    s->ack = calloc(NPX / 8, 1);
    if (!s->hot || !s->cold || !s->tgt || !s->ld || !s->ack) { epd_stag_free(s); return -1; }
    return 0;
}

void epd_stag_free(epd_stag *s)
{
    free(s->hot); free(s->cold); free(s->tgt); free(s->ld); free(s->ack);
    s->hot = NULL; s->cold = NULL; s->tgt = NULL; s->ld = NULL; s->ack = NULL;
}

void epd_stag_lanes_park(epd_stag *s)
{
    for (size_t i = 0; i < NPX; i++) s->hot[i] = EPD_STAG_PARKL;
    memset(s->ack, 1, NPX / 8);
}

/* one pixel: its phase this frame; the state stepped (the GPU's pass does the
 * same per pixel: epd-gpu.c stag_cs) */
static inline unsigned px(uint16_t *hp, uint32_t *cp, int t, int dq, int grank, int fm, unsigned f6, const epd_stag_par *p)
{
    unsigned h = *hp, ph = h & 3, n = (h >> 2) & 15, age = (f6 - (h >> 6)) & 63;
    int pos = fm - (grank * p->G >> 12);    /* (grank: the group's rank; dq: the dither's, epd_stag_dqt) */
    if (pos < 0) pos += p->G;
    /* ctl 2: a step may also follow its predecessor without the idle frame
     * (age == n), but only one driving the same way (a reversal waits a cycle);
     * ctl 3: any step (k counts the pulses without an idle frame) */
    if (pos == 0 && (ph == 0 || age > n || (p->ctl >= 2 && age == n))) {   /* its group's frame, its step done */
        int tb = p->dither ? (t >= 2 * dq ? 30 : 0) : t >= 16 ? 30 : 0;
        int pr0 = p->payrule && p->ctl;
        if (EPD_STAG_LV(h) == (tb ? 1u : 0u) &&
            (!p->ctl || (EPD_STAG_SET(h) && !(p->pay && !pr0 && EPD_STAG_DUE(h))))) {
            *hp = (uint16_t)(h & ~3u);                  /* nothing to do (the hot bits say so) */
            return 0;
        }
        uint32_t c = *cp;
        int l = EPD_STAG_LEVEL(c), op = EPD_STAG_OP(c), st = EPD_STAG_STALE(c), dc = EPD_STAG_DC(c), b = 0;
        int sd = tb ? 1 : -1, nn = 0, k = 0, pr = p->payrule && p->ctl;
        if (pr) {                                       /* payrule: the budget (epd-stagger.h) */
            l = epd_stag_ldec(l, &b);
            if (l != tb) {                              /* an arrival starts: b from it (a rail only) */
                int x = -dc * sd - (tb ? p->R - op : op);
                b = (l != 0 && l != 30) || x <= 0 ? 0 : x < p->pcap ? x : p->pcap;
                if (p->htop > 0 && (l == 0 || l == 30) && (tb ? p->R - op : op) < p->R) {   /* the top-up: a reversal */
                    int t = p->htop < p->pcap ? p->htop : p->pcap;
                    b = b > t ? b : t;
                }
            }
        }
        if (!p->ctl) nn = tb != l ? p->n : 0;
        else if (p->ctl == 3) {
            int need = tb ? p->R - op : op, owe = -dc * sd;
            int want = pr ? need + b : need > 0 ? need : p->pay && owe >= p->pay ? owe : 0;
            int kin = ph && age == n ? EPD_STAG_K(c) : 0;   /* pulses since its last idle frame */
            int Gc = p->G < 16 ? p->G : 15;            /* (the 4-bit n field) */
            nn = want < Gc ? want : Gc;
            if (nn == p->G && kin + nn > p->K) nn = p->G - 1;   /* an idle frame at this cycle's end (G 1: the frame) */
            k = nn == p->G ? kin + nn : 0;
        } else if (pr) {
            int need = tb ? p->R - op : op, cap = need > 0 || p->ctl != 2 ? p->n : (p->G < 16 ? p->G : 15);
            nn = need + b < cap ? need + b : cap;
        } else {
            int need = tb ? p->R - op : op;
            if (need > 0) nn = need < p->n ? need : p->n;
            else if (p->pay && -dc * sd >= p->pay) {
                int cap = p->ctl == 2 ? (p->G < 16 ? p->G : 15) : p->n;    /* ctl 2: payback through the idle slot too (15: the n field) */
                nn = -dc * sd < cap ? -dc * sd : cap;
            }
        }
        if (p->ctl == 2 && ph && age == n && nn && ph != (tb ? 2u : 1u))
            return 0;                                   /* the idle frame first (state unchanged) */
        if (nn || tb != l) st = 1;
        if (pr) {                                       /* the frames past the need pay b off */
            int need = tb ? p->R - op : op;
            b -= nn > need ? nn - need : 0;
        }
        op += sd * nn;
        op = op < 0 ? 0 : op > p->R ? p->R : op;
        dc += sd * nn;
        dc = dc < -EPD_STAG_DCMAX ? -EPD_STAG_DCMAX : dc > EPD_STAG_DCMAX ? EPD_STAG_DCMAX : dc;
        l = pr ? epd_stag_lenc(tb, b) : tb;
        h = (nn ? (tb ? 2u : 1u) | (unsigned)nn << 2 | f6 << 6 : 0) | epd_stag_hotbits(l, op, dc, p);
        *hp = (uint16_t)h;
        *cp = epd_stag_cold(l, op, st, dc) | (uint32_t)k << 12;
        return nn ? h & 3 : 0;
    }
    return ph && age < n ? ph : 0;
}

/* lanes: one pixel (the GPU: epd-gpu.c stag_cs LANES); *pk: parked after it */
static inline unsigned px_lane(uint16_t *hp, uint32_t *cp, unsigned tb, int dq, int grank, int fm, unsigned f6, const epd_stag_par *p,
                               int *sm, int *pk)
{
    unsigned h = *hp, ph = h & 3, n = (h >> 2) & 15, age = (f6 - (h >> 6)) & 63;
    int pos = fm - (grank * p->G >> 12);
    if (pos < 0) pos += p->G;
    int done = pos == 0 && (ph == 0 || age > n || (p->ctl >= 2 && age == n)), parked = EPD_STAG_LV(h) == 3;
    *sm = done;
    if (parked && (!done || (tb & (EPD_PK_ARM | EPD_PK_EVICT)) != EPD_PK_ARM)) { *pk = 1; return 0; }
    if (parked) {                                   /* arm: the engine's state, its hot bits */
        uint32_t c = *cp;
        *hp = (uint16_t)epd_stag_hotbits(EPD_STAG_LEVEL(c), EPD_STAG_OP(c), EPD_STAG_DC(c), p);
    } else if (done && (tb & EPD_PK_EVICT)) {       /* evict: the final cold state, parked */
        uint32_t c = *cp;
        int b, l = epd_stag_ldec(EPD_STAG_LEVEL(c), &b);
        *cp = (c & ~31u) | (uint32_t)l;
        *hp = (uint16_t)EPD_STAG_PARKL;
        *pk = 1;
        return 0;
    }
    *pk = 0;
    return px(hp, cp, (int)(tb & 31), dq, grank, fm, f6, p);
}

void epd_stag_rows(epd_stag *s, const epd_stag_par *p, const uint32_t *tpl, uint32_t *words, int y0, int y1)
{
    int fm = (int)(s->f % (unsigned)p->G);
    unsigned f6 = s->f & 63;
    const uint16_t *ct = p->stripe > 0 && p->cellw ? epd_stag_cells(p->cellw, p->cellh, p->cellord) : NULL;
    for (int y = y0; y < y1; y++) {
        size_t o = (size_t)y * EPD_W, wo = (size_t)(EPD_DATA0 / EPD_LINE + EPD_H - 1 - y) * EPD_LINE + EPD_DATA0 % EPD_LINE;
        const uint16_t *rk = epd_bn_rank[y & 63];
        const uint8_t *dr = epd_stag_dqt[y & 63];
        for (int gx = 0; gx < EPD_W / 8; gx++) {
            uint32_t w = tpl[wo + gx];
            int anysm = 0, npk = 0, ev = -1;
            for (int i = 0; i < 8; i++) {
                int x = gx * 8 + i, sm, pk;
                unsigned tb = s->tgt[o + x];
                if (ev < 0 && (tb & EPD_PK_EVICT)) ev = (tb & EPD_PK_TOG) != 0;
                w |= px_lane(s->hot + o + x, s->cold + o + x, tb, dr[x & 63], ct ? epd_stag_crank(ct, p, x, y) : epd_stag_grank(p, x, y, rk[x & 63]),
                             fm, f6, p, &sm, &pk) << (14 - 2 * i);
                anysm |= sm;
                npk += pk;
            }
            if (anysm && npk == 8 && ev >= 0) s->ack[(size_t)y * (EPD_W / 8) + gx] = (uint8_t)(1 | ev << 1);
            words[wo + gx] = w;
        }
    }
}

/* ---- lanes: the CPU's side of the requests (epd-stagger.h) ---- */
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

epd_rect epd_stag_lane_pad(epd_rect r)
{
    r = clip(r);
    if (r.w <= 0 || r.h <= 0) return (epd_rect){ 0, 0, 0, 0 };
    int x0 = r.x & ~15, x1 = (r.x + r.w + 15) & ~15;
    if (x1 > EPD_W) x1 = EPD_W;
    return (epd_rect){ x0, r.y, x1 - x0, r.h };
}

/* (16 px = one 64-B line of D: a chunk with no FIN word is left unwritten, a
 * chunk with one is resolved branch-free. Only chunks holding a FIN word are
 * stored to, and an armed lane holds none, so no store touches a line of the
 * GPU's. a run's start, after the engine's first cut finished
 * the whole window, spent ~27 ms here per pixel) */
__attribute__((optimize("O3")))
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

/* one whole 16-px line: does it hold a FIN word (a vector test) */
static inline int line_fin(const uint16_t *w)
{
#ifdef __aarch64__
    const uint16x8_t F = vdupq_n_u16(EPD_PK_FIN);
    return vmaxvq_u16(vorrq_u16(vceqq_u16(vld1q_u16(w), F), vceqq_u16(vld1q_u16(w + 8), F))) != 0;
#elif defined(__SSE2__)
    const __m128i F = _mm_set1_epi16((short)EPD_PK_FIN);
    return _mm_movemask_epi8(_mm_or_si128(_mm_cmpeq_epi16(_mm_loadu_si128((const __m128i *)w), F),
                                          _mm_cmpeq_epi16(_mm_loadu_si128((const __m128i *)(w + 8)), F))) != 0;
#else
    int c = 0;
    for (int i = 0; i < 16; i++) c |= w[i] == EPD_PK_FIN;
    return c;
#endif
}

/* one whole 16-px line holding a FIN word: resolve_chunk's rule as a vector
 * blend */
__attribute__((optimize("O3")))
static long resolve_line(uint32_t *restrict d, uint16_t *restrict w, const uint8_t *restrict t)
{
#ifdef __aarch64__
    const uint16x8_t F = vdupq_n_u16(EPD_PK_FIN), I = vdupq_n_u16(EPD_PK_IDLE);
    const uint32x4_t L = vdupq_n_u32(31);
    uint16x8_t w0 = vld1q_u16(w), w1 = vld1q_u16(w + 8);
    uint16x8_t m[2] = { vceqq_u16(w0, F), vceqq_u16(w1, F) };
    vst1q_u16(w, vbslq_u16(m[0], I, w0));
    vst1q_u16(w + 8, vbslq_u16(m[1], I, w1));
    uint8x16_t tb = vld1q_u8(t);
    uint16x8_t tw[2] = { vmovl_u8(vget_low_u8(tb)), vmovl_u8(vget_high_u8(tb)) };
    for (int h = 0; h < 2; h++) {
        uint32x4_t ml = vreinterpretq_u32_s32(vmovl_s16(vreinterpret_s16_u16(vget_low_u16(m[h]))));
        uint32x4_t mh = vreinterpretq_u32_s32(vmovl_s16(vreinterpret_s16_u16(vget_high_u16(m[h]))));
        uint32_t *dp = d + 8 * h;
        vst1q_u32(dp, vbslq_u32(vandq_u32(ml, L), vmovl_u16(vget_low_u16(tw[h])), vld1q_u32(dp)));
        vst1q_u32(dp + 4, vbslq_u32(vandq_u32(mh, L), vmovl_u16(vget_high_u16(tw[h])), vld1q_u32(dp + 4)));
    }
    return vaddvq_u16(vaddq_u16(vshrq_n_u16(m[0], 15), vshrq_n_u16(m[1], 15)));
#elif defined(__SSE2__)
    const __m128i F = _mm_set1_epi16((short)EPD_PK_FIN), I = _mm_set1_epi16(EPD_PK_IDLE), L = _mm_set1_epi32(31), Z = _mm_setzero_si128();
    __m128i w0 = _mm_loadu_si128((const __m128i *)w), w1 = _mm_loadu_si128((const __m128i *)(w + 8));
    __m128i m[2] = { _mm_cmpeq_epi16(w0, F), _mm_cmpeq_epi16(w1, F) };
    _mm_storeu_si128((__m128i *)w, _mm_or_si128(_mm_and_si128(m[0], I), _mm_andnot_si128(m[0], w0)));
    _mm_storeu_si128((__m128i *)(w + 8), _mm_or_si128(_mm_and_si128(m[1], I), _mm_andnot_si128(m[1], w1)));
    __m128i tb = _mm_loadu_si128((const __m128i *)t);
    __m128i tw[2] = { _mm_unpacklo_epi8(tb, Z), _mm_unpackhi_epi8(tb, Z) };
    for (int h = 0; h < 2; h++) {
        __m128i ms[2] = { _mm_and_si128(_mm_unpacklo_epi16(m[h], m[h]), L), _mm_and_si128(_mm_unpackhi_epi16(m[h], m[h]), L) };
        __m128i ts[2] = { _mm_unpacklo_epi16(tw[h], Z), _mm_unpackhi_epi16(tw[h], Z) };
        for (int j = 0; j < 2; j++) {
            __m128i *dp = (__m128i *)(d + 8 * h + 4 * j), dv = _mm_loadu_si128(dp);
            _mm_storeu_si128(dp, _mm_or_si128(_mm_and_si128(ms[j], ts[j]), _mm_andnot_si128(ms[j], dv)));
        }
    }
    return __builtin_popcount((unsigned)_mm_movemask_epi8(_mm_packs_epi16(m[0], m[1])));
#else
    return resolve_chunk(d, w, t, 16);
#endif
}

long epd_stag_lane_resolve(epd_engine *e, epd_rect r)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    long n = 0;
    int wm = 0;
    r = clip(r);
    /* (one pass, a 16-px line at a time: a line with no FIN word only read,
     * W's rows marked before the first store. the scalar
     * form with a row pre-scan was ~10 ms of a run's start) */
    for (int y = r.y; y < r.y + r.h; y++) {
        size_t q = (size_t)y * EPD_PK_S;
        int x1 = r.x + r.w;
        for (int x = r.x; x < x1; ) {
            int c = 16 - (x & 15);      /* (to the next 16-px line) */
            if (c > x1 - x) c = x1 - x;
            uint16_t *w = k->W + q + x;
            int has = c == 16 ? line_fin(w) : 0;
            if (c < 16) for (int i = 0; i < c; i++) has |= w[i] == EPD_PK_FIN;
            if (has) {
                if (!wm) { epd_pk_w_rows(e, r.y, r.y + r.h); wm = 1; }
                n += c == 16 ? resolve_line(k->D + q + x, w, k->T + q + x) : resolve_chunk(k->D + q + x, w, k->T + q + x, c);
            }
            x += c;
        }
    }
    return n;
}

epd_rect epd_stag_lane_arm(epd_engine *e, epd_rect r, const uint8_t *tgt, const uint8_t *mask)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    epd_rect c = clip(r);
    r = epd_stag_lane_pad(r);
    for (int y = r.y; y < r.y + r.h; y++) {
        size_t o = (size_t)y * EPD_W, q = (size_t)y * EPD_PK_S;
        for (int x = r.x; x < r.x + r.w; x++) {
            if (mask && !mask[o + x]) continue;
            int in = x >= c.x && x < c.x + c.w;             /* (the pad: its own target) */
            k->T[q + x] = (uint8_t)(((in ? tgt[o + x] : k->T[q + x]) & 31) | EPD_PK_ARM);
        }
    }
    return r;
}

epd_rect epd_stag_lane_evict(epd_engine *e, epd_rect r, const uint8_t *ack)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    r = epd_stag_lane_pad(r);
    /* (a word's 8 bytes at once: the pad keeps whole words; the
     * per-pixel form was most of a run end's ~15 ms evict) */
    const uint64_t lo = 0x1F1F1F1F1F1F1F1Full, ones = 0x0101010101010101ull;
    for (int y = r.y; y < r.y + r.h; y++) {
        uint8_t *t = k->T + (size_t)y * EPD_PK_S;
        const uint8_t *a = ack + (size_t)y * (EPD_W / 8);
        for (int x = r.x; x < r.x + r.w; x += 8) {
            uint64_t rq = (uint64_t)(EPD_PK_EVICT | ((a[x / 8] >> 1) & 1 ? 0 : EPD_PK_TOG)), v;   /* (the word's other tog) */
            memcpy(&v, t + x, 8);
            v = (v & lo) | rq * ones;
            memcpy(t + x, &v, 8);
        }
    }
    return r;
}

long epd_stag_lane_unacked(const epd_engine *e, const uint8_t *ack, epd_rect r)
{
    const epd_pk *k = e->pk;
    long n = 0;
    r = clip(r);
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x / 8; x < (r.x + r.w + 7) / 8; x++) {
            uint8_t t = k->T[(size_t)y * EPD_PK_S + (size_t)x * 8];
            n += ack[(size_t)y * (EPD_W / 8) + x] != (uint8_t)(1 | (t & EPD_PK_TOG ? 2 : 0));
        }
    return n;
}

void epd_stag_lane_takeover(epd_engine *e, epd_rect r, uint8_t *ld)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    r = clip(r);
    for (int y = r.y; y < r.y + r.h; y++) {
        size_t o = (size_t)y * EPD_W, q = (size_t)y * EPD_PK_S;
        uint8_t *t = k->T + q;
        const uint32_t *d = k->D + q;
        if (!ld) {
            for (int x = r.x; x < r.x + r.w; x++) t[x] &= 31;
            continue;
        }
        /* (branch-free, then ld's row cleared: the loop vectorizes) */
        uint8_t *l = ld + o;
        for (int x = r.x; x < r.x + r.w; x++) {
            uint8_t m = (uint8_t)-(l[x] != 0);
            t[x] = (uint8_t)(((uint8_t)d[x] & m) | (t[x] & (uint8_t)~m)) & 31;
        }
        memset(l + r.x, 0, (size_t)r.w);
    }
}

void epd_stag_lane_mirror(epd_stag *s, const epd_engine *e, epd_rect r)
{
    const epd_pk *k = e->pk;
    r = clip(r);
    for (int y = r.y; y < r.y + r.h; y++) {
        size_t o = (size_t)y * EPD_W, q = (size_t)y * EPD_PK_S;
        memcpy(s->tgt + o + r.x, k->T + q + r.x, (size_t)r.w);
        for (int x = r.x; x < r.x + r.w; x++)
            if (EPD_STAG_LV(s->hot[o + x]) == 3) s->cold[o + x] = k->D[q + x];
    }
}

/* ---- the line map L (epd-stagger.h) ---- */
int epd_lines_init(epd_lines *L)
{
    memset(L, 0, sizeof *L);
    L->l = calloc(EPD_LN_N, 1);
    return L->l ? 0 : -1;
}

void epd_lines_free(epd_lines *L)
{
    free(L->l);
    memset(L, 0, sizeof *L);
}

void epd_lines_reset(epd_lines *L)
{
    if (L->l) memset(L->l, 0, EPD_LN_N);
    memset(&L->c, 0, sizeof L->c);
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

/* a line's owed pixels n, from x0 to x1 (exclusive) in row y */
static inline void ln_owe_line(epd_ln_part *o, int x0, int x1, int y, unsigned n)
{
    if (!o->owed) { o->ob[0] = x0; o->ob[2] = x1; o->ob[1] = y; o->ob[3] = y + 1; }
    else {
        if (x0 < o->ob[0]) o->ob[0] = x0;
        if (x1 > o->ob[2]) o->ob[2] = x1;
        if (y < o->ob[1]) o->ob[1] = y;
        if (y + 1 > o->ob[3]) o->ob[3] = y + 1;
    }
    o->owed += n;
}

static inline void ln_rows(int *a, int *b, int y)
{
    if (y < *a) *a = y;
    if (y + 1 > *b) *b = y + 1;
}

/* the level the plane's byte asks for (the claim's levels_of: (g >> 4) << 1) */
static inline unsigned ln_lev(uint8_t g) { return (unsigned)(g & 0xF0) >> 3; }

/* The line's pixels 16 at once (the vector form; EPD_LN_SCALAR builds the scalar one the test compares
 * it with: the same bytes). */
#if !defined(EPD_LN_SCALAR) && (defined(__aarch64__) || defined(__SSE2__))
#define EPD_LN_VEC 1
typedef uint8_t ln_v __attribute__((vector_size(16)));
static inline ln_v ln_k(uint8_t c) { return (ln_v){ c, c, c, c, c, c, c, c, c, c, c, c, c, c, c, c }; }
/* 16 words of W equal to v: a byte mask */
static inline ln_v ln_weq(const uint16_t *w, uint16_t v)
{
#ifdef __aarch64__
    uint16x8_t k = vdupq_n_u16(v);
    return (ln_v)vcombine_u8(vmovn_u16(vceqq_u16(vld1q_u16(w), k)), vmovn_u16(vceqq_u16(vld1q_u16(w + 8), k)));
#else
    __m128i k = _mm_set1_epi16((short)v);
    return (ln_v)_mm_packs_epi16(_mm_cmpeq_epi16(_mm_loadu_si128((const __m128i *)w), k), _mm_cmpeq_epi16(_mm_loadu_si128((const __m128i *)(w + 8)), k));
#endif
}
/* the low 5 bits of 16 words of D, as bytes */
static inline ln_v ln_d5(const uint32_t *d)
{
#ifdef __aarch64__
    uint32x4_t m = vdupq_n_u32(31);
    uint16x8_t a = vcombine_u16(vmovn_u32(vandq_u32(vld1q_u32(d), m)), vmovn_u32(vandq_u32(vld1q_u32(d + 4), m)));
    uint16x8_t b = vcombine_u16(vmovn_u32(vandq_u32(vld1q_u32(d + 8), m)), vmovn_u32(vandq_u32(vld1q_u32(d + 12), m)));
    return (ln_v)vcombine_u8(vmovn_u16(a), vmovn_u16(b));
#else
    __m128i m = _mm_set1_epi32(31);
    __m128i a = _mm_packs_epi32(_mm_and_si128(_mm_loadu_si128((const __m128i *)d), m), _mm_and_si128(_mm_loadu_si128((const __m128i *)(d + 4)), m));
    __m128i b = _mm_packs_epi32(_mm_and_si128(_mm_loadu_si128((const __m128i *)(d + 8)), m), _mm_and_si128(_mm_loadu_si128((const __m128i *)(d + 12)), m));
    return (ln_v)_mm_packus_epi16(a, b);
#endif
}
/* any lane of a mask (0 / 0xFF per byte) set */
static inline unsigned ln_any(ln_v m)
{
#ifdef __aarch64__
    return vmaxvq_u8((uint8x16_t)m) != 0;
#else
    return _mm_movemask_epi8((__m128i)m) != 0;
#endif
}
/* the lanes of a mask: how many are set, the first and the last (n 0: lo and hi untouched) */
static inline unsigned ln_scan(ln_v m, unsigned *lo, unsigned *hi)
{
#ifdef __aarch64__
    uint64_t mk = vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8((uint8x16_t)m), 4)), 0);   /* (a nibble a lane) */
    if (!mk) return 0;
    *lo = (unsigned)__builtin_ctzll(mk) >> 2;
    *hi = 15u - ((unsigned)__builtin_clzll(mk) >> 2);
    return (unsigned)__builtin_popcountll(mk) >> 2;
#else
    unsigned mk = (unsigned)_mm_movemask_epi8((__m128i)m);
    if (!mk) return 0;
    *lo = (unsigned)__builtin_ctz(mk);
    *hi = 31u - (unsigned)__builtin_clz(mk);
    __m128i sad = _mm_sad_epu8(_mm_and_si128((__m128i)m, _mm_set1_epi8(1)), _mm_setzero_si128());     /* (no popcnt in the baseline: a libcall) */
    return (unsigned)(_mm_cvtsi128_si32(sad) + _mm_extract_epi16(sad, 4));
#endif
}
#endif

/* An ARMED line's target write: where the plane's level differs from the target's, a black or white one
 * is written (ARM set), a grey one is owed. Returns whether a target was written; *n the owed pixels,
 * *lo and *hi the first and last of them (n > 0). */
#ifdef EPD_LN_VEC
static inline unsigned ln_armed_line(uint8_t *t, const uint8_t *gp, unsigned *lo, unsigned *hi, unsigned *n)
{
    ln_v g, o;
    memcpy(&g, gp, 16);
    memcpy(&o, t, 16);
    ln_v gl = (g >> 3) & ln_k(0x1E);                    /* (the claim's levels_of: (g >> 4) << 1) */
    ln_v diff = (ln_v)(gl != (o & ln_k(0x1F)));
    ln_v bw = (ln_v)(gl == ln_k(0)) | (ln_v)(gl == ln_k(30));
    ln_v wr = diff & bw;
    unsigned ch = ln_any(wr);
    if (ch) {
        ln_v nt = (o & ~wr) | ((gl | ln_k(EPD_PK_ARM)) & wr);
        memcpy(t, &nt, 16);
    }
    *n = ln_scan(diff & ~bw, lo, hi);
    return ch;
}
#else
static inline unsigned ln_armed_line(uint8_t *t, const uint8_t *gp, unsigned *lo, unsigned *hi, unsigned *n)
{
    unsigned ch = 0, c = 0;
    for (int i = 0; i < EPD_LN_PX; i++) {
        unsigned gl = ln_lev(gp[i]), old = t[i] & 31u;
        if (gl == old) continue;
        if (gl == 0 || gl == 30) { t[i] = (uint8_t)(gl | EPD_PK_ARM); ch = 1; }
        else { if (!c) *lo = (unsigned)i; *hi = (unsigned)i; c++; }
    }
    *n = c;
    return ch;
}
#endif

/* A PARKED line's look before it arms: PS_EV (a word in an evict's box), PS_BUSY (a LUT update runs
 * here), PS_FIN (a FIN word), PS_FIT (a black or white pixel's level differs: it arms); *n, *lo, *hi
 * the owed greys; nt the 16 target bytes it would take (I9: a grey of the plane never a target; the
 * pixel's own level, its rail on the lane, the takeover's WANT gives the grey back). With PS_EV or
 * PS_BUSY the rest is not set. */
enum { PS_EV = 1, PS_BUSY = 2, PS_FIN = 4, PS_FIT = 8 };
#ifdef EPD_LN_VEC
static inline unsigned ln_parked_scan(const uint8_t *t, const uint16_t *w, const uint32_t *d, const uint8_t *gp, uint8_t *nt, unsigned *lo, unsigned *hi, unsigned *n)
{
    ln_v tv, g;
    memcpy(&tv, t, 16);
    ln_v fin = ln_weq(w, EPD_PK_FIN), idle = ln_weq(w, EPD_PK_IDLE);
    ln_v bz = ~(fin | idle), evb = tv & ln_k(EPD_PK_EVICT);
    if (ln_any(bz | evb)) return ln_any(evb) ? PS_EV : PS_BUSY;       /* (the evict first) */
    memcpy(&g, gp, 16);
    ln_v dl = ln_d5(d);
    ln_v lv = (tv & ln_k(31) & fin) | (dl & ~fin);       /* (epd_pk_lev) */
    ln_v gl = (g >> 3) & ln_k(0x1E);
    ln_v diff = (ln_v)(gl != lv);
    ln_v bw = (ln_v)(gl == ln_k(0)) | (ln_v)(gl == ln_k(30));
    ln_v ntv = ((gl & bw) | (lv & ~bw)) | ln_k(EPD_PK_ARM);
    memcpy(nt, &ntv, 16);
    *n = ln_scan(diff & ~bw, lo, hi);
    return (ln_any(fin) ? PS_FIN : 0) | (ln_any(diff & bw) ? PS_FIT : 0);
}
#else
static inline unsigned ln_parked_scan(const uint8_t *t, const uint16_t *w, const uint32_t *d, const uint8_t *gp, uint8_t *nt, unsigned *lo, unsigned *hi, unsigned *n)
{
    int busy = 0, fin = 0, fit = 0, ev = 0;
    for (int i = 0; i < EPD_LN_PX; i++) {
        busy |= w[i] != EPD_PK_IDLE && w[i] != EPD_PK_FIN;
        fin |= w[i] == EPD_PK_FIN;
        ev |= t[i] & EPD_PK_EVICT;
    }
    if (ev) return PS_EV;
    if (busy) return PS_BUSY;
    unsigned c = 0;
    for (int i = 0; i < EPD_LN_PX; i++) {
        unsigned gl = ln_lev(gp[i]), lv = (unsigned)epd_pk_lev(d[i], w[i], t[i]);
        int bw = gl == 0 || gl == 30;
        nt[i] = (uint8_t)((bw ? gl : lv) | EPD_PK_ARM);
        fit |= bw && gl != lv;
        if (!bw && gl != lv) { if (!c) *lo = (unsigned)i; *hi = (unsigned)i; c++; }
    }
    *n = c;
    return (fin ? PS_FIN : 0) | (fit ? PS_FIT : 0);
}
#endif

/* An ARMED line's target placement, shared by the window's phase and the early one: the target write, the
 * owed greys, the line's byte (WANT off, the age off too when a target changed; the band's WANT count is merged
 * once a row by the caller, not by a put a line: an ARMED line stays ARMED). */
static inline void ln_place_armed(epd_pk *k, epd_ln_part *o, uint8_t *lr, int lx, unsigned b, size_t q, const uint8_t *gr, int y, int chk,
                                  int *rwant, int *rch, long *rtgt)
{
    int x0 = lx * EPD_LN_PX;
    uint8_t *t = k->T + q + x0;
    unsigned lo, hi, n, ch = ln_armed_line(t, gr + x0, &lo, &hi, &n);
    if (n) ln_owe_line(o, x0 + (int)lo, x0 + (int)hi + 1, y, n);
    if (chk) {
        const uint16_t *w = k->W + q + x0;
        for (int i = 0; i < EPD_LN_PX; i++) o->finarmed += w[i] == EPD_PK_FIN;
    }
    lr[lx] = (uint8_t)(ch ? (b & ~(EPD_LN_WANT | 0xF8u)) : (b & ~EPD_LN_WANT));
    *rwant += (b & EPD_LN_WANT) != 0;
    *rch |= ch;
    *rtgt += ch;
}

void epd_line_place(epd_engine *e, epd_lines *L, const uint8_t *g, int gs, epd_rect pr, int y0, int y1, int mark, int wopen, unsigned dbands, int chk,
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
        int rwant = 0, rch = 0;                 /* (ARMED lines of this row: WANT cleared, a target written) */
        long rtgt = 0;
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
                ln_place_armed(k, o, lr, lx, b, q, gr, y, chk, &rwant, &rch, &rtgt);
                continue;
            }
            /* PARKED: place */
            uint16_t *w = k->W + q + x0;
            uint32_t *d = k->D + q + x0;
            uint8_t nt[EPD_LN_PX];
            unsigned lo, hi, n = 0, ps = ln_parked_scan(t, w, d, gp, nt, &lo, &hi, &n);
            if (ps & PS_EV) {                   /* (in an evict's box, its words not acked yet: an arm would clear the request, the word never acks; placed after the takeover) */
                epd_ln_put(&o->d, y, lr + lx, b | EPD_LN_WANT);
                o->waiting++;
                continue;
            }
            if (ps & PS_BUSY) {                 /* (a LUT update runs here: it finishes first, I5) */
                epd_ln_put(&o->d, y, lr + lx, b | EPD_LN_WANT);
                o->busy++;
                continue;
            }
            if (n) ln_owe_line(o, x0 + (int)lo, x0 + (int)hi + 1, y, n);   /* (a grey that differs: owed, whether the line arms or not) */
            if (!(ps & PS_FIT)) {               /* (no black/white pixel differs: not armed, done; its greys owed) */
                if (b & EPD_LN_WANT) epd_ln_put(&o->d, y, lr + lx, b & ~EPD_LN_WANT);
                continue;
            }
            if (ps & PS_FIN) {
                if (!wopen) { epd_pk_w_rows(e, y, y + 1); wopen = -1; }
                else if (wopen < 0) epd_pk_w_rows(e, y, y + 1);
                resolve_line(d, w, t);
                o->wrote_w = 1;
            }
            memcpy(t, nt, EPD_LN_PX);
            epd_ln_put(&o->d, y, lr + lx, EPD_LN_ARMED);           /* (WANT cleared, age 0) */
            ln_rows(&o->dy0, &o->dy1, y);
            ln_rows(&o->ty0, &o->ty1, y);
            o->armed++;
        }
        o->d.want[y / EPD_LN_BAND] -= rwant;
        if (rch) ln_rows(&o->ty0, &o->ty1, y);
        o->targeted += rtgt;
    }
}

epd_rect epd_line_mark(epd_lines *L, epd_rect r)
{
    r = epd_stag_lane_pad(r);
    int l0, l1;
    if (!ln_cols(r, &l0, &l1)) return r;
    for (int y = r.y; y < r.y + r.h; y++) {
        uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        for (int lx = l0; lx < l1; lx++)
            if (!(lr[lx] & EPD_LN_WANT)) epd_ln_put(&L->c, y, lr + lx, lr[lx] | EPD_LN_WANT);
    }
    return r;
}

long epd_line_find(const epd_lines *L, epd_rect pr, unsigned age, epd_rect *box)
{
    int l0, l1, x0 = EPD_LN_W, x1 = 0, y0 = EPD_H, y1 = 0;
    long n = 0;
    *box = (epd_rect){ 0, 0, 0, 0 };
    if (!ln_cols(pr, &l0, &l1)) return 0;
    pr = clip(pr);
    for (int y = pr.y; y < pr.y + pr.h; y++) {
        if (!L->c.armed[y / EPD_LN_BAND]) { y |= EPD_LN_BAND - 1; continue; }
        const uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        for (int lx = l0; lx < l1; lx++) {
            if ((lr[lx] & EPD_LN_STATE) != EPD_LN_ARMED || EPD_LN_AGE(lr[lx]) < age) continue;
            n++;
            if (lx < x0) x0 = lx;
            if (lx + 1 > x1) x1 = lx + 1;
            ln_rows(&y0, &y1, y);
        }
    }
    if (n) *box = (epd_rect){ x0 * EPD_LN_PX, y0, (x1 - x0) * EPD_LN_PX, y1 - y0 };
    return n;
}

long epd_line_evict(epd_engine *e, epd_lines *L, epd_rect pr, unsigned age, long max, const uint8_t *ack, epd_ln_count *c)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    int l0, l1;
    long n = 0;
    if (!ln_cols(pr, &l0, &l1)) return 0;
    pr = clip(pr);
    for (int y = pr.y; y < pr.y + pr.h; y++) {
        uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        uint8_t *t = k->T + (size_t)y * EPD_PK_S;
        const uint8_t *a = ack + (size_t)y * (EPD_W / 8);
        for (int lx = l0; lx < l1; lx++) {
            unsigned b = lr[lx];
            if ((b & EPD_LN_STATE) != EPD_LN_ARMED || EPD_LN_AGE(b) < age) continue;
            if (n == max) return n;
            for (int w = 2 * lx; w < 2 * lx + 2; w++) {         /* (the line's two words: each its own tog) */
                uint8_t rq = (uint8_t)(EPD_PK_EVICT | ((a[w] >> 1) & 1 ? 0 : EPD_PK_TOG));
                for (int i = 0; i < 8; i++) t[w * 8 + i] = (uint8_t)((t[w * 8 + i] & 31) | rq);
            }
            epd_ln_put(c, y, lr + lx, (b & ~EPD_LN_STATE) | EPD_LN_EVICTING);
            n++;
        }
    }
    return n;
}

long epd_line_take(epd_engine *e, epd_lines *L, epd_rect pr, const uint8_t *ack, epd_ln_count *c, long *left, long *nw)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    int l0, l1;
    long n = 0;
    *left = *nw = 0;
    if (!ln_cols(pr, &l0, &l1)) return 0;
    pr = clip(pr);
    for (int y = pr.y; y < pr.y + pr.h; y++) {
        uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        size_t q = (size_t)y * EPD_PK_S;
        const uint8_t *a = ack ? ack + (size_t)y * (EPD_W / 8) : NULL;
        for (int lx = l0; lx < l1; lx++) {
            unsigned b = lr[lx];
            if ((b & EPD_LN_STATE) != EPD_LN_EVICTING) continue;
            uint8_t *t = k->T + q + lx * EPD_LN_PX;
            if (a && (a[2 * lx] != (uint8_t)(1 | (t[0] & EPD_PK_TOG ? 2 : 0)) || a[2 * lx + 1] != (uint8_t)(1 | (t[8] & EPD_PK_TOG ? 2 : 0)))) {
                (*left)++;
                continue;
            }
            const uint32_t *d = k->D + q + lx * EPD_LN_PX;
            unsigned un = 0;
            for (int i = 0; i < EPD_LN_PX; i++) {
                unsigned dl = d[i] & 31u;
                un |= (t[i] & 31u) ^ dl;
                t[i] = (uint8_t)dl;
            }
            *nw += un && !(b & EPD_LN_WANT);
            epd_ln_put(c, y, lr + lx, (b & ~EPD_LN_STATE) | (un ? EPD_LN_WANT : 0) | EPD_LN_PARKED);   /* (the age kept: quiet counts from the last change) */
            n++;
        }
    }
    return n;
}

void epd_line_touch(epd_lines *L, epd_rect r)
{
    r = epd_stag_lane_pad(r);
    int l0, l1;
    if (!ln_cols(r, &l0, &l1)) return;
    for (int y = r.y; y < r.y + r.h; y++) {
        uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        for (int lx = l0; lx < l1; lx++) lr[lx] &= (uint8_t)~0xF8u;     /* (the age only: no counter changes) */
    }
}

long epd_line_lost(epd_engine *e, epd_lines *L)
{
    EPD_WIN(e->pk);     /* (T, D: in the window only, I8) */
    epd_pk *k = e->pk;
    long n = 0;
    for (int bd = 0; bd < EPD_LN_NB; bd++) {
        if (!L->c.armed[bd] && !L->c.evicting[bd]) continue;
        int ye = (bd + 1) * EPD_LN_BAND < EPD_H ? (bd + 1) * EPD_LN_BAND : EPD_H;
        for (int y = bd * EPD_LN_BAND; y < ye; y++) {
            uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
            for (int lx = 0; lx < EPD_LN_W; lx++) {
                unsigned st = lr[lx] & EPD_LN_STATE;
                if (st != EPD_LN_ARMED && st != EPD_LN_EVICTING) continue;
                n++;
                for (int i = 0; i < EPD_LN_PX; i++) {
                    size_t px = (size_t)y * EPD_W + (size_t)lx * EPD_LN_PX + (size_t)i;
                    int tg = k->T[epd_pk_at(px)] & 31;
                    epd_px_put(e, px, EPD_F_LEVEL | EPD_F_TARGET | EPD_F_STALE, tg, tg, 0, 0, 0, 1);
                }
                epd_ln_put(&L->c, y, lr + lx, (uint8_t)((lr[lx] & ~EPD_LN_STATE) | EPD_LN_PARKED));  /* (WANT and the age kept) */
            }
        }
    }
    for (size_t q = 0; q < (size_t)EPD_PK_S * EPD_H; q++) k->T[q] &= 31;
    return n;
}

int epd_line_want_boxes(const epd_lines *L, epd_rect *out)
{
    int n = 0;
    for (int bd = 0; bd < EPD_LN_NB; bd++) {
        if (!L->c.want[bd]) continue;
        int ye = (bd + 1) * EPD_LN_BAND < EPD_H ? (bd + 1) * EPD_LN_BAND : EPD_H, x0 = EPD_LN_W, x1 = 0, ya = EPD_H, yb = 0;
        for (int y = bd * EPD_LN_BAND; y < ye; y++) {
            const uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
            for (int lx = 0; lx < EPD_LN_W; lx++) {
                if (!(lr[lx] & EPD_LN_WANT)) continue;
                if (lx < x0) x0 = lx;
                if (lx + 1 > x1) x1 = lx + 1;
                ln_rows(&ya, &yb, y);
            }
        }
        if (x1 > x0) out[n++] = (epd_rect){ x0 * EPD_LN_PX, ya, (x1 - x0) * EPD_LN_PX, yb - ya };
    }
    return n;
}

void epd_line_want_clear(epd_lines *L, epd_rect r)
{
    int l0 = r.x / EPD_LN_PX, l1 = (r.x + r.w + EPD_LN_PX - 1) / EPD_LN_PX;
    if (l0 < 0) l0 = 0;
    if (l1 > EPD_LN_W) l1 = EPD_LN_W;
    for (int y = r.y < 0 ? 0 : r.y; y < r.y + r.h && y < EPD_H; y++) {
        uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        for (int lx = l0; lx < l1; lx++)
            if (lr[lx] & EPD_LN_WANT) epd_ln_put(&L->c, y, lr + lx, lr[lx] & ~EPD_LN_WANT);
    }
}

void epd_lines_tick(epd_lines *L)
{
    for (size_t i = 0; i < EPD_LN_N; i++)
        if (EPD_LN_AGE(L->l[i]) < EPD_LN_AGEMAX) L->l[i] = (uint8_t)(L->l[i] + 8u);
}

void epd_lines_rest(epd_lines *L)
{
    for (size_t i = 0; i < EPD_LN_N; i++) L->l[i] |= (uint8_t)(EPD_LN_AGEMAX << 3);   /* (the age only: no counter changes) */
}

unsigned epd_line_bits(const epd_lines *L, epd_rect pr, unsigned age, unsigned stop)
{
    int l0, l1;
    unsigned r = 0;
    pr = clip(pr);
    if (!ln_cols(pr, &l0, &l1)) return 0;
    for (int y = pr.y; y < pr.y + pr.h; y++) {
        const uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        for (int lx = l0; lx < l1; lx++) {
            unsigned b = lr[lx];
            r |= (b & 7u) | (EPD_LN_AGE(b) < age ? EPD_LN_YOUNG : 0);
        }
        if (r & stop) break;
    }
    return r;
}

unsigned epd_line_cut(const epd_lines *L, epd_rect r, unsigned age, unsigned bad, epd_rect *c)
{
    *c = r = clip(r);
    if (r.w <= 0 || r.h <= 0) return 0;
    int l0 = r.x / EPD_LN_PX, l1 = (r.x + r.w + EPD_LN_PX - 1) / EPD_LN_PX, n = l1 - l0;
    int k = n > 2 * EPD_LN_CUT / EPD_LN_PX ? EPD_LN_CUT / EPD_LN_PX : (n - 1) / 2, m = r.h > 2 * EPD_LN_CUT ? EPD_LN_CUT : (r.h - 1) / 2;
    epd_rect in = { (l0 + k) * EPD_LN_PX, r.y + m, (n - 2 * k) * EPD_LN_PX, r.h - 2 * m };
    unsigned b = epd_line_bits(L, in, age, bad);
    if (b & bad) return b & bad;
    /* the rows above and below the core, over its columns; then the columns beside it, over the rows left */
    int y0 = in.y, y1 = in.y + in.h, x0 = in.x, x1 = in.x + in.w;
#define OK(X, Y, W, H) !(epd_line_bits(L, (epd_rect){ X, Y, W, H }, age, bad) & bad)
    while (y0 > r.y && OK(in.x, y0 - 1, in.w, 1)) y0--;
    while (y1 < r.y + r.h && OK(in.x, y1, in.w, 1)) y1++;
    while (x0 > l0 * EPD_LN_PX && OK(x0 - EPD_LN_PX, y0, EPD_LN_PX, y1 - y0)) x0 -= EPD_LN_PX;
    while (x1 < l1 * EPD_LN_PX && OK(x1, y0, EPD_LN_PX, y1 - y0)) x1 += EPD_LN_PX;
#undef OK
    if (x0 < r.x) x0 = r.x;
    if (x1 > r.x + r.w) x1 = r.x + r.w;
    *c = (epd_rect){ x0, y0, x1 - x0, y1 - y0 };
    return 0;
}

void epd_line_counts(const epd_lines *L, epd_rect pr, int want, long n[4])
{
    int l0, l1;
    n[0] = n[1] = n[2] = n[3] = 0;
    pr = clip(pr);
    if (!ln_cols(pr, &l0, &l1)) return;
    for (int y = pr.y; y < pr.y + pr.h; y++) {
        const uint8_t *lr = L->l + (size_t)y * EPD_LN_W;
        for (int lx = l0; lx < l1; lx++)
            if (!want || (lr[lx] & EPD_LN_WANT)) n[lr[lx] & EPD_LN_STATE]++;
    }
}

long epd_line_bound(const epd_lines *L, epd_rect pr, int want)
{
    int l0, l1;
    pr = clip(pr);
    if (!ln_cols(pr, &l0, &l1)) return 0;
    long all = (long)(l1 - l0) * pr.h, w = 0;
    if (!want) return all;
    for (int b = pr.y / EPD_LN_BAND; b <= (pr.y + pr.h - 1) / EPD_LN_BAND; b++) w += L->c.want[b];
    return w < all ? w : all;
}

unsigned epd_ln_evict_bands(const epd_lines *L)
{
    unsigned m = 0;
    for (int b = 0; b < EPD_LN_NB; b++) m |= (unsigned)(L->c.evicting[b] > 0) << b;
    return m;
}

unsigned epd_ln_want_bands(const epd_lines *L)
{
    unsigned m = 0;
    for (int b = 0; b < EPD_LN_NB; b++) m |= (unsigned)(L->c.want[b] > 0) << b;
    return m;
}

/* the early target phase (lane_early): epd_line_place's ARMED branch alone (the same ln_place_armed, one
 * implementation), over the lines with WANT. T and L only: no D, no W, no PARKED line (a fresh arm belongs to
 * the window), no EVICTING one (it keeps its WANT, placed after its takeover). */
void epd_line_place_early(epd_engine *e, epd_lines *L, const uint8_t *g, int gs, epd_rect pr, int y0, int y1, int chk, epd_ln_part *o)
{
    EPD_WIN_T(e->pk);   /* (T: in the window, or while a frame in flight reads no T) */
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
        int rwant = 0, rch = 0;
        long rtgt = 0;
        for (int lx = l0; lx < l1; lx++) {
            unsigned b = lr[lx];
            if ((b & EPD_LN_STATE) != EPD_LN_ARMED || !(b & EPD_LN_WANT)) continue;
            ln_place_armed(k, o, lr, lx, b, q, gr, y, chk, &rwant, &rch, &rtgt);
        }
        o->d.want[y / EPD_LN_BAND] -= rwant;
        if (rch) ln_rows(&o->ty0, &o->ty1, y);
        o->targeted += rtgt;
    }
}

long epd_stag_active(const epd_stag *s)
{
    long n = 0;
    unsigned f6 = s->f & 63;
    for (size_t i = 0; i < NPX; i++) {
        unsigned h = s->hot[i];
        n += (h & 3) && ((f6 - (h >> 6)) & 63) <= ((h >> 2) & 15);
    }
    return n;
}
