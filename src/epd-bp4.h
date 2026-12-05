/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-bp4.h — stagger_ctl 4 (:
 * the two-tier ctl 3 on bit planes (variant m<M>is of test/epd-tier.h:
 * payback in the maintenance visit, the hammer floor at the arrival, the K
 * idle as a shared mask, op exact in 4 bits, dc saturating at +-127), the
 * representation of the GPU-owned lanes (the stagger's only state). This is
 * the CPU twin: the reference the GPU pass (epd-gpu.c, ctl 4) is gated and
 * checked against, and the CPU fallback. G 2 only (fm = f & 1).
 *
 * Layout: plane word k of row y = pixels 32 k .. 32 k + 31, pixel 32 k + j at
 * bit 31 - j (MSB first, as the wire word: pixel i of a wire word at shift
 * 14 - 2 i); BP_NK = 59 words a row, the last one holds 16 pixels (its low
 * half is never in a group: inert). Wire word 4 k + q = byte 3 - q of a plane
 * word, spread to 2 bits a pixel.
 *
 * Per frame (every word): LW, P, TB; OP[4] = q, the frames left to the
 * level's rail (op = LW ? R - q : q; a step counts it down), OW[2] (the owed
 * count), AC[5] (the accumulator, signed), PD (an arrival waits for its
 * payback), RV (it was a reversal), H8 (its hammer floor was set at the
 * arrival), ST (stale, the cold word's bit 11). The visit (the rows y % M ==
 * cycle % M, on the cycle's first frame): DC[8], signed. No greys (the level
 * is a rail).
 *
 * Lanes (bp4_lane_rows): PARK (the lane is the CPU's: its D is the truth), and
 * the requests of T's bits 5-7 as planes ARM, EV (evict), TOG (packed from T
 * by bp4_lane_pack where T changed). On a word's group frame (M0): a parked
 * lane with ARM and no EV takes its D (level >= 16 white, an odd payrule level
 * its rail; q from op clamped to 0..R; dc clamped to +-127; ST from stale; the
 * rest 0) and decides in the same frame; a loaded lane with EV parks (its step
 * is done at its next group frame at G 2: no wait) and writes its final D
 * (the accumulator folded, level LW ? 30 : 0, op, stale, k 0, dc); a byte
 * (8 lanes) that M0 hits, all 8 parked and an EV among them, acks 1 | TOG << 1
 * (TOG: its first EV pixel's) — epd-stagger.c rows_lanes' protocol, unchanged. */
#ifndef EPD_BP4_H
#define EPD_BP4_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "epd-engine.h"
#include "epd-stagger.h"
#include "epd-bluenoise.h"

#define BP_NK ((EPD_W + 31) / 32)               /* plane words a row (59) */
#define BP_NW (BP_NK * EPD_H)
#define BP_GW (EPD_W / 8)                       /* wire words a row (234) */
_Static_assert(EPD_W % 16 == 0 && EPD_W % 32 == 16, "the last plane word holds 16 pixels");

/* the parameters ctl 4 takes (else ctl 3 runs): G 2 n 1, payrule, pcap <= 3,
 * R 1..15, no dither, and a layout whose groups repeat every 64 rows
 * (stripes, cells W x 1, the blue noise) */
static inline int bp4_par_ok(const epd_stag_par *p)
{
    if (p->G != 2 || p->n != 1 || !p->payrule || p->dither || p->R < 1 || p->R > 15 || p->pcap < 0 || p->pcap > 3) return 0;
    if (p->stripe <= 0) return 1;
    if (p->cellw) return p->cellh == 1;
    return !p->blocks;
}
static inline int bp4_vm(const epd_stag_par *p) { return p->vm > 0 ? p->vm : 4; }

/* the group masks: gm[(g * 64 + (y & 63)) * BP_NK + k] (G * 64 rows); hm: the
 * opportunistic hammer's phase masks (hammer_idle = hn > 0 cycles; hm[(ph * 64 +
 * (y & 63)) * BP_NK + k]: the pixels whose blue-noise rank % hn == ph), NULL when off */
typedef struct { int G; uint32_t *gm; int hn; uint32_t *hm; } bp_masks;

static inline int bp_hn(const epd_stag_par *p) { return p->hidle < 0 ? 0 : p->hidle > EPD_STAG_HIDLE_MAX ? EPD_STAG_HIDLE_MAX : p->hidle; }
/* what the masks depend on (a change = rebuild): the layout, and hammer_idle */
static inline long long bp_masks_key(const epd_stag_par *p)
{
    return (long long)(p->stripe << 8 ^ p->cellw << 4 ^ p->cellh << 20 ^ p->cellord << 28 ^ p->blocks << 2) | (long long)bp_hn(p) << 32;
}

static inline int bp_masks_make(bp_masks *m, const epd_stag_par *p)
{
    m->G = p->G;
    m->hn = bp_hn(p);
    m->hm = NULL;
    m->gm = calloc((size_t)p->G * 64 * BP_NK, 4);
    if (!m->gm) return -1;
    if (m->hn && !(m->hm = calloc((size_t)m->hn * 64 * BP_NK, 4))) { free(m->gm); m->gm = NULL; return -1; }
    for (int r = 0; r < 64; r++)
        for (int x = 0; x < EPD_W; x++) {
            int g = epd_stag_grank(p, x, r, epd_bn_rank[r & 63][x & 63]) * p->G >> 12;
            m->gm[((size_t)g * 64 + r) * BP_NK + x / 32] |= 1u << (31 - x % 32);
            if (m->hm) m->hm[((size_t)(epd_bn_rank[r & 63][x & 63] % m->hn) * 64 + r) * BP_NK + x / 32] |= 1u << (31 - x % 32);
        }
    return 0;
}
static inline void bp_masks_free(bp_masks *m) { free(m->gm); free(m->hm); m->gm = NULL; m->hm = NULL; m->hn = 0; }
/* cycle c's pulse phase: the pixels with (rank + c) % hn == 0 are those with rank % hn == (hn - c % hn) % hn; its first row in hm (-1: off) */
static inline int bp_hrow(const bp_masks *m, uint32_t c) { return m->hm ? (int)(((uint32_t)m->hn - c % (uint32_t)m->hn) % (uint32_t)m->hn) * 64 : -1; }

/* 8 bits to 16 (bit m to bit 2 m), two bytes at once (bits 0-7 and 16-23) */
static inline uint32_t bp_spread2(uint32_t v)
{
    v = (v | v << 4) & 0x0F0F0F0Fu;
    v = (v | v << 2) & 0x33333333u;
    return (v | v << 1) & 0x55555555u;
}
/* plane word pair -> wire words 4 k .. 4 k + 3 (q: byte 3 - q) */
static inline uint32_t bp_wire(uint32_t wh, uint32_t bk, int q)
{
    unsigned sh = 24 - 8 * (unsigned)q;
    uint32_t s = bp_spread2(((wh >> sh) & 255u) | ((bk >> sh) & 255u) << 16);
    return (s & 0xFFFFu) << 1 | s >> 16;
}

typedef struct {
    uint32_t *lw, *p, *tb, *pd, *rv, *h8;
    uint32_t *op[4], *ow[2], *ac[5], *dc[8];
    uint32_t *st, *park, *arm, *ev, *tog;       /* (ST and the lanes': not in bp4_planes) */
    uint32_t *dm;                               /* DM: driven in this run (any decided frame; the opportunistic hammer's pixels) */
    uint32_t *kc[3];                            /* (kidle: the full cycles since the last idle, ctl 3's K / 2) */
    uint32_t *dch[8];                           /* DC bits 8..15 (dc_wide; unused, 0, in the 8-bit record) */
    uint32_t *sat[3];                           /* SAT: opportunistic pulses since the last arrival (hammer_sat) */
    uint32_t *pw[2], *pwd;                      /* PW: payback frames owed (own counter, dc_pay_sep / dc_pay_rest); PWD: the rail (white = 1) they were assigned for */
    int kidle;                                  /* 1: ctl 3's per-pixel K idle (kc); 0: the shared idle mask (the plain gates) */
} bp4_state;
#define BP4_NPL 25                              /* the controller's planes (bp4_planes) */
#define BP4_NALL 48
static inline void bp4_planes(const bp4_state *s, uint32_t **pl)
{
    uint32_t *all[BP4_NPL] = { s->lw, s->p, s->tb, s->pd, s->rv, s->h8, s->op[0], s->op[1], s->op[2], s->op[3], s->ow[0], s->ow[1],
                               s->ac[0], s->ac[1], s->ac[2], s->ac[3], s->ac[4], s->dc[0], s->dc[1], s->dc[2], s->dc[3], s->dc[4], s->dc[5], s->dc[6], s->dc[7] };
    memcpy(pl, all, sizeof all);
}
static inline uint32_t **bp4_slot(bp4_state *s, int i)
{
    uint32_t **all[BP4_NALL] = { &s->lw, &s->p, &s->tb, &s->pd, &s->rv, &s->h8, &s->op[0], &s->op[1], &s->op[2], &s->op[3], &s->ow[0], &s->ow[1],
                                 &s->ac[0], &s->ac[1], &s->ac[2], &s->ac[3], &s->ac[4], &s->dc[0], &s->dc[1], &s->dc[2], &s->dc[3], &s->dc[4], &s->dc[5], &s->dc[6], &s->dc[7],
                                 &s->st, &s->park, &s->arm, &s->ev, &s->tog, &s->kc[0], &s->kc[1], &s->kc[2], &s->dm,
                                 &s->dch[0], &s->dch[1], &s->dch[2], &s->dch[3], &s->dch[4], &s->dch[5], &s->dch[6], &s->dch[7],
                                 &s->sat[0], &s->sat[1], &s->sat[2], &s->pw[0], &s->pw[1], &s->pwd };
    return all[i];
}
static inline int bp4_alloc(bp4_state *s)
{
    memset(s, 0, sizeof *s);
    for (int i = 0; i < BP4_NALL; i++) if (!(*bp4_slot(s, i) = calloc(BP_NW, 4))) return -1;
    return 0;
}
static inline void bp4_free(bp4_state *s)
{
    for (int i = 0; i < BP4_NALL; i++) free(*bp4_slot(s, i));
    memset(s, 0, sizeof *s);
}

/* ---- n-bit bit-sliced arithmetic, two's complement (n <= 10) ---- */
typedef struct { uint32_t v[10]; } bp4_v;
static inline bp4_v bp4_c(int c, int n) { bp4_v r; for (int i = 0; i < n; i++) r.v[i] = (c >> i) & 1 ? ~0u : 0; return r; }
static inline bp4_v bp4_ld(uint32_t *const *pl, int np, size_t o, int n, int sgn)   /* (np planes, extended to n) */
{
    bp4_v r;
    for (int i = 0; i < n; i++) r.v[i] = i < np ? pl[i][o] : sgn ? r.v[np - 1] : 0;
    return r;
}
static inline bp4_v bp4_add(bp4_v a, bp4_v b, int n)
{
    bp4_v r; uint32_t c = 0;
    for (int i = 0; i < n; i++) { uint32_t x = a.v[i] ^ b.v[i]; r.v[i] = x ^ c; c = (a.v[i] & b.v[i]) | (x & c); }
    return r;
}
static inline bp4_v bp4_sub(bp4_v a, bp4_v b, int n)
{
    bp4_v r; uint32_t c = ~0u;
    for (int i = 0; i < n; i++) { uint32_t nb = ~b.v[i], x = a.v[i] ^ nb; r.v[i] = x ^ c; c = (a.v[i] & nb) | (x & c); }
    return r;
}
static inline bp4_v bp4_sel(uint32_t m, bp4_v a, bp4_v b, int n) { bp4_v r; for (int i = 0; i < n; i++) r.v[i] = (a.v[i] & m) | (b.v[i] & ~m); return r; }
static inline uint32_t bp4_nz(bp4_v a, int n) { uint32_t r = 0; for (int i = 0; i < n; i++) r |= a.v[i]; return r; }
static inline uint32_t bp4_neg(bp4_v a, int n) { return a.v[n - 1]; }
static inline uint32_t bp4_lt(bp4_v a, bp4_v b, int n) { return bp4_neg(bp4_sub(a, b, n), n); }   /* (signed; no overflow at the widths used) */
static inline uint32_t bp4_eqc(const bp4_v *a, int c, int n) { uint32_t e = ~0u; for (int i = 0; i < n; i++) e &= (c >> i) & 1 ? a->v[i] : ~a->v[i]; return e; }

/* knobs of ctl 4 as the planes see them */
static inline int bp4_nb(const epd_stag_par *p) { return p->dcwide ? 16 : 8; }               /* DC bits */
static inline int bp4_prest(const epd_stag_par *p) { return p->payrest < 0 ? 0 : p->payrest > 3 ? 3 : p->payrest; }
static inline int bp4_hsat(const epd_stag_par *p) { return p->hsat < 0 ? 0 : p->hsat > 7 ? 7 : p->hsat; }
/* the PW / PWD / SAT planes in play (any of the three knobs on) */
static inline int bp4_px(const epd_stag_par *p) { return p->paysep || bp4_prest(p) || bp4_hsat(p); }
/* the record's limit at arm and evict */
static inline int bp4_dclim(const epd_stag_par *p) { return p->dcwide ? EPD_STAG_DCWIDE : 127; }

/* d (nb planes, two's complement) += sext(a[5]), saturating at +-(2^(nb-1) - 1): an overflow keeps
 * the operands' sign, the most negative value becomes -(2^(nb-1) - 1) */
static inline __attribute__((always_inline)) void bp4_dcadd(uint32_t *d, const uint32_t *a, const int nb)
{
    const int tp = nb - 1;
    uint32_t c = 0, sm[16], nz = 0;
    for (int i = 0; i < nb; i++) {
        uint32_t bb = a[i < 5 ? i : 4], x = d[i] ^ bb;
        sm[i] = x ^ c;
        c = (d[i] & bb) | (x & c);
    }
    uint32_t ovf = ~(d[tp] ^ a[4]) & (sm[tp] ^ d[tp]);
    for (int i = 0; i < tp; i++) nz |= sm[i];
    uint32_t mmin = sm[tp] & ~nz & ~ovf;
    uint32_t neg = d[tp];                       /* (an overflow keeps the operands' sign) */
    d[0] = sm[0] | ovf | mmin;
    for (int i = 1; i < tp; i++) d[i] = (sm[i] & ~ovf) | (~neg & ovf);
    d[tp] = (sm[tp] & ~ovf) | (neg & ovf);
}

/* SAT >= M (a constant 1..7), bit-sliced */
static inline uint32_t bp4_sat_ge(const bp4_state *s, size_t o, int M)
{
    uint32_t br = 0;                            /* borrow of sat - M: lt */
    for (int i = 0; i < 3; i++) { uint32_t a_ = s->sat[i][o], b_ = (M >> i) & 1 ? ~0u : 0; br = (~a_ & b_) | (~(a_ ^ b_) & br); }
    return ~br;
}

/* the cycle's visit of one word: the accumulator folds into dc (8 bits saturating at +-127, or 16 at
 * +-32767: dc_wide), an arrival that has reached its rail gets its payback (into OW, shared with the
 * hammer; with dc_pay_sep into PW), and (dc_pay_rest) a pixel resting at its rail whose rail pays its
 * debt is owed payrest frames. Needs pcap <= 3 (bp3_par_ok) and so hc <= 3, paid <= hc. */
static inline __attribute__((always_inline)) void bp4_visit_nb(bp4_state *s, const epd_stag_par *p, size_t o, const int nb)
{
    const int hc = p->htop < p->pcap ? p->htop : p->pcap, tp = nb - 1, prest = bp4_prest(p), sep = p->paysep != 0;
    uint32_t a[5], anz = 0;
    for (int i = 0; i < 5; i++) anz |= a[i] = s->ac[i][o];
    uint32_t pd = s->pd[o];
    if (!anz && !pd && !prest) return;          /* (nothing to fold, nothing waits, nothing to pay at rest) */
    uint32_t d[16];
    for (int i = 0; i < nb; i++) d[i] = i < 8 ? s->dc[i][o] : s->dch[i - 8][o];
    if (anz) {
        bp4_dcadd(d, a, nb);
        for (int i = 0; i < nb; i++) { if (i < 8) s->dc[i][o] = d[i]; else s->dch[i - 8][o] = d[i]; }
        for (int i = 0; i < 5; i++) s->ac[i][o] = 0;
    }
    uint32_t qz = ~(s->op[0][o] | s->op[1][o] | s->op[2][o] | s->op[3][o]);
    uint32_t go = pd & qz;                      /* (at its rail: q == 0) */
    if (!go && !prest) return;
    /* owe = lw ? -d : d, only as far as clamp(owe + paid, 0, pcap) needs it:
     * >= 3, <= -3, or its exact value in -2..2 (d's low 3 bits) */
    uint32_t lw = s->lw[o];
    uint32_t hi = 0, lo = ~0u;
    for (int i = 2; i < tp; i++) hi |= d[i];
    for (int i = 1; i < tp; i++) lo &= d[i];
    uint32_t ge3 = ~d[tp] & (hi | (d[1] & d[0]));
    uint32_t le3 = d[tp] & ~lo;
    uint32_t big = (lw & le3) | (~lw & ge3), small = (lw & ge3) | (~lw & le3);
    uint32_t h8 = s->h8[o], w0 = s->ow[0][o], w1 = s->ow[1][o];
    if (go) {
        uint32_t n0 = d[0], n1 = d[1] ^ d[0], n2 = d[2] ^ (d[1] | d[0]);    /* (-d, 3 bits: ~d + 1) */
        uint32_t x0 = (lw & n0) | (~lw & d[0]), x1 = (lw & n1) | (~lw & d[1]), x2 = (lw & n2) | (~lw & d[2]);
        x0 = (x0 & ~big & ~small) | big | small;    /* 3 = 011, -3 = 101 */
        x1 = (x1 & ~big & ~small) | big;
        x2 = (x2 & ~big & ~small) | small;
        bp4_v t = { { x0, x1, x2, x2 } }, paid, z = bp4_c(0, 4), pc = bp4_c(p->pcap, 4), hcv = bp4_c(hc, 4);
        {   bp4_v ow = { { w0, w1, 0, 0 } };
            paid = bp4_sel(h8, bp4_sub(hcv, ow, 4), z, 4); }
        t = bp4_add(t, paid, 4);                    /* (-3..6: fits 4 bits signed) */
        bp4_v bv = bp4_sel(bp4_neg(t, 4) | ~bp4_nz(t, 4), z, bp4_sel(bp4_lt(t, pc, 4), t, pc, 4), 4);
        if (p->htop > 0) bv = bp4_sel(s->rv[o] & bp4_lt(bv, hcv, 4), hcv, bv, 4);
        bv = bp4_sub(bv, paid, 4);
        bv = bp4_sel(bp4_neg(bv, 4), z, bv, 4);
        if (!sep) {
            s->ow[0][o] = (bv.v[0] & go) | (w0 & ~go);
            s->ow[1][o] = (bv.v[1] & go) | (w1 & ~go);
        } else {                                /* the hammer's frames stay in OW; PW = the rest of the budget (>= 0), at least what it already owes on this rail */
            bp4_v ow = { { w0, w1, 0, 0 } }, r = bp4_sub(bv, ow, 4);
            r = bp4_sel(bp4_neg(r, 4), z, r, 4);
            uint32_t keep = ~(lw ^ s->pwd[o]);
            bp4_v old = { { s->pw[0][o], s->pw[1][o], 0, 0 } };
            r = bp4_sel(keep & bp4_lt(r, old, 4), old, r, 4);
            s->pw[0][o] = (r.v[0] & go) | (s->pw[0][o] & ~go);
            s->pw[1][o] = (r.v[1] & go) | (s->pw[1][o] & ~go);
            s->pwd[o] = (lw & go) | (s->pwd[o] & ~go);
        }
        s->pd[o] &= ~go; s->rv[o] &= ~go; s->h8[o] &= ~go;
    }
    if (prest) {                                /* a pixel resting at its rail (nothing owed, nothing waiting) whose rail pays a debt >= 3 */
        uint32_t owed = s->ow[0][o] | s->ow[1][o] | s->pw[0][o] | s->pw[1][o];
        uint32_t m = qz & ~owed & ~s->pd[o] & ~go & big;
        if (m) {
            if (prest & 1) s->pw[0][o] |= m;
            if (prest & 2) s->pw[1][o] |= m;
            s->pwd[o] = (lw & m) | (s->pwd[o] & ~m);
        }
    }
}

static inline void bp4_visit_word(bp4_state *s, const epd_stag_par *p, size_t o)
{
    if (p->dcwide) bp4_visit_nb(s, p, o, 16); else bp4_visit_nb(s, p, o, 8);
}

/* one word's decisions on its group frame (M0: the lanes deciding, MI: the
 * other group, on its idle frame; idle: the shared K idle; hp: the cycle's
 * pulse phase, 0 = no opportunistic hammer). Updates the
 * state; the word's drive (the wire's white = drive & LW, black = drive & ~LW).
 * The opportunistic hammer: a pixel of M0 & hp that the run has driven (DM) and is resting at its rail (level at its
 * target, q 0, nothing owed, no payback waiting) drives this one frame into its
 * own rail; its P stays 0 (so no second frame), its K count and the rest are
 * as for any resting pixel, and its accumulator takes the frame */
#ifdef EPD_BP4_STAT
static uint64_t bp4_stat[8];
#endif
/* the opportunistic hammer's frame: the accumulator takes +1 (a white rail) or -1 (black) on the pulsed pixels */
static inline void bp4_pulse_ac(bp4_state *s, size_t o, uint32_t pulse, uint32_t lw)
{
    uint32_t c = 0;
    for (int i = 0; i < 5; i++) {
        uint32_t a_ = s->ac[i][o], v = i == 0 ? pulse : pulse & ~lw, x = a_ ^ v, sum = x ^ c;
        c = (a_ & v) | (x & c);
        s->ac[i][o] = sum;
    }
}

/* SAT += 1 on the pulsed pixels (a pixel pulses only below hammer_sat <= 7: no overflow) */
static inline void bp4_pulse_sat(bp4_state *s, size_t o, uint32_t pulse)
{
    uint32_t c = pulse;
    for (int i = 0; i < 3; i++) { uint32_t a_ = s->sat[i][o]; s->sat[i][o] = a_ ^ c; c = a_ & c; }
}

static inline uint32_t bp4_word(bp4_state *s, const epd_stag_par *p, size_t o, uint32_t M0, uint32_t MI, uint32_t idle, uint32_t hp)
{
    const int R = p->R, hc = p->htop < p->pcap ? p->htop : p->pcap;
    uint32_t lw = s->lw[o], P = s->p[o], tb = s->tb[o];
    uint32_t drv = MI & P;
    uint32_t q0 = s->op[0][o], q1 = s->op[1][o], q2 = s->op[2][o], q3 = s->op[3][o], b0 = s->ow[0][o], b1 = s->ow[1][o];
    uint32_t arrive = M0 & (lw ^ tb), qnz = q0 | q1 | q2 | q3;
    /* the separate payback counter (dc_pay_sep, dc_pay_rest): payable when no arrival waits and the rail is the one it was assigned for */
    const int px = bp4_px(p), hsat = bp4_hsat(p);
    uint32_t pw0 = 0, pw1 = 0, pwa = 0;         /* (PW as owed now: payable; pwa: any PW, payable or not) */
    if (px) {
        pwa = s->pw[0][o] | s->pw[1][o];
        uint32_t ok = ~(s->pd[o] | arrive) & ~(lw ^ s->pwd[o]);
        pw0 = s->pw[0][o] & ok; pw1 = s->pw[1][o] & ok;
    }
    uint32_t pulse = 0;
    if (hp) {
        pulse = M0 & hp & s->dm[o] & ~((lw ^ tb) | b0 | b1 | qnz | s->pd[o] | pwa);
        if (hsat) pulse &= ~bp4_sat_ge(s, o, hsat);
    }
    if (M0 && !(M0 & ((lw ^ tb) | b0 | b1 | qnz | pw0 | pw1))) {   /* (light: nothing to do) */
        s->p[o] = P & ~M0;
        if (s->kidle && !p->sidle) for (int i = 0; i < 3; i++) s->kc[i][o] &= ~M0;
        if (pulse) { bp4_pulse_ac(s, o, pulse, lw); if (hsat) bp4_pulse_sat(s, o, pulse); }
        return drv | pulse;
    }
    if (!M0) return drv;
    /* need: q (frames to the level's rail), or R - q at an arrival (the far rail) */
    uint32_t n[4], qv[4] = { q0, q1, q2, q3 }, br = 0;
    for (int i = 0; i < 4; i++) {               /* R - q, 4 bits (q <= R: no borrow out) */
        uint32_t r = ((unsigned)R >> i) & 1 ? ~0u : 0, d = r ^ qv[i] ^ br;
        br = (~r & (qv[i] | br)) | (qv[i] & br);
        n[i] = (d & arrive) | (qv[i] & ~arrive);
    }
    uint32_t n1 = n[0] | n[1] | n[2] | n[3], n2 = n[1] | n[2] | n[3];
    uint32_t h8 = p->htop > 0 ? arrive & qnz : 0;          /* a reversal: it had not reached its rail */
    uint32_t c0 = (hc & 1) ? h8 : 0, c1 = (hc & 2) ? h8 : 0;
    b0 = (c0 & arrive) | (b0 & ~arrive); b1 = (c1 & arrive) | (b1 & ~arrive);
    uint32_t bnz = b0 | b1 | pw0 | pw1;
    uint32_t act = M0 & (arrive | n1 | bnz);
    uint32_t ge1 = n1 | bnz, ge2 = n2 | b1 | pw1 | (b0 & pw0) | (n1 & bnz);
    if (s->kidle && !p->sidle) {                             /* ctl 3's K (epd-stagger.c px): a full cycle idles when 2 kc + 2 > K, kc >= K / 2 */
        unsigned T = (unsigned)p->K / 2;
        uint32_t br = 0;
        for (int i = 0; i < 3; i++) { uint32_t a_ = s->kc[i][o], b_ = (T >> i) & 1 ? ~0u : 0; br = (~a_ & b_) | (~(a_ ^ b_) & br); }
        idle = ~br;
    }
    uint32_t nn2 = ge2 & ~idle, nn1 = ge1 & ~nn2;
#ifdef EPD_BP4_STAT                                      /* (tests: counters of the decisions) */
    bp4_stat[0] += (unsigned)__builtin_popcount(M0 & ge2 & idle);       /* a second frame the K idle took */
    bp4_stat[1] += (unsigned)__builtin_popcount(nn1) + 2u * (unsigned)__builtin_popcount(nn2);   /* the frames decided */
    bp4_stat[2] += (unsigned)__builtin_popcount(arrive);
    bp4_stat[3] += (unsigned)__builtin_popcount(b0 | b1);               /* pixels with hammer / payback frames owed */
#endif
    /* pay = max(nn - need, 0): need 0 pays nn, need 1 pays 1 of a 2 */
    uint32_t p1 = (~n1 & nn1) | (n1 & ~n2 & nn2), p2 = ~n1 & nn2;
    /* the hammer's frames (OW) are paid first, the payback's (PW) the rest */
    uint32_t hz = b0 | b1, pz = p2 & b0 & ~b1;
    uint32_t d1h = (p1 & hz) | pz, d2h = p2 & b1, d1w = (p1 & ~hz) | pz, d2w = p2 & ~hz;
    uint32_t r0 = b0 ^ d1h, bw = ~b0 & d1h, r1 = b1 ^ d2h ^ bw;
    uint32_t t0 = pw0 ^ d1w, tw = ~pw0 & d1w, t1 = pw1 ^ d2w ^ tw;     /* (PW - paid, on the payable ones) */
    /* q' = max(need - nn, 0) */
    uint32_t qn[4], bo = 0, sb[4] = { nn1, nn2, 0, 0 };
    for (int i = 0; i < 4; i++) {
        uint32_t d = n[i] ^ sb[i] ^ bo;
        bo = (~n[i] & (sb[i] | bo)) | (sb[i] & bo);
        qn[i] = d;
    }
    for (int i = 0; i < 4; i++) qn[i] &= ~bo;  /* (a borrow out: below 0) */
    /* acc += tb ? nn : -nn, 5 bits */
    uint32_t nnz = nn1 | nn2, v[5] = { nn1, nn2 | (~tb & nn1), ~tb & nnz, ~tb & nnz, ~tb & nnz }, cy = 0;
    for (int i = 0; i < 5; i++) {
        uint32_t a_ = s->ac[i][o], x = a_ ^ v[i];
        uint32_t sum = x ^ cy;
        cy = (a_ & v[i]) | (x & cy);
        s->ac[i][o] = (sum & act) | (a_ & ~act);
    }
    for (int i = 0; i < 4; i++) s->op[i][o] = (qn[i] & act) | (qv[i] & ~act);
    s->ow[0][o] = (r0 & act) | (s->ow[0][o] & ~act);
    s->ow[1][o] = (r1 & act) | (s->ow[1][o] & ~act);
    if (px) {
        uint32_t pa = act & (pw0 | pw1);
        s->pw[0][o] = (t0 & pa) | (s->pw[0][o] & ~pa);
        s->pw[1][o] = (t1 & pa) | (s->pw[1][o] & ~pa);
        if (hsat) for (int i = 0; i < 3; i++) s->sat[i][o] &= ~arrive;      /* (a change: the pixel's optical count starts again) */
    }
    s->pd[o] |= arrive;
    s->rv[o] = (s->rv[o] & ~arrive) | (arrive & qnz);
    s->h8[o] = (s->h8[o] & ~arrive) | h8;
    s->dm[o] |= act & ge1;                      /* (driven in this run) */
    s->st[o] |= act & (arrive | (nnz & (n1 | b0 | b1)));    /* (px: a step or a new level makes it stale; frames owed from PW alone, into the rail it rests at, do not) */
    lw = (lw & ~act) | (tb & act);
    s->lw[o] = lw;
    s->p[o] = (P & ~M0) | (act & nn2);
    if (s->kidle && !p->sidle) {                             /* kc: + 1 on a full cycle, else 0 (the word's deciders) */
        uint32_t inc = act & nn2, c = inc;
        for (int i = 0; i < 3; i++) { uint32_t a_ = s->kc[i][o], sm = a_ ^ c; c = a_ & c; s->kc[i][o] = (sm & inc) | (a_ & ~M0); }
    }
    if (pulse) { bp4_pulse_ac(s, o, pulse, lw); if (hsat) bp4_pulse_sat(s, o, pulse); }
    return drv | (act & ge1) | pulse;
}

/* the shared K idle: word k of row y idles on cycle c when (c + (k + y) % 5) % 5 == 4 */
static inline uint32_t bp4_idle(uint32_t c, int k, int y) { return (c + (uint32_t)(k + y) % 5) % 5 == 4 ? ~0u : 0; }
/* the row's wire offset in an EPD_WORDS frame */
static inline size_t bp4_wo(int y) { return (size_t)(EPD_DATA0 / EPD_LINE + EPD_H - 1 - y) * EPD_LINE + EPD_DATA0 % EPD_LINE; }
static inline int bp4_visits(int M, uint32_t f, int y) { return M > 0 && f % 2 == 0 && (uint32_t)y % (uint32_t)M == (f / 2) % (uint32_t)M; }

#ifdef EPD_BP4_TV
static double *bp4_tv;                          /* (tests: when set, the visits' time is added here) */
#endif
/* frame f (cycle f / 2) over rows [y0, y1): the visit (M > 0, the cycle's
 * first frame, its rows), then the decisions and the drive; the words.
 * Every lane loaded (no lanes: runs, or the gate) */
static inline void bp4_rows(bp4_state *s, const bp_masks *m, const epd_stag_par *p, int M, uint32_t f, const uint32_t *tpl, uint32_t *words, int y0, int y1)
{
    int fm = (int)(f & 1), fi = fm ^ 1, hmr = bp_hrow(m, f / 2);
    for (int y = y0; y < y1; y++) {
        const uint32_t *m0 = m->gm + ((size_t)fm * 64 + (y & 63)) * BP_NK, *mi = m->gm + ((size_t)fi * 64 + (y & 63)) * BP_NK;
        size_t row = (size_t)y * BP_NK, wo = bp4_wo(y);
        const uint32_t *hr = hmr >= 0 ? m->hm + ((size_t)hmr + (y & 63)) * BP_NK : NULL;
        if (bp4_visits(M, f, y)) {              /* (the row's visit first: words are independent) */
#ifdef EPD_BP4_TV
            double t0 = bp4_tv ? now() : 0;
#endif
            for (int k = 0; k < BP_NK; k++) bp4_visit_word(s, p, row + k);
#ifdef EPD_BP4_TV
            if (bp4_tv) *bp4_tv += now() - t0;
#endif
        }
        for (int k = 0; k < BP_NK; k++) {
            uint32_t drv = bp4_word(s, p, row + k, m0[k], mi[k], bp4_idle(f / 2, k, y), hr ? hr[k] : 0), lw = s->lw[row + k];
            for (int q = 0; q < 4 && 4 * k + q < BP_GW; q++)
                words[wo + 4 * k + q] = tpl[wo + 4 * k + q] | bp_wire(drv & lw, drv & ~lw, q);
        }
    }
}

/* ---- lanes ---- */

/* T's bytes over r (panel pixels; T rows EPD_PK_S apart) into TB, ARM, EV,
 * TOG of every plane word r touches (whole words: T holds every pixel) */
static inline void bp4_lane_pack(bp4_state *s, const uint8_t *T, epd_rect r)
{
    if (r.w <= 0 || r.h <= 0) return;
    for (int y = r.y; y < r.y + r.h; y++)
        for (int k = r.x / 32; k <= (r.x + r.w - 1) / 32; k++) {
            const uint8_t *t = T + (size_t)y * EPD_PK_S + 32 * k;
            uint32_t tb = 0, a = 0, e = 0, g = 0;
            for (int j = 0; j < 32 && 32 * k + j < EPD_W; j++) {
                unsigned b = t[j], bit = 1u << (31 - j);
                tb |= (b & 31) >= 16 ? bit : 0;
                a |= b & EPD_PK_ARM ? bit : 0;
                e |= b & EPD_PK_EVICT ? bit : 0;
                g |= b & EPD_PK_TOG ? bit : 0;
            }
            size_t o = (size_t)y * BP_NK + k;
            s->tb[o] = tb; s->arm[o] = a; s->ev[o] = e; s->tog[o] = g;
        }
}
/* every lane parked, nothing requested (a run's start, and after a loss) */
static inline void bp4_lane_park(bp4_state *s)
{
    for (int i = 0; i < BP4_NALL; i++) memset(*bp4_slot(s, i), 0, BP_NW * 4);
    memset(s->park, 0xFF, BP_NW * 4);
    for (int y = 0; y < EPD_H; y++) s->park[(size_t)y * BP_NK + BP_NK - 1] = 0xFFFF0000u;   /* (past the panel: no lane) */
}

static inline void bp4_setbit(uint32_t *pl, size_t o, uint32_t bit, int v) { pl[o] = v ? pl[o] | bit : pl[o] & ~bit; }
/* arm: the lanes of a (one word, row y) take their D (rows EPD_PK_S apart) */
static inline void bp4_lane_arm(bp4_state *s, const epd_stag_par *p, size_t o, int y, int k, uint32_t a, const uint32_t *D)
{
    for (uint32_t m = a; m; ) {
        int j = __builtin_clz(m);
        m &= ~(0x80000000u >> j);
        uint32_t bit = 1u << (31 - j), c = D[(size_t)y * EPD_PK_S + 32 * k + j];
        int l = EPD_STAG_LEVEL(c), lw = l >= 15;           /* (a grey >= 16 white; an odd payrule level: its rail, epd_stag_ldec) */
        int op = EPD_STAG_OP(c), dc = EPD_STAG_DC(c);
        op = op > p->R ? p->R : op;
        int q = lw ? p->R - op : op;
        { int lim = bp4_dclim(p); dc = dc > lim ? lim : dc < -lim ? -lim : dc; }
        bp4_setbit(s->lw, o, bit, lw);
        bp4_setbit(s->st, o, bit, EPD_STAG_STALE(c));
        for (int i = 0; i < 4; i++) bp4_setbit(s->op[i], o, bit, (q >> i) & 1);
        for (int i = 0; i < 8; i++) bp4_setbit(s->dc[i], o, bit, (dc >> i) & 1);
        if (p->dcwide) for (int i = 0; i < 8; i++) bp4_setbit(s->dch[i], o, bit, (dc >> (8 + i)) & 1);
    }
    s->p[o] &= ~a; s->pd[o] &= ~a; s->rv[o] &= ~a; s->h8[o] &= ~a; s->dm[o] &= ~a;
    for (int i = 0; i < 3; i++) s->kc[i][o] &= ~a;
    for (int i = 0; i < 2; i++) s->ow[i][o] &= ~a;
    for (int i = 0; i < 5; i++) s->ac[i][o] &= ~a;
    for (int i = 0; i < 3; i++) s->sat[i][o] &= ~a;
    for (int i = 0; i < 2; i++) s->pw[i][o] &= ~a;
    s->pwd[o] &= ~a;
}
/* evict: the lanes of e park, their final D written (the accumulator folded,
 * saturating at +-127; k 0); their planes cleared (the visit skips them) */
static inline void bp4_lane_evict(bp4_state *s, const epd_stag_par *p, size_t o, int y, int k, uint32_t e, uint32_t *D)
{
    for (uint32_t m = e; m; ) {
        int j = __builtin_clz(m), sh = 31 - j, q = 0, ac = 0, dc = 0;
        m &= ~(1u << sh);
        for (int i = 0; i < 4; i++) q |= (int)((s->op[i][o] >> sh) & 1) << i;
        for (int i = 0; i < 5; i++) ac |= (int)((s->ac[i][o] >> sh) & 1) << i;
        for (int i = 0; i < 8; i++) dc |= (int)((s->dc[i][o] >> sh) & 1) << i;
        if (p->dcwide) { for (int i = 0; i < 8; i++) dc |= (int)((s->dch[i][o] >> sh) & 1) << (8 + i); dc = (int)(int16_t)dc; }
        else dc = (int)(int8_t)dc;
        dc += ac >= 16 ? ac - 32 : ac;
        { int lim = bp4_dclim(p); dc = dc > lim ? lim : dc < -lim ? -lim : dc; }
        for (int i = 0; i < 8; i++) bp4_setbit(s->dc[i], o, 1u << sh, (dc >> i) & 1);
        if (p->dcwide) for (int i = 0; i < 8; i++) bp4_setbit(s->dch[i], o, 1u << sh, (dc >> (8 + i)) & 1);
        int lw = (int)((s->lw[o] >> sh) & 1);
        D[(size_t)y * EPD_PK_S + 32 * k + j] = epd_stag_cold(lw ? 30 : 0, lw ? p->R - q : q, (int)((s->st[o] >> sh) & 1), dc);
    }
    s->p[o] &= ~e; s->pd[o] &= ~e; s->rv[o] &= ~e; s->h8[o] &= ~e; s->dm[o] &= ~e;
    for (int i = 0; i < 3; i++) s->kc[i][o] &= ~e;
    for (int i = 0; i < 2; i++) s->ow[i][o] &= ~e;
    for (int i = 0; i < 5; i++) s->ac[i][o] &= ~e;
    for (int i = 0; i < 3; i++) s->sat[i][o] &= ~e;
    for (int i = 0; i < 2; i++) s->pw[i][o] &= ~e;
    s->pwd[o] &= ~e;
    s->park[o] |= e;
}
/* the acks of word o (row y) after its frame: per byte M0 hit, all 8 parked,
 * an EV among them (ack rows EPD_W / 8 apart) */
static inline void bp4_lane_ack(const bp4_state *s, size_t o, int y, int k, uint32_t M0, uint8_t *ack)
{
    uint32_t pk = s->park[o], ev = s->ev[o];
    for (int q = 0; q < 4 && 4 * k + q < BP_GW; q++) {
        unsigned sh = 24 - 8 * (unsigned)q;
        uint32_t eb = (ev >> sh) & 255u;
        if (!((M0 >> sh) & 255u) || ((pk >> sh) & 255u) != 255u || !eb) continue;
        unsigned fb = 31 - (unsigned)__builtin_clz(eb);                  /* (the first pixel: the byte's top bit set) */
        ack[(size_t)y * BP_GW + 4 * k + q] = (uint8_t)(1 | ((s->tog[o] >> (sh + fb)) & 1) << 1);
    }
}

/* frame f over rows [y0, y1) under lanes: the visit, then per word arm (from
 * Din), evict (into Dout), the decisions of the loaded lanes, the acks
 * (ack: NULL none), the drive; the words */
static inline void bp4_lane_rows(bp4_state *s, const bp_masks *m, const epd_stag_par *p, int M, uint32_t f, const uint32_t *tpl, uint32_t *words,
                          int y0, int y1, const uint32_t *Din, uint32_t *Dout, uint8_t *ack)
{
    int fm = (int)(f & 1), fi = fm ^ 1, hmr = bp_hrow(m, f / 2);
    for (int y = y0; y < y1; y++) {
        const uint32_t *m0 = m->gm + ((size_t)fm * 64 + (y & 63)) * BP_NK, *mi = m->gm + ((size_t)fi * 64 + (y & 63)) * BP_NK;
        size_t row = (size_t)y * BP_NK, wo = bp4_wo(y);
        const uint32_t *hr = hmr >= 0 ? m->hm + ((size_t)hmr + (y & 63)) * BP_NK : NULL;
        if (bp4_visits(M, f, y))
            for (int k = 0; k < BP_NK; k++) bp4_visit_word(s, p, row + k);
        for (int k = 0; k < BP_NK; k++) {
            size_t o = row + k;
            uint32_t M0 = m0[k], pk = s->park[o], ev = s->ev[o];
            uint32_t a = M0 & pk & s->arm[o] & ~ev, e = M0 & ~pk & ev;
            if (a) { bp4_lane_arm(s, p, o, y, k, a, Din); s->park[o] = pk &= ~a; }
            if (e) { bp4_lane_evict(s, p, o, y, k, e, Dout); pk |= e; }
            uint32_t drv = bp4_word(s, p, o, M0 & ~pk, mi[k], bp4_idle(f / 2, k, y), hr ? hr[k] : 0), lw = s->lw[o];
            if (ack && M0 && ev) bp4_lane_ack(s, o, y, k, M0, ack);
            for (int q = 0; q < 4 && 4 * k + q < BP_GW; q++)
                words[wo + 4 * k + q] = tpl[wo + 4 * k + q] | bp_wire(drv & lw, drv & ~lw, q);
        }
    }
}

#endif
