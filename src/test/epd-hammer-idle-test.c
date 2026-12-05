/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-hammer-idle-test — the opportunistic hammer (hammer_idle=N, epd_stag_par.hidle)
 * of stagger_ctl 4's CPU twin (../epd-bp4.h) on a scripted scroll over a white page:
 *   a. hidle 0 == the code without the rule, bit for bit: the frames and the final planes
 *      of the scroll hash to a value frozen from the tree before the rule (HASH0)
 *   b. hidle N: every frame, a shadow state (a copy of the state before the frame) takes the
 *      same frame with the rule off. The two frames differ in exactly the pixels a scalar
 *      model names (the pixel's group frame, level at its target, no frames left to the
 *      rail, nothing owed, no payback waiting, (rank + cycle) % N == 0), each by one frame
 *      into its own rail (white on white, black on black); every plane but the accumulator
 *      is equal after the frame (so the K idle count, the arrivals, the payback state are
 *      untouched), the accumulator took +1 / -1 on those pixels only; a pixel's pulses are
 *      >= 2 N frames apart; on a fully resting panel every pixel pulses once in N cycles
 *   c. (the GPU against this twin: epd-stagger-test.c with STAG_HIDLE, run.sh)
 *   d. the levels at the end of the scroll are those of the run without the rule
 *   e. the payback knobs (dc_wide, dc_pay_rest, dc_pay_sep, hammer_sat; all 0 above): the 16-bit record
 *      saturates, a resting pixel whose rail pays its debt is paid down and no other is touched (no frame,
 *      no stale mark), an arrival does not discard the payback owed in its own counter (the same scene
 *      with the shared counter loses it), hammer_sat stops a pixel's pulses after M and an arrival
 *      starts its count again; knobs on, the scroll still leaves every level at its target
 * The time a frame is printed for the scroll, rule off and on. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#define EPD_BP4_STAT 1                          /* (the decisions' counters: the cadence below) */
#include "../epd-engine.h"
#include "../epd-stagger.h"
#include "../epd-bp4.h"

#define FAIL(...) do { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; if (fails > 20) exit(1); } while (0)
static int fails;
#define HASH0 0x9318fa09a383feb1ULL                /* (frozen from the tree before the rule, built with -DOLD_TREE -DPRINT_HASH) */

#define SC 40                                   /* scroll cycles */
#define REST 80                                 /* cycles after it */
__attribute__((unused)) static uint32_t W1[EPD_WORDS], W0[EPD_WORDS], WE[EPD_WORDS], TPL[EPD_WORDS];

__attribute__((unused)) static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

static uint64_t fnv(uint64_t h, const void *d, size_t n)
{
    const uint8_t *b = d;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 0x100000001b3ULL; }
    return h;
}

static int g_htop = 2;
static epd_stag_par par(int hidle)
{
    epd_stag_par p = { .G = 2, .n = 1, .ctl = 4, .K = 8, .payrule = 1, .pcap = 3, .htop = g_htop, .dither = 0, .R = 9 };
#ifndef OLD_TREE
    p.hidle = hidle;
#else
    (void)hidle;
#endif
    return p;
}

static int black(int x, int y, int off) { return (y + off) % 64 < 20 && (x / 24) % 3 != 2; }
static void set_tb(bp4_state *s, int off)
{
    for (int y = 0; y < EPD_H; y++)
        for (int k = 0; k < BP_NK; k++) {
            uint32_t w = 0;
            for (int j = 0; j < 32 && 32 * k + j < EPD_W; j++) w |= (uint32_t)!black(32 * k + j, y, off) << (31 - j);
            s->tb[(size_t)y * BP_NK + k] = w;
        }
}
static void white_page(bp4_state *s)
{
    for (int y = 0; y < EPD_H; y++)
        for (int k = 0; k < BP_NK; k++) s->lw[(size_t)y * BP_NK + k] = s->tb[(size_t)y * BP_NK + k] = k == BP_NK - 1 ? 0xFFFF0000u : 0xFFFFFFFFu;
}
static int start(bp4_state *s)
{
    if (bp4_alloc(s)) return -1;
    s->kidle = 1;
    white_page(s);
    return 0;
}
__attribute__((unused)) static void clone(bp4_state *d, const bp4_state *s)
{
    for (int i = 0; i < BP4_NALL; i++) memcpy(*bp4_slot(d, i), *bp4_slot((bp4_state *)s, i), BP_NW * 4);
    d->kidle = s->kidle;
}
static uint64_t hash_state(uint64_t h, bp4_state *s)
{
    for (int i = 0; i < 33; i++) h = fnv(h, *bp4_slot(s, i), BP_NW * 4);   /* (the planes of the tree the hash was frozen from: not DM, the one since) */
    return h;
}
static int bit(const uint32_t *pl, size_t o, int sh) { return (int)(pl[o] >> sh & 1); }
__attribute__((unused)) static int q_of(const bp4_state *s, size_t o, int sh) { int q = 0; for (int i = 0; i < 4; i++) q |= bit(s->op[i], o, sh) << i; return q; }
__attribute__((unused)) static int ac_of(const bp4_state *s, size_t o, int sh) { int a = 0; for (int i = 0; i < 5; i++) a |= bit(s->ac[i], o, sh) << i; return a; }

/* a. the run without the rule: one hash of every frame and the final planes */
static uint64_t run_hash(int hidle, bp4_state *keep)
{
    bp4_state S;
    bp_masks m;
    epd_stag_par p = par(hidle);
    uint64_t h = 0xcbf29ce484222325ULL;
    if (start(&S) || bp_masks_make(&m, &p)) exit(2);
    for (int f = 0; f < 2 * (SC + REST); f++) {
        if (f % 2 == 0 && f / 2 < SC) set_tb(&S, 5 * (f / 2));
        bp4_rows(&S, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
        h = fnv(h, W1, sizeof W1);
    }
    h = hash_state(h, &S);
    if (keep) { *keep = S; } else bp4_free(&S);
    bp_masks_free(&m);
    return h;
}

/* the cadence of the moving content (what the rule must not change): a scripted scroll with the
 * rail hammer (htop) and the opportunistic one (hidle) as given. Counted from the decisions:
 * arrivals (a pixel's target changed), the frames decided for the whole scroll per arrival, the second frames the
 * K idle took (a forced idle that delays real drive), and the latency: busy pixel frames (target not
 * reached, or frames owed) per arrival = the mean frames from the arrival to its rest. */
typedef struct { double fpa, kidle_pa, lat, busy_owed_pa; uint64_t arr; } cad_t;
static cad_t cadence(int htop, int hidle)
{
    bp4_state S;
    bp_masks m;
    int sv = g_htop;
    g_htop = htop;
    epd_stag_par p = par(hidle);
    g_htop = sv;
    if (start(&S) || bp_masks_make(&m, &p)) exit(2);
    memset(bp4_stat, 0, sizeof bp4_stat);
    uint64_t busy = 0;
    for (int f = 0; f < 2 * (SC + REST); f++) {
        if (f % 2 == 0 && f / 2 < SC) set_tb(&S, 5 * (f / 2));
        for (size_t o = 0; o < BP_NW; o++)
            busy += (unsigned)__builtin_popcount((S.lw[o] ^ S.tb[o]) | S.op[0][o] | S.op[1][o] | S.op[2][o] | S.op[3][o] | S.ow[0][o] | S.ow[1][o]);
        bp4_rows(&S, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
    }
    uint64_t dcnz = 0;
    for (size_t o = 0; o < BP_NW; o++) { uint32_t a = 0; for (int i = 0; i < 8; i++) a |= S.dc[i][o]; dcnz += (unsigned)__builtin_popcount(a); }
    printf("  (htop %d idle %d: %llu pixel decisions with frames owed; the record is not 0 in %llu px at the end)\n", htop, hidle, (unsigned long long)bp4_stat[3], (unsigned long long)dcnz);
    cad_t c = { 0 };
    c.arr = bp4_stat[2];
    c.fpa = (double)bp4_stat[1] / (double)bp4_stat[2];
    c.kidle_pa = (double)bp4_stat[0] / (double)bp4_stat[2];
    c.lat = (double)busy / (double)bp4_stat[2];
    bp4_free(&S); bp_masks_free(&m);
    return c;
}

static void s_set(uint32_t *pl, size_t o, int sh, int v) { pl[o] = v ? pl[o] | 1u << sh : pl[o] & ~(1u << sh); }
static int dc_of(const bp4_state *s, int x, int y, int wide)
{
    size_t o = (size_t)y * BP_NK + x / 32;
    int sh = 31 - x % 32, v = 0;
    for (int i = 0; i < 8; i++) v |= bit(s->dc[i], o, sh) << i | (wide ? bit(s->dch[i], o, sh) << (8 + i) : 0);
    return wide ? (int16_t)v : (int8_t)v;
}
/* the record with the accumulator folded in (what the next visit makes of it) */
static int full_dc(const bp4_state *s, int x, int y, int wide)
{
    size_t o = (size_t)y * BP_NK + x / 32;
    int sh = 31 - x % 32, a = ac_of(s, o, sh);
    return dc_of(s, x, y, wide) + (a >= 16 ? a - 32 : a);
}
static int sat_of(const bp4_state *s, int x, int y)
{
    size_t o = (size_t)y * BP_NK + x / 32;
    int sh = 31 - x % 32;
    return bit(s->sat[0], o, sh) | bit(s->sat[1], o, sh) << 1 | bit(s->sat[2], o, sh) << 2;
}

int main(void)
{
    uint64_t h0 = run_hash(0, NULL);
    printf("scroll, rule off: hash %016llx\n", (unsigned long long)h0);
#ifdef PRINT_HASH
    return 0;
#endif
    if (HASH0 && h0 != HASH0) FAIL("a: rule off: the frames and planes hash to %016llx, not the frozen %016llx", (unsigned long long)h0, (unsigned long long)HASH0);
#ifndef OLD_TREE
    /* a2. hidle 0 through the new code path with an explicit hidle field equals no field (par(0) above is the same): the masks carry no table */
    { bp_masks m; epd_stag_par p = par(0); if (bp_masks_make(&m, &p) || m.hm || bp_hrow(&m, 5) != -1) FAIL("a: hidle 0 builds a table"); bp_masks_free(&m); }

    for (int ni = 0; ni < 3; ni++) {
        const int N = ni == 0 ? 8 : ni == 1 ? 3 : 1;
        bp4_state S, S0;
        bp_masks m, m0;
        epd_stag_par p = par(N), p0 = par(0);
        static int16_t last[EPD_NPX];
        static uint32_t cand[BP_NW];
        long npulse = 0, nwin = 0, nbadw = 0, nbadst = 0, nbadac = 0, nbadgap = 0, nsel = 0;
        if (start(&S) || bp4_alloc(&S0) || bp_masks_make(&m, &p) || bp_masks_make(&m0, &p0)) exit(2);
        S0.kidle = 1;
        memset(last, 0x80, sizeof last);        /* (very long ago) */
        int nf = 2 * (SC + REST), rest_from = -1;
        for (int f = 0; f < nf; f++) {
            if (f % 2 == 0 && f / 2 < SC) set_tb(&S, 5 * (f / 2));
            clone(&S0, &S);
            /* the model, from the state before the frame's decisions: after its visit (the visit clears a
             * payback that waited at the rail, and may start one; it is idempotent: the shadow's own
             * frame visits again, to no effect) */
            for (int y = 0; y < EPD_H; y++)
                if (bp4_visits(bp4_vm(&p), (uint32_t)f, y))
                    for (int k = 0; k < BP_NK; k++) bp4_visit_word(&S0, &p, (size_t)y * BP_NK + k);
            bp4_state *V = &S0;
            int fm = f & 1, c = f / 2;
            long nc = 0, nrest = 0;
            memset(cand, 0, sizeof cand);
            for (int y = 0; y < EPD_H; y++)
                for (int x = 0; x < EPD_W; x++) {
                    size_t o = (size_t)y * BP_NK + x / 32;
                    int sh = 31 - x % 32;
                    int g = epd_stag_grank(&p, x, y, epd_bn_rank[y & 63][x & 63]) * 2 >> 12;
                    int rest0 = bit(V->lw, o, sh) == bit(V->tb, o, sh) && !q_of(V, o, sh) && !bit(V->ow[0], o, sh) && !bit(V->ow[1], o, sh) && !bit(V->pd, o, sh), rest = rest0 && bit(V->dm, o, sh);
                    nrest += rest0;
                    if (g == fm && rest && (epd_bn_rank[y & 63][x & 63] + c) % N == 0) { cand[o] |= 1u << sh; nc++; }
                }
            bp4_rows(&S, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
            bp4_rows(&S0, &m0, &p0, bp4_vm(&p0), (uint32_t)f, TPL, W0, 0, EPD_H);
            /* the frame: the shadow's plus one frame into each candidate's own rail */
            memcpy(WE, W0, sizeof WE);
            for (int y = 0; y < EPD_H; y++)
                for (int k = 0; k < BP_NK; k++) {
                    size_t o = (size_t)y * BP_NK + k, wo = bp4_wo(y);
                    for (int q = 0; q < 4 && 4 * k + q < BP_GW; q++)
                        WE[wo + 4 * k + q] |= bp_wire(cand[o] & S0.lw[o], cand[o] & ~S0.lw[o], q);
                }
            if (memcmp(WE, W1, sizeof WE)) { nbadw++; if (nbadw < 3) FAIL("b: frame %d: the frame differs from the shadow's plus the candidates' pulses (%ld candidates)", f, nc); }
            /* the state: every plane but the accumulator equal */
            for (int i = 0; i < BP4_NALL; i++) {
                if (i >= 12 && i <= 16) continue;
                if (memcmp(*bp4_slot(&S, i), *bp4_slot(&S0, i), BP_NW * 4)) { nbadst++; if (nbadst < 3) FAIL("b: frame %d: plane %d differs from the shadow's", f, i); }
            }
            for (int y = 0; y < EPD_H; y++)
                for (int x = 0; x < EPD_W; x++) {
                    size_t o = (size_t)y * BP_NK + x / 32;
                    int sh = 31 - x % 32, d = (ac_of(&S, o, sh) - ac_of(&S0, o, sh)) & 31, cd = cand[o] >> sh & 1;
                    int want = !cd ? 0 : bit(S0.lw, o, sh) ? 1 : 31;
                    if (d != want) { nbadac++; if (nbadac < 3) FAIL("b: frame %d pixel %d,%d: accumulator moved by %d, not %d", f, x, y, d, want); }
                    if (cd) {
                        size_t i = (size_t)y * EPD_W + x;
                        if (f - last[i] < 2 * N) { nbadgap++; if (nbadgap < 3) FAIL("b: pixel %d,%d pulsed at frame %d and %d (< 2 x %d frames apart)", x, y, last[i], f, N); }
                        last[i] = (int16_t)f;
                    }
                }
            npulse += nc;
            nsel += nrest == (long)EPD_W * EPD_H;
            /* a fully resting panel (the last cycles): every pixel pulses once in N cycles */
            if (nrest == (long)EPD_W * EPD_H) { if (rest_from < 0) rest_from = f; }
            else rest_from = -1;
            if (rest_from >= 0 && f - rest_from < 2 * N) nwin += nc;
        }
        printf("N %d: %ld pulses over %d frames; every pixel resting for the last %d frames; %ld pulses in the first 2N of them\n", N, npulse, nf, rest_from < 0 ? 0 : nf - rest_from, nwin);
        if (rest_from < 0 || nf - rest_from < 2 * N) FAIL("b: the panel did not come to rest in %d frames", nf);
        else {
            long nmark = 0;
            for (size_t o = 0; o < BP_NW; o++) nmark += __builtin_popcount(S.dm[o]);
            if (nmark <= 0 || nmark >= (long)EPD_W * EPD_H) FAIL("b: the scroll should have driven some pixels and not all (%ld driven)", nmark);
            else if (nwin != nmark) FAIL("b: a resting panel: %ld pulses in %d frames, not one per pixel the run drove (%ld)", nwin, 2 * N, nmark);
            printf("  %ld pixels were driven in the run (of %ld): only those pulse\n", nmark, (long)EPD_W * EPD_H);
        }
        if (!npulse) FAIL("b: no pulse at all");
        /* d. the levels at the end: those of the run without the rule */
        bp4_state R;
        run_hash(0, &R);
        for (int i = 0; i < BP4_NALL; i++) {
            if (i != 0 && !(i >= 6 && i <= 11)) continue;      /* LW, OP[4], OW[2] */
            if (memcmp(*bp4_slot(&S, i), *bp4_slot(&R, i), BP_NW * 4)) FAIL("d: plane %d at the end differs from the run without the rule", i);
        }
        if (memcmp(S.lw, S.tb, BP_NW * 4)) FAIL("d: the levels at the end are not the targets");
        bp4_free(&R); bp4_free(&S); bp4_free(&S0); bp_masks_free(&m); bp_masks_free(&m0);
        (void)nsel;
    }
    /* the cadence: A (hammer_top 2 + hammer_idle 8), B (0 + 8), D (2 + 0), E (0 + 0) */
    {
        static const struct { const char *n; int ht, hi; } cf[] = { { "A htop 2 idle 8", 2, 8 }, { "B htop 0 idle 8", 0, 8 }, { "D htop 2 idle 0", 2, 0 }, { "E htop 0 idle 0", 0, 0 } };
        cad_t c[4];
        for (int i = 0; i < 4; i++) {
            c[i] = cadence(cf[i].ht, cf[i].hi);
            printf("cadence %-16s: %llu arrivals, %.3f frames decided per arrival, %.4f forced K idles per arrival, latency %.3f frames\n",
                   cf[i].n, (unsigned long long)c[i].arr, c[i].fpa, c[i].kidle_pa, c[i].lat);
        }
        /* the rule must not change the cadence of the moving content: the same frames decided per arrival, the same
         * forced K idles, the same latency, with it (A, B) as without (D, E) */
        for (int i = 0; i < 2; i++) {
            const cad_t *a = &c[i], *b = &c[i + 2];
            if (a->arr != b->arr || a->fpa != b->fpa || a->kidle_pa != b->kidle_pa || a->lat != b->lat)
                FAIL("cadence: %s differs from %s: frames per arrival %.4f / %.4f, K idles %.4f / %.4f, latency %.4f / %.4f", cf[i].n, cf[i + 2].n,
                     a->fpa, b->fpa, a->kidle_pa, b->kidle_pa, a->lat, b->lat);
        }
    }
    /* e. the payback knobs */
    {
        /* e0. the planes of a pixel */
        #define PXO(x, y) ((size_t)(y) * BP_NK + (x) / 32)
        #define PXS(x) (31 - (x) % 32)
        epd_stag_par pw_ = par(0);
        (void)pw_;
        /* e1. saturation: the visit's add, 8 and 16 bits */
        for (int wide = 0; wide < 2; wide++) {
            static const struct { int dc, ac, want8, want16; } sc[] = {
                { 125, 10, 127, 135 }, { -120, -16, -127, -136 }, { -127, -1, -127, -128 }, { 127, 15, 127, 142 },
                { 32765, 10, 127, 32767 }, { -32760, -16, -127, -32767 }, { -32767, -1, -127, -32767 }, { 0, -16, -16, -16 }, { 100, 5, 105, 105 },
            };
            for (unsigned k = 0; k < sizeof sc / sizeof *sc; k++) {
                bp4_state S1;
                epd_stag_par p = par(0);
                p.dcwide = wide;
                if (start(&S1)) exit(2);
                int dcv = wide ? sc[k].dc : sc[k].dc > 127 ? 127 : sc[k].dc < -127 ? -127 : sc[k].dc;
                size_t o = PXO(40, 40);
                int sh = PXS(40), acv = sc[k].ac & 31;
                for (int i = 0; i < 8; i++) { s_set(S1.dc[i], o, sh, dcv >> i & 1); s_set(S1.dch[i], o, sh, wide ? dcv >> (8 + i) & 1 : 0); }
                for (int i = 0; i < 5; i++) s_set(S1.ac[i], o, sh, acv >> i & 1);
                bp4_visit_word(&S1, &p, o);
                int got = dc_of(&S1, 40, 40, wide);
                int want = wide ? sc[k].want16 : sc[k].want8;
                if (wide && want > 32767) want = 32767;
                if (wide && want < -32767) want = -32767;
                if (!wide) want = want > 127 ? 127 : want < -127 ? -127 : want;
                if (got != want) FAIL("e1: %s: dc %d + acc %d = %d, want %d", wide ? "16 bits" : "8 bits", dcv, sc[k].ac, got, want);
                bp4_free(&S1);
            }
        }
        printf("e1: the record saturates at +-127 (8 bits) and +-32767 (16 bits), -128 never\n");
        /* e2. dc_pay_rest: the four corners (rail pays, rail does not pay) */
        for (int wide = 0; wide < 2; wide++) {
            bp4_state S2;
            bp_masks m;
            epd_stag_par p = par(0);
            p.dcwide = wide; p.payrest = 3;
            const int D0 = wide ? 90 : 30;
            if (start(&S2) || bp_masks_make(&m, &p)) exit(2);
            struct { int x0, y0, black, dc; } rg[4] = { { 100, 100, 1, D0 }, { 300, 100, 1, -D0 }, { 100, 400, 0, -D0 }, { 300, 400, 0, D0 } };
            for (int r = 0; r < 4; r++)
                for (int y = rg[r].y0; y < rg[r].y0 + 32; y++)
                    for (int x = rg[r].x0; x < rg[r].x0 + 100; x++) {
                        size_t o = PXO(x, y);
                        int sh = PXS(x);
                        if (rg[r].black) { s_set(S2.lw, o, sh, 0); s_set(S2.tb, o, sh, 0); }
                        for (int i = 0; i < 8; i++) { s_set(S2.dc[i], o, sh, rg[r].dc >> i & 1); s_set(S2.dch[i], o, sh, rg[r].dc >> (8 + i) & 1); }
                    }
            const int cycles = wide ? 240 : 120;
            long lastsum[4] = { 0, 0, 0, 0 };
            int mono = 1;
            for (int f = 0; f < 2 * cycles; f++) {
                bp4_rows(&S2, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
                if (f % 8 == 7) {
                    for (int r = 0; r < 4; r++) {
                        long sm = 0;
                        for (int y = rg[r].y0; y < rg[r].y0 + 32; y++)
                            for (int x = rg[r].x0; x < rg[r].x0 + 100; x += 7) sm += abs(full_dc(&S2, x, y, wide));
                        if ((r == 0 || r == 2) && lastsum[r] && sm > lastsum[r]) mono = 0;
                        lastsum[r] = sm;
                    }
                }
            }
            long bad_paid = 0, bad_kept = 0, bad_other = 0, bad_rail = 0;
            for (int y = 0; y < EPD_H; y++)
                for (int x = 0; x < EPD_W; x++) {
                    int in = -1;
                    for (int r = 0; r < 4; r++) if (x >= rg[r].x0 && x < rg[r].x0 + 100 && y >= rg[r].y0 && y < rg[r].y0 + 32) in = r;
                    int d = full_dc(&S2, x, y, wide);
                    size_t o = PXO(x, y);
                    int sh = PXS(x);
                    if (bit(S2.lw, o, sh) != bit(S2.tb, o, sh)) bad_rail++;
                    if (in == 0 || in == 2) { if (abs(d) > 2 || (in == 0 ? d < 0 : d > 0)) bad_paid++; }
                    else if (in == 1 || in == 3) { if (d != rg[in].dc) bad_kept++; }
                    else if (d) bad_other++;
                }
            long nst = 0;
            for (size_t o = 0; o < BP_NW; o++) nst += __builtin_popcount(S2.st[o]);
            printf("e2: %s record: rail pays: |debt| <= 2 left in all but %ld px; rail does not pay: %ld px changed; elsewhere %ld; %ld stale marks\n", wide ? "16-bit" : "8-bit", bad_paid, bad_kept, bad_other, nst);
            if (bad_paid) FAIL("e2: %ld pixels whose rail pays still owe more than 2 frames (or went past 0)", bad_paid);
            if (bad_kept) FAIL("e2: %ld pixels whose rail does not pay were driven (a frame into the wrong direction)", bad_kept);
            if (bad_other || bad_rail) FAIL("e2: pixels outside the regions changed (%ld) or left their rail (%ld)", bad_other, bad_rail);
            if (nst) FAIL("e2: %ld stale marks: a payback frame into the rail a pixel rests at must not mark it", nst);
            if (!mono) FAIL("e2: the debt of a paid region rose during the run");
            bp4_free(&S2); bp_masks_free(&m);
        }
        /* e3. dc_pay_sep: an arrival does not discard the payback owed */
        {
            int fin[2];
            for (int sep = 0; sep < 2; sep++) {
                bp4_state S3;
                bp_masks m;
                epd_stag_par p = par(0);
                p.htop = 0; p.paysep = sep;
                if (start(&S3) || bp_masks_make(&m, &p)) exit(2);
                const int X = 500, Y = 700;
                size_t o = PXO(X, Y);
                int sh = PXS(X);
                if (sep) { s_set(S3.pw[0], o, sh, 1); s_set(S3.pw[1], o, sh, 1); s_set(S3.pwd, o, sh, 1); }    /* (3 frames owed on the white rail) */
                else { s_set(S3.ow[0], o, sh, 1); s_set(S3.ow[1], o, sh, 1); }                               /* (the same in the shared counter) */
                for (int f = 0; f < 2 * 60; f++) {
                    if (f == 0) s_set(S3.tb, o, sh, 0);              /* arrival 1: towards black, before the owed frames are paid */
                    if (f == 4) s_set(S3.tb, o, sh, 1);              /* arrival 2: back */
                    bp4_rows(&S3, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
                    if (sep && f == 1 && !(bit(S3.pw[0], o, sh) && bit(S3.pw[1], o, sh))) FAIL("e3: arrival 1 discarded the owed payback");
                    if (sep && f == 5 && !(bit(S3.pw[0], o, sh) && bit(S3.pw[1], o, sh))) FAIL("e3: arrival 2 discarded the owed payback");
                }
                fin[sep] = full_dc(&S3, X, Y, 0);
                if (!bit(S3.lw, o, sh) || bit(S3.ow[0], o, sh) || bit(S3.ow[1], o, sh) || bit(S3.pw[0], o, sh) || bit(S3.pw[1], o, sh)) FAIL("e3: sep %d: the pixel is not at rest at white with nothing owed", sep);
                bp4_free(&S3); bp_masks_free(&m);
            }
            printf("e3: after two arrivals the record is %d with the shared counter (the owed frames were replaced) and %d with its own (+%d: they were paid)\n", fin[0], fin[1], fin[1] - fin[0]);
            if (fin[1] - fin[0] != 3) FAIL("e3: the owed payback is 3 white frames: record %d vs %d", fin[1], fin[0]);
        }
        /* e4. hammer_sat */
        for (int M = 0; M < 2; M++) {
            const int HS = 3;
            bp4_state S4;
            bp_masks m;
            epd_stag_par p = par(2);
            p.hsat = M ? HS : 0;
            if (start(&S4) || bp_masks_make(&m, &p)) exit(2);
            memcpy(S4.dm, S4.tb, BP_NW * 4);                       /* (every pixel driven in the run) */
            const int BX = 700, BY = 300;
            long wrongmid = 0, resume = 0;
            for (int f = 0; f < 2 * 80; f++) {
                if (f == 2 * 40) for (int y = BY; y < BY + 40; y++) for (int x = BX; x < BX + 64; x++) s_set(S4.tb, PXO(x, y), PXS(x), 0);
                if (f == 2 * 40 + 8) for (int y = BY; y < BY + 40; y++) for (int x = BX; x < BX + 64; x++) s_set(S4.tb, PXO(x, y), PXS(x), 1);
                bp4_rows(&S4, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
                if (M && f == 2 * 30) {                            /* the count stands at M everywhere, except in the pixels not yet at rest */
                    for (int y = 0; y < EPD_H; y += 3) for (int x = 0; x < EPD_W; x += 5) if (sat_of(&S4, x, y) != HS) wrongmid++;
                }
                if (M && f == 2 * 40 + 3) {                        /* the block was hit by an arrival: its count started again */
                    for (int y = BY; y < BY + 40; y++) for (int x = BX; x < BX + 64; x++) if (sat_of(&S4, x, y) != 0 && sat_of(&S4, x, y) != 1) resume++;
                }
            }
            long atm = 0, tot = 0, blk = 0;
            for (int y = 0; y < EPD_H; y += 3)
                for (int x = 0; x < EPD_W; x += 5) { tot++; atm += sat_of(&S4, x, y) == HS; }
            for (int y = BY; y < BY + 40; y++) for (int x = BX; x < BX + 64; x++) blk += sat_of(&S4, x, y) == HS;
            long dcsum = 0, dcmax = 0;
            for (int y = 0; y < EPD_H; y += 3) for (int x = 0; x < EPD_W; x += 5) if (!(x >= BX && x < BX + 64 && y >= BY && y < BY + 40)) { int d = full_dc(&S4, x, y, 0); dcsum += d; if (d > dcmax) dcmax = d; }
            printf("e4: hammer_sat=%d: %ld of %ld sampled px at count %d at the end; the block after its arrivals: %ld of %d; the record of the rest: max %ld (a pixel pulsed %ld times at most)\n",
                   p.hsat, atm, tot, HS, blk, 40 * 64, dcmax, dcmax);
            if (M) {
                if (atm != tot || blk != 40 * 64) FAIL("e4: the count did not stand at %d everywhere at the end", HS);
                if (wrongmid) FAIL("e4: %ld pixels had not saturated after 30 cycles", wrongmid);
                if (resume) FAIL("e4: %ld pixels of the arrived block kept their old count", resume);
                if (dcmax != HS) FAIL("e4: a pixel got %ld pulses, not %d (the record counts +1 a white pulse)", dcmax, HS);
            } else if (dcmax <= HS) FAIL("e4: without the knob the pulses went on: max %ld", dcmax);
            (void)dcsum;
            bp4_free(&S4); bp_masks_free(&m);
        }
        /* e5. the knobs on a scroll: the levels at the end are the targets, and the knobs off equal the frozen frames (a above) */
        {
            const struct { const char *n; int wide, rest, sep, sat; } kc[] = { { "dc_wide", 1, 0, 0, 0 }, { "dc_pay_rest=3", 0, 3, 0, 0 }, { "dc_pay_sep", 0, 0, 1, 0 },
                                                                              { "hammer_sat=3", 0, 0, 0, 3 }, { "all (wide, rest 2, sep, sat 2)", 1, 2, 1, 2 } };
            uint64_t hf0 = 0xcbf29ce484222325ULL;
            for (int k = -1; k < 5; k++) {
                bp4_state S5;
                bp_masks m;
                epd_stag_par p = par(8);
                if (k >= 0) { p.dcwide = kc[k].wide; p.payrest = kc[k].rest; p.paysep = kc[k].sep; p.hsat = kc[k].sat; }
                uint64_t h = 0xcbf29ce484222325ULL;
                if (start(&S5) || bp_masks_make(&m, &p)) exit(2);
                for (int f = 0; f < 2 * (SC + REST); f++) {
                    if (f % 2 == 0 && f / 2 < SC) set_tb(&S5, 5 * (f / 2));
                    bp4_rows(&S5, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
                    h = fnv(h, W1, sizeof W1);
                }
                long dif = 0;
                for (size_t o = 0; o < BP_NW; o++) dif += __builtin_popcount(S5.lw[o] ^ S5.tb[o]);
                long owed = 0;
                for (size_t o = 0; o < BP_NW; o++) owed += __builtin_popcount(S5.ow[0][o] | S5.ow[1][o] | S5.pw[0][o] | S5.pw[1][o] | S5.op[0][o] | S5.op[1][o] | S5.op[2][o] | S5.op[3][o]);
                if (k < 0) hf0 = h;
                printf("e5: scroll with hammer_idle=8%s%s: frames %s the knobs' off frames; %ld px short of their target, %ld with frames owed at the end\n", k >= 0 ? " + " : "", k >= 0 ? kc[k].n : "",
                       h == hf0 ? "==" : "differ from", dif, owed);
                if (dif || owed) FAIL("e5: the run did not come to rest on its targets");
                if ((k == 0 || k == 2) && h != hf0) FAIL("e5: %s alone changed the scroll's frames (nothing in it owes or pays more than 127)", kc[k].n);
                bp4_free(&S5); bp_masks_free(&m);
            }
        }
    }
    /* the time of a frame on the scroll: the rule off and on (this host, one thread) */
    for (int hi = 0; hi < 5; hi++) {
        int N = hi == 0 ? 0 : hi == 1 ? 8 : hi == 2 ? 3 : 8;
        bp4_state S;
        bp_masks m;
        epd_stag_par p = par(N);
        if (hi == 3) p.dcwide = 1, p.payrest = 3, p.paysep = 1, p.hsat = 3;           /* (all four knobs) */
        if (hi == 4) p.dcwide = 1;
        if (start(&S) || bp_masks_make(&m, &p)) exit(2);
        double t = 0, ts = 0;
        int ns = 0, nr = 0;
        for (int f = 0; f < 2 * (SC + REST); f++) {
            if (f % 2 == 0 && f / 2 < SC) set_tb(&S, 5 * (f / 2));
            double t0 = now_s();
            bp4_rows(&S, &m, &p, bp4_vm(&p), (uint32_t)f, TPL, W1, 0, EPD_H);
            double d = now_s() - t0;
            if (f < 2 * SC) { t += d; ns++; } else { ts += d; nr++; }
        }
        printf("time a frame, hammer_idle=%d%s: scroll %.2f ms, resting %.2f ms\n", N, hi == 3 ? " + dc_wide dc_pay_rest=3 dc_pay_sep hammer_sat=3" : hi == 4 ? " + dc_wide" : "", 1e3 * t / ns, 1e3 * ts / nr);
        bp4_free(&S); bp_masks_free(&m);
    }
#endif
    printf(fails ? "epd-hammer-idle: FAILED\n" : "epd-hammer-idle: ok\n");
    return fails != 0;
}
