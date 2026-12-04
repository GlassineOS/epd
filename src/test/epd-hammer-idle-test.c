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
    /* the time of a frame on the scroll: the rule off and on (this host, one thread) */
    for (int hi = 0; hi < 3; hi++) {
        int N = hi == 0 ? 0 : hi == 1 ? 8 : 3;
        bp4_state S;
        bp_masks m;
        epd_stag_par p = par(N);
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
        printf("time a frame, hammer_idle=%d: scroll %.2f ms, resting %.2f ms\n", N, 1e3 * t / ns, 1e3 * ts / nr);
        bp4_free(&S); bp_masks_free(&m);
    }
#endif
    printf(fails ? "epd-hammer-idle: FAILED\n" : "epd-hammer-idle: ok\n");
    return fails != 0;
}
