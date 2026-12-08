/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-pay-test — the DC payback in a GC16's black phase (epd-engine.c pay_pass:
 * dc_pay_run for a partial GC16 or an area flash, dc_pay_full for a full-panel one).
 *
 *   epd-pay-test WBF            the convergence and structure tests
 *   epd-pay-test WBF hash       one line "pay-hash <fnv>" of every drive frame of a fixed scenario
 *                               with payback on (run.sh compares the arrays' state and the packed one)
 *   epd-pay-test WBF off        the same scenario with payback off: its hash is the frozen one of
 *                               the engine before the payback (the bytes "today's" drive frames have)
 *   epd-pay-test WBF grey SHAKE NOSAME
 *                               grey targets, on the two shaking GC16 waveforms of gen-test-wbf.py
 *                               (shake: every transition has the black stretch; shake-nosame: not
 *                               the same-level ones, no drive at all there)
 *
 * The DC record's file (epd_dc_save / epd_dc_load, the daemon's reexec) is checked in the plain run.
 *
 * The white-ward surplus the stagger's hammer leaves is written into the record (epd_px_put):
 * the stagger is another test's. Two engines run in lockstep, one with payback off (the
 * reference), one on; per round the extra frames of the update, the per pixel structure of the runs
 * (the reference's frames with k black frames inserted, zero frames after) and the final levels
 * are checked, and the record must reach 0 within the ladder's rounds. */
#include "epd-engine.h"
#include "epd-test-pin.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../epd-bp4.h"

static const unsigned long long FROZEN_ON = 0x5c83c8d235e46182ull;    /* hash of the scenario's frames with payback 12 / 48 on the engine before dc_pay_flash and EPD_MELT */
static const unsigned long long FROZEN_OFF = 0x59a43f879e82326cull;   /* hash of the scenario's frames on the engine before the payback */
extern int epd_dc_pay_run __attribute__((weak));
extern int epd_dc_pay_full __attribute__((weak));
extern int epd_dc_pay_sleep __attribute__((weak));
extern int epd_dc_pay_flash __attribute__((weak));
static void pay_set(int run, int full) { if (&epd_dc_pay_run) { epd_dc_pay_run = run; epd_dc_pay_full = full; } }

static uint8_t img[EPD_W * EPD_H];
static uint32_t words[EPD_WORDS];
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL " __VA_ARGS__); printf("\n"); } else { printf("ok   " __VA_ARGS__); printf("\n"); } } while (0)

static uint8_t *wbfdata;
static long wbfn;
static epd_engine *mk(void)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, wbfdata, wbfn, 24)) { fprintf(stderr, "bad waveform\n"); exit(2); }
    epd_set_content(e, img, EPD_W);
    return e;
}
static unsigned long long fnv(unsigned long long h, const void *p, size_t n)
{
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 0x100000001b3ull; }
    return h;
}
static void fill(uint8_t v) { memset(img, v, sizeof img); }

/* frames until idle (rendered, and hashed when h) */
static int drain(epd_engine *e, unsigned long long *h)
{
    int n = 0, dirty[2] = { EPD_LINES, 0 };
    static int init;
    if (h && !init) { memcpy(words, e->tpl, sizeof words); init = 1; }
    while (epd_schedule(e) || !epd_idle(e)) {
        if (h) { epd_render(e, words, dirty); *h = fnv(*h, words, sizeof words); }
        epd_advance(e, NULL, NULL);
        n++;
    }
    return n;
}
static void set_dc(epd_engine *e, int (*f)(int x, int y))
{
    for (int y = 0; y < EPD_H; y++) for (int x = 0; x < EPD_W; x++) epd_px_put(e, (size_t)y * EPD_W + x, EPD_F_DC, 0, 0, 0, 0, f(x, y), 0);
}
static int flat130(int x, int y) { (void)x; (void)y; return 130; }
static int ramp(int x, int y) { return (x * 3 + y) % 140 - 20; }

/* the fixed scenario of hash / off: a surplus ramp, white, black full, a flash of grey text, area GC16s */
static int wfull(int full, int win) { return win ? (full ? EPD_FULL_WIN + 1 : EPD_FULL_WIN) : full; }     /* (0 / 2 as a window flash sends them: 4 / 5) */
static unsigned long long scenario(epd_engine *e, int win)     /* win: the partial and area GC16s as a window flash would send them (full 4 / 5) */
{
    unsigned long long h = 0xcbf29ce484222325ull;
    uint32_t r = 12345;
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    fill(255); epd_submit(e, all, EPD_GC16, 1); drain(e, &h);
    set_dc(e, ramp);
    fill(0); epd_submit(e, all, EPD_GC16, 1); drain(e, &h);
    for (int k = 0; k < 6; k++) {
        for (int y = 200; y < 900; y++) for (int x = 300; x < 1500; x++) {
            r = r * 1664525u + 1013904223u;
            img[(size_t)y * EPD_W + x] = k & 1 ? 255 : (uint8_t)(r >> 24);
        }
        epd_state_fill(e, EPD_F_STALE, 1);
        epd_rect a = { 250, 150, 1300, 800 };
        epd_submit(e, a, EPD_GC16, wfull(k % 3 == 0 ? 2 : 0, win)); drain(e, &h);
        epd_submit(e, all, EPD_GC16, wfull(2, win)); drain(e, &h);
    }
    return h;
}

/* S1 (the run's frames, n1 of them) is S0 (n0) with k black frames inserted at g, zeros after */
static int is_variant(const uint8_t *l1, int n1, const uint8_t *l0, int n0, int i, int k)
{
    for (int g = 0; g <= n0; g++) {
        int ok = n1 >= n0 + k;
        for (int f = 0; ok && f < n1; f++) {
            int want = f < g ? l0[f * 1024 + i] & 3 : f < g + k ? 1 : f < n0 + k ? l0[(f - k) * 1024 + i] & 3 : 0;
            ok = (l1[f * 1024 + i] & 3) == want;
        }
        if (ok) return 1;
    }
    return 0;
}

/* one round of the black refresh (mode full = 1 or 2) on both engines; returns the surplus left (E1) */
static void round_check(epd_engine *E0, epd_engine *E1, int full, int cap, const char *what, int *left, long *maxd, long *nneg, int *fall)
{
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    fill(255); epd_state_fill(E0, EPD_F_STALE, 1); epd_state_fill(E1, EPD_F_STALE, 1);
    pay_set(0, 0); epd_submit(E0, all, EPD_GC16, 1); drain(E0, NULL);
    pay_set(cap, cap); epd_submit(E1, all, EPD_GC16, 1); drain(E1, NULL);
    for (size_t i = 0; i < EPD_NPX; i++) epd_px_put(E0, i, EPD_F_DC, 0, 0, 0, 0, epd_px_dc(E1, i), 0);   /* (the reference starts from the same record) */
    fill(0); epd_state_fill(E0, EPD_F_STALE, 1); epd_state_fill(E1, EPD_F_STALE, 1);
    pay_set(0, 0); epd_submit(E0, all, EPD_GC16, full); epd_schedule(E0);
    pay_set(cap, cap); epd_submit(E1, all, EPD_GC16, full); epd_schedule(E1);
    long bad = 0, paid = 0, over = 0;
    int kmax = 0;
    for (size_t i = 0; i < EPD_NPX; i++) {
        int b0 = epd_px_busy(E0, i), b1 = epd_px_busy(E1, i);
        if (!b0 != !b1) { bad++; continue; }
        if (!b0) continue;
        int k = epd_px_dc(E0, i) - epd_px_dc(E1, i);
        int idx = (epd_px_target(E1, i) << 5 | epd_px_level(E1, i)) & 1023;
        if (k < 0 || k > cap || (k && epd_px_dc(E1, i) < 0)) { over++; continue; }
        if (k > kmax) kmax = k;
        paid += k > 0;
        const epd_run *r0 = &E0->run[b0 - 1], *r1 = &E1->run[b1 - 1];
        if (!is_variant(r1->lut, r1->nframes, r0->lut, r0->nframes, idx, k)) bad++;
    }
    int n0 = 0, n1 = 0;
    { int f0 = 0; while (!epd_idle(E0) || f0 == 0) { epd_advance(E0, NULL, NULL); n0++; f0 = 1; epd_schedule(E0); } }
    { int f1 = 0; while (!epd_idle(E1) || f1 == 0) { epd_advance(E1, NULL, NULL); n1++; f1 = 1; epd_schedule(E1); } }
    long lv = 0;
    for (size_t i = 0; i < EPD_NPX; i++) lv += epd_px_level(E0, i) != epd_px_level(E1, i) || epd_px_level(E1, i) != 0;
    long mx = 0, mx0 = 0, neg = 0, pos = 0;
    for (size_t i = 0; i < EPD_NPX; i++) if (epd_px_dc(E0, i) > mx0) mx0 = epd_px_dc(E0, i);
    *fall = (int)(mx0 - 0);
    for (size_t i = 0; i < EPD_NPX; i++) {
        int d = epd_px_dc(E1, i);
        if (d > mx) mx = d;
        if (d > 0) pos++;
        if (d < -60) neg++;
    }
    CHECK(!bad && !over, "%s: every pixel's frames are its reference with <= %d black frames inserted (bad %ld, out of range %ld)", what, cap, bad, over);
    CHECK(n1 - n0 == kmax && n1 - n0 <= cap, "%s: the refresh is %d frames longer (the longest class %d, cap %d)", what, n1 - n0, kmax, cap);
    CHECK(lv == 0, "%s: every pixel ends at its no-payback level (%ld differ)", what, lv);
    printf("     %s: %ld px paid, record max %ld, %ld px > 0, %ld px < -60\n", what, paid, mx, pos, neg);
    *fall = (int)(mx0 - mx);
    *left = (int)mx; *maxd = paid; *nneg = neg;
}

static void converge(int full, int cap, const char *name)
{
    epd_engine *E0 = mk(), *E1 = mk();
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    pay_set(0, 0);
    fill(255); epd_submit(E0, all, EPD_GC16, 1); drain(E0, NULL);
    pay_set(cap, cap);
    epd_submit(E1, all, EPD_GC16, 1); drain(E1, NULL);
    set_dc(E0, flat130); set_dc(E1, flat130);
    int left = 130, rounds = 0;
    long paid, neg = 0;
    while (left > 0 && rounds < 30) {
        char w[64];
        snprintf(w, sizeof w, "%s round %d", name, rounds + 1);
        int fall;
        round_check(E0, E1, full, cap, w, &left, &paid, &neg, &fall);
        CHECK(fall <= cap && fall > 0, "%s: against the reference the record is %d lower (0 < fall <= cap %d), now %d", w, fall, cap, left);
        rounds++;
    }
    int lim = (130 + cap - 1) / cap + 3;
    CHECK(left == 0 && rounds <= lim, "%s: the surplus is 0 after %d rounds (limit %d)", name, rounds, lim);
    epd_free(E0); epd_free(E1); free(E0); free(E1);
}

/* ---- the DC record's file: a record saved and loaded into a fresh engine is the same bit for bit ---- */
static int dcrec_val(int x, int y)
{
    uint32_t h = (uint32_t)x * 2654435761u ^ (uint32_t)y * 40503u;
    h ^= h >> 13; h *= 0x5bd1e995u; h ^= h >> 15;
    int r = (int)(h % 1000);
    return r < 400 ? 0 : r < 700 ? (int)(h >> 10) % 255 - 127 : r < 800 ? 127 : r < 900 ? -127 : (int)(h >> 8) % 30001 - 15000;   /* (the bp4's range, its rails, and beyond) */
}

static void dcrec(const char *dir)
{
    char path[512];
    snprintf(path, sizeof path, "%s/pay-test.levels.dc", dir);
    unlink(path);
    epd_engine *A = mk(), *B = mk();
    set_dc(A, dcrec_val);
    CHECK(epd_dc_save(A, path) == 0, "dc record: saved");
    CHECK(epd_dc_load(B, path) == 0, "dc record: loaded into a fresh engine");
    long bad = 0, bad_o = 0;
    for (size_t i = 0; i < EPD_NPX; i++) {
        bad += epd_px_dc(A, i) != epd_px_dc(B, i);
        bad_o += epd_px_level(B, i) != epd_px_level(A, i) || epd_px_target(B, i) != epd_px_target(A, i) || epd_px_busy(B, i) || epd_px_stale(B, i) != epd_px_stale(A, i);
    }
    CHECK(!bad, "dc record: the record is the same in every pixel (%ld differ)", bad);
    CHECK(!bad_o, "dc record: nothing else of the state was touched (%ld differ)", bad_o);
    if (A->pk && B->pk) {               /* the packed state's cold word: the GPU's, the stagger's D, dc in its high half */
        long bw = 0;
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) bw += A->pk->D[(size_t)y * EPD_PK_S + x] != B->pk->D[(size_t)y * EPD_PK_S + x];
        CHECK(!bw, "dc record: the cold words D are equal (%ld differ)", bw);
    }
    /* the CPU bit planes: a lane armed from the restored D has the planes of one armed from the original
     * (arm takes dc clamped to +-127), and the planes read back are what the record says */
    {
        static uint32_t DA[(size_t)EPD_PK_S * EPD_H], DB[(size_t)EPD_PK_S * EPD_H];
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) {
                size_t i = (size_t)y * EPD_W + x, q = (size_t)y * EPD_PK_S + x;
                DA[q] = epd_stag_cold(epd_px_level(A, i), epd_px_op(A, i), epd_px_stale(A, i), epd_px_dc(A, i));
                DB[q] = epd_stag_cold(epd_px_level(B, i), epd_px_op(B, i), epd_px_stale(B, i), epd_px_dc(B, i));
            }
        bp4_state SA, SB;
        epd_stag_par par = { 0 };
        par.R = 8;
        if (bp4_alloc(&SA) || bp4_alloc(&SB)) { printf("no memory\n"); exit(2); }
        for (int y = 0; y < EPD_H; y++)
            for (int k = 0; k < BP_NK; k++) {
                uint32_t all = k == BP_NK - 1 ? 0xFFFF0000u : 0xFFFFFFFFu;
                bp4_lane_arm(&SA, &par, (size_t)y * BP_NK + k, y, k, all, DA);
                bp4_lane_arm(&SB, &par, (size_t)y * BP_NK + k, y, k, all, DB);
            }
        long bp = 0, bv = 0;
        for (int i = 0; i < 8; i++) bp += memcmp(SA.dc[i], SB.dc[i], BP_NW * 4) != 0;
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) {
                size_t o = (size_t)y * BP_NK + x / 32;
                int sh = 31 - x % 32, dc = 0, want = epd_px_dc(B, (size_t)y * EPD_W + x);
                for (int i = 0; i < 8; i++) dc |= (int)((SB.dc[i][o] >> sh) & 1) << i;
                want = want > 127 ? 127 : want < -127 ? -127 : want;
                bv += (int)(int8_t)dc != want;
            }
        CHECK(!bp, "dc record: the bit planes dc[8] armed from the restored record equal the original's (%ld planes differ)", bp);
        CHECK(!bv, "dc record: and hold the record clamped to +-127 (%ld pixels differ)", bv);
        bp4_free(&SA); bp4_free(&SB);
    }
    /* dc_wide: the planes hold the whole 16-bit record (the file's format is unchanged: int16 a pixel), an arm and an evict
     * round trip give the same cold word back, and the record the file holds is what the planes hold */
    {
        static uint32_t DA[(size_t)EPD_PK_S * EPD_H], DO[(size_t)EPD_PK_S * EPD_H];
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) {
                size_t i = (size_t)y * EPD_W + x;
                DA[(size_t)y * EPD_PK_S + x] = epd_stag_cold(30 * (int)(i % 2), 0, 0, epd_px_dc(B, i));
            }
        bp4_state SW;
        epd_stag_par par = { 0 };
        par.R = 8; par.dcwide = 1;
        if (bp4_alloc(&SW)) { printf("no memory\n"); exit(2); }
        for (int y = 0; y < EPD_H; y++)
            for (int k = 0; k < BP_NK; k++) {
                uint32_t all = k == BP_NK - 1 ? 0xFFFF0000u : 0xFFFFFFFFu;
                bp4_lane_arm(&SW, &par, (size_t)y * BP_NK + k, y, k, all, DA);
            }
        long bv = 0, br = 0;
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) {
                size_t o = (size_t)y * BP_NK + x / 32;
                int sh = 31 - x % 32, dc = 0;
                for (int i = 0; i < 8; i++) dc |= (int)((SW.dc[i][o] >> sh) & 1) << i | (int)((SW.dch[i][o] >> sh) & 1) << (8 + i);
                bv += (int16_t)dc != epd_px_dc(B, (size_t)y * EPD_W + x);
            }
        for (int y = 0; y < EPD_H; y++)
            for (int k = 0; k < BP_NK; k++) {
                uint32_t all = k == BP_NK - 1 ? 0xFFFF0000u : 0xFFFFFFFFu;
                bp4_lane_evict(&SW, &par, (size_t)y * BP_NK + k, y, k, all, DO);
            }
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) br += EPD_STAG_DC(DO[(size_t)y * EPD_PK_S + x]) != EPD_STAG_DC(DA[(size_t)y * EPD_PK_S + x]);
        CHECK(!bv, "dc record: with dc_wide the 16 planes hold the record as it is (%ld pixels differ)", bv);
        CHECK(!br, "dc record: with dc_wide an arm and an evict give the record back (%ld pixels differ)", br);
        bp4_free(&SW);
    }
    /* a file that is not exactly this format leaves the record alone and says so */
    epd_engine *C = mk();
    set_dc(C, flat130);
    FILE *f = fopen(path, "r+b");
    long sz = (fseek(f, 0, SEEK_END), ftell(f));
    CHECK(f && sz == 8 + (long)EPD_NPX * 2, "dc record: the file is a header and the record (%ld bytes)", sz);
    if (f) { fclose(f); if (truncate(path, sz - 2)) perror("truncate"); }
    CHECK(epd_dc_load(C, path) == -1, "dc record: a short file is refused");
    long same = 0;
    for (size_t i = 0; i < EPD_NPX; i++) same += epd_px_dc(C, i) == 130;
    CHECK(same == (long)EPD_NPX, "dc record: and the record stays as it was");
    CHECK(epd_dc_load(C, "/nonexistent-dir/none.dc") == -1, "dc record: a missing file is refused");
    unlink(path);
    epd_free(A); epd_free(B); epd_free(C); free(A); free(B); free(C);
}

/* ---- grey targets ---- */
static void grey_img(void)
{
    static const uint8_t gv[6] = { 0x30, 0x50, 0x70, 0x90, 0xb0, 0xd0 };
    for (int y = 0; y < EPD_H; y++) for (int x = 0; x < EPD_W; x++) img[(size_t)y * EPD_W + x] = gv[((x >> 3) + (y >> 3)) % 6];
}

/* a full-panel GC16 to a grey pattern with a surplus of 130 on a waveform whose GC16 shakes (every transition goes
 * through black) or not on the same-level ones; same: the pattern is on the panel already (a refresh of the same
 * greys). paid: whether every pixel gets the cap's extra black frames (else none, all counted as unpayable) */
static void grey_case(const char *name, const char *wbf, int same, int paid)
{
    FILE *f = fopen(wbf, "rb");
    if (!f) { printf("no %s\n", wbf); exit(2); }
    fseek(f, 0, 2); wbfn = ftell(f); rewind(f);
    free(wbfdata); wbfdata = malloc(wbfn);
    if (fread(wbfdata, 1, wbfn, f) != (size_t)wbfn) exit(2);
    fclose(f);
    const int cap = 48;
    epd_engine *E0 = mk(), *E1 = mk();
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    pay_set(0, 0);
    fill(255); epd_submit(E0, all, EPD_GC16, 1); drain(E0, NULL); epd_submit(E1, all, EPD_GC16, 1); drain(E1, NULL);
    if (same) { grey_img(); epd_submit(E0, all, EPD_GC16, 1); drain(E0, NULL); epd_submit(E1, all, EPD_GC16, 1); drain(E1, NULL); }
    grey_img();
    set_dc(E0, flat130); set_dc(E1, flat130);
    pay_set(0, 0); epd_submit(E0, all, EPD_GC16, 1); epd_schedule(E0);
    pay_set(cap, cap); epd_submit(E1, all, EPD_GC16, 1); epd_schedule(E1);
    long bad = 0, np = 0, nz = 0, nd = 0;
    for (size_t i = 0; i < EPD_NPX; i++) {
        int b0 = epd_px_busy(E0, i), b1 = epd_px_busy(E1, i);
        if (!b0 != !b1 || !b0) { bad++; continue; }
        int k = epd_px_dc(E0, i) - epd_px_dc(E1, i), t = epd_px_target(E1, i);
        int idx = (t << 5 | epd_px_level(E1, i)) & 1023;
        nd += t == 0 || t == 30;
        if (k == 0) nz++; else np += k == cap;
        if (k != 0 && k != cap) bad++;
        else if (!is_variant(E1->run[b1 - 1].lut, E1->run[b1 - 1].nframes, E0->run[b0 - 1].lut, E0->run[b0 - 1].nframes, idx, k)) bad++;
    }
    CHECK(!bad && !nd, "%s: every pixel's frames are its reference with 0 or %d black frames inserted (bad %ld, not grey %ld)", name, cap, bad, nd);
    if (paid) CHECK(np == (long)EPD_NPX && !E1->pay_none_grey, "%s: every grey pixel pays the cap (%ld of %zu; unpayable %llu)", name, np, EPD_NPX, (unsigned long long)E1->pay_none_grey);
    else CHECK(nz == (long)EPD_NPX && E1->pay_px == 0 && E1->pay_none_grey == EPD_NPX && !E1->pay_none_rail,
               "%s: no pixel has a stretch to pay in and all are counted so (%ld unpaid, unpayable grey %llu)", name, nz, (unsigned long long)E1->pay_none_grey);
    int n0 = drain(E0, NULL), n1 = drain(E1, NULL);
    long lv = 0;
    for (size_t i = 0; i < EPD_NPX; i++) lv += epd_px_level(E0, i) != epd_px_level(E1, i) || epd_px_level(E1, i) != epd_px_target(E1, i);
    CHECK(lv == 0, "%s: every pixel ends at its target, as without payback (%ld differ)", name, lv);
    CHECK(n1 - n0 == (paid ? cap : 0), "%s: the refresh is %d frames longer", name, n1 - n0);
    epd_free(E0); epd_free(E1); free(E0); free(E1);
}

/* the sleep screen's refresh (epd_submit full 3): the same full-panel GC16 as full 1, its payback cap dc_pay_sleep
 * instead of dc_pay_full (nobody watches it); the levels it ends at are the same */
static int sleep_run(int full, int sleepcap, int *kmax, long *paid)
{
    epd_engine *e = mk();
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    pay_set(0, 0);
    fill(255); epd_submit(e, all, EPD_GC16, 1); drain(e, NULL);
    set_dc(e, flat130);
    pay_set(4, 12); epd_dc_pay_sleep = sleepcap;
    fill(0); epd_submit(e, all, EPD_GC16, full); epd_schedule(e);
    *kmax = 0; *paid = 0;
    for (size_t i = 0; i < EPD_NPX; i++) {
        int k = 130 - epd_px_dc(e, i);
        if (k > *kmax) *kmax = k;
        *paid += k > 0;
    }
    int n = drain(e, NULL);
    long lv = 0;
    for (size_t i = 0; i < EPD_NPX; i++) lv += epd_px_level(e, i) != 0;
    CHECK(lv == 0, "sleep screen (full %d): every pixel ends black (%ld differ)", full, lv);
    epd_free(e); free(e);
    return n;
}

/* the GC16s of a window or app change (full 4 / 5): dc_pay_flash is their cap, dc_pay_run the other partials' */
static int wflash_run(int full, int runcap, int flashcap, int *kmax)
{
    epd_engine *e = mk();
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    pay_set(0, 0); epd_dc_pay_flash = 0;
    fill(255); epd_submit(e, all, EPD_GC16, 1); drain(e, NULL);
    set_dc(e, flat130);
    pay_set(runcap, 48); epd_dc_pay_flash = flashcap;
    epd_state_fill(e, EPD_F_STALE, 1);          /* (a flash drives only the stale pixels) */
    fill(0); epd_submit(e, all, EPD_GC16, full); epd_schedule(e);
    *kmax = 0;
    for (size_t i = 0; i < EPD_NPX; i++) { int k = 130 - epd_px_dc(e, i); if (k > *kmax) *kmax = k; }
    int n = drain(e, NULL);
    long lv = 0;
    for (size_t i = 0; i < EPD_NPX; i++) lv += epd_px_level(e, i) != 0;
    CHECK(lv == 0, "window flash (full %d): every pixel ends black (%ld differ)", full, lv);
    epd_free(e); free(e);
    return n;
}

int main(int c, char **v)
{
    epd_test_pin_old();      /* (the frozen hashes and the counts are of the engine before the shipped melt defaults) */
    if (c < 2) return 2;
    FILE *f = fopen(v[1], "rb"); fseek(f, 0, 2); wbfn = ftell(f); rewind(f);
    wbfdata = malloc(wbfn); if (fread(wbfdata, 1, wbfn, f) != (size_t)wbfn) return 2; fclose(f);
    if (c > 2 && (!strcmp(v[2], "hash") || !strcmp(v[2], "off"))) {
        int off = !strcmp(v[2], "off");
        epd_engine *e = mk();
        pay_set(off ? 0 : 12, off ? 0 : 48);
        unsigned long long h = scenario(e, 0);
        printf("pay-hash %016llx\n", h);
        if (off && &epd_dc_pay_run) return h != FROZEN_OFF;
        if (!off && &epd_dc_pay_flash) {
            /* the build before dc_pay_flash: the frames of full 0 / 2 are those, whatever dc_pay_flash is (it only
             * reads for full 4 / 5), and dc_pay_flash = dc_pay_run gives the same frames for 4 / 5 */
            if (h != FROZEN_ON) { printf("FAIL: the frames differ from the build before dc_pay_flash (%016llx)\n", FROZEN_ON); return 1; }
            epd_dc_pay_flash = 12;
            epd_engine *e2 = mk();
            unsigned long long h2 = scenario(e2, 1);
            if (h2 != h) { printf("FAIL: dc_pay_flash = dc_pay_run: window flashes %016llx != %016llx\n", h2, h); return 1; }
        }
        return 0;
    }
    if (c > 4 && !strcmp(v[2], "grey")) {
        grey_case("grey from white, shaking GC16", v[3], 0, 1);
        grey_case("same greys again, shaking GC16", v[3], 1, 1);
        grey_case("grey from white, no drive on the same level", v[4], 0, 1);
        grey_case("same greys again, no drive on the same level", v[4], 1, 0);
        return fails != 0;
    }
    dcrec(getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
    converge(2, 12, "run end (flash) cap 12");
    converge(1, 48, "full refresh cap 48");
    if (&epd_dc_pay_flash) {
        int k0, k4, k5, kk, kf, kb, kb5;
        wflash_run(0, 0, 0, &kb); wflash_run(EPD_FULL_WIN + 1, 0, 0, &kb5);      /* (the waveform's own net drive: nothing paid) */
        int n0 = wflash_run(0, 4, 16, &k0), n4 = wflash_run(EPD_FULL_WIN, 4, 16, &k4), n5 = wflash_run(EPD_FULL_WIN + 1, 4, 16, &k5);
        int n4b = wflash_run(EPD_FULL_WIN, 4, 4, &kk), n5b = wflash_run(EPD_FULL_WIN + 1, 4, 0, &kf);
        CHECK(k0 - kb == 4, "a partial GC16 (full 0) pays dc_pay_run (4), not dc_pay_flash (16): %d", k0 - kb);
        CHECK(k4 - kb == 16 && n4 - n0 == 12, "a window GC16 partial (full 4) pays dc_pay_flash (16): %d frames, %d more than full 0 (12)", k4 - kb, n4 - n0);
        CHECK(k5 - kb5 == 16, "a window flash (full 5) pays dc_pay_flash (16): %d", k5 - kb5);
        CHECK(kk - kb == 4 && n4b == n0, "dc_pay_flash 4 = dc_pay_run: the frames of full 0 (%d, %d frames vs %d)", kk - kb, n4b, n0);
        CHECK(kf - kb5 == 0, "dc_pay_flash 0 pays nothing in a window flash: %d (%d frames)", kf - kb5, n5b);
        (void)n5;
    }
    if (&epd_dc_pay_sleep) {
        int k1, k3, k0; long p1, p3, p0;
        int n1 = sleep_run(1, 40, &k1, &p1), n3 = sleep_run(3, 40, &k3, &p3), n0 = sleep_run(3, 0, &k0, &p0);
        CHECK(k1 - k0 == 12, "sleep: a full refresh (full 1) pays the dc_pay_full cap (12 frames over the waveform's own: %d)", k1 - k0);
        CHECK(k3 - k0 == 40, "sleep: the sleep screen's refresh (full 3) pays dc_pay_sleep (40): %d", k3 - k0);
        CHECK(n3 - n1 == 28, "sleep: and is %d frames longer than the full refresh (28)", n3 - n1);
        CHECK(n1 - n0 == 12 && p1 == p3 && p3 == p0, "sleep: dc_pay_sleep 0 pays nothing in it (refresh %d frames shorter than full 1; %ld px)", n1 - n0, p0);
    }
    /* off: no run changes (a flash with the knobs at 0 is today's) */
    { epd_engine *E1 = mk(); pay_set(0, 0); set_dc(E1, flat130); fill(255);
      epd_rect all = { 0, 0, EPD_W, EPD_H }; epd_submit(E1, all, EPD_GC16, 1); drain(E1, NULL);
      fill(0); epd_submit(E1, all, EPD_GC16, 1); epd_schedule(E1);
      CHECK(E1->pay_px == 0, "off: no pixel is given extra frames"); drain(E1, NULL); }
    return fails != 0;
}
