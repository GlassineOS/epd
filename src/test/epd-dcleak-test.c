/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The DC record's second half: the leak (dc_leak), the idle payback (dc_pay_idle) and the melt's two-way payback are
 * in epd-meltrail-test. Here: the leak decays by the elapsed time exactly (|dc| * 2^(-dt / half-life), Q16, truncated
 * toward 0), lazily per row, and not at all with dc_leak 0; the idle payback pays min(debt, cap) frames into the rail
 * a resting pixel is at, where the rail pays it (white rail: black-ward debt, black rail: white-ward), debts under min(3, cap)
 * and greys and the wrong sign are left, nothing is visible (every level is the same afterwards), and the engine must be
 * idle. Run in the three claim states (GLASSINE_CLAIM_STATE) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../epd-engine.h"

extern int epd_dc_leak, epd_dc_pay_idle;

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL " __VA_ARGS__); printf("\n"); } else { printf("ok   " __VA_ARGS__); printf("\n"); } } while (0)
static uint8_t img[EPD_W * EPD_H];
static uint8_t *wbfdata;
static long wbfn;

static epd_engine *mk(void)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, wbfdata, wbfn, 28)) exit(2);
    epd_set_content(e, img, EPD_W);
    return e;
}
static int drain(epd_engine *e)
{
    int n = 0;
    uint32_t words[EPD_WORDS];
    int dirty[2] = { EPD_LINES, 0 };
    memcpy(words, e->tpl, sizeof words);
    while (epd_schedule(e) || !epd_idle(e)) { epd_render(e, words, dirty); epd_advance(e, NULL, NULL); n++; }
    return n;
}

/* a page: white, black text stripes (x / 4 odd) in rows 100..299, a grey band in rows 300..339 */
static void page(epd_engine *e)
{
    memset(img, 255, sizeof img);
    for (int y = 100; y < 300; y++) for (int x = 0; x < EPD_W; x++) img[(size_t)y * EPD_W + x] = (x / 4) & 1 ? 0 : 255;
    for (int y = 300; y < 340; y++) for (int x = 0; x < EPD_W; x++) img[(size_t)y * EPD_W + x] = 136;
    epd_submit(e, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 1);
    drain(e);
}
/* (a stand-in for the stream's lines_busy: rows 95..99 are armed lanes) */
static int held_rows(void *ctx, epd_rect r, int exact, epd_rect *c) { (void)ctx; (void)exact; (void)c; return r.y >= 95 && r.y < 100 ? 2 : 0; }
static int dcpat(int x, int y) { return ((x * 7 + y * 3) % 31) - 15; }

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, 2); wbfn = ftell(f); rewind(f);
    wbfdata = malloc(wbfn); if (fread(wbfdata, 1, wbfn, f) != (size_t)wbfn) return 2; fclose(f);

    epd_dc_leak = 0; epd_dc_pay_idle = 0;      /* (the shipped defaults are 20 / 4: the page's own drive must not leak; each part sets its own) */
    /* leak: off = no change; half-life 10 s */
    {
        epd_engine *e = mk();
        page(e);
        for (int y = 90; y < 110; y++) for (int x = 0; x < EPD_W; x++) epd_px_put(e, (size_t)y * EPD_W + x, EPD_F_DC, 0, 0, 0, 0, dcpat(x, y), 0);
        static int16_t far[10 * EPD_W];
        for (int y = 200; y < 210; y++) for (int x = 0; x < EPD_W; x++) far[(y - 200) * EPD_W + x] = (int16_t)epd_px_dc(e, (size_t)y * EPD_W + x);
        epd_leak_now_ms = 1000;
        epd_dc_leak = 0;
        epd_dc_leak_rows(e, 90, 110);
        epd_leak_now_ms = 11000;
        epd_dc_leak_rows(e, 90, 110);
        int bad = 0;
        for (int y = 90; y < 110; y++) for (int x = 0; x < EPD_W; x++) bad += epd_px_dc(e, (size_t)y * EPD_W + x) != dcpat(x, y);
        CHECK(!bad, "dc_leak 0: the record is untouched (%d off)", bad);
        epd_dc_leak = 10;
        epd_leak_now_ms = 20000;
        epd_dc_leak_rows(e, 90, 110);                /* (first sight: stamped) */
        bad = 0;
        for (int y = 90; y < 110; y++) for (int x = 0; x < EPD_W; x++) bad += epd_px_dc(e, (size_t)y * EPD_W + x) != dcpat(x, y);
        CHECK(!bad, "dc_leak 10: the first call only stamps the rows (%d off)", bad);
        epd_leak_now_ms = 30000;                      /* one half-life later */
        epd_dc_leak_rows(e, 90, 110);
        bad = 0;
        for (int y = 90; y < 110; y++) for (int x = 0; x < EPD_W; x++) {
            int d = dcpat(x, y), a = abs(d), want = (int)(((uint32_t)a * 32768u) >> 16);
            bad += epd_px_dc(e, (size_t)y * EPD_W + x) != (d < 0 ? -want : want);
        }
        CHECK(!bad, "dc_leak 10: after one half-life every record is halved, truncated toward 0 (%d off)", bad);
        epd_leak_now_ms = 30500;                      /* under half-life / 16: nothing */
        epd_dc_leak_rows(e, 90, 110);
        int again = 0;
        for (int y = 90; y < 110; y++) for (int x = 0; x < EPD_W; x++) {
            int d = dcpat(x, y), a = abs(d), want = (int)(((uint32_t)a * 32768u) >> 16);
            again += epd_px_dc(e, (size_t)y * EPD_W + x) != (d < 0 ? -want : want);
        }
        CHECK(!again, "a row seen again within half-life / 16 is left (%d off)", again);
        epd_leak_now_ms = 35500;                      /* 5 s since the row's last visit: 2^-0.5 */
        epd_dc_leak_rows(e, 90, 110);
        const uint32_t fq = epd_leak_factor(5000, 10);
        CHECK(epd_leak_factor(10000, 10) == 32768 && epd_leak_factor(20000, 10) == 16384 && epd_leak_factor(0, 10) == 65535 && fq >= 46339 && fq <= 46341, "the Q16 factor: one half-life 32768, two 16384, half a half-life %u (46340.95)", fq);
        bad = 0;
        for (int y = 90; y < 110; y++) for (int x = 0; x < EPD_W; x++) {
            int d = dcpat(x, y), a = abs(d), h = (int)(((uint32_t)a * 32768u) >> 16), want = (int)(((uint32_t)h * fq) >> 16);
            bad += epd_px_dc(e, (size_t)y * EPD_W + x) != (d < 0 ? -want : want);
        }
        CHECK(!bad, "dc_leak 10: 5 s later the record is scaled by 2^-0.5 (Q16 %u) (%d off)", fq, bad);
        bad = 0;
        for (int y = 200; y < 210; y++) for (int x = 0; x < EPD_W; x++) bad += epd_px_dc(e, (size_t)y * EPD_W + x) != far[(y - 200) * EPD_W + x];
        CHECK(!bad, "rows not asked for are not touched (%d off)", bad);
        /* rows the lanes hold (lines_busy: 2) are left as they are and not stamped; the visit after the hand-back
         * decays them by the whole time (the stagger's copy of the record is the lanes' while they hold the line) */
        e->lines_busy = held_rows; e->lines_busy_ctx = NULL;
        int before[20];
        for (int y = 90; y < 110; y++) before[y - 90] = epd_px_dc(e, (size_t)y * EPD_W + 7);
        epd_leak_now_ms = 55500;
        epd_dc_leak_rows(e, 90, 110);
        bad = 0;
        for (int y = 90; y < 110; y++) {
            const int held = y >= 95 && y < 100, d = epd_px_dc(e, (size_t)y * EPD_W + 7);
            bad += held ? d != before[y - 90] : (d != before[y - 90] && before[y - 90] == 0);
            bad += !held && abs(d) > abs(before[y - 90]);
        }
        CHECK(!bad, "dc_leak 10: rows the lanes hold keep their record (%d off)", bad);
        e->lines_busy = NULL;
        epd_leak_now_ms = 55600;
        epd_dc_leak_rows(e, 90, 110);                /* (the hand-back: caught up by the whole 20 s) */
        bad = 0;
        for (int y = 95; y < 100; y++) {
            const int a = abs(before[y - 90]), want = (int)(((uint32_t)a * epd_leak_factor(20100, 10)) >> 16);
            bad += abs(epd_px_dc(e, (size_t)y * EPD_W + 7)) != want;
        }
        CHECK(!bad, "dc_leak 10: after the hand-back a held row is decayed by the whole time (%d off)", bad);
        epd_leak_now_ms = 0; epd_dc_leak = 0;
        epd_free(e); free(e);
    }

    /* idle payback */
    for (int cap = 1; cap <= 16; cap *= 4) {
        epd_engine *e = mk();
        page(e);
        static uint8_t lv0[EPD_W * 260];
        for (int y = 80; y < 340; y++) for (int x = 0; x < EPD_W; x++) {
            size_t i = (size_t)y * EPD_W + x;
            lv0[(y - 80) * EPD_W + x] = (uint8_t)epd_px_level(e, i);
            epd_px_put(e, i, EPD_F_DC, 0, 0, 0, 0, dcpat(x, y), 0);
        }
        CHECK(epd_idle_pay(e, 80, 340, 0) == 0 && e->nrun == 0, "cap 0 pays nothing");
        long n = epd_idle_pay(e, 80, 340, cap);
        int frames = drain(e), bad = 0, lvbad = 0, paid = 0, wrongsign = 0, small = 0, grey = 0, kmax = 0;
        for (int y = 80; y < 340; y++) for (int x = 0; x < EPD_W; x++) {
            size_t i = (size_t)y * EPD_W + x;
            const int d = dcpat(x, y), lv = lv0[(y - 80) * EPD_W + x], now = epd_px_dc(e, i);
            lvbad += epd_px_level(e, i) != lv;
            int want = d;
            const int thr = cap < 3 ? cap : 3;
            if (lv == 0 && d >= thr) want = d - (d < cap ? d : cap);              /* black rail pays white-ward debt, less the class ladder */
            else if (lv == 30 && d <= -thr) want = d + (-d < cap ? -d : cap);
            if (want != d) {
                /* (the class is the largest of 1, 2, 4 .. cap within min(debt, cap)) */
                int w = (d < 0 ? -d : d), w2 = w < cap ? w : cap, k = 0;
                for (int c = 1; c < cap; c *= 2) if (c <= w2) k = c;
                if (cap <= w2) k = cap;
                want = d + (lv == 0 ? -k : k);
                paid++;
                if (k > kmax) kmax = k;
            } else if (lv != 0 && lv != 30) grey++;
            else if ((lv == 0 && d < 0) || (lv == 30 && d > 0)) wrongsign++;
            else if (d > -thr && d < thr) small++;
            bad += now != want;
        }
        CHECK(!bad, "idle payback cap %d: each rail pixel pays the class of min(debt, cap) into its own rail, nothing else moves the record (%d off, %ld pixels, %d paid)", cap, bad, n, paid);
        CHECK(!lvbad, "idle payback cap %d: no level changes: invisible (%d)", cap, lvbad);
        CHECK(n == paid && paid > 0 && frames == 1 + kmax, "idle payback cap %d: %d pixels in the runs, %d frames (the base 1 and the largest class %d)", cap, paid, frames, kmax);
        printf("     left: wrong sign %d, small %d, grey %d\n", wrongsign, small, grey);
        CHECK(epd_idle(e), "idle again after the visit");
        /* a busy engine pays nothing */
        epd_submit(e, (epd_rect){ 0, 0, 64, 64 }, EPD_DU, 0);
        CHECK(epd_idle_pay(e, 80, 340, cap) == 0, "a busy engine (a pending update) pays nothing");
        drain(e);
        epd_free(e); free(e);
    }
    return fails != 0;
}
