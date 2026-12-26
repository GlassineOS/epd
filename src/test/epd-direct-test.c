/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The direct variants (EPD_MODE_DIRECT) a calm paint uses under settle=melt, on the frames the engine renders: from a
 * grey picture to its black/white dots no pixel is driven away from its dot, and from the dots to another grey
 * picture no white dot goes to black on its way to a grey; every pixel ends on its content, what did not change is
 * not driven. The plain modes do both (the premise: the WBF's DU drives a grey to black before white).
 *   epd-direct-test WBF */
#include "epd-engine.h"
#include "epd-test-pin.h"
#include "epd-melt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL " __VA_ARGS__); printf("\n"); } else { printf("ok   " __VA_ARGS__); printf("\n"); } } while (0)
static uint8_t img[EPD_W * EPD_H], lev[EPD_NPX], tmp[EPD_NPX], from[EPD_NPX];
static uint32_t words[EPD_WORDS];
#define BX 96
#define BY 100
#define BW 160
#define BH 64

static int phase_at(const uint32_t *w, int x, int y)
{
    size_t wo = (size_t)(EPD_DATA0 / EPD_LINE + EPD_H - 1 - y) * EPD_LINE + EPD_DATA0 % EPD_LINE + x / 8;
    return (int)((w[wo] >> (14 - 2 * (x % 8))) & 3);
}

static uint8_t grey_of(int level) { return (uint8_t)(255 - 17 * (30 - level) / 2); }
static int lv_a(int x) { return ((x - BX) / 10) * 2; }                  /* 16 bands, every level */
static int lv_b(int x, int y) { return (y - BY) % 4 ? (lv_a(x) + 10) % 32 : lv_a(x); }
static int dot(int x, int y, int l) { return l == 0 ? 0 : l == 30 ? 255 : ((x * 37 + y * 101 + (x ^ y) * 13) & 31) < l ? 255 : 0; }

static int black[BW * BH], white[BW * BH];                              /* drive frames per pixel of the last drain */
static int drain(epd_engine *e)
{
    int n = 0, dirty[2] = { EPD_LINES, 0 };
    memset(black, 0, sizeof black); memset(white, 0, sizeof white);
    epd_state_get(e, from, NULL, NULL, NULL, NULL, NULL);
    while (epd_schedule(e) || !epd_idle(e)) {
        epd_render(e, words, dirty);
        for (int y = 0; y < BH; y++)
            for (int x = 0; x < BW; x++) {
                int p = phase_at(words, BX + x, BY + y);
                black[y * BW + x] += p == 1; white[y * BW + x] += p == 2;
            }
        epd_advance(e, NULL, NULL);
        n++;
    }
    epd_state_get(e, lev, NULL, NULL, NULL, NULL, NULL);
    return n;
}
#define EACH for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++)
#define AT(a) a[(size_t)(BY + y) * EPD_W + BX + x]

static void run(const uint8_t *wbf, long n, int direct)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, wbf, n, 24)) exit(2);
    epd_set_content(e, img, EPD_W);
    memcpy(words, e->tpl, sizeof words);
    const epd_rect all = { 0, 0, EPD_W, EPD_H }, r = { BX, BY, BW, BH };
    const int d = direct ? EPD_MODE_DIRECT : 0;
    const char *nm = direct ? "direct" : "plain";
    memset(img, 255, sizeof img);
    EACH AT(img) = grey_of(lv_a(BX + x));
    epd_submit(e, all, EPD_GC16, 1); drain(e);
    /* the dots of the new picture, where it changes */
    EACH if (lv_b(BX + x, BY + y) != lv_a(BX + x)) AT(img) = (uint8_t)dot(x, y, lv_b(BX + x, BY + y));
    epd_submit(e, r, EPD_DU | d, 0);
    int fr = drain(e);
    long away = 0, off = 0, moved = 0, still = 0;
    EACH {
        const int i = y * BW + x, to = AT(img) == 255 ? 30 : AT(img) == 0 ? 0 : -1;
        if (lv_b(BX + x, BY + y) == lv_a(BX + x)) { still++; moved += black[i] || white[i]; continue; }
        away += to == 30 ? black[i] > 0 : white[i] > 0;
        off += AT(lev) != to;
    }
    if (direct) CHECK(!away && !off, "direct dots: %ld pixels driven away from their dot, %ld not on it (%d frames)", away, off, fr);
    else {                              /* (a synthetic waveform's DU may be direct: only a real one shows the premise) */
        printf("note plain DU: %ld pixels driven away from their dot\n", away);
        CHECK(!off, "plain DU: %ld pixels not on their dot", off);
    }
    CHECK(still && !moved, "%s dots: %ld of %ld unchanged pixels driven", nm, moved, still);
    /* the greys of the new picture from there */
    EACH AT(img) = grey_of(lv_b(BX + x, BY + y));
    epd_submit_runend(e, r, EPD_MODE_A2LEN(EPD_MELT, 4) | d, 2);
    drain(e);
    long dips = 0, w = 0; off = moved = 0;
    EACH {
        const int i = y * BW + x, to = lv_b(BX + x, BY + y);
        off += AT(lev) != to;
        if (to == lv_a(BX + x)) { moved += black[i] || white[i]; continue; }
        /* a white dot at black on the way: as many black frames as the own curve needs for the darkest level, and up again */
        if (AT(from) == 30 && to > 0 && to <= EPD_MELT_DARK_MAX) { w++; dips += white[i] > 0 && black[i] >= EPD_MELT_NMAX; }
    }
    CHECK(!off && !moved, "%s melt: %ld pixels off their grey, %ld unchanged ones driven", nm, off, moved);
    if (direct) CHECK(w && !dips, "direct melt: %ld of %ld dark greys went from white to black and back", dips, w);
    else CHECK(dips > 0, "plain melt: %ld of %ld dark greys went from white to black and back (the premise)", dips, w);
    epd_free(e); free(e);
}

int main(int argc, char **argv)
{
    static uint8_t wbf[1 << 20];
    FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;
    if (!f) { fprintf(stderr, "usage: epd-direct-test WBF\n"); return 2; }
    long n = (long)fread(wbf, 1, sizeof wbf, f);
    fclose(f);
    run(wbf, n, 0);
    run(wbf, n, 1);
    printf("epd-direct: %s (%d failures)\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
