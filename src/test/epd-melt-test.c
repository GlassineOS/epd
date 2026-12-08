/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* EPD_MELT (DBK, the way a motion run ends): the table (epd-melt.h) is GC16's with the rail -> grey
 * cells melted; the engine drives it like an exact update: the dithered picture of an A2 run ends on
 * its content greys, the DC record counts every frame (A2 to black, melt), the cells it does not
 * change are GC16's (the same frames), and a motion step that arrives while it runs takes the pixels
 * once it has finished with them (what a GC16 does today: the engine has no pre-emption of a LUT
 * run), the rest of the picture still melting.
 *   epd-melt-test WBF   (gen-test-wbf.py's synthetic waveform: A2 10 frames, GC16 28) */
#include "epd-engine.h"
#include "epd-test-pin.h"
#include "epd-melt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern int epd_dc_pay_melt __attribute__((weak));
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL " __VA_ARGS__); printf("\n"); } else { printf("ok   " __VA_ARGS__); printf("\n"); } } while (0)
static uint8_t img[EPD_W * EPD_H];
static uint32_t words[EPD_WORDS];

static unsigned long long fnv(unsigned long long h, const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n--) h = (h ^ *b++) * 0x100000001b3ull;
    return h;
}
static int step(epd_engine *e, unsigned long long *h)
{
    int dirty[2] = { EPD_LINES, 0 };
    if (!epd_schedule(e) && epd_idle(e)) return 0;
    if (h) { epd_render(e, words, dirty); *h = fnv(*h, words, sizeof words); }
    epd_advance(e, NULL, NULL);
    return 1;
}
static int drain(epd_engine *e, unsigned long long *h)
{
    int n = 0;
    while (step(e, h)) n++;
    return n;
}

#define BX 100
#define BY 100
#define BW 160
#define BH 160
static const int lvl[4] = { 26, 22, 18, 14 };     /* the suites' bands (columns of BW / 4 px) */
static int band(int x) { return (x - BX) * 4 / BW; }
static uint8_t grey_of(int level) { return (uint8_t)(255 - 17 * (30 - level) / 2); }
/* the dithered picture of a grey: white where the pixel's threshold is below the grey */
static int dith(int x, int y, int level, int shift) { return (((x + shift) * 37 + y * 101 + ((x + shift) ^ y) * 13) & 31) < level; }

static void set_dither(int shift)
{
    for (int y = BY; y < BY + BH; y++)
        for (int x = BX; x < BX + BW; x++) img[(size_t)y * EPD_W + x] = dith(x, y, lvl[band(x)], shift) ? 255 : 0;
}
static void set_greys(void)
{
    for (int y = BY; y < BY + BH; y++)
        for (int x = BX; x < BX + BW; x++) img[(size_t)y * EPD_W + x] = grey_of(lvl[band(x)]);
}

static epd_engine *mk(const uint8_t *w, long n)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, w, n, 28)) exit(2);
    epd_set_content(e, img, EPD_W);
    return e;
}

/* the picture as an A2 run leaves it: the dither on the rails */
static void to_rails(epd_engine *e, epd_rect a, epd_rect all)
{
    memset(img, 255, sizeof img);
    epd_submit(e, all, EPD_GC16, 1); drain(e, NULL);
    set_dither(0);
    epd_submit(e, a, EPD_A2, 0); drain(e, NULL);
}

int main(int argc, char **argv)
{
    epd_test_pin_old();      /* (the frozen hashes and the counts are of the engine before the shipped melt defaults) */
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, 2); long n = ftell(f); rewind(f);
    uint8_t *w = malloc(n); if (fread(w, 1, n, f) != (size_t)n) return 2; fclose(f);
    epd_rect all = { 0, 0, EPD_W, EPD_H }, a = { BX, BY, BW, BH };
    if (&epd_dc_pay_melt) epd_dc_pay_melt = 0;      /* (the table's frames and the net drive, no payback: epd-meltrail-test) */

    /* the table: against the waveform's GC16 and A2 (the engine takes them at its temperature) */
    epd_engine *e = mk(w, n);
    int t = epd_wbf_temp_index(&e->wbf, 28), ng, na, nm;
    uint8_t *g, *a2;
    ng = epd_wbf_frames(&e->wbf, EPD_GC16, t, &g);
    na = epd_wbf_frames(&e->wbf, EPD_A2, t, &a2);
    uint8_t *tab = epd_melt_table(g, ng, a2, na, &nm);
    CHECK(tab && nm >= ng, "the table has the frames of GC16 or more (%d, GC16 %d)", nm, ng);
    int diff = 0;
    for (int i = 0; i < 1024; i++) {
        const int old = i & 31, nw = i >> 5;
        const int melt = (old == 0 || old == 30) && nw >= 2 && nw <= 28 && !(nw & 1);
        if (melt) continue;
        for (int k = 0; k < nm; k++) diff += (tab[k * 1024 + i] & 3) != (k < ng ? g[k * 1024 + i] & 3 : 0);
    }
    CHECK(!diff, "every cell but a grey target from a rail is GC16's (%d phases differ)", diff);
    /* the lengths the docs give for the synthetic waveform (A2 10 frames): light 2 / 5, dark from white a2 + count, from black count */
    static const int want[4][2] = { { 2, 5 }, { 13, 3 }, { 12, 2 }, { 11, 1 } };     /* [band][white pixel, black pixel] */
    for (int b = 0; b < 4; b++)
        for (int r = 0; r < 2; r++) {
            int c = 0;     /* (the length: up to the last drive frame; the A2's own last frame is idle) */
            for (int k = 0; k < nm; k++) if (tab[k * 1024 + (lvl[b] << 5 | (r ? 30 : 0))] & 3) c = k + 1;
            CHECK(c == want[b][r ? 0 : 1] && na == 10, "level %d from %s: %d drive frames (want %d, A2 %d frames)", lvl[b], r ? "white" : "black", c, want[b][r ? 0 : 1], na);
        }
    /* dark from white: the A2 w -> b frames first, then white frames; light from white: black frames only */
    {
        int ok = 1;
        for (int k = 0; k < 13; k++) ok &= (tab[k * 1024 + (22 << 5 | 30)] & 3) == (k < 10 ? (a2[k * 1024 + 30] & 3) : 2);
        CHECK(ok, "level 22 from white: the uncut A2 to black, then 3 white frames");
        ok = 1;
        for (int k = 0; k < 2; k++) ok &= (tab[k * 1024 + (26 << 5 | 30)] & 3) == 1;
        CHECK(ok, "level 26 from white: 2 black frames, nothing else");
    }
    free(g); free(a2); free(tab); epd_free(e); free(e);

    /* the engine: a dithered picture melts to its greys */
    e = mk(w, n);
    to_rails(e, a, all);
    int rails = 0;
    for (int y = BY; y < BY + BH; y++) for (int x = BX; x < BX + BW; x++) { int l = epd_px_level(e, (size_t)y * EPD_W + x); rails += l == 0 || l == 30; }
    CHECK(rails == BW * BH, "the A2 left every pixel of the picture on a rail");
    static int16_t dc0[BW * BH];
    static uint8_t lv0[BW * BH];
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x;
        dc0[y * BW + x] = (int16_t)epd_px_dc(e, i); lv0[y * BW + x] = (uint8_t)epd_px_level(e, i);
    }
    set_greys();
    epd_submit(e, a, EPD_MELT, 0);
    int frames = drain(e, NULL);
    int wrong = 0, dcbad = 0;
    ng = epd_wbf_frames(&e->wbf, EPD_GC16, t, &g);
    na = epd_wbf_frames(&e->wbf, EPD_A2, t, &a2);
    tab = epd_melt_table(g, ng, a2, na, &nm);
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x;
        int tg = lvl[band(BX + x)], net = 0, idx = tg << 5 | lv0[y * BW + x];
        for (int k = 0; k < nm; k++) { int ph = tab[k * 1024 + idx] & 3; net += ph == 1 ? -1 : ph == 2 ? 1 : 0; }
        wrong += epd_px_level(e, i) != tg;
        dcbad += epd_px_dc(e, i) - dc0[y * BW + x] != net;
    }
    CHECK(!wrong, "every pixel ends on its content grey (%d wrong)", wrong);
    CHECK(!dcbad, "the DC record moved by each cell's net drive: the A2 to black and the melt frames count (%d off)", dcbad);
    CHECK(frames == nm, "the run is the table's %d frames (%d)", nm, frames);
    free(g); free(a2); free(tab); epd_free(e); free(e);

    /* a motion step over part of it, 6 frames into the melt */
    e = mk(w, n);
    to_rails(e, a, all);
    set_greys();
    epd_submit(e, a, EPD_MELT, 0);
    for (int k = 0; k < 6; k++) step(e, NULL);
    epd_rect m = { BX + 40, BY + 20, 80, 100 };
    uint64_t w0 = e->wait_order + e->wait_pixel;
    for (int y = m.y; y < m.y + m.h; y++) for (int x = m.x; x < m.x + m.w; x++) img[(size_t)y * EPD_W + x] = dith(x, y, 15, 3) ? 255 : 0;
    epd_submit(e, m, EPD_A2, 0);
    drain(e, NULL);
    int bad_in = 0, bad_out = 0;
    for (int y = BY; y < BY + BH; y++) for (int x = BX; x < BX + BW; x++) {
        int in = x >= m.x && x < m.x + m.w && y >= m.y && y < m.y + m.h;
        int l = epd_px_level(e, (size_t)y * EPD_W + x), want = in ? (img[(size_t)y * EPD_W + x] ? 30 : 0) : lvl[band(x)];
        if (in) bad_in += l != want; else bad_out += l != want;
    }
    CHECK(!bad_in && !bad_out, "a motion step during the melt: its pixels take the step (%d wrong), the rest finishes the melt (%d wrong)", bad_in, bad_out);
    printf("     the step waited: %llu order / pixel waits\n", (unsigned long long)(e->wait_order + e->wait_pixel - w0));
    epd_free(e); free(e);
    return fails != 0;
}
