/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* live pen ink in greys (ink_grey, epd-greyink.h): the table, the engine (greys land on their
 * level, a pixel only darkens, overlaps and pixels still driven add only the difference, the DC
 * record counts every frame, the exact repaint starts from the grey reached) and the brush
 * (greys off: the bytes of the build before it; on: the levels, no over-darkening).
 * "Panel" here is the engine's model: frames counted out of the rendered words.
 *   epd-greyink-test WBF */
#include "epd-engine.h"
#include "epd-brush.h"
#include "epd-greyink.h"
#include "epd-test-pin.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern int epd_dc_pay_run __attribute__((weak));
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL "); } else printf("ok   "); printf(__VA_ARGS__); printf("\n"); } while (0)

/* the greys-off strokes of the build before ink_grey (its epd-brush.c, this file's off_hash) */
#define OFF_HASH 0x8bf2f4951f594c95ull

static uint8_t img[EPD_W * EPD_H];
static uint32_t words[EPD_WORDS];
#define BX 96
#define BY 100
#define BW 144
#define BH 64
#define NP (BW * BH)
static int nblack[NP], nwhite[NP];

static unsigned long long fnv(unsigned long long h, const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n--) h = (h ^ *b++) * 0x100000001b3ull;
    return h;
}

/* ---- the engine --------------------------------------------------------- */
static size_t at(int i) { return (size_t)(BY + i / BW) * EPD_W + BX + i % BW; }
/* one frame: the drive of the box's pixels counted out of the words */
static int step(epd_engine *e)
{
    int dirty[2] = { 0, EPD_LINES };
    if (!epd_schedule(e) && epd_idle(e)) return 0;
    epd_render(e, words, dirty);
    for (int i = 0; i < NP; i++) {
        int x = BX + i % BW, y = BY + i / BW;
        int ph = words[EPD_DATA0 + (size_t)(EPD_H - 1 - y) * EPD_LINE + (x >> 3)] >> (2 * (7 - (x & 7))) & 3;
        nblack[i] += ph == 1; nwhite[i] += ph == 2;
    }
    epd_advance(e, NULL, NULL);
    return 1;
}
static int drain(epd_engine *e) { int n = 0; while (step(e) && n < 1000) n++; return n; }
static void zero(void) { memset(nblack, 0, sizeof nblack); memset(nwhite, 0, sizeof nwhite); }

static uint8_t grey_of(int level) { return level == 30 ? 255 : (uint8_t)(level / 2 * 17); }
static const int set[9] = { 30, 26, 22, 16, 14, 10, 8, 6, 0 };
/* columns of 16 px, one level each */
static int column(int i) { return set[(i % BW) / 16]; }
static void paint(int (*level)(int i))
{
    for (int i = 0; i < NP; i++) img[at(i)] = grey_of(level(i));
}
static int light(int i) { int l = column(i); return l == 30 ? 30 : 26; }
static int darker(int i) { int l = column(i); return l == 30 || l == 26 ? l : l; }
/* the app's picture afterwards: by row the live grey, a lighter one, a darker one, white */
static int app(int i)
{
    int l = column(i), r = i / BW / 16;
    return r == 0 ? l : r == 1 ? (l <= 26 ? l + 4 : 30) : r == 2 ? (l >= 4 ? l - 4 : 0) : 30;
}

static epd_engine *mk(const uint8_t *w, long n)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, w, n, 24)) exit(2);
    epd_set_content(e, img, EPD_W);
    memset(img, 255, sizeof img);
    epd_submit(e, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 1);
    drain(e);
    zero();
    return e;
}
static const epd_rect BOX = { BX, BY, BW, BH };

static void engine_tests(const uint8_t *w, long n)
{
    int a2;
    {
        epd_engine *e = mk(w, n);
        uint8_t *f;
        a2 = epd_wbf_frames(&e->wbf, EPD_A2, epd_wbf_temp_index(&e->wbf, 24), &f);
        free(f); epd_free(e); free(e);
    }
    /* greys from white */
    epd_engine *e = mk(w, n);
    static int dc0[NP];
    for (int i = 0; i < NP; i++) dc0[i] = epd_px_dc(e, at(i));
    paint(column);
    epd_submit_ink(e, BOX, EPD_GREYINK, 0);
    int frames = drain(e);
    int bad = 0, badn = 0, dcbad = 0, wh = 0, st = 0;
    for (int i = 0; i < NP; i++) {
        int t = column(i), k = t == 30 ? 0 : epd_gi_n(t, a2);
        bad += epd_px_level(e, at(i)) != t;
        badn += nblack[i] != k;
        wh += nwhite[i];
        dcbad += epd_px_dc(e, at(i)) - dc0[i] != -k;
        st += t != 30 && !epd_px_stale(e, at(i));
    }
    CHECK(!bad, "greys from white end on their levels (%d pixels off)", bad);
    CHECK(!badn && !wh, "each got its black frames and no white one (%d off, %d white)", badn, wh);
    CHECK(!dcbad, "the DC record moved by exactly the frames driven (%d off)", dcbad);
    CHECK(!st, "the grey pixels are marked stale (%d not)", st);
    CHECK(frames == epd_gi_n(0, a2) + 1, "the run is as long as the table (%d frames)", frames);

    /* the same piece again: nothing to drive */
    zero();
    epd_submit_ink(e, BOX, EPD_GREYINK, 0);
    drain(e);
    for (int i = bad = 0; i < NP; i++) bad += nblack[i] + nwhite[i];
    CHECK(!bad, "the same greys again drive nothing (%d frames)", bad);
    epd_free(e); free(e);

    /* 26, then darker over it: only the difference */
    e = mk(w, n);
    paint(light); epd_submit_ink(e, BOX, EPD_GREYINK, 0); drain(e);
    paint(darker); epd_submit_ink(e, BOX, EPD_GREYINK, 0); drain(e);
    for (int i = bad = badn = 0; i < NP; i++) {
        int t = column(i), k = t == 30 ? 0 : epd_gi_n(t, a2);
        bad += epd_px_level(e, at(i)) != t;
        badn += nblack[i] != k || nwhite[i] || epd_px_dc(e, at(i)) - dc0[i] != -k;
    }
    CHECK(!bad && !badn, "darker over a grey: the levels (%d off), in all as many frames as at once (%d off)", bad, badn);
    epd_free(e); free(e);

    /* darker while the first piece is still being driven */
    for (int after = 1; after <= 3; after++) {
        e = mk(w, n);
        paint(light); epd_submit_ink(e, BOX, EPD_GREYINK, 0);
        for (int k = 0; k < after; k++) step(e);
        paint(darker); epd_submit_ink(e, BOX, EPD_GREYINK, 0);
        drain(e);
        for (int i = bad = badn = 0; i < NP; i++) {
            int t = column(i), k = t == 30 ? 0 : epd_gi_n(t, a2);
            bad += epd_px_level(e, at(i)) != t;
            badn += nblack[i] != k || nwhite[i] || epd_px_dc(e, at(i)) - dc0[i] != -k;
        }
        CHECK(!bad && !badn, "darker %d frames into the first piece: levels (%d off), frames and record (%d off)", after, bad, badn);
        epd_free(e); free(e);
    }

    /* a lighter content under a grey piece is never taken by it: it is owed a GC16 */
    e = mk(w, n);
    paint(column); epd_submit_ink(e, BOX, EPD_GREYINK, 0); drain(e);
    zero();
    paint(light);
    epd_submit_ink(e, BOX, EPD_GREYINK, 0);
    uint64_t owed0 = e->owed_px;
    epd_schedule(e);
    for (int i = bad = 0; i < NP; i++) bad += column(i) < 26 && epd_px_level(e, at(i)) != column(i);
    CHECK(!bad && e->owed_px > owed0, "lighter pixels keep their level at the claim (%d moved) and are owed (%llu)", bad, (unsigned long long)(e->owed_px - owed0));
    drain(e);
    for (int i = bad = 0; i < NP; i++) bad += epd_px_level(e, at(i)) != light(i);
    CHECK(!bad, "the owed GC16 then shows the content (%d off)", bad);
    epd_free(e); free(e);

    /* the app's exact picture over the live greys, partial and flash: from the grey reached */
    for (int full = 0; full <= 2; full += 2) {
        e = mk(w, n);
        paint(column); epd_submit_ink(e, BOX, EPD_GREYINK, 0); drain(e);
        for (int i = 0; i < NP; i++) dc0[i] = epd_px_dc(e, at(i));
        zero();
        paint(app);
        epd_submit(e, BOX, EPD_GC16, full);
        drain(e);
        uint8_t *g;
        int ng = epd_wbf_frames(&e->wbf, EPD_GC16, epd_wbf_temp_index(&e->wbf, 24), &g);
        for (int i = bad = badn = dcbad = 0; i < NP; i++) {
            int o = column(i), t = app(i), b = 0, wv = 0;
            if (o != t || (full && o != 30))       /* (stale: a flash drives it though unchanged) */
                for (int k = 0; k < ng; k++) { int ph = g[k * 1024 + (t << 5 | o)] & 3; b += ph == 1; wv += ph == 2; }
            bad += epd_px_level(e, at(i)) != t;
            badn += o != t && (nblack[i] != b || nwhite[i] != wv);
            dcbad += epd_px_dc(e, at(i)) - dc0[i] != nwhite[i] - nblack[i];
        }
        free(g);
        CHECK(!bad && !badn && !dcbad, "%s GC16 after: levels (%d off), the waveform's cells from the live grey (%d off), record (%d off)",
              full ? "flash" : "partial", bad, badn, dcbad);
        epd_free(e); free(e);
    }
}

/* quiet lines are wanted by an exact update only */
static int busy_lines(void *ctx, epd_rect r, int exact, epd_rect *c) { (void)ctx; if (c) *c = r; return exact ? 1 : 0; }

/* a stroke goes on while its start is still driven: the new part starts at once */
static void going_on_tests(const uint8_t *w, long n, int a2)
{
    epd_engine *e = mk(w, n);
    const epd_rect left = { BX, BY, BW / 2, BH }, mid = { BX, BY, 3 * BW / 4, BH }, right = { BX + 3 * BW / 4, BY, BW / 4, BH };
    e->lines_busy = busy_lines;
    paint(light); epd_submit_ink(e, left, EPD_GREYINK, 0);
    step(e);
    CHECK(e->nrun == 1, "a grey piece does not wait for quiet lines");
    paint(column); epd_submit_ink(e, mid, EPD_GREYINK, 0);
    step(e);
    epd_submit_ink(e, right, EPD_GREYINK, 0);
    step(e);
    int bad = 0;
    for (int i = 0; i < NP; i++) {
        int x = i % BW, t = column(i);
        if (x >= BW / 2 && t != 30) bad += epd_px_level(e, at(i)) != t && !epd_px_busy(e, at(i));
    }
    CHECK(!bad, "the new pixels start at once, beside ones still driven (%d did not)", bad);
    drain(e);
    for (int i = bad = 0; i < NP; i++) {
        int t = column(i), k = t == 30 ? 0 : epd_gi_n(t, a2);
        bad += epd_px_level(e, at(i)) != t || nblack[i] != k || nwhite[i];
    }
    CHECK(!bad, "and the whole stroke ends as drawn at once (%d off)", bad);
    epd_free(e); free(e);
}

/* ---- the brush ---------------------------------------------------------- */
#define SW 256
#define SH 96
static uint8_t shade[SW * SH], halo[SW * SH], thr[64 * 64], tooth[64 * 64], gi_grey[256];
static uint16_t acc[SW * SH];

static epd_brush *brush(int which)
{
    static uint8_t tip[32 * 32], file[NB_HDR + 32 * 32];
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++) {
            int d = (2 * x - 31) * (2 * x - 31) + (2 * y - 31) * (2 * y - 31);
            tip[y * 32 + x] = (uint8_t)(d < 961 ? 255 - d * 255 / 961 : 0);
        }
    epdb_desc d;
    epdb_desc_default(&d);
    if (which) { d.tip = tip; d.tip_size = 32; d.tip_variants = 1; d.opacity = 150; d.spacing = 0.2f; }
    if (which == 2) { d.build = 4; d.build_max = 230; }
    return epdb_load(file, epdb_encode(&d, file), NULL, 0);
}

/* one stroke; paper, halo, dither as asked; back: and back over itself */
static void stroke(const epd_brush *b, int paper, int haloed, int greys, int back, float pressure)
{
    epdb_target t = { .grey = shade, .w = SW, .h = SH, .stride = SW, .halo = haloed ? halo : NULL, .thresh = haloed || !paper ? thr : NULL,
                      .tw = 64, .th = 64 };
    if (paper) { t.grain = tooth; t.gsize = 64; if (epdb_builds(b)) t.acc = acc; }
    if (greys) { t.greys = gi_grey; t.thresh = NULL; t.halo = NULL; }
    memset(acc, 0, sizeof acc);
    epdb_stroke s;
    epdb_point p = { 20, 48, pressure, 0, 0, 0, 0 };
    epdb_box hb;
    epdb_stroke_begin(&s, &p, 5);
    for (int i = 1; i <= (back ? 100 : 50); i++) {
        p.x = 20 + 4 * (i <= 50 ? i : 100 - i); p.t = i * .003;
        epdb_segment(b, 6, 14, 1, &s, &p, &t, &hb);
        if (haloed && t.halo) epdb_halo_flush(&t, hb);
    }
}
static void clean(void) { memset(shade, 255, sizeof shade); memset(halo, 0, sizeof halo); }
static unsigned long long off_hash(void)
{
    unsigned long long h = 0xcbf29ce484222325ull;
    for (int which = 0; which < 3; which++)
        for (int paper = 0; paper < 2; paper++)
            for (int haloed = 0; haloed < 2; haloed++) {
                epd_brush *b = brush(which);
                clean();
                stroke(b, paper, haloed, 0, 0, .7f);
                stroke(b, paper, haloed, 0, 1, .4f);
                h = fnv(h, shade, sizeof shade);
                epdb_unref(b);
            }
    return h;
}
static long ink(void) { long v = 0; for (int i = 0; i < SW * SH; i++) v += 255 - shade[i]; return v; }

static void brush_tests(void)
{
    for (int d = 0; d < 256; d++) gi_grey[d] = epd_gi_grey(d);
    unsigned long long h = off_hash();
    CHECK(h == OFF_HASH, "greys off: the strokes of the build before (%016llx)", h);

    static uint8_t once[SW * SH], solid[SW * SH];
    epd_brush *d = brush(0), *b = brush(1), *u = brush(2);
    CHECK(!epdb_greys(d, 0) && epdb_greys(d, 1) && epdb_greys(b, 0), "a solid black disc keeps black ink; paper or a lower opacity takes greys");
    clean(); stroke(d, 0, 0, 0, 0, 1); memcpy(solid, shade, sizeof shade);
    clean(); stroke(d, 0, 0, 1, 0, 1);
    CHECK(!memcmp(solid, shade, sizeof shade), "the solid brush with greys asked: the same bytes");

    for (int paper = 0; paper < 2; paper++) {
        clean(); stroke(b, paper, 0, 1, 0, .8f); memcpy(once, shade, sizeof shade);
        int off = 0, mid = 0;
        for (int i = 0; i < SW * SH; i++) {
            int ok = 0;
            for (int l = 0; l < 9; l++) ok |= (shade[i] >> 4) * 2 == set[l];
            off += !ok; mid += shade[i] > 40 && shade[i] < 240;
        }
        CHECK(!off && mid > 100, "paper %d: the greys written are the levels (%d others, %d greys)", paper, off, mid);
        clean(); stroke(b, paper, 0, 1, 1, .8f);
        long over = 0, lighter = 0;
        for (int i = 0; i < SW * SH; i++) { over += shade[i] < once[i]; lighter += shade[i] > once[i]; }
        /* the way back places its dabs between the first ones: a few edge pixels get a deeper one */
        long marked = 0;
        for (int i = 0; i < SW * SH; i++) marked += once[i] != 255;
        CHECK(!lighter && over * 4 < marked, "paper %d: back over itself darkens nothing but where a dab lands deeper (%ld of %ld pixels)", paper, over, marked);
        stroke(b, paper, 0, 1, 0, .2f);
        for (int i = lighter = 0; i < SW * SH; i++) lighter += shade[i] > once[i];
        CHECK(!lighter, "paper %d: a light stroke over it lightens nothing", paper);
    }
    clean(); stroke(u, 1, 0, 1, 0, .8f); long one = ink(); memcpy(once, shade, sizeof shade);
    clean(); stroke(u, 1, 0, 1, 1, .8f);
    CHECK(ink() > one, "a brush that builds up: back over itself goes darker (%ld -> %ld)", one, ink());
    int tone[3];
    for (int k = 0; k < 3; k++) { clean(); stroke(b, 1, 0, 1, 0, .2f + .4f * k); tone[k] = (int)ink(); }
    CHECK(tone[0] <= tone[1] && tone[1] <= tone[2] && tone[2] > 0, "no less ink for more pressure (%d %d %d)", tone[0], tone[1], tone[2]);
    epdb_unref(d); epdb_unref(b); epdb_unref(u);
}

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    epd_test_pin_old();
    if (&epd_dc_pay_run) epd_dc_pay_run = 0;    /* (the waveform's frames alone) */
    FILE *f = fopen(argv[1], "rb");
    if (!f) return 2;
    fseek(f, 0, 2); long n = ftell(f); rewind(f);
    uint8_t *w = malloc(n);
    if (fread(w, 1, n, f) != (size_t)n) return 2;
    fclose(f);
    for (int i = 0; i < 4096; i++) { thr[i] = (uint8_t)((i * 37 + (i >> 6) * 101) % 255); tooth[i] = (uint8_t)(((i % 64) * 29 + (i >> 6) * 53 + (i % 7) * 31) % 255); }

    /* the table: the levels' frames land on them by the own curve; only ever darker */
    int far = 0, lit = 0;
    for (int l = 1; l < 8; l++) far += abs((int)(epd_own_level(1, epd_gi_n(set[l], 10)) + .5) - set[l]) > 1;
    for (int o = 0; o <= 30; o += 2) for (int t = o; t <= 30; t += 2) lit += epd_gi_frames(o, t, 10) != 0;
    CHECK(!far && !lit, "each level's frames are within a level of it on the curve (%d not); nothing lightens (%d cells)", far, lit);

    brush_tests();
    engine_tests(w, n);
    going_on_tests(w, n, 10);      /* (the synthetic waveform's A2) */
    if (epd_claim_state_diffs) { fails++; printf("FAIL claim state: %lu diffs\n", epd_claim_state_diffs); }
    return fails != 0;
}
