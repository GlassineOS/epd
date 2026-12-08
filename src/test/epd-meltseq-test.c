/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* melt_seq: the melt run end's frames per target level and rail as explicit sequences (epd-melt.h epd_melt_cfg,
 * epd_melt_seq_set in the engine).
 *  - the defaults: the table with no sequences, or with the own curve's counts spelled out, is the table of the
 *    build before melt_seq, bit for bit (a hash over melt_rail 0..8, both table forms);
 *  - the text: what parses, what is refused (and leaves the sequences alone), the empty text and an empty entry
 *    give the defaults again, the text of a cfg parses back to it;
 *  - the table: an override changes exactly its cell (level, rail) and the frames after it, a dark level from
 *    white is the A2 and then its black sequence, every other cell is the default's;
 *  - the engine: a dithered picture melts by the sequences (every pixel on its content grey, the DC record moved
 *    by the cell's net drive, the run as long as the table), a melt_seq set while a melt runs lets that run finish
 *    on the table it started with and the next melt takes the new one, melt_seq= gives the defaults, and the
 *    replaced tables are freed once no run is left.
 *   epd-meltseq-test WBF   (gen-test-wbf.py's synthetic waveform: A2 10 frames, GC16 28) */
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
/* the tests below are of the sequences on top of the pure counts; the shipped table has its own checks at the end */
static int set_c(const char *t, char *err, size_t en)
{
    char b[300];
    snprintf(b, sizeof b, *t ? "counts,%s" : "counts", t);
    return epd_melt_seq_set(b, err, en);
}

/* the table's hash over melt_rail 0..8 and both forms, frozen from the build before melt_seq (gen-test-wbf.py's waveform, 28 C) */
static const unsigned long long FROZEN_SHIPPED = 0x9735be3fa7ad406dull;   /* (hash of the shipped table over melt_rail 0..8, both forms; frozen 2026-12-08) */
static const unsigned long long FROZEN_TABLES = 0x800b35fc03c65fbdull;

static unsigned long long fnv(unsigned long long h, const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n--) h = (h ^ *b++) * 0x100000001b3ull;
    return h;
}
static int step(epd_engine *e)
{
    int dirty[2] = { EPD_LINES, 0 };
    static uint32_t words[EPD_WORDS];
    if (!epd_schedule(e) && epd_idle(e)) return 0;
    epd_render(e, words, dirty);
    epd_advance(e, NULL, NULL);
    return 1;
}
static int drain(epd_engine *e) { int n = 0; while (step(e)) n++; return n; }

#define BX 100
#define BY 100
#define BW 160
#define BH 160
static const int lvl[4] = { 26, 22, 18, 14 };
static int band(int x) { return (x - BX) * 4 / BW; }
static uint8_t grey_of(int level) { return (uint8_t)(255 - 17 * (30 - level) / 2); }
static int dith(int x, int y, int level) { return ((x * 37 + y * 101 + (x ^ y) * 13) & 31) < level; }
static void set_dither(epd_rect r) { for (int y = r.y; y < r.y + r.h; y++) for (int x = r.x; x < r.x + r.w; x++) img[(size_t)y * EPD_W + x] = dith(x, y, lvl[band(x - r.x + BX)]) ? 255 : 0; }
static void set_greys(epd_rect r) { for (int y = r.y; y < r.y + r.h; y++) for (int x = r.x; x < r.x + r.w; x++) img[(size_t)y * EPD_W + x] = grey_of(lvl[band(x - r.x + BX)]); }

static uint8_t *wbfdata;
static long wbfn;
static epd_engine *mk(void)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, wbfdata, wbfn, 28)) exit(2);
    epd_set_content(e, img, EPD_W);
    return e;
}
static int net_of_seq(const uint8_t *t, int nf, int idx) { int n = 0; for (int k = 0; k < nf; k++) { int p = t[(size_t)k * 1024 + idx] & 3; n += p == 2 ? 1 : p == 1 ? -1 : 0; } return n; }

int main(int argc, char **argv)
{
    epd_test_pin_old();      /* (the frozen hashes and the counts are of the engine before the shipped melt defaults) */
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, 2); wbfn = ftell(f); rewind(f);
    wbfdata = malloc(wbfn); if (fread(wbfdata, 1, wbfn, f) != (size_t)wbfn) return 2; fclose(f);
    if (&epd_dc_pay_melt) epd_dc_pay_melt = 0;      /* (the table's frames and the net drive; the payback has its own tests) */
    char err[200], txt[256];

    /* --- the text --- */
    epd_melt_cfg c;
    CHECK(epd_melt_seq_parse("", &c, err, sizeof err) == 0 && !c.set[0][11], "the empty text: no override");
    CHECK(epd_melt_seq_parse("22b:WWBW,18b:W0WW,26w:BB", &c, err, sizeof err) == 3 && c.set[0][11] && c.n[0][11] == 4 && c.ph[0][11][2] == 1 && c.ph[0][9][1] == 0 && c.set[1][13], "three entries");
    epd_melt_seq_text(&c, txt, sizeof txt);
    CHECK(!strcmp(txt, "18b:W0WW,22b:WWBW,26w:BB"), "the text of a cfg, by level: %s", txt);
    epd_melt_cfg c2;
    CHECK(epd_melt_seq_parse(txt, &c2, err, sizeof err) == 3 && !memcmp(&c, &c2, sizeof c), "the text parses back to the same cfg");
    CHECK(epd_melt_seq_parse("22b:wwbw,28w:b0b", &c2, err, sizeof err) == 2 && c2.ph[0][11][0] == 2 && c2.ph[1][14][0] == 1 && c2.ph[1][14][1] == 0, "lower case frames");
    CHECK(epd_melt_seq_parse("22b:WW,22b:", &c2, err, sizeof err) == 0, "an empty entry is the default again (the last entry of a level wins)");
    CHECK(epd_melt_seq_parse("22b:WW extra=1 18b:B", &c2, err, sizeof err) == 1, "the text ends at the first blank");
    static const char *bad[] = { "23b:WW", "0b:W", "30b:W", "22:WW", "22x:WW", "22b WW", "22w:BB", "20w:B", "24b:WX", "24b:WWWWWWWWWWWWW", "xyz", "22b:WW,", ",22b:WW", "22b:WW,,18b:W" };
    int badok = 1;
    for (unsigned i = 0; i < sizeof bad / sizeof *bad; i++) {
        c2 = c;
        err[0] = 0;
        if (epd_melt_seq_parse(bad[i], &c2, err, sizeof err) != -1 || !err[0] || memcmp(&c, &c2, sizeof c)) { badok = 0; printf("     \"%s\": not refused cleanly (%s)\n", bad[i], err); }
    }
    CHECK(badok, "a bad text is refused, with a reason, and the cfg is left alone (%u cases)", (unsigned)(sizeof bad / sizeof *bad));
    uint8_t sq[EPD_MELT_SEQMAX];
    CHECK(epd_melt_seq_of(NULL, 0, 22, sq) == 3 && sq[0] == 2 && epd_melt_seq_of(NULL, 1, 26, sq) == 2 && sq[1] == 1 && epd_melt_seq_of(NULL, 1, 22, sq) == 0, "defaults: 22 from black 3 white frames, 26 from white 2 black frames, no dark white-rail sequence");

    /* --- the table --- */
    epd_engine *e = mk();
    int t = epd_wbf_temp_index(&e->wbf, 28), ng, na, nm;
    uint8_t *g, *a2;
    ng = epd_wbf_frames(&e->wbf, EPD_GC16, t, &g);
    na = epd_wbf_frames(&e->wbf, EPD_A2, t, &a2);
    unsigned long long h = 0xcbf29ce484222325ull, h2 = h;
    epd_melt_cfg spelled;
    memset(&spelled, 0, sizeof spelled);
    for (int lv = 2; lv <= 28; lv += 2)
        for (int rail = 0; rail < 2; rail++) {
            if (rail && lv <= EPD_MELT_DARK_MAX) continue;
            const int x = lv >> 1;
            spelled.set[rail][x] = 1;
            spelled.n[rail][x] = (uint8_t)epd_melt_seq_of(NULL, rail, lv, spelled.ph[rail][x]);
        }
    for (int d = 0; d < 2; d++)
        for (int rn = 0; rn <= 8; rn++) {
            uint8_t *a = epd_melt_table_r(g, ng, a2, na, rn, d, &nm), *b = epd_melt_table_c(g, ng, a2, na, rn, d, &spelled, &nm);
            h = fnv(fnv(h, &nm, sizeof nm), a, (size_t)nm * 1024);
            h2 = fnv(fnv(h2, &nm, sizeof nm), b, (size_t)nm * 1024);
            free(a); free(b);
        }
    CHECK(h == FROZEN_TABLES, "no sequences: the tables of the build before melt_seq (hash %016llx)", h);
    CHECK(h2 == FROZEN_TABLES, "the own curve's counts spelled out as sequences: the same tables");

    /* the shipped table (epd-melt.h EPD_MELT_SEQ_DEFAULT, 2026-12-08: the user's eye-match picks): its tables are frozen
     * deliberately, and an engine with no melt_seq set (the empty text) holds exactly that cfg */
    epd_melt_cfg shipped, held;
    CHECK(epd_melt_seq_parse(EPD_MELT_SEQ_DEFAULT, &shipped, err, sizeof err) == 9 && shipped.n[1][13] == 6 && shipped.n[0][5] == 3, "the shipped text parses: nine entries");
    unsigned long long h3 = 0xcbf29ce484222325ull;
    for (int d = 0; d < 2; d++)
        for (int rn = 0; rn <= 8; rn++) {
            uint8_t *s = epd_melt_table_c(g, ng, a2, na, rn, d, &shipped, &nm);
            h3 = fnv(fnv(h3, &nm, sizeof nm), s, (size_t)nm * 1024);
            free(s);
        }
    CHECK(h3 == FROZEN_SHIPPED, "the shipped melt_seq's tables (hash %016llx)", h3);
    {
        epd_engine *e2;
        epd_melt_seq_set("", NULL, 0);
        e2 = mk();
        held = e2->melt_cfg;
        CHECK(!memcmp(&held, &shipped, sizeof held), "melt_seq= (nothing set): the engine holds the shipped table");
        epd_free(e2); free(e2);
        epd_melt_seq_set("22b:WW", NULL, 0);
        e2 = mk();
        CHECK(e2->melt_cfg.n[0][11] == 2 && e2->melt_cfg.n[0][9] == 4 && e2->melt_cfg.set[1][13], "an entry goes on the shipped table: the rest of it stays");
        epd_free(e2); free(e2);
        epd_melt_seq_set("counts", NULL, 0);
        e2 = mk();
        memset(&held, 0, sizeof held);
        CHECK(!memcmp(&e2->melt_cfg, &held, sizeof held), "melt_seq=counts: the pure own-curve counts");
        epd_free(e2); free(e2);
    }

    epd_melt_seq_parse("22b:WWBW,26w:B0B,14b:W0W0WW0", &c, err, sizeof err);
    uint8_t *tab = epd_melt_table_c(g, ng, a2, na, 0, 1, &c, &nm), *def = epd_melt_table_r(g, ng, a2, na, 0, 1, &nm);
    int nmd;
    free(def);
    def = epd_melt_table_r(g, ng, a2, na, 0, 1, &nmd);
    int diff_other = 0, cells_changed = 0;
    for (int i = 0; i < 1024; i++) {
        const int nw = i >> 5, old = i & 31;
        const int ch = (nw == 22 && (old == 0 || old == 30)) || (nw == 26 && old == 30) || (nw == 14 && (old == 0 || old == 30));
        int same = 1;
        for (int k = 0; k < nm; k++) same &= (tab[(size_t)k * 1024 + i] & 3) == (k < nmd ? def[(size_t)k * 1024 + i] & 3 : 0);
        if (ch) cells_changed += !same; else diff_other += !same;
    }
    CHECK(!diff_other && cells_changed >= 4, "an override changes its cells only (%d other cells differ, %d of the 5 overridden ones)", diff_other, cells_changed);
    int ok = 1;
    const char *w22 = "WWBW", *w14 = "W0W0WW0";
    for (int k = 0; k < nm; k++) {
        const int p22b = tab[(size_t)k * 1024 + (22 << 5 | 0)] & 3, p22w = tab[(size_t)k * 1024 + (22 << 5 | 30)] & 3;
        const int want22b = k < 4 ? (w22[k] == 'W' ? 2 : 1) : 0;
        const int want22w = k < na ? a2[(size_t)k * 1024 + 30] & 3 : k - na < 4 ? (w22[k - na] == 'W' ? 2 : 1) : 0;
        const int p14 = tab[(size_t)k * 1024 + (14 << 5 | 0)] & 3, want14 = k < 7 ? (w14[k] == 'W' ? 2 : w14[k] == 'B' ? 1 : 0) : 0;
        const int p26 = tab[(size_t)k * 1024 + (26 << 5 | 30)] & 3, want26 = k == 0 ? 1 : k == 2 ? 1 : 0;
        ok &= p22b == want22b && p22w == want22w && p14 == want14 && p26 == want26;
    }
    CHECK(ok, "22b = WWBW, a white 22 = the A2 then WWBW, 14b = W0W0WW0 (idle frames kept), 26w = B0B");
    CHECK(nm >= na + 4 && nm >= 7, "the table is long enough for the longest sequence (%d frames)", nm);
    free(tab); free(def);
    free(g); free(a2);
    epd_free(e); free(e);

    /* --- the engine: a melt by the sequences, run by run --- */
    static const char *seqs = "22b:WWBW,18b:W0WW,14b:WBW,26w:B0B,26b:WWWWWW";
    set_c("", NULL, 0);
    CHECK(set_c(seqs, err, sizeof err) == 5 && set_c("22b:WWBW,26w:B0B,14b:W0W0WW0", NULL, 0) == 3, "melt_seq set: the entries that override");
    CHECK(set_c("22w:BB", err, sizeof err) == -1 && epd_melt_seq_get(txt, sizeof txt) > 0 && !strcmp(txt, "14b:W0W0WW0,22b:WWBW,26w:B0B"), "a bad text changes nothing: %s", txt);
    set_c(seqs, err, sizeof err);

    epd_rect all = { 0, 0, EPD_W, EPD_H }, a = { BX, BY, BW, BH };
    for (int pass = 0; pass < 2; pass++) {
        e = mk();
        memset(img, 255, sizeof img);
        epd_submit(e, all, EPD_GC16, 1); drain(e);
        set_dither(a);
        epd_submit(e, a, EPD_A2, 0); drain(e);
        static int16_t dc0[BW * BH];
        static uint8_t lv0[BW * BH];
        for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) { size_t i = (size_t)(BY + y) * EPD_W + BX + x; dc0[y * BW + x] = (int16_t)epd_px_dc(e, i); lv0[y * BW + x] = (uint8_t)epd_px_level(e, i); }
        set_greys(a);
        if (pass) set_c("", NULL, 0);         /* (pass 1: the defaults again, from the same process) */
        epd_submit(e, a, EPD_MELT, 0);
        int frames = drain(e), wrong = 0, dcbad = 0;
        ng = epd_wbf_frames(&e->wbf, EPD_GC16, t, &g); na = epd_wbf_frames(&e->wbf, EPD_A2, t, &a2);
        epd_melt_cfg want;
        memset(&want, 0, sizeof want);
        if (!pass) epd_melt_seq_parse(seqs, &want, err, sizeof err);
        tab = epd_melt_table_c(g, ng, a2, na, 0, 1, &want, &nm);
        for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
            size_t i = (size_t)(BY + y) * EPD_W + BX + x;
            const int tg = lvl[band(BX + x)], idx = tg << 5 | lv0[y * BW + x];
            wrong += epd_px_level(e, i) != tg;
            dcbad += epd_px_dc(e, i) - dc0[y * BW + x] != net_of_seq(tab, nm, idx);
        }
        CHECK(!wrong && !dcbad && frames == nm, "%s: every pixel ends on its content grey (%d wrong), the DC record moved by the cell's net drive (%d off), the run is the table's %d frames (%d)", pass ? "melt_seq= (the defaults)" : "melt_seq set", wrong, dcbad, nm, frames);
        if (!pass) {   /* the sequences really are in the drive: the net of 22 from black is +1 (W W B W), the default's +3 */
            CHECK(net_of_seq(tab, nm, 22 << 5 | 0) == 2 && net_of_seq(tab, nm, 18 << 5 | 0) == 3, "the nets of 22b (WWBW: 2) and 18b (W0WW: 3)");
        }
        free(tab); free(g); free(a2);
        CHECK(!e->nmelt_old, "no replaced table is left once nothing runs (%d)", e->nmelt_old);
        epd_free(e); free(e);
    }

    /* a melt_seq set while a melt runs: the run keeps its table, the next melt takes the new one */
    set_c("22b:WWBW,18b:W0WW", NULL, 0);
    e = mk();
    memset(img, 255, sizeof img);
    epd_submit(e, all, EPD_GC16, 1); drain(e);
    epd_rect b2 = { BX + 400, BY, BW, BH };
    set_dither(a); set_dither(b2);
    epd_submit(e, a, EPD_A2, 0); epd_submit(e, b2, EPD_A2, 0); drain(e);
    static int16_t dca[BW * BH], dcb[BW * BH];
    static uint8_t lva[BW * BH], lvb[BW * BH];
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x, j = (size_t)(BY + y) * EPD_W + b2.x + x;
        dca[y * BW + x] = (int16_t)epd_px_dc(e, i); lva[y * BW + x] = (uint8_t)epd_px_level(e, i);
        dcb[y * BW + x] = (int16_t)epd_px_dc(e, j); lvb[y * BW + x] = (uint8_t)epd_px_level(e, j);
    }
    set_greys(a); set_greys(b2);
    epd_submit(e, a, EPD_MELT, 0);
    for (int k = 0; k < 3; k++) step(e);
    CHECK(e->nrun > 0, "the first melt runs");
    set_c("22b:WWWW,18b:WWW,14b:W,26w:BBB,26b:W", NULL, 0);
    epd_submit(e, b2, EPD_MELT, 0);
    step(e);
    CHECK(e->nmelt_old > 0, "the table the run draws from is kept, not freed (%d replaced)", e->nmelt_old);
    drain(e);
    ng = epd_wbf_frames(&e->wbf, EPD_GC16, t, &g); na = epd_wbf_frames(&e->wbf, EPD_A2, t, &a2);
    epd_melt_cfg ca, cb;
    epd_melt_seq_parse("22b:WWBW,18b:W0WW", &ca, err, sizeof err);
    epd_melt_seq_parse("22b:WWWW,18b:WWW,14b:W,26w:BBB,26b:W", &cb, err, sizeof err);
    uint8_t *ta = epd_melt_table_c(g, ng, a2, na, 0, 1, &ca, &nm), *tb = epd_melt_table_c(g, ng, a2, na, 0, 1, &cb, &nmd);
    int wa = 0, wb = 0, da = 0, db = 0;
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x, j = (size_t)(BY + y) * EPD_W + b2.x + x;
        const int tg = lvl[band(BX + x)];
        wa += epd_px_level(e, i) != tg; wb += epd_px_level(e, j) != tg;
        da += epd_px_dc(e, i) - dca[y * BW + x] != net_of_seq(ta, nm, tg << 5 | lva[y * BW + x]);
        db += epd_px_dc(e, j) - dcb[y * BW + x] != net_of_seq(tb, nmd, tg << 5 | lvb[y * BW + x]);
    }
    CHECK(!wa && !wb && !da && !db, "the melt in flight finished on its table (%d levels, %d DC off), the next melt took the new one (%d levels, %d DC off)", wa, da, wb, db);
    CHECK(!e->nmelt_old, "the replaced tables are freed once no run is left (%d)", e->nmelt_old);
    free(ta); free(tb); free(g); free(a2);
    epd_free(e); free(e);

    /* the same with the payback on (its tables are built over the melt's): both runs end on their greys */
    if (&epd_dc_pay_melt) epd_dc_pay_melt = 4;
    for (int flip = 0; flip < 2; flip++) {
        set_c(flip ? "22b:WWWW,14b:W" : "22b:WWBW,18b:W0WW", NULL, 0);
        e = mk();
        memset(img, 255, sizeof img);
        epd_submit(e, all, EPD_GC16, 1); drain(e);
        set_dither(a); set_dither(b2);
        epd_submit(e, a, EPD_A2, 0); epd_submit(e, b2, EPD_A2, 0); drain(e);
        for (int y = 0; y < EPD_H; y += 3) for (int x = 0; x < EPD_W; x += 3) epd_px_put(e, (size_t)y * EPD_W + x, EPD_F_DC, 0, 0, 0, 0, (x + y) % 17 - 4, 0);
        set_greys(a); set_greys(b2);
        epd_submit(e, a, EPD_MELT, 0);
        for (int k = 0; k < 2; k++) step(e);
        set_c(flip ? "" : "22b:WW,14b:W0W", NULL, 0);
        epd_submit(e, b2, EPD_MELT, 0);
        drain(e);
        int w1 = 0;
        for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) w1 += epd_px_level(e, (size_t)(BY + y) * EPD_W + BX + x) != lvl[band(BX + x)] || epd_px_level(e, (size_t)(BY + y) * EPD_W + b2.x + x) != lvl[band(BX + x)];
        CHECK(!w1 && !e->nmelt_old, "payback on, melt_seq changed under a running melt (%s): both end on their greys (%d wrong), nothing left over (%d)", flip ? "to the defaults" : "to other sequences", w1, e->nmelt_old);
        epd_free(e); free(e);
    }
    set_c("", NULL, 0);
    printf(fails ? "epd-meltseq: FAILED\n" : "epd-meltseq: ok\n");
    return fails != 0;
}
