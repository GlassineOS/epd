/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The melt run end's rail frames (melt_rail) and its DC payback (dc_pay_melt), on EPD_MELT:
 *  - the table (epd_melt_table_r): rn = 0 is the table of run_end=melt before the knob, rn > 0 replaces the
 *    black/white target cells whose old level is a rail (the diagonal only in a table of a full / flash update);
 *  - the engine: after a scroll-like A2 history a flash of the stale pixels with rn frames leaves white on white
 *    white and black on black every pixel ends on its content, the DC record moves by
 *    each cell's net drive, the pixels that cannot pay (white target, light grey from white) get no payback and the
 *    ones on the black rail pay min(surplus, cap) in the 1, 2, 4, ... classes, the update longer by the largest class;
 *  - the defaults give the frames of the engine before the knobs (hash, frozen from that engine).
 *   epd-meltrail-test WBF          (gen-test-wbf.py's synthetic waveform)
 *   epd-meltrail-test WBF hash     the hashes of the two scenarios, as the frozen engine gives them */
#include "epd-engine.h"
#include "epd-test-pin.h"
#include "epd-melt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern int epd_dc_pay_melt __attribute__((weak));
extern int epd_dc_pay_white __attribute__((weak));

/* the hashes of the frames of the two scenarios on the engine of run_end=melt before melt_rail / dc_pay_melt (#68) */
static const unsigned long long FROZEN_NODC = 0x868969a88dde1b6aull, FROZEN_DC = 0x4473b176eecb8d72ull;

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

#define BX 100
#define BY 100
#define BW 168
#define BH 160
static uint8_t *wbfdata;
static long wbfn;

static epd_engine *mk(void)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, wbfdata, wbfn, 28)) exit(2);
    epd_set_content(e, img, EPD_W);
    return e;
}

/* frames until idle; h: hashed */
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

/* the picture: black text lines on a white area (x < 56), a light grey (26) and a dark grey (22) area; sh: the scroll offset */
static const int bgl[3] = { 30, 26, 22 };
static int area(int x) { return (x - BX) * 3 / BW; }
static int ink(int x, int y, int sh)
{
    int yy = y + sh - BY, line = yy / 10, row = yy % 10, c = (x - BX) / 3;
    return row >= 2 && row <= 7 && (((c * 7 + line * 13) ^ c) % 3) != 0;
}
static int dith(int x, int y, int level) { return ((x * 37 + y * 101 + (x ^ y) * 13) & 31) < level; }
static uint8_t grey_of(int level) { return (uint8_t)(255 - 17 * (30 - level) / 2); }
static void set_a2(int sh)     /* the 1-bit picture an A2 step shows: text black, the bg dithered */
{
    for (int y = BY; y < BY + BH; y++)
        for (int x = BX; x < BX + BW; x++)
            img[(size_t)y * EPD_W + x] = ink(x, y, sh) ? 0 : dith(x, y, bgl[area(x)]) ? 255 : 0;
}
static void set_greys(void)    /* the picture itself */
{
    for (int y = BY; y < BY + BH; y++)
        for (int x = BX; x < BX + BW; x++)
            img[(size_t)y * EPD_W + x] = ink(x, y, 0) ? 0 : grey_of(bgl[area(x)]);
}

/* white page, then A2 steps of the scroll: the panel ends on the dither's rails, the pixels the text passed stale */
static void history(epd_engine *e, unsigned long long *h)
{
    epd_rect all = { 0, 0, EPD_W, EPD_H }, a = { BX, BY, BW, BH };
    memset(img, 255, sizeof img);
    epd_submit(e, all, EPD_GC16, 1); drain(e, NULL);
    for (int sh = 24; sh >= 0; sh -= 8) { set_a2(sh); epd_submit(e, a, EPD_A2, 0); drain(e, h); }
}
static void set_box_dc(epd_engine *e, int (*f)(int, int))
{
    for (int y = BY; y < BY + BH; y++)
        for (int x = BX; x < BX + BW; x++) epd_px_put(e, (size_t)y * EPD_W + x, EPD_F_DC, 0, 0, 0, 0, f(x, y), 0);
}
static int dc_neg(int x, int y) { return -((x * 3 + y) % 7); }
static int dc_pos(int x, int y) { return (x * 3 + y) % 23 - 3; }

/* a frame-exact hash of a scenario: the history, then the melt over the box (rn 0, a flash of the stale pixels), and
 * a second one to white */
static unsigned long long scenario(int dcpos, int second)
{
    unsigned long long h = 0xcbf29ce484222325ull;
    epd_engine *e = mk();
    epd_rect a = { BX, BY, BW, BH };
    history(e, &h);
    set_box_dc(e, dcpos ? dc_pos : dc_neg);
    set_greys();
    epd_submit(e, a, EPD_MELT, 2); drain(e, &h);
    if (second) {       /* (the melt left a surplus on the pixels that went up from black) */
        memset(img, 255, sizeof img);
        epd_submit(e, a, EPD_MELT, 0); drain(e, &h);
    }
    epd_free(e); free(e);
    return h;
}

/*RAIL-BEGIN*/
/* one run: history, a dc pattern (or none), the melt of the box with rn rail frames, cap payback; checks */
static void run(const char *name, int rn, int full, int cap, int wp, int (*dcf)(int, int))
{
    epd_engine *e = mk();
    epd_rect a = { BX, BY, BW, BH };
    history(e, NULL);
    if (dcf) set_box_dc(e, dcf);
    static int16_t dc0[BW * BH];
    static uint8_t lv0[BW * BH], st0[BW * BH], tg[BW * BH];
    set_greys();
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x;
        dc0[y * BW + x] = (int16_t)epd_px_dc(e, i); lv0[y * BW + x] = (uint8_t)epd_px_level(e, i); st0[y * BW + x] = (uint8_t)epd_px_stale(e, i);
        tg[y * BW + x] = ink(BX + x, BY + y, 0) ? 0 : (uint8_t)bgl[area(BX + x)];
    }
    if (&epd_dc_pay_melt) epd_dc_pay_melt = cap;
    if (&epd_dc_pay_white) epd_dc_pay_white = wp;
    epd_submit(e, a, EPD_MODE_A2LEN(EPD_MELT, rn), full);
    int frames = drain(e, NULL);
    int ng, na, nm;
    const int t = epd_wbf_temp_index(&e->wbf, 28);
    uint8_t *g, *a2;
    ng = epd_wbf_frames(&e->wbf, EPD_GC16, t, &g);
    na = epd_wbf_frames(&e->wbf, EPD_A2, t, &a2);
    if (!full)      /* (a partial update's tables have no diagonal) */
        for (int k = 0; k < ng; k++) for (int l = 0; l < 32; l++) g[k * 1024 + l * 33] = 0;
    uint8_t *tab = epd_melt_table_r(g, ng, a2, na, rn, full != 0, &nm);
    int wrong = 0, dcbad = 0, drove = 0, jmax = 0, paidpx = 0, white_driven = 0, white_idle = 0, wpaid = 0;
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x;
        const int o = y * BW + x, idx = tg[o] << 5 | lv0[o];
        const int driven = full == 1 || (full == 2 ? st0[o] || tg[o] != lv0[o] : tg[o] != lv0[o]);
        int net = 0, k = 0, ins;
        for (int f = 0; f < nm && driven; f++) { int ph = tab[f * 1024 + idx] & 3; net += ph == 1 ? -1 : ph == 2 ? 1 : 0; }
        /* (the surplus is the record after the cell's own drive: a black pixel melted up by 5 white frames owes 5) */
        if (driven && cap > 0 && dc0[o] + net > 0 && epd_melt_cell(tg[o], lv0[o], rn, full != 0) &&
            epd_melt_pay_cell(tg[o], lv0[o], na, rn, full != 0, &ins)) k = epd_melt_pay_class(dc0[o] + net, cap);
        int kw = 0;     /* (a black-ward debt: white frames, where the cell starts from white) */
        if (driven && cap > 0 && wp && dc0[o] + net < 0 && epd_melt_cell(tg[o], lv0[o], rn, full != 0) &&
            epd_melt_payw_cell(tg[o], lv0[o], rn, full != 0)) kw = epd_melt_pay_class(-(dc0[o] + net), cap);
        if (k) { paidpx++; if (k > jmax) jmax = k; }
        if (kw) { wpaid++; if (kw > jmax) jmax = kw; }
        wrong += epd_px_level(e, i) != (driven ? tg[o] : lv0[o]);
        if (epd_px_dc(e, i) - dc0[o] != net - k + kw && dcbad < 8 && getenv("DBG")) printf("  px %d,%d lv0 %d tg %d st %d dc0 %d dc1 %d net %d k %d\n", x, y, lv0[o], tg[o], st0[o], dc0[o], epd_px_dc(e, i), net, k);
        dcbad += epd_px_dc(e, i) - dc0[o] != net - k + kw;
        drove += driven;
        if (tg[o] == 30 && lv0[o] == 30) { if (driven) white_driven++; else white_idle++; }
    }
    char b[160];
    snprintf(b, sizeof b, "%s (melt_rail %d, %s, cap %d%s)", name, rn, full == 2 ? "flash" : full ? "full" : "partial", cap, wp ? ", white" : "");
    CHECK(!wrong, "%s: every driven pixel ends on its content, the others stay (%d wrong)", b, wrong);
    CHECK(!dcbad, "%s: the DC record moved by each cell's net drive less what it paid (%d off, %d pixels paid black frames, %d white, class max %d)", b, dcbad, paidpx, wpaid, jmax);
    if (wp && dcf == dc_pos && cap > 0 && full) CHECK(wpaid > 0, "%s: black-ward debts are paid with white frames (%d pixels)", b, wpaid);
    if (!wp) CHECK(!wpaid, "%s: dc_pay_white 0 pays no white frames", b);
    CHECK(frames == nm + jmax, "%s: the run is the table's %d frames and the largest payback class %d (%d)", b, nm, jmax, frames);
    printf("     %s: %d pixels driven, white-on-white driven %d idle %d\n", b, drove, white_driven, white_idle);
    if (rn && full == 2) CHECK(white_driven > 0 && white_idle > 0, "%s: the stale white pixels are driven, the untouched ones are not", b);
    if (rn && !full) CHECK(white_driven == 0, "%s: a partial update drives no unchanged pixel", b);
    free(g); free(a2); free(tab); epd_free(e); free(e);
}
/*RAIL-END*/

int main(int argc, char **argv)
{
    epd_test_pin_old();      /* (the frozen hashes and the counts are of the engine before the shipped melt defaults) */
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, 2); wbfn = ftell(f); rewind(f);
    wbfdata = malloc(wbfn); if (fread(wbfdata, 1, wbfn, f) != (size_t)wbfn) return 2; fclose(f);
    if (argc > 2 && !strcmp(argv[2], "hash")) {
        if (&epd_dc_pay_melt) epd_dc_pay_melt = 0;
        if (&epd_dc_pay_white) epd_dc_pay_white = 0;
        unsigned long long a = scenario(0, 0), b = scenario(1, 1);
        printf("melt-hash %016llx %016llx\n", a, b);
        /* (with dc_pay_melt 0; the default 4 pays the surplus the melt itself leaves on the pixels it melts up from black) */
        if (&epd_dc_pay_melt && (a != FROZEN_NODC || b != FROZEN_DC)) { printf("FAIL: the frames differ from the engine before melt_rail / dc_pay_melt\n"); return 1; }
        return 0;
    }
    /*RAIL-BEGIN*/
    epd_engine *e = mk();
    int t = epd_wbf_temp_index(&e->wbf, 28), ng, na, nm, nm0;
    uint8_t *g, *a2;
    ng = epd_wbf_frames(&e->wbf, EPD_GC16, t, &g);
    na = epd_wbf_frames(&e->wbf, EPD_A2, t, &a2);
    uint8_t *t68 = epd_melt_table(g, ng, a2, na, &nm0);
    uint8_t *t0 = epd_melt_table_r(g, ng, a2, na, 0, 1, &nm);
    CHECK(nm == nm0 && !memcmp(t68, t0, (size_t)nm * 1024), "melt_rail 0: the table of run_end=melt before the knob (%d frames)", nm);
    for (int rn = 1; rn <= 8; rn *= 2)
        for (int diag = 0; diag < 2; diag++) {
            uint8_t *tr = epd_melt_table_r(g, ng, a2, na, rn, diag, &nm);
            int bad = 0, own = 0;
            for (int i = 0; i < 1024; i++) {
                const int nw = i >> 5, old = i & 31, rail = (nw == 0 || nw == 30) && (old == 0 || old == 30) && (nw != old || diag);
                for (int k = 0; k < nm; k++) {
                    int want = k < nm0 ? t68[k * 1024 + i] & 3 : 0;
                    if (rail) {
                        if (nw == old) want = k < rn ? (nw ? 2 : 1) : 0;
                        else want = k < na ? a2[k * 1024 + i] & 3 : 0;
                    }
                    bad += (tr[k * 1024 + i] & 3) != want;
                }
                own += rail;
            }
            CHECK(!bad && nm >= nm0, "melt_rail %d%s: only the %d rail cells differ (%d phases off): rn frames white on white / black on black, the A2 between the rails", rn, diag ? "" : " (no diagonal)", own, bad);
            free(tr);
        }
    {   /* the cells that pay */
        int ins, ok = 1;
        ok &= epd_melt_pay_cell(26, 0, na, 4, 1, &ins) && ins == 0;
        ok &= epd_melt_pay_cell(22, 0, na, 0, 1, &ins) && ins == 0;
        ok &= epd_melt_pay_cell(22, 30, na, 4, 1, &ins) && ins == na;
        ok &= !epd_melt_pay_cell(26, 30, na, 4, 1, &ins);
        ok &= epd_melt_pay_cell(0, 0, na, 4, 1, &ins) && ins == 0;
        ok &= !epd_melt_pay_cell(0, 0, na, 0, 1, &ins) && !epd_melt_pay_cell(0, 0, na, 4, 0, &ins);
        ok &= !epd_melt_pay_cell(30, 30, na, 4, 1, &ins) && !epd_melt_pay_cell(30, 0, na, 4, 1, &ins) && !epd_melt_pay_cell(0, 30, na, 4, 1, &ins);
        ok &= epd_melt_payw_cell(26, 30, 0, 1) && epd_melt_payw_cell(22, 30, 4, 1) && epd_melt_payw_cell(30, 30, 4, 1) && epd_melt_payw_cell(0, 30, 4, 1);
        ok &= !epd_melt_payw_cell(30, 30, 0, 1) && !epd_melt_payw_cell(26, 0, 4, 1) && !epd_melt_payw_cell(0, 0, 4, 1) && !epd_melt_payw_cell(0, 30, 0, 1);
        CHECK(ok, "the cells that pay black-ward surplus: a grey from black, a dark grey from white (after the A2), black on black; white-ward debt pays with white frames from white only (greys, white on white, the swing)");
    }
    free(g); free(a2); free(t68); free(t0); epd_free(e); free(e);

    run("no payback", 0, 2, 0, 1, dc_pos);
    run("no payback", 4, 2, 0, 1, dc_pos);
    run("small record", 4, 2, 4, 0, dc_neg);
    run("payback", 4, 2, 4, 0, dc_pos);
    run("payback", 2, 2, 16, 0, dc_pos);
    run("payback", 8, 1, 3, 0, dc_pos);
    run("partial", 4, 0, 4, 0, dc_pos);
    run("both ways", 4, 2, 4, 1, dc_pos);
    run("both ways", 0, 2, 4, 1, dc_pos);
    run("both ways", 2, 2, 16, 1, dc_pos);
    run("both ways", 8, 1, 3, 1, dc_pos);
    run("black-ward", 4, 2, 4, 1, dc_neg);
    run("black-ward", 0, 2, 4, 1, dc_neg);
    run("partial", 4, 0, 4, 1, dc_pos);
    /* the owed flash (an A2 step still running over part of the box when the melt flash goes) is a melt again */
    {
        e = mk();
        epd_rect a = { BX, BY, BW, BH }, m = { BX + 40, BY + 20, 48, 64 };
        history(e, NULL);
        set_greys();
        epd_submit(e, m, EPD_A2, 0);
        for (int k = 0; k < 3; k++) { epd_schedule(e); epd_advance(e, NULL, NULL); }
        epd_submit(e, a, EPD_MODE_A2LEN(EPD_MELT, 4), 2);
        epd_schedule(e);
        CHECK(e->nfowed > 0 && e->fowed_mode[0] == EPD_MODE_A2LEN(EPD_MELT, 4), "the melt flash owes its box in flight as a melt of 4 rail frames (%d boxes, mode %#x)", e->nfowed, e->nfowed ? e->fowed_mode[0] : 0);
        drain(e, NULL);
        int bad = 0, stale = 0;
        for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
            size_t i = (size_t)(BY + y) * EPD_W + BX + x;
            stale += epd_px_stale(e, i);
            bad += epd_px_level(e, i) != (ink(BX + x, BY + y, 0) ? 0 : bgl[area(BX + x)]) && !(BX + x >= m.x && BX + x < m.x + m.w && BY + y >= m.y && BY + y < m.y + m.h);
        }
        CHECK(!bad && !stale && !e->nfowed, "an A2 step still running when the melt flash goes: the owed flash ends the picture, no stale pixel left (%d wrong, %d stale)", bad, stale);
        epd_free(e); free(e);
    }
    /*RAIL-END*/
    return fails != 0;
}
