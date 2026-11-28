/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-content-test — the content plane (epd_set_content): an update is a rect
 * and a mode; its pixels are the plane's, read when the engine claims it.
 *
 * epd-content-test <wbf> [seconds-free: steps, default 600]
 *
 * late   an update waiting behind a running one, its rect written again
 *        before it starts: the panel gets the newer content from that
 *        update's own claim (not from the submit that follows the write)
 * random seeded runs of plane writes (each followed by its submit, some
 *        only after a frame: the window an update reads content newer
 *        than its submit), submits of DU, GC16, cut A2_OR_DU (full now and
 *        then) and frames, payback off and on. After every schedule, every
 *        pixel a claim took: its target = the plane's level now (never the
 *        content of an older write: the plane only moves forward), and a
 *        pixel an A2 run of an A2_OR_DU update took is black/white ->
 *        black/white. Drained: level = the plane's level on every pixel.
 * GLASSINE_CLAIM_STATE picks the claim state (run.sh: packed, arrays). */
#include "../epd-engine.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("epd-content: FAIL " __VA_ARGS__); printf("\n"); } } while (0)

static uint8_t *wbf;
static long wbfn;
static uint8_t G[EPD_NPX];                      /* the content plane */
static uint8_t gsub[EPD_NPX];                   /* the plane at the last submit covering a pixel */
static uint8_t lv0[EPD_NPX], tg0[EPD_NPX], bz0[EPD_NPX], lv1[EPD_NPX], tg1[EPD_NPX], bz1[EPD_NPX];

static uint32_t rs = 12345;
static uint32_t rnd(void) { rs = rs * 1103515245u + 12345u; return rs >> 8; }
static int rn(int n) { return (int)(rnd() % (uint32_t)n); }
static uint8_t lev(uint8_t g) { return (g & 0xF0) >> 3; }
static int bw(uint8_t l) { return l == 0 || l == 30; }

static epd_engine *fresh(int payback)
{
    static epd_engine *e;
    if (e) { epd_free(e); free(e); }
    e = calloc(1, sizeof *e);
    if (epd_init(e, wbf, wbfn, 24)) { printf("epd-content: FAIL wbf\n"); exit(1); }
    memset(G, 255, sizeof G);                   /* (epd_init assumes white) */
    memset(gsub, 255, sizeof gsub);
    epd_set_content(e, G, EPD_W);
    if (payback) {                              /* (glassine-epdd-desktop's defaults) */
        epd_set_matched(e, 1); epd_set_matched_rule(e, 2, 3); epd_set_nonblock(e, 2);
        epd_set_model(e, 2, 0); epd_set_heal(e, 2, 2); epd_set_snap(e, 1);
    }
    return e;
}
static uint32_t sub(epd_engine *e, epd_rect r, int mode, int full)
{
    for (int y = r.y; y < r.y + r.h; y++) memcpy(gsub + (size_t)y * EPD_W + r.x, G + (size_t)y * EPD_W + r.x, (size_t)r.w);
    return epd_submit(e, r, mode, full);
}
static void fill(epd_rect r, int kind)
{
    static const uint8_t grey[4] = { 0, 96, 192, 255 };
    int ph = rn(4);
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            int k = ((x >> 4) + (y >> 4) + ph) & 3;
            G[(size_t)y * EPD_W + x] = kind ? grey[k] : (k & 1 ? 255 : 0);
        }
}

/* one schedule, checked: what it claimed */
static long n_claimed, n_newer, n_a2;
static int a2or[EPD_MAX_UPD];                   /* run slot: an A2 run of an A2_OR_DU update */
static void sched(epd_engine *e, const char *where)
{
    epd_state_get(e, lv0, tg0, bz0, NULL, NULL, NULL);
    epd_schedule(e);
    epd_state_get(e, lv1, tg1, bz1, NULL, NULL, NULL);
    for (int s = 0; s < EPD_RUN_SLOTS; s++) {   /* (an A2_OR_DU's A2 run: its DU twin has its id) */
        a2or[s] = 0;
        if (e->run[s].nframes && e->run[s].mode == EPD_A2 && !e->run[s].payback)
            for (int t = 0; t < EPD_RUN_SLOTS; t++)
                if (t != s && e->run[t].nframes && e->run[t].id == e->run[s].id && e->run[t].mode == EPD_DU) a2or[s] = 1;
    }
    long bad = 0, unfit = 0;
    for (size_t i = 0; i < EPD_NPX; i++) {
        if (!bz1[i] || (bz0[i] == bz1[i] && tg0[i] == tg1[i])) continue;
        n_claimed++;
        if (tg1[i] != lev(G[i])) bad++;
        if (lev(G[i]) != lev(gsub[i])) n_newer++;
        int s = bz1[i] - 1;
        if (s < EPD_RUN_SLOTS && e->run[s].mode == EPD_A2 && a2or[s]) {
            n_a2++;
            if (!bw(tg1[i]) || !bw(lv0[i])) unfit++;
        }
    }
    CHECK(bad == 0, "%s: %ld claimed pixels' target is not the plane's level now", where, bad);
    CHECK(unfit == 0, "%s: %ld pixels an A2_OR_DU's A2 run took are not black/white -> black/white", where, unfit);
}
static void frame(epd_engine *e, const char *where)
{
    sched(e, where);
    epd_advance(e, NULL, NULL);
}
static void drain(epd_engine *e, const char *where)
{
    for (int k = 0; k < 100000 && !epd_idle(e); k++) frame(e, where);
}
static long differ(epd_engine *e)
{
    epd_state_get(e, lv1, NULL, NULL, NULL, NULL, NULL);
    long n = 0;
    for (size_t i = 0; i < EPD_NPX; i++) n += lv1[i] != lev(G[i]);
    return n;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: epd-content-test <wbf> [steps]\n"); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    fseek(f, 0, SEEK_END); wbfn = ftell(f); fseek(f, 0, SEEK_SET);
    wbf = malloc((size_t)wbfn);
    if (fread(wbf, 1, (size_t)wbfn, f) != (size_t)wbfn) return 2;
    fclose(f);
    int steps = argc > 2 ? atoi(argv[2]) : 600;
    const char *cs = getenv("GLASSINE_CLAIM_STATE");

    /* late: an update waits behind a GC16 over its rect; its rect is written
     * again before it starts; the next schedule claims the newer content */
    for (int pb = 0; pb < 2; pb++) {
        epd_engine *e = fresh(pb);
        epd_rect r = { 400, 300, 600, 400 };
        for (int y = r.y; y < r.y + r.h; y++) memset(G + (size_t)y * EPD_W + r.x, 0x80, (size_t)r.w);
        sub(e, r, EPD_GC16, 0);
        frame(e, "late");                       /* (runs) */
        for (int y = r.y; y < r.y + r.h; y++) memset(G + (size_t)y * EPD_W + r.x, 0x00, (size_t)r.w);
        sub(e, r, EPD_DU, 0);                   /* waits: its pixels head elsewhere */
        for (int y = r.y; y < r.y + r.h; y++)   /* (written again, its submit not yet) */
            for (int x = r.x; x < r.x + r.w; x++) G[(size_t)y * EPD_W + x] = (x / 50 + y / 50) & 1 ? 0xff : 0x00;
        long newer0 = n_newer;
        int started = 0;
        for (int k = 0; k < 2000 && !started; k++) {
            epd_state_get(e, NULL, NULL, bz0, NULL, NULL, NULL);
            frame(e, "late");                   /* (sched checks: the claim's targets = the plane now) */
            for (int s = 0; s < EPD_RUN_SLOTS; s++) if (e->run[s].nframes && e->run[s].mode == EPD_DU) started = 1;
        }
        CHECK(started, "late (payback %d): the DU never started", pb);
        CHECK(n_newer > newer0, "late (payback %d): the claim did not read content newer than its submit", pb);
        sub(e, r, EPD_DU, 0);                   /* (the write's own submit) */
        drain(e, "late");
        long d = differ(e);
        CHECK(d == 0, "late (payback %d): drained, %ld px not the plane's", pb, d);
        printf("epd-content: late (payback %d, %s): %s\n", pb, cs ? cs : "default", fails ? "FAIL" : "ok");
    }

    /* random */
    for (int pb = 0; pb < 2; pb++) {
        epd_engine *e = fresh(pb);
        rs = 777u + (uint32_t)pb;
        long c0 = n_claimed, w0 = n_newer, a0 = n_a2;
        epd_rect owed[8];
        int nowed = 0;
        for (int k = 0; k < steps; k++) {
            int op = rn(10);
            if (op < 5) {                       /* a write, its submit now or after the next frame */
                int w = 16 + rn(700), h = 16 + rn(500);
                epd_rect r = { rn(EPD_W - w), rn(EPD_H - h), w, h };
                int m = rn(6);
                int mode = m < 2 ? EPD_DU : m < 3 ? EPD_GC16 : EPD_MODE_A2LEN(EPD_A2_OR_DU, rn(4));
                fill(r, mode == EPD_GC16 || rn(3) == 0);
                if (rn(3) == 0 && nowed < 8) {   /* late: a frame between write and submit */
                    owed[nowed++] = r;
                    continue;
                }
                sub(e, r, mode, rn(20) == 0);
            } else {
                frame(e, "random");
                for (int i = 0; i < nowed; i++) sub(e, owed[i], EPD_MODE_A2LEN(EPD_A2_OR_DU, 2), 0);
                nowed = 0;
            }
        }
        for (int i = 0; i < nowed; i++) sub(e, owed[i], EPD_DU, 0);
        drain(e, "random");
        long d = differ(e);
        CHECK(d == 0, "random (payback %d): drained, %ld px not the plane's", pb, d);
        CHECK(n_newer > w0, "random (payback %d): no claim read content newer than its submit (the window not exercised)", pb);
        printf("epd-content: random (payback %d, %s): %d steps, %ld pixels claimed, %ld of them newer than their submit, %ld by A2_OR_DU's A2 runs\n",
               pb, cs ? cs : "default", steps, n_claimed - c0, n_newer - w0, n_a2 - a0);
    }
    printf("epd-content: %s (%d failures)\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
