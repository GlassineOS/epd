/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The run end (the melt, or the GC16) and a new motion step: how long the step waits for the pixels the run end
 * is still driving, and run_end_preempt (the step takes them at the next frame boundary).
 *   epd-runend-test WBF            checks (the synthetic waveform, or a real one)
 *   epd-runend-test WBF measure    the table of waits (no checks), for the docs */
#include "epd-engine.h"
#include "epd-melt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern int epd_dc_pay_melt __attribute__((weak));
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL " __VA_ARGS__); printf("\n"); } else { printf("ok   " __VA_ARGS__); printf("\n"); } } while (0)
static uint8_t img[EPD_W * EPD_H];

#define BX 200
#define BY 200
#define BW 320
#define BH 320
static const int lvl[4] = { 26, 22, 18, 14 };
static int band(int x) { return (x - BX) * 4 / BW; }
static uint8_t grey_of(int level) { return (uint8_t)(255 - 17 * (30 - level) / 2); }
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

/* the engine as the daemon runs it (payback=on: matched cuts, non-blocking + preempting payback, panel model, heal, snap) */
static epd_engine *mk(const uint8_t *w, long n)
{
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, w, n, 24)) exit(2);
    epd_set_content(e, img, EPD_W);
    epd_set_matched(e, 1);
    epd_set_matched_rule(e, 2, 3);
    epd_set_nonblock(e, 2);
    epd_set_model(e, 2, 0);
    epd_set_heal(e, 2, 2);
    epd_set_snap(e, 1);
    return e;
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

/* a dithered picture as an A2 run leaves it, then its greys as the content */
static void to_rails(epd_engine *e, epd_rect a, epd_rect all)
{
    memset(img, 255, sizeof img);
    epd_submit(e, all, EPD_GC16, 1); drain(e);
    set_dither(0);
    epd_submit(e, a, EPD_A2, 0); drain(e);
}

typedef struct { int on_off; int mode_melt; int rail; int paymelt, paywhite; int idlepay; int text; } cfg;

static int runlen(const epd_engine *e, uint32_t id, int *nruns)
{
    int n = 0, k = 0;
    for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == id) { k++; if (e->run[s].nframes > n) n = e->run[s].nframes; }
    if (nruns) *nruns = k;
    return n;
}

/* one scenario: the run end over the area, `after` frames later a motion step (A2, cut 3) over `m` with new dithered
 * content. Returns the frames the step waited (from its submit to its first drive frame); *len the run end's length,
 * *rem the frames it still had when the step arrived */
static int scenario(const uint8_t *w, long nw, const cfg *c, int after, epd_rect m, int *len, int *rem, int *idle_wait)
{
    epd_engine *e = mk(w, nw);
    epd_rect all = { 0, 0, EPD_W, EPD_H }, a = { BX, BY, BW, BH };
    if (&epd_dc_pay_melt) epd_dc_pay_melt = c->paymelt;
    to_rails(e, a, all);
    if (!c->text) set_greys();
    uint32_t id = epd_submit(e, a, c->mode_melt ? EPD_MODE_A2LEN(EPD_MELT, c->rail) : EPD_GC16, c->rail ? 2 : 0);
    epd_schedule(e);
    *len = runlen(e, id, NULL);
    long busy0 = 0;
    for (int y = BY; y < BY + BH; y++) for (int x = BX; x < BX + BW; x++) busy0 += epd_px_busy(e, (size_t)y * EPD_W + x) != 0;
    *idle_wait = (int)(busy0 * 100 / (BW * BH));
    int k = 0;
    while (k < after) { step(e); k++; }
    *rem = 0;
    for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == id && e->run[s].nframes - e->run[s].frame > *rem) *rem = e->run[s].nframes - e->run[s].frame;
    if (c->idlepay) { drain(e); if (&epd_dc_pay_melt) epd_dc_pay_melt = c->paymelt; *rem = (int)epd_idle_pay(e, BY, BY + BH, 4); *len = runlen(e, e->next_id - 1, NULL); }
    for (int y = m.y; y < m.y + m.h; y++) for (int x = m.x; x < m.x + m.w; x++) img[(size_t)y * EPD_W + x] = dith(x, y, 15, 3) ? 255 : 0;
    uint32_t sid = epd_submit(e, m, EPD_MODE_A2LEN(EPD_A2_OR_DU, 3), 0);
    int wait = 0;
    for (;; wait++) {
        epd_schedule(e);
        int started = 0;
        for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == sid) started = 1;
        if (started || wait > 400) break;
        int dirty[2] = { EPD_LINES, 0 };
        static uint32_t words[EPD_WORDS];
        epd_render(e, words, dirty);
        epd_advance(e, NULL, NULL);
    }
    epd_free(e); free(e);
    return wait;
}

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, 2); long n = ftell(f); rewind(f);
    uint8_t *w = malloc(n); if (fread(w, 1, n, f) != (size_t)n) return 2; fclose(f);
    int measure = argc > 2 && !strcmp(argv[2], "measure");
    epd_rect m = { BX + 60, BY + 40, 160, 200 };
    if (measure) {
        static const struct { const char *name; cfg c; } rows[] = {
            { "gc16 partial",                 { 0, 0, 0, 0, 0, 0, 0 } },
            { "melt (table only)",            { 0, 1, 0, 0, 0, 0, 0 } },
            { "melt, melt_rail=4 (flash)",    { 0, 1, 4, 0, 0, 0, 0 } },
            { "melt, rail 4, pay_melt 4",     { 0, 1, 4, 4, 1, 0, 0 } },
        };
        for (int text = 0; text < 2; text++) {
            printf("content: %s\n", text ? "text (the A2 run already left the rails the content has)" : "greys (a picture: every pixel changes)");
            for (unsigned i = 0; i < sizeof rows / sizeof *rows; i++)
                for (int after = 1; after <= 21; after += 10) {
                    int len, rem, busy;
                    cfg c = rows[i].c; c.text = text;
                    int wt = scenario(w, n, &c, after, m, &len, &rem, &busy);
                    printf("  %-27s step %2d frames after the run end: run %2d frames, %2d left, %3d%% of the area busy, the step waited %2d\n", rows[i].name, after, len, rem, busy, wt);
                }
        }
        {
            cfg c = { 0, 1, 4, 0, 0, 1, 1 };
            int len, rem, busy;
            int wt = scenario(w, n, &c, 1, m, &len, &rem, &busy);
            printf("idle payback (dc_pay_idle 4) over the area, a step right after: %d pixels paid, its run %d frames, the step waited %d\n", rem, len, wt);
        }
        return 0;
    }
    return fails != 0;
}
