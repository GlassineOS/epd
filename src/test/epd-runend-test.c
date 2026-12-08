/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The run end (the melt, or the GC16) and a new motion step: how long the step waits for the pixels the run end
 * is still driving, and run_end_preempt (the step takes them at the next frame boundary, epd_runend_line).
 *   epd-runend-test WBF            checks (the synthetic waveform, or a real one)
 *   epd-runend-test WBF measure    the table of waits (no checks), for docs/knobs.md
 *   epd-runend-test WBF hash       the state after a preempted run end: the claim states must agree (run.sh) */
#include "epd-engine.h"
#include "epd-melt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern int epd_dc_pay_melt __attribute__((weak));
extern int epd_dc_pay_white __attribute__((weak));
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


typedef struct { int melt, rail, pay, text, preempt; } cfg;     /* melt: EPD_MELT (else the GC16 run end), rail: melt_rail, pay: dc_pay_melt, text: the content the A2 run left */

static unsigned long long fnv(unsigned long long h, const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n--) h = (h ^ *b++) * 0x100000001b3ull;
    return h;
}

static int runlen(const epd_engine *e, uint32_t id)
{
    int n = 0;
    for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == id && e->run[s].nframes > n) n = e->run[s].nframes;
    return n;
}
static int left(const epd_engine *e, uint32_t id)
{
    int n = 0;
    for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == id && e->run[s].nframes - e->run[s].frame > n) n = e->run[s].nframes - e->run[s].frame;
    return n;
}

typedef struct {
    int len, rem, wait, busy_pct;       /* the run end's frames, what it had left at the step, the step's wait, % of the area busy */
    int bad_in, bad_out, bad_end;       /* pixels off the content: in the step, outside it, after the next run end over everything */
    long over;                          /* black/white pixels >= 2 frames short of their level at the end (the panel model) */
    uint64_t cut, done;
    unsigned long long hash;
} res;

static epd_rect box_a = { BX, BY, BW, BH }, box_m = { BX + 60, BY + 40, 160, 200 };

static int is_rail(int l) { return l == 0 || l == 30; }

/* the run end at frame `after` meets a step over m (A2 cut 3, new dithered content) */
static void scenario(const uint8_t *w, long nw, const cfg *c, int after, res *o)
{
    memset(o, 0, sizeof *o);
    epd_engine *e = mk(w, nw);
    epd_rect all = { 0, 0, EPD_W, EPD_H }, a = box_a, m = box_m;
    epd_run_end_preempt = c->preempt;
    epd_melt_rail = c->rail;
    if (&epd_dc_pay_melt) epd_dc_pay_melt = c->pay;
    if (&epd_dc_pay_white) epd_dc_pay_white = c->pay ? 1 : 0;
    to_rails(e, a, all);
    if (!c->text) set_greys();
    const int mode = c->melt ? EPD_MODE_A2LEN(EPD_MELT, c->rail) : EPD_GC16;
    uint32_t id = c->melt ? epd_submit(e, a, mode, c->rail ? 2 : 0) : epd_submit_runend(e, a, mode, c->rail ? 2 : 0);
    epd_schedule(e);
    o->len = runlen(e, id);
    long busy0 = 0;
    for (int y = BY; y < BY + BH; y++) for (int x = BX; x < BX + BW; x++) busy0 += epd_px_busy(e, (size_t)y * EPD_W + x) != 0;
    o->busy_pct = (int)(busy0 * 100 / (BW * BH));
    for (int k = 0; k < after; k++) step(e);
    o->rem = left(e, id);
    for (int y = m.y; y < m.y + m.h; y++) for (int x = m.x; x < m.x + m.w; x++) img[(size_t)y * EPD_W + x] = dith(x, y, 15, 3) ? 255 : 0;
    uint32_t sid = epd_submit(e, m, EPD_MODE_A2LEN(EPD_A2_OR_DU, 3), 0);
    for (;; o->wait++) {
        epd_schedule(e);
        int started = 0;
        for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == sid) started = 1;
        if (started || o->wait > 400) break;
        step(e);       /* (schedule again inside: nothing new starts in one frame) */
    }
    drain(e);
    for (int y = BY; y < BY + BH; y++)
        for (int x = BX; x < BX + BW; x++) {
            const int in = x >= m.x && x < m.x + m.w && y >= m.y && y < m.y + m.h;
            const int l = epd_px_level(e, (size_t)y * EPD_W + x);
            const int want = in ? (img[(size_t)y * EPD_W + x] ? 30 : 0) : c->text ? (dith(x, y, lvl[band(x)], 0) ? 30 : 0) : lvl[band(x)];
            if (in) o->bad_in += l != want; else o->bad_out += l != want;
        }
    /* the next run end over the area, the content greys everywhere: the same levels as without a pre-emption */
    set_greys();
    uint32_t id2 = c->melt ? epd_submit(e, a, mode, c->rail ? 2 : 0) : epd_submit_runend(e, a, mode, 2);
    (void)id2;
    drain(e);
    for (int y = BY; y < BY + BH; y++)
        for (int x = BX; x < BX + BW; x++) o->bad_end += epd_px_level(e, (size_t)y * EPD_W + x) != lvl[band(x)];
    double mean; long over;
    epd_op_stats(e, 2, &mean, &over);
    o->over = over;
    o->cut = e->runend_cut; o->done = e->runend_done;
    static uint8_t lv[EPD_NPX], tg[EPD_NPX], bz[EPD_NPX], op[EPD_NPX], st[EPD_NPX];
    static int16_t dc[EPD_NPX];
    epd_state_get(e, lv, tg, bz, op, dc, st);
    unsigned long long h = 0xcbf29ce484222325ull;
    h = fnv(h, lv, sizeof lv); h = fnv(h, tg, sizeof tg); h = fnv(h, bz, sizeof bz); h = fnv(h, op, sizeof op); h = fnv(h, dc, sizeof dc); h = fnv(h, st, sizeof st);
    o->hash = h;
    epd_free(e); free(e);
}

static const struct { const char *name; cfg c; } CFG[] = {
    { "GC16 run end",                 { 0, 0, 0, 0, 1 } },
    { "melt",                         { 1, 0, 0, 0, 1 } },
    { "melt, melt_rail=4 (a flash)",  { 1, 4, 0, 0, 1 } },
    { "melt, rail 4, dc_pay_melt 4",  { 1, 4, 4, 0, 1 } },
};
#define NCFG ((int)(sizeof CFG / sizeof *CFG))

/* the pixels one lane line / one pending takes, checked against what the tables say, independently of the engine's own */
static void api_check(const uint8_t *w, long nw, int melt, int rail, int pay, int after)
{
    epd_engine *e = mk(w, nw);
    epd_rect all = { 0, 0, EPD_W, EPD_H }, a = box_a;
    epd_run_end_preempt = 1; epd_melt_rail = rail;
    if (&epd_dc_pay_melt) epd_dc_pay_melt = pay;
    if (&epd_dc_pay_white) epd_dc_pay_white = pay ? 1 : 0;
    to_rails(e, a, all);
    set_greys();
    static int16_t dc0[BW * BH];
    static uint8_t lv0[BW * BH];
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x;
        dc0[y * BW + x] = (int16_t)epd_px_dc(e, i); lv0[y * BW + x] = (uint8_t)epd_px_level(e, i);
    }
    if (melt) epd_submit(e, a, EPD_MODE_A2LEN(EPD_MELT, rail), rail ? 2 : 0); else epd_submit_runend(e, a, EPD_GC16, rail ? 2 : 0);
    epd_schedule(e);
    for (int k = 0; k < after; k++) step(e);
    /* the run's frames by slot, as the tables of the claim: what each pixel's own run drives */
    static int slot[BW * BH], to[BW * BH];
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        size_t i = (size_t)(BY + y) * EPD_W + BX + x;
        slot[y * BW + x] = epd_px_busy(e, i) - 1; to[y * BW + x] = epd_px_target(e, i);
    }
    const int R = e->op_r;
    int dcclaim = 0, nbusy = 0;
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        const int j = y * BW + x, s = slot[j];
        if (s < 0) continue;
        nbusy++;
        const epd_run *u = &e->run[s];
        const int idx = to[j] << 5 | lv0[j];
        int net = 0;
        for (int f = 0; f < u->nframes; f++) { int ph = u->lut[(size_t)f * 1024 + idx] & 3; net += ph == 1 ? -1 : ph == 2 ? 1 : 0; }
        dcclaim += epd_px_dc(e, (size_t)(BY + y) * EPD_W + BX + x) - dc0[j] != net;
    }
    CHECK(!dcclaim, "%s k=%d: the DC record at the run's claim moves by its own table's net (%d of %d busy pixels off)", melt ? "melt" : "GC16", after, dcclaim, nbusy);
    /* the pre-emption over every line of the area (plane levels that differ from each pixel's: every busy pixel is taken) */
    epd_runend_cx cx;
    epd_runend_begin(&cx);
    int taken = 0;
    uint8_t plane[BW];
    for (int y = 0; y < BH; y++) {
        for (int x = 0; x < BW; x++) { int t = to[y * BW + x]; plane[x] = t > 14 ? 0 : 30; }
        taken += epd_runend_line(e, &cx, BY + y, BX, BW, plane, 0);
    }
    epd_runend_end(e, &cx);
    int bad_dc = 0, bad_op = 0, bad_busy = 0, bad_lv = 0, bad_st = 0, nodrive = 0, mid = 0;
    for (int y = 0; y < BH; y++) for (int x = 0; x < BW; x++) {
        const int j = y * BW + x, s = slot[j];
        const size_t i = (size_t)(BY + y) * EPD_W + BX + x;
        if (s < 0) continue;
        const epd_run *u = &e->run[s];
        const int idx = to[j] << 5 | lv0[j];
        int net = 0, pos = lv0[j] >= 30 ? R : R * lv0[j] / 30, rest = 0, driven = 0;
        for (int f = 0; f < u->frame; f++) { int ph = u->lut[(size_t)f * 1024 + idx] & 3; if (ph == 1 || ph == 2) { driven = 1; pos += ph == 2 ? 1 : -1; pos = pos < 0 ? 0 : pos > R ? R : pos; net += ph == 2 ? 1 : -1; } }
        for (int f = u->frame; f < u->nframes; f++) { int ph = u->lut[(size_t)f * 1024 + idx] & 3; rest += ph != 0; }
        bad_busy += epd_px_busy(e, i) != 0;
        bad_dc += epd_px_dc(e, i) - dc0[j] != net;
        if (!rest) {            /* nothing left to drive: finished at once, as the run's end would */
            nodrive++;
            bad_lv += epd_px_level(e, i) != to[j];
        } else {
            mid++;
            bad_op += epd_px_op(e, i) != pos;
            bad_st += !epd_px_stale(e, i);
            const int l = epd_px_level(e, i);
            bad_lv += !(is_rail(l) || (!driven && l == lv0[j]) || (pos == (lv0[j] >= 30 ? R : R * lv0[j] / 30) && l == lv0[j]));
        }
    }
    CHECK(taken == nbusy && cx.cut + cx.done == (uint64_t)nbusy, "%s k=%d: every busy pixel of the run taken (%d of %d; %d cut, %d finished)", melt ? "melt" : "GC16", after, taken, nbusy, mid, nodrive);
    CHECK(!bad_busy && !bad_dc && !bad_op && !bad_lv && !bad_st,
          "%s k=%d: taken pixels: idle, DC = dc0 + the frames driven (%d off), model = the saturating walk (%d off), levels (%d off), stale (%d off), busy (%d)",
          melt ? "melt" : "GC16", after, bad_dc, bad_op, bad_lv, bad_st, bad_busy);
    epd_free(e); free(e);
}

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, 2); long n = ftell(f); rewind(f);
    uint8_t *w = malloc(n); if (fread(w, 1, n, f) != (size_t)n) return 2; fclose(f);
    if (argc > 2 && !strcmp(argv[2], "measure")) {
        for (int text = 0; text < 2; text++) {
            printf("content: %s\n", text ? "text (the A2 run already left the rails the content has)" : "greys (a picture: every pixel changes)");
            for (int i = 0; i < NCFG; i++)
                for (int after = 1; after <= 21; after += 10)
                    for (int pre = 0; pre < 2; pre++) {
                        cfg c = CFG[i].c; c.text = text; c.preempt = pre;
                        res r;
                        scenario(w, n, &c, after, &r);
                        printf("  %-28s step %2d frames after the run end, run_end_preempt=%s: run %2d frames, %2d left, %3d%% of the area busy, the step waited %2d frames\n",
                               CFG[i].name, after, pre ? "on " : "off", r.len, r.rem, r.busy_pct, r.wait);
                    }
        }
        return 0;
    }
    if (argc > 2 && !strcmp(argv[2], "hash")) {
        unsigned long long h = 0xcbf29ce484222325ull;
        for (int i = 0; i < NCFG; i++) for (int after = 0; after < 40; after += 7) {
            res r; scenario(w, n, &CFG[i].c, after, &r);
            h = fnv(h, &r.hash, sizeof r.hash); h = fnv(h, &r.wait, sizeof r.wait);
        }
        printf("runend-hash %016llx\n", h);
        return 0;
    }
    /* 1. a step at every frame of the run end (every 1 of the first 12, then every 3): preempted, the step starts at once and
     * every pixel ends on its content; the same scenario with the knob off waits for the run end and ends on the same levels */
    for (int i = 0; i < NCFG; i++) {
        int bad = 0, late = 0, notsame = 0, ncase = 0, cutsum = 0, wait_off = 0, wait_on = 0, shortfall = 0;
        for (int text = 0; text < 2; text++) {
            cfg c = CFG[i].c; c.text = text;
            res base, r0;
            c.preempt = 0; scenario(w, n, &c, 3, &base);
            for (int after = 0; after <= base.len + 1; after += after < 4 ? 1 : 6) {
                res on, off;
                c.preempt = 1; scenario(w, n, &c, after, &on);
                c.preempt = 0; scenario(w, n, &c, after, &off);
                ncase++;
                bad += on.bad_in + on.bad_out + on.bad_end;
                late += on.wait > 0;
                notsame += off.bad_in + off.bad_out + off.bad_end;
                cutsum += (int)on.cut;
                shortfall += on.over > 0;
                wait_off += off.wait; wait_on += on.wait;
            }
            (void)r0;
        }
        CHECK(!bad && !late, "%s: a step at every frame of the run end: it starts at once (%d late of %d; %d frames waited, %d without the knob), every pixel on its content (%d wrong), after the next run end too",
              CFG[i].name, late, ncase, wait_on, wait_off, bad);
        CHECK(!notsame, "%s: knob off: the step waits for the run end, the same final levels (%d wrong)", CFG[i].name, notsame);
        CHECK(cutsum > 0, "%s: pixels were taken (%d)", CFG[i].name, cutsum);
        CHECK(!shortfall, "%s: the panel model ends with no black/white pixel 2 frames short (%d cases)", CFG[i].name, shortfall);
    }
    /* 2. the DC record, the model and the levels of the pixels taken, against the tables */
    static const int ks[] = { 0, 1, 2, 5, 9, 14, 20, 27, 33, 37 };
    for (unsigned q = 0; q < sizeof ks / sizeof *ks; q++) {
        api_check(w, n, 0, 4, 0, ks[q]);
        api_check(w, n, 1, 0, 0, ks[q]);
        api_check(w, n, 1, 4, 4, ks[q]);
    }
    /* 3. the idle payback: a step right after is not held up by its frames */
    {
        epd_engine *e = mk(w, n);
        epd_rect all = { 0, 0, EPD_W, EPD_H }, a = box_a, m = box_m;
        epd_run_end_preempt = 1; epd_melt_rail = 4;
        if (&epd_dc_pay_melt) epd_dc_pay_melt = 0;
        to_rails(e, a, all);
        set_greys();
        epd_submit(e, a, EPD_MODE_A2LEN(EPD_MELT, 4), 2);
        drain(e);
        long paid = epd_idle_pay(e, BY, BY + BH, 4);
        for (int y = m.y; y < m.y + m.h; y++) for (int x = m.x; x < m.x + m.w; x++) img[(size_t)y * EPD_W + x] = dith(x, y, 15, 3) ? 255 : 0;
        uint32_t sid = epd_submit(e, m, EPD_MODE_A2LEN(EPD_A2_OR_DU, 3), 0);
        epd_schedule(e);
        int started = 0;
        for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == sid) started = 1;
        CHECK(started, "the idle payback (%ld pixels; none on a waveform with no black stretch to pay in) does not hold up a step: it starts in the frame it is submitted", paid);
        drain(e);
        int bad = 0;
        for (int y = m.y; y < m.y + m.h; y++) for (int x = m.x; x < m.x + m.w; x++) bad += epd_px_level(e, (size_t)y * EPD_W + x) != (img[(size_t)y * EPD_W + x] ? 30 : 0);
        CHECK(!bad, "... and its pixels end on the step's content (%d wrong)", bad);
        epd_free(e); free(e);
    }
    /* 4. what is not a run end's is not taken: a plain GC16 over the same pixels, and a line with another run's pixel */
    {
        epd_engine *e = mk(w, n);
        epd_rect all = { 0, 0, EPD_W, EPD_H }, a = box_a, m = box_m;
        epd_run_end_preempt = 1; epd_melt_rail = 0;
        to_rails(e, a, all);
        set_greys();
        uint32_t id = epd_submit(e, a, EPD_GC16, 0);     /* (not epd_submit_runend: a popup's or a page's GC16) */
        epd_schedule(e);
        for (int k = 0; k < 4; k++) step(e);
        int rem = left(e, id);
        for (int y = m.y; y < m.y + m.h; y++) for (int x = m.x; x < m.x + m.w; x++) img[(size_t)y * EPD_W + x] = dith(x, y, 15, 3) ? 255 : 0;
        uint32_t sid = epd_submit(e, m, EPD_MODE_A2LEN(EPD_A2_OR_DU, 3), 0);
        int wait = 0;
        for (;; wait++) {
            epd_schedule(e);
            int started = 0;
            for (int s = 0; s < EPD_MAX_UPD; s++) if (e->run[s].nframes && e->run[s].id == sid) started = 1;
            if (started || wait > 400) break;
            step(e);
        }
        CHECK(wait >= rem - 1 && e->runend_cut == 0, "a plain GC16 is not preempted: the step waited %d of its %d frames, %llu pixels taken", wait, rem, (unsigned long long)e->runend_cut);
        epd_free(e); free(e);
        /* a lane's line: refused where a pixel is busy in a run that is not a run end's */
        e = mk(w, n);
        to_rails(e, a, all);
        set_greys();
        epd_submit_runend(e, a, EPD_GC16, 0);
        epd_schedule(e);
        for (int k = 0; k < 3; k++) step(e);
        for (int y = BY + 8; y < BY + 24; y++) for (int x = BX + 8; x < BX + 24; x++) img[(size_t)y * EPD_W + x] = dith(x, y, 15, 5) ? 255 : 0;
        epd_submit(e, (epd_rect){ BX + 8, BY + 8, 16, 16 }, EPD_A2, 0);   /* its pixels: the run end's, so the step takes them (a payback-free A2) */
        epd_schedule(e);
        for (int k = 0; k < 2; k++) step(e);
        epd_runend_cx cx; epd_runend_begin(&cx);
        uint8_t plane[16]; for (int i = 0; i < 16; i++) plane[i] = (uint8_t)((i & 1) ? 30 : 0);
        int mixed = 0, got = 0;
        for (int y = BY + 8; y < BY + 24; y++) {
            int other = 0;
            for (int x = BX + 8; x < BX + 24; x++) { int b = epd_px_busy(e, (size_t)y * EPD_W + x); other |= b && !e->run[b - 1].preempt; }
            int r = epd_runend_line(e, &cx, y, BX + 8, 16, plane, 1);
            if (other) { mixed++; got += r; }
        }
        epd_runend_end(e, &cx);
        CHECK(!got, "a lane line with a pixel in a run that is not a run end's: nothing taken (%d such lines, %d taken)", mixed, got);
        epd_free(e); free(e);
    }
    epd_run_end_preempt = 1;
    return fails != 0;
}
