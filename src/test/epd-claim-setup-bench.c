/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-claim-setup-bench <wbf> [-r REPS] [-t BANDS]: the drive thread's serial cost of
 * starting a big partial GC16 claim, and that the DC payback pass (pay_pass, claim_start)
 * still does what it did.
 *
 * 1. the comparison: pay_pass (rows, in bands) against pay_pass_ref (the one-pixel-at-a-time
 *    pass it replaced, kept below) on the same state (a scroll's, then random ones), in the
 *    arrays, packed and check states: the return, the paypass, the stats, every state byte
 *    and the packed row marks must be equal, serial and in BANDS bands.
 * 2. the timing: a scroll's run-end cleanup (a full-window GC16, 2.4 Mpx) in the engine's
 *    daily configuration (packed state, DC payback on), pay_pass_ref / pay_pass serial /
 *    pay_pass banded, ms and ns per claimed pixel; and the claim's own plan + pix + start. */
#define _GNU_SOURCE
#include <pthread.h>
#include "../epd-engine.c"
#include "test-rand.h"

/* ---- the reference: pay_pass as it was (one pixel at a time through epd_px_*) ------- */
static uint8_t ref_kq[EPD_NPX];         /* (the drive thread only) a pixel's class */

static inline void ref_put(epd_engine *e, size_t i, int busy, int dc)
{
    if (e->level) { e->busy[i] = (uint8_t)busy; e->dc[i] = (int16_t)dc; }
    if (e->pk) pk_put(e->pk, i, EPD_F_BUSY | EPD_F_DC, 0, 0, busy, 0, dc, 0);
}

/* 1 if some pixels were moved to payback slots (pp: what to start) */
static int pay_pass_ref(epd_engine *e, const epd_pend *p, const epd_claim_plan *pl, const claim_runs *cr, const epd_claim_out *out, paypass *pp)
{
    const int sl = p->sleep && p->full && !p->flash;           /* (the sleep screen's refresh: nobody watches it) */
    const int wf = p->wflash && !sl && !(p->full && !p->flash);
    int *cp = sl ? &epd_dc_pay_sleep : p->full && !p->flash ? &epd_dc_pay_full : wf ? &epd_dc_pay_flash : &epd_dc_pay_run;
    int cap = __atomic_load_n(cp, __ATOMIC_RELAXED);
    if (cap < 0) cap = sl ? KNOB_DEF(epd_dc_pay_sleep) : p->full && !p->flash ? KNOB_DEF(epd_dc_pay_full) : wf ? KNOB_DEF(epd_dc_pay_flash) : KNOB_DEF(epd_dc_pay_run);   /* (not set: the env's or the first value) */
    if (cap <= 0 || EPD_MODE_BASE(cr->ma) != EPD_GC16 || cr->sd >= 0 || cr->sa < 0 || out->x1[EPD_CL_A] < 0) return 0;
    if (cap > PAY_KMAX) cap = PAY_KMAX;
    paytab *m = pay_tab(e, p->full, EPD_GC16, 0);   /* (the reference is the GC16 pass only: the melt returns above) */
    if (!m) return 0;
    int lad[8], nl = 0;                 /* the classes: 1, 2, 4, ... < cap, cap */
    for (int k = 1; k < cap && nl < 7; k *= 2) lad[nl++] = k;
    lad[nl++] = cap;
    const epd_rect r = (epd_rect){ pl->r.x + out->x0[EPD_CL_A], pl->r.y + out->y0[EPD_CL_A],
                                   out->x1[EPD_CL_A] - out->x0[EPD_CL_A] + 1, out->y1[EPD_CL_A] - out->y0[EPD_CL_A] + 1 };
    uint64_t cnt[PAY_KMAX + 1] = { 0 };
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            size_t i = (size_t)y * EPD_W + x;
            uint8_t k = 0;
            int d = epd_px_dc(e, i);
            if (d > 0) {                /* (a surplus: paid, or counted why not) */
                int t = epd_px_target(e, i);
                if (epd_px_busy(e, i) != pl->oa) e->pay_other++;
                else if (!m->ins[(t << 5 | epd_px_level(e, i)) & 1023]) { if (t == 0 || t == 30) e->pay_none_rail++; else e->pay_none_grey++; }
                else {
                    int want = d < cap ? d : cap;
                    for (int c = 0; c < nl; c++) if (lad[c] <= want) k = (uint8_t)lad[c];
                    cnt[k]++;
                }
            }
            ref_kq[i] = k;
        }
    int taken[PAY_KMAX + 1], nt = 0;
    pp->m = m; pp->J = 0; pp->frames = 0;
    for (int k = 0; k <= PAY_KMAX; k++) { pp->slot[k] = -1; pp->px[k] = 0; pp->r[k] = (epd_rect){ INT32_MAX, INT32_MAX, 0, 0 }; }
    for (int c = 0; c < nl; c++) {
        int k = lad[c];
        if (!cnt[k]) continue;
        int s = slot_free(e, cr->sa, cr->sd, taken, nt, NULL, 0);
        if (s < 0) continue;            /* (no slot: those pixels pay later) */
        taken[nt++] = s; pp->slot[k] = s;
        if (k > pp->J) pp->J = k;
    }
    if (!pp->J) return 0;
    EPD_WIN(e->pk);
    if (e->pk && e->cst == 1) epd_pk_w_rows(e, r.y, r.y + r.h);
    int x1[PAY_KMAX + 1], y1[PAY_KMAX + 1];
    for (int k = 0; k <= PAY_KMAX; k++) x1[k] = y1[k] = -1;
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            size_t i = (size_t)y * EPD_W + x;
            int k = ref_kq[i];
            if (!k || pp->slot[k] < 0) continue;
            ref_put(e, i, pp->slot[k] + 1, epd_px_dc(e, i) - k);
            epd_rect *q = &pp->r[k];
            if (x < q->x) q->x = x;
            if (y < q->y) q->y = y;
            if (x > x1[k]) x1[k] = x;
            if (y > y1[k]) y1[k] = y;
            pp->px[k]++;
            pp->frames += k;
        }
    for (int k = 0; k <= PAY_KMAX; k++)
        if (pp->px[k]) { pp->r[k].w = x1[k] - pp->r[k].x + 1; pp->r[k].h = y1[k] - pp->r[k].y + 1; }
    return 1;
}


/* ---- band ops: n threads per call ------------------------------------------------ */
static void *bo_th(void *a) { void **v = a; ((void (*)(void *, int))v[0])(v[1], (int)(long)v[2]); return NULL; }
static void bo_run(void *ctx, void (*fn)(void *, int), void *arg, int n)
{
    (void)ctx;
    pthread_t t[16];
    void *v[16][3];
    for (int i = 1; i < n; i++) { v[i][0] = (void *)fn; v[i][1] = arg; v[i][2] = (void *)(long)i; pthread_create(&t[i], NULL, bo_th, v[i]); }
    fn(arg, 0);
    for (int i = 1; i < n; i++) pthread_join(t[i], NULL);
}
static const epd_band_ops bops = { bo_run, NULL, NULL, NULL, NULL };

static double tnow(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }

/* ---- the state: saved and compared whole ------------------------------------------- */
typedef struct {
    uint8_t *arr[5];
    int16_t *dc;
    uint32_t *D;
    uint16_t *W;
    uint8_t *T;
    uint64_t rows[EPD_MAX_UPD][(EPD_H + 63) / 64];
    uint64_t other, rail, grey, pay_px;
} snap;
static void snap_take(const epd_engine *e, snap *s, int alloc)
{
    if (e->level) {
        const uint8_t *a[5] = { e->level, e->target, e->busy, e->op, e->stale };
        for (int k = 0; k < 5; k++) { if (alloc) s->arr[k] = malloc(EPD_NPX); memcpy(s->arr[k], a[k], EPD_NPX); }
        if (alloc) s->dc = malloc(EPD_NPX * 2);
        memcpy(s->dc, e->dc, EPD_NPX * 2);
    }
    if (e->pk) {
        if (alloc) { s->D = malloc((size_t)EPD_PK_S * EPD_H * 4); s->W = malloc((size_t)EPD_PK_S * EPD_H * 2); s->T = malloc((size_t)EPD_PK_S * EPD_H); }
        memcpy(s->D, e->pk->D, (size_t)EPD_PK_S * EPD_H * 4); memcpy(s->W, e->pk->W, (size_t)EPD_PK_S * EPD_H * 2);
        memcpy(s->T, e->pk->T, (size_t)EPD_PK_S * EPD_H);
        memcpy(s->rows, e->pk->rows, sizeof s->rows);
    }
    s->other = e->pay_other; s->rail = e->pay_none_rail; s->grey = e->pay_none_grey; s->pay_px = e->pay_px;
}
static void snap_put(epd_engine *e, const snap *s)
{
    if (e->level) {
        uint8_t *a[5] = { e->level, e->target, e->busy, e->op, e->stale };
        for (int k = 0; k < 5; k++) memcpy(a[k], s->arr[k], EPD_NPX);
        memcpy(e->dc, s->dc, EPD_NPX * 2);
    }
    if (e->pk) {
        memcpy(e->pk->D, s->D, (size_t)EPD_PK_S * EPD_H * 4); memcpy(e->pk->W, s->W, (size_t)EPD_PK_S * EPD_H * 2);
        memcpy(e->pk->T, s->T, (size_t)EPD_PK_S * EPD_H);
        memcpy(e->pk->rows, s->rows, sizeof s->rows);
    }
    e->pay_other = s->other; e->pay_none_rail = s->rail; e->pay_none_grey = s->grey; e->pay_px = s->pay_px;
}
static int snap_same(const epd_engine *e, const snap *s)
{
    int ok = 1;
    if (e->level) {
        const uint8_t *a[5] = { e->level, e->target, e->busy, e->op, e->stale };
        for (int k = 0; k < 5; k++) ok &= !memcmp(a[k], s->arr[k], EPD_NPX);
        ok &= !memcmp(e->dc, s->dc, EPD_NPX * 2);
    }
    if (e->pk) {
        ok &= !memcmp(e->pk->D, s->D, (size_t)EPD_PK_S * EPD_H * 4);
        ok &= !memcmp(e->pk->W, s->W, (size_t)EPD_PK_S * EPD_H * 2);
        ok &= !memcmp(e->pk->T, s->T, (size_t)EPD_PK_S * EPD_H);
        ok &= !memcmp(e->pk->rows, s->rows, sizeof s->rows);
    }
    ok &= e->pay_other == s->other && e->pay_none_rail == s->rail && e->pay_none_grey == s->grey;
    return ok;
}

/* what the claim's pixel pass did before pay_pass: the pixels it took are busy in its slot (busy 1) */
static void claim_mark(epd_engine *e, epd_rect r, int pct)
{
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            size_t i = (size_t)y * EPD_W + x;
            if ((int)((i * 2654435761u >> 7) % 100) < pct) epd_px_put(e, i, EPD_F_BUSY, 0, 0, 1, 0, 0, 0);
        }
}

static int fails;
/* one claim's call of pay_pass over rect r, ref vs the new pass (serial, bands) */
static void compare_one(epd_engine *e, epd_rect r, int full, int flash, int nfree, int pct, const char *what)
{
    static snap s0, sr;
    static int have;
    epd_pend p = { .r = r, .mode = EPD_GC16, .full = full, .flash = flash, .id = 1 };
    claim_runs cr = { .sa = 0, .ma = EPD_GC16, .sd = -1 };
    epd_claim_plan pl;
    memset(&pl, 0, sizeof pl);
    pl.r = r; pl.oa = cr.sa + 1;
    epd_claim_out out;
    memset(&out, 0, sizeof out);
    for (int k = 0; k < EPD_CL_OWNERS; k++) { out.x0[k] = out.y0[k] = INT32_MAX; out.x1[k] = out.y1[k] = -1; }
    out.x0[EPD_CL_A] = 0; out.y0[EPD_CL_A] = 0; out.x1[EPD_CL_A] = r.w - 1; out.y1[EPD_CL_A] = r.h - 1;
    memset(e->run, 0, sizeof e->run);
    for (int s = 1; s < EPD_RUN_SLOTS - nfree; s++) e->run[s].nframes = 5;      /* (occupied: nfree slots left, slot 0 is the claim's) */
    claim_mark(e, r, pct);
    snap_take(e, &s0, !have); snap_take(e, &sr, !have); have = 1;
    paypass ppr = { 0 };
    int rr = pay_pass_ref(e, &p, &pl, &cr, &out, &ppr);
    snap_take(e, &sr, 0);
    for (int nb = 1; nb <= 4; nb += 3) {
        snap_put(e, &s0);
        epd_claim_bands = nb;
        e->bops = &bops;
        paypass pp = { 0 };
        int rn = pay_pass(e, &p, &pl, &cr, &out, &pp);
        int ok = rn == rr && snap_same(e, &sr);
        if (rr) {
            ok &= pp.m == ppr.m && pp.J == ppr.J && pp.frames == ppr.frames;
            for (int k = 0; k <= PAY_KMAX; k++)
                ok &= pp.slot[k] == ppr.slot[k] && pp.px[k] == ppr.px[k] && (!pp.px[k] || !memcmp(&pp.r[k], &ppr.r[k], sizeof pp.r[k]));
        }
        if (!ok) { fails++; fprintf(stderr, "epd-claim-setup-bench: DIFFERS (%s, bands %d, full %d flash %d, free %d, ret %d/%d)\n", what, nb, full, flash, nfree, rr, rn); }
    }
    snap_put(e, &s0);
    memset(e->run, 0, sizeof e->run);
}

#define PAGE_H 6000
static uint8_t page[(size_t)EPD_W * PAGE_H], canvas[EPD_W * EPD_H];

static void scroll(epd_engine *e, epd_rect win, int steps, int *off, int *step)
{
    static const int cuts[] = { 8, 6, 4, 2 };
    for (int s = 0; s < steps; s++) {
        for (int g = 0; g < 400 && !(epd_frames_until_free(e, win) <= 1 && e->npend == 0); g++) { epd_schedule(e); epd_advance(e, NULL, NULL); }
        *off = (*off + 36) % (PAGE_H - win.h);
        for (int y = win.y; y < win.y + win.h; y++) memcpy(canvas + (size_t)y * EPD_W, page + (size_t)(*off + y - win.y) * EPD_W, EPD_W);
        epd_submit(e, win, EPD_MODE_A2LEN(EPD_A2_OR_DU, cuts[(*step)++ % 4]), 0);
        epd_schedule(e); epd_advance(e, NULL, NULL);
    }
    for (int g = 0; g < 2000 && (e->nrun || e->npend); g++) { epd_schedule(e); epd_advance(e, NULL, NULL); }
}

static void fuzz(epd_engine *e, epd_rect r, unsigned seed)
{
    srand(seed);
    int mix = seed % 3;
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            size_t i = (size_t)y * EPD_W + x;
            int busy = rand() % 8 ? 0 : rand() % 3 ? 1 : 1 + rand() % 5;       /* (1 is the claim's slot 0: oa) */
            int dc = rand() % 4 ? (rand() % 6) - 3 : (rand() % 3 ? rand() % 12 : rand() % 400 - 100);
            if (mix == 1) dc = rand() % 3 ? 0 : 1 + rand() % 60;
            int tg = rand() % 5 ? rand() % 31 : (rand() & 1 ? 0 : 30);
            epd_px_put(e, i, EPD_F_ALL, rand() % 31, tg, busy, rand() % 64, dc, rand() & 1);
        }
    if (e->pk && e->cst == 1) for (size_t q = 0; q < (size_t)EPD_PK_S * EPD_H; q += 97) e->pk->W[q] = EPD_PK_FIN;   /* (finished words: resolved by the pass) */
}

static void timing(epd_engine *e, epd_rect win, int reps, int nb)
{
    static snap s0;
    claim_mark(e, win, 100);
    epd_pend p = { .r = win, .mode = EPD_GC16, .full = 1, .id = 1 };
    claim_runs cr = { .sa = 0, .ma = EPD_GC16, .sd = -1 };
    epd_claim_plan pl;
    memset(&pl, 0, sizeof pl);
    pl.r = win; pl.oa = 1;
    epd_claim_out out;
    memset(&out, 0, sizeof out);
    for (int k = 0; k < EPD_CL_OWNERS; k++) { out.x0[k] = out.y0[k] = INT32_MAX; out.x1[k] = out.y1[k] = -1; }
    out.x0[EPD_CL_A] = 0; out.y0[EPD_CL_A] = 0; out.x1[EPD_CL_A] = win.w - 1; out.y1[EPD_CL_A] = win.h - 1;
    snap_take(e, &s0, 1);
    double best[3] = { 1e9, 1e9, 1e9 };
    uint64_t paid = 0;
    for (int rep = 0; rep < reps; rep++)
        for (int m = 0; m < 3; m++) {
            snap_put(e, &s0);
            memset(e->run, 0, sizeof e->run);
            epd_claim_bands = m == 2 ? nb : 1;
            paypass pp = { 0 };
            double t0 = tnow();
            int r = m == 0 ? pay_pass_ref(e, &p, &pl, &cr, &out, &pp) : pay_pass(e, &p, &pl, &cr, &out, &pp);
            double dt = tnow() - t0;
            if (dt < best[m]) best[m] = dt;
            paid = 0;
            for (int k = 0; k <= PAY_KMAX; k++) paid += pp.px[k];
            (void)r;
        }
    snap_put(e, &s0);
    double px = (double)win.w * win.h;
    printf("pay_pass over %.0f px (%llu paid): before (one pixel at a time) %.2f ms = %.2f ns/px; rows %.2f ms = %.2f ns/px; rows in %d bands %.2f ms = %.2f ns/px (best of %d)\n",
           px, (unsigned long long)paid, best[0] * 1e3, best[0] * 1e9 / px, best[1] * 1e3, best[1] * 1e9 / px, nb, best[2] * 1e3, best[2] * 1e9 / px, reps);
}

/* the run-end cleanup claim itself: a full-window GC16 (full 1: the daily run end) after a
 * scroll, epd_sched_t's plan + pix + start (the drive thread's `ser` and `pix`), the best of reps */
static void cleanup_claim(epd_engine *e, epd_rect win, int reps, int nb, int *off, int *step)
{
    double bp = 1e9, bs = 1e9, bx = 1e9;
    unsigned long long px = 0;
    epd_claim_bands = nb;
    e->bops = &bops;
    for (int rep = 0; rep < reps; rep++) {
        scroll(e, win, 12, off, step);
        memset(&epd_sched_t, 0, sizeof epd_sched_t);
        epd_submit(e, win, EPD_GC16, 1);
        epd_sched_prof = 1;
        for (int g = 0; g < 2000 && !(epd_sched_t.claims && !e->npend); g++) { epd_schedule(e); epd_advance(e, NULL, NULL); }
        epd_sched_prof = 0;
        double ser = epd_sched_t.plan + epd_sched_t.start;
        if (ser < bs) bs = ser;
        if (epd_sched_t.pix < bx) bx = epd_sched_t.pix;
        if (epd_sched_t.plan < bp) bp = epd_sched_t.plan;
        px = epd_sched_t.px;
    }
    printf("cleanup claim, %llu px: plan %.2f ms, pixel passes %.2f ms, plan + start (the `ser`) %.2f ms = %.2f ns/px (best of %d)\n",
           px, bp * 1e3, bx * 1e3, bs * 1e3, bs * 1e9 / (double)(px ? px : 1), reps);
}

int main(int argc, char **argv)
{
    epd_dc_leak = 0;      /* (the reference pay_pass has no leak: the shipped default 20 leaks the rows it looks at) */
    if (argc < 2) { fprintf(stderr, "usage: %s <wbf> [-r reps] [-t bands]\n", argv[0]); return 2; }
    int reps = 8, nb = 4;
    for (int i = 2; i + 1 < argc; i++) { if (!strcmp(argv[i], "-r")) reps = atoi(argv[i + 1]); if (!strcmp(argv[i], "-t")) nb = atoi(argv[i + 1]); }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    fseek(f, 0, SEEK_END); size_t wn = (size_t)ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *wbf = malloc(wn);
    if (fread(wbf, 1, wn, f) != wn) return 2;
    fclose(f);
    memset(page, 255, sizeof page);
    srand(5);
    for (int line = 0; line < PAGE_H / 40; line++)
        for (int x = 40; x < EPD_W - 40; x += 14 + rand() % 6) {
            int h = 14 + rand() % 6, y0 = line * 40 + 10;
            for (int y = y0; y < y0 + h; y++)
                for (int k = 0; k < 9; k++) { int v = rand() % 4; page[(size_t)y * EPD_W + x + k] = v == 0 ? 0 : v == 1 ? 96 : v == 2 ? 192 : 255; }
        }
    static const char *const states[] = { "arrays", "packed", "check" };
    static epd_engine E;
    const epd_rect win = { 0, 60, EPD_W, 1300 };
    for (int si = 0; si < 3; si++) {
        setenv("GLASSINE_CLAIM_STATE", states[si], 1);
        memset(&E, 0, sizeof E);
        if (epd_init(&E, wbf, wn, 24)) { fprintf(stderr, "wbf\n"); return 1; }
        epd_set_content(&E, canvas, EPD_W);
        epd_assume(&E, 30);
        epd_set_matched(&E, 1); epd_set_matched_rule(&E, 2, 3); epd_set_nonblock(&E, 2);
        epd_set_model(&E, 2, 0); epd_set_heal(&E, 2, 2); epd_set_snap(&E, 1);
        epd_dc_pay_run = 4; epd_dc_pay_full = 48;
        int off = 0, step = 0;
        memset(canvas, 255, sizeof canvas);
        scroll(&E, win, 24, &off, &step);
        if (si == 1) cleanup_claim(&E, win, reps, nb, &off, &step);     /* (first: the comparisons mark pixels busy) */
        for (int v = 0; v < 4; v++) {                   /* a scroll's state, whole and partial rects, both caps, slots short */
            epd_rect r = v & 1 ? (epd_rect){ 100, 200, 1301, 777 } : win;
            compare_one(&E, r, v >> 1, 0, 7, 100, "scroll");
            compare_one(&E, r, 0, 0, v, 80, "scroll");
        }
        if (si == 1) timing(&E, win, reps, nb);
        for (unsigned seed = 1; seed <= 9; seed++) {
            epd_rect r = { (int)(seed * 37) % 300, (int)(seed * 53) % 200, 900 + (int)(seed * 61) % 500, 400 + (int)(seed * 29) % 500 };
            fuzz(&E, r, seed);
            for (int full = 0; full < 2; full++) compare_one(&E, r, full, full && seed % 2, seed % 4 ? 7 : 1 + seed % 3, 30 + (int)seed * 7, "fuzz");
        }
        printf("epd-claim-setup-bench: %s state done\n", states[si]);
    }
    if (fails) { printf("epd-claim-setup-bench: %d FAIL\n", fails); return 1; }
    printf("epd-claim-setup-bench: pay_pass == the one-pixel-at-a-time pass in every state, 1 and %d bands\n", 4);
    return 0;
}
