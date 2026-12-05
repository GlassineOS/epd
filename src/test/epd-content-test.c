/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-content-test — the content plane (epd_set_content) and fit (I6): an
 * update is a rect and a mode; its pixels are the plane's, read when the
 * engine claims it, and a pixel whose plane level the update's mode cannot
 * show is not driven by it: it is owed to a partial GC16 (epd_owe).
 *
 * epd-content-test <wbf> [steps, default 600] [tear]
 *
 * The oracle, after every schedule (the drive ledger): every pixel a run
 * took, its target is in the fit set of that run's mode (GC16 every level,
 * DU4 its four, DU and A2 black/white; an A2_OR_DU's A2 run black/white from
 * black/white) and, but for a heal run (it holds a pixel where it is), the
 * plane's level now (never the content of an older write). Drained: no owed
 * box waits, the level is the plane's on every pixel, and the last run that
 * drove a pixel whose level changed fits that level (the last driver).
 *
 * late     an update waiting behind a running one, its rect written again
 *          before it starts: its own claim takes the newer content
 * probe    DU 500x500 then GC16 400x600 over 200x200 of it, both pending
 *          behind a running update, apart (their corners touch): the DU
 *          drives no grey (it was 1,120,000 pixel-frames), the GC16 the overlap
 * gap      the same with rects the gap rule keeps apart, overlapping
 * claimed  the greys written while the DU claims, the GC16's submit after it
 * alone    greys submitted as DU, no other update: the owed GC16 drives them
 * kept     the DU half of a cut A2_OR_DU started around payback pixels
 *          (kept), the greys over its rest before that starts
 * job      the DU's claim out as a job (drive_overlap), the greys before it applies
 * full     the queue full while an owed box waits: it waits, then runs
 * bands    two far-apart owed pixels in two claim bands, a pending DU between
 *          them: two tight boxes inside the claim's rect, the DU stays DU
 * ink      a pen piece (epd_submit_ink) over a running GC16, and over a
 *          running and a pending one: it claims its idle pixels in its first
 *          schedule (no order wait, never folded), the rest when free
 * popup    I10 (glassine-epdd-desktop's grab waits for the claim): the DU of
 *          a dithered card, then the greys and their GC16 once the DU has
 *          claimed, with the area free and busy: the DU drives every changed
 *          pixel of the dither, the GC16 the greys after it
 * random   seeded writes (each followed by its submit, some after a frame),
 *          submits of DU, DU4, GC16, A2, cut A2_OR_DU (full now and then) and
 *          frames, payback off and on
 * tear     (argument; run.sh builds it with -fsanitize=thread) a writer
 *          thread writes the plane while banded claims on four threads read it
 *          (the plane's reads are the benign race, tsan-suppressions.txt):
 *          the ledger's fit holds, drained level = plane
 * GLASSINE_CLAIM_STATE picks the claim state (run.sh: packed, arrays). */
#include "../epd-engine.h"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("epd-content: FAIL " __VA_ARGS__); printf("\n"); } } while (0)

static uint8_t *wbf;
static long wbfn;
static uint8_t G[EPD_NPX];                      /* the content plane */
static uint8_t gsub[EPD_NPX];                   /* the plane at the last submit covering a pixel */
static uint8_t lv0[EPD_NPX], tg0[EPD_NPX], bz0[EPD_NPX], lv1[EPD_NPX], tg1[EPD_NPX], bz1[EPD_NPX];
static uint8_t start_lv[EPD_NPX];               /* the levels at a case's start */
static uint8_t lastm[EPD_NPX], lastt[EPD_NPX];  /* the last driver: its mode (0xFF none) and target */
static int tearing;                             /* (tear: the plane moves under the checks) */
static const uint8_t *Gref = G;                 /* the plane as the claims read it (a job: at its start) */

static uint32_t rs = 12345;
static uint32_t rnd(void) { rs = rs * 1103515245u + 12345u; return rs >> 8; }
static int rn(int n) { return (int)(rnd() % (uint32_t)n); }
static uint8_t lev(uint8_t g) { return (g & 0xF0) >> 3; }
static int bw(uint8_t l) { return l == 0 || l == 30; }
static int fit_of(int mode)
{
    int m = EPD_MODE_BASE(mode);
    return m == EPD_GC16 || m == EPD_GL16 || m == EPD_INIT ? 0 : m == EPD_DU4 ? 2 : 1;
}

static epd_engine *E;
static epd_engine *fresh(int payback)
{
    if (E) { epd_free(E); free(E); }
    E = calloc(1, sizeof *E);
    if (epd_init(E, wbf, wbfn, 24)) { printf("epd-content: FAIL wbf\n"); exit(1); }
    memset(G, 255, sizeof G);                   /* (epd_init assumes white) */
    memset(gsub, 255, sizeof gsub);
    memset(lastm, 0xFF, sizeof lastm);
    epd_set_content(E, G, EPD_W);
    if (payback) {                              /* (glassine-epdd-desktop's defaults) */
        epd_set_matched(E, 1); epd_set_matched_rule(E, 2, 3); epd_set_nonblock(E, 2);
        epd_set_model(E, 2, 0); epd_set_heal(E, 2, 2); epd_set_snap(E, 1);
    }
    epd_state_get(E, start_lv, NULL, NULL, NULL, NULL, NULL);
    return E;
}
static void fillr(epd_rect r, uint8_t v)
{
    for (int y = r.y; y < r.y + r.h; y++) memset(G + (size_t)y * EPD_W + r.x, v, (size_t)r.w);
}
static uint32_t sub(epd_engine *e, epd_rect r, int mode, int full)
{
    if (!tearing)
        for (int y = r.y; y < r.y + r.h; y++) memcpy(gsub + (size_t)y * EPD_W + r.x, G + (size_t)y * EPD_W + r.x, (size_t)r.w);
    return epd_submit(e, r, mode, full);
}
/* a pattern over r: kind 0 black/white, 1 greys, 2 DU4's levels */
static void fill(epd_rect r, int kind)
{
    static const uint8_t grey[4] = { 0, 96, 192, 255 }, q4[4] = { 0, 85, 170, 255 };
    int ph = rn(4);
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            int k = ((x >> 4) + (y >> 4) + ph) & 3;
            G[(size_t)y * EPD_W + x] = kind == 1 ? grey[k] : kind == 2 ? q4[k] : (k & 1 ? 255 : 0);
        }
}

/* the drive ledger: one schedule, checked */
static long n_claimed, n_newer, n_unfit, n_stale;
static long led_mode[256];                      /* (pixels taken per mode, this case) */
static void sched(epd_engine *e)
{
    epd_state_get(e, lv0, tg0, bz0, NULL, NULL, NULL);
    epd_schedule(e);
    epd_state_get(e, lv1, tg1, bz1, NULL, NULL, NULL);
    for (size_t i = 0; i < EPD_NPX; i++) {
        if (!bz1[i] || (bz0[i] == bz1[i] && tg0[i] == tg1[i])) continue;
        int s = bz1[i] - 1, m = EPD_MODE_BASE(e->run[s].mode);
        int heal = s >= EPD_RUN_SLOTS;
        n_claimed++;
        led_mode[m]++;
        uint8_t t = tg1[i];
        int ok = epd_fit(fit_of(m), t);
        if (ok && m == EPD_A2 && !heal)         /* (an A2_OR_DU's A2 run: its DU twin has its id) */
            for (int q = 0; q < EPD_RUN_SLOTS; q++)
                if (q != s && e->run[q].nframes && e->run[q].id == e->run[s].id && EPD_MODE_BASE(e->run[q].mode) == EPD_DU && !bw(lv0[i])) ok = 0;
        if (!ok) n_unfit++;
        if (!tearing && !heal) {
            if (t != lev(Gref[i])) n_stale++;
            if (lev(G[i]) != lev(gsub[i])) n_newer++;
        }
        lastm[i] = (uint8_t)m; lastt[i] = t;
    }
}
static void frame(epd_engine *e) { sched(e); epd_advance(e, NULL, NULL); }
/* the stream's lines_busy (fast first) stood in for: ff_rect's lines busy while ff_on */
static epd_rect ff_rect;
static int ff_on;               /* the answer over ff_rect: 1 WANT (or young), 2 ARMED or EVICTING */
static int ff_busy(void *ctx, epd_rect r, int exact, epd_rect *c)
{
    (void)ctx; (void)exact;
    if (c) *c = r;
    return r.x < ff_rect.x + ff_rect.w && ff_rect.x < r.x + r.w && r.y < ff_rect.y + ff_rect.h && ff_rect.y < r.y + r.h ? ff_on : 0;
}
static void drain(epd_engine *e) { for (int k = 0; k < 100000 && !epd_idle(e); k++) frame(e); }
/* the case's end: drained, no owed box, level = plane, the last drivers fit */
static void finish(epd_engine *e, const char *name)
{
    drain(e);
    epd_state_get(e, lv1, NULL, NULL, NULL, NULL, NULL);
    long d = 0, ld = 0;
    for (size_t i = 0; i < EPD_NPX; i++) {
        d += lv1[i] != lev(G[i]);
        if (lv1[i] != start_lv[i] && (lastm[i] == 0xFF || !epd_fit(fit_of(lastm[i]), lv1[i]) || lastt[i] != lv1[i])) ld++;
    }
    CHECK(e->nowed == 0 && epd_idle(e), "%s: an owed box still waits (%d)", name, e->nowed);
    CHECK(d == 0, "%s: drained, %ld px not the plane's", name, d);
    CHECK(ld == 0, "%s: %ld changed pixels whose last driver does not fit their level", name, ld);
    CHECK(n_unfit == 0, "%s: the ledger has %ld pixels driven toward a level their mode cannot show", name, n_unfit);
    CHECK(n_stale == 0, "%s: %ld claimed pixels' target is not the plane's level at the claim", name, n_stale);
}
static void begin(void) { n_unfit = n_stale = 0; memset(led_mode, 0, sizeof led_mode); }
static int running(epd_engine *e, int mode)
{
    for (int s = 0; s < EPD_RUN_SLOTS; s++) if (e->run[s].nframes && EPD_MODE_BASE(e->run[s].mode) == mode) return 1;
    return 0;
}
/* the overlap's pixels owned by a run of mode m over the frames to idle */
static long own_px(epd_engine *e, epd_rect r, int m)
{
    long n = 0;
    for (int k = 0; k < 100000 && !epd_idle(e); k++) {
        sched(e);
        epd_state_get(e, NULL, NULL, bz1, NULL, NULL, NULL);
        for (int y = r.y; y < r.y + r.h; y++)
            for (int x = r.x; x < r.x + r.w; x++) {
                int b = bz1[(size_t)y * EPD_W + x];
                if (b && b - 1 < EPD_RUN_SLOTS && EPD_MODE_BASE(e->run[b - 1].mode) == m) { n++; goto next_row_done; }
            }
        next_row_done:
        epd_advance(e, NULL, NULL);
    }
    return n;
}

/* the probe and its variants: DU over a, then GC16 over b (greys), both
 * pending behind a running update (all), their overlap ov */
static void probe(int pb, const char *name, epd_rect a, epd_rect b, int greys_when)
{
    epd_engine *e = fresh(pb);
    begin();
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    fillr(all, 0x80);
    sub(e, all, EPD_DU, 0);
    frame(e);                                   /* (runs: what follows waits) */
    fillr(a, 0);
    sub(e, a, EPD_DU, 0);
    if (greys_when == 0) {                      /* the greys and their submit before the DU starts */
        fillr(b, 0x60);
        sub(e, b, EPD_GC16, 0);
        CHECK(e->npend == 2, "%s: the two updates folded (%d pending): not the case", name, e->npend);
    } else {                                    /* the greys while the DU claims, the GC16's submit after it */
        for (int k = 0; k < 2000 && !running(e, EPD_DU); k++) {
            if (e->nrun == 0 || k > 0) { }      /* (the blocker's frames) */
            if (e->npend == 1 && !running(e, EPD_DU)) {
                epd_state_get(e, NULL, NULL, bz0, NULL, NULL, NULL);
                int free_ = 1;
                for (int y = a.y; y < a.y + a.h && free_; y++)
                    for (int x = a.x; x < a.x + a.w; x++) if (bz0[(size_t)y * EPD_W + x]) { free_ = 0; break; }
                if (free_) fillr(b, 0x60);      /* (written just before the claim, its submit not yet) */
            }
            frame(e);
        }
        sub(e, b, EPD_GC16, 0);
    }
    epd_rect ov = { a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, 0, 0 };
    ov.w = (a.x + a.w < b.x + b.w ? a.x + a.w : b.x + b.w) - ov.x;
    ov.h = (a.y + a.h < b.y + b.h ? a.y + a.h : b.y + b.h) - ov.y;
    long gc = own_px(e, ov, EPD_GC16);
    CHECK(gc > 0, "%s: the GC16 never drove the overlap", name);
    finish(e, name);
    printf("epd-content: %s (payback %d): DU took %ld px, GC16 %ld; the overlap owned by GC16 in %ld frames-rows\n",
           name, pb, led_mode[EPD_DU], led_mode[EPD_GC16], gc);
}

/* banded claims for tear: four threads */
static void *band_thr(void *a)
{
    void **v = a;
    ((void (*)(void *, int))v[0])(v[1], (int)(intptr_t)v[2]);
    return NULL;
}
static void band_run(void *ctx, void (*fn)(void *, int), void *arg, int n)
{
    (void)ctx;
    pthread_t t[EPD_CLAIM_BANDS_MAX];
    void *v[EPD_CLAIM_BANDS_MAX][3];
    for (int i = 1; i < n; i++) { v[i][0] = (void *)fn; v[i][1] = arg; v[i][2] = (void *)(intptr_t)i; pthread_create(&t[i], NULL, band_thr, v[i]); }
    fn(arg, 0);
    for (int i = 1; i < n; i++) pthread_join(t[i], NULL);
}
static const epd_band_ops thr_ops = { .run = band_run };
static volatile int tear_stop;
static epd_rect tear_r = { 100, 100, 1600, 1100 };
static void *tear_writer(void *a)
{
    (void)a;
    uint32_t s = 5;
    while (!__atomic_load_n(&tear_stop, __ATOMIC_ACQUIRE)) {
        s = s * 1103515245u + 12345u;
        int v = (s >> 16) % 3 == 0 ? 0x60 : (s >> 8) & 1 ? 0xff : 0;
        int y = tear_r.y + (int)(s >> 4) % tear_r.h;
        memset(G + (size_t)y * EPD_W + tear_r.x, v, (size_t)tear_r.w);
    }
    return NULL;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: epd-content-test <wbf> [steps] [tear]\n"); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    fseek(f, 0, SEEK_END); wbfn = ftell(f); fseek(f, 0, SEEK_SET);
    wbf = malloc((size_t)wbfn);
    if (fread(wbf, 1, (size_t)wbfn, f) != (size_t)wbfn) return 2;
    fclose(f);
    int steps = argc > 2 ? atoi(argv[2]) : 600;
    const char *cs = getenv("GLASSINE_CLAIM_STATE");
    cs = cs ? cs : "default";

    if (argc > 3 && !strcmp(argv[3], "tear")) {
        epd_engine *e = fresh(1);
        begin();
        int nb0 = epd_claim_bands;
        epd_claim_bands = 4;
        epd_set_band_ops(e, &thr_ops);
        tearing = 1;
        pthread_t w;
        pthread_create(&w, NULL, tear_writer, NULL);
        for (int k = 0; k < steps; k++) {
            int m = k % 3 == 0 ? EPD_GC16 : k % 3 == 1 ? EPD_DU : EPD_MODE_A2LEN(EPD_A2_OR_DU, 2);
            sub(e, tear_r, m, 0);
            frame(e);
        }
        __atomic_store_n(&tear_stop, 1, __ATOMIC_RELEASE);
        pthread_join(w, NULL);
        tearing = 0;
        sub(e, tear_r, EPD_GC16, 0);           /* (the writes' last submit) */
        finish(e, "tear");
        epd_set_band_ops(e, NULL);
        epd_claim_bands = nb0;
        printf("epd-content: tear (%s): %d steps under a writer thread, %llu banded claims\n", cs, steps, (unsigned long long)e->banded);
        printf("epd-content: %s (%d failures)\n", fails ? "FAIL" : "ok", fails);
        return fails != 0;
    }

    for (int pb = 0; pb < 2; pb++) {
        /* late */
        epd_engine *e = fresh(pb);
        begin();
        epd_rect r = { 400, 300, 600, 400 };
        fillr(r, 0x80);
        sub(e, r, EPD_GC16, 0);
        frame(e);
        fillr(r, 0x00);
        sub(e, r, EPD_DU, 0);
        for (int y = r.y; y < r.y + r.h; y++)
            for (int x = r.x; x < r.x + r.w; x++) G[(size_t)y * EPD_W + x] = (x / 50 + y / 50) & 1 ? 0xff : 0x00;
        long newer0 = n_newer;
        for (int k = 0; k < 2000 && !running(e, EPD_DU); k++) frame(e);
        CHECK(running(e, EPD_DU), "late (payback %d): the DU never started", pb);
        CHECK(n_newer > newer0, "late (payback %d): the claim did not read content newer than its submit", pb);
        sub(e, r, EPD_DU, 0);
        finish(e, "late");

        /* probe and variants */
        probe(pb, "probe", (epd_rect){ 0, 0, 500, 500 }, (epd_rect){ 300, 300, 400, 600 }, 0);
        probe(pb, "gap", (epd_rect){ 1000, 0, 300, 600 }, (epd_rect){ 1000, 450, 800, 300 }, 0);
        probe(pb, "claimed", (epd_rect){ 0, 0, 500, 500 }, (epd_rect){ 300, 300, 400, 600 }, 1);

        /* alone: greys asked of a DU, nothing else */
        e = fresh(pb);
        begin();
        r = (epd_rect){ 200, 200, 300, 300 };
        fill(r, 1);
        sub(e, r, EPD_DU, 0);
        long gc0 = led_mode[EPD_GC16];
        finish(e, "alone");
        CHECK(led_mode[EPD_GC16] > gc0, "alone (payback %d): DU %ld, GC16 %ld px (the owed GC16 should drive the greys)",
              pb, led_mode[EPD_DU], led_mode[EPD_GC16]);

        /* full: the queue full while a box waits */
        e = fresh(pb);
        begin();
        epd_rect blk = { 0, 400, EPD_W, 1000 };
        fillr(blk, 0x80);
        sub(e, blk, EPD_GC16, 0);
        frame(e);
        r = (epd_rect){ 0, 0, 200, 200 };
        fill(r, 1);
        sub(e, r, EPD_DU, 0);
        sched(e);                               /* (the DU claims nothing: its rect owed) */
        int k = 0;
        while (e->npend < EPD_MAX_PENDING && k < 4000) {
            epd_rect q = { (k % 100) * 18, 420 + (k / 100) * 18, 8, 8 };
            fillr(q, 0);
            sub(e, q, EPD_DU, 0);
            k++;
        }
        int waited = e->nowed > 0 && e->npend == EPD_MAX_PENDING;
        sched(e);
        waited &= e->nowed > 0 && !epd_idle(e);
        CHECK(waited, "full (payback %d): the box did not wait for room (owed %d, pending %d)", pb, e->nowed, e->npend);
        epd_advance(e, NULL, NULL);
        finish(e, "full");

        /* bands: two far-apart owed pixels, a pending DU between them */
        e = fresh(pb);
        begin();
        int nb0 = epd_claim_bands;
        epd_claim_bands = 4;
        r = (epd_rect){ 0, 100, EPD_W, 1200 };
        for (int y = r.y; y < r.y + r.h; y++)
            for (int x = r.x; x < r.x + r.w; x++) G[(size_t)y * EPD_W + x] = (x / 32 + y / 32) & 1 ? 0xff : 0;
        G[(size_t)110 * EPD_W + 50] = 0x60;
        G[(size_t)1290 * EPD_W + 1800] = 0x60;
        sub(e, r, EPD_DU, 0);
        sched(e);
        int nb = e->nowed, tight = 1, inside = 1;
        for (int i = 0; i < nb; i++) {
            epd_rect q = e->owed[i];
            tight &= q.w == 1 && q.h == 1;
            inside &= q.x >= r.x && q.y >= r.y && q.x + q.w <= r.x + r.w && q.y + q.h <= r.y + r.h;
        }
        CHECK(nb == 2 && tight && inside, "bands (payback %d): %d owed boxes, tight %d, inside the claim %d (want 2 single-pixel boxes)", pb, nb, tight, inside);
        epd_rect mid = { 800, 600, 200, 200 };
        fillr(mid, 0xff);
        for (int y = mid.y; y < mid.y + mid.h; y += 2) memset(G + (size_t)y * EPD_W + mid.x, 0, (size_t)mid.w);
        sub(e, mid, EPD_DU, 0);
        epd_advance(e, NULL, NULL);
        sched(e);                               /* (the boxes submitted: the DU between them stays a DU) */
        int du_mid = 0;
        for (int i = 0; i < e->npend; i++)
            if (e->pend[i].r.x == mid.x && e->pend[i].r.y == mid.y && e->pend[i].r.w == mid.w && EPD_MODE_BASE(e->pend[i].mode) == EPD_DU) du_mid = 1;
        CHECK(du_mid, "bands (payback %d): the DU between the owed pixels was upgraded or folded", pb);
        epd_advance(e, NULL, NULL);
        finish(e, "bands");
        epd_claim_bands = nb0;

        /* job: the DU's claim out as a job, the greys before it applies */
        e = fresh(pb);
        begin();
        epd_set_overlap(e, 1);
        r = (epd_rect){ 0, 0, EPD_W, 600 };
        fill(r, 0);
        sub(e, r, EPD_DU, 0);
        sched(e);
        int out = epd_job_out(e);
        static uint8_t gjob[EPD_NPX];
        memcpy(gjob, G, sizeof G);              /* (the plane the job's pass read) */
        Gref = gjob;
        epd_rect gq = { 100, 100, 400, 300 };
        fillr(gq, 0x60);                        /* (while the job is out) */
        epd_advance(e, NULL, NULL);
        for (int i = 0; i < 4 && epd_job_out(e); i++) frame(e);
        Gref = G;
        sub(e, gq, EPD_GC16, 0);
        epd_set_overlap(e, 0);
        finish(e, "job");
        printf("epd-content: job (payback %d): the claim %s out as a job\n", pb, out ? "went" : "did NOT go");
        CHECK(out, "job (payback %d): the claim did not go out as a job", pb);

        /* popup (I10): DU of a dithered card, the grab (greys) once the DU claimed, GC16 */
        for (int busy = 0; busy < 2; busy++) {
            e = fresh(pb);
            begin();
            epd_rect card = { 600, 400, 500, 400 };
            if (busy) { fillr(card, 0x80); sub(e, card, EPD_GC16, 0); frame(e); }
            for (int y = card.y; y < card.y + card.h; y++)       /* the dither: black/white */
                for (int x = card.x; x < card.x + card.w; x++) G[(size_t)y * EPD_W + x] = ((x ^ y) & 3) ? 0xff : 0;
            static uint8_t dith[EPD_NPX];
            memcpy(dith, G, sizeof G);
            epd_state_get(e, lv0, NULL, NULL, NULL, NULL, NULL);
            static uint8_t before[EPD_NPX];
            memcpy(before, lv0, sizeof before);
            sub(e, card, EPD_DU, 0);
            static uint8_t du_drove[EPD_NPX];
            memset(du_drove, 0, sizeof du_drove);
            for (int q = 0; q < 2000 && !getenv("POPUP_NOWAIT"); q++) {    /* (the grab waits while the DU has not claimed; POPUP_NOWAIT: the mutation check) */
                int pend = 0;
                for (int i = 0; i < e->npend; i++) if (EPD_MODE_BASE(e->pend[i].mode) == EPD_DU) pend = 1;
                if (!pend) break;
                frame(e);
            }
            epd_state_get(e, NULL, tg1, bz1, NULL, NULL, NULL);
            for (size_t i = 0; i < EPD_NPX; i++)
                if (bz1[i] && bz1[i] - 1 < EPD_RUN_SLOTS && EPD_MODE_BASE(e->run[bz1[i] - 1].mode) == EPD_DU && tg1[i] == lev(dith[i])) du_drove[i] = 1;
            for (int y = card.y; y < card.y + card.h; y++)       /* the grab: the exact greys */
                for (int x = card.x; x < card.x + card.w; x++) G[(size_t)y * EPD_W + x] = (uint8_t)(((x - card.x) / 32 * 17) & 0xff);
            sub(e, card, EPD_GC16, 0);
            finish(e, busy ? "popup (busy)" : "popup (free)");
            long miss = 0;
            for (int y = card.y; y < card.y + card.h; y++)
                for (int x = card.x; x < card.x + card.w; x++) {
                    size_t i = (size_t)y * EPD_W + x;
                    miss += lev(dith[i]) != before[i] && !du_drove[i];
                }
            CHECK(miss == 0, "popup (%s, payback %d): the DU missed %ld changed pixels of the dither", busy ? "busy" : "free", pb, miss);
            CHECK(led_mode[EPD_GC16] > 0, "popup (%s, payback %d): no GC16 drove the greys", busy ? "busy" : "free", pb);
        }

        /* ink (design 4.6 part 1): a pen piece over a running GC16 and a
         * pending GC16 behind it: in the next schedule it claims every pixel of
         * its rect that is idle (no order wait, not folded into the GC16), the
         * busy ones when they come free */
        for (int busy = 0; busy < 2; busy++) {
            e = fresh(pb);
            begin();
            epd_rect g1 = { 500, 300, 600, 400 }, g2 = { 800, 500, 500, 400 }, pc = { 1060, 650, 120, 60 };
            if (busy) { fill(g1, 1); sub(e, g1, EPD_GC16, 0); frame(e); }
            fill(g2, 1);
            sub(e, g2, EPD_GC16, 0);
            if (!busy) frame(e);                 /* (free: g2 runs; busy: g2 waits behind g1) */
            for (int y = pc.y; y < pc.y + pc.h; y++)
                for (int x = pc.x; x < pc.x + pc.w; x++) G[(size_t)y * EPD_W + x] = (uint8_t)(((x + y) / 3 & 1) ? 0 : 0xff);
            for (int y = pc.y; y < pc.y + pc.h; y++) memcpy(gsub + (size_t)y * EPD_W + pc.x, G + (size_t)y * EPD_W + pc.x, (size_t)pc.w);
            epd_state_get(e, lv0, NULL, bz0, NULL, NULL, NULL);
            static uint8_t was_busy[EPD_NPX];
            memcpy(was_busy, bz0, sizeof was_busy);
            int np0 = e->npend;
            uint64_t ia = e->ink_around;
            epd_submit_ink(e, pc, EPD_DU, 0);
            CHECK(e->npend == np0 + 1, "ink (%s, payback %d): the piece folded or merged into another update (%d pending, %d before)",
                  busy ? "pending" : "running", pb, e->npend, np0);
            sched(e);
            epd_state_get(e, NULL, tg1, bz1, NULL, NULL, NULL);
            long idle = 0, took = 0, wrong = 0;
            for (int y = pc.y; y < pc.y + pc.h; y++)
                for (int x = pc.x; x < pc.x + pc.w; x++) {
                    size_t i = (size_t)y * EPD_W + x;
                    if (was_busy[i] || lv0[i] == lev(G[i])) continue;
                    idle++;
                    if (bz1[i] && bz1[i] - 1 < EPD_RUN_SLOTS && EPD_MODE_BASE(e->run[bz1[i] - 1].mode) == EPD_DU) took++;
                    else wrong++;
                }
            epd_advance(e, NULL, NULL);
            finish(e, busy ? "ink (pending)" : "ink (running)");
            printf("epd-content: ink (%s GC16 over it, payback %d): %ld idle pixels to change, %ld claimed by the piece in its first schedule, %llu started around busy pixels\n",
                   busy ? "a running and a pending" : "a running", pb, idle, took, (unsigned long long)(e->ink_around - ia));
            CHECK(idle > 0 && wrong == 0, "ink (%s, payback %d): %ld of %ld idle pixels not claimed by the piece in its first schedule",
                  busy ? "pending" : "running", pb, wrong, idle);
            CHECK(e->ink_around > ia, "ink (%s, payback %d): the piece did not start around busy pixels (the case not reached)", busy ? "pending" : "running", pb);
        }

        /* kept (payback only): a cut A2_OR_DU started around payback pixels */
        if (pb) {
            e = fresh(pb);
            begin();
            r = (epd_rect){ 0, 100, EPD_W, 900 };
            uint64_t ss0 = e->split_starts;
            int kg = 0;
            fillr(r, 0x80);                     /* (a grey page first: the steps' DU parts from grey are payback, ~19 frames) */
            sub(e, r, EPD_GC16, 0);
            drain(e);
            for (int i = 0; i < 40; i++) {
                for (int y = r.y; y < r.y + r.h; y++)
                    for (int x = r.x; x < r.x + r.w; x++) G[(size_t)y * EPD_W + x] = ((x / 9 + y / 13 + i * 3) % 5) ? 0xff : 0;
                sub(e, r, EPD_MODE_A2LEN(EPD_A2_OR_DU, 8 - (i % 4) * 2), 0);   /* (the cut cycling A2/8 ... /2, as a fling) */
                for (int f2 = 0; f2 < 1; f2++) {
                    frame(e);
                    int kp = -1;
                    for (int j = 0; j < e->npend && kp < 0; j++) if (e->pend[j].kept) kp = j;
                    if (kp >= 0) {                      /* (its rest waits: greys over part of it now) */
                        epd_rect q = e->pend[kp].r;
                        q.w = q.w > 300 ? 300 : q.w; q.h = q.h > 300 ? 300 : q.h;
                        kg++;
                        fillr(q, 0x60);
                        sub(e, q, EPD_GC16, 0);
                        break;
                    }
                }
            }
            finish(e, "kept");
            printf("epd-content: kept: %llu split starts, greys written over a kept rest %d times\n", (unsigned long long)(e->split_starts - ss0), kg);
            CHECK(e->split_starts > ss0, "kept: no update started around payback pixels (the case not reached)");
            CHECK(kg > 0, "kept: no greys written while a kept rest waited (the case not reached)");
        }

        /* fast first (the stream's lines_busy): an exact update
         * over a line the lanes hold or want does not claim while it is so
         * (wait_lines), a DU there is not held by it, the exact one claims
         * once the line is free; with the pending queue full it claims at
         * once (the WANT hand-off needs a slot) */
        {
            e = fresh(pb);
            begin();
            epd_rect g = { 320, 400, 400, 200 }, du = { 1200, 400, 200, 100 };
            fill(g, 1);
            ff_rect = (epd_rect){ g.x + 160, g.y + 50, 16, 4 };
            ff_on = 1;
            e->lines_busy = ff_busy;
            e->lines_busy_ctx = NULL;
            uint64_t w0 = e->wait_lines, w1;
            sub(e, g, EPD_GC16, 0);
            fill(du, 0);
            sub(e, du, EPD_DU, 0);
            for (int k = 0; k < 4; k++) frame(e);
            int gc_held = !running(e, EPD_GC16) && e->npend == 1, du_ran = led_mode[EPD_DU] > 0;
            ff_on = 0;
            frame(e);
            int gc_ran = running(e, EPD_GC16);
            w1 = e->wait_lines - w0;
            finish(e, "fast first");
            /* the queue full: the first exact one claims although its line is busy */
            e = fresh(pb);
            begin();
            ff_on = 1;
            e->lines_busy = ff_busy;
            ff_rect = (epd_rect){ 0, 0, EPD_W, EPD_H };
            int nq = 0;
            for (int k = 0; nq < EPD_MAX_PENDING; k++) {
                epd_rect q = { 40 + (k % 45) * 40, 40 + (k / 45) * 40, 24, 24 };   /* (two 16-px cells of fill: never all white) */
                fill(q, 1);
                if (sub(e, q, EPD_GC16, 0)) nq++;
            }
            int full = e->npend == EPD_MAX_PENDING;
            frame(e);
            int one = running(e, EPD_GC16) && e->npend == EPD_MAX_PENDING - 1;
            if (!one) printf("epd-content: fast first (queue full): running %d, %d pending\n", running(e, EPD_GC16), e->npend);
            ff_on = 0;
            finish(e, "fast first (queue full)");
            /* the same with the lines ARMED (2, the GPU owns them: lanes beside
             * the engine): nothing claims, the queue full or not */
            e = fresh(pb);
            begin();
            ff_on = 2;
            e->lines_busy = ff_busy;
            nq = 0;
            for (int k = 0; nq < EPD_MAX_PENDING; k++) {
                epd_rect q = { 40 + (k % 45) * 40, 40 + (k / 45) * 40, 24, 24 };
                fill(q, 1);
                if (sub(e, q, EPD_GC16, 0)) nq++;
            }
            int hfull = e->npend == EPD_MAX_PENDING;
            for (int k = 0; k < 4; k++) frame(e);
            int hnone = !running(e, EPD_GC16) && e->npend == EPD_MAX_PENDING;
            ff_on = 0;
            finish(e, "fast first (queue full, armed)");
            e->lines_busy = NULL;
            printf("epd-content: fast first (payback %d): the GC16 held %d, %llu waits for its lines, the DU beside it ran %d, "
                   "the GC16 ran once free %d; queue full %d: one claimed at once %d; armed, queue full %d: none claimed %d\n", pb, gc_held,
                   (unsigned long long)w1, du_ran, gc_ran, full, one, hfull, hnone);
            CHECK(gc_held && du_ran && gc_ran, "fast first (payback %d): held %d, DU ran %d, GC16 ran once free %d", pb, gc_held, du_ran, gc_ran);
            CHECK(full && one, "fast first (payback %d): queue full %d, the first claimed %d (a wait there would never end)", pb, full, one);
            CHECK(hfull && hnone, "fast first (payback %d): armed lines, queue full %d, none claimed %d", pb, hfull, hnone);
        }

        /* the lines before the pixel scan: an exact update the lanes hold off
         * does not run pend_blocked (its scan of the rect is the dearest check
         * of the pass) however many frames it waits; a partial black/white one
         * still scans, and the held one starts once the lines are quiet */
        {
            e = fresh(pb);
            begin();
            epd_rect g = { 320, 400, 400, 200 }, du = { 1200, 400, 200, 100 };
            fill(g, 1);
            ff_rect = (epd_rect){ g.x + 160, g.y + 50, 16, 4 };
            ff_on = 1;
            e->lines_busy = ff_busy;
            e->lines_busy_ctx = NULL;
            uint64_t w0 = e->wait_lines;
            sub(e, g, EPD_GC16, 0);
            memset(&epd_sched_t, 0, sizeof epd_sched_t);
            epd_sched_prof = 1;
            for (int k = 0; k < 6; k++) frame(e);
            epd_sched_prof = 0;
            double held_scan = epd_sched_t.blocked;
            int held = e->npend == 1 && !running(e, EPD_GC16);
            uint64_t waits = e->wait_lines - w0;
            fill(du, 0);
            sub(e, du, EPD_DU, 0);
            memset(&epd_sched_t, 0, sizeof epd_sched_t);
            epd_sched_prof = 1;
            sched(e);
            epd_sched_prof = 0;
            double du_scan = epd_sched_t.blocked;
            ff_on = 0;
            frame(e);
            int started = running(e, EPD_GC16);
            finish(e, "lines first");
            e->lines_busy = NULL;
            printf("epd-content: lines first (payback %d): held %d over %llu waits, pixel scan while held %g s, a DU's scan %g s, started once quiet %d\n",
                   pb, held, (unsigned long long)waits, held_scan, du_scan, started);
            CHECK(held && waits >= 6, "lines first (payback %d): held %d, %llu waits", pb, held, (unsigned long long)waits);
            CHECK(held_scan == 0, "lines first (payback %d): the pixel scan ran %g s for an update held for its lines", pb, held_scan);
            CHECK(du_scan > 0, "lines first (payback %d): a partial black/white update skipped its pixel scan (%g s)", pb, du_scan);
            CHECK(started, "lines first (payback %d): the update did not start once its lines were quiet", pb);
        }

        /* random */
        e = fresh(pb);
        begin();
        rs = 777u + (uint32_t)pb;
        long c0 = n_claimed, w0 = n_newer;
        epd_rect owed[8];
        int nowed = 0;
        for (int k2 = 0; k2 < steps; k2++) {
            int op = rn(10);
            if (op < 5) {
                int w = 16 + rn(700), h = 16 + rn(500);
                epd_rect q = { rn(EPD_W - w), rn(EPD_H - h), w, h };
                int m = rn(8);
                int mode = m < 2 ? EPD_DU : m < 3 ? EPD_GC16 : m < 4 ? EPD_DU4 : m < 5 ? EPD_MODE_A2LEN(EPD_A2, rn(4)) : EPD_MODE_A2LEN(EPD_A2_OR_DU, rn(4));
                fill(q, mode == EPD_GC16 || rn(3) == 0 ? 1 : mode == EPD_DU4 ? 2 : 0);
                if (rn(3) == 0 && nowed < 8) { owed[nowed++] = q; continue; }
                sub(e, q, mode, rn(20) == 0 ? 1 + rn(2) : 0);
            } else {
                frame(e);
                for (int i = 0; i < nowed; i++) sub(e, owed[i], EPD_MODE_A2LEN(EPD_A2_OR_DU, 2), 0);
                nowed = 0;
            }
        }
        for (int i = 0; i < nowed; i++) sub(e, owed[i], EPD_DU, 0);
        finish(e, "random");
        CHECK(n_newer > w0, "random (payback %d): no claim read content newer than its submit", pb);
        printf("epd-content: random (payback %d, %s): %d steps, %ld pixels claimed, %ld newer than their submit, %llu owed boxes (%llu px)\n",
               pb, cs, steps, n_claimed - c0, n_newer - w0, (unsigned long long)e->owed_boxes, (unsigned long long)e->owed_px);
    }
    printf("epd-content: %s (%d failures)\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
