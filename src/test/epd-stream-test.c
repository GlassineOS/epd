/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
#ifdef LIVE
#define _GNU_SOURCE             /* (the extract: CPU affinity) */
#endif
/* epd-stream-test — epd-engine + epd-drm on the Note Air 1 under the mainline kernel.
 *
 * epd-stream-test <wbf> <hv 0|1> [scene] [celsius] [hold seconds, default 2]
 *
 * Every scene ends where it started (all white) and every pixel goes
 * white -> X -> white with the same waveform, so the panel is left DC-balanced.
 * card GC16: 16 grey bars + a black bar (768 x 478 at the panel origin), erase
 * squares DU: four 200 x 200 squares submitted 60 ms apart (concurrent runs +
 * one collision: the 4th overlaps the 1st), then all erased
 * full GC16 full-screen grey ramp, erase (render cost worst case)
 * a2 A2 (EPD_A2_OR_DU) squares with a warm link, then erased: latency
 * hv=0 is a dry run: the rails stay off and nothing on the panel changes.
 * celsius: default = the device adapter's temperature (epd-adapter.h).
 *
 * Built with -DEPD_HOST (test/run.sh) the stream runs against epd-drm.c's
 * fake DRM device (a pipe + an 85 Hz timer: see epd-drm.c "host harness") and
 * the scene `host` is the hand-off inbox suite :
 * order 200 submits back to back reach the engine in submit order, with
 * the ids the submitters got
 * noblock with epd_schedule made 20 ms slow (a long claim under the lock)
 * while a run is going, a submit takes < 5 ms on the inbox path
 * and is shown to wait > 10 ms on the lock path (handoff=lock)
 * wake a submit to a drive thread in its idle wait (link up, timed
 * 50 ms; link down, untimed) is applied within 20 ms: no lost
 * wakeup across many rounds (a lost one shows as ~50 ms or a hang)
 * free_ms epd_stream_free_ms right after a submit counts the message not
 * yet applied (same value as the lock path's engine read), tracks
 * the run, and is 0 once idle
 * idle epd_stream_wait_idle right after a submit returns only once the
 * update ran (the inbox counts as busy)
 * knobs epd_stream_set_cut through the inbox applies (DU frames shrink)
 * frames the same scripted scene on both paths flips byte-identical frame
 * sequences (GC16 card, 4 DU squares at once, 8 touching pen
 * pieces = merges from grey, a superseding DU, the erase)
 * Built with -DEPD_HOST -DEPD_GPU (the fake device's buffers are udmabufs the
 * GPU imports) the scene `stagger` runs the stagger with stagger=check on the
 * host GPU : a cut A2/3 scroll, a GC16 popup, more scroll (the lanes:
 * claim_state=packed with D/T dma-bufs)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include <signal.h>
#include <sys/wait.h>
#include "../epd-drm.h"
#include "../epd-adapter.h"

static uint8_t grey[EPD_W * EPD_H];

#if defined(EPD_HOST) && defined(LIVE)
/* glassine-epdd-desktop's scan + commit + the job, extracted
 * (extract-scan-commit.sh; -DLIVE=<file>), with the stubs scan-commit-test
 * gives them; the `update` case below drives them into the real stream */
#include <limits.h>
#include <pthread.h>
#include <sched.h>
#include "../epd-policy.h"
#include "../epd-dither.h"
#include "../epd-dizzy.h"
#include "../epd-upd.h"
#define PW EPD_W
#define PH EPD_H
#define TILE 32
#define TW ((PH + TILE - 1) / TILE)
#define TH ((PW + TILE - 1) / TILE)
static box tilebox[TW * TH];
static uint8_t *shadow;
static uint32_t *ebuf;
static int bw_level(uint8_t g) { return (g >> 4) == 0 || (g >> 4) == 15; }
static int dither_pattern = EPD_DITHER_BLUE;
typedef struct { box b; int bx0, w, h; uint8_t *g; int s; } frame;
static pthread_mutex_t buf_mu = PTHREAD_MUTEX_INITIALIZER;
static int dz_reuse;
static uint8_t *dz_pg, *dz_pd;
static int dizzy_still_serial;
static int dizzy_gpu, dizzy_form_layered;
static void *ing;
static int ing_main(void) { return 0; }
enum { EPD_GDZ_BLOCK, EPD_GDZ_LAYERED };
static int epd_ingest_dizzy_form(void *g, int form) { (void)g; return form; }
static int epd_ingest_dizzy(void *g, const uint8_t *gr, int gs, int x0, int y0, int w, int h, const uint8_t *lv, uint8_t *out, int os, int ms)
{
    (void)g; (void)gr; (void)gs; (void)x0; (void)y0; (void)w; (void)h; (void)lv; (void)out; (void)os; (void)ms;
    return -1;
}
static double tsec(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }
static long commit_ebuf(const frame *f, int all, int how) { (void)f; (void)all; (void)how; return 0; }   /* (no ebuf here) */
#include LIVE
#endif

#ifdef EPD_HOST
#define CHECK(c, ...) do { if (!(c)) { fprintf(stderr, "epd-stream host: FAIL " __VA_ARGS__); fprintf(stderr, "\n"); fails++; } } while (0)
static int fails;

/* the flip hook: FNV-1a of every flipped buffer, in order */
#define HMAX 4096
static uint64_t hashes[HMAX];
static int nhash;
static void on_flip(uint32_t fb, const uint32_t *w, int lines)
{
    (void)fb;
    uint64_t h = 1469598103934665603ull;
    const uint8_t *b = (const uint8_t *)w;
    for (size_t i = 0; i < (size_t)lines * EPD_LINE * 4; i++) { h ^= b[i]; h *= 1099511628211ull; }
    if (nhash < HMAX) hashes[nhash] = h;
    __atomic_add_fetch(&nhash, 1, __ATOMIC_RELEASE);
}

/* the applied hook: ids and rects in order, the time of the last one */
#define AMAX 1024
static uint32_t aid[AMAX];
static epd_rect arect[AMAX];
static int napplied;
static double t_applied;
static double hnow(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}
static void on_applied(uint32_t id, int kind, epd_rect r)
{
    (void)kind;
    if (napplied < AMAX) { aid[napplied] = id; arect[napplied] = r; }
    __atomic_store_n(&napplied, napplied + 1, __ATOMIC_SEQ_CST);
    t_applied = hnow();
}
static int applied_n(void) { return __atomic_load_n(&napplied, __ATOMIC_SEQ_CST); }

static void hfill(epd_rect r, int v)
{
    for (int y = r.y; y < r.y + r.h; y++) memset(grey + (size_t)y * EPD_W + r.x, v, r.w);
}

static epd_stream *hopen(const char *wbf, int inbox)
{
    epd_stream_inbox = inbox;
    epd_stream_qos = -2;                    /* (no cpu_dma_latency hold on the host) */
    epd_stream_host_flip = on_flip;
    epd_stream_host_applied = on_applied;
    epd_stream_host_slow_sched_us = 0;
    nhash = 0; napplied = 0;
    memset(grey, 0xff, sizeof grey);
    epd_stream *s = epd_stream_open(wbf, 24, 1);
    if (!s) { fprintf(stderr, "epd-stream host: open failed\n"); exit(1); }
    epd_stream_set_content(s, grey, EPD_W);     /* (every update's content: grey) */
    return s;
}

/* the scripted scene of `frames`. Deterministic on both paths: a single
 * submit starts at the next schedule whenever it lands; every burst goes in
 * behind a GC16 "blocker" over its area that was submitted just before, so
 * its updates wait (pixels in flight heading elsewhere) and all start in the
 * same schedule once the blocker ends, however the burst fell against the
 * drive thread's lock windows (the first run split a burst on the lock path:
 * the first submit woke the thread, whose schedule held the next ones one
 * frame; on the inbox path they drained together — a race both paths have,
 * with a smaller window on the inbox path) */
/* a GC16 the next submits wait behind: running when blocker returns (two flips
 * later: a schedule saw it), else they would fold it in (epd_submit's fold
 * takes a pending one that has not started) and the scene's outcome would
 * depend on the drive thread's timing */
static void blocker(epd_stream *s, epd_rect r)
{
    hfill(r, 0x80);
    int n0 = __atomic_load_n(&nhash, __ATOMIC_ACQUIRE);
    epd_stream_submit(s, r, EPD_GC16, 0);
    struct timespec ts = { 0, 1000000 };
    for (int k = 0; k < 2000 && __atomic_load_n(&nhash, __ATOMIC_ACQUIRE) < n0 + 2; k++) nanosleep(&ts, NULL);
}

static void scene_frames(epd_stream *s)
{
    epd_rect card = { 0, 0, 768, 478 };
    for (int i = 0; i < 16; i++) hfill((epd_rect){ 16 + i * 46, 40, 46, 300 }, i * 17);
    hfill((epd_rect){ 16, 380, 736, 60 }, 0);
    epd_stream_submit(s, card, EPD_GC16, 0);
    epd_stream_wait_idle(s);
    blocker(s, (epd_rect){ 300, 600, 1000, 300 });
    epd_rect q[4] = { { 300, 600, 200, 200 }, { 700, 600, 200, 200 }, { 1100, 600, 200, 200 }, { 400, 700, 200, 200 } };
    for (int i = 0; i < 4; i++) { hfill(q[i], 0); epd_stream_submit(s, q[i], EPD_DU, 0); }
    epd_stream_wait_idle(s);
    blocker(s, (epd_rect){ 180, 990, 400, 100 });
    for (int i = 0; i < 8; i++) {           /* a pen stroke: touching pieces, merged from grey */
        epd_rect p = { 200 + i * 24, 1000 + i * 6, 30, 30 };
        hfill(p, 0);
        epd_stream_submit(s, p, EPD_A2_OR_DU, 0);
    }
    epd_stream_wait_idle(s);
    blocker(s, (epd_rect){ 1400, 200, 200, 200 });
    hfill((epd_rect){ 1400, 200, 200, 200 }, 0);
    epd_stream_submit(s, (epd_rect){ 1450, 250, 100, 100 }, EPD_DU, 0);
    epd_stream_submit(s, (epd_rect){ 1400, 200, 200, 200 }, EPD_DU, 0);   /* supersedes the first */
    epd_stream_wait_idle(s);
    memset(grey, 0xff, sizeof grey);
    epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
    epd_stream_wait_idle(s);
}

#ifdef LIVE
/* update : a scripted burst sequence through glassine-epdd-desktop's own
 * scan + commit into the stream, once per
 * placement: update_job=main (one pass), the stream's workers (gold + fifo),
 * the job's own pool at fifo and at nice, and the workers with worker_rt=nice.
 * Every step: two frames (a 1300 x 1672 window scrolled by 36 rows, and a
 * small one that stays a single pass) scanned and committed in one of the 5
 * commit modes, the changed boxes sent (A2 cut steps, every 4th step a GC16)
 * behind a blocker so they all start together; then idle. Byte-identical =
 * the boxes (order too), the "left" counts, the shadow after every step and
 * the flipped frames, against main. GLASSINE_UPD_STEPS: steps (default 24);
 * GLASSINE_UPD_ONLY=v: main and variant v only (TSAN) */
#define UPD_V 6
static const char *const upd_vname[UPD_V] = { "main", "workers", "own fifo", "own nice", "workers worker_rt=nice", "workers + S4 jobs" };
static upd_pool upd_tp;
static void upd_tw(void *c, void (*fn)(void *, int), void *arg, int n) { epd_stream_upd_run(c, fn, arg, n); }
static uint64_t fnv(uint64_t h, const void *p, size_t n)
{
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 1099511628211ull; }
    return h;
}
static void update_suite(const char *wbf)
{
    const char *se = getenv("GLASSINE_UPD_STEPS"), *so = getenv("GLASSINE_UPD_ONLY");
    int steps = se ? atoi(se) : 24, only = so ? atoi(so) : -1;
    if (steps < 1) steps = 1;
    if (steps > 256) steps = 256;
    static uint64_t step_h[UPD_V][256];
    static uint64_t seq[UPD_V][HMAX];
    int nseq[UPD_V];
    double ms[UPD_V], lvms[UPD_V];
    uint8_t *src = malloc((size_t)PW * PH);
    shadow = malloc((size_t)PW * PH);
    static const int hows[5] = { C_ALL, C_BW, C_DITHER, C_THRESH, C_Q4 };
    int wrt0 = epd_stream_worker_rt;
    for (int v = 0; v < UPD_V; v++) {
        if (v && only > 0 && v != only) continue;
        epd_stream_worker_rt = v == 4;
        /* v 5: the update jobs beside 's claim jobs on the same workers (drive_overlap, 4 bands): the
         * ordering under load; its frames depend on the jobs' timing (late/slipped), so only the bytes
         * of the update job are compared, plus: no hang, every pixel white at the end */
        int ov0 = epd_stream_drive_overlap, nb0 = epd_claim_bands;
        if (v == 5) { epd_stream_drive_overlap = 1; epd_claim_bands = 4; }
        epd_stream *s = hopen(wbf, 1);
        upd_run = NULL; upd_ctx = NULL;
        if (v == 1 || v == 4 || v == 5) { upd_run = upd_tw; upd_ctx = s; }
        if (v == 2 || v == 3) { upd_pool_config(&upd_tp, NULL, 0, v == 3); upd_run = upd_pool_runner; upd_ctx = &upd_tp; }
        memset(shadow, 0xff, (size_t)PW * PH);
        memset(src, 0xff, (size_t)PW * PH);
        ms[v] = lvms[v] = 0;
        for (int k = 0; k < steps; k++) {
            /* the content: a scrolled page of grey text bars + a ramp column, in panel layout */
            for (int y = 60; y < 1360; y++) {
                uint8_t *r = src + (size_t)y * PW;
                int yy = y + k * 36;
                for (int x = 100; x < 1772; x++) {
                    int line = (yy / 23) % 7, col = (x / 11 + yy / 3) % 13;
                    r[x] = (line < 5 && col < 9) ? (uint8_t)(((x + yy) * 37 + k) & 0xff) : x < 160 ? (uint8_t)(yy & 0xff) : 0xff;
                }
            }
            for (int y = 200; y < 260; y++)
                for (int x = 1782; x < 1862; x++) src[(size_t)y * PW + x] = (uint8_t)((x * 5 + y * 3 + k * 40) & 0xff);
            /* two frames, portrait boxes (x = panel row, y = PW - panel column), the view snap_wl makes */
            box fb[2] = { { 60, PW - 1772, 1360, PW - 100 }, { 200, PW - 1862, 260, PW - 1782 } };
            frame fr[2];
            for (int i = 0; i < 2; i++) {
                box b = fb[i];
                fr[i] = (frame){ b, PW - b.y1, b.y1 - b.y0, b.x1 - b.x0, NULL, PW };
                fr[i].g = src + (size_t)b.x0 * PW + fr[i].bx0;
            }
            int how = hows[k % 5];
            cm_motion = 1;
            double t0 = tsec();
            boxlist ch = { 0 };
            for (int i = 0; i < 2; i++) {
                if (v) scan_job(&fr[i], 0, &ch); else scan(&fr[i], 0, &ch);
            }
            long left = 0;
            for (int i = 0; i < 2; i++) left += v ? commit_rows_job(&fr[i], 0, how) : commit(&fr[i], 0, how);
            double t1 = tsec();
            /* the sends: the changed boxes' union behind a blocker, then each box */
            box u = { 0 };
            for (int i = 0; i < ch.n; i++) u = box_union(u, ch.b[i]);
            if (!box_empty(u)) {                /* (running before the boxes come: see blocker) */
                int n0 = __atomic_load_n(&nhash, __ATOMIC_ACQUIRE);
                hfill((epd_rect){ PW - u.y1, u.x0, u.y1 - u.y0, u.x1 - u.x0 }, 0x80);
                epd_stream_submit(s, (epd_rect){ PW - u.y1, u.x0, u.y1 - u.y0, u.x1 - u.x0 }, EPD_GC16, 0);
                struct timespec ts = { 0, 1000000 };
                for (int w = 0; w < 2000 && __atomic_load_n(&nhash, __ATOMIC_ACQUIRE) < n0 + 2; w++) nanosleep(&ts, NULL);
            }
            double t2 = tsec();
            for (int i = 0; i < ch.n; i++) {    /* (the boxes' committed grey into the stream's plane, then sent) */
                box b = ch.b[i];
                epd_rect r = { PW - b.y1, b.x0, b.y1 - b.y0, b.x1 - b.x0 };
                for (int y = r.y; y < r.y + r.h; y++) memcpy(grey + (size_t)y * EPD_W + r.x, shadow + (size_t)y * PW + r.x, (size_t)r.w);
                int mode = k % 4 == 3 ? EPD_GC16 : EPD_MODE_A2LEN(EPD_A2_OR_DU, 4);
                epd_stream_submit(s, r, mode, 0);
            }
            double t3 = tsec();
            ms[v] += (t1 - t0 + t3 - t2) * 1e3;
            lvms[v] += (t3 - t2) * 1e3;
            uint64_t h = fnv(1469598103934665603ull, ch.b, sizeof ch.b[0] * (size_t)ch.n);
            h = fnv(h, &ch.n, sizeof ch.n);
            h = fnv(h, &left, sizeof left);
            step_h[v][k] = fnv(h, shadow, (size_t)PW * PH);
            epd_stream_wait_idle(s);
        }
        memset(shadow, 0xff, (size_t)PW * PH);
        memset(grey, 0xff, sizeof grey);
        epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
        epd_stream_wait_idle(s);
        nseq[v] = nhash < HMAX ? nhash : HMAX;
        memcpy(seq[v], hashes, (size_t)nseq[v] * sizeof hashes[0]);
        long nw = 0;
        if (v == 5) {
            static int16_t dc[EPD_W * EPD_H];
            static uint8_t lv[EPD_W * EPD_H];
            int r;
            epd_stream_dc_map(s, dc, lv, NULL, &r);
            for (size_t i = 0; i < sizeof lv; i++) nw += lv[i] != 30;
            char s4[256];
            epd_stream_s4(s, s4, sizeof s4);
            fprintf(stderr, "epd-stream host: update: workers + S4 jobs: %s; %ld pixels not white\n", s4, nw);
            CHECK(strstr(s4, " 0 jobs") == NULL && nw == 0, "update(workers + S4 jobs): %s, %ld pixels not white", s4, nw);
        }
        epd_stream_drive_overlap = ov0; epd_claim_bands = nb0;
        unsigned long long j, w, c, sr;
        epd_stream_upd_stats(s, &j, &w, &c, &sr);
        epd_stream_close(s);
        int same = 1, first = -1;
        for (int k = 0; k < steps && same; k++) if (step_h[v][k] != step_h[0][k]) { same = 0; first = k; }
        int fsame = nseq[v] == nseq[0];
        for (int i = 0; fsame && i < nseq[v]; i++) if (seq[v][i] != seq[0][i]) fsame = 0;
        uint64_t fd = fnv(1469598103934665603ull, seq[v], (size_t)nseq[v] * sizeof seq[v][0]);
        uint64_t sd = fnv(1469598103934665603ull, step_h[v], (size_t)steps * sizeof step_h[v][0]);
        fprintf(stderr, "epd-stream host: update: %-22s steps %016llx flips %016llx\n", upd_vname[v], (unsigned long long)sd, (unsigned long long)fd);
        if (getenv("GLASSINE_UPD_NOFLIPS") || v == 5) fsame = 1;     /* (TSAN: its timing splits bursts; the bytes stay compared) */
        fprintf(stderr, "epd-stream host: update: %-22s %d steps, %d flips, scan+commit+sends %.2f ms/step (blocker excluded; sends %.2f); "
                "workers' jobs %llu (parts %llu workers / %llu caller, %llu serial), own pool's jobs %llu (parts %llu helpers / %llu caller): %s\n",
                upd_vname[v], steps, nseq[v], ms[v] / steps, lvms[v] / steps, j, w, c, sr, upd_tp.jobs, upd_tp.hparts, upd_tp.cparts,
                !v ? "the reference" : same && fsame ? "byte-identical" : "DIFFER");
        if (v) CHECK(same && fsame, "update(%s): differs from main (first step %d, flips %s)", upd_vname[v], first, fsame ? "same" : "differ");
        if (v == 1 || v == 4 || v == 5) CHECK(j > 0, "update(%s): no jobs on the workers", upd_vname[v]);
    }
    epd_stream_worker_rt = wrt0;
    upd_run = NULL; upd_ctx = NULL;
    upd_pool_stop(&upd_tp);
    free(src); free(shadow); shadow = NULL;
}
#endif

static int host_suite(const char *wbf)
{
    double t_suite = hnow();
    epd_stream *s;
    epd_stats st;

    /* order */
    s = hopen(wbf, 1);
    uint32_t got[200];
    epd_rect sent[200];
    for (int i = 0; i < 200; i++) {
        sent[i] = (epd_rect){ (i % 40) * 40 + 8, (i / 40) * 40 + 8, 16, 16 };
        hfill(sent[i], 0);
        got[i] = epd_stream_submit(s, sent[i], EPD_DU, 0);
        CHECK(got[i] != 0, "order: submit %d refused", i);
    }
    epd_stream_wait_idle(s);
    CHECK(applied_n() == 200, "order: %d applied of 200", applied_n());
    for (int i = 0; i < 200 && i < applied_n(); i++) {
        CHECK(aid[i] == got[i], "order: applied %d has id %u, submit got %u", i, aid[i], got[i]);
        CHECK(!memcmp(&arect[i], &sent[i], sizeof sent[i]), "order: applied %d is not submit %d's rect", i, i);
    }
    epd_stream_stats(s, &st);
    CHECK(st.updates == 200, "order: %llu updates of 200", (unsigned long long)st.updates);
    CHECK(st.inbox_n == 200 && st.inbox_full == 0, "order: inbox_n %llu full %llu", (unsigned long long)st.inbox_n, (unsigned long long)st.inbox_full);
    fprintf(stderr, "epd-stream host: order: 200 submits in order, ids match, %llu frames, drained at most %llu a time\n",
            (unsigned long long)st.frames, (unsigned long long)st.inbox_max);
    epd_stream_close(s);

    /* noblock: both paths, the same scene */
    double maxw[2] = { 0, 0 }, sumw[2] = { 0, 0 };
    for (int inbox = 1; inbox >= 0; inbox--) {
        s = hopen(wbf, inbox);
        epd_stream_host_slow_sched_us = 20000;
        hfill((epd_rect){ 0, 0, EPD_W, 700 }, 0);
        epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, 700 }, EPD_DU, 0);
        usleep(30000);                      /* the run is going: schedule + render every frame */
        for (int i = 0; i < 60; i++) {
            epd_rect r = { 20 + i * 30, 800, 24, 24 };
            hfill(r, 0);
            double t0 = hnow();
            epd_stream_submit(s, r, EPD_DU, 0);
            double w = (hnow() - t0) * 1e3;
            sumw[inbox] += w;
            if (w > maxw[inbox]) maxw[inbox] = w;
            usleep(3000);
        }
        epd_stream_wait_idle(s);
        epd_stream_stats(s, &st);
        CHECK(st.updates == 61, "noblock(%s): %llu updates of 61", inbox ? "inbox" : "lock", (unsigned long long)st.updates);
        epd_stream_close(s);
    }
    fprintf(stderr, "epd-stream host: noblock: a submit while epd_schedule takes 20 ms: inbox avg %.2f max %.2f ms, lock avg %.2f max %.2f ms\n",
            sumw[1] / 60, maxw[1], sumw[0] / 60, maxw[0]);
    CHECK(maxw[1] < 5, "noblock: an inbox submit waited %.2f ms", maxw[1]);
    CHECK(maxw[0] > 10, "noblock: the lock path never waited (max %.2f ms): the test would not see a regression", maxw[0]);

    /* wake: link up (timed idle wait, 50 ms) and link down (untimed) */
    s = hopen(wbf, 1);
    double wmax = 0, wsum = 0;
    int rounds = 40;
    for (int i = 0; i < rounds; i++) {
        epd_rect r = { 100 + (i % 10) * 40, 100 + (i / 10) * 40, 16, 16 };
        hfill(r, i & 1 ? 0xff : 0);
        int n0 = applied_n();
        double t0 = hnow();
        epd_stream_submit(s, r, EPD_A2_OR_DU, 0);
        for (int k = 0; applied_n() == n0 && k < 2000; k++) usleep(100);    /* (200 ms cap: a hang fails below) */
        double w = (t_applied - t0) * 1e3;
        CHECK(applied_n() > n0, "wake: round %d not applied within 200 ms", i);
        if (w > wmax) wmax = w;
        wsum += w;
        epd_stream_wait_idle(s);
    }
    __atomic_store_n(&epd_stream_link_warm_ms, 0, __ATOMIC_RELAXED);
    usleep(700000);                         /* the linger: link down, the untimed wait */
    for (int i = 0; i < 3; i++) {
        epd_rect r = { 600, 100, 16, 16 };
        hfill(r, i & 1 ? 0xff : 0);
        int n0 = applied_n();
        double t0 = hnow();
        epd_stream_submit(s, r, EPD_A2_OR_DU, 0);
        for (int k = 0; applied_n() == n0 && k < 2000; k++) usleep(100);
        double w = (t_applied - t0) * 1e3;
        CHECK(applied_n() > n0, "wake(down): round %d not applied within 200 ms", i);
        if (w > wmax) wmax = w;
        wsum += w;
        epd_stream_wait_idle(s);
        usleep(600000);
    }
    /* a keepalive alone (pen hover) to the fully-down, untimed wait: the link comes up */
    double kmax = 0;
    for (int i = 0; i < 3; i++) {
        epd_stream_stats(s, &st);
        uint64_t links = st.links;
        double t0 = hnow();
        epd_stream_keepalive(s, 300);
        for (int k = 0; k < 2000; k++) { epd_stream_stats(s, &st); if (st.links > links) break; usleep(100); }
        double w = (hnow() - t0) * 1e3;
        CHECK(st.links > links, "wake(keepalive): round %d: no link up within 200 ms", i);
        if (w > kmax) kmax = w;
        usleep(900000);                     /* its 300 ms hold + the linger: down again */
    }
    __atomic_store_n(&epd_stream_link_warm_ms, 30000, __ATOMIC_RELAXED);
    fprintf(stderr, "epd-stream host: wake: %d rounds, submit -> applied avg %.2f max %.2f ms; keepalive -> link up max %.1f ms\n",
            rounds + 3, wsum / (rounds + 3), wmax, kmax);
    CHECK(wmax < 20, "wake: a submit waited %.2f ms for the drive thread (a lost wakeup = its 50 ms timed wait)", wmax);
    epd_stream_close(s);

    /* free_ms: right after a submit (the message still in the inbox), mid-run, idle */
    int fm[2][3];
    for (int inbox = 1; inbox >= 0; inbox--) {
        s = hopen(wbf, inbox);
        epd_rect r = { 300, 300, 200, 200 };
        hfill(r, 0);
        epd_stream_submit(s, r, EPD_DU, 0);     /* (the first DU fills the engine's table) */
        epd_stream_wait_idle(s);
        hfill(r, 0xff);
        epd_stream_submit(s, r, EPD_DU, 0);
        fm[inbox][0] = epd_stream_free_ms(s, r);
        usleep(120000);
        fm[inbox][1] = epd_stream_free_ms(s, r);
        epd_stream_wait_idle(s);
        fm[inbox][2] = epd_stream_free_ms(s, r);
        epd_stream_close(s);
    }
    fprintf(stderr, "epd-stream host: free_ms: after the submit %d / %d ms, 120 ms in %d / %d, idle %d / %d (inbox / lock)\n",
            fm[1][0], fm[0][0], fm[1][1], fm[0][1], fm[1][2], fm[0][2]);
    CHECK(fm[1][0] > 0 && fm[1][0] == fm[0][0], "free_ms right after the submit: inbox %d vs lock %d ms", fm[1][0], fm[0][0]);
    CHECK(fm[1][1] > 0 && fm[1][1] < fm[1][0] && abs(fm[1][1] - fm[0][1]) <= 24, "free_ms mid-run: inbox %d vs lock %d ms", fm[1][1], fm[0][1]);
    CHECK(fm[1][2] == 0 && fm[0][2] == 0, "free_ms idle: %d / %d", fm[1][2], fm[0][2]);

    /* idle: wait_idle right after the submit */
    s = hopen(wbf, 1);
    hfill((epd_rect){ 500, 500, 100, 100 }, 0);
    epd_stream_submit(s, (epd_rect){ 500, 500, 100, 100 }, EPD_DU, 0);
    epd_stream_wait_idle(s);
    epd_stream_stats(s, &st);
    CHECK(applied_n() == 1 && st.frames >= 10, "idle: wait_idle returned with %d applied, %llu frames", applied_n(), (unsigned long long)st.frames);
    fprintf(stderr, "epd-stream host: idle: wait_idle after a submit waited for %llu frames\n", (unsigned long long)st.frames);

    /* knobs: the cut through the inbox */
    uint64_t f0, f1;
    hfill((epd_rect){ 500, 500, 100, 100 }, 0xff);
    epd_stream_stats_reset(s);
    epd_stream_submit(s, (epd_rect){ 500, 500, 100, 100 }, EPD_DU, 0);
    epd_stream_wait_idle(s);
    epd_stream_stats(s, &st);
    f0 = st.frames;
    epd_stream_set_cut(s, 4);
    hfill((epd_rect){ 500, 500, 100, 100 }, 0);
    epd_stream_stats_reset(s);
    epd_stream_submit(s, (epd_rect){ 500, 500, 100, 100 }, EPD_DU, 0);
    epd_stream_wait_idle(s);
    epd_stream_stats(s, &st);
    f1 = st.frames;
    epd_stream_set_cut(s, 0);
    hfill((epd_rect){ 500, 500, 100, 100 }, 0xff);
    epd_stream_submit(s, (epd_rect){ 500, 500, 100, 100 }, EPD_DU, 0);
    epd_stream_wait_idle(s);
    fprintf(stderr, "epd-stream host: knobs: DU %llu frames, cut 4: %llu\n", (unsigned long long)f0, (unsigned long long)f1);
    CHECK(f1 + 4 == f0, "knobs: set_cut(4) through the inbox: %llu -> %llu frames", (unsigned long long)f0, (unsigned long long)f1);
    epd_stream_close(s);

    /* frames: the scene on both paths */
    static uint64_t seq[2][HMAX];
    int nseq[2];
    uint64_t fr[2];
    for (int inbox = 1; inbox >= 0; inbox--) {
        s = hopen(wbf, inbox);
        scene_frames(s);
        epd_stream_stats(s, &st);
        fr[inbox] = st.frames;
        nseq[inbox] = nhash < HMAX ? nhash : HMAX;
        memcpy(seq[inbox], hashes, (size_t)nseq[inbox] * sizeof hashes[0]);
        CHECK(st.merged >= 1 && st.superseded >= 1, "frames(%s): merged %llu superseded %llu (the scene should merge and supersede)",
              inbox ? "inbox" : "lock", (unsigned long long)st.merged, (unsigned long long)st.superseded);
        epd_stream_close(s);
    }
    int same = nseq[0] == nseq[1];
    int first = -1;
    for (int i = 0; same && i < nseq[0]; i++) if (seq[0][i] != seq[1][i]) { same = 0; first = i; }
    fprintf(stderr, "epd-stream host: frames: inbox %d flips (%llu drive frames), lock %d (%llu): %s\n", nseq[1], (unsigned long long)fr[1],
            nseq[0], (unsigned long long)fr[0], same ? "byte-identical" : "DIFFER");
    CHECK(same, "frames: the two paths flipped different frames (first difference at flip %d)", first);

    /* overlap : the scene, then a scroll burst (full-window cut
     * steps 30 ms apart over running ones: jobs, finishes around them,
     * preempts) and a white GC16, with drive_overlap on and 4 bands on the
     * workers: no hang (wait_idle returns: the job's wakeup), jobs went out,
     * nothing joined, every pixel white at the end */
    {
        int ov0 = epd_stream_drive_overlap, nb0 = epd_claim_bands;
        epd_stream_drive_overlap = 1;
        epd_claim_bands = 4;
        s = hopen(wbf, 1);
        epd_stream_set_nonblock(s, 2);
        scene_frames(s);
        for (int i = 0; i < 12; i++) {
            for (int y = 60; y < 1360; y++)
                for (int x = 0; x < EPD_W; x++) grey[(size_t)y * EPD_W + x] = ((x / 9 + y / 13 + i * 3) % 5) ? 0xff : 0;
            epd_stream_submit(s, (epd_rect){ 0, 60, EPD_W, 1300 }, EPD_MODE_A2LEN(EPD_A2_OR_DU, 6), 0);
            usleep(30000);
        }
        memset(grey, 0xff, sizeof grey);
        epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
        double tw = hnow();
        epd_stream_wait_idle(s);
        char s4[256];
        epd_stream_s4(s, s4, sizeof s4);
        unsigned long long jobs = 0, joined = 1;
        const char *j = strstr(s4, " jobs");
        while (j && j > s4 && j[-1] >= '0' && j[-1] <= '9') j--;
        if (j) jobs = strtoull(j, NULL, 10);
        if ((j = strstr(s4, "joined "))) joined = strtoull(j + 7, NULL, 10);
        static int16_t dc[EPD_W * EPD_H];
        static uint8_t lv[EPD_W * EPD_H];
        int r;
        epd_stream_dc_map(s, dc, lv, NULL, &r);
        long nw = 0;
        for (size_t i = 0; i < sizeof lv; i++) nw += lv[i] != 30;
        fprintf(stderr, "epd-stream host: overlap: %s; idle after %.0f ms; %ld pixels not white\n", s4, (hnow() - tw) * 1e3, nw);
        CHECK(jobs > 0 && joined == 0 && nw == 0, "overlap: jobs %llu joined %llu, %ld pixels not white", jobs, joined, nw);
        epd_stream_close(s);
        epd_stream_drive_overlap = ov0;
        epd_claim_bands = nb0;
    }

    /* content : the submitter writes the plane while the drive thread claims
     * from it (4 bands on the workers, drive_overlap): rects of greys and of
     * black/white, each written then submitted (DU, GC16, cut A2_OR_DU),
     * some rewritten while their update waits; a claim may see a rect half
     * written (torn), the submit after the write claims the rest. Drained:
     * every pixel shows the plane's level */
    {
        int ov0 = epd_stream_drive_overlap, nb0 = epd_claim_bands;
        epd_stream_drive_overlap = 1;
        epd_claim_bands = 4;
        s = hopen(wbf, 1);
        epd_stream_set_nonblock(s, 2);
        uint32_t rs = 99;
        for (int i = 0; i < 300; i++) {
            rs = rs * 1103515245u + 12345u;
            int w = 32 + (int)(rs >> 8) % 900, h = 32 + (int)(rs >> 12) % 700;
            epd_rect r = { (int)(rs >> 4) % (EPD_W - w), (int)(rs >> 16) % (EPD_H - h), w, h };
            int kind = (rs >> 20) % 3, ph = (rs >> 24) & 7;
            for (int y = r.y; y < r.y + r.h; y++)
                for (int x = r.x; x < r.x + r.w; x++) {
                    int k = (x / 7 + y / 5 + ph) & 3;
                    grey[(size_t)y * EPD_W + x] = kind ? (k & 1 ? 0xff : 0) : (uint8_t)(k * 0x55);
                }
            int mode = kind == 0 ? EPD_GC16 : kind == 1 ? EPD_DU : EPD_MODE_A2LEN(EPD_A2_OR_DU, (int)(rs >> 9) % 5);
            epd_stream_submit(s, r, mode, 0);
            if (!(i % 7)) usleep(2000 + (int)(rs >> 10) % 8000);
        }
        epd_stream_wait_idle(s);
        static int16_t dc[EPD_W * EPD_H];
        static uint8_t lv[EPD_W * EPD_H];
        int r;
        epd_stream_dc_map(s, dc, lv, NULL, &r);
        long nd = 0;
        for (size_t i = 0; i < sizeof lv; i++) nd += lv[i] != (grey[i] & 0xF0) >> 3;
        epd_stream_stats(s, &st);
        fprintf(stderr, "epd-stream host: content: 300 writes + submits under drive_overlap, merged %llu superseded %llu; %ld pixels not the plane's\n",
                (unsigned long long)st.merged, (unsigned long long)st.superseded, nd);
        CHECK(nd == 0, "content: drained, %ld pixels not the plane's", nd);
        memset(grey, 0xff, sizeof grey);
        epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
        epd_stream_wait_idle(s);
        epd_stream_close(s);
        epd_stream_drive_overlap = ov0;
        epd_claim_bands = nb0;
    }

    /* unclaimed (I10, glassine-epdd-desktop's grab waits on it): a DU behind a
     * running GC16 is unclaimed over its rect (not beside it) until the
     * GC16 ends and it claims; both paths. Then the popup pair the way the
     * daemon does it: the dither, its DU, the wait, the greys, their GC16 */
    for (int ib = 0; ib < 2; ib++) {
        s = hopen(wbf, ib);
        epd_rect card = { 400, 300, 600, 400 }, beside = { 1200, 300, 300, 300 };
        blocker(s, card);
        hfill(card, 0);
        epd_stream_submit(s, card, EPD_DU, 0);
        int u0 = epd_stream_unclaimed(s, card), ub = epd_stream_unclaimed(s, beside), ui = epd_stream_unclaimed(s, (epd_rect){ 500, 400, 10, 10 });
        double t0 = hnow();
        while (epd_stream_unclaimed(s, card) && hnow() - t0 < 5) usleep(500);
        double tw = hnow() - t0;
        CHECK(u0 && ui && !ub, "unclaimed(%s): over the DU %d, inside it %d, beside it %d (want 1 1 0)", ib ? "inbox" : "lock", u0, ui, ub);
        CHECK(tw < 5, "unclaimed(%s): the DU never claimed", ib ? "inbox" : "lock");
        epd_stream_wait_idle(s);
        CHECK(!epd_stream_unclaimed(s, card), "unclaimed(%s): idle, still unclaimed", ib ? "inbox" : "lock");
        for (int y = card.y; y < card.y + card.h; y++)
            for (int x = card.x; x < card.x + card.w; x++) grey[(size_t)y * EPD_W + x] = (x ^ y) & 3 ? 0xff : 0;
        epd_stream_submit(s, card, EPD_DU, 0);
        t0 = hnow();
        while (epd_stream_unclaimed(s, card) && hnow() - t0 < 5) usleep(500);
        for (int y = card.y; y < card.y + card.h; y++)
            for (int x = card.x; x < card.x + card.w; x++) grey[(size_t)y * EPD_W + x] = (uint8_t)((x - card.x) / 40 * 17);
        epd_stream_submit(s, card, EPD_GC16, 0);
        epd_stream_wait_idle(s);
        static int16_t dc[EPD_W * EPD_H];
        static uint8_t lv[EPD_W * EPD_H];
        int r;
        epd_stream_dc_map(s, dc, lv, NULL, &r);
        long nd = 0;
        for (size_t i = 0; i < sizeof lv; i++) nd += lv[i] != (grey[i] & 0xF0) >> 3;
        CHECK(nd == 0, "unclaimed(%s): the popup pair drained, %ld pixels not the plane's", ib ? "inbox" : "lock", nd);
        fprintf(stderr, "epd-stream host: unclaimed (%s): the DU behind a GC16 claimed after %.0f ms\n", ib ? "inbox" : "lock", tw * 1e3);
        memset(grey, 0xff, sizeof grey);
        epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
        epd_stream_wait_idle(s);
        epd_stream_close(s);
    }

#ifdef LIVE
    update_suite(wbf);
#endif
    fprintf(stderr, "epd-stream host: %s (%d failures, %.1f s)\n", fails ? "FAIL" : "ok", fails, hnow() - t_suite);
    return fails != 0;
}

#ifdef EPD_GPU
/* scene `stagger` (-DEPD_GPU): GPU drive frames, the stagger
 * with stagger=check: a scroll of cut A2/3 steps 30 ms apart, a GC16 popup in
 * the middle (an exact update on the lanes' lines: it waits for their rest), more scroll, a white GC16.
 * First arms and all parked again, arms taken, no check difference (frames, state,
 * self), no takeover forced, every pixel white at the end. One scroll with a
 * writer thread changing the plane at full rate (the target phase writes T
 * only in the window: the check stays 0 bad) */
static void scroll(epd_stream *s, int n, int ph)
{
    for (int i = 0; i < n; i++) {
        for (int y = 60; y < 1360; y++)
            for (int x = 0; x < EPD_W; x++) {
                int k = (x / 11 + y / 17 + (i + ph) * 4) % 6;
                /* (ph 7: grey cells too, which no lane may target: owed to a GC16) */
                grey[(size_t)y * EPD_W + x] = ph == 7 && k == 3 && ((x / 11) & 7) == 0 ? 0x80 : k ? 0xff : 0;
            }
        epd_stream_submit(s, (epd_rect){ 0, 60, EPD_W, 1300 }, EPD_MODE_A2LEN(EPD_A2, 3), 0);
        usleep(30000);
    }
}

/* the writer thread of the target phase's determinism (design 3.6): the
 * content plane changed at full rate, no submit, while the run drives (the
 * phase reads the plane without a lock; T is the one latch the GPU and the
 * check's CPU twin both read, so the check stays 0 bad however the plane
 * tears) */
static volatile int g_wr_on;
static unsigned long g_wr_n;
static void *g_writer(void *a)
{
    (void)a;
    unsigned k = 1;
    while (__atomic_load_n(&g_wr_on, __ATOMIC_ACQUIRE)) {
        for (int y = 60; y < 1360; y += 3)
            for (int x = 0; x < EPD_W; x++) {
                k = k * 1103515245u + 12345u;
                __atomic_store_n(&grey[(size_t)y * EPD_W + x], (uint8_t)((k >> 16) % 5 == 0 ? 0x80 : (k >> 17) & 1 ? 0xff : 0), __ATOMIC_RELAXED);
            }
        g_wr_n++;
    }
    return NULL;
}

/* the plane's pixels whose engine level is not theirs (drained == the plane) */
static long not_plane(epd_stream *s)
{
    static int16_t dc[EPD_W * EPD_H];
    static uint8_t lv[EPD_W * EPD_H];
    int r;
    epd_stream_dc_map(s, dc, lv, NULL, &r);
    long n = 0;
    for (size_t i = 0; i < sizeof lv; i++) n += lv[i] != (grey[i] & 0xF0) >> 3;
    return n;
}
/* the lines of r armed (or EVICTING) within ms, polled */
static long armed_within(epd_stream *s, epd_rect r, int ms)
{
    long n[4] = { 0 };
    for (int k = 0; k < ms; k++) {
        epd_stream_line_counts(s, r, 0, n);
        if (n[1] + n[2]) break;
        usleep(1000);
    }
    return n[1] + n[2];
}
static void settle(epd_stream *s)
{
    epd_stream_wait_idle(s);
    usleep(300000);                         /* (the run's quiet end, the rest time) */
    epd_stream_wait_idle(s);
}
static int chk_clean(const epd_stats *a, const epd_stats *b)
{
    return b->stag_chk_frames > a->stag_chk_frames && b->stag_chk_frames_bad == a->stag_chk_frames_bad &&
           b->stag_chk_state_bad == a->stag_chk_state_bad && b->stag_chk_self_bad == a->stag_chk_self_bad;
}
#define D(f) ((unsigned long long)(s1.f - s0.f))

/* updates off the lanes' lines during a scroll: (a) a DU (a popup's dithered
 * card) and a pen piece are LUT updates at once, in stagger frames; (b) a cut
 * step and a GC16 over it in one window: the step's lines arm, the GC16 waits
 * for their rest and claims none of them (I5 at the claim); (c) a step over
 * grey content arms (place: a grey never keeps a line from arming) */
static void beside_suite(epd_stream *s)
{
    epd_rect card = { 200, 1366, 320, 32 }, pen = { 900, 12, 96, 30 };
    settle(s);
    {   /* (a) */
        epd_stats s0, sm, s1;
        epd_stream_stats(s, &s0);
        scroll(s, 4, 1);
        for (int y = card.y; y < card.y + card.h; y++)
            for (int x = card.x; x < card.x + card.w; x++) grey[(size_t)y * EPD_W + x] = ((x ^ y) & 1) ? 0xff : 0;
        epd_stream_submit(s, card, EPD_DU, 0);
        hfill(pen, 0);
        epd_stream_submit_ink(s, pen, EPD_A2_OR_DU, 0);
        scroll(s, 4, 2);
        epd_stream_stats(s, &sm);
        settle(s);
        epd_stream_stats(s, &s1);
        long ng = not_plane(s);
        fprintf(stderr, "epd-stream host: beside (off the lines): %llu joined, %llu LUT claims in stagger frames, first arms %llu, check %llu frames (%llu bad); %ld pixels not the plane's\n",
                D(stag_joined), (unsigned long long)(sm.stag_lut_claims - s0.stag_lut_claims), D(stag_entries), D(stag_chk_frames), D(stag_chk_frames_bad), ng);
        if (epd_stream_stag_ctl == 4)       /* (mixed frames) */
            CHECK(sm.stag_lut_claims >= s0.stag_lut_claims + 2, "beside (off the lines): %llu LUT claims (the DU and the pen piece: 2)",
                  (unsigned long long)(sm.stag_lut_claims - s0.stag_lut_claims));
        CHECK(chk_clean(&s0, &s1), "beside (off the lines): lanes check differences or no checked frames");
        CHECK(ng == 0, "beside (off the lines): drained, %ld pixels not the plane's", ng);
    }
    {   /* (b) */
        epd_stats s0, s1;
        epd_rect c2 = { 640, 1366, 320, 32 }, g = { 608, 1362, 400, 40 };
        epd_stream_stats(s, &s0);
        scroll(s, 4, 3);
        for (int y = g.y; y < g.y + g.h; y++)
            for (int x = g.x; x < g.x + g.w; x++) grey[(size_t)y * EPD_W + x] = 0x60 + ((x / 25) % 6) * 0x20;
        for (int y = c2.y; y < c2.y + c2.h; y++)
            for (int x = c2.x; x < c2.x + c2.w; x++) grey[(size_t)y * EPD_W + x] = ((x / 2 + y) & 1) ? 0xff : 0;
        epd_stream_submit(s, c2, EPD_MODE_A2LEN(EPD_A2, 3), 0);    /* (one window: the step, the GC16 behind it) */
        epd_stream_submit(s, g, EPD_GC16, 0);
        long ca = armed_within(s, c2, 200);
        scroll(s, 4, 4);
        settle(s);
        epd_stream_stats(s, &s1);
        long ng = not_plane(s);
        fprintf(stderr, "epd-stream host: beside (one window): %llu waits for lines, step lines armed %ld, exact claims over the lanes' lines %llu, "
                "check %llu frames (%llu bad); %ld pixels not the plane's\n",
                D(wait_lines), ca, D(stag_claim_lanes), D(stag_chk_frames), D(stag_chk_frames_bad), ng);
        CHECK(ca > 0, "beside (one window): the step's lines did not arm");
        CHECK(s1.wait_lines > s0.wait_lines, "beside (one window): the GC16 did not wait for its lines");
        CHECK(s1.stag_claim_lanes == s0.stag_claim_lanes, "beside (one window): %llu exact claims over lines the lanes hold or want", D(stag_claim_lanes));
        CHECK(chk_clean(&s0, &s1), "beside (one window): lanes check differences or no checked frames");
        CHECK(ng == 0, "beside (one window): drained, %ld pixels not the plane's", ng);
    }
    {   /* (c) */
        epd_rect gr = { 1100, 1364, 400, 36 }, c3 = { 1150, 1368, 300, 28 };
        hfill(gr, 0x80);
        epd_stream_submit(s, gr, EPD_GC16, 0);
        settle(s);
        scroll(s, 4, 5);
        for (int y = c3.y; y < c3.y + c3.h; y++)       /* (dithered, a standing grey every 4th pixel) */
            for (int x = c3.x; x < c3.x + c3.w; x++) grey[(size_t)y * EPD_W + x] = (x & 3) == 3 ? 0x80 : ((x ^ y) & 1) ? 0xff : 0;
        epd_stream_submit(s, c3, EPD_MODE_A2LEN(EPD_A2, 3), 0);
        long ca = armed_within(s, c3, 200);
        scroll(s, 4, 6);
        settle(s);
        long ng = not_plane(s);
        fprintf(stderr, "epd-stream host: beside (a step over greys): its lines armed %ld; %ld pixels not the plane's\n", ca, ng);
        CHECK(ca > 0, "beside (a step over greys): its lines did not arm");
        CHECK(ng == 0, "beside (a step over greys): drained, %ld pixels not the plane's", ng);
    }
}
#undef D

static int stagger_suite(const char *wbf)
{
    double t0 = hnow();
    epd_stream_gpu = 1;
    epd_stream_stagger = 1;
    epd_stream_stag_check = 1;
    if (getenv("STAG_CTL4")) {              /* (stagger_ctl 4: its parameters; "stagger_ctl 4: bit planes" in the log = it ran) */
        epd_stream_stag_ctl = 4;
        epd_stream_stag_payrule = 1;
        epd_stream_stag_cap = 3;
        if (getenv("STAG_STRIPE")) epd_stream_stag_stripe = atoi(getenv("STAG_STRIPE"));
        if (getenv("STAG_VERBOSE")) epd_stream_verbose = 1;
    }
    int direct = getenv("STAG_DIRECT") != NULL;    /* (handoff=lock: the submitter's takes are marked, placed at the next upload) */
    epd_stream *s = hopen(wbf, !direct);
    if (epd_stream_gpu_dead(s)) { fprintf(stderr, "epd-stream host: stagger: no GPU drive frames (skipped)\n"); epd_stream_close(s); return 0; }
    hfill((epd_rect){ 1800, 1380, 40, 20 }, 0);     /* (the link up first: before it the inbox's steps arrive at once) */
    epd_stream_submit(s, (epd_rect){ 1800, 1380, 40, 20 }, EPD_DU, 0);
    epd_stream_wait_idle(s);
    scroll(s, 20, 0);
    hfill((epd_rect){ 400, 400, 600, 400 }, 0x40);
    epd_stream_submit(s, (epd_rect){ 400, 400, 600, 400 }, EPD_GC16, 0);
    usleep(200000);
    scroll(s, 20, 3);
    epd_stream_wait_idle(s);
    usleep(300000);                         /* (the quiet end of the last run) */
    /* greys in the scrolled content (I9: lanes hold black/white only): the
     * lanes leave them, owed boxes drive them by GC16; drained = the plane */
    epd_stats so;
    epd_stream_stats(s, &so);
    scroll(s, 12, 7);
    epd_stream_wait_idle(s);
    usleep(300000);
    epd_stream_wait_idle(s);
    {
        static int16_t dc0[EPD_W * EPD_H];
        static uint8_t lv0[EPD_W * EPD_H];
        int r0;
        epd_stream_dc_map(s, dc0, lv0, NULL, &r0);
        long ng = 0;
        for (size_t i = 0; i < sizeof lv0; i++) ng += lv0[i] != (grey[i] & 0xF0) >> 3;
        epd_stats sg;
        epd_stream_stats(s, &sg);
        fprintf(stderr, "epd-stream host: stagger (greys): %llu lane pixels owed to a GC16, %ld pixels not the plane's\n",
                (unsigned long long)(sg.stag_lane_owed - so.stag_lane_owed), ng);
        CHECK(sg.stag_lane_owed > so.stag_lane_owed, "stagger (greys): no lane pixel owed (the case not reached)");
        CHECK(ng == 0, "stagger (greys): drained, %ld pixels not the plane's", ng);
    }
    {   /* updates on the run's lines (design 4.3): a DU of a dithered card
         * mid-scroll joins the run, a GC16 of greys over the run's lines waits
         * for its quiet end; neither ends it; drained = the plane */
        epd_stats s0, s1;
        epd_stream_stats(s, &s0);
        scroll(s, 4, 1);
        for (int y = 300; y < 500; y++)
            for (int x = 200; x < 520; x++) grey[(size_t)y * EPD_W + x] = ((x ^ y) & 1) ? 0xff : 0;
        epd_stream_submit(s, (epd_rect){ 200, 300, 320, 200 }, EPD_DU, 0);
        usleep(30000);
        for (int y = 700; y < 800; y++)
            for (int x = 300; x < 500; x++) grey[(size_t)y * EPD_W + x] = 0x40 + ((x / 20) % 8) * 0x10;
        epd_stream_submit(s, (epd_rect){ 300, 700, 200, 100 }, EPD_GC16, 0);
        epd_stream_wait_idle(s);
        usleep(300000);
        epd_stream_wait_idle(s);
        epd_stream_stats(s, &s1);
        static int16_t dc1[EPD_W * EPD_H];
        static uint8_t lv1[EPD_W * EPD_H];
        int r1;
        epd_stream_dc_map(s, dc1, lv1, NULL, &r1);
        long ng = 0;
        for (size_t i = 0; i < sizeof lv1; i++) ng += lv1[i] != (grey[i] & 0xF0) >> 3;
        fprintf(stderr, "epd-stream host: stagger (on the lanes' lines): %llu joined, %llu waits for lines; %ld pixels not the plane's\n",
                (unsigned long long)(s1.stag_joined - s0.stag_joined), (unsigned long long)(s1.wait_lines - s0.wait_lines), ng);
        CHECK(s1.stag_joined > s0.stag_joined, "stagger (on the run): the DU did not join the run");
        CHECK(s1.wait_lines > s0.wait_lines, "stagger (on the run): the GC16 did not wait for its lines");
        CHECK(s1.stag_exits > s0.stag_exits, "stagger (on the run): its lines did not all rest");
        CHECK(ng == 0, "stagger (on the run): drained, %ld pixels not the plane's", ng);
    }
    {   /* stagger=off right behind a cut step: the lanes' unreached targets
         * take WANT at the takeover and go to the engine (WANT boxes);
         * drained = the plane */
        epd_stats s0, s1;
        epd_stream_stats(s, &s0);
        s1 = s0;
        for (int k = 0; k < 4 && s1.stag_take_want == s0.stag_take_want; k++) {
            scroll(s, 2, 2 + k);
            for (int y = 60; y < 1360; y++)
                for (int x = 0; x < EPD_W; x++) grey[(size_t)y * EPD_W + x] = ((x / 13 + y / 19 + k) % 3) ? 0xff : 0;
            epd_stream_submit(s, (epd_rect){ 0, 60, EPD_W, 1300 }, EPD_MODE_A2LEN(EPD_A2, 3), 0);
            usleep(20000);
            epd_stream_stagger = 0;
            epd_stream_wait_idle(s);
            usleep(300000);
            epd_stream_wait_idle(s);
            epd_stream_stagger = 1;
            epd_stream_stats(s, &s1);
        }
        static int16_t dc2[EPD_W * EPD_H];
        static uint8_t lv2[EPD_W * EPD_H];
        int r2;
        epd_stream_dc_map(s, dc2, lv2, NULL, &r2);
        long ng = 0;
        for (size_t i = 0; i < sizeof lv2; i++) ng += lv2[i] != (grey[i] & 0xF0) >> 3;
        fprintf(stderr, "epd-stream host: stagger (off mid-step): %llu lines took WANT at a takeover, %llu WANT boxes; %ld pixels not the plane's\n",
                (unsigned long long)(s1.stag_take_want - s0.stag_take_want),
                (unsigned long long)(s1.stag_want_boxes - s0.stag_want_boxes), ng);
        CHECK(s1.stag_take_want > s0.stag_take_want && s1.stag_want_boxes > s0.stag_want_boxes, "stagger (off mid-step): no WANT handed to the engine");
        CHECK(ng == 0, "stagger (off mid-step): drained, %ld pixels not the plane's", ng);
    }
    {   /* the target phase in the window (design 3.6, I8): a writer thread
         * changes the plane at full rate during a scroll; the check (GPU
         * against its CPU twin, both reading T) stays 0 bad. The writer owes
         * I1: after it stops, one covering submit; drained = the plane */
        epd_stats s0, s1;
        epd_stream_stats(s, &s0);
        pthread_t wt;
        g_wr_n = 0;
        __atomic_store_n(&g_wr_on, 1, __ATOMIC_RELEASE);
        int wok = !pthread_create(&wt, NULL, g_writer, NULL);
        scroll(s, 16, 5);
        __atomic_store_n(&g_wr_on, 0, __ATOMIC_RELEASE);
        if (wok) pthread_join(wt, NULL);
        for (int y = 60; y < 1360; y++)
            for (int x = 0; x < EPD_W; x++) grey[(size_t)y * EPD_W + x] = ((x / 7 + y / 9) & 1) ? 0xff : 0;
        epd_stream_submit(s, (epd_rect){ 0, 60, EPD_W, 1300 }, EPD_MODE_A2LEN(EPD_A2, 3), 0);
        epd_stream_wait_idle(s);
        usleep(300000);
        epd_stream_wait_idle(s);
        epd_stream_stats(s, &s1);
        static int16_t dc3[EPD_W * EPD_H];
        static uint8_t lv3[EPD_W * EPD_H];
        int r3;
        epd_stream_dc_map(s, dc3, lv3, NULL, &r3);
        long ng = 0;
        for (size_t i = 0; i < sizeof lv3; i++) ng += lv3[i] != (grey[i] & 0xF0) >> 3;
        fprintf(stderr, "epd-stream host: stagger (plane writer): %lu passes over the plane meanwhile, %llu steps, check %llu frames (%llu bad), "
                "self %llu bad; %ld pixels not the plane's\n", g_wr_n, (unsigned long long)(s1.stag_subs - s0.stag_subs),
                (unsigned long long)(s1.stag_chk_frames - s0.stag_chk_frames), (unsigned long long)(s1.stag_chk_frames_bad - s0.stag_chk_frames_bad),
                (unsigned long long)(s1.stag_chk_self_bad - s0.stag_chk_self_bad), ng);
        CHECK(wok && g_wr_n > 0, "stagger (plane writer): the writer did not run");
        CHECK(s1.stag_subs > s0.stag_subs && s1.stag_chk_frames > s0.stag_chk_frames, "stagger (plane writer): no checked frames (the case not reached)");
        CHECK(s1.stag_chk_frames_bad == s0.stag_chk_frames_bad && s1.stag_chk_state_bad == s0.stag_chk_state_bad &&
              s1.stag_chk_self_bad == s0.stag_chk_self_bad, "stagger (plane writer): check differences");
        CHECK(ng == 0, "stagger (plane writer): drained, %ld pixels not the plane's", ng);
    }
    {   /* the target phase's parts (lane_place, lane_par_lines): a
         * full-window scroll's phases mid-run place lines that are already
         * ARMED (new targets alone); they count as lines to place, so the
         * phases go to the pool like the run start's fresh arms. The run's
         * steps each place ~150k lines (past any threshold): at least as many
         * pool phases as cut steps after the first */
        epd_stats s0, s1;
        epd_stream_stats(s, &s0);
        scroll(s, 10, 3);
        epd_stream_wait_idle(s);
        usleep(300000);
        epd_stream_wait_idle(s);
        epd_stream_stats(s, &s1);
        unsigned long long subs = s1.stag_subs - s0.stag_subs, pool = s1.stag_ph_n[1] - s0.stag_ph_n[1], one = s1.stag_ph_n[0] - s0.stag_ph_n[0];
        unsigned long long pl = s1.stag_ph_lines[1] - s0.stag_ph_lines[1], ol = s1.stag_ph_lines[0] - s0.stag_ph_lines[0];
        fprintf(stderr, "epd-stream host: stagger (phase parts): %llu steps; phases on the pool %llu (%llu lines), in one part %llu (%llu lines)\n", subs, pool, pl, one, ol);
        CHECK(subs >= 4, "stagger (phase parts): %llu steps (the case not reached)", subs);
        CHECK(pool + 1 >= subs, "stagger (phase parts): %llu of %llu steps' phases on the pool (mid-run new targets not counted as lines to place?)", pool, subs);
        CHECK(!one || ol / one < (unsigned long long)epd_stream_lane_par_lines, "stagger (phase parts): one-part phases of %llu lines on avg, past lane_par_lines",
              one ? ol / one : 0);
    }
    beside_suite(s);
    memset(grey, 0xff, sizeof grey);
    epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
    epd_stream_wait_idle(s);
    epd_stats st;
    epd_stream_stats(s, &st);
    static int16_t dc[EPD_W * EPD_H];
    static uint8_t lv[EPD_W * EPD_H];
    int r;
    epd_stream_dc_map(s, dc, lv, NULL, &r);
    long nw = 0;
    for (size_t i = 0; i < sizeof lv; i++) nw += lv[i] != 30;
    fprintf(stderr, "epd-stream host: stagger (lanes): %llu runs (%llu exits), %llu steps, %llu frames; check %llu frames (%llu bad, %llu px), "
            "state bad %llu, self %llu (%llu bad); lanes: %llu arms, acks after %llu frames in all, %llu forced, syncs %.2f ms; "
            "pool: %llu arms, %llu rest passes; lines: %llu left wanting, %llu took WANT at a takeover, %llu WANT boxes; "
            "%ld pixels not white, %s, %.1f s\n",
            (unsigned long long)st.stag_entries, (unsigned long long)st.stag_exits, (unsigned long long)st.stag_subs,
            (unsigned long long)st.stag_frames, (unsigned long long)st.stag_chk_frames, (unsigned long long)st.stag_chk_frames_bad,
            (unsigned long long)st.stag_chk_px_bad, (unsigned long long)st.stag_chk_state_bad, (unsigned long long)st.stag_chk_self,
            (unsigned long long)st.stag_chk_self_bad,
            (unsigned long long)st.stag_lane_arms, (unsigned long long)st.stag_lane_ack_frames, (unsigned long long)st.stag_rest_late,
            st.stag_lane_sync_ms_sum,
            (unsigned long long)st.stag_lane_par, (unsigned long long)st.stag_lane_xpar,
            (unsigned long long)st.stag_lane_wait, (unsigned long long)st.stag_take_want, (unsigned long long)st.stag_want_boxes,
            nw, direct ? "direct path" : "inbox", hnow() - t0);
    CHECK(st.stag_entries >= 2 && st.stag_exits == st.stag_entries, "stagger: %llu runs, %llu exits", (unsigned long long)st.stag_entries,
          (unsigned long long)st.stag_exits);
    CHECK(st.stag_chk_frames > 0 && !st.stag_chk_frames_bad && !st.stag_chk_state_bad && !st.stag_chk_self_bad,
          "stagger: check differences");
    CHECK(!st.stag_rest_late, "stagger: %llu evicts waited out", (unsigned long long)st.stag_rest_late);
    CHECK(st.stag_lane_arms > 0, "stagger: no arms");
    CHECK(nw == 0, "stagger: %ld pixels not white", nw);
    epd_stream_close(s);
    fprintf(stderr, "epd-stream host: %s (%d failures)\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}

/* scene `early` (-DEPD_GPU; lane_early): content that arrives at random times
 * against the fence and the flip (the plane rewritten and submitted 0..28 ms
 * apart, now and then two in a row), with lane_early off, then win, then
 * flight, stagger=check on every frame: every frame's words read back and
 * compared with the reference twin's (0 differ, no self or state difference),
 * the early jobs really ran, drained == the plane, no evict waited out.
 * Scene `early-break` (GLASSINE_EARLY_BREAK=1): the negative control, an early
 * write forced into the flight of a frame that packs the same rows: the check
 * must report differences. */
static unsigned e_rs = 7;
static unsigned e_rnd(void) { e_rs ^= e_rs << 13; e_rs ^= e_rs >> 17; e_rs ^= e_rs << 5; return e_rs; }
static void e_content(int i, epd_rect r)
{
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = 0; x < EPD_W; x++) {
            int k = (x / 11 + y / 17 + i * 4) % 6;
            grey[(size_t)y * EPD_W + x] = k ? 0xff : 0;
        }
}
/* (a rect of 150..1300 rows from row 60: the jobs' predicted lengths fall on both sides of the deadline) */
static epd_rect e_rect(void)
{
    static const int hs[4] = { 150, 330, 600, 1300 };
    return (epd_rect){ 0, 60, EPD_W, hs[e_rnd() % 4] };
}
static void e_run(epd_stream *s, int n)
{
    for (int i = 0; i < n; i++) {
        epd_rect r = e_rect();
        e_content(i, r);
        epd_stream_submit(s, r, EPD_MODE_A2LEN(EPD_A2, 3), 0);
        if (e_rnd() % 7 == 0) {                 /* (a second one right behind) */
            r = e_rect();
            e_content(i + 1000, r);
            epd_stream_submit(s, r, EPD_MODE_A2LEN(EPD_A2, 3), 0);
        }
        usleep(e_rnd() % 28000);
    }
}
#undef D
#define D(f) ((unsigned long long)(s1.f - s0.f))
static int early_suite(const char *wbf, int kind)    /* 0 the learned estimate, 1 the negative control, 2 jobs always fit, 3 never fit */
{
    int brk = kind == 1;
    if (kind == 2) setenv("GLASSINE_EARLY_NSL", "1", 1);
    if (kind == 3) setenv("GLASSINE_EARLY_NSL", "1000000", 1);
    double t0 = hnow();
    setenv("GLASSINE_STAG_CHECK_EVERY", "1", 1);
    epd_stream_gpu = 1;
    epd_stream_stagger = 1;
    epd_stream_stag_check = 1;
    epd_stream_stag_ctl = 4;
    epd_stream_stag_payrule = 1;
    epd_stream_stag_cap = 3;
    epd_stream_stag_stripe = 0;
    if (getenv("EARLY_SEED")) e_rs = (unsigned)atoi(getenv("EARLY_SEED")) | 1;
    int rounds = getenv("EARLY_ROUNDS") ? atoi(getenv("EARLY_ROUNDS")) : 90;
    epd_stream *s = hopen(wbf, 1);
    if (epd_stream_gpu_dead(s)) { fprintf(stderr, "epd-stream host: early: no GPU drive frames (skipped)\n"); epd_stream_close(s); return 0; }
    hfill((epd_rect){ 1800, 1380, 40, 20 }, 0);
    epd_stream_submit(s, (epd_rect){ 1800, 1380, 40, 20 }, EPD_DU, 0);
    epd_stream_wait_idle(s);
    static const char *const nm[3] = { "off", "win", "flight" };
    for (int mode = brk ? 2 : 0; mode <= 2; mode++) {
        epd_stream_lane_early = mode;
        epd_stats s0, s1;
        epd_stream_stats(s, &s0);
        e_run(s, rounds);
        epd_stream_wait_idle(s);
        usleep(300000);
        epd_stream_wait_idle(s);
        epd_stream_stats(s, &s1);
        static int16_t dc[EPD_W * EPD_H];
        static uint8_t lv[EPD_W * EPD_H];
        int r;
        epd_stream_dc_map(s, dc, lv, NULL, &r);
        long ng = 0;
        for (size_t i = 0; i < sizeof lv; i++) ng += lv[i] != (grey[i] & 0xF0) >> 3;
        unsigned long long cf = D(stag_chk_frames), bad = D(stag_chk_frames_bad), sb = D(stag_chk_self_bad), stb = D(stag_chk_state_bad);
        unsigned long long ja = D(stag_early_n[0]), jb = D(stag_early_n[1]), df = D(stag_early_defer), lt = D(stag_early_late), ms = D(stag_early_missed);
        fprintf(stderr, "epd-stream host: early (%s%s): %llu steps, check %llu frames (%llu differ, state %llu, self %llu); "
                "jobs after the fence %llu, in a flight %llu, held %llu (then no job %llu), joined late %llu; %ld pixels not the plane's\n",
                nm[mode], kind == 1 ? ", forced write" : kind == 2 ? ", jobs always fit" : kind == 3 ? ", jobs never fit" : "", D(stag_subs), cf, bad, stb, sb, ja, jb, df, ms, lt, ng);
        CHECK(D(stag_subs) >= 4, "early (%s): %llu steps (the case not reached)", nm[mode], D(stag_subs));
        CHECK(cf > 0, "early (%s): no frames compared", nm[mode]);
        if (brk) {
            if (ja + jb == 0) CHECK(0, "early (%s): no early job ran (the control did not fire)", nm[mode]);
            else CHECK(bad + sb + stb > 0, "early (%s): a write forced into a frame that packs the same rows was not reported (%llu jobs)", nm[mode], ja + jb);
        } else {
            CHECK(bad == 0 && sb == 0 && stb == 0, "early (%s): check differences", nm[mode]);
            CHECK(ng == 0, "early (%s): drained, %ld pixels not the plane's", nm[mode], ng);
            CHECK(!D(stag_rest_late), "early (%s): %llu evicts waited out", nm[mode], D(stag_rest_late));
            if (mode == 0) CHECK(ja + jb == 0, "early (off): %llu jobs ran", ja + jb);
            if (mode == 1) CHECK(jb == 0, "early (win): %llu jobs in a flight", jb);
            if (kind == 2 && mode == 1) CHECK(ja > 0, "early (win, always fit): no job after the fence (%llu held)", df);
            if (kind == 2 && mode == 2) CHECK(ja > 0 && jb > 0, "early (flight, always fit): %llu jobs after the fence, %llu in a flight (%llu held)", ja, jb, df);
            if (kind == 3 && mode > 0) CHECK(ja + jb == 0 && df == 0 && ms == 0, "early (%s, never fit): %llu jobs, %llu held (a hold for content that never fits)", nm[mode], ja + jb, df);
        }
    }
    memset(grey, 0xff, sizeof grey);
    epd_stream_lane_early = 0;
    epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
    epd_stream_wait_idle(s);
    epd_stream_close(s);
    fprintf(stderr, "epd-stream host: early %s (%d failures, %.1f s)\n", fails ? "FAIL" : "ok", fails, hnow() - t0);
    return fails != 0;
}
#endif
#endif

/* the temperature as the daemons read it: the device adapter's (epd-adapter.h) */
static int adapter_celsius(void)
{
    epd_adapter ad;
    const char *from;
    epd_adapter_load(&ad, EPD_ADAPTER_CONF);
    int c = epd_adapter_celsius(&ad, &from);
    fprintf(stderr, "temperature %d C from %s\n", c, from ? from : "nowhere (the default)");
    return c;
}

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

static void fill(epd_rect r, int v)
{
    for (int y = r.y; y < r.y + r.h; y++) memset(grey + (size_t)y * EPD_W + r.x, v, r.w);
}

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: %s <wbf> <hv 0|1> [card|squares|full] [celsius]\n", argv[0]); return 2; }
    const char *scene = argc > 3 ? argv[3] : "card";
#ifdef EPD_HOST
    if (!strcmp(scene, "host")) return host_suite(argv[1]);
#ifdef EPD_GPU
    if (!strcmp(scene, "stagger")) return stagger_suite(argv[1]);
    if (!strcmp(scene, "early")) return early_suite(argv[1], 0);
    if (!strcmp(scene, "early-break")) return early_suite(argv[1], 1);
    if (!strcmp(scene, "early-fit")) return early_suite(argv[1], 2);
    if (!strcmp(scene, "early-never")) return early_suite(argv[1], 3);
#endif
#endif
    int hv = atoi(argv[2]);
    int c = argc > 4 && atoi(argv[4]) ? atoi(argv[4]) : adapter_celsius();
    int hold = argc > 5 ? atoi(argv[5]) : 2;
    epd_stream_verbose = 1;
    epd_stream *s = epd_stream_open(argv[1], c, hv);
    if (s) epd_stream_set_content(s, grey, EPD_W);
    if (!s) return 1;
    memset(grey, 0xff, sizeof grey);
    double t0 = now();

    if (!strcmp(scene, "card")) {
        epd_rect r = { 0, 0, 768, 478 };
        for (int i = 0; i < 16; i++) fill((epd_rect){ 16 + i * 46, 40, 46, 300 }, i * 17);
        fill((epd_rect){ 16, 380, 736, 60 }, 0);
        epd_stream_submit(s, r, EPD_GC16, 0);
        epd_stream_wait_idle(s);
        fprintf(stderr, "card on after %.0f ms\n", (now() - t0) * 1e3);
        sleep(hold);
        fill(r, 0xff);
        epd_stream_submit(s, r, EPD_GC16, 0);
    } else if (!strcmp(scene, "squares")) {
        epd_rect q[4] = { { 300, 300, 200, 200 }, { 700, 300, 200, 200 }, { 1100, 300, 200, 200 }, { 400, 400, 200, 200 } };
        for (int i = 0; i < 4; i++) {
            fill(q[i], 0);
            epd_stream_submit(s, q[i], EPD_DU, 0);
            usleep(60000);
        }
        epd_stream_wait_idle(s);
        fprintf(stderr, "squares on after %.0f ms\n", (now() - t0) * 1e3);
        sleep(hold);
        memset(grey, 0xff, sizeof grey);
        epd_stream_submit(s, (epd_rect){ 300, 300, 1000, 300 }, EPD_DU, 0);
    } else if (!strcmp(scene, "a2")) {
        /* the WBF's A2 (10 frames) via A2_OR_DU: three black squares, one at
         * a time with the link kept warm (first frame without the wake-up),
         * held, then erased the same way; every pixel W -> B -> W in A2 */
        epd_rect q[3] = { { 300, 900, 160, 160 }, { 600, 900, 160, 160 }, { 900, 900, 160, 160 } };
        epd_stream_keepalive(s, 3000);
        usleep(150000);
        for (int i = 0; i < 3; i++) {
            double t = now();
            fill(q[i], 0);
            epd_stream_submit(s, q[i], EPD_A2_OR_DU, 0);
            epd_stream_wait_idle(s);
            fprintf(stderr, "square %d: %.0f ms\n", i, (now() - t) * 1e3);
        }
        sleep(hold);
        epd_stream_keepalive(s, 3000);
        usleep(150000);
        memset(grey, 0xff, sizeof grey);
        double t = now();
        epd_stream_submit(s, (epd_rect){ 300, 900, 760, 160 }, EPD_A2_OR_DU, 0);
        epd_stream_wait_idle(s);
        fprintf(stderr, "erase: %.0f ms\n", (now() - t) * 1e3);
    } else if (!strcmp(scene, "full")) {
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) grey[(size_t)y * EPD_W + x] = (x * 16 / EPD_W) * 17;
        epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
        epd_stream_wait_idle(s);
        fprintf(stderr, "ramp on after %.0f ms\n", (now() - t0) * 1e3);
        sleep(hold);
        memset(grey, 0xff, sizeof grey);
        epd_stream_submit(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);
    } else { fprintf(stderr, "unknown scene %s\n", scene); epd_stream_close(s); return 2; }

    epd_stream_wait_idle(s);
    epd_stats st;
    epd_stream_stats(s, &st);
    epd_stream_close(s);
    printf("%s hv=%d %d C: %.0f ms, %llu updates, %llu frames, %llu late, %llu links, %llu rail drops, render max %.1f ms avg %.1f ms\n",
           scene, hv, c, (now() - t0) * 1e3, (unsigned long long)st.updates, (unsigned long long)st.frames,
           (unsigned long long)st.late, (unsigned long long)st.links, (unsigned long long)st.rail_drops,
           st.render_ms_max, st.frames ? st.render_ms_sum / st.frames : 0);
    return 0;
}
