/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-place-bench — the target phase (epd_line_place) on ARMED lines, before and after the fast
 * path: the frozen body (ref/ln-place-ref.c) against the live one, one part on the calling thread
 * and N parts on a pool of N pinned threads (part 0 on the caller, the others woken per phase and
 * waited for, as epd-drm.c pool_run_n does), over the full panel and a portrait window.
 *
 * epd-place-bench <eink_waveform.wbf> [-t THREADS] [-c CPULIST] [-n REPS] [-W w] [-H h] [-p PERCENT] [-e 0|1]
 *
 * State of a pass (restored before every pass, the restore not timed; -e 1, the default: the
 * caches flushed after it): every line of the box ARMED with WANT, except PERCENT (default 5) %
 * at random left PARKED with WANT (a line idle in W, so it arms: the slow branch); T the
 * previous page's levels, the plane the page shifted down 3 rows (text-like black and white with
 * about 12 % grey edge pixels, so most lines change targets and owe greys). The window is
 * W x H pixels (default 1820 x 1283: the portrait window, in the panel's 1872 x 1404) centred.
 * Printed per box and variant: the median ns a line (lines = the box's lines) and ms a phase.
 * CPULIST e.g. 4-7 (Note Air 1: the Gold cores). Not in it: the dma-buf syncs, the real-time
 * priority; those the daemon's stats line shows. */
#define _GNU_SOURCE
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include "../epd-engine.h"
#include "../epd-stagger.h"
#include "ref/ln-place-ref.h"

#define MAXT 8
static epd_engine E;
static uint8_t G[EPD_NPX];
static epd_lines L;
static int cpus[MAXT], ncpu;

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}
static uint8_t *slurp(const char *p, size_t *n)
{
    FILE *f = fopen(p, "rb");
    if (!f) { perror(p); exit(2); }
    fseek(f, 0, SEEK_END); *n = (size_t)ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *d = malloc(*n);
    if (!d || fread(d, 1, *n, f) != *n) exit(2);
    fclose(f);
    return d;
}
static int parse_cpus(const char *s)
{
    int n = 0;
    while (*s && n < MAXT) {
        char *e;
        int a = (int)strtol(s, &e, 10), b = a;
        if (e == s) break;
        if (*e == '-') b = (int)strtol(e + 1, &e, 10);
        for (int c = a; c <= b && n < MAXT; c++) cpus[n++] = c;
        s = *e == ',' ? e + 1 : e;
    }
    return n;
}
static void pin(int cpu)
{
    if (cpu < 0) return;
    cpu_set_t s;
    CPU_ZERO(&s);
    CPU_SET(cpu, &s);
    if (pthread_setaffinity_np(pthread_self(), sizeof s, &s)) fprintf(stderr, "epd-place-bench: pin to cpu %d failed\n", cpu);
}

static struct { epd_rect pr; int n, wopen, ref; epd_ln_part p[MAXT]; } PJ;
static void part(int i)
{
    int y0, y1;
    epd_line_part_rows(PJ.pr, i, PJ.n, &y0, &y1);
    (PJ.ref ? epd_line_place_ref : epd_line_place)(&E, &L, G, EPD_W, PJ.pr, y0, y1, 0, PJ.wopen, 0, 0, &PJ.p[i]);
}
static pthread_t wth[MAXT];
static pthread_mutex_t wmu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t wgo[MAXT], wdone = PTHREAD_COND_INITIALIZER;
static unsigned wgen;
static int wleft;
static void *worker(void *a)
{
    int i = (int)(intptr_t)a;
    pin(ncpu ? cpus[i % ncpu] : -1);
    pthread_mutex_lock(&wmu);
    unsigned seen = wgen;
    for (;;) {
        while (wgen == seen) pthread_cond_wait(&wgo[i], &wmu);
        seen = wgen;
        pthread_mutex_unlock(&wmu);
        part(i);
        pthread_mutex_lock(&wmu);
        if (!--wleft) pthread_cond_signal(&wdone);
    }
    return NULL;
}
/* one phase over pr as lane_place runs it: W's rows opened first when the parts run side by side, the parts' counters merged after */
static void phase(epd_rect pr, int n, int ref)
{
    PJ.pr = pr; PJ.n = n; PJ.ref = ref; PJ.wopen = n > 1;
    if (PJ.wopen) epd_pk_w_rows(&E, pr.y, pr.y + pr.h);
    if (n > 1) {
        pthread_mutex_lock(&wmu);
        wleft = n - 1;
        wgen++;
        for (int i = 1; i < n; i++) pthread_cond_signal(&wgo[i]);
        pthread_mutex_unlock(&wmu);
        part(0);
        pthread_mutex_lock(&wmu);
        while (wleft) pthread_cond_wait(&wdone, &wmu);
        pthread_mutex_unlock(&wmu);
    } else
        part(0);
    int wr = 0;
    for (int i = 0; i < n; i++) { epd_ln_count_add(&L.c, &PJ.p[i].d); wr |= PJ.p[i].wrote_w; }
    if (wr) epd_pk_w_sync(&E);
}

#define NW ((size_t)EPD_PK_S * EPD_H)
static uint8_t *sT, *sL;
static uint16_t *sW;
static uint32_t *sD;
static epd_ln_count sC;
static uint8_t *flush;
#define FLUSH (32u << 20)
static int g_flush = 1;
static volatile unsigned sink;
static void restore(void)
{
    memcpy(E.pk->T, sT, NW); memcpy(E.pk->W, sW, NW * 2); memcpy(E.pk->D, sD, NW * 4); memcpy(L.l, sL, EPD_LN_N);
    L.c = sC;
    if (g_flush) {
        unsigned x = 0;
        for (size_t i = 0; i < FLUSH; i += 64) { flush[i]++; x += flush[i]; }
        sink += x;
    }
}
static uint64_t rs = 1;
static unsigned rnd(void) { rs = rs * 6364136223846793005ull + 1442695040888963407ull; return (unsigned)(rs >> 33); }
/* a text-like page: glyph cells black on white, grey on the edges (about 12 %) */
static uint8_t page(int x, int y)
{
    unsigned h = ((unsigned)(x / 6) * 2654435761u) ^ ((unsigned)(y / 3) * 40503u + (unsigned)(y / 24) * 977u);
    h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
    if (y % 24 >= 17) return 0xFF;                      /* (the gap between lines of text) */
    if ((h & 7) < 3) return 0x00;
    if ((h & 7) == 3) return (uint8_t)(0x20 + ((h >> 8) & 0xBF));
    return 0xFF;
}
static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s <wbf> [-t THREADS] [-c CPULIST] [-n REPS] [-W w] [-H h] [-p PERCENT] [-e 0|1]\n", argv[0]); return 2; }
    int nthr = 4, reps = 31, ww = 1820, wh = 1283, park = 5;
    const char *cl = "any";
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "-t") && i + 1 < argc) nthr = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-c") && i + 1 < argc) ncpu = parse_cpus(cl = argv[++i]);
        else if (!strcmp(argv[i], "-n") && i + 1 < argc) reps = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-W") && i + 1 < argc) ww = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-H") && i + 1 < argc) wh = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-p") && i + 1 < argc) park = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-e") && i + 1 < argc) g_flush = atoi(argv[++i]) != 0;
    }
    if (nthr < 2) nthr = 2;
    if (nthr > MAXT) nthr = MAXT;
    if (reps < 1) reps = 1;
    if (ww > EPD_W) ww = EPD_W;
    if (wh > EPD_H) wh = EPD_H;
    size_t n;
    uint8_t *wbf = slurp(argv[1], &n);
    if (epd_init(&E, wbf, n, 24)) { fprintf(stderr, "bad waveform\n"); return 2; }
    if (!E.pk) { fprintf(stderr, "epd-place-bench: needs claim_state=packed (D, W, T)\n"); return 2; }
    epd_set_model(&E, 0, 1);
    if (epd_lines_init(&L) || !(sT = malloc(NW)) || !(sW = malloc(NW * 2)) || !(sD = malloc(NW * 4)) || !(sL = malloc(EPD_LN_N)) ||
        !(flush = calloc(1, FLUSH))) return 2;
    pin(ncpu ? cpus[0] : -1);
    for (int i = 0; i < MAXT; i++) pthread_cond_init(&wgo[i], NULL);
    for (int i = 1; i < nthr; i++)
        if (pthread_create(&wth[i], NULL, worker, (void *)(intptr_t)i)) { fprintf(stderr, "epd-place-bench: no thread\n"); return 2; }

    /* the state: T = the old page's levels (ARM set), the plane = the page 3 rows down, D = the old levels, W idle */
    for (int y = 0; y < EPD_H; y++)
        for (int x = 0; x < EPD_W; x++) {
            size_t q = (size_t)y * EPD_PK_S + (size_t)x;
            unsigned lv = (unsigned)(page(x, y) & 0xF0) >> 3;
            E.pk->T[q] = (uint8_t)(lv | EPD_PK_ARM);
            E.pk->D[q] = lv;
            E.pk->W[q] = EPD_PK_IDLE;
            G[(size_t)y * EPD_W + x] = page(x, y + 3);
        }
    struct { const char *nm; int w, h; } boxes[2] = { { "full panel", EPD_W, EPD_H }, { "window", ww, wh } };
    double *t = malloc(sizeof(double) * (size_t)reps * 4);
    printf("epd-place-bench: %d threads, cpus %s, %d reps, caches %s, %d %% parked, vector path %s\n", nthr, cl, reps, g_flush ? "flushed" : "warm", park,
#if !defined(EPD_LN_SCALAR) && (defined(__aarch64__) || defined(__SSE2__))
           "on"
#else
           "off"
#endif
    );
    for (int b = 0; b < 2; b++) {
        int w = boxes[b].w / EPD_LN_PX * EPD_LN_PX, h = boxes[b].h;
        epd_rect pr = { (EPD_W - w) / 2 / EPD_LN_PX * EPD_LN_PX, (EPD_H - h) / 2, w, h };
        epd_lines_reset(&L);
        rs = 1;
        long lines = 0;
        for (int y = pr.y; y < pr.y + pr.h; y++)
            for (int lx = pr.x / EPD_LN_PX; lx < (pr.x + pr.w) / EPD_LN_PX; lx++) {
                unsigned st = (int)(rnd() % 100) < park ? EPD_LN_PARKED : EPD_LN_ARMED;
                epd_ln_put(&L.c, y, &L.l[(size_t)y * EPD_LN_W + lx], st | EPD_LN_WANT);
                lines++;
            }
        memcpy(sT, E.pk->T, NW); memcpy(sW, E.pk->W, NW * 2); memcpy(sD, E.pk->D, NW * 4); memcpy(sL, L.l, EPD_LN_N);
        sC = L.c;
        double med[2][2];                       /* [ref][pool] */
        for (int r = 0; r < reps; r++)
            for (int ref = 0; ref < 2; ref++)
                for (int pool = 0; pool < 2; pool++) {
                    restore();
                    double a = now();
                    phase(pr, pool ? nthr : 1, 1 - ref);    /* (ref 0 = the old body, listed first) */
                    t[((size_t)ref * 2 + pool) * reps + r] = (now() - a) * 1e3;
                }
        printf("epd-place-bench: %s, %dx%d px, %ld lines\n", boxes[b].nm, w, h, lines);
        for (int k = 0; k < 4; k++) {
            qsort(t + (size_t)k * reps, (size_t)reps, sizeof(double), cmpd);
            med[k / 2][k % 2] = t[(size_t)k * reps + reps / 2];
        }
        for (int pool = 0; pool < 2; pool++) {
            double o = med[0][pool], nw = med[1][pool];
            printf("epd-place-bench:   %-9s before %6.3f ms %6.1f ns/line   after %6.3f ms %6.1f ns/line   x%.2f\n", pool ? "pool" : "one part", o,
                   o * 1e6 / (double)lines, nw, nw * 1e6 / (double)lines, o / nw);
        }
    }
    printf("epd-place-bench: ok\n");
    return 0;
}
