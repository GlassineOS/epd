/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-phase-bench — the stagger's target phase (epd_line_place, as
 * epd-drm.c lane_place runs it) in one part on the calling thread against N
 * parts on a pool of N threads (part 0 on the caller, the others woken per
 * phase and waited for, as pool_run does), swept over the lines to place, to
 * find the crossover the knob lane_par_lines (epd-knobs.h) should hold.
 *
 * epd-phase-bench <eink_waveform.wbf> [-t THREADS] [-c CPULIST] [-n REPS] [-w WIDTH] [-e 0|1]
 *
 * Two cases, each from a snapshot restored before every pass (the restore is
 * not timed; -e 1, the default: the caches flushed after it by a pass over
 * 32 MB, as after a frame of the GPU's):
 *   arm      every line of the box PARKED with WANT, the plane new black and
 *            white content: fresh arms (the W test, the FIN resolve into D,
 *            the target into T) — a run start;
 *   retarget every line ARMED with WANT, the plane new content: the targets
 *            alone (T) — a phase mid-run in a scroll.
 * The box: WIDTH (default the panel's) by h rows, h from 1 to the panel's
 * height; lines = h x WIDTH / 16. Per h the median of REPS passes each way.
 * The crossover printed: the fewest lines from which the pool is faster at
 * every larger size measured. CPULIST: e.g. 4-7 (Note Air 1: the Gold cores);
 * the caller runs part 0 on the first CPU, worker i on the next.
 * Not in it: the dma-buf syncs (each part syncs its own rows on the device;
 * the host has no dma-bufs), the drive thread's real-time priority. */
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
    if (pthread_setaffinity_np(pthread_self(), sizeof s, &s)) fprintf(stderr, "epd-phase-bench: pin to cpu %d failed\n", cpu);
}

/* the phase's parts (lane_job without the syncs) */
static struct { epd_rect pr; int n, wopen; epd_ln_part p[MAXT]; } PJ;
static void part(int i)
{
    int y0, y1;
    epd_line_part_rows(PJ.pr, i, PJ.n, &y0, &y1);
    epd_line_place(&E, &L, G, EPD_W, PJ.pr, y0, y1, 0, PJ.wopen, 0, 0, &PJ.p[i]);
}
/* the pool: as epd-drm.c pool_run_n, a condition per worker */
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
/* one phase over pr: n parts (1: the caller alone, W's rows opened by the part) */
static void phase(epd_rect pr, int n)
{
    long nst[4];
    epd_line_counts(&L, pr, 1, nst);
    PJ.pr = pr; PJ.n = n; PJ.wopen = n > 1 && nst[EPD_LN_PARKED] > 0;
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

/* the snapshot a pass starts from */
#define NW ((size_t)EPD_PK_S * EPD_H)
static uint8_t *sT, *sL;
static uint16_t *sW;
static uint32_t *sD;
static epd_ln_count sC;
static uint8_t *flush;
#define FLUSH (32u << 20)
static int g_flush = 1;
static void save(void)
{
    memcpy(sT, E.pk->T, NW); memcpy(sW, E.pk->W, NW * 2); memcpy(sD, E.pk->D, NW * 4); memcpy(sL, L.l, EPD_LN_N);
    sC = L.c;
}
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
static void content(int k)
{
    for (int y = 0; y < EPD_H; y++)
        for (int x = 0; x < EPD_W; x++) G[(size_t)y * EPD_W + x] = ((x / 11 + y / 7 + k) % 3) ? 0xff : 0;
}
static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s <wbf> [-t THREADS] [-c CPULIST] [-n REPS] [-w WIDTH] [-e 0|1]\n", argv[0]); return 2; }
    int nthr = 4, reps = 15, width = EPD_W;
    const char *cl = "any";
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "-t") && i + 1 < argc) nthr = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-c") && i + 1 < argc) ncpu = parse_cpus(cl = argv[++i]);
        else if (!strcmp(argv[i], "-n") && i + 1 < argc) reps = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-w") && i + 1 < argc) width = atoi(argv[++i]) / EPD_LN_PX * EPD_LN_PX;
        else if (!strcmp(argv[i], "-e") && i + 1 < argc) g_flush = atoi(argv[++i]) != 0;
    }
    if (nthr < 2) nthr = 2;
    if (nthr > MAXT) nthr = MAXT;
    if (reps < 1) reps = 1;
    if (width < EPD_LN_PX || width > EPD_W) width = EPD_W;
    size_t n;
    uint8_t *wbf = slurp(argv[1], &n);
    if (epd_init(&E, wbf, n, 24)) { fprintf(stderr, "bad waveform\n"); return 2; }
    if (!E.pk) { fprintf(stderr, "epd-phase-bench: needs claim_state=packed (D, W, T)\n"); return 2; }
    epd_set_model(&E, 0, 1);
    epd_assume(&E, 30);
    memset(G, 0xFF, sizeof G);
    epd_set_content(&E, G, EPD_W);
    epd_submit(&E, (epd_rect){ 0, 0, 8, 8 }, EPD_GC16, 1);
    while (epd_schedule(&E)) epd_advance(&E, NULL, NULL);
    if (epd_lines_init(&L) || !(sT = malloc(NW)) || !(sW = malloc(NW * 2)) || !(sD = malloc(NW * 4)) || !(sL = malloc(EPD_LN_N)) ||
        !(flush = calloc(1, FLUSH))) return 2;
    pin(ncpu ? cpus[0] : -1);
    for (int i = 0; i < MAXT; i++) pthread_cond_init(&wgo[i], NULL);
    for (int i = 1; i < nthr; i++)
        if (pthread_create(&wth[i], NULL, worker, (void *)(intptr_t)i)) { fprintf(stderr, "epd-phase-bench: no thread\n"); return 2; }

    static const int hs[] = { 1, 2, 4, 8, 16, 32, 64, 96, 128, 192, 256, 384, 512, 768, 1024, EPD_H };
    const int nh = (int)(sizeof hs / sizeof *hs);
    double *t1 = malloc(sizeof(double) * reps), *tp = malloc(sizeof(double) * reps);
    if (!t1 || !tp) return 2;
    printf("epd-phase-bench: %d threads, cpus %s, box %d px wide, %d reps, caches %s\n", nthr, cl,
           width, reps, g_flush ? "flushed" : "warm");
    for (int c = 0; c < 2; c++) {
        const char *nm = c ? "retarget" : "arm";
        double m1[16], mp[16];
        long ln[16];
        for (int k = 0; k < nh; k++) {
            epd_rect pr = { (EPD_W - width) / 2 / EPD_LN_PX * EPD_LN_PX, (EPD_H - hs[k]) / 2, width, hs[k] };
            /* the state: the box's lines PARKED (arm) or ARMED (retarget), all WANT, the plane new */
            epd_lines_reset(&L);
            content(1);
            if (c) {
                epd_line_mark(&L, pr);
                phase(pr, 1);
                content(2);
            }
            epd_line_mark(&L, pr);
            long nst[4];
            epd_line_counts(&L, pr, 1, nst);
            ln[k] = nst[c ? EPD_LN_ARMED : EPD_LN_PARKED];
            save();
            for (int r = 0; r < reps; r++) {
                restore();
                double a = now();
                phase(pr, 1);
                t1[r] = (now() - a) * 1e3;
                restore();
                a = now();
                phase(pr, nthr);
                tp[r] = (now() - a) * 1e3;
            }
            qsort(t1, (size_t)reps, sizeof *t1, cmpd);
            qsort(tp, (size_t)reps, sizeof *tp, cmpd);
            m1[k] = t1[reps / 2];
            mp[k] = tp[reps / 2];
            printf("epd-phase-bench: %-8s %4d rows %6ld lines: one part %.3f ms (%.1f ns a line), %d parts %.3f ms (%.1f ns a line)%s\n", nm, hs[k],
                   ln[k], m1[k], ln[k] ? m1[k] * 1e6 / ln[k] : 0, nthr, mp[k], ln[k] ? mp[k] * 1e6 / ln[k] : 0, mp[k] < m1[k] ? ", the pool faster" : "");
        }
        long cross = -1;
        for (int k = nh - 1; k >= 0 && mp[k] < m1[k]; k--) cross = ln[k];
        if (cross < 0) printf("epd-phase-bench: %s: crossover none (one part faster at the largest box)\n", nm);
        else printf("epd-phase-bench: %s: crossover %ld lines (the pool faster from there up)\n", nm, cross);
    }
    printf("epd-phase-bench: ok\n");
    return 0;
}
