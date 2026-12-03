/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-early-line-test — the early target phase (lane_early, epd_line_place_early)
 * against the window's (epd_line_place), over lines of every state:
 *   - on the ARMED lines with WANT it writes the bytes epd_line_place writes
 *     (T, L, the owed boxes, the counts of lines), from the same state;
 *   - it writes nothing else: no D, no W anywhere, no T or L byte of a PARKED
 *     or EVICTING line (they keep their WANT for the window);
 *   - in parts on threads side by side == in one part, bit for bit;
 *   - the host assertions: EPD_WIN_T aborts while a frame in flight may read T
 *     (flight 1), not while an early job is out (flight 2); EPD_WIN (D, W,
 *     the PARKED branch) aborts in both.
 * Built with -DEPD_HOST.
 *   epd-early-line-test <eink_waveform.wbf> [rounds] [seed] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <pthread.h>
#include <unistd.h>
#include <signal.h>
#include <sys/wait.h>
#include "../epd-engine.h"
#include "../epd-stagger.h"

static epd_engine E;
static uint8_t G[EPD_NPX];
static epd_lines L;
static long bad;
#define FAIL(...) do { if (bad++ < 30) { printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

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
static unsigned rs = 1;
static unsigned rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
static epd_rect rnd_rect(int wmax, int hmax)
{
    int w = 16 + (int)(rnd() % (unsigned)wmax), h = 1 + (int)(rnd() % (unsigned)hmax);
    if (w > EPD_W) w = EPD_W;
    int x = (int)(rnd() % (unsigned)(EPD_W - w + 1)), y = (int)(rnd() % (unsigned)(EPD_H - h + 1));
    return (epd_rect){ x, y, w, h };
}

#define TN ((size_t)EPD_PK_S * EPD_H)
typedef struct {
    uint8_t *T, *Lb;
    uint16_t *W;
    uint32_t *D;
    epd_ln_count c;
} snapst;
static snapst alloc_snap(void)
{
    snapst s;
    memset(&s, 0, sizeof s);
    s.T = malloc(TN); s.Lb = malloc(EPD_LN_N); s.W = malloc(TN * 2); s.D = malloc(TN * 4);
    if (!s.T || !s.Lb || !s.W || !s.D) exit(2);
    return s;
}
static void save(snapst *s) { memcpy(s->T, E.pk->T, TN); memcpy(s->Lb, L.l, EPD_LN_N); memcpy(s->W, E.pk->W, TN * 2); memcpy(s->D, E.pk->D, TN * 4); s->c = L.c; }
static void load(const snapst *s) { memcpy(E.pk->T, s->T, TN); memcpy(L.l, s->Lb, EPD_LN_N); memcpy(E.pk->W, s->W, TN * 2); memcpy(E.pk->D, s->D, TN * 4); L.c = s->c; }
static void recount(void)
{
    memset(&L.c, 0, sizeof L.c);
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            unsigned b = L.l[(size_t)y * EPD_LN_W + lx], band = (unsigned)y / EPD_LN_BAND;
            L.c.armed[band] += (b & 3) == EPD_LN_ARMED; L.c.evicting[band] += (b & 3) == EPD_LN_EVICTING; L.c.want[band] += !!(b & EPD_LN_WANT);
        }
}

#define NPART 4
static struct { epd_rect pr; int np; epd_ln_part *o; } PJ;
static void part_run(int i)
{
    int y0, y1;
    epd_line_part_rows(PJ.pr, i, PJ.np, &y0, &y1);
    epd_line_place_early(&E, &L, G, EPD_W, PJ.pr, y0, y1, 1, &PJ.o[i]);
}
static void *part_thread(void *a) { part_run((int)(intptr_t)a); return NULL; }

/* one state, every line kind; then the three runs */
static long n_armed, n_lines;
static void round_(void)
{
    /* the plane: black/white mostly, greys now and then */
    for (size_t i = 0; i < sizeof G; i++) { unsigned r = rnd(); G[i] = r % 11 == 0 ? 0x80 : (r >> 8) & 1 ? 0xff : 0; }
    memset(L.l, 0, EPD_LN_N);
    memset(&L.c, 0, sizeof L.c);
    /* lines armed over a few rects, then some evicting, then WANT over rects */
    epd_ln_part o;
    for (int k = 0; k < 3; k++) {
        epd_rect pr = epd_stag_lane_pad(rnd_rect(900, 500));
        epd_line_place(&E, &L, G, EPD_W, pr, pr.y, pr.y + pr.h, 1, 0, 0, 0, &o);
        epd_ln_count_add(&L.c, &o.d);
    }
    static uint8_t ack[(EPD_W / 8) * EPD_H];
    memset(ack, 1, sizeof ack);
    epd_ln_count d0;
    memset(&d0, 0, sizeof d0);
    epd_line_evict(&E, &L, epd_stag_lane_pad(rnd_rect(600, 200)), 0, 1 << 30, ack, &d0);
    epd_ln_count_add(&L.c, &d0);
    for (size_t i = 0; i < sizeof G; i++) if (rnd() % 5 == 0) G[i] ^= 0xff;        /* (new content over the lanes) */
    for (int k = 0; k < 2; k++) epd_line_mark(&L, rnd_rect(1200, 700));
    recount();
    static snapst S0, S1, S2, S3;
    static int ok;
    if (!ok) { S0 = alloc_snap(); S1 = alloc_snap(); S2 = alloc_snap(); S3 = alloc_snap(); ok = 1; }
    save(&S0);
    /* the reference: epd_line_place over a state where only the ARMED lines have WANT */
    long na = 0, nw = 0;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            uint8_t *b = L.l + (size_t)y * EPD_LN_W + lx;
            if ((*b & 3) != EPD_LN_ARMED) *b &= (uint8_t)~EPD_LN_WANT;
            else na += !!(*b & EPD_LN_WANT);
            nw += !!(S0.Lb[(size_t)y * EPD_LN_W + lx] & EPD_LN_WANT);
        }
    recount();
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    epd_ln_part oref;
    epd_line_place(&E, &L, G, EPD_W, all, 0, EPD_H, 0, 0, 0, 1, &oref);
    save(&S1);
    /* early, one part */
    load(&S0);
    epd_ln_part oe;
    epd_line_place_early(&E, &L, G, EPD_W, all, 0, EPD_H, 1, &oe);
    save(&S2);
    /* early, in parts on threads */
    load(&S0);
    epd_ln_part op[NPART];
    PJ.pr = all; PJ.np = NPART; PJ.o = op;
    pthread_t t[NPART];
    int nt = 0;
    for (int i = 1; i < NPART; i++) if (pthread_create(&t[nt], NULL, part_thread, (void *)(intptr_t)i)) part_run(i); else nt++;
    part_run(0);
    for (int i = 0; i < nt; i++) pthread_join(t[i], NULL);
    for (int i = 0; i < NPART; i++) epd_ln_count_add(&L.c, &op[i].d);
    save(&S3);
    n_armed += na; n_lines += nw;
    /* 1. the same bytes as the window's phase on the ARMED lines; T of the other lines, and D, W, untouched */
    long dT = 0, dL = 0, dD = 0, dW = 0, oT = 0, oL = 0;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            size_t li = (size_t)y * EPD_LN_W + lx, q = (size_t)y * EPD_PK_S + (size_t)lx * 16;
            int armed = (S0.Lb[li] & 3) == EPD_LN_ARMED && (S0.Lb[li] & EPD_LN_WANT);
            if (armed) {
                dT += !!memcmp(S1.T + q, S2.T + q, 16);
                dL += S1.Lb[li] != S2.Lb[li];
            } else {
                oT += !!memcmp(S0.T + q, S2.T + q, 16);
                oL += S0.Lb[li] != S2.Lb[li];
            }
        }
    dD = !!memcmp(S0.D, S2.D, TN * 4);
    dW = !!memcmp(S0.W, S2.W, TN * 2);
    if (dT || dL || oT || oL || dD || dW)
        FAIL("round: vs epd_line_place on the ARMED lines: T %ld, L %ld lines differ; other lines' T %ld, L %ld changed; D %ld, W %ld changed", dT, dL, oT, oL, dD, dW);
    if (oe.targeted != oref.targeted || oe.owed != oref.owed || oe.finarmed != oref.finarmed || oe.ty0 != oref.ty0 || oe.ty1 != oref.ty1 ||
        (oe.owed && memcmp(oe.ob, oref.ob, sizeof oe.ob)) || oe.dy1 > oe.dy0 || oe.wrote_w || oe.armed || oe.busy || oe.waiting)
        FAIL("round: the part's counts: targeted %ld/%ld owed %llu/%llu finarmed %llu/%llu rows %d..%d/%d..%d, D rows %d..%d, wrote_w %d armed %ld busy %ld waiting %ld",
             oe.targeted, oref.targeted, (unsigned long long)oe.owed, (unsigned long long)oref.owed, (unsigned long long)oe.finarmed, (unsigned long long)oref.finarmed,
             oe.ty0, oe.ty1, oref.ty0, oref.ty1, oe.dy0, oe.dy1, oe.wrote_w, oe.armed, oe.busy, oe.waiting);
    /* 2. in parts == one part */
    if (memcmp(S2.T, S3.T, TN) || memcmp(S2.Lb, S3.Lb, EPD_LN_N) || memcmp(S2.W, S3.W, TN * 2) || memcmp(S2.D, S3.D, TN * 4))
        FAIL("round: the parts on threads differ from one part (T, L, W or D)");
    {
        epd_ln_count c2 = S0.c, c3;
        epd_ln_count_add(&c2, &oe.d);
        c3 = S3.c;
        if (memcmp(&c2, &c3, sizeof c2)) FAIL("round: the line counters differ (one part, parts)");
        epd_ln_count keep = L.c;
        load(&S3);
        recount();
        if (memcmp(&keep, &L.c, sizeof keep)) FAIL("round: the counters merged are not a recount");
    }
    /* 3. the lines the early phase left WANT: the PARKED and EVICTING ones that had it */
    for (int y = 0; y < EPD_H; y += 7)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            size_t li = (size_t)y * EPD_LN_W + lx;
            if ((S0.Lb[li] & 3) != EPD_LN_ARMED && ((S0.Lb[li] ^ S2.Lb[li]) & EPD_LN_WANT)) { FAIL("round: a line not ARMED lost its WANT"); y = EPD_H; break; }
        }
}

/* a child that runs f and reports how it ended: 0 ran, 1 aborted */
static int aborts(int flight, int branch)
{
    fflush(stdout);
    pid_t p = fork();
    if (p < 0) exit(2);
    if (!p) {
        if (!freopen("/dev/null", "w", stderr)) _exit(3);
        E.pk->flight = flight;
        epd_ln_part o;
        epd_rect pr = { 0, 100, 160, 8 };
        if (branch == 0) epd_line_place_early(&E, &L, G, EPD_W, pr, pr.y, pr.y + pr.h, 0, &o);
        else epd_line_place(&E, &L, G, EPD_W, pr, pr.y, pr.y + pr.h, 0, 0, 0, 0, &o);
        _exit(0);
    }
    int st;
    waitpid(p, &st, 0);
    return WIFSIGNALED(st) || (WIFEXITED(st) && WEXITSTATUS(st) != 0);
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s <eink_waveform.wbf> [rounds] [seed]\n", argv[0]); return 2; }
    int rounds = argc > 2 ? atoi(argv[2]) : 12;
    rs = argc > 3 ? (unsigned)atoi(argv[3]) * 2654435761u | 1 : 12345;
    size_t n;
    uint8_t *wbf = slurp(argv[1], &n);
    if (epd_init(&E, wbf, n, 24)) { fprintf(stderr, "bad waveform\n"); return 2; }
    if (!E.pk) { fprintf(stderr, "epd-early-line: needs claim_state=packed (D, W, T)\n"); return 2; }
    epd_set_model(&E, 0, 1);
    epd_assume(&E, 30);
    memset(G, 0xFF, sizeof G);
    epd_set_content(&E, G, EPD_W);
    if (epd_lines_init(&L)) return 2;
    for (int i = 0; i < rounds; i++) round_();
    if (!n_armed) FAIL("no ARMED line with WANT in %d rounds (the case not reached)", rounds);
#ifdef EPD_HOST
    int a1 = aborts(1, 0), a2 = aborts(2, 0), a0 = aborts(0, 0), w1 = aborts(1, 1), w2 = aborts(2, 1), w0 = aborts(0, 1);
    if (!a1) FAIL("EPD_WIN_T: the early phase did not abort with a frame in flight");
    if (a2 || a0) FAIL("EPD_WIN_T: the early phase aborted (flight 2: %d, 0: %d)", a2, a0);
    if (!w1 || !w2) FAIL("EPD_WIN: epd_line_place did not abort (flight 1: %d, 2: %d)", w1, w2);
    if (w0) FAIL("EPD_WIN: epd_line_place aborted in the window");
#endif
    printf("epd-early-line: %s: %d rounds, %ld ARMED lines with WANT of %ld with WANT: the early phase == epd_line_place on them, nothing else touched; "
           "parts == one part; EPD_WIN_T / EPD_WIN\n", bad ? "FAILED" : "ok", rounds, n_armed, n_lines);
    return bad != 0;
}
