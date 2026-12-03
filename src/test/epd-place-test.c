/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-place-test — the target phase (epd_line_place) against its frozen form (ref/ln-place-ref.c,
 * epd_line_place_ref), byte for byte, over random maps: lines PARKED, ARMED and EVICTING with and
 * without WANT and ages, T bytes with every flag bit, W idle, FIN and busy, D, the plane with
 * black, white and greys. For parts 1..8 (run on threads side by side, as the pool does), with
 * and without mark and the checked mode: T, W, D, L, the band counters and every part's result
 * (rows, owed box and count, counters, notes) must be identical.
 *
 * epd-place-test <eink_waveform.wbf> [rounds] [seed] */
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "../epd-engine.h"
#include "../epd-stagger.h"
#include "ref/ln-place-ref.h"

#define MAXP 8
static epd_engine E;
static uint8_t G[EPD_NPX];
static epd_lines L;
#define NW ((size_t)EPD_PK_S * EPD_H)

static uint64_t rs;
static unsigned rnd(void) { rs = rs * 6364136223846793005ull + 1442695040888963407ull; return (unsigned)(rs >> 33); }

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

static struct { epd_rect pr; int n, wopen, mark, chk, ref; unsigned all; epd_ln_part p[MAXP]; } PJ;
static void *part(void *a)
{
    int i = (int)(intptr_t)a, y0, y1;
    epd_line_part_rows(PJ.pr, i, PJ.n, &y0, &y1);
    (PJ.ref ? epd_line_place_ref : epd_line_place)(&E, &L, G, EPD_W, PJ.pr, y0, y1, PJ.mark, PJ.wopen, PJ.all, PJ.chk, &PJ.p[i]);
    return NULL;
}
static void phase(epd_rect pr, int n, int mark, int chk, int ref, unsigned all)
{
    PJ.pr = pr; PJ.n = n; PJ.mark = mark; PJ.chk = chk; PJ.ref = ref; PJ.all = all;
    PJ.wopen = n > 1;
    if (PJ.wopen) epd_pk_w_rows(&E, pr.y, pr.y + pr.h);
    pthread_t th[MAXP];
    for (int i = 1; i < n; i++) pthread_create(&th[i], NULL, part, (void *)(intptr_t)i);
    part(NULL);
    for (int i = 1; i < n; i++) pthread_join(th[i], NULL);
    epd_ln_count_add(&L.c, &PJ.p[0].d);     /* (merged like lane_place: the parts' deltas into L's counters) */
    for (int i = 1; i < n; i++) epd_ln_count_add(&L.c, &PJ.p[i].d);
}

/* a random state */
static void randomize(int dense)
{
    uint16_t idle = EPD_PK_IDLE, fin = EPD_PK_FIN;
    for (int y = 0; y < EPD_H; y++) {
        size_t q = (size_t)y * EPD_PK_S, o = (size_t)y * EPD_W;
        for (int x = 0; x < EPD_W; x++) {
            unsigned r = rnd();
            uint8_t g;
            switch (r & 7) { case 0: case 1: g = 0xFF; break; case 2: case 3: g = 0; break; default: g = (uint8_t)(r >> 8); }
            G[o + x] = g;
            unsigned lv = (g & 0xF0) >> 3;
            /* T: mostly the plane's level or near it, sometimes anything, flag bits at random */
            unsigned tv = (r >> 16) % 8 < 4 ? lv : (rnd() & 0x1E);
            E.pk->T[q + x] = (uint8_t)(tv | ((rnd() % 16 == 0) ? EPD_PK_ARM : 0) | ((rnd() % 32 == 0) ? EPD_PK_TOG : 0) | ((rnd() % 64 == 0) ? EPD_PK_EVICT : 0));
            unsigned wr = rnd() % (dense ? 3 : 64);
            E.pk->W[q + x] = wr == 0 ? fin : wr == 1 ? (uint16_t)(rnd() % 0x3E0) : idle;
            E.pk->D[q + x] = rnd() & 31u;
        }
    }
    memset(&L.c, 0, sizeof L.c);
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            unsigned r = rnd(), st = r % 8 < 5 ? EPD_LN_ARMED : r % 8 < 7 ? EPD_LN_PARKED : EPD_LN_EVICTING;
            unsigned b = st | ((rnd() & 1) ? EPD_LN_WANT : 0) | ((rnd() & 31u) << 3);
            L.l[(size_t)y * EPD_LN_W + lx] = 0;
            epd_ln_put(&L.c, y, &L.l[(size_t)y * EPD_LN_W + lx], b);
        }
}

static uint8_t *sT, *sL;
static uint16_t *sW;
static uint32_t *sD;
static epd_ln_count sC;
static void save(uint8_t *T, uint16_t *W, uint32_t *D, uint8_t *l, epd_ln_count *c)
{
    memcpy(T, E.pk->T, NW); memcpy(W, E.pk->W, NW * 2); memcpy(D, E.pk->D, NW * 4); memcpy(l, L.l, EPD_LN_N); *c = L.c;
}
static void restore(void) { memcpy(E.pk->T, sT, NW); memcpy(E.pk->W, sW, NW * 2); memcpy(E.pk->D, sD, NW * 4); memcpy(L.l, sL, EPD_LN_N); L.c = sC; }

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s <wbf> [rounds] [seed]\n", argv[0]); return 2; }
    int rounds = argc > 2 ? atoi(argv[2]) : 24;
    rs = argc > 3 ? strtoull(argv[3], NULL, 0) : 12345;
    size_t n;
    uint8_t *wbf = slurp(argv[1], &n);
    if (epd_init(&E, wbf, n, 24) || !E.pk) { fprintf(stderr, "epd-place-test: no engine / packed state\n"); return 2; }
    epd_set_model(&E, 0, 1);
    if (epd_lines_init(&L)) return 2;
    sT = malloc(NW); sW = malloc(NW * 2); sD = malloc(NW * 4); sL = malloc(EPD_LN_N);
    uint8_t *aT = malloc(NW), *al = malloc(EPD_LN_N);
    uint16_t *aW = malloc(NW * 2);
    uint32_t *aD = malloc(NW * 4);
    epd_ln_count aC;
    epd_ln_part ap[MAXP];
    long fails = 0, cases = 0, owed = 0, tgt = 0;
    for (int r = 0; r < rounds; r++) {
        randomize(r & 1);
        save(sT, sW, sD, sL, &sC);
        for (int c = 0; c < 6; c++) {
            epd_rect pr;
            switch (c) {
            case 0: pr = (epd_rect){ 0, 0, EPD_W, EPD_H }; break;
            case 1: pr = (epd_rect){ 305, 100, 1283, 1300 }; break;       /* (a window; unaligned: the line map clips to whole lines) */
            default: pr = (epd_rect){ (int)(rnd() % EPD_W), (int)(rnd() % EPD_H), 1 + (int)(rnd() % EPD_W), 1 + (int)(rnd() % EPD_H) };
            }
            if (pr.x + pr.w > EPD_W) pr.w = EPD_W - pr.x;     /* (callers pass clipped rects) */
            if (pr.y + pr.h > EPD_H) pr.h = EPD_H - pr.y;
            for (int np = 1; np <= MAXP; np++) {
                int mark = (r + c + np) & 1, chk = (r + c + np) % 3 == 0;
                unsigned all = rnd();
                restore();
                phase(pr, np, mark, chk, 1, all);
                save(aT, aW, aD, al, &aC);
                memcpy(ap, PJ.p, sizeof ap);
                restore();
                phase(pr, np, mark, chk, 0, all);
                int bad = memcmp(aT, E.pk->T, NW) || memcmp(aW, E.pk->W, NW * 2) || memcmp(aD, E.pk->D, NW * 4) || memcmp(al, L.l, EPD_LN_N) ||
                          memcmp(&aC, &L.c, sizeof aC);
                for (int i = 0; i < np; i++) bad |= memcmp(&ap[i], &PJ.p[i], sizeof ap[i]) != 0;
                cases++;
                for (int i = 0; i < np; i++) { owed += (long)PJ.p[i].owed; tgt += PJ.p[i].targeted; }
                if (bad) {
                    fails++;
                    printf("epd-place-test: FAIL round %d rect %d parts %d mark %d chk %d: %s%s%s%s%s\n", r, c, np, mark, chk,
                           memcmp(aT, E.pk->T, NW) ? "T " : "", memcmp(aW, E.pk->W, NW * 2) ? "W " : "", memcmp(aD, E.pk->D, NW * 4) ? "D " : "",
                           memcmp(al, L.l, EPD_LN_N) ? "L " : "", memcmp(&aC, &L.c, sizeof aC) ? "counters " : "part-results");
                }
            }
        }
    }
    printf("epd-place-test: %ld cases, %ld pixels owed, %ld lines targeted, %ld failures\n", cases, owed, tgt, fails);
    if (fails) return 1;
    printf("epd-place-test: ok\n");
    return 0;
}
