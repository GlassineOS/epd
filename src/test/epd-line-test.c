/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-line-test — the line map L (epd-stagger.h epd_line_*) against the
 * stagger_ctl 4 CPU twin (epd-bp4.h bp4_lane_rows) standing in for the GPU:
 * the twin arms a lane from the engine's D, evicts into D and acks, exactly as
 * the GPU's pass does, so the CPU's side (place, the target write, evict,
 * takeover, release, lost) runs on the protocol it has in the daemon.
 *
 * epd-line-test <eink_waveform.wbf> [steps] [seed]
 *
 * Part 1, the staged model (black/white content): the lanes before the line
 * map staged a cut step's targets per pixel (S.tgt; S.ld the armed pixels;
 * the 16-px pad kept its own target) and copied them into T at the upload.
 * That model is kept here as the reference: from the same engine state, a
 * place of r (mark) must give the same T, D, W, the same armed set and the
 * same D rows to clean, over random arms and twin frames.
 *
 * Part 2, runs as step 3's run machine has them (the engine is not scheduled
 * while lines are armed; the run's end evicts everything, takes it over, hands
 * the WANT lines to the engine and drains it): random cut steps (content
 * written into the plane first, I1; greys too), direct-path marks placed at
 * the next upload, twin frames, GC16 submits over armed lines whose greys are
 * committed into the plane at once (they wait for the lines' rest), rest evicts
 * of a rect with motion beside them, rests per line (the ARMED lines of a
 * rect whose age reached a rest age evicted on their own words, taken over as
 * each one's words ack, with motion beside; every other line's L byte and T
 * bytes untouched), the edge rule against a recount, GPU losses. Checked at every step:
 * - I3: a CPU step never changes D of a line the GPU owns (ARMED, EVICTING);
 * - I4: a line armed now has no FIN word, its row is in the part's D rows to
 *   clean and in T's written rows (the caller cleans and notes those);
 * - I5: no ARMED line has a busy W pixel, and place leaves busy lines parked
 *   with WANT (a separate case: a place over a running update);
 * - I9: at every frame (a submit) each T target on ARMED and EVICTING lines is
 *   black, white, or the pixel's level at its line's arm, with a GC16's greys
 *   committed over armed lines; a line holding a grey of the plane arms like
 *   any other (its grey pixels' T = their own level; the run's end gives the
 *   greys back: drained = the plane);
 * - transitions: place PARKED -> ARMED only, evict ARMED -> EVICTING, takeover
 *   ARMED / EVICTING -> PARKED; the age kept by a takeover;
 * - WANT at a takeover = WANT before, or a pixel's T target != D's level;
 * - the band counters = a recount;
 * - ownership: every pixel whose plane level is neither its lane target (a
 *   GPU-owned line) nor its level (a PARKED line) has WANT on its line or a
 *   pending, running or owed update over it: an owed grey's pixel is in an
 *   owed box, nothing is lost;
 * - lost: the armed lines' levels = their T targets, stale; every line PARKED,
 *   WANT and the age kept; the WANT lines handed to the engine reach the
 *   plane.
 * - banded == serial: a place in parts (the target phase's, on threads side
 *   by side) gives the T, D, W, L and counters one part over the rect gives.
 * After every run's end, the engine drained: every pixel's level is the
 * plane's. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <pthread.h>
#include "../epd-engine.h"
#include "../epd-stagger.h"
#include "../epd-bp4.h"
#include "test-rand.h"

static epd_engine E;
static uint8_t G[EPD_NPX];
static epd_lines L;
static uint8_t ACK[(EPD_W / 8) * EPD_H];
static bp4_state C4;
static bp_masks M4;
static epd_stag_par P;
static uint32_t WD[EPD_WORDS];
static uint32_t F;
static epd_rect NOTE;
static long bad;
static uint8_t *L0;             /* L before a step */
static uint32_t *D0;            /* D before a step */
static long n_arm, n_tgt, n_wait, n_busy, n_take_want, n_owed, n_lost, n_lut, n_ev, n_runs, n_rest, n_greyarm, n_lostwant, n_rev, n_rtake, n_lrest, n_cut, n_cut0;
static uint8_t *T0;
static uint8_t ALV[EPD_NPX];    /* each pixel's level at its line's arm (I9: a grey of the plane's T target) */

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

static unsigned lev(uint8_t g) { return (unsigned)(g & 0xF0) >> 3; }
static size_t pq(int x, int y) { return (size_t)y * EPD_PK_S + (size_t)x; }
static unsigned lst(const uint8_t *l, int lx, int y) { return l[(size_t)y * EPD_LN_W + lx] & EPD_LN_STATE; }
static int gpu_owned(unsigned st) { return st == EPD_LN_ARMED || st == EPD_LN_EVICTING; }
static void rect_add(epd_rect *d, epd_rect r)
{
    if (r.w <= 0 || r.h <= 0) return;
    if (d->w <= 0) { *d = r; return; }
    int x0 = d->x < r.x ? d->x : r.x, y0 = d->y < r.y ? d->y : r.y;
    int x1 = d->x + d->w > r.x + r.w ? d->x + d->w : r.x + r.w, y1 = d->y + d->h > r.y + r.h ? d->y + d->h : r.y + r.h;
    *d = (epd_rect){ x0, y0, x1 - x0, y1 - y0 };
}
static int in_rect(epd_rect r, int x, int y) { return x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h; }
static epd_rect rnd_rect(int wmax, int hmax)
{
    int w = 1 + rand() % wmax, h = 1 + rand() % hmax;
    int x = rand() % (EPD_W - w + 1), y = rand() % (EPD_H - h + 1);
    return (epd_rect){ x, y, w, h };
}

/* ---- the checks ---- */
static int covered(int x, int y);
static void snap(void)
{
    memcpy(L0, L.l, EPD_LN_N);
    memcpy(D0, E.pk->D, (size_t)EPD_PK_S * EPD_H * 4);
}
enum { OP_PLACE, OP_EVICT, OP_TAKE, OP_ENGINE, OP_NONE };
/* I3 and the transitions of one CPU step (op) since snap() */
static void step_check(const char *what, int op)
{
    long d3 = 0, tr = 0;
    int ex = -1, ey = -1;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            unsigned a = lst(L0, lx, y), b = lst(L.l, lx, y);
            if (gpu_owned(a) && memcmp(D0 + pq(lx * 16, y), E.pk->D + pq(lx * 16, y), 64)) {
                d3++;
                if (ex < 0) {
                    ex = lx * 16; ey = y;
                    if (getenv("LT_DEBUG")) for (int i = 0; i < 16; i++) if (D0[pq(ex + i, y)] != E.pk->D[pq(ex + i, y)])
                        printf("  %d,%d: D %08x -> %08x W %03x T %02x covered %d\n", ex + i, y, D0[pq(ex + i, y)], E.pk->D[pq(ex + i, y)], E.pk->W[pq(ex + i, y)], E.pk->T[pq(ex + i, y)], covered(ex + i, y));
                }
            }
            int ok = a == b;
            if (!ok) switch (op) {
                case OP_PLACE: ok = a == EPD_LN_PARKED && b == EPD_LN_ARMED; break;
                case OP_EVICT: ok = a == EPD_LN_ARMED && b == EPD_LN_EVICTING; break;
                case OP_TAKE: ok = gpu_owned(a) && b == EPD_LN_PARKED; break;
                default: ok = 0;
            }
            if (!ok && tr++ < 3) FAIL("%s: line %d,%d went %u -> %u", what, lx * 16, y, a, b);
        }
    if (d3) FAIL("%s: I3: D of %ld GPU-owned lines written by the CPU (first %d,%d)", what, d3, ex, ey);
}
/* the counters = a recount */
static void count_check(const char *what)
{
    epd_ln_count c;
    memset(&c, 0, sizeof c);
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            unsigned b = L.l[(size_t)y * EPD_LN_W + lx];
            c.armed[y / 64] += (b & 3) == EPD_LN_ARMED;
            c.evicting[y / 64] += (b & 3) == EPD_LN_EVICTING;
            c.want[y / 64] += !!(b & EPD_LN_WANT);
        }
    if (memcmp(&c, &L.c, sizeof c)) FAIL("%s: the band counters differ from a recount", what);
}
static int covered(int x, int y)
{
    for (int i = 0; i < E.nowed; i++) if (in_rect(E.owed[i], x, y)) return 1;
    for (int i = 0; i < E.npend; i++) if (in_rect(E.pend[i].r, x, y)) return 1;
    for (int k = 0; k < EPD_MAX_UPD; k++) if (E.run[k].nframes && in_rect(E.run[k].r, x, y)) return 1;
    return 0;
}
/* ownership: a pixel whose plane level is not its lane target (a GPU-owned
 * line) or not its level (the CPU's) has WANT on its line or an update over it */
static void own_check(const char *what)
{
    long n = 0;
    int ex = -1, ey = -1;
    const epd_pk *k = E.pk;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            unsigned b = L.l[(size_t)y * EPD_LN_W + lx];
            if (b & EPD_LN_WANT) continue;
            int go = gpu_owned(b & 3);
            for (int i = 0; i < 16; i++) {
                int x = lx * 16 + i;
                size_t q = pq(x, y);
                unsigned gl = lev(G[(size_t)y * EPD_W + x]);
                unsigned have = go ? k->T[q] & 31u : (unsigned)epd_pk_lev(k->D[q], k->W[q], k->T[q]);
                if (have == gl || covered(x, y)) continue;
                if (!n++) { ex = x; ey = y; }
            }
        }
    if (n) FAIL("%s: %ld pixels' content owned by nobody (first %d,%d: plane %u, line %u)", what, n, ex, ey,
                lev(G[(size_t)ey * EPD_W + ex]), L.l[(size_t)ey * EPD_LN_W + ex / 16]);
}

/* a frame: the submit's checks (I9, I5), T's noted rows packed, the twin's pass */
static void frame(void)
{
    const epd_pk *k = E.pk;
    long n9 = 0, n5 = 0;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            unsigned st = lst(L.l, lx, y);
            if (!gpu_owned(st)) continue;
            for (int i = 0; i < 16; i++) {
                size_t q = pq(lx * 16 + i, y);
                unsigned t = k->T[q] & 31u;
                n9 += t != 0 && t != 30 && t != ALV[(size_t)y * EPD_W + lx * 16 + i];
                n5 += st == EPD_LN_ARMED && k->W[q] != EPD_PK_IDLE;
            }
        }
    if (n9) FAIL("frame %u: I9: %ld grey targets on GPU-owned lines (not the pixel's level at its arm)", F, n9);
    if (n5) FAIL("frame %u: I5: %ld busy or FIN W words on ARMED lines", F, n5);
    if (NOTE.w > 0) bp4_lane_pack(&C4, k->T, NOTE);
    NOTE = (epd_rect){ 0, 0, 0, 0 };
    bp4_lane_rows(&C4, &M4, &P, bp4_vm(&P), F, E.tpl, WD, 0, EPD_H, E.pk->D, E.pk->D, ACK);
    F++;
}

/* ---- the CPU's side as the stream does it ---- */
/* the target phase's parts (epd-drm.c lane_place): np parts of pr's rows
 * (epd_line_part_rows), on np threads side by side (threads) or one after
 * the other; W's rows opened once first when the parts run side by side and a
 * line may be armed (a part then never opens W itself) */
#define NPART 4
static struct { epd_rect pr; int mark, np, wopen; epd_ln_part *o; } PJ;
static void part_run(int i)
{
    int y0, y1;
    epd_line_part_rows(PJ.pr, i, PJ.np, &y0, &y1);
    epd_line_place(&E, &L, G, EPD_W, PJ.pr, y0, y1, PJ.mark, PJ.wopen, 0, 1, &PJ.o[i]);
}
static void *part_thread(void *a) { part_run((int)(intptr_t)a); return NULL; }
static long lines_any(epd_rect r, unsigned st, int want) { long n[4]; epd_line_counts(&L, r, want, n); return n[st]; }
static void run_parts(epd_rect pr, int mark, int np, int threads, epd_ln_part *o)
{
    PJ.pr = pr; PJ.mark = mark; PJ.np = np; PJ.o = o;
    PJ.wopen = np > 1 && lines_any(pr, EPD_LN_PARKED, !mark);
    if (PJ.wopen) epd_pk_w_rows(&E, pr.y, pr.y + pr.h);
    pthread_t t[NPART];
    int nt = 0;
    for (int i = threads ? 1 : 0; i < np; i++)
        if (!threads || pthread_create(&t[nt], NULL, part_thread, (void *)(intptr_t)i)) part_run(i);
        else nt++;
    if (threads) part_run(0);
    for (int i = 0; i < nt; i++) pthread_join(t[i], NULL);
}
/* banded == serial (design step 4): from the same state, the phase's np
 * parts on np threads and one part over all of pr give the same T, D, W
 * (the whole panel), the same L and counters, and the same numbers of lines
 * armed, targeted, left wanting, busy, and of pixels owed (the owed boxes are
 * per part by design: each part's own tight box); the state left as the
 * serial run left it, then the caller places again (banded) */
static long n_band;
static void band_check(epd_rect pr, int mark, int np, const char *what)
{
    const size_t nw = (size_t)EPD_PK_S * EPD_H;
    static uint8_t T0[(size_t)EPD_PK_S * EPD_H], T1[(size_t)EPD_PK_S * EPD_H], L0b[EPD_LN_N], L1[EPD_LN_N];
    static uint16_t W0[(size_t)EPD_PK_S * EPD_H], W1[(size_t)EPD_PK_S * EPD_H];
    static uint32_t Db0[(size_t)EPD_PK_S * EPD_H], D1[(size_t)EPD_PK_S * EPD_H];
    epd_ln_count c0 = L.c, c1;
    memcpy(T0, E.pk->T, nw); memcpy(W0, E.pk->W, nw * 2); memcpy(Db0, E.pk->D, nw * 4); memcpy(L0b, L.l, EPD_LN_N);
    epd_ln_part o[NPART];
    long s[2][5] = { { 0 } };
    run_parts(pr, mark, 1, 0, o);
    epd_ln_count_add(&L.c, &o[0].d);
    if (o[0].wrote_w) epd_pk_w_sync(&E);
    s[0][0] = o[0].armed; s[0][1] = o[0].targeted; s[0][2] = o[0].waiting; s[0][3] = o[0].busy; s[0][4] = (long)o[0].owed;
    c1 = L.c;
    memcpy(T1, E.pk->T, nw); memcpy(W1, E.pk->W, nw * 2); memcpy(D1, E.pk->D, nw * 4); memcpy(L1, L.l, EPD_LN_N);
    memcpy(E.pk->T, T0, nw); memcpy(E.pk->W, W0, nw * 2); memcpy(E.pk->D, Db0, nw * 4); memcpy(L.l, L0b, EPD_LN_N);
    L.c = c0;
    run_parts(pr, mark, np, 1, o);
    int wr = 0;
    for (int i = 0; i < np; i++) {
        epd_ln_count_add(&L.c, &o[i].d);
        wr |= o[i].wrote_w;
        s[1][0] += o[i].armed; s[1][1] += o[i].targeted; s[1][2] += o[i].waiting; s[1][3] += o[i].busy; s[1][4] += (long)o[i].owed;
    }
    if (wr) epd_pk_w_sync(&E);
    if (memcmp(T1, E.pk->T, nw) || memcmp(W1, E.pk->W, nw * 2) || memcmp(D1, E.pk->D, nw * 4) || memcmp(L1, L.l, EPD_LN_N) ||
        memcmp(&c1, &L.c, sizeof c1) || memcmp(s[0], s[1], sizeof s[0]))
        FAIL("%s: the phase in %d parts on %d threads != one part (T %d, W %d, D %d, L %d, counters %d, lines/owed %d)", what, np, np,
             !!memcmp(T1, E.pk->T, nw), !!memcmp(W1, E.pk->W, nw * 2), !!memcmp(D1, E.pk->D, nw * 4), !!memcmp(L1, L.l, EPD_LN_N),
             !!memcmp(&c1, &L.c, sizeof c1), !!memcmp(s[0], s[1], sizeof s[0]));
    memcpy(E.pk->T, T0, nw); memcpy(E.pk->W, W0, nw * 2); memcpy(E.pk->D, Db0, nw * 4); memcpy(L.l, L0b, EPD_LN_N);
    L.c = c0;
    n_band++;
}
/* place pr (mark: every line of it) split in np row parts (the pool's), the
 * counters merged after; owed boxes to the engine, T's rows noted */
static void place(epd_rect r, int mark, int np, const char *what)
{
    epd_rect pr = epd_stag_lane_pad(r);
    if (pr.w <= 0) return;
    snap();
    static uint8_t pl[EPD_NPX];
    for (int y = pr.y; y < pr.y + pr.h; y++)
        for (int x = pr.x; x < pr.x + pr.w; x++) {
            size_t q = pq(x, y);
            pl[(size_t)y * EPD_W + x] = (uint8_t)epd_pk_lev(E.pk->D[q], E.pk->W[q], E.pk->T[q]);
        }
    int wr = 0;
    epd_ln_part o[NPART];
    if (np > 1) band_check(pr, mark, np, what);
    run_parts(pr, mark, np, np > 1, o);
    for (int i = 0; i < np; i++) {
        epd_ln_count_add(&L.c, &o[i].d);
        wr |= o[i].wrote_w;
        if (o[i].owed) { epd_owe(&E, (epd_rect){ o[i].ob[0], o[i].ob[1], o[i].ob[2] - o[i].ob[0], o[i].ob[3] - o[i].ob[1] }); n_owed += (long)o[i].owed; }
        if (o[i].ty1 > o[i].ty0) rect_add(&NOTE, (epd_rect){ pr.x, o[i].ty0, pr.w, o[i].ty1 - o[i].ty0 });
        if (o[i].finarmed) FAIL("%s: %llu FIN words on ARMED lines", what, (unsigned long long)o[i].finarmed);
        n_arm += o[i].armed; n_tgt += o[i].targeted; n_wait += o[i].waiting; n_busy += o[i].busy;
    }
    if (wr) epd_pk_w_sync(&E);
    /* I4 for the lines armed now */
    for (int y = pr.y; y < pr.y + pr.h; y++) {
        const epd_ln_part *q = &o[0];
        for (int i = 0; i < np; i++) { int a, b; epd_line_part_rows(pr, i, np, &a, &b); if (y >= a && y < b) q = &o[i]; }
        for (int lx = pr.x / 16; lx < (pr.x + pr.w) / 16; lx++) {
            unsigned a = lst(L0, lx, y), b = lst(L.l, lx, y);
            if (a == b || b != EPD_LN_ARMED) continue;
            int fin = 0, grey = 0;
            for (int i = 0; i < 16; i++) {
                size_t px = (size_t)y * EPD_W + lx * 16 + i;
                unsigned gl = lev(G[px]), want = gl == 0 || gl == 30 ? gl : pl[px];
                fin |= E.pk->W[pq(lx * 16 + i, y)] == EPD_PK_FIN;
                grey |= gl != 0 && gl != 30;
                ALV[px] = pl[px];
                if (E.pk->T[pq(lx * 16 + i, y)] != (uint8_t)(want | (L.keep && gl != 0 && gl != 30 ? 0 : EPD_PK_ARM)))
                    FAIL("%s: line %d,%d armed with T %02x, not the plane's black/white level or the pixel's own | ARM (keep: a grey one without ARM)", what, lx * 16, y, E.pk->T[pq(lx * 16 + i, y)]);
            }
            n_greyarm += grey;
            if (fin) FAIL("%s: I4: line %d,%d armed with a FIN word", what, lx * 16, y);
            if (y < q->dy0 || y >= q->dy1) FAIL("%s: I4: line %d,%d armed, its row not in the D clean", what, lx * 16, y);
            if (y < q->ty0 || y >= q->ty1) FAIL("%s: line %d,%d armed, its row not in T's written rows", what, lx * 16, y);
        }
    }
    /* a grey never keeps a line from arming (place rules 1-3): a line placed
     * now and left PARKED shows every black/white pixel of the plane, or is
     * busy in W, or holds an evict request */
    long nblk = 0;
    for (int y = pr.y; y < pr.y + pr.h; y++)
        for (int lx = pr.x / 16; lx < (pr.x + pr.w) / 16; lx++) {
            unsigned a = L0[(size_t)y * EPD_LN_W + lx];
            if (lst(L.l, lx, y) != EPD_LN_PARKED || (a & 3) || (!mark && !(a & EPD_LN_WANT))) continue;
            int why = 0, diff = 0;
            for (int i = 0; i < 16; i++) {
                size_t q = pq(lx * 16 + i, y);
                unsigned gl = lev(G[(size_t)y * EPD_W + lx * 16 + i]);
                why |= (E.pk->W[q] != EPD_PK_IDLE && E.pk->W[q] != EPD_PK_FIN) || (E.pk->T[q] & EPD_PK_EVICT);
                diff |= (gl == 0 || gl == 30) && gl != (unsigned)epd_pk_lev(E.pk->D[q], E.pk->W[q], E.pk->T[q]);
            }
            nblk += diff && !why;
        }
    if (nblk) FAIL("%s: %ld lines left parked with black/white pixels to show and nothing in the way (a grey must not block an arm)", what, nblk);
    step_check(what, OP_PLACE);
}
/* a lane-class update: new content into the plane over r (I1), then placed */
static void lane_update(epd_rect r, int greys, const char *what)
{
    int ph = rand() & 7, sz = 2 + rand() % 9;
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            int c = ((x / sz) + (y / sz) * 3 + ph) % 5;
            G[(size_t)y * EPD_W + x] = greys && c == 4 ? (uint8_t)(0x40 + (rand() % 8) * 0x10) : c & 1 ? 0xFF : 0x00;
        }
    place(r, 1, 1 + rand() % 4, what);
}
static void evict(epd_rect r)
{
    snap();
    epd_line_evict(&E, &L, r, 0, EPD_LN_N, ACK, &L.c);
    rect_add(&NOTE, epd_stag_lane_pad(r));
    step_check("evict", OP_EVICT);
    n_ev++;
}
static long unacked(epd_rect pr)        /* (the words of pr's EVICTING lines not acked yet) */
{
    long n = 0;
    for (int y = pr.y; y < pr.y + pr.h; y++)
        for (int lx = pr.x / 16; lx < (pr.x + pr.w) / 16; lx++)
            if (lst(L.l, lx, y) == EPD_LN_EVICTING) n += epd_stag_lane_unacked(&E, ACK, (epd_rect){ lx * 16, y, 16, 1 });
    return n;
}
/* frames until every word of pr acked (at most STG_ACK_MAX, as the stream) */
static void wait_acks(epd_rect pr, int motion, const char *what)
{
    int f = 0;
    for (; f < 64 && unacked(pr); f++) {
        frame();
        if (motion && rand() % 3 == 0) {        /* (motion: lane-class updates keep marking the evicted lines) */
            epd_rect u = rnd_rect(300, 200);
            if (rand() & 1) u = (epd_rect){ pr.x + rand() % (pr.w > 0 ? pr.w : 1), pr.y + rand() % (pr.h > 0 ? pr.h : 1), 1 + rand() % 200, 1 + rand() % 100 };
            u.w = u.x + u.w > EPD_W ? EPD_W - u.x : u.w;
            u.h = u.y + u.h > EPD_H ? EPD_H - u.y : u.h;
            lane_update(u, 0, "update while evicting");
        }
    }
    if (unacked(pr)) FAIL("%s: %ld words of %d,%d %dx%d not acked after %d frames", what, unacked(pr), pr.x, pr.y, pr.w, pr.h, f);
}
static void takeover(epd_rect r, const char *what)
{
    epd_rect pr = epd_stag_lane_pad(r);
    /* the WANT each line must take: WANT before, or a target not reached */
    static uint8_t want[EPD_LN_N];
    for (int y = pr.y; y < pr.y + pr.h; y++)
        for (int lx = pr.x / 16; lx < (pr.x + pr.w) / 16; lx++) {
            unsigned b = L.l[(size_t)y * EPD_LN_W + lx], un = 0;
            if ((b & 3) == EPD_LN_EVICTING)
                for (int i = 0; i < 16; i++) un |= (E.pk->T[pq(lx * 16 + i, y)] & 31u) != (E.pk->D[pq(lx * 16 + i, y)] & 31u);
            want[(size_t)y * EPD_LN_W + lx] = (b & EPD_LN_WANT) || un;
        }
    snap();
    long left, nw;
    epd_line_take(&E, &L, pr, NULL, &L.c, &left, &nw);
    n_take_want += nw;
    rect_add(&NOTE, pr);
    step_check(what, OP_TAKE);
    long nx = 0;
    for (int y = pr.y; y < pr.y + pr.h; y++)
        for (int lx = pr.x / 16; lx < (pr.x + pr.w) / 16; lx++) {
            nx += !!(L.l[(size_t)y * EPD_LN_W + lx] & EPD_LN_WANT) != want[(size_t)y * EPD_LN_W + lx];
            nx += EPD_LN_AGE(L.l[(size_t)y * EPD_LN_W + lx]) != EPD_LN_AGE(L0[(size_t)y * EPD_LN_W + lx]);
            if ((L0[(size_t)y * EPD_LN_W + lx] & 3) == EPD_LN_EVICTING)
                for (int i = 0; i < 16; i++) if (E.pk->T[pq(lx * 16 + i, y)] & ~31u) nx++;
        }
    if (nx) FAIL("%s: %ld lines' WANT (or T's request bits) not as the takeover rule says", what, nx);
}
/* the engine until idle, the twin's frames beside it; nothing GPU-owned
 * under what it claims (step 3: the engine runs only between runs, or here
 * beside lanes it does not touch) */
static void engine_run(void)
{
    for (int n = 0; n < 4000 && !epd_idle(&E); n++) {
        for (int i = 0; i < E.npend + E.nowed; i++) {
            epd_rect u = epd_stag_lane_pad(i < E.npend ? E.pend[i].r : E.owed[i - E.npend]);
            rect_add(&NOTE, u);                 /* (a claim writes T: the GPU's copy) */
            if (lines_any(u, EPD_LN_ARMED, 0) || lines_any(u, EPD_LN_EVICTING, 0)) FAIL("the engine's rect %d,%d %dx%d over GPU-owned lines", u.x, u.y, u.w, u.h);
        }
        snap();
        epd_schedule(&E);
        epd_advance(&E, NULL, NULL);
        step_check("the engine's frame", OP_ENGINE);
        frame();
    }
    if (!epd_idle(&E)) FAIL("the engine not idle after 4000 frames");
}
/* the WANT lines to the engine at the run's last cut mode, as lane_want_flush:
 * a box per band, WANT cleared once the engine took it */
static void want_hand(const char *what)
{
    epd_rect b[EPD_LN_NB];
    int n = epd_line_want_boxes(&L, b);
    for (int i = 0; i < n; i++) {
        if (!epd_submit(&E, b[i], EPD_MODE_A2LEN(EPD_A2, 3), 0)) { FAIL("%s: the queue refused a WANT box", what); continue; }
        epd_line_want_clear(&L, b[i]);
    }
    for (int i = 0; i < n; i++) if (lines_any(b[i], EPD_LN_PARKED, 1)) FAIL("%s: WANT left in a box the engine took", what);
}
/* a run's end as stag_advance / stag_exit: the evict over the whole panel (the
 * run's ldbox padded), its acks (no arms: a drain takes none), the takeover,
 * the WANT lines to the engine at the run's last cut mode, the engine drained;
 * then every level is the plane's */
static void run_end(const char *what)
{
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    evict(all);
    wait_acks(all, 0, what);
    takeover(all, what);
    want_hand(what);
    count_check(what);
    own_check(what);
    engine_run();
    long nd = 0;
    int ex = -1;
    for (size_t i = 0; i < EPD_NPX; i++)
        if ((unsigned)epd_px_level(&E, i) != lev(G[i])) { if (ex < 0) ex = (int)i; nd++; }
    if (nd) FAIL("%s: drained, %ld pixels not the plane's (first %d,%d: level %d, plane %u)", what, nd, ex % EPD_W, ex / EPD_W,
                 epd_px_level(&E, (size_t)ex), lev(G[ex]));
    for (size_t i = 0; i < EPD_LN_N; i++) if (L.l[i] & 7) { FAIL("%s: a line not PARKED or with WANT after the run's end", what); break; }
    n_runs++;
}
/* I5: a place over a running update (no lane anywhere else): its busy lines
 * stay PARKED with WANT, the others arm, and the update's frames never write
 * D of an armed line; then the run's end */
static void busy_case(void)
{
    epd_rect q = rnd_rect(400, 300);
    for (int y = q.y; y < q.y + q.h; y++)
        for (int x = q.x; x < q.x + q.w; x++) G[(size_t)y * EPD_W + x] = (uint8_t)(((x / 7 + y / 5) & 1) * 0xFF);
    epd_submit(&E, q, EPD_GC16, 0);
    rect_add(&NOTE, epd_stag_lane_pad(q));
    epd_schedule(&E);
    epd_advance(&E, NULL, NULL);
    frame();
    epd_rect u = { q.x + q.w / 2, q.y, q.w, q.h + 40 };
    u.w = u.x + u.w > EPD_W ? EPD_W - u.x : u.w;
    u.h = u.y + u.h > EPD_H ? EPD_H - u.y : u.h;
    for (int y = u.y; y < u.y + u.h; y++)
        for (int x = u.x; x < u.x + u.w; x++) G[(size_t)y * EPD_W + x] = (uint8_t)(((x / 3 + y / 9) & 1) * 0xFF);
    place(u, 1, 2, "place over a running update");
    for (int n = 0; n < 4000 && E.nrun; n++) {     /* (only the running one: nothing new claims) */
        snap();
        epd_advance(&E, NULL, NULL);
        step_check("the running update's frame", OP_ENGINE);
        frame();
    }
    place((epd_rect){ 0, 0, EPD_W, EPD_H }, 0, 1, "the busy lines placed after the update");
    run_end("the busy case's run end");
}
/* a GC16 over armed lines while the run goes on: its greys committed into
 * the plane at once (the pending update reads them at its claim, after the
 * run's end), then a cut step over them: the target write must not take them
 * (I9), place must not arm toward them */
static void lut_update(epd_rect q)
{
    for (int y = q.y; y < q.y + q.h; y++)
        for (int x = q.x; x < q.x + q.w; x++) G[(size_t)y * EPD_W + x] = (uint8_t)(((x / 7 + y / 5) % 16) * 0x11);
    epd_submit(&E, q, EPD_GC16, 0);
    epd_rect u = { q.x - 20 > 0 ? q.x - 20 : 0, q.y, q.w, q.h };
    place(u, 1, 2, "a cut step over a GC16's greys");
    n_lut++;
}
/* rest per line inside a moving box: the map aged, motion on
 * some lines (their age 0), then the ARMED lines of pr whose age reached a
 * rest age evicted on their own words only, acked over frames with motion
 * beside, taken over one by one as their words ack; every other line, its L
 * byte and its T bytes, untouched by the rest's passes */
static void rest_lines(const char *what)
{
    epd_pk *k = E.pk;
    epd_rect pr = epd_stag_lane_pad(rnd_rect(900, 500));
    unsigned age = 1 + (unsigned)(rand() % 4);
    for (unsigned i = 0; i < age; i++) epd_lines_tick(&L);
    for (int m = rand() % 3; m > 0; m--) {          /* (motion inside and beside it: those lines stay young) */
        epd_rect u = { pr.x + rand() % pr.w, pr.y + rand() % pr.h, 16 + rand() % 200, 1 + rand() % 120 };
        u.w = u.x + u.w > EPD_W ? EPD_W - u.x : u.w;
        u.h = u.y + u.h > EPD_H ? EPD_H - u.y : u.h;
        lane_update(u, 0, "motion in a rest's box");
    }
    static uint8_t sel[EPD_LN_N];
    long ne = 0;
    int x0 = EPD_LN_W, x1 = 0, y0 = EPD_H, y1 = 0;
    for (int y = pr.y; y < pr.y + pr.h; y++)
        for (int lx = pr.x / 16; lx < (pr.x + pr.w) / 16; lx++) {
            unsigned b = L.l[(size_t)y * EPD_LN_W + lx];
            int e = (b & 3) == EPD_LN_ARMED && EPD_LN_AGE(b) >= age;
            sel[(size_t)y * EPD_LN_W + lx] = (uint8_t)e;
            if (!e) continue;
            ne++;
            if (lx < x0) x0 = lx;
            if (lx + 1 > x1) x1 = lx + 1;
            if (y < y0) y0 = y;
            if (y + 1 > y1) y1 = y + 1;
        }
    epd_rect box;
    long nf = epd_line_find(&L, pr, age, &box);
    epd_rect eb = ne ? (epd_rect){ x0 * 16, y0, (x1 - x0) * 16, y1 - y0 } : (epd_rect){ 0, 0, 0, 0 };
    if (nf != ne || memcmp(&box, &eb, sizeof box)) FAIL("%s: rest find: %ld lines in %d,%d %dx%d (a recount: %ld in %d,%d %dx%d)", what, nf,
                                                        box.x, box.y, box.w, box.h, ne, eb.x, eb.y, eb.w, eb.h);
    if (!ne) return;
    for (int y = 0; y < EPD_H; y++)                 /* (the lines outside pr: never selected) */
        for (int lx = 0; lx < EPD_LN_W; lx++)
            if (y < pr.y || y >= pr.y + pr.h || lx < pr.x / 16 || lx >= (pr.x + pr.w) / 16) sel[(size_t)y * EPD_LN_W + lx] = 0;
    memcpy(T0, k->T, (size_t)EPD_PK_S * EPD_H);
    snap();
    long nv = epd_line_evict(&E, &L, box, age, EPD_LN_N, ACK, &L.c);
    rect_add(&NOTE, box);
    step_check("rest evict", OP_EVICT);
    long nx = 0;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            size_t li = (size_t)y * EPD_LN_W + lx;
            if (!sel[li]) {
                nx += L.l[li] != L0[li] || memcmp(T0 + pq(lx * 16, y), k->T + pq(lx * 16, y), 16);
                continue;
            }
            nx += L.l[li] != (uint8_t)((L0[li] & ~3u) | EPD_LN_EVICTING);
            for (int i = 0; i < 16; i++) {
                int w = lx * 2 + i / 8;
                uint8_t rq = (uint8_t)(EPD_PK_EVICT | ((ACK[(size_t)y * (EPD_W / 8) + w] >> 1) & 1 ? 0 : EPD_PK_TOG));
                nx += k->T[pq(lx * 16 + i, y)] != (uint8_t)((T0[pq(lx * 16 + i, y)] & 31) | rq);
            }
        }
    if (nv != ne || nx) FAIL("%s: rest evict: %ld lines (%ld), %ld lines or T bytes not as the rule says", what, nv, ne, nx);
    n_rev += nv;
    long left = 1;
    for (int f = 0; f < 64 && left; f++) {
        frame();
        if (rand() % 3 == 0) {                      /* (motion beside: lane-class updates, the rest's lines among them get WANT) */
            epd_rect u = rnd_rect(400, 250);
            lane_update(u, 0, "motion beside a rest");
        }
        static uint8_t want[EPD_LN_N], ack2[EPD_LN_N];
        for (int y = box.y; y < box.y + box.h; y++)
            for (int lx = box.x / 16; lx < (box.x + box.w) / 16; lx++) {
                size_t li = (size_t)y * EPD_LN_W + lx;
                unsigned b = L.l[li], un = 0;
                const uint8_t *a = ACK + (size_t)y * (EPD_W / 8) + 2 * lx;
                ack2[li] = (b & 3) == EPD_LN_EVICTING && a[0] == (uint8_t)(1 | (k->T[pq(lx * 16, y)] & EPD_PK_TOG ? 2 : 0)) &&
                           a[1] == (uint8_t)(1 | (k->T[pq(lx * 16 + 8, y)] & EPD_PK_TOG ? 2 : 0));
                for (int i = 0; i < 16; i++) un |= (k->T[pq(lx * 16 + i, y)] & 31u) != (k->D[pq(lx * 16 + i, y)] & 31u);
                want[li] = (b & EPD_LN_WANT) || un;
            }
        memcpy(T0, k->T, (size_t)EPD_PK_S * EPD_H);
        snap();
        long nw;
        long nt = epd_line_take(&E, &L, box, ACK, &L.c, &left, &nw);
        rect_add(&NOTE, box);
        step_check("rest takeover", OP_TAKE);
        long nb = 0, na = 0;
        for (int y = 0; y < EPD_H; y++)
            for (int lx = 0; lx < EPD_LN_W; lx++) {
                size_t li = (size_t)y * EPD_LN_W + lx;
                int in = y >= box.y && y < box.y + box.h && lx >= box.x / 16 && lx < (box.x + box.w) / 16 && ack2[li];
                if (!in) {
                    nb += L.l[li] != L0[li] || memcmp(T0 + pq(lx * 16, y), k->T + pq(lx * 16, y), 16);
                    continue;
                }
                na++;
                nb += L.l[li] != (uint8_t)((L0[li] & ~(3u | EPD_LN_WANT)) | (want[li] ? EPD_LN_WANT : 0) | EPD_LN_PARKED);
                for (int i = 0; i < 16; i++) nb += k->T[pq(lx * 16 + i, y)] != (k->D[pq(lx * 16 + i, y)] & 31u);
            }
        if (nt != na || nb) FAIL("%s: rest takeover: %ld lines (%ld acked), %ld lines or T bytes not as the rule says", what, nt, na, nb);
        n_rtake += nt;
        n_take_want += nw;
    }
    if (left) FAIL("%s: %ld rested lines not acked after 64 frames", what, left);
    place(box, 0, 1 + rand() % 3, "the rested lines that took WANT placed again");
    n_lrest++;
}

/* the edge rule against a recount: the core's bits, else the largest rect
 * (rows first) of lines without a bad bit, at most EPD_LN_CUT cut a side */
static unsigned line_bad(int lx, int y, unsigned age) { unsigned b = L.l[(size_t)y * EPD_LN_W + lx]; return (b & 7u) | (EPD_LN_AGE(b) < age ? EPD_LN_YOUNG : 0); }
static void cut_check(const char *what)
{
    epd_rect r = rnd_rect(rand() % 3 ? 400 : 90, rand() % 3 ? 300 : 70), c;
    unsigned age = (unsigned)(rand() % 4), bad_ = rand() & 1 ? 3 : 15, g = epd_line_cut(&L, r, age, bad_, &c);
    int l0 = r.x / 16, l1 = (r.x + r.w + 15) / 16, k = l1 - l0 > 4 ? 2 : (l1 - l0 - 1) / 2, m = r.h > 64 ? 32 : (r.h - 1) / 2, in = 0;
    unsigned w = 0;
    for (int y = r.y + m; y < r.y + r.h - m; y++) for (int lx = l0 + k; lx < l1 - k; lx++) w |= line_bad(lx, y, age) & bad_;
    if (w) { if (!g || (g & ~w)) FAIL("%s: cut: bits %x, the core's %x", what, g, w); n_cut0++; return; }
    if (g) FAIL("%s: cut: bits %x from a quiet core", what, g);
    for (int y = c.y; y < c.y + c.h; y++) for (int lx = c.x / 16; lx * 16 < c.x + c.w; lx++) in |= (int)(line_bad(lx, y, age) & bad_);
    if (in || c.x < r.x || c.y < r.y || c.x + c.w > r.x + r.w || c.y + c.h > r.y + r.h || c.x / 16 > l0 + k || (c.x + c.w + 15) / 16 < l1 - k ||
        c.y > r.y + m || c.y + c.h < r.y + r.h - m || (c.x != r.x && c.x % 16) || (c.x + c.w != r.x + r.w && (c.x + c.w) % 16))
        FAIL("%s: cut: %d,%d %dx%d of %d,%d %dx%d (bits in it %x)", what, c.x, c.y, c.w, c.h, r.x, r.y, r.w, r.h, (unsigned)in);
    /* (each side that was cut: the next line or row out has a bad bit) */
    int o[4] = { c.y == r.y, c.y + c.h == r.y + r.h, c.x == r.x, c.x + c.w == r.x + r.w };
    for (int lx = l0 + k; lx < l1 - k; lx++) { if (!o[0]) o[0] = !!(line_bad(lx, c.y - 1, age) & bad_); if (!o[1]) o[1] = !!(line_bad(lx, c.y + c.h, age) & bad_); }
    for (int y = c.y; y < c.y + c.h; y++) { if (!o[2]) o[2] = !!(line_bad(c.x / 16 - 1, y, age) & bad_); if (!o[3]) o[3] = !!(line_bad((c.x + c.w) / 16, y, age) & bad_); }
    if (!(o[0] && o[1] && o[2] && o[3])) FAIL("%s: cut: a side given up without need", what);
    n_cut += c.w != r.w || c.h != r.h;
}
static void lost(void)
{
    static uint8_t tg[EPD_NPX], was[EPD_LN_N];
    for (size_t i = 0; i < EPD_NPX; i++) tg[i] = E.pk->T[epd_pk_at(i)] & 31;
    memcpy(was, L.l, EPD_LN_N);
    epd_line_lost(&E, &L);
    long nb = 0;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            size_t li = (size_t)y * EPD_LN_W + lx;
            if (L.l[li] != (uint8_t)((was[li] & ~EPD_LN_STATE) | EPD_LN_PARKED)) nb++;   /* (PARKED, WANT and the age kept) */
            n_lostwant += !(was[li] & 3) && (was[li] & EPD_LN_WANT);
            if (!gpu_owned(was[li] & 3)) continue;
            for (int i = 0; i < 16; i++) {
                size_t px = (size_t)y * EPD_W + lx * 16 + i;
                if (epd_px_level(&E, px) != tg[px] || !epd_px_stale(&E, px)) nb++;
            }
        }
    for (size_t q = 0; q < (size_t)EPD_PK_S * EPD_H; q++) nb += (E.pk->T[q] & ~31u) != 0;
    if (nb) FAIL("lost: %ld lines, pixels or T bytes not as the rule says", nb);
    count_check("lost");
    bp4_lane_park(&C4);                         /* (the GPU's lanes are gone with it) */
    memset(ACK, 1, sizeof ACK);
    NOTE = (epd_rect){ 0, 0, EPD_W, EPD_H };
    /* the lines left wanting, as stag_lost hands them on: the parked ones
     * reach the plane through the engine (the armed ones' content is the
     * flash's: their levels are taken as reached) */
    want_hand("lost");
    count_check("lost's hand-off");
    engine_run();
    long nw = 0;
    for (int y = 0; y < EPD_H; y++)
        for (int lx = 0; lx < EPD_LN_W; lx++) {
            size_t li = (size_t)y * EPD_LN_W + lx;
            if (!(was[li] & EPD_LN_WANT) || (was[li] & 3)) continue;
            for (int i = 0; i < 16; i++) {
                size_t px = (size_t)y * EPD_W + lx * 16 + i;
                nw += (unsigned)epd_px_level(&E, px) != lev(G[px]);
            }
        }
    if (nw) FAIL("lost: %ld pixels of the lines left wanting not the plane's after the hand-off", nw);
    epd_submit(&E, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 0);     /* (the stream's full flash) */
    engine_run();
    n_lost++;
}

static void reset_page(int greys)
{
    for (size_t i = 0; i < EPD_NPX; i++) {
        int x = (int)(i % EPD_W), y = (int)(i / EPD_W), c = (x / 9 + y / 13) % 4;
        G[i] = greys && c == 3 ? 0x80 : c & 1 ? 0xFF : 0;
    }
    epd_submit(&E, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 1);
    engine_run();
}

/* ---- part 1: the staged model ---- */
static void part1(int steps)
{
    static uint8_t Tr[(size_t)EPD_PK_S * EPD_H];
    static uint16_t Wr[(size_t)EPD_PK_S * EPD_H];
    static uint32_t Dr[(size_t)EPD_PK_S * EPD_H];
    static uint8_t ld[EPD_NPX];
    long nd = 0, nt = 0, nl = 0, nc = 0, narm = 0, nskip = 0;
    reset_page(1);                              /* (standing greys among the black/white: a line holding one arms like any other) */
    for (int s = 0; s < steps; s++) {
        epd_rect r = rnd_rect(s % 5 ? 400 : EPD_W, s % 5 ? 300 : EPD_H), pr = epd_stag_lane_pad(r);
        int ph = rand() & 7;
        for (int y = r.y; y < r.y + r.h; y++)
            for (int x = r.x; x < r.x + r.w; x++) G[(size_t)y * EPD_W + x] = ((x / 5 + y / 3 + ph) % 3) ? 0xFF : 0;
        /* the reference: the staged arm of the lanes before L (resolve on rows
         * with a pixel not armed, r := the plane's level | ARM, the pad its own
         * target | ARM, ld marked, those rows' D cleaned) */
        memcpy(Tr, E.pk->T, sizeof Tr);
        memcpy(Wr, E.pk->W, sizeof Wr);
        memcpy(Dr, E.pk->D, sizeof Dr);
        for (int y = 0; y < EPD_H; y++)
            for (int x = 0; x < EPD_W; x++) ld[(size_t)y * EPD_W + x] = gpu_owned(epd_ln_state(&L, x, y));
        int dy0 = EPD_H, dy1 = 0;
        for (int y = pr.y; y < pr.y + pr.h; y++) {
            int fresh = memchr(ld + (size_t)y * EPD_W + pr.x, 0, (size_t)pr.w) != NULL;
            for (int x = pr.x; x < pr.x + pr.w; x++) {
                size_t q = pq(x, y);
                if (fresh && Wr[q] == EPD_PK_FIN) { Dr[q] = (Dr[q] & ~31u) | (Tr[q] & 31u); Wr[q] = EPD_PK_IDLE; }
                unsigned gl = lev(G[(size_t)y * EPD_W + x]);
                Tr[q] = (uint8_t)((in_rect(r, x, y) && (gl == 0 || gl == 30) ? gl : Tr[q] & 31u) |
                                   (L.keep && gl != 0 && gl != 30 ? Tr[q] & EPD_PK_ARM : EPD_PK_ARM));
                ld[(size_t)y * EPD_W + x] = 1;
            }
            if (fresh) { if (y < dy0) dy0 = y; dy1 = y + 1; }
        }
        static uint8_t was[EPD_LN_N], pl[EPD_NPX];
        memcpy(was, L.l, EPD_LN_N);
        for (int y = pr.y; y < pr.y + pr.h; y++)
            for (int x = pr.x; x < pr.x + pr.w; x++) {
                size_t q = pq(x, y);
                pl[(size_t)y * EPD_W + x] = (uint8_t)epd_pk_lev(E.pk->D[q], E.pk->W[q], E.pk->T[q]);
            }
        snap();
        epd_ln_part o;
        epd_line_place(&E, &L, G, EPD_W, pr, pr.y, pr.y + pr.h, 1, 0, 0, 0, &o);
        epd_ln_count_add(&L.c, &o.d);
        if (o.wrote_w) epd_pk_w_sync(&E);
        if (o.ty1 > o.ty0) rect_add(&NOTE, (epd_rect){ pr.x, o.ty0, pr.w, o.ty1 - o.ty0 });
        narm += o.armed;
        /* the model armed every line of pr; L arms the lines with something
         * to show (design 4.2 place rule 2): a line the model armed and L
         * left parked must show the plane already (its arm drove nothing new);
         * a line L owns: T, D and W as the model's; every pixel's level as
         * the model's; L's D rows to clean within the model's */
        for (int y = 0; y < EPD_H; y++)
            for (int lx = 0; lx < EPD_LN_W; lx++) {
                size_t q0 = pq(lx * 16, y);
                int mod = ld[(size_t)y * EPD_W + lx * 16], own = gpu_owned(epd_ln_state(&L, lx * 16, y));
                if (own && (memcmp(Tr + q0, E.pk->T + q0, 16) || memcmp(Dr + q0, E.pk->D + q0, 64) || memcmp(Wr + q0, E.pk->W + q0, 32))) nt++;
                if (own && !mod) nl++;
                if (mod && !own) {
                    int same = 1;
                    for (int i = 0; i < 16; i++)
                        same &= (unsigned)epd_pk_lev(E.pk->D[q0 + i], E.pk->W[q0 + i], E.pk->T[q0 + i]) == lev(G[(size_t)y * EPD_W + lx * 16 + i]);
                    if (!same) nl++;
                    else nskip++;
                }
                for (int i = 0; i < 16; i++)
                    nd += epd_pk_lev(Dr[q0 + i], Wr[q0 + i], Tr[q0 + i]) != epd_pk_lev(E.pk->D[q0 + i], E.pk->W[q0 + i], E.pk->T[q0 + i]);
                if (own && !gpu_owned(was[(size_t)y * EPD_LN_W + lx] & 3))
                    for (int i = 0; i < 16; i++) ALV[(size_t)y * EPD_W + lx * 16 + i] = pl[(size_t)y * EPD_W + lx * 16 + i];
            }
        nc += o.dy1 > o.dy0 && (o.dy0 < dy0 || o.dy1 > dy1);
        if (o.owed || o.waiting || o.busy) FAIL("part 1 step %d: black/white content left wanting or owed", s);
        step_check("part 1", OP_PLACE);
        for (int f = rand() % 3; f >= 0; f--) frame();
    }
    if (nt || nd || nl || nc) FAIL("part 1: the line map vs the staged model in %d steps: owned lines' T/D/W differ %ld, levels %ld, armed set %ld, D clean rows %ld",
                                   steps, nt, nd, nl, nc);
    else
    printf("epd-line: part 1: %d arms == the staged model (owned lines' T, D, W; every level; the D rows to clean), %ld lines armed, %ld the model armed with nothing to show\n", steps, narm, nskip);
    run_end("part 1's run end");
}

/* epd_line_bound (what picks the pool in the target phase): never below the exact count of PARKED + ARMED
 * lines, never above the lines of the box; the whole panel's WANT lines counted from the bands alone */
static void bound_test(void)
{
    long nb = 0, nex = 0;
    for (int i = 0; i < 400; i++) {
        epd_rect r = i % 8 == 0 ? (epd_rect){ 0, 0, EPD_W, EPD_H } : rnd_rect(i % 3 ? 500 : EPD_W, i % 5 ? 300 : EPD_H), pr = epd_stag_lane_pad(r);
        for (int want = 0; want < 2; want++) {
            long n[4];
            epd_line_counts(&L, pr, want, n);
            long ex = n[EPD_LN_PARKED] + n[EPD_LN_ARMED], b = epd_line_bound(&L, pr, want), all = (long)(pr.w / EPD_LN_PX) * pr.h;
            if (b < ex || b > all) FAIL("bound: %ld for a box of %ld lines holding %ld (want %d)", b, all, ex, want);
            nb++;
            nex += b == ex;
        }
    }
    long n[4];
    epd_line_counts(&L, (epd_rect){ 0, 0, EPD_W, EPD_H }, 1, n);
    long w = n[0] + n[1] + n[2];
    if (epd_line_bound(&L, (epd_rect){ 0, 0, EPD_W, EPD_H }, 1) != w) FAIL("bound: the whole panel's WANT lines %ld, from the bands %ld", w, epd_line_bound(&L, (epd_rect){ 0, 0, EPD_W, EPD_H }, 1));
    if (epd_line_bound(&L, (epd_rect){ 0, 0, EPD_W, EPD_H }, 0) != (long)EPD_LN_N) FAIL("bound: the whole panel's lines");
    printf("epd-line: bound: %ld counts from the band counters, none below the exact count (%ld equal)\n", nb, nex);
}

/* epd_line_place's dbands: the D rows to clean are those with a fresh arm and every row of the bands asked for */
static void dband_test(void)
{
    reset_page(1);
    epd_rect pr = { 0, 64, EPD_W, 256 };        /* rows 64 .. 319: bands 1 .. 4 */
    for (int y = pr.y; y < pr.y + pr.h; y++) memset(G + (size_t)y * EPD_W, 0, EPD_W);
    epd_ln_part o;
    epd_line_place(&E, &L, G, EPD_W, pr, pr.y, pr.y + pr.h, 1, 0, 0, 0, &o);
    epd_ln_count_add(&L.c, &o.d);
    if (o.wrote_w) epd_pk_w_sync(&E);
    if (!o.armed || o.dy0 != pr.y || o.dy1 != pr.y + pr.h) FAIL("dbands: %ld lines armed, D rows %d..%d (the case not reached)", o.armed, o.dy0, o.dy1);
    for (int y = pr.y; y < pr.y + pr.h; y++) memset(G + (size_t)y * EPD_W, 0xFF, EPD_W);
    static const unsigned masks[] = { 0, 1u << 2, 1u << 2 | 1u << 3, 1u << 0 | 1u << 7, 1u << 1 | 1u << 4, ~0u };
    for (unsigned i = 0; i < sizeof masks / sizeof *masks; i++) {
        epd_line_place(&E, &L, G, EPD_W, pr, pr.y, pr.y + pr.h, 1, 0, masks[i], 0, &o);
        epd_ln_count_add(&L.c, &o.d);
        int lo = EPD_H, hi = 0;
        for (int b = 1; b <= 4; b++)
            if (masks[i] >> b & 1) {
                if (b * EPD_LN_BAND < lo) lo = b * EPD_LN_BAND;
                if ((b + 1) * EPD_LN_BAND > hi) hi = (b + 1) * EPD_LN_BAND;
            }
        if (lo < pr.y) lo = pr.y;
        if (hi > pr.y + pr.h) hi = pr.y + pr.h;
        int none = hi <= lo;
        if (o.armed) FAIL("dbands %#x: %ld lines armed (the lines were armed already)", masks[i], o.armed);
        else if (none ? o.dy1 > o.dy0 : (o.dy0 != lo || o.dy1 != hi))
            FAIL("dbands %#x: D rows %d..%d, wanted %d..%d", masks[i], o.dy0, o.dy1, none ? 0 : lo, none ? 0 : hi);
    }
    printf("epd-line: dbands: the D rows to clean are the fresh arms' and the bands asked for, nothing else\n");
}

/* stagger_keep: something black is drawn into a page of greys and moves on; the greys around it, in the
 * same 16-px lines too, are never driven. Without it they all are (so the case is reached) */
static void keep_test(void)
{
    const int was = L.keep;
    static uint8_t lv0[EPD_NPX];
    long moved[2] = { 0, 0 }, shown = 0;
    run_end("keep: what the case before left");
    for (int keep = 0; keep < 2; keep++) {
        L.keep = keep;
        for (size_t i = 0; i < EPD_NPX; i++) G[i] = (uint8_t)(0x20 + 0x10 * ((i % EPD_W / 7 + i / EPD_W / 5) % 12));
        epd_submit(&E, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 1);
        engine_run();
        for (size_t i = 0; i < EPD_NPX; i++) lv0[i] = (uint8_t)epd_px_level(&E, i);
        for (int s = 0; s < 6; s++) {
            epd_rect b = { 100 + 24 * s, 200, 60, 60 }, pr = epd_stag_lane_pad(b);
            for (int y = b.y; y < b.y + b.h; y++) memset(G + (size_t)y * EPD_W + b.x + (y & 7), 0, 40);
            epd_line_mark(&L, b);
            place(pr, 0, 1, "keep: placed");
            for (int f = 0; f < 12; f++) frame();
        }
        epd_rect all = { 0, 0, EPD_W, EPD_H };      /* (what the lanes left, before the run's end gives the greys back) */
        evict(all);
        wait_acks(all, 0, "keep");
        takeover(all, "keep: taken over");
        for (size_t i = 0; i < EPD_NPX; i++) {
            if (G[i]) moved[keep] += epd_px_level(&E, i) != lv0[i];
            else shown += keep && epd_px_level(&E, i) == 0;
        }
        run_end("keep: the run's end");
    }
    L.keep = was;
    if (moved[1] || !moved[0] || !shown) FAIL("keep: %ld greys driven (%ld without it), %ld black pixels shown", moved[1], moved[0], shown);
    else printf("epd-line: keep: no grey beside the change driven (%ld without it), %ld black pixels shown\n", moved[0], shown);
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s <eink_waveform.wbf> [steps] [seed]\n", argv[0]); return 2; }
    int steps = argc > 2 ? atoi(argv[2]) : 300;
    srand(argc > 3 ? (unsigned)atoi(argv[3]) : 1);
    size_t n;
    uint8_t *wbf = slurp(argv[1], &n);
    if (epd_init(&E, wbf, n, 24)) { fprintf(stderr, "bad waveform\n"); return 2; }
    if (!E.pk) { fprintf(stderr, "epd-line: needs claim_state=packed (D, W, T)\n"); return 2; }
    epd_set_model(&E, 0, 1);
    epd_assume(&E, 30);
    memset(G, 0xFF, sizeof G);
    epd_set_content(&E, G, EPD_W);
    epd_submit(&E, (epd_rect){ 0, 0, 8, 8 }, EPD_GC16, 1);      /* (op_prep: op_r) */
    while (epd_schedule(&E)) epd_advance(&E, NULL, NULL);
    P = (epd_stag_par){ .G = 2, .n = 1, .ctl = 4, .K = 8, .R = E.op_r ? E.op_r : 9, .payrule = 1, .pcap = 3, .htop = 2 };
    if (!bp4_par_ok(&P)) { fprintf(stderr, "epd-line: bp4 does not take R %d\n", P.R); return 2; }
    if (epd_lines_init(&L) || bp4_alloc(&C4) || bp_masks_make(&M4, &P) || !(L0 = malloc(EPD_LN_N)) ||
        !(D0 = malloc((size_t)EPD_PK_S * EPD_H * 4)) || !(T0 = malloc((size_t)EPD_PK_S * EPD_H))) return 2;
    C4.kidle = 1;
    L.keep = getenv("LT_KEEP") != NULL;
    bp4_lane_park(&C4);
    memset(ACK, 1, sizeof ACK);
    memcpy(WD, E.tpl, sizeof WD);

    part1(steps / 3 > 20 ? steps / 3 : 20);

    /* part 2 */
    reset_page(1);
    busy_case();
    for (int s = 0; s < steps; s++) {
        int k = rand() % 26;
        char nm[48];
        snprintf(nm, sizeof nm, "step %d", s);
        cut_check(nm);
        if (k >= 24) rest_lines(nm);
        else if (k < 9) lane_update(rnd_rect(k < 2 ? EPD_W : 500, k < 2 ? 700 : 300), k == 3 || k == 8, nm);
        else if (k < 12) { for (int f = 1 + rand() % 3; f > 0; f--) frame(); }
        else if (k < 14) lut_update(rnd_rect(400, 250));
        else if (k < 17) {                      /* (rest of a rect: evict, acks with motion beside it, takeover, re-placed) */
            epd_rect pr = epd_stag_lane_pad(rnd_rect(600, 300));
            evict(pr);
            wait_acks(pr, 1, nm);
            takeover(pr, nm);
            place((epd_rect){ 0, 0, EPD_W, EPD_H }, 0, 2, "the WANT lines placed again");
            n_rest++;
        } else if (k < 20) {
            snap();
            epd_rect m = epd_line_mark(&L, rnd_rect(500, 300));     /* (the direct path: marked, placed at the next upload) */
            step_check("mark", OP_NONE);
            place(m, 0, 1, "the marks placed");
        } else if (k < 22) {
            if (rand() & 1) for (int i = 0; i < 4; i++) epd_lines_tick(&L);
            run_end(nm);
        } else if (rand() % 4 == 0) {
            if (rand() & 1) epd_line_mark(&L, rnd_rect(500, 300));     /* (a direct-path mark not placed yet: wanting at the loss) */
            lost();
        }
        else frame();
        count_check(nm);
        own_check(nm);
        if (bad > 30) break;
    }
    run_end("part 2's last run end");
    printf("epd-line: part 2: %d steps: %ld runs, %ld arms, %ld target writes, %ld lines left wanting (%ld busy), "
           "%ld lines took WANT at a takeover, %ld owed pixels, %ld GC16s over lanes, %ld rest evicts (%ld evicts), %ld rests per line (%ld lines evicted, %ld taken over), %ld edges cut (%ld not), %ld GPU losses (%ld lines wanting), %ld lines armed with a grey, %u frames\n",
           steps, n_runs, n_arm, n_tgt, n_wait, n_busy, n_take_want, n_owed, n_lut, n_rest, n_ev, n_lrest, n_rev, n_rtake, n_cut, n_cut0, n_lost, n_lostwant, n_greyarm, F);
    if (!n_rev || n_rtake != n_rev || !n_cut || !n_cut0) FAIL("rests per line: %ld lines evicted, %ld taken over (all, some); edges cut %ld, not %ld", n_rev, n_rtake, n_cut, n_cut0);
    if (!n_arm || !n_tgt || !n_wait || !n_busy || !n_take_want || !n_owed || !n_lut || !n_rest || !n_lost || !n_greyarm || !n_lostwant)
        FAIL("a case not reached (arms %ld, targets %ld, wanting %ld, busy %ld, takeover WANT %ld, owed %ld, GC16 %ld, rest %ld, lost %ld, "
             "lines armed with a grey %ld, lines wanting at a loss %ld)",
             n_arm, n_tgt, n_wait, n_busy, n_take_want, n_owed, n_lut, n_rest, n_lost, n_greyarm, n_lostwant);
    if (!n_band) FAIL("no banded phase compared with the serial one");
    else printf("epd-line: the target phase in parts on threads == one part, bit for bit (T, D, W, L, counters): %ld places\n", n_band);
    bound_test();
    dband_test();
    keep_test();
    printf("epd-line: %s (%ld failures)\n", bad ? "FAILED" : "ok", bad);
    return bad ? 1 : 0;
}
