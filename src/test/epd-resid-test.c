/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-resid-test — after motion, does every stale pixel get an exact refresh? The refresh policy
 * (epd-policy.c, the daemon's decisions: bursts, run, cleanup) drives the stream (epd-drm.c with the
 * lanes, -DEPD_HOST -DEPD_GPU, the fake DRM device) the way glassine-epdd-desktop executes its actions
 * (commit by C_*, A_SEND -> epd_stream_submit, A_CUT). Per motion pattern, then 5 s idle: the pixels
 * that no GC16/GL16 reached since a partial touched them (the engine's stale bit,
 * epd_stream_stale_map), by cause:
 *   moved    inside a window that moved, the pixel's own value changed at some point
 *   same     inside a window that moved, the value never changed (white/black away-and-back pulses)
 *   lines    outside every window, but on a panel line (a portrait column) a moved window armed
 *   other    anywhere else (the small partials)
 * RESID_NOGPU=1 RESID_FORCE=1 runs the plain CPU engine (no lanes): there "two motions, ends apart" leaves 167k pixels stale (the policy's early cleanup flash goes over DUs still driving, the engine skips busy pixels); without RESID_FORCE a run without lanes is skipped, as epd-rest-test
 * epd-resid-test <eink_waveform.wbf> [pattern]      exit 0 ok, 1 a residue (RESID_STRICT=1; else only the table), 77 no GPU */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "../epd-drm.h"
#include "../epd-policy.h"

#define PW EPD_W
static uint8_t grey[EPD_W * EPD_H], touched[EPD_W * EPD_H], stale[EPD_W * EPD_H], lv[EPD_W * EPD_H];
static int16_t dcm[EPD_W * EPD_H];
static epd_stream *S;
static policy P;
static int64_t nowms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000LL + t.tv_nsec / 1000000; }
static unsigned hash(unsigned a, unsigned b) { unsigned h = a * 2654435761u ^ b * 2246822519u; h ^= h >> 15; h *= 3266489917u; return h ^ h >> 13; }
static int bayer(int x, int y) { static const uint8_t m[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } }; return m[y & 3][x & 3]; }

/* ---- the screen (portrait 1404 x 1872): a still page, windows whose content scrolls, a popup ---- */
#define NREG 3
static struct { box win; int off, on; } reg[NREG];
static box popup;
static int popup_on;
static int in_box(box b, int x, int y) { return x >= b.x0 && x < b.x1 && y >= b.y0 && y < b.y1; }
static int text(int x, int y, unsigned seed) { return (hash((unsigned)(x / 7), (unsigned)(y / 11) ^ seed * 977u) & 7) < 2 ? 0 : 255; }
static int scr(int x, int y)
{
    if (popup_on && in_box(popup, x, y)) return ((x - popup.x0) / 20 + (y - popup.y0) / 14) % 14 * 17 + 8;
    for (int i = 0; i < NREG; i++)
        if (reg[i].on && in_box(reg[i].win, x, y)) return text(x, y + reg[i].off, 5 + (unsigned)i);
    if (x >= 100 && x < 500 && y >= 1300 && y < 1700) return (x - 100) / 25 * 16 + 8;       /* a grey picture */
    return text(x, y, 99);
}
static void commit(box b, int how)
{
    if (b.x0 < 0) b.x0 = 0;
    if (b.y0 < 0) b.y0 = 0;
    if (b.x1 > 1404) b.x1 = 1404;
    if (b.y1 > 1872) b.y1 = 1872;
    for (int y = b.y0; y < b.y1; y++)
        for (int x = b.x0; x < b.x1; x++) {
            int v = scr(x, y), o;
            switch (how) {
            case C_BW: case C_THRESH: o = v >= 128 ? 255 : 0; break;
            case C_DITHER: o = (v >> 4) > bayer(x, y) ? 255 : 0; break;
            case C_Q4: o = (v >> 6) * 85; break;
            default: o = v;
            }
            size_t i = (size_t)x * EPD_W + (PW - 1 - y);
            if (grey[i] != o) { grey[i] = (uint8_t)o; touched[i] = 1; }
        }
}
static epd_rect prect(box b) { return (epd_rect){ PW - b.y1, b.x0, b.y1 - b.y0, b.x1 - b.x0 }; }
static unsigned long n_gc16, n_flash, n_du; static box gc_u;
static void exec(const actions *a)
{
    for (int k = 0; k < a->n; k++) {
        const action *c = &a->a[k];
        switch (c->kind) {
        case A_SEND: {
            int mode = c->wf == WF_DU4 ? EPD_DU4 : c->wf != WF_DU ? EPD_GC16 : EPD_MODE_A2LEN(EPD_A2_OR_DU, c->n);
            epd_rect r = c->mode == M_SCREEN ? (epd_rect){ 0, 0, EPD_W, EPD_H } : prect(c->b);
            int full = c->mode == M_AREA ? 2 : c->mode == M_SCREEN;
            if (c->wf == WF_GC16) { n_gc16++; n_flash += full != 0; gc_u = box_empty(gc_u) ? c->b : box_union(gc_u, c->b); } else n_du++;
            if (getenv("RESID_LOG")) fprintf(stderr, "%6lld send wf%d m%d n%d box %d,%d-%d,%d\n", (long long)(nowms() % 1000000), c->wf, c->mode, c->n, c->b.x0, c->b.y0, c->b.x1, c->b.y1);
            epd_stream_submit(S, r, mode, full);
            break;
        }
        case A_GRAB: case A_GRAB_ALL: commit(c->b, C_ALL); break;
        case A_CUT: epd_stream_set_cut(S, c->n); break;
        default: break;
        }
    }
}
/* what the daemon does before every pol_step (eng_wait_box): ms until the engine could start a burst over
 * the last read, less the read and hand-off (lead_ms 40 + 12); a run's quiet counts from when the engine
 * is free, so no run-end flash goes over DUs still in flight */
static box last_rd;
static void feed_engine(void)
{
    if (box_empty(last_rd)) return;
    int w = epd_stream_free_ms(S, prect(last_rd)) - 52;
    pol_engine(&P, w > 0 ? w : 0);
}
static void tick(int64_t until)
{
    while (nowms() < until) {
        actions o = { 0 };
        feed_engine();
        pol_step(&P, nowms(), 0, 0, 0, &o);
        exec(&o);
        usleep(5000);
    }
}
/* one app frame: damage, the coalesce, the burst the policy asks for */
static void frame(boxlist ch, box pwin, int moving, double speed)
{
    int64_t t = nowms();
    if (moving) pol_finger(&P, t, 1, speed);
    pol_input(&P, t);
    pol_damage(&P, t);
    for (int guard = 0; guard < 400; guard++) {
        int64_t now = nowms();
        actions o = { 0 };
        feed_engine();
        int st = pol_step(&P, now, 0, 1, t, &o);
        exec(&o);
        if (st == STEP_BURST) {
            burst_in in = { now, ch, pwin, PM_AUTO, moving, speed, BUSY_AUTO, 0, 0, 0, 0, 0 };
            actions b = { 0 };
            int how = pol_burst(&P, &in, &b);
            for (int i = 0; i < ch.n; i++) { commit(ch.b[i], how); last_rd = box_empty(last_rd) ? ch.b[i] : box_union(last_rd, ch.b[i]); }
            exec(&b);
            return;
        }
        if (st == STEP_DROP) return;
        usleep(2000);
    }
}
/* the windows with on[i] set move (dy per frame) for dur ms, a frame every 90 ms; ends[i]: ms (from the start) it stops, 0 = dur */
static box wins_used[NREG];
static void motion(int64_t dur, const int *ends, const int *starts, int dy)
{
    int64_t t0 = nowms(), nxt = t0;
    while (nowms() - t0 < dur) {
        boxlist ch = { 0 };
        box pw = { 0 };
        int64_t el = nowms() - t0;
        for (int i = 0; i < NREG; i++) {
            if (!reg[i].win.x1) continue;
            int act = el >= starts[i] && el < (ends[i] ? ends[i] : dur);
            reg[i].on = act || reg[i].on;
            if (act) { reg[i].off += dy; list_add(&ch, reg[i].win); pw = box_empty(pw) ? reg[i].win : box_union(pw, reg[i].win); wins_used[i] = reg[i].win; }
        }
        if (ch.n) frame(ch, pw, 1, 1.2);
        nxt += 90;
        int64_t d = nxt - nowms();
        if (d > 0) tick(nowms() + d);
    }
    pol_finger(&P, nowms(), 0, 0);
}
static void one_frame(box b, int moving)       /* a small still change: flip the page's text in b */
{
    static int k;
    boxlist ch = { 0 };
    for (int y = b.y0; y < b.y1; y++)
        for (int x = b.x0; x < b.x1; x++) {
            size_t i = (size_t)x * EPD_W + (PW - 1 - y);
            (void)i;
        }
    k++;
    popup_on = 0;
    list_add(&ch, b);
    /* the page's own content in b changes: reuse region 2 as a still window with an offset */
    reg[2].win = b; reg[2].on = 1; reg[2].off += 7 * k;
    frame(ch, (box){ 0, 0, 1404, 1872 }, moving, 0);
}

/* ---- run one pattern ---- */
static void settle(void) { epd_stream_wait_idle(S); usleep(400000); epd_stream_wait_idle(S); }
#include <stdarg.h>
static void plog(const char *f, ...) { va_list a; va_start(a, f); fprintf(stderr, "%6lld pol: ", (long long)(nowms() % 1000000)); vfprintf(stderr, f, a); va_end(a); }
static void reset(void)
{
    memset(reg, 0, sizeof reg); memset(wins_used, 0, sizeof wins_used);
    popup_on = 0;
    commit((box){ 0, 0, 1404, 1872 }, C_ALL);
    epd_stream_submit(S, (epd_rect){ 0, 0, EPD_W, EPD_H }, EPD_GC16, 1);
    settle();
    memset(touched, 0, sizeof touched);
    pol_init(&P, 1404, 1872);
    last_rd = (box){ 0 };
    pol_config(&P, "motion=adaptive");
    if (getenv("RESID_NOCM")) pol_config(&P, "clean_motion=0");
    if (getenv("RESID_LOG")) P.log = plog;
    P.has_engine = 1;
    P.whole = 1;
    n_gc16 = n_flash = n_du = 0; gc_u = (box){ 0 };
    tick(nowms() + 1500);              /* the first-start full refresh, if it asks */
    settle();
    memset(touched, 0, sizeof touched);
    n_gc16 = n_flash = n_du = 0; gc_u = (box){ 0 };
}
static const char *PN[] = { "full-page scroll", "partial-width scroll", "popup over motion", "motion, held still, then a tap",
                            "small B/W partial on armed lines", "two motions, ends apart" };
#define NPAT 6
static void pattern(int k)
{
    int st[NREG] = { 0 }, en[NREG] = { 0 };
    reset();
    switch (k) {
    case 0: reg[0].win = (box){ 0, 0, 1404, 1872 }; motion(2500, en, st, 37); break;
    case 1: reg[0].win = (box){ 0, 100, 900, 1800 }; motion(2500, en, st, 37); break;
    case 2: {
        reg[0].win = (box){ 0, 0, 1404, 1872 };
        int64_t t0 = nowms();
        while (nowms() - t0 < 3000) {
            int64_t el = nowms() - t0;
            if (el > 1400 && !popup_on) { popup = (box){ 400, 600, 1000, 1100 }; popup_on = 1; pol_popup(&P, popup, nowms()); boxlist c = { 0 }; list_add(&c, popup); frame(c, popup, 0, 0); }
            if (el > 2400 && popup_on) { popup_on = 0; pol_popup_gone(&P, popup, nowms()); }
            int e2[NREG] = { 90, 0, 0 };
            motion(90, e2, st, 37);
            reg[0].on = 1;
        }
        break;
    }
    case 3:
        reg[0].win = (box){ 0, 200, 1404, 1700 };
        motion(2000, en, st, 37);
        tick(nowms() + 800);
        one_frame((box){ 600, 900, 640, 930 }, 0);
        tick(nowms() + 1000);
        break;
    case 4:
        reg[0].win = (box){ 0, 200, 900, 1000 };
        { int64_t t0 = nowms(); (void)t0; }
        motion(1200, en, st, 37);
        one_frame((box){ 400, 1500, 440, 1530 }, 0);
        motion(1000, en, st, 37);
        one_frame((box){ 420, 1500, 460, 1530 }, 0);
        tick(nowms() + 120);
        one_frame((box){ 440, 1500, 480, 1530 }, 0);
        break;
    case 5: {
        reg[0].win = (box){ 0, 100, 600, 800 };
        reg[1].win = (box){ 700, 900, 1300, 1700 };
        int s2[NREG] = { 0, 500, 0 }, e2[NREG] = { 1500, 3000, 0 };
        motion(3000, e2, s2, 37);
        break;
    }
    }
    tick(nowms() + 5000);                       /* idle */
    settle();
    epd_stream_stale_map(S, stale);
    int r;
    epd_stream_dc_map(S, dcm, lv, NULL, &r);
    long cat[4] = { 0 }, lvbad = 0, tot = 0, dcn = 0; int dcmax = 0;
    box bb[4] = { 0 };
    for (int xp = 0; xp < EPD_W; xp++)
        for (int yp = 0; yp < EPD_H; yp++) {
            size_t i = (size_t)yp * EPD_W + xp;
            lvbad += lv[i] != (grey[i] & 0xF0) >> 3;
            if (!stale[i]) continue;
            tot++;
            if (dcm[i]) { dcn++; if (abs(dcm[i]) > dcmax) dcmax = abs(dcm[i]); }
            int x = yp, y = PW - 1 - xp, c = 3, inw = 0, online = 0;
            for (int w = 0; w < NREG; w++) {
                if (!wins_used[w].x1) continue;
                if (in_box(wins_used[w], x, y)) inw = 1;
                else if (x >= wins_used[w].x0 && x < wins_used[w].x1) online = 1;
            }
            c = inw ? (touched[i] ? 0 : 1) : online ? 2 : 3;
            cat[c]++;
            box p = { x, y, x + 1, y + 1 };
            bb[c] = box_empty(bb[c]) ? p : box_union(bb[c], p);
        }
    static const char *cn[4] = { "moved", "same", "lines", "other" };
    printf("epd-resid: %-34s stale at idle %7ld:", PN[k], tot);
    for (int c = 0; c < 4; c++) {
        printf(" %s %ld", cn[c], cat[c]);
        if (cat[c]) printf(" [%d,%d-%d,%d]", bb[c].x0, bb[c].y0, bb[c].x1, bb[c].y1);
    }
    printf("; dc!=0 %ld (max %d); level!=plane %ld; policy sent %lu GC16 (%lu flashes, union %d,%d-%d,%d), %lu DU\n", dcn, dcmax, lvbad, n_gc16, n_flash, gc_u.x0, gc_u.y0, gc_u.x1, gc_u.y1, n_du);
    fflush(stdout);
    if (getenv("RESID_STRICT") && tot) { fprintf(stderr, "epd-resid: FAIL %s: %ld stale pixels\n", PN[k], tot); exit(1); }
}
int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    setenv("GLASSINE_CLAIM_STATE", "packed", 0);
    epd_stream_inbox = 1;
    epd_stream_qos = -2;
    epd_stream_gpu = getenv("RESID_NOGPU") ? 0 : 1;
    epd_stream_stagger = 1;
    epd_stream_stag_ctl = 4;
    epd_stream_stag_payrule = 1;
    epd_stream_stag_cap = 3;
    epd_stream_stag_stripe = 0;
    memset(grey, 0xff, sizeof grey);
    S = epd_stream_open(argv[1], 24, 1);
    if (!S) return 1;
    epd_stream_set_content(S, grey, EPD_W);
    if (epd_stream_gpu_dead(S)) { printf("skip: no GPU drive frames\n"); return 77; }
    if (!getenv("RESID_FORCE")) {       /* (as epd-rest-test: no lanes = no device configuration) */
        epd_stats st;
        for (int y = 1380; y < 1400; y++) memset(grey + (size_t)y * EPD_W + 1800, 0, 40);
        epd_stream_submit(S, (epd_rect){ 1800, 1380, 40, 20 }, EPD_DU, 0);     /* (opens the lanes, as epd-rest-test) */
        epd_stream_wait_idle(S);
        for (int i = 0; i < 6; i++) {
            for (size_t j = 0; j < sizeof grey; j++) grey[j] = (uint8_t)(hash((unsigned)(j / 5), (unsigned)i) & 8 ? 255 : 0);
            epd_stream_submit(S, (epd_rect){ 2, 0, 1786, 1402 }, EPD_MODE_A2LEN(EPD_A2, 2), 0);
            usleep(40000);
        }
        epd_stream_stats(S, &st);
        epd_stream_wait_idle(S);
        if (!st.stag_lane_arms) { printf("skip: no lanes (no device configuration)\n"); epd_stream_close(S); return 77; }
    }
    int only = argc > 2 ? atoi(argv[2]) : -1;
    for (int k = 0; k < NPAT; k++) if (only < 0 || only == k) pattern(k);
    epd_stream_close(S);
    return 0;
}
