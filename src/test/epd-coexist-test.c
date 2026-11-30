/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-coexist-test — the LUT engine beside the lanes (coexist=on, unified
 * step 5): the stream (epd-drm.c, -DEPD_HOST -DEPD_GPU) on the fake DRM
 * device with the device configuration (claim_state=packed, the lanes,
 * stagger_ctl 4, stagger=check) on the host GPU, every mixed frame (lanes and
 * LUT updates in one frame) made by the GPU as on the device: the drive's
 * words into WD, then the composed pass. Each one, and the 3 stagger frames
 * after one while the run lasts (one per scanout buffer), is read back whole and compared, every
 * word, with the CPU reference of a mixed frame (the lanes' twin's words OR
 * the engine's epd_render_rows), and both frames' hashes are chained.
 *
 * epd-coexist-test <eink_waveform.wbf>
 *
 * Scenes, each from the idle panel (timed: an 85 Hz clock, cut steps 30 ms
 * apart; each says the case was reached):
 * (a) a GC16 on parked lines beside a scroll, inside the run's box (a card
 *     on the far side armed): it claims in a stagger frame, the run does
 *     not end, both finish; drained == the plane
 * (b) the same GC16 submitted in the quiet after the scroll: still running at
 *     the run's quiet end (the evict over the run's box, the engine handed
 *     back with it running); drained == the plane
 * (c) a clock tick (a GC16) every 85 frames beside a scroll: every tick
 *     claims in the run, one run, none ended by an update
 * (d) a GC16 whose lines are not quiet at its claim (ink just changed
 *     them) and arm before it claims (a card on them): it waits while they
 *     are armed and young, claims in the run once they rest (rest per line,
 *     the rest time 1 s here: after the scroll's last step, before the run's
 *     quiet end); nothing lost
 * (e) without mixed frames (epd_stream_host_mixed -1: the path of a GPU that
 *     makes none): the GC16 beside a scroll ends the run (once: "mixed
 *     frame: ending the run")
 * (f) coexist=off: the GC16 beside a scroll ends the run, as before
 * (g) the inversion case: a GC16 that inverts content the lanes drove (a run
 *     of cut steps over it, its lines taken over at that run's end: their
 *     levels came from the lanes' D), mid-scroll in a later run: it claims
 *     beside the lanes, mixed frames, drained == the plane
 * (i) the daemon's mixtick (a full GC16 every 85 frames) on the device's
 *     geometry, the strip right of a long scroll's page: every tick claims
 *     in the run, no wait for lines; the page reaching the strip's left
 *     line: every tick claims its columns right of it in the run (the edge
 *     rule: the 8 px on the page's line cut off and owed), the owed strip
 *     waits for that line, every wait counted by its reason (armed, wanted,
 *     changed lately)
 * (j) a still card under the scroll's box (the game's box covers it every
 *     frame; x 404..808: both its edge lines shared with the motion): its
 *     dithered paint on the lanes, then its greys committed and a GC16 sent
 *     at once; over 1,000 frames of motion: the card's lines rest and park
 *     while the run goes on (0 run ends), the GC16 claims the card's inner
 *     columns in the run, its edge strips owed and waiting; the pending
 *     queue and the owed list stay small, the exact claims and mixed frames
 *     O(1); the strips follow when the motion stops
 * (h) (c) again with the mixed frames on the CPU reference
 *     (epd_stream_host_mixed 1: the GPU's lanes OR the engine's words on the
 *     CPU), the path the GPU's frames are held to
 * In every scene: a rest's lines all acked (none left to the run's end), no
 * busy W pixel on a line not PARKED after a stagger
 * frame's claims and place (I5), no pixel of a mixed frame driven by both
 * the lanes and a LUT update, no exact claim over the lanes' lines, the
 * lanes check 0 bad, every GPU mixed frame (and the 3 after, in the run) compared whole
 * and equal to the reference, the GPU still up. Over the run: some mixed
 * frames went into a buffer whose last frame was a direct one (the emit box
 * rule's case: the composed pass covers the whole data area there, the box
 * the direct frame stored).
 * Exit 0 ok, 1 a failure, 77 no device configuration here (the reason on
 * a "skip:" line). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "../epd-drm.h"

static uint8_t grey[EPD_W * EPD_H];
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fprintf(stderr, "epd-coexist: FAIL " __VA_ARGS__); fprintf(stderr, "\n"); fails++; } } while (0)

static volatile int nflip;
static void on_flip(uint32_t fb, const uint32_t *w, int lines) { (void)fb; (void)w; (void)lines; __atomic_add_fetch(&nflip, 1, __ATOMIC_RELEASE); }
static int flips(void) { return __atomic_load_n(&nflip, __ATOMIC_ACQUIRE); }

static void hfill(epd_rect r, int v)
{
    for (int y = r.y; y < r.y + r.h; y++) memset(grey + (size_t)y * EPD_W + r.x, v, r.w);
}
/* greys in r (16 levels, a pattern by k: every GC16 here drives greys) */
static void greys(epd_rect r, int k)
{
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) grey[(size_t)y * EPD_W + x] = (uint8_t)((((x - r.x) / 12 + (y - r.y) / 8 + k) % 14 + 1) << 4);
}
static void dither(epd_rect r, int k)
{
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) grey[(size_t)y * EPD_W + x] = ((x + y + k) & 1) ? 0xff : 0;
}

/* the scroll: cut A2/3 steps 30 ms apart over SCR (its lines 0..74; the
 * scenes' other rects lie on lines of their own) */
static const epd_rect SCR = { 0, 60, 1200, 1300 };
static void step(epd_stream *s, int i)
{
    for (int y = SCR.y; y < SCR.y + SCR.h; y++)
        for (int x = SCR.x; x < SCR.x + SCR.w; x++)
            grey[(size_t)y * EPD_W + x] = (x / 11 + y / 17 + i * 4) % 6 ? 0xff : 0;
    epd_stream_submit(s, SCR, EPD_MODE_A2LEN(EPD_A2, 3), 0);
    usleep(30000);
}
static int ph;
static void scroll(epd_stream *s, int n) { for (int i = 0; i < n; i++) step(s, ph++); }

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
    usleep(400000);                         /* (the run's quiet end after the rest time) */
    epd_stream_wait_idle(s);
}
#define D(f) ((unsigned long long)(s1.f - s0.f))
/* the checks every scene makes */
static void common(const char *sc, epd_stream *s, const epd_stats *a, const epd_stats *b)
{
    CHECK(b->stag_busy_np == a->stag_busy_np, "%s: %llu busy W pixels on lines not PARKED (I5)", sc,
          (unsigned long long)(b->stag_busy_np - a->stag_busy_np));
    CHECK(b->stag_mixed_both == a->stag_mixed_both, "%s: %llu pixels of mixed frames driven by the lanes and a LUT update", sc,
          (unsigned long long)(b->stag_mixed_both - a->stag_mixed_both));
    CHECK(b->stag_claim_lanes == a->stag_claim_lanes, "%s: %llu exact claims over lines the lanes hold or want", sc,
          (unsigned long long)(b->stag_claim_lanes - a->stag_claim_lanes));
    CHECK(b->stag_chk_frames > a->stag_chk_frames && b->stag_chk_frames_bad == a->stag_chk_frames_bad &&
          b->stag_chk_state_bad == a->stag_chk_state_bad && b->stag_chk_self_bad == a->stag_chk_self_bad,
          "%s: lanes check: %llu frames, %llu bad, hand-back %llu bad", sc, (unsigned long long)(b->stag_chk_frames - a->stag_chk_frames),
          (unsigned long long)(b->stag_chk_frames_bad - a->stag_chk_frames_bad), (unsigned long long)(b->stag_chk_state_bad - a->stag_chk_state_bad));
    uint64_t nm = b->stag_mixed - a->stag_mixed, nc = b->stag_mixed_chk - a->stag_mixed_chk;
    if (epd_stream_host_mixed == 0)     /* (the GPU's mixed frames: each compared whole, and the 3 after while the run lasts) */
        CHECK(nc >= nm && b->stag_mixed_bad == a->stag_mixed_bad && b->stag_mixed_hgpu == b->stag_mixed_href,
              "%s: GPU mixed frames %llu: %llu compared whole, %llu differ from the CPU reference (hashes %016llx, %016llx)", sc,
              (unsigned long long)nm, (unsigned long long)nc, (unsigned long long)(b->stag_mixed_bad - a->stag_mixed_bad),
              (unsigned long long)b->stag_mixed_hgpu, (unsigned long long)b->stag_mixed_href);
    else CHECK(nc == 0, "%s: %llu frames compared whole on the CPU reference's path", sc, (unsigned long long)nc);
    fprintf(stderr, "epd-coexist: %s: scanout: %llu mixed frames, %llu frames compared whole (%llu into a buffer after a direct frame), %llu differ; "
            "hash GPU %016llx reference %016llx\n", sc, (unsigned long long)nm, (unsigned long long)nc,
            (unsigned long long)(b->stag_mixed_pdirect - a->stag_mixed_pdirect), (unsigned long long)(b->stag_mixed_bad - a->stag_mixed_bad),
            (unsigned long long)b->stag_mixed_hgpu, (unsigned long long)b->stag_mixed_href);
    fprintf(stderr, "epd-coexist: %s: rest: %llu evicts, %llu lines evicted, %llu taken over (%llu took WANT), %llu left to the run's end, %llu run ends with all rested; "
            "%.2f ms max (a run end's evict %.2f, takeover %.2f ms max); edge cuts %llu, owed boxes dropped %llu\n", sc, (unsigned long long)(b->stag_rest_evicts - a->stag_rest_evicts),
            (unsigned long long)(b->stag_rest_lines - a->stag_rest_lines), (unsigned long long)(b->stag_rest_taken - a->stag_rest_taken),
            (unsigned long long)(b->stag_rest_want - a->stag_rest_want), (unsigned long long)(b->stag_rest_late - a->stag_rest_late),
            (unsigned long long)(b->stag_rest_ends - a->stag_rest_ends), b->stag_rest_ms_max, b->stag_evict_ms_max, b->stag_exit_ms_max, (unsigned long long)(b->lines_cut - a->lines_cut), (unsigned long long)(b->owed_dup - a->owed_dup));
    CHECK(b->stag_rest_late == a->stag_rest_late, "%s: %llu rests left to the run's end (no acks)", sc,
          (unsigned long long)(b->stag_rest_late - a->stag_rest_late));
    CHECK(!epd_stream_gpu_dead(s), "%s: the GPU went", sc);
    long ng = not_plane(s);
    CHECK(ng == 0, "%s: drained, %ld pixels not the plane's", sc, ng);
}

static const epd_rect FAR = { 1712, 300, 128, 64 }, MID = { 1408, 600, 240, 160 };

/* (a), (b): end 0 = the GC16 mid-scroll (it finishes in the run), 1 = in
 * the quiet after the scroll's last step (it runs past the run's end) */
static void beside(epd_stream *s, int end)
{
    const char *sc = end ? "(b) beside, past the run's end" : "(a) beside, in the run's box";
    epd_stats s0, s1, sm;
    settle(s);
    epd_stream_stats(s, &s0);
    scroll(s, 3);
    dither(FAR, end);                       /* (a card on the far side: the run's box spans MID) */
    epd_stream_submit(s, FAR, EPD_DU, 0);
    long fa = armed_within(s, FAR, 200);
    scroll(s, 3);
    if (end) usleep(150000);                /* (the run's quiet end ~28 frames after the last step: the GC16 starts ~13 before it) */
    greys(MID, ph);
    epd_stream_submit(s, MID, EPD_GC16, 0);
    if (!end) scroll(s, 20);                /* (~600 ms: the GC16 is 28 frames here) */
    usleep(60000);
    epd_stream_stats(s, &sm);               /* (b: the GC16 claimed, the run not ended yet) */
    settle(s);
    epd_stream_stats(s, &s1);
    fprintf(stderr, "epd-coexist: %s: far card lines armed %ld; runs %llu (ended quiet %llu, by an update %llu); LUT claims in stagger "
            "frames %llu, mixed frames %llu (%llu by 60 ms after the GC16), exact waited for lines %llu; check %llu frames (%llu bad); %ld not the plane's\n",
            sc, fa, D(stag_entries), D(stag_end_quiet), D(stag_end_other), D(stag_lut_claims), D(stag_mixed),
            (unsigned long long)(sm.stag_mixed - s0.stag_mixed), D(wait_lines), D(stag_chk_frames), D(stag_chk_frames_bad), not_plane(s));
    CHECK(fa > 0, "%s: the far card's lines did not arm (case not reached)", sc);
    CHECK(s1.stag_entries == s0.stag_entries + 1 && s1.stag_end_quiet == s0.stag_end_quiet + 1 && s1.stag_end_other == s0.stag_end_other,
          "%s: runs %llu, ended quiet %llu, by an update %llu (1, 1, 0)", sc, D(stag_entries), D(stag_end_quiet), D(stag_end_other));
    CHECK(s1.stag_lut_claims >= s0.stag_lut_claims + 1 && sm.stag_mixed > s0.stag_mixed, "%s: the GC16 did not claim in the run (claims %llu, mixed %llu)",
          sc, D(stag_lut_claims), D(stag_mixed));
    if (!end) CHECK(s1.stag_mixed - s0.stag_mixed >= 20, "%s: %llu mixed frames (the GC16's 28 in the run)", sc, D(stag_mixed));
    else CHECK(s1.stag_mixed - s0.stag_mixed < 28, "%s: %llu mixed frames (the GC16 should outlast the run: case not reached)", sc, D(stag_mixed));
    common(sc, s, &s0, &s1);
}

/* (c), (h) */
static void ticks(epd_stream *s)
{
    const char *sc = epd_stream_host_mixed > 0 ? "(h) a clock tick every 85 frames, on the CPU reference" : "(c) a clock tick every 85 frames";
    epd_rect clk = { 1504, 120, 160, 48 };
    epd_stats s0, s1;
    settle(s);
    epd_stream_stats(s, &s0);
    scroll(s, 3);
    int nt = 0, next = flips() + 20;
    for (int i = 0; nt < 5 && i < 400; i++) {
        step(s, ph++);
        if (flips() >= next) {
            greys(clk, nt * 3);
            epd_stream_submit(s, clk, EPD_GC16, 0);
            nt++;
            next += 85;
        }
    }
    scroll(s, 3);
    settle(s);
    epd_stream_stats(s, &s1);
    fprintf(stderr, "epd-coexist: %s: %d ticks; runs %llu (ended quiet %llu, by an update %llu); LUT claims in stagger frames %llu, mixed frames %llu; "
            "check %llu frames (%llu bad); %ld not the plane's\n", sc, nt, D(stag_entries), D(stag_end_quiet), D(stag_end_other),
            D(stag_lut_claims), D(stag_mixed), D(stag_chk_frames), D(stag_chk_frames_bad), not_plane(s));
    CHECK(nt == 5, "%s: %d ticks (5)", sc, nt);
    CHECK(s1.stag_entries == s0.stag_entries + 1 && s1.stag_end_other == s0.stag_end_other, "%s: runs %llu, ended by an update %llu (1, 0)",
          sc, D(stag_entries), D(stag_end_other));
    CHECK(s1.stag_lut_claims - s0.stag_lut_claims >= (uint64_t)nt, "%s: %llu claims in the run (every tick: %d)", sc, D(stag_lut_claims), nt);
    CHECK(s1.stag_mixed - s0.stag_mixed >= 20ull * (unsigned)nt, "%s: %llu mixed frames (each tick's GC16)", sc, D(stag_mixed));
    common(sc, s, &s0, &s1);
}

/* (d) */
static void rearm(epd_stream *s)
{
    const char *sc = "(d) lines not quiet, armed before the claim";
    epd_rect p = { 1408, 1000, 224, 48 }, c = { 1424, 1008, 192, 32 };
    int lg = epd_stream_stag_linger;
    epd_stream_stag_linger = 1000;          /* (the rest time: 22 ticks of 4 frames, so the ink's lines stay young here) */
    settle(s);
    hfill(p, 0);                            /* (ink outside a run: its lines' age 0) */
    epd_stream_submit_ink(s, p, EPD_A2_OR_DU, 0);
    epd_stream_wait_idle(s);
    epd_stats s0, s1, sw, sa;
    epd_stream_stats(s, &s0);
    scroll(s, 3);
    greys(p, 5);
    epd_stream_submit(s, p, EPD_GC16, 0);
    usleep(40000);
    epd_stream_stats(s, &sw);               /* (waiting: not quiet) */
    dither(c, 1);
    epd_stream_submit(s, c, EPD_DU, 0);    /* (black/white on its lines: they arm) */
    long ca = armed_within(s, c, 200);
    scroll(s, 10);
    epd_stream_stats(s, &sa);               /* (still waiting: armed lines wait for the run's end) */
    settle(s);
    epd_stream_stats(s, &s1);
    epd_stream_stag_linger = lg;
    fprintf(stderr, "epd-coexist: %s: waited for lines %llu (by 40 ms %llu), card lines armed %ld; LUT claims in stagger frames %llu "
            "(%llu by the run's last steps); runs %llu (ended by an update %llu); check %llu frames (%llu bad); %ld not the plane's\n", sc,
            D(wait_lines), (unsigned long long)(sw.wait_lines - s0.wait_lines), ca, D(stag_lut_claims),
            (unsigned long long)(sa.stag_lut_claims - s0.stag_lut_claims), D(stag_entries), D(stag_end_other), D(stag_chk_frames),
            D(stag_chk_frames_bad), not_plane(s));
    CHECK(sw.wait_lines > s0.wait_lines && sw.stag_lut_claims == s0.stag_lut_claims, "%s: the GC16 did not wait for its young lines (case not reached)", sc);
    CHECK(ca > 0, "%s: the card's lines did not arm", sc);
    CHECK(sa.stag_lut_claims == s0.stag_lut_claims, "%s: %llu claims by the run's last steps (its lines armed and young: it waits)", sc,
          (unsigned long long)(sa.stag_lut_claims - s0.stag_lut_claims));
    CHECK(s1.stag_lut_claims == s0.stag_lut_claims + 1 && s1.stag_rest_taken > sa.stag_rest_taken,
          "%s: %llu claims in stagger frames, %llu lines rested after the last steps (the GC16 claims in the run once its lines rest: 1)", sc,
          D(stag_lut_claims), (unsigned long long)(s1.stag_rest_taken - sa.stag_rest_taken));
    CHECK(s1.stag_entries == s0.stag_entries + 1 && s1.stag_end_other == s0.stag_end_other, "%s: runs %llu, ended by an update %llu (1, 0)",
          sc, D(stag_entries), D(stag_end_other));
    common(sc, s, &s0, &s1);
}

/* (g) */
static void inversion(epd_stream *s)
{
    const char *sc = "(g) the inversion case: a GC16 over content the lanes drove";
    static const epd_rect INV = { 1408, 880, 240, 64 };
    settle(s);
    for (int i = 0; i < 4; i++) {           /* (a run of cut steps over INV: the lanes drive it, the run's end takes it over) */
        for (int y = INV.y; y < INV.y + INV.h; y++)
            for (int x = INV.x; x < INV.x + INV.w; x++) grey[(size_t)y * EPD_W + x] = (x / 9 + y / 13 + i) % 3 ? 0 : 0xff;
        epd_stream_submit(s, INV, EPD_MODE_A2LEN(EPD_A2, 3), 0);
        usleep(30000);
    }
    settle(s);
    epd_stats s0, s1;
    epd_stream_stats(s, &s0);
    long inv0 = not_plane(s);
    scroll(s, 3);
    for (int y = INV.y; y < INV.y + INV.h; y++)     /* (its black and white swapped, greys in a band) */
        for (int x = INV.x; x < INV.x + INV.w; x++) {
            uint8_t *g = &grey[(size_t)y * EPD_W + x];
            *g = y < INV.y + 16 ? (uint8_t)((((x - INV.x) / 12) % 14 + 1) << 4) : (uint8_t)(0xff - *g);
        }
    epd_stream_submit(s, INV, EPD_GC16, 0);
    scroll(s, 40);                          /* (~1.2 s: its lines rest, it claims and finishes beside the lanes) */
    settle(s);
    epd_stream_stats(s, &s1);
    fprintf(stderr, "epd-coexist: %s: %ld not the plane's before; runs %llu (ended by an update %llu); LUT claims in stagger frames %llu, "
            "mixed frames %llu, exact waited for lines %llu; check %llu frames (%llu bad); %ld not the plane's\n", sc, inv0, D(stag_entries),
            D(stag_end_other), D(stag_lut_claims), D(stag_mixed), D(wait_lines), D(stag_chk_frames), D(stag_chk_frames_bad), not_plane(s));
    CHECK(inv0 == 0, "%s: %ld pixels not the plane's after the lanes' run", sc, inv0);
    CHECK(s1.stag_entries == s0.stag_entries + 1 && s1.stag_end_other == s0.stag_end_other, "%s: runs %llu, ended by an update %llu (1, 0)",
          sc, D(stag_entries), D(stag_end_other));
    CHECK(s1.stag_lut_claims > s0.stag_lut_claims && s1.stag_mixed - s0.stag_mixed >= 20, "%s: claims %llu, mixed frames %llu (the GC16 in the run: case not reached)",
          sc, D(stag_lut_claims), D(stag_mixed));
    common(sc, s, &s0, &s1);
}

/* (e), (f): the run ends for the GC16 */
static void ends(epd_stream *s, int coexist)
{
    const char *sc = coexist ? "(e) no mixed frames" : "(f) coexist=off";
    int hm = epd_stream_host_mixed, co = epd_stream_coexist;
    epd_stream_host_mixed = -1;
    epd_stream_coexist = coexist;
    settle(s);
    epd_stats s0, s1;
    epd_stream_stats(s, &s0);
    scroll(s, 4);
    greys(MID, ph);
    epd_stream_submit(s, MID, EPD_GC16, 0);
    scroll(s, 4);
    settle(s);
    epd_stream_stats(s, &s1);
    fprintf(stderr, "epd-coexist: %s: runs %llu (ended by an update %llu, by a mixed frame %llu); LUT claims in stagger frames %llu, "
            "mixed frames %llu; check %llu frames (%llu bad); %ld not the plane's\n", sc, D(stag_entries), D(stag_end_other), D(stag_end_mixed),
            D(stag_lut_claims), D(stag_mixed), D(stag_chk_frames), D(stag_chk_frames_bad), not_plane(s));
    CHECK(s1.stag_end_other >= s0.stag_end_other + 1 && s1.stag_end_mixed - s0.stag_end_mixed == (coexist ? s1.stag_end_other - s0.stag_end_other : 0),
          "%s: ended by an update %llu, by a mixed frame %llu", sc, D(stag_end_other), D(stag_end_mixed));
    CHECK(s1.stag_lut_claims == s0.stag_lut_claims && s1.stag_mixed == s0.stag_mixed, "%s: claims %llu, mixed frames %llu in stagger frames (0, 0)",
          sc, D(stag_lut_claims), D(stag_mixed));
    common(sc, s, &s0, &s1);
    epd_stream_host_mixed = hm;
    epd_stream_coexist = co;
}

static void dstep(epd_stream *s, epd_rect pg, int i)
{
    for (int y = pg.y; y < pg.y + pg.h; y++)
        for (int x = pg.x; x < pg.x + pg.w; x++)
            grey[(size_t)y * EPD_W + x] = (x / 11 + y / 17 + i * 4) % 6 ? 0xff : 0;
    epd_stream_submit(s, pg, EPD_MODE_A2LEN(EPD_A2, 3), 0);
    usleep(30000);
}
/* (i) the daemon's mixtick on the device's geometry: a full GC16 over the
 * strip right of the page (x 1800..1864, its lines from 1792) every 85
 * frames (1 s) through a long scroll of the page (x 2..1788, its lines to
 * 1792). over 1: the page reaches x 1800 (the strip's left line is the
 * lanes'): each tick claims the columns right of it, the 8 px on it owed
 * and waiting, the waits counted by their reason */
static void devtick(epd_stream *s, int over)
{
    const char *sc = over ? "(i) the mixtick under the page's lines" : "(i) the mixtick beside the page";
    epd_rect clk = { 1800, 600, 64, 200 }, pg = { 2, 13, over ? 1798 : 1786, 1385 };
    epd_stats s0, s1;
    settle(s);
    epd_stream_stats(s, &s0);
    for (int i = 0; i < 3; i++) dstep(s, pg, ph++);
    int nt = 0, next = flips() + 20;
    for (int i = 0; nt < 5 && i < 1200; i++) {
        dstep(s, pg, ph++);
        if (flips() >= next) {
            greys(clk, nt * 3);
            epd_stream_submit(s, clk, EPD_GC16, 1);
            nt++;
            next += 85;
        }
    }
    for (int i = 0; i < 3; i++) dstep(s, pg, ph++);
    settle(s);
    epd_stream_stats(s, &s1);
    unsigned long long lw = D(stag_lw_lanes) + D(stag_lw_want) + D(stag_lw_young);
    fprintf(stderr, "epd-coexist: %s: %d ticks; runs %llu (ended quiet %llu, by an update %llu); LUT claims in stagger frames %llu, mixed frames %llu; "
            "waits for lines %llu (armed %llu, wanted %llu, changed lately %llu)\n", sc, nt, D(stag_entries), D(stag_end_quiet), D(stag_end_other),
            D(stag_lut_claims), D(stag_mixed), D(wait_lines), D(stag_lw_lanes), D(stag_lw_want), D(stag_lw_young));
    CHECK(nt == 5, "%s: %d ticks (5)", sc, nt);
    CHECK(s1.stag_end_other == s0.stag_end_other, "%s: %llu runs ended by an update", sc, D(stag_end_other));
    CHECK(lw == D(wait_lines), "%s: waits by reason %llu, the engine's %llu", sc, lw, D(wait_lines));
    if (!over)
        CHECK(D(stag_lut_claims) >= (unsigned long long)nt && D(stag_mixed) >= 20ull * (unsigned)nt && lw == 0,
              "%s: %llu claims in the run (every tick: %d), %llu mixed frames, %llu waits for lines (0)", sc, D(stag_lut_claims), nt, D(stag_mixed), lw);
    else
        CHECK(D(stag_lw_lanes) + D(stag_lw_young) > 0 && D(stag_lut_claims) >= (unsigned long long)nt && D(lines_cut) >= (unsigned long long)nt,
              "%s: waits for armed or changed lines %llu, claims in the run %llu, edge cuts %llu (every tick claims its inner columns: %d)", sc,
              D(stag_lw_lanes) + D(stag_lw_young), D(stag_lut_claims), D(lines_cut), nt);
    common(sc, s, &s0, &s1);
}

/* (j) */
static const epd_rect CARD = { 404, 300, 404, 200 }, CIN = { 416, 300, 384, 200 };   /* (CIN: its lines that lie fully inside) */
static void cstep(epd_stream *s, int i)
{
    for (int y = SCR.y; y < SCR.y + SCR.h; y++)
        for (int x = SCR.x; x < SCR.x + SCR.w; x++)
            if (y < CARD.y || y >= CARD.y + CARD.h || x < CARD.x || x >= CARD.x + CARD.w)
                grey[(size_t)y * EPD_W + x] = (x / 11 + y / 17 + i * 4) % 6 ? 0xff : 0;
    epd_stream_submit(s, SCR, EPD_MODE_A2LEN(EPD_A2, 3), 0);
    usleep(30000);
}
static double ms_since(const struct timespec *t0)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (t.tv_sec - t0->tv_sec) * 1e3 + (t.tv_nsec - t0->tv_nsec) / 1e6;
}
static void card(epd_stream *s)
{
    const char *sc = "(j) a still card under the scroll's box";
    settle(s);
    epd_stream_stats_reset(s);              /* (the queue's and the owed list's peaks: this scene's) */
    epd_stats s0, s1, sc0, sb;
    epd_stream_stats(s, &s0);
    for (int i = 0; i < 3; i++) cstep(s, ph++);
    dither(CARD, 3);                        /* (the card's fast paint: on the lanes, its lines armed) */
    epd_stream_submit(s, CARD, EPD_DU, 0);
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    long ca = armed_within(s, CIN, 200);
    cstep(s, ph++);
    greys(CARD, 7);                         /* (its exact picture: the grab and the GC16 at once) */
    epd_stream_submit(s, CARD, EPD_GC16, 0);
    epd_stream_stats(s, &sc0);
    int f0 = flips(), nst = 0;
    double tclaim = -1, tpark = -1;
    long inarm = -1, n[4];
    while (flips() - f0 < 1000 && nst < 1000) {
        cstep(s, ph++);
        nst++;
        epd_stats q;
        epd_stream_stats(s, &q);
        double ms = ms_since(&t0);
        epd_stream_line_counts(s, CIN, 0, n);
        if (tpark < 0 && n[1] + n[2] == 0) tpark = ms;
        if (tclaim < 0 && q.stag_lut_claims > sc0.stag_lut_claims) { tclaim = ms; inarm = n[1] + n[2]; }
    }
    epd_stream_stats(s, &sb);               /* (the motion still on: the run not ended) */
    epd_stream_line_counts(s, CARD, 0, n);
    long edge = n[1] + n[2];
    settle(s);
    epd_stream_stats(s, &s1);
    fprintf(stderr, "epd-coexist: %s: %d steps, %d frames; card lines armed %ld; its inner lines parked %.0f ms, the GC16 claimed %.0f ms "
            "after the card (%ld inner lines not parked then); in the motion: runs %llu (ended %llu), LUT claims in stagger frames %llu, "
            "mixed frames %llu, edge cuts %llu, the card's lines not parked at its end %ld (its edges); pending peak %d, owed boxes peak %d "
            "(%llu dropped); %ld not the plane's at the end\n", sc, nst, flips() - f0, ca, tpark, tclaim, inarm,
            (unsigned long long)(sb.stag_entries - s0.stag_entries),
            (unsigned long long)(sb.stag_end_quiet + sb.stag_end_other - s0.stag_end_quiet - s0.stag_end_other),
            (unsigned long long)(sb.stag_lut_claims - s0.stag_lut_claims), (unsigned long long)(sb.stag_mixed - s0.stag_mixed),
            (unsigned long long)(sb.lines_cut - s0.lines_cut), edge, sb.npend_max, sb.nowed_max,
            (unsigned long long)(sb.owed_dup - s0.owed_dup), not_plane(s));
    CHECK(ca > 0, "%s: the card's lines did not arm (case not reached)", sc);
    CHECK(flips() - f0 >= 1000, "%s: %d frames (1000)", sc, flips() - f0);
    CHECK(sb.stag_entries == s0.stag_entries + 1 && sb.stag_end_quiet == s0.stag_end_quiet && sb.stag_end_other == s0.stag_end_other,
          "%s: runs %llu, ended %llu during the motion (1, 0)", sc, (unsigned long long)(sb.stag_entries - s0.stag_entries),
          (unsigned long long)(sb.stag_end_quiet + sb.stag_end_other - s0.stag_end_quiet - s0.stag_end_other));
    CHECK(tpark >= 0 && sb.stag_rest_taken > s0.stag_rest_taken, "%s: the card's inner lines did not rest and park in the run", sc);
    CHECK(tclaim >= 0 && tclaim < 700 && inarm == 0, "%s: the GC16 claimed %.0f ms after the card (the rest time 250 ms: < 700), %ld inner lines "
          "not parked then", sc, tclaim, inarm);
    CHECK(sb.lines_cut > s0.lines_cut, "%s: the GC16 not cut at its edges (case not reached)", sc);
    CHECK(sb.stag_lut_claims - s0.stag_lut_claims <= 3 && sb.stag_mixed - s0.stag_mixed <= 90,
          "%s: %llu exact claims and %llu mixed frames during 1,000 frames of motion (O(1): <= 3, <= 90)", sc,
          (unsigned long long)(sb.stag_lut_claims - s0.stag_lut_claims), (unsigned long long)(sb.stag_mixed - s0.stag_mixed));
    CHECK(sb.npend_max <= 6 && sb.nowed_max <= 6, "%s: pending peak %d, owed boxes peak %d (bounded: <= 6)", sc, sb.npend_max, sb.nowed_max);
    CHECK(edge > 0, "%s: no line of the card's edges armed at the motion's end (the strips' case not reached)", sc);
    common(sc, s, &s0, &s1);
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: epd-coexist-test <eink_waveform.wbf>\n"); return 2; }
    setenv("GLASSINE_CLAIM_STATE", "packed", 0);
    epd_stream_inbox = 1;
    epd_stream_qos = -2;                    /* (no cpu_dma_latency hold on the host) */
    epd_stream_host_flip = on_flip;
    epd_stream_gpu = 2;                     /* (the GPU's slot frames checked against the CPU's: the engine handed back mid-update) */
    epd_stream_stagger = 1;
    epd_stream_stag_check = 1;
    epd_stream_stag_ctl = 4;
    epd_stream_stag_payrule = 1;
    epd_stream_stag_cap = 3;
    epd_stream_stag_stripe = 0;
    epd_stream_coexist = 1;
    epd_stream_host_mixed = 0;
    memset(grey, 0xff, sizeof grey);
    epd_stream *s = epd_stream_open(argv[1], 24, 1);
    if (!s) { fprintf(stderr, "epd-coexist: open failed\n"); return 1; }
    epd_stream_set_content(s, grey, EPD_W);
    if (epd_stream_gpu_dead(s)) { printf("skip: no GPU drive frames\n"); epd_stream_close(s); return 77; }
    hfill((epd_rect){ 1800, 1380, 40, 20 }, 0);     /* (the link up first) */
    epd_stream_submit(s, (epd_rect){ 1800, 1380, 40, 20 }, EPD_DU, 0);
    epd_stream_wait_idle(s);
    {   /* (the lanes here at all: a run with armed lines) */
        epd_stats a, b;
        epd_stream_stats(s, &a);
        scroll(s, 4);
        settle(s);
        epd_stream_stats(s, &b);
        if (b.stag_entries == a.stag_entries || b.stag_lane_arms == a.stag_lane_arms) {
            printf("skip: no lanes (no stagger run with armed lines: no device configuration)\n");
            epd_stream_close(s);
            return 77;
        }
    }
    beside(s, 0);
    beside(s, 1);
    ticks(s);
    rearm(s);
    inversion(s);
    devtick(s, 0);
    devtick(s, 1);
    ends(s, 1);
    ends(s, 0);
    epd_stats st;
    epd_stream_stats(s, &st);
    CHECK(st.stag_mixed_pdirect > 0, "no mixed frame into a buffer after a direct frame (the emit box rule's case not reached)");
    CHECK(st.stag_mixed_chk > st.stag_mixed, "no stagger frame after a mixed one compared whole (%llu compared, %llu mixed)",
          (unsigned long long)st.stag_mixed_chk, (unsigned long long)st.stag_mixed);
    card(s);
    epd_stream_host_mixed = 1;
    ticks(s);
    epd_stream_host_mixed = 0;
    epd_stats sh;
    epd_stream_stats(s, &sh);
    epd_stream_close(s);
    fprintf(stderr, "epd-coexist: %s (%d failures; %llu mixed frames (%llu by the GPU: %llu frames compared whole, %llu after a direct frame, "
            "%llu differ; hash GPU %016llx reference %016llx), %llu GPU slot frames checked)\n", fails ? "FAIL" : "ok", fails,
            (unsigned long long)sh.stag_mixed, (unsigned long long)st.stag_mixed, (unsigned long long)st.stag_mixed_chk,
            (unsigned long long)st.stag_mixed_pdirect, (unsigned long long)st.stag_mixed_bad, (unsigned long long)st.stag_mixed_hgpu,
            (unsigned long long)st.stag_mixed_href, (unsigned long long)sh.gpu_checked);
    return fails ? 1 : 0;
}
#undef D
