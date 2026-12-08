/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-rest-test — lines come to rest (the lanes leave a line only when its
 * rest time is over and something waits for it, or at idle): the stream
 * (epd-drm.c, -DEPD_HOST -DEPD_GPU) on the fake DRM device, the device
 * configuration, the host GPU.
 *
 * epd-rest-test <eink_waveform.wbf> [cards]
 *
 * (a) a moving full-window box as a game makes it (every 3 frames an A2/2
 *     over 2,0 1786x1402: 64 px blocks that move each step, blocks that
 *     change now and then, blocks that never do) and a card that opens over
 *     it 5 times for 2 s (its box 16 px wider than the card): its dithered
 *     paint as part of the step, its GC16 at once behind. Nothing waits:
 *     no evict, no row work. With the GC16: every card claimed within
 *     LATE_FRAMES panel frames, the owed strips once, the pending queue empty between them
 * (b) the same under stagger=check, two cards: 0 differ
 * (c) ink on still lines, a GC16 over them: it claims a rest time later
 * (d) a clock tick (a small black/white update elsewhere) every 300 ms: the
 *     still lines of a window rest all the same
 * (e) random motion (cut steps, dithered cards, GC16s, DU4s, ink, of random
 *     rects, 12 rounds): at idle every line is PARKED without WANT, the
 *     panel is the plane's, no claim over the lanes' lines, 0 differ
 * (f) stagger=off mid-motion, and the stream closed with lines armed
 * (g) black and white only (cut steps, DUs, GC16s of random rects) into a
 *     crude panel fed with every scanned frame: at idle no pixel is on the
 *     other side of where the engine's panel model has it (no inversion)
 * Exit 0 ok, 1 a failure, 77 no device configuration here */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "../epd-drm.h"

static uint8_t grey[EPD_W * EPD_H];
static volatile int nflip;
/* a crude panel (from epd-handover-test): every scanned frame's pulses, per
 * pixel clamped to the model's range; no greys, no waveform shape */
static int8_t P[EPD_W * EPD_H];
static int sim, R;
static void on_flip(uint32_t fb, const uint32_t *w, int lines)
{
    (void)fb; (void)lines;
    if (__atomic_load_n(&sim, __ATOMIC_ACQUIRE))
        for (int y = 0; y < EPD_H; y++) {
            const uint32_t *l = w + (size_t)(EPD_DATA0 / EPD_LINE + EPD_H - 1 - y) * EPD_LINE + EPD_DATA0 % EPD_LINE;
            for (int x = 0; x < EPD_W; x++) {
                unsigned p = l[x / 8] >> (14 - 2 * (x % 8)) & 3;
                int8_t *q = &P[(size_t)y * EPD_W + x];
                if (p == 1 && *q > 0) (*q)--;
                else if (p == 2 && *q < R) (*q)++;
            }
        }
    __atomic_add_fetch(&nflip, 1, __ATOMIC_RELEASE);
}
static int flips(void) { return __atomic_load_n(&nflip, __ATOMIC_ACQUIRE); }
static const epd_rect WIN = { 2, 0, 1786, 1402 }, CARD = { 682, 659, 1103, 740 };     /* (the GC16's box, as the device's) */
/* a card's GC16 claims when every line of its core has rested: stagger_rest 250 ms = 6 age ticks of
 * 4 frames, the tick's phase against the last change adds up to 1 tick (28 frames in all), the evict and the
 * acks before the takeover 2-3 frames, and the claim is seen per step (3 frames): 35 frames at most.
 * Counted in panel frames, not ms: the frames come from the fake device's timer and the lanes' age
 * from the wall clock, so a loaded host moves both together (measured 24-33 frames idle and under 24 busy loops;
 * the old 360 ms = 30.6 frames sat inside that spread: 3 of 12 cards failed under load) */
#define LATE_FRAMES 35
static int over = 16, move_pct = 35, slow_pct = 45, fails;
#define CHECK(c, ...) do { if (!(c)) { fprintf(stderr, "epd-rest: FAIL " __VA_ARGS__); fprintf(stderr, "\n"); fails++; } } while (0)
static unsigned hash(unsigned a, unsigned b) { unsigned h = a * 2654435761u ^ b * 2246822519u; h ^= h >> 15; h *= 3266489917u; return h ^ h >> 13; }
static int in(epd_rect r, int x, int y) { return x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h; }
static int card_lv(int x, int y) { return (((x - CARD.x) / 12 + (y - CARD.y) / 8) % 14 + 1) << 4; }
static int bayer(int x, int y) { static const uint8_t m[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } }; return m[y & 3][x & 3]; }
static void game(int i, int card)       /* card: 0 none, 1 dithered, 2 greys in the plane */
{
    epd_rect vis = { CARD.x + over, CARD.y + over, CARD.w - 2 * over, CARD.h - 2 * over };
    for (int y = WIN.y; y < WIN.y + WIN.h; y++)
        for (int x = WIN.x; x < WIN.x + WIN.w; x++) {
            uint8_t *g = grey + (size_t)y * EPD_W + x;
            if (card && in(vis, x, y)) {
                if (card == 1) *g = card_lv(x, y) >> 4 > bayer(x, y) ? 0xff : 0;
                continue;
            }
            unsigned b = (unsigned)(y / 64 * 64 + x / 64), k = hash(b, 7) % 100;
            int s;
            if ((int)k < move_pct) s = i;
            else if ((int)k < move_pct + slow_pct) { int per = 8 + (int)(hash(b, 11) % 52); s = (i + (int)(hash(b, 13) % 64)) / per; }
            else s = 0;
            *g = (int)(hash((unsigned)(x / 5 + s * 3), (unsigned)(y / 7) ^ b) & 15) > 7 ? 0xff : 0;
        }
}
static void greys(void)
{
    epd_rect vis = { CARD.x + over, CARD.y + over, CARD.w - 2 * over, CARD.h - 2 * over };
    for (int y = vis.y; y < vis.y + vis.h; y++)
        for (int x = vis.x; x < vis.x + vis.w; x++) grey[(size_t)y * EPD_W + x] = (uint8_t)card_lv(x, y);
}
static int ph;
static void step(epd_stream *s, int card)
{
    int f = flips();
    game(ph++, card);
    epd_stream_submit(s, WIN, EPD_MODE_A2LEN(EPD_A2, 2), 0);
    for (int k = 0; k < 400 && flips() - f < 3; k++) usleep(250);      /* (a step per 3 frames: ~33 ms) */
}
static void settle(epd_stream *s) { epd_stream_wait_idle(s); usleep(500000); epd_stream_wait_idle(s); }
static void rest_checks(epd_stream *s, const char *sc)      /* (I7, I5, the plane) */
{
    static int16_t dc[EPD_W * EPD_H];
    static uint8_t lv[EPD_W * EPD_H];
    int r;
    long n[4], w[4], np = 0;
    settle(s);
    epd_stream_line_counts(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, 0, n);
    epd_stream_line_counts(s, (epd_rect){ 0, 0, EPD_W, EPD_H }, 1, w);
    epd_stream_dc_map(s, dc, lv, NULL, &r);
    for (size_t i = 0; i < sizeof lv; i++) np += lv[i] != (grey[i] & 0xF0) >> 3;
    CHECK(n[1] + n[2] + w[0] + w[1] + w[2] == 0, "%s: at idle %ld lines armed, %ld evicting, %ld with WANT", sc, n[1], n[2], w[0] + w[1] + w[2]);
    CHECK(np == 0, "%s: at idle %ld pixels not the plane's", sc, np);
}
static void scene(epd_stream *s, int cards, int gc, int timed)
{
    epd_stats a, b, c0, q;
    char sc[40];
    snprintf(sc, sizeof sc, "game%s%s", gc ? ", cards' GC16" : ", nothing waits", timed ? "" : ", checked");
    for (int i = 0; i < 30; i++) step(s, 0);
    epd_stream_stats(s, &a);
    int f0 = flips(), late = 0;
    char cl[160] = "";
    for (int k = 0; k < cards; k++) {
        step(s, 1);
        if (gc) greys();
        epd_stream_stats(s, &c0);
        if (gc) epd_stream_submit(s, CARD, EPD_GC16, 0);
        int fc = flips(), claim = -1;
        for (int i = 0; i < (timed ? 60 : 30); i++) {
            step(s, gc ? 2 : 1);
            epd_stream_stats(s, &q);
            if (claim < 0 && q.stag_lut_claims > c0.stag_lut_claims) claim = flips() - fc;
        }
        snprintf(cl + strlen(cl), sizeof cl - strlen(cl), " %.0f", claim < 0 ? -1.0 : claim / 0.085);
        late += claim < 0 || (timed && claim > LATE_FRAMES);
        for (int i = 0; i < 60; i++) step(s, 0);
    }
    epd_stream_stats(s, &b);
#define D(f) ((unsigned long long)(b.f - a.f))
    fprintf(stderr, "epd-rest: %s: claims after ms%s; %d frames; evicts %llu, lines %llu, row work %.1f ms, max %.2f; waits %llu, edge cuts %llu, owed dropped %llu\n",
            sc, cl, flips() - f0, D(stag_rest_evicts), D(stag_rest_lines), b.stag_rest_ms_sum - a.stag_rest_ms_sum, b.stag_rest_ms_max, D(wait_lines), D(lines_cut), D(owed_dup));
    if (gc) CHECK(!late, "%s: %d of %d cards not claimed in time", sc, late, cards);
    else CHECK(D(stag_rest_evicts) == 0 && D(stag_lut_claims) == 0 && b.stag_rest_ms_sum == a.stag_rest_ms_sum, "%s: %llu evicts, row work %.2f ms", sc, D(stag_rest_evicts), b.stag_rest_ms_sum - a.stag_rest_ms_sum);
    CHECK(D(stag_rest_late) == 0 && D(stag_claim_lanes) == 0 && D(stag_busy_np) == 0, "%s: takeovers forced %llu, claims over the lanes' lines %llu, busy not parked %llu",
          sc, D(stag_rest_late), D(stag_claim_lanes), D(stag_busy_np));
    if (!timed) CHECK(D(stag_chk_frames) > 0 && D(stag_chk_frames_bad) + D(stag_chk_state_bad) + D(stag_mixed_bad) + D(stag_mixed_both) == 0,
                      "%s: %llu frames checked, %llu bad, %llu mixed bad", sc, D(stag_chk_frames), D(stag_chk_frames_bad), D(stag_mixed_bad));
    rest_checks(s, sc);
}
static void bw(epd_rect r, int k)
{
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) grey[(size_t)y * EPD_W + x] = (hash((unsigned)(x / 6), (unsigned)(y / 5 + k * 9)) & 3) ? 0xff : 0;
}
static void ink(epd_stream *s)
{
    epd_rect r = { 320, 320, 160, 48 };
    epd_stats a, b;
    settle(s);
    bw(r, 1);
    epd_stream_submit_ink(s, r, EPD_A2_OR_DU, 0);
    usleep(20000);
    epd_stream_stats(s, &a);
    int f0 = flips();
    for (int y = r.y; y < r.y + r.h; y++) memset(grey + (size_t)y * EPD_W + r.x, 0x70, (size_t)r.w);
    epd_stream_submit(s, r, EPD_GC16, 0);
    epd_stream_wait_idle(s);
    epd_stream_stats(s, &b);
    fprintf(stderr, "epd-rest: ink on still lines: the GC16 done after %d frames, %llu waits for young lines\n", flips() - f0, D(stag_lw_young));
    CHECK(D(stag_lw_young) > 0, "ink: the GC16 did not wait for the pen's lines");
    rest_checks(s, "ink");
}
static void clocktick(epd_stream *s)
{
    long n[4] = { 0 };
    for (int i = 0; i < 20; i++) step(s, 0);
    int ok = 0, t;
    for (t = 0; t < 12 && !ok; t++) {
        epd_rect c = { 1812, 700, 40, 20 };
        bw(c, t);
        epd_stream_submit(s, c, EPD_DU, 0);
        usleep(300000);
        epd_stream_line_counts(s, WIN, 0, n);
        ok = !(n[1] + n[2]);
    }
    fprintf(stderr, "epd-rest: a clock tick every 300 ms: the window's lines parked after %d ticks (%ld left)\n", t, n[1] + n[2]);
    CHECK(ok, "a clock tick keeps %ld lines of a still window armed", n[1] + n[2]);
    rest_checks(s, "clock");
}
static unsigned rs = 12345;
static unsigned rnd(unsigned n) { rs = rs * 1664525u + 1013904223u; return (rs >> 12) % n; }
static void randoms(epd_stream *s, int rounds)
{
    epd_stats a, b;
    epd_stream_stats(s, &a);
    for (int rd = 0; rd < rounds; rd++) {
        for (int i = 0; i < 25; i++) {
            epd_rect r = { (int)rnd(1400), (int)rnd(1000), 16 + (int)rnd(440), 8 + (int)rnd(380) };
            unsigned k = rnd(10);
            if (k < 5) { bw(r, i + rd); epd_stream_submit(s, r, EPD_MODE_A2LEN(EPD_A2, 2 + (int)rnd(2)), 0); }
            else if (k < 7) { bw(r, i); epd_stream_submit(s, r, EPD_DU, 0); }
            else if (k == 7) { r.w = 24; r.h = 24; bw(r, i); epd_stream_submit_ink(s, r, EPD_A2_OR_DU, 0); }
            else {
                int d4 = k == 8;
                for (int y = r.y; y < r.y + r.h; y++)
                    for (int x = r.x; x < r.x + r.w; x++) grey[(size_t)y * EPD_W + x] = d4 ? (uint8_t)(((x / 9 + y / 7) & 3) * 5 << 4) : (uint8_t)(((x / 9 + y / 7 + i) & 15) << 4);
                epd_stream_submit(s, r, d4 ? EPD_DU4 : EPD_GC16, rnd(4) == 0);
            }
            usleep(5000 + rnd(40000));
        }
        rest_checks(s, "random");
    }
    epd_stream_stats(s, &b);
    fprintf(stderr, "epd-rest: random: %d rounds; first arms %llu, evicts %llu (%llu lines), mixed frames %llu, waits %llu, edge cuts %llu; check %llu frames (%llu bad)\n", rounds,
            D(stag_entries), D(stag_rest_evicts), D(stag_rest_lines), D(stag_mixed), D(wait_lines), D(lines_cut), D(stag_chk_frames), D(stag_chk_frames_bad));
    CHECK(D(stag_rest_evicts) > 0 && D(stag_mixed) > 0 && D(stag_chk_frames_bad) + D(stag_chk_state_bad) + D(stag_mixed_bad) + D(stag_mixed_both) + D(stag_claim_lanes) + D(stag_busy_np) == 0,
          "random: evicts %llu, mixed %llu, bad %llu/%llu/%llu, driven twice %llu, claims over lanes %llu, busy not parked %llu", D(stag_rest_evicts), D(stag_mixed),
          D(stag_chk_frames_bad), D(stag_chk_state_bad), D(stag_mixed_bad), D(stag_mixed_both), D(stag_claim_lanes), D(stag_busy_np));
}
#undef D
static void panel(epd_stream *s)
{
    static int16_t dc[EPD_W * EPD_H];
    static uint8_t lv[EPD_W * EPD_H], op[EPD_W * EPD_H];
    settle(s);
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    memset(grey, 0xff, sizeof grey);
    epd_stream_set_model(s, 0, 1);          /* (the panel model on) */
    epd_stream_submit(s, all, EPD_GC16, 1);
    settle(s);
    epd_stream_dc_map(s, dc, lv, op, &R);
    CHECK(R > 0, "panel: no panel model");
    memcpy(P, op, sizeof P);
    __atomic_store_n(&sim, 1, __ATOMIC_RELEASE);
    for (int rd = 0; rd < 6; rd++) {
        for (int i = 0; i < 25; i++) {
            epd_rect r = { (int)rnd(1400), (int)rnd(1000), 16 + (int)rnd(440), 8 + (int)rnd(380) };
            unsigned k = rnd(8);
            bw(r, i + rd);
            epd_stream_submit(s, r, k < 5 ? EPD_MODE_A2LEN(EPD_A2, 2 + (int)rnd(2)) : k == 5 ? EPD_DU : EPD_GC16, k == 7);
            usleep(5000 + rnd(40000));
        }
        rest_checks(s, "panel");
        epd_stream_dc_map(s, dc, lv, op, &R);
        long inv = 0, near = 0;
        for (size_t i = 0; i < sizeof op; i++) { int d = abs(P[i] - op[i]); inv += d > R / 2; near += d > 1 && d <= R / 2; }
        fprintf(stderr, "epd-rest: panel round %d: %ld pixels inverted, %ld up to %d frames off the model\n", rd, inv, near, R / 2);
        CHECK(!inv, "panel round %d: %ld pixels inverted against the engine's panel model", rd, inv);
    }
    __atomic_store_n(&sim, 0, __ATOMIC_RELEASE);
}
int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    int cards = argc > 2 ? atoi(argv[2]) : 5;
    setenv("GLASSINE_CLAIM_STATE", "packed", 0);
    epd_stream_inbox = 1;
    epd_stream_qos = -2;
    epd_stream_host_flip = on_flip;
    epd_stream_gpu = 1;
    epd_stream_stagger = 1;
    epd_stream_stag_ctl = 4;
    epd_dc_leak = 0; epd_dc_pay_idle = 0;   /* (the shipped defaults 20 / 4 change the CPU record under the lanes' copies: the state check flags 2..6 states in the random scenes; docs/knobs.md "dc_leak") */
    epd_stream_stag_payrule = 1;
    epd_stream_stag_cap = 3;
    epd_stream_stag_stripe = 0;
    memset(grey, 0xff, sizeof grey);
    epd_stream *s = epd_stream_open(argv[1], 24, 1);
    if (!s) return 1;
    epd_stream_set_content(s, grey, EPD_W);
    if (epd_stream_gpu_dead(s)) { printf("skip: no GPU drive frames\n"); return 77; }
    epd_rect w = { 1800, 1380, 40, 20 };
    for (int y = w.y; y < w.y + w.h; y++) memset(grey + (size_t)y * EPD_W + w.x, 0, (size_t)w.w);
    epd_stream_submit(s, w, EPD_DU, 0);
    epd_stream_wait_idle(s);
    epd_stats st;
    for (int i = 0; i < 6; i++) step(s, 0);
    epd_stream_stats(s, &st);
    if (!st.stag_lane_arms) { printf("skip: no lanes (no device configuration)\n"); epd_stream_close(s); return 77; }
    scene(s, 2, 0, 1);
    scene(s, cards, 1, 1);
    ink(s);
    clocktick(s);
    settle(s);
    epd_stream_stag_check = 1;
    scene(s, 2, 1, 0);
    randoms(s, 12);
    panel(s);
    epd_stream_stag_check = 0;
    for (int i = 0; i < 10; i++) step(s, 0);
    epd_stream_stagger = 0;
    for (int i = 0; i < 10; i++) step(s, 0);
    rest_checks(s, "stagger=off");
    epd_stream_stagger = 1;
    for (int i = 0; i < 10; i++) step(s, 0);
    epd_stream_close(s);
    fprintf(stderr, "epd-rest: %s (%d failures)\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
