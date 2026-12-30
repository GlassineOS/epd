/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright GlassineOS contributors
 * epd-ctrl-test: the controller back end (epd-be-ctrl.h) on the simulated
 * controller (epd-ctrl-sim.h): overlaps, newest content, modes and their
 * fallbacks, failure, and that the panel shows in the end what the back end
 * believes. Invented pictures, no device. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "../epd-be-ctrl.h"
#include "../epd-ctrl-sim.h"
#include "test-rand.h"

#define W 144
#define H 108
static uint8_t pic[H][W];
static epd_sim sim;
static int rgb;             /* the next start()s: four bytes a pixel */
static epd_be_ctrl ctl;
static epd_backend *be;

static void start(unsigned waves, int running, int flip)
{
    epd_ctrl *c = epd_sim_init(&sim, W, H);
    sim.rgb = rgb;
    if (waves) c->waves = waves;
    if (running) c->max_running = running;
    memset(pic, 0xff, sizeof pic);
    be = epd_be_ctrl_open(&ctl, c, W, H, flip);
    assert(be);
    be->ops->set_content(be, &pic[0][0], W);
}
static void end(void)
{
    be->ops->close(be);
    assert(!sim.powered);
    epd_sim_free(&sim);
}
static void fill(int x, int y, int w, int h, int v)
{
    for (int j = y; j < y + h; j++) memset(&pic[j][x], v, (size_t)w);
}
static void upd(int x, int y, int w, int h, int wave, int full, unsigned flags)
{
    be->ops->update(be, &(epd_be_update){ .a = { x, y, w, h }, .wave = wave, .full = full, .flags = flags });
}
static void step(int ms)
{
    sim.t += ms;
    be->ops->dispatch(be, sim.t);
}
static void drain(void)
{
    for (int i = 0; i < 2000 && (ctl.nq || ctl.nf); i++) step(10);
    assert(!ctl.nq && !ctl.nf);
}
/* the panel shows what the back end believes, and the controller does too */
static void check_panel(void)
{
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            size_t o = ctl.flip ? (size_t)(H - 1 - y) * W + (W - 1 - x) : (size_t)y * W + x;
            uint8_t want = ctl.shown[(size_t)y * W + x] & 0xf0;
            if ((sim.panel[o] & 0xf0) != want || (sim.belief[o] & 0xf0) != want) {
                printf("at %d,%d: panel %02x, controller %02x, back end %02x, picture %02x\n", x, y, sim.panel[o], sim.belief[o], want, pic[y][x]);
                assert(0);
            }
        }
    assert(!sim.bad);
}
static int showed(int x, int y) { return sim.panel[(size_t)y * W + x] & 0xf0; }

static void t_first_is_full(void)
{
    start(0, 0, 0);
    fill(10, 10, 4, 4, 0x00);
    upd(10, 10, 4, 4, EPD_WAVE_FAST, 0, 0);
    assert(ctl.nf == 1 && ctl.f[0].a.w == W && ctl.f[0].a.h == H && ctl.sent[EPD_CW_GC16] == 1);
    drain();
    check_panel();
    assert(showed(0, 0) == 0xf0 && showed(10, 10) == 0);
    end();
}

/* what overlaps a running update waits, what overlaps a waiting one joins it, the newest content wins */
static void t_overlap(void)
{
    start(0, 0, 0);
    upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, 0);
    drain();
    fill(0, 0, 40, 40, 0x00);
    upd(0, 0, 40, 40, EPD_WAVE_FAST, 0, 0);
    assert(ctl.nf == 1 && !be->ops->unclaimed(be, (epd_area){ 0, 0, 40, 40 }));
    fill(20, 20, 40, 40, 0x50);
    upd(20, 20, 40, 40, EPD_WAVE_CLEAN, 0, 0);
    assert(ctl.nf == 1 && ctl.nq == 1 && be->ops->unclaimed(be, (epd_area){ 30, 30, 1, 1 }));
    assert(be->ops->free_ms(be, (epd_area){ 0, 0, 1, 1 }) > 0);
    assert(be->ops->free_ms(be, (epd_area){ 100, 80, 4, 4 }) == 0);
    fill(30, 30, 40, 20, 0x00);
    upd(30, 30, 40, 20, EPD_WAVE_FAST, 0, 0);
    assert(ctl.nq == 1 && ctl.merged == 1);
    unsigned long before = sim.submits;
    fill(30, 30, 4, 4, 0xa0);                   /* after the last update: still the newest content */
    drain();
    assert(sim.submits == before + 1);
    check_panel();
    assert(showed(30, 30) == 0xa0 && showed(25, 25) == 0x50 && showed(65, 40) == 0);
    end();
}

static void t_limits(void)
{
    start(0, 3, 0);
    upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, 0);
    drain();
    for (int i = 0; i < 8; i++) { fill(i * 16, 0, 8, 8, 0); upd(i * 16, 0, 8, 8, EPD_WAVE_FAST, 0, 0); }
    assert(ctl.nf == 3 && ctl.nq == 5);
    drain();
    assert(sim.peak == 3);
    check_panel();
    end();
}

static unsigned long sent(int m) { return ctl.sent[m]; }
/* the rows' fast form (NEON, where this processor has it) against the plain one */
static void t_rows(void)
{
    uint8_t n[90], o[90], s[90], o2[90], s2[90], v[90], v2[90];
    uint32_t r = 7;
    for (int k = 0; k < 20000; k++) {
        for (int i = 0; i < 90; i++) {
            r = r * 1664525u + 1013904223u;
            n[i] = (uint8_t)(r >> 24);
            if (k % 3) n[i] = n[i] > 127 ? 0xff : 0;
            o[i] = r >> 8 & 3 || k % 7 == 0 ? n[i] ^ (r >> 12 & 15) : (uint8_t)(r >> 16);
            s[i] = (uint8_t)(k % 2 ? r >> 9 : r >> 10 & 1 ? 0xff : 0);
        }
        int at = k % 5, w = k % 85, g = k >> 1 & 1, full = k % 11 == 0;
        memcpy(o2, o, 90); memcpy(s2, s, 90); memset(v, 1, 90); memset(v2, 1, 90);
        assert(row_look(n + at, o + at, s + at, w, full) == row_look_c(n + at, o + at, s + at, w, full));
        row_shows(v + at, n + at, o + at, s + at, w, g, full);
        row_shows_c(v2 + at, n + at, o + at, s + at, w, g, full);
        row_took(n + at, o + at, s + at, w, g, full);
        row_took_c(n + at, o2 + at, s2 + at, w, g, full);
        assert(!memcmp(v, v2, 90) && !memcmp(o, o2, 90) && !memcmp(s, s2, 90));
    }
}
static void t_modes(void)
{
    start(0, 0, 0);
    ctl.settle = CTRL_SETTLE_GREY4;             /* (the end of this test changes it) */
    sim.c.push = 0;                             /* (t_push has that) */
    upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, 0);
    drain();
    /* black/white to black/white: A2 */
    fill(0, 0, 8, 8, 0);
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    drain();
    assert(sent(EPD_CW_A2) == 1);
    /* to a grey: not A2, not DU */
    fill(0, 0, 8, 8, 0x60);
    upd(0, 0, 8, 8, EPD_WAVE_CLEAN, 0, 0);
    drain();
    /* from a grey to black: DU */
    fill(0, 0, 8, 8, 0);
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    drain();
    assert(sent(EPD_CW_DU) == 1);
    fill(0, 0, 8, 8, 0x60);
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);       /* a grey asked quickly: four greys, the calm way */
    drain();
    assert(sent(EPD_CW_GC4) == 1 && showed(0, 0) == 0x50);
    /* a2=any: from that grey too, but only where a clean-up can push what it leaves */
    ctl.a2_any = 1;
    fill(0, 0, 8, 8, 0);
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    drain();
    assert(sent(EPD_CW_A2) == 1 && sent(EPD_CW_DU) == 2);
    fill(0, 0, 8, 8, 0x60);
    upd(0, 0, 8, 8, EPD_WAVE_CLEAN, 0, 0);
    drain();
    sim.c.push = 1;
    fill(0, 0, 8, 8, 0);
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    drain();
    assert(sent(EPD_CW_A2) == 2 && sent(EPD_CW_DU) == 2);
    sim.c.push = 0;
    ctl.a2_any = 0;
    fill(0, 0, 8, 8, 0x60);
    upd(0, 0, 8, 8, EPD_WAVE_CLEAN, 0, 0);
    drain();
    /* a clean-up of what moved goes in four greys, without the sixteen-grey drive; a full refresh shows all sixteen */
    fill(16, 0, 8, 8, 0x30);
    upd(16, 0, 8, 8, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);
    drain();
    assert(sent(EPD_CW_GC4) == 2 && showed(16, 0) == 0x50);
    upd(16, 0, 8, 8, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);       /* unchanged: nothing sent */
    assert(!ctl.nf && !ctl.nq);
    upd(0, 0, W, H, EPD_WAVE_CLEAN, EPD_FULL_ALL, 0);
    drain();
    assert(showed(16, 0) == 0x30 && showed(0, 0) == 0x60);
    check_panel();
    ctl.settle = CTRL_SETTLE_CLEAN;
    fill(16, 0, 8, 8, 0x20);
    unsigned long gc16 = sent(EPD_CW_GC16);
    upd(16, 0, 8, 8, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);
    drain();
    assert(sent(EPD_CW_GC16) == gc16 + 1 && showed(16, 0) == 0x20);
    /* a flash of what needs one: no record here, so what changed */
    fill(16, 0, 8, 8, 0x90);
    upd(16, 0, 8, 8, EPD_WAVE_CLEAN, EPD_FULL_CHANGED, 0);
    drain();
    check_panel();
    end();
}

static void t_fallback(void)
{
    static const unsigned has[] = { 1u << EPD_CW_GC16, 1u << EPD_CW_GC16 | 1u << EPD_CW_DU, 1u << EPD_CW_GC16 | 1u << EPD_CW_A2 };
    for (int k = 0; k < 3; k++) {
        start(has[k], 0, 0);
        assert(!(be->caps.waves >> EPD_WAVE_GREY4 & 1));
        upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, 0);
        drain();
        fill(0, 0, 8, 8, 0);
        upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
        drain();
        fill(0, 0, 8, 8, 0x40);
        upd(0, 0, 8, 8, EPD_WAVE_GREY4, 0, EPD_UPD_SETTLE);
        drain();
        fill(0, 0, 8, 8, 0xf0);
        upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);   /* from a grey: A2 cannot */
        drain();
        check_panel();
        assert(sent(EPD_CW_GC4) == 0 && sent(EPD_CW_A2) == (k == 2) && sent(EPD_CW_DU) == (k == 1 ? 2 : 0));
        end();
    }
}

static void t_busy(void)
{
    start(0, 0, 0);
    upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, 0);
    drain();
    sim.busy = 1;
    fill(0, 0, 8, 8, 0);
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    assert(!ctl.nf && ctl.nq == 1 && !be->ops->failed(be) && be->ops->timeout(be, sim.t) > 0);
    step(5);
    assert(ctl.nq == 1);
    sim.busy = 0;
    step(5);
    drain();
    check_panel();
    assert(showed(0, 0) == 0);
    end();
}

/* a controller that fails: off, said, tried again at a bounded rate, then everything painted */
static void t_failure(int stall)
{
    start(0, 0, 0);
    upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, 0);
    drain();
    fill(0, 0, 8, 8, 0);
    if (stall) sim.stall = 1; else sim.fail_submit = EIO;
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    if (stall) {
        step(CTRL_STALL_MS - 1);
        assert(!be->ops->failed(be));
        step(2);
    }
    assert(be->ops->failed(be) && !sim.powered);
    sim.stall = sim.fail_submit = 0;
    sim.fail_open = EIO;
    unsigned long opens = sim.opens;
    for (int i = 0; i < 6000; i++) {            /* ten minutes */
        step(100);
        upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    }
    assert(sim.opens - opens <= 16 && sim.opens - opens >= 8 && !sim.powered && !ctl.nq && !be->ops->lost(be));
    sim.fail_open = 0;
    step(CTRL_RETRY_MAX_MS);
    assert(!be->ops->failed(be) && sim.powered);
    assert(be->ops->lost(be) && !be->ops->lost(be));
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    assert(ctl.f[0].a.w == W);                  /* all of it, cleanly */
    drain();
    check_panel();
    assert(showed(0, 0) == 0);
    end();
}

/* a controller that does not open: failed, retried; one of another size: refused */
static void t_open(void)
{
    epd_ctrl *c = epd_sim_init(&sim, W, H);
    sim.fail_open = ENODEV;
    memset(pic, 0xff, sizeof pic);
    be = epd_be_ctrl_open(&ctl, c, W, H, 0);
    assert(be && be->ops->failed(be));
    be->ops->set_content(be, &pic[0][0], W);
    upd(0, 0, 8, 8, EPD_WAVE_FAST, 0, 0);
    assert(!ctl.nq);
    sim.fail_open = 0;
    step(CTRL_RETRY_MS);
    assert(!be->ops->failed(be) && be->ops->lost(be) && be->caps.max_running == 16);
    end();
    c = epd_sim_init(&sim, W, H);
    assert(!epd_be_ctrl_open(&ctl, c, W, H + 8, 0) && !sim.powered);
    epd_sim_free(&sim);
}

/* motion, then its clean-up: what moved is pushed, at rest only; pushes are
 * paid back after balance= of them and at sleep; without the capability, or
 * with a kernel that refuses, the picture still comes out right */
static void t_push(void)
{
    start(0, 0, 0);
    drain();
    ctl.balance = 3;
    for (int i = 0; i < 6; i++) {
        /* a black block moving, then standing */
        memset(pic, 0xff, sizeof pic);
        for (int y = 8; y < 24; y++) memset(&pic[y][8 + 8 * i], 0, 8);
        upd(0, 0, W, H, EPD_WAVE_FAST, 0, 0);
        upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);  /* (while the motion runs: it waits) */
        drain();
    }
    /* due, but only once nothing was turned for a while; what comes first starts the wait again */
    assert(sim.pushed > 0 && !sim.bad && ctl.pushes == 6 && ctl.balance_due == 1 && !sim.repaid);
    unsigned long sent = sim.submits;
    int left = be->ops->timeout(be, sim.t);
    assert(left > 0 && left <= CTRL_BALANCE_REST_MS);
    step(CTRL_BALANCE_REST_MS - 100);
    fill(100, 80, 8, 8, 0x00);
    upd(100, 80, 8, 8, EPD_WAVE_FAST, 0, 0);
    drain();
    step(CTRL_BALANCE_REST_MS - 100);
    assert(sim.submits == sent + 1 && ctl.balance_due == 1);
    step(be->ops->timeout(be, sim.t));
    assert(sim.submits == sent + 2 && !ctl.balance_due && !ctl.pushes);
    drain();
    assert(be->ops->timeout(be, sim.t) < 0);
    check_panel();
    /* without any rest: after four times as many */
    for (int i = 0; i < 12; i++) {
        fill(40, 40, 16, 16, i & 1 ? 0xff : 0x00);
        upd(40, 40, 16, 16, EPD_WAVE_FAST, 0, 0);
        upd(40, 40, 16, 16, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);
        drain();
        assert(ctl.pushes == (i < 11 ? i + 1 : 0));
    }
    check_panel();
    /* a flash of an area (a window went: no EPD_UPD_SETTLE) cleans too, on its own and
     * where it takes in a clean-up that waits */
    for (int waits = 0; waits < 2; waits++) {
        ctl.balance = 100;
        fill(40, 40, 16, 16, waits ? 0xff : 0x00);
        upd(40, 40, 16, 16, EPD_WAVE_FAST, 0, 0);
        if (waits) upd(40, 40, 16, 16, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);
        unsigned long had = sim.pushed;
        upd(32, 32, 32, 32, EPD_WAVE_CLEAN, EPD_FULL_CHANGED, 0);
        drain();
        assert(sim.pushed >= had + 16 * 16 && !sim.bad);
        check_panel();
    }
    /* pushed to black, then made white by a clean update: owed, and paid at sleep */
    ctl.balance = 100;
    fill(100, 40, 16, 16, 0x00);
    upd(100, 40, 16, 16, EPD_WAVE_FAST, 0, 0);
    upd(100, 40, 16, 16, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);
    drain();
    fill(100, 40, 16, 16, 0xff);
    upd(100, 40, 16, 16, EPD_WAVE_CLEAN, 0, 0);
    drain();
    unsigned long before = sim.repaid;
    assert(ctl.pushes);
    be->ops->sleep(be, 1);
    assert(!ctl.pushes && sim.repaid >= before + 16 * 16);
    check_panel();
    check_panel();
    end();

    for (int refuses = 0; refuses < 2; refuses++) {
        start(0, 0, 0);
        drain();
        sim.c.push = refuses;                       /* (refuses: claims it, then says EOPNOTSUPP) */
        if (refuses) sim.no_push = 1;
        memset(pic, 0xff, sizeof pic);
        for (int y = 8; y < 24; y++) memset(&pic[y][8], 0, 8);
        upd(0, 0, W, H, EPD_WAVE_FAST, 0, 0);
        upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, EPD_UPD_SETTLE);
        drain();
        assert(!sim.pushed && !sim.bad && !*ctl.why && !sim.c.push);
        check_panel();
        end();
    }
}

static void t_sleep(void)
{
    start(0, 1, 0);
    upd(0, 0, W, H, EPD_WAVE_CLEAN, 0, 0);
    fill(0, 0, 8, 8, 0);
    upd(0, 0, 8, 8, EPD_WAVE_CLEAN, 0, EPD_UPD_SLEEP);
    be->ops->sleep(be, 1);
    assert(!ctl.nq && !ctl.nf && showed(0, 0) == 0);
    end();
}

static void t_random(int flip, int running, uint32_t seed)
{
    start(0, running, flip);
    srand(seed);
    for (int i = 0; i < 4000; i++) {
        int x = (int)((unsigned)rand() % W), y = (int)((unsigned)rand() % H);
        int w = 1 + (int)((unsigned)rand() % 48), h = 1 + (int)((unsigned)rand() % 48);
        if (w > W - x) w = W - x;
        if (h > H - y) h = H - y;
        int k = (int)((unsigned)rand() % 4);
        fill(x, y, w, h, k == 0 ? 0 : k == 1 ? 0xff : (int)((unsigned)rand() % 16) * 17);
        upd(x, y, w, h, (int)((unsigned)rand() % EPD_WAVES), (unsigned)rand() % 32 ? 0 : EPD_FULL_ALL, (unsigned)rand() & EPD_UPD_SETTLE);
        if ((unsigned)rand() % 3 == 0) step((int)((unsigned)rand() % 400));
        assert(sim.running <= sim.c.max_running);
    }
    drain();
    check_panel();
    /* what the back end believes is the picture, but for the clean-ups' four greys */
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            assert((ctl.asked[y * W + x] >> 4) == (pic[y][x] >> 4));
            assert(ctl.shown[y * W + x] == ctl.asked[y * W + x] || ctl.shown[y * W + x] == ctrl_grey4(ctl.asked[y * W + x]));
        }
    upd(0, 0, W, H, EPD_WAVE_CLEAN, EPD_FULL_ALL, 0);
    drain();
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) assert(showed(flip ? W - 1 - x : x, flip ? H - 1 - y : y) == (pic[y][x] & 0xf0));
    end();
}

int main(void)
{
    t_first_is_full();
    t_overlap();
    t_limits();
    t_rows();
    rgb = 1;
    t_modes();
    rgb = 0;
    t_modes();
    t_fallback();
    t_busy();
    t_failure(0);
    t_failure(1);
    t_open();
    t_push();
    t_sleep();
    for (rgb = 0; rgb < 2; rgb++) {
        for (uint32_t s = 1; s <= 6; s++) t_random((int)(s & 1), s <= 2 ? 1 : s <= 4 ? 4 : 0, s);
    }
    printf("epd-ctrl: ok (the controller back end on the simulated controller)\n");
    return 0;
}
