/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-ctrl-sim: a simulated display controller, with a real one's limits: a few
 * updates at once, an update waits while an earlier one over its pixels runs.
 *
 * It keeps what the panel would show apart from what the controller believes
 * it shows, as a real one does: a partial update drives only what differs from
 * the belief, and records it as reached even where the mode cannot take a pixel
 * there (A2 from a grey, DU to a grey). So wrong modes show in the end.
 *
 * Time: its own (sim->t, ms; the test advances it), or the machine's
 * (sim->real = 1). Header only. */
#ifndef EPD_CTRL_SIM_H
#define EPD_CTRL_SIM_H
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "epd-ctrl.h"

#define SIM_UPDS 128

typedef struct {
    epd_ctrl c;
    int w, h;                           /* set before open (sim_init) */
    int rgb;                            /* a driver that takes XRGB8888 only (set before open) */
    uint8_t *panel, *belief;            /* 8 bit, 16 levels in the high nibble */
    uint8_t *last;                      /* the content submitted, as the driver's copy of it */
    int8_t *rec;                        /* push: bit 0 moved, the rest pushes to white minus to black */
    unsigned long pushed, repaid;       /* pixels */
    struct sim_upd { epd_area a; int wave, full, running; uint64_t cookie; int64_t end; uint8_t *px; } u[SIM_UPDS];
    int n, running, peak;
    int64_t t;
    int real;
    int powered;
    /* faults: fail the next submits / opens with this errno; stall: nothing finishes any more */
    int fail_submit, fail_open, stall, busy, no_push;
    unsigned long opens, closes, submits, bad;  /* bad: a submit no controller takes */
} epd_sim;

static inline int64_t sim_now(epd_ctrl *c)
{
    epd_sim *s = (epd_sim *)c;
    if (!s->real) return s->t;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int sim_overlap(epd_area a, epd_area b) { return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h; }

/* start what may run */
static void sim_start(epd_sim *s)
{
    for (int i = 0; i < s->n && s->running < s->c.max_running; i++) {
        struct sim_upd *u = &s->u[i];
        if (u->running) continue;
        int ok = 1;
        for (int j = 0; j < i && ok; j++) ok = !sim_overlap(u->a, s->u[j].a);
        if (!ok) continue;
        u->running = 1;
        u->end = sim_now(&s->c) + s->c.ms[u->wave];
        if (++s->running > s->peak) s->peak = s->running;
    }
}

/* what a finished update did to the panel */
static void sim_drive(epd_sim *s, const struct sim_upd *u)
{
    for (int y = 0; y < u->a.h; y++)
        for (int x = 0; x < u->a.w; x++) {
            size_t o = (size_t)(u->a.y + y) * s->w + u->a.x + x;
            uint8_t to = u->px[(size_t)y * u->a.w + x] & 0xf0, was = s->belief[o] & 0xf0;
            if (!u->full && to == was) continue;
            int bw = to == 0 || to == 0xf0;
            if (u->wave == EPD_CW_A2) { if (bw && (was == 0 || was == 0xf0)) s->panel[o] = to; }
            else if (u->wave == EPD_CW_DU) { if (bw) s->panel[o] = to; }
            else if (u->wave == EPD_CW_GC4) s->panel[o] = (uint8_t)(((to + 40) / 80 * 80) & 0xf0);
            else s->panel[o] = to;
            s->belief[o] = to;
        }
}

static int sim_events(epd_ctrl *c, epd_ctrl_done *out, int n)
{
    epd_sim *s = (epd_sim *)c;
    if (!s->powered) return -ENODEV;
    int k = 0;
    int64_t now = sim_now(c);
    for (int i = 0; i < s->n && k < n && !s->stall; i++) {
        struct sim_upd *u = &s->u[i];
        if (!u->running || u->end > now) continue;
        sim_drive(s, u);
        out[k++] = (epd_ctrl_done){ u->cookie, 0 };
        free(u->px);
        memmove(u, u + 1, (size_t)(--s->n - i) * sizeof *u);
        s->running--;
        i--;
        sim_start(s);
    }
    return k;
}

/* the driver's counting (mxc_epdc_push_pixel), its limit 8 */
static void sim_note(epd_sim *s, epd_area a, const uint8_t *px, int wave, int full, unsigned flags)
{
    for (int y = 0; y < a.h; y++)
        for (int x = 0; x < a.w; x++) {
            size_t o = (size_t)(a.y + y) * s->w + a.x + x;
            uint8_t v = px[(size_t)y * a.w + x] & 0xf0;
            if (v != s->last[o]) {
                if (full || wave == EPD_CW_GC16 || flags & EPD_CTRL_PUSH) s->rec[o] &= ~1;
                else s->rec[o] |= 1;
                s->last[o] = v;
            }
            if (!flags) continue;
            int moved = s->rec[o] & 1, net = s->rec[o] >> 1, dir = v ? 1 : -1;
            if (v != 0 && v != 0xf0) {
                if (flags & EPD_CTRL_PUSH) s->rec[o] = (int8_t)(net * 2);
                continue;
            }
            if (flags & EPD_CTRL_BALANCE) {
                if (net * dir >= 0) continue;
                s->repaid++;
            } else {
                if (!moved) continue;
                moved = 0;
                if (abs(net + dir) > 8) { s->rec[o] = (int8_t)(net * 2); continue; }
                s->pushed++;
            }
            s->rec[o] = (int8_t)((net + dir) * 2 + moved);
            s->belief[o] = v ? 0 : 0xf0;
        }
}

static int sim_submit(epd_ctrl *c, epd_area a, int wave, int full, uint64_t cookie, unsigned flags)
{
    epd_sim *s = (epd_sim *)c;
    if (s->fail_submit) return -s->fail_submit;
    if (s->busy) return -EBUSY;
    if (!s->powered || a.x < 0 || a.y < 0 || a.w <= 0 || a.h <= 0 || a.x + a.w > s->w || a.y + a.h > s->h ||
        wave < 0 || wave >= EPD_CW_N || !(c->waves >> wave & 1)) { s->bad++; return -EINVAL; }
    if (flags && (!c->push || s->no_push)) return -EOPNOTSUPP;
    if (s->n == SIM_UPDS || (flags && s->n)) return -EBUSY;
    struct sim_upd *u = &s->u[s->n];
    *u = (struct sim_upd){ .a = a, .wave = wave, .full = full, .cookie = cookie, .px = malloc((size_t)a.w * a.h) };
    if (!u->px) return -ENOMEM;
    for (int y = 0; y < a.h; y++)                   /* (copied now, as the driver does) */
        for (int x = 0; x < a.w; x++) u->px[(size_t)y * a.w + x] = c->fb[((size_t)(a.y + y) * c->fb_stride + a.x + x) * c->fb_cpp];
    sim_note(s, a, u->px, wave, full, flags);
    s->n++;
    s->submits++;
    sim_start(s);
    return 0;
}

static void sim_close(epd_ctrl *c)
{
    epd_sim *s = (epd_sim *)c;
    for (int i = 0; i < s->n; i++) free(s->u[i].px);
    s->n = s->running = 0;
    s->powered = 0;
    s->closes++;
}

static int sim_open(epd_ctrl *c)
{
    epd_sim *s = (epd_sim *)c;
    s->opens++;
    if (s->fail_open) return -s->fail_open;
    size_t n = (size_t)s->w * s->h;
    if (!c->fb) {
        c->fb_cpp = s->rgb ? 4 : 1;
        c->fb = calloc(n, c->fb_cpp);
        s->panel = malloc(n);
        s->belief = malloc(n);
        s->last = malloc(n);
        s->rec = malloc(n);
        if (!c->fb || !s->panel || !s->belief || !s->last || !s->rec) return -ENOMEM;
        memset(s->panel, 0x80, n);                  /* (whatever was there) */
        memset(s->belief, 0xf0, n);
    }
    memset(s->last, 0xf0, (size_t)s->w * s->h);
    memset(s->rec, 0, (size_t)s->w * s->h);          /* (lost with the power) */
    c->width = s->w; c->height = s->h; c->fb_stride = s->w;
    s->powered = 1;
    return 0;
}

static void sim_wait(epd_ctrl *c, int ms)
{
    epd_sim *s = (epd_sim *)c;
    if (s->real) usleep((useconds_t)ms * 1000);
    else s->t += ms;
}
static int sim_fd(epd_ctrl *c) { (void)c; return -1; }

static inline void epd_sim_free(epd_sim *s)
{
    sim_close(&s->c);
    free(s->c.fb); free(s->panel); free(s->belief); free(s->last); free(s->rec);
    s->c.fb = NULL; s->panel = s->belief = s->last = NULL; s->rec = NULL;
}

/* all modes, the times of a 6" panel's */
static inline epd_ctrl *epd_sim_init(epd_sim *s, int w, int h)
{
    memset(s, 0, sizeof *s);
    s->w = w; s->h = h;
    s->c = (epd_ctrl){ .name = "sim", .waves = 1u << EPD_CW_DU | 1u << EPD_CW_A2 | 1u << EPD_CW_GC4 | 1u << EPD_CW_GC16,
                       .max_running = 16, .push = 1, .ms = { 270, 130, 300, 540 }, .open = sim_open, .close = sim_close,
                       .submit = sim_submit, .events = sim_events, .wait = sim_wait, .fd = sim_fd, .now = sim_now };
    return &s->c;
}
#endif
