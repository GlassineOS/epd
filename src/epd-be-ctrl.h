/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-be-ctrl: the back end for a panel with its own controller (epd-ctrl.h).
 *
 * The controller plays the waveforms. This decides what it gets, and when:
 * - an update over pixels still being driven waits here, not in the controller;
 *   updates that wait and overlap are one, and it reads the picture only when it
 *   is sent: the newest content wins (FR-010);
 * - the mode is chosen when it is sent, from what the pixels that change hold
 *   now: A2 only from black/white to black/white, DU only to black/white, and
 *   what the controller doesn't offer becomes the next calmer mode (FR-003);
 * - a clean-up of what stands in black and white goes in four greys, which the
 *   waveform drives straight there, without the sixteen-grey flash (settle=);
 * - fast modes stop short of black and white: a clean-up asks the controller
 *   to push what moved once more (EPD_CTRL_PUSH, where it can), and after
 *   every balance= pushes, and at sleep, to pay pushes back (EPD_CTRL_BALANCE;
 *   what shows the right colour by then). That takes the whole panel, so it
 *   waits until nobody turned a page for a while. The counting is the controller's;
 * - a controller that fails or stops answering is switched off, supplies
 *   included, and tried again after 1, 2, 4 ... 60 s; then everything is
 *   painted again (scenario 6). No record of single pixels is kept here (FR-004c).
 *
 * No pen, and nothing of the engine. Header only. */
#ifndef EPD_BE_CTRL_H
#define EPD_BE_CTRL_H
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "epd-backend.h"
#include "epd-ctrl.h"
#include "epd-ctrl-row.h"

#define CTRL_QUEUE 64
#define CTRL_FLIGHT 64
#define CTRL_STALL_MS 5000      /* an update without its event this long: the controller is gone */
#define CTRL_DRAIN_MS 3000      /* sleep and close wait this long for what is queued */
#define CTRL_RETRY_MS 1000
#define CTRL_RETRY_MAX_MS 60000
#define CTRL_BALANCE_EVERY 16   /* pushes between two balancing updates, unless balance= says */
#define CTRL_BALANCE_REST_MS 4000       /* a balancing update waits for this long without any other: what comes meanwhile waits for it */
#define CTRL_BALANCE_LATE 4     /* but no longer than this many times balance= pushes */

enum { CTRL_SETTLE_GREY4, CTRL_SETTLE_CLEAN };

typedef struct {
    epd_backend be;
    epd_ctrl *c;
    const uint8_t *content;             /* the picture to show (8 bit, the daemon's) */
    int stride;
    uint8_t *asked;                     /* the content each pixel was last sent with */
    uint8_t *shown;                     /* what that put on the panel (asked, or a coarser grey) */
    int flip;                           /* the panel is mounted the other way round: turn by 180 degrees */
    int settle;                         /* CTRL_SETTLE_*: how a clean-up of black and white goes */
    int a2_any;                         /* a2=any: A2 also over what stands in greys. Faster than DU by half; what it
                                         * leaves there the clean-up behind it pushes, so only where the controller can */
    int balance;                        /* pushes between balancing updates; 0: CTRL_BALANCE_EVERY, < 0: none */
    int pushes, balance_due;            /* (due: 2 = now, 1 = after a rest) */
    int64_t rest_from;                  /* the last update came or ended */
    struct { epd_area a; int wave, full; unsigned flags; } q[CTRL_QUEUE];
    int nq;
    struct { epd_area a; uint64_t cookie; int64_t start; int ms; } f[CTRL_FLIGHT];
    int nf;
    uint64_t cookie;
    int busy;                           /* the controller said EBUSY */
    int hold;                           /* the panel keeps what it shows: no picture of the desktop yet */
    int fresh;                          /* nothing is known of the panel: the next update is all of it */
    int lost;
    char why[96];                       /* failed: why ("" fine) */
    int64_t retry_at;
    int retry_ms;
    unsigned long sent[EPD_CW_N], merged, failures;
} epd_be_ctrl;

static inline int ctrl_overlap(epd_area a, epd_area b)
{
    return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
}
static inline epd_area ctrl_union(epd_area a, epd_area b)
{
    int x0 = a.x < b.x ? a.x : b.x, y0 = a.y < b.y ? a.y : b.y;
    int x1 = a.x + a.w > b.x + b.w ? a.x + a.w : b.x + b.w, y1 = a.y + a.h > b.y + b.h ? a.y + a.h : b.y + b.h;
    return (epd_area){ x0, y0, x1 - x0, y1 - y0 };
}

/* what the controller offers (known once it is open) */
static void ctrl_caps(epd_be_ctrl *e)
{
    e->be.caps.waves = 1u << EPD_WAVE_FAST | 1u << EPD_WAVE_CLEAN | (e->c->waves >> EPD_CW_GC4 & 1 ? 1u << EPD_WAVE_GREY4 : 0);
    e->be.caps.max_running = e->c->max_running;
}

static void ctrl_fail(epd_be_ctrl *e, const char *what, int err)
{
    if (*e->why) return;
    snprintf(e->why, sizeof e->why, "%s: %s", what, strerror(err < 0 ? -err : err));
    e->failures++;
    e->c->close(e->c);                  /* (never left powered) */
    e->nq = e->nf = e->busy = e->pushes = e->balance_due = 0;     /* (the counts went with the power) */
    if (!e->retry_ms) e->retry_ms = CTRL_RETRY_MS;
    e->retry_at = e->c->now(e->c) + e->retry_ms;
    fprintf(stderr, "glassine-epdd-desktop: %s: the panel failed (%s): off, trying again in %d s\n", e->c->name, e->why, e->retry_ms / 1000);
}

/* what an update of a changes, and what modes can take it there */
typedef struct { int any, to_bw, from_bw; } ctrl_look;

static ctrl_look ctrl_scan(const epd_be_ctrl *e, epd_area a, int full)
{
    const int w = e->be.caps.width;
    unsigned r = 0;
    /* (all three seen: the rest can add nothing) */
    for (int y = a.y; y < a.y + a.h && r != (ROW_ANY | ROW_TO_GREY | ROW_FROM_GREY); y++)
        r |= row_look(e->content + (size_t)y * e->stride + a.x, e->asked + (size_t)y * w + a.x, e->shown + (size_t)y * w + a.x, a.w, full);
    return (ctrl_look){ !!(r & ROW_ANY), !(r & ROW_TO_GREY), !(r & ROW_FROM_GREY) };
}

/* the controller's mode for a wanted one */
static int ctrl_mode(const epd_be_ctrl *e, int wave, unsigned flags, ctrl_look l)
{
    const unsigned has = e->c->waves;
    if (wave == EPD_WAVE_FAST) {
        if (has >> EPD_CW_A2 & 1 && l.to_bw && (l.from_bw || (e->a2_any && e->c->push))) return EPD_CW_A2;
        if (has >> EPD_CW_DU & 1 && l.to_bw) return EPD_CW_DU;
        wave = EPD_WAVE_GREY4;
        if (!(has >> EPD_CW_GC4 & 1) || e->settle != CTRL_SETTLE_GREY4) wave = EPD_WAVE_CLEAN;
    } else if (wave == EPD_WAVE_CLEAN && flags & EPD_UPD_SETTLE && e->settle == CTRL_SETTLE_GREY4) {
        wave = EPD_WAVE_GREY4;
    }
    if (wave == EPD_WAVE_GREY4 && has >> EPD_CW_GC4 & 1) return EPD_CW_GC4;
    return EPD_CW_GC16;
}

/* n greys into the framebuffer from panel pixel x, y on (turned, where the panel is) */
static void ctrl_put(epd_be_ctrl *e, int x, int y, const uint8_t *v, int n)
{
    const int w = e->be.caps.width, h = e->be.caps.height, flip = e->flip;
    size_t at = (size_t)(flip ? h - 1 - y : y) * e->c->fb_stride + (flip ? w - 1 - x : x);
    int i = 0;
    if (e->c->fb_cpp == 1) {
        uint8_t *fb = e->c->fb + at;
        if (!flip) { memcpy(fb, v, n); return; }
        for (; i + 8 <= n; i += 8) {
            uint64_t p;
            memcpy(&p, v + i, 8);
            p = __builtin_bswap64(p);
            memcpy(fb - i - 7, &p, 8);
        }
        for (; i < n; i++) fb[-i] = v[i];
        return;
    }
    uint32_t *fb = (uint32_t *)(void *)e->c->fb + at;
    for (; i < n; i++) fb[flip ? -i : i] = v[i] * 0x010101u;
}

/* a's pixels into the framebuffer as mode shows them */
static void ctrl_fill(epd_be_ctrl *e, epd_area a, int mode, int full)
{
    const int w = e->be.caps.width;
    uint8_t v[256];
    for (int y = a.y; y < a.y + a.h; y++) {
        const uint8_t *n = e->content + (size_t)y * e->stride + a.x;
        const uint8_t *o = e->asked + (size_t)y * w + a.x, *s = e->shown + (size_t)y * w + a.x;
        for (int x = 0, k; x < a.w; x += k) {
            k = a.w - x < (int)sizeof v ? a.w - x : (int)sizeof v;
            row_shows(v, n + x, o + x, s + x, k, mode == EPD_CW_GC4, full);
            ctrl_put(e, a.x + x, y, v, k);
        }
    }
}

/* the controller took them: what each pixel was asked for and shows now */
static void ctrl_took(epd_be_ctrl *e, epd_area a, int mode, int full)
{
    const int w = e->be.caps.width;
    for (int y = a.y; y < a.y + a.h; y++)
        row_took(e->content + (size_t)y * e->stride + a.x, e->asked + (size_t)y * w + a.x, e->shown + (size_t)y * w + a.x, a.w, mode == EPD_CW_GC4, full);
}

/* one submitted: keep its area until its event */
static void ctrl_flight(epd_be_ctrl *e, epd_area a, int mode)
{
    e->f[e->nf].a = a;
    e->f[e->nf].cookie = e->cookie;
    e->f[e->nf].start = e->c->now(e->c);
    e->f[e->nf++].ms = e->c->ms[mode];
    e->sent[mode]++;
}

/* pay pushes back, all over the panel as it shows: only at rest, nothing else to do */
static void ctrl_balance(epd_be_ctrl *e)
{
    const int w = e->be.caps.width, h = e->be.caps.height;
    int mode = e->settle == CTRL_SETTLE_GREY4 && e->c->waves >> EPD_CW_GC4 & 1 ? EPD_CW_GC4 : EPD_CW_GC16;
    for (int y = 0; y < h; y++) ctrl_put(e, 0, y, e->shown + (size_t)y * w, w);
    int r = e->c->submit(e->c, (epd_area){ 0, 0, w, h }, mode, 0, ++e->cookie, EPD_CTRL_BALANCE);
    if (r == -EBUSY) { e->busy = 1; return; }
    if (r == -EOPNOTSUPP) e->c->push = 0;
    else if (r) { ctrl_fail(e, "submit", r); return; }
    else ctrl_flight(e, (epd_area){ 0, 0, w, h }, mode);
    e->pushes = e->balance_due = 0;
}

/* send what can go now, oldest first */
static void ctrl_pump(epd_be_ctrl *e)
{
    int max = e->c->max_running < 1 ? 1 : e->c->max_running > CTRL_FLIGHT ? CTRL_FLIGHT : e->c->max_running;
    for (int i = 0; i < e->nq && !*e->why && e->nf < max && !e->busy;) {
        epd_area a = e->q[i].a;
        int taken = 0;
        for (int k = 0; k < e->nf && !taken; k++) taken = ctrl_overlap(a, e->f[k].a);
        if (taken) { i++; continue; }
        int full = e->q[i].full == EPD_FULL_ALL;
        unsigned push = e->c->push && !full && e->q[i].wave == EPD_WAVE_CLEAN ? EPD_CTRL_PUSH : 0;    /* (every clean-up, a window's flash too: it drives only what changes) */
        if (push && e->nf) { i++; continue; }           /* (waits for rest) */
        ctrl_look l = ctrl_scan(e, a, full);
        if (l.any || push) {                            /* (what moved may be all there already) */
            int mode = ctrl_mode(e, e->q[i].wave, e->q[i].flags, l);
            ctrl_fill(e, a, mode, full);
            epd_area d = a;
            if (e->flip) { d.x = e->be.caps.width - a.x - a.w; d.y = e->be.caps.height - a.y - a.h; }
            int r = e->c->submit(e->c, d, mode, full, ++e->cookie, push);
            if (r == -EBUSY) { e->busy = 1; return; }
            if (r == -EOPNOTSUPP && push) { e->c->push = 0; continue; }
            if (r) { ctrl_fail(e, "submit", r); return; }
            ctrl_took(e, a, mode, full);
            ctrl_flight(e, a, mode);
            const int every = e->balance ? e->balance : CTRL_BALANCE_EVERY;
            if (push && e->balance >= 0 && ++e->pushes >= every) e->balance_due = e->pushes >= every * CTRL_BALANCE_LATE ? 2 : 1;
        }
        memmove(&e->q[i], &e->q[i + 1], (size_t)(--e->nq - i) * sizeof e->q[0]);
    }
    if (e->balance_due && !e->nq && !e->nf && !e->busy && !*e->why &&
        (e->balance_due > 1 || e->c->now(e->c) - e->rest_from >= CTRL_BALANCE_REST_MS)) ctrl_balance(e);
}

/* an update joins the queue: whatever waits and overlaps it becomes part of it */
static void ctrl_queue(epd_be_ctrl *e, epd_area a, int wave, int full, unsigned flags)
{
    int at = -1;
    e->rest_from = e->c->now(e->c);
    for (int i = 0; i < e->nq;) {
        /* (a full queue: the newest gives its place) */
        if (!ctrl_overlap(a, e->q[i].a) && !(e->nq == CTRL_QUEUE && i == e->nq - 1)) { i++; continue; }
        a = ctrl_union(a, e->q[i].a);
        if (e->q[i].wave > wave) wave = e->q[i].wave;
        if (e->q[i].full == EPD_FULL_ALL) full = EPD_FULL_ALL;
        /* (calm only if all of it may be) */
        flags = (flags & e->q[i].flags & (EPD_UPD_SETTLE | EPD_UPD_CALM)) | ((flags | e->q[i].flags) & ~(unsigned)(EPD_UPD_SETTLE | EPD_UPD_CALM));
        memmove(&e->q[i], &e->q[i + 1], (size_t)(--e->nq - i) * sizeof e->q[0]);
        if (at < 0 || i < at) at = i;           /* (the oldest one's place) */
        e->merged++;
        i = 0;                                  /* (the larger rectangle may meet others) */
    }
    if (at < 0 || at > e->nq) at = e->nq;
    memmove(&e->q[at + 1], &e->q[at], (size_t)(e->nq - at) * sizeof e->q[0]);
    e->q[at].a = a; e->q[at].wave = wave; e->q[at].full = full; e->q[at].flags = flags;
    e->nq++;
}

static void ctrl_set_content(epd_backend *b, const uint8_t *grey, int stride)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    e->content = grey;
    e->stride = stride;
}

static void ctrl_update(epd_backend *b, const epd_be_update *u)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    epd_area a = u->a;
    if (a.x < 0) { a.w += a.x; a.x = 0; }
    if (a.y < 0) { a.h += a.y; a.y = 0; }
    if (a.w > b->caps.width - a.x) a.w = b->caps.width - a.x;
    if (a.h > b->caps.height - a.y) a.h = b->caps.height - a.y;
    if (a.w <= 0 || a.h <= 0 || *e->why || !e->content || e->hold) return;     /* (failed: all of it is painted after the retry) */
    /* a flash of what needs one: this back end has no record of that, so what changed (the refresher's full refresh clears ghosts) */
    int wave = u->wave, full = u->full == EPD_FULL_ALL ? EPD_FULL_ALL : EPD_FULL_NONE;
    unsigned flags = u->flags;
    if (e->fresh) {
        e->fresh = 0;
        a = (epd_area){ 0, 0, b->caps.width, b->caps.height };
        wave = EPD_WAVE_CLEAN; full = EPD_FULL_ALL; flags &= ~(unsigned)EPD_UPD_SETTLE;
    }
    ctrl_queue(e, a, wave, full, flags);
    ctrl_pump(e);
}

/* events, the watchdog, the retry */
static void ctrl_dispatch_at(epd_be_ctrl *e, int64_t now)
{
    if (*e->why) {
        if (now < e->retry_at) return;
        int r = e->c->open(e->c);
        if (!r && (e->c->width != e->be.caps.width || e->c->height != e->be.caps.height)) r = -EINVAL;
        if (r) {
            e->c->close(e->c);
            e->retry_ms = e->retry_ms * 2 > CTRL_RETRY_MAX_MS ? CTRL_RETRY_MAX_MS : e->retry_ms * 2;
            e->retry_at = now + e->retry_ms;
            return;
        }
        fprintf(stderr, "glassine-epdd-desktop: %s: the panel answers again\n", e->c->name);
        *e->why = 0;
        ctrl_caps(e);
        e->lost = e->fresh = 1;
        return;
    }
    epd_ctrl_done d[16];
    int n;
    while ((n = e->c->events(e->c, d, 16)) > 0) {
        for (int k = 0; k < n; k++) {
            if (d[k].status) { ctrl_fail(e, "update", d[k].status); return; }
            for (int i = 0; i < e->nf; i++)
                if (e->f[i].cookie == d[k].cookie) {
                    memmove(&e->f[i], &e->f[i + 1], (size_t)(--e->nf - i) * sizeof e->f[0]);
                    e->rest_from = now;
                    e->retry_ms = 0;            /* (it works: the next failure starts at 1 s again) */
                    break;
                }
        }
        e->busy = 0;
        if (n < 16) break;
    }
    if (n < 0) { ctrl_fail(e, "events", n); return; }
    for (int i = 0; i < e->nf; i++)
        if (now - e->f[i].start >= CTRL_STALL_MS) { ctrl_fail(e, "no answer", ETIMEDOUT); return; }
    if (e->busy && !e->nf) e->busy = 0;
    ctrl_pump(e);
}

static int ctrl_free_ms(epd_backend *b, epd_area a)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    int64_t now = e->c->now(e->c), end = now;
    for (int i = 0; i < e->nf; i++)
        if (ctrl_overlap(a, e->f[i].a)) {
            int64_t t = e->f[i].start + e->f[i].ms;
            if (t < now + 1) t = now + 1;       /* (late: not free yet) */
            if (t > end) end = t;
        }
    for (int i = 0; i < e->nq; i++)
        if (ctrl_overlap(a, e->q[i].a)) end += e->c->ms[EPD_CW_DU];
    return (int)(end - now);
}
static int ctrl_unclaimed(epd_backend *b, epd_area a)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    for (int i = 0; i < e->nq; i++)
        if (ctrl_overlap(a, e->q[i].a)) return 1;
    return 0;
}
static void ctrl_drain(epd_be_ctrl *e)
{
    int64_t end = e->c->now(e->c) + CTRL_DRAIN_MS;
    while ((e->nq || e->nf) && !*e->why && e->c->now(e->c) < end) {
        e->c->wait(e->c, 20);
        ctrl_dispatch_at(e, e->c->now(e->c));
    }
}
static void ctrl_nothing(epd_backend *b, int v) { (void)b; (void)v; }  /* (the kernel has the temperature; no cut, no link) */
static void ctrl_sleep(epd_backend *b, int on)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    if (!on) return;
    ctrl_drain(e);
    if (e->pushes && !*e->why && e->c->push) {      /* (nobody is watching: a good moment) */
        e->balance_due = 2;
        ctrl_pump(e);
        ctrl_drain(e);
    }
}
static int ctrl_lost(epd_backend *b)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    int l = e->lost;
    e->lost = 0;
    return l;
}
static const char *ctrl_failed(epd_backend *b)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    return *e->why ? e->why : NULL;
}
static int ctrl_fd(epd_backend *b)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    return *e->why ? -1 : e->c->fd(e->c);
}
static void ctrl_dispatch(epd_backend *b, int64_t now) { ctrl_dispatch_at((epd_be_ctrl *)b, now); }
static int ctrl_timeout(epd_backend *b, int64_t now)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    if (*e->why) return e->retry_at > now ? (int)(e->retry_at - now) : 0;
    if (e->busy) return 5;
    int64_t t = -1;
    for (int i = 0; i < e->nf; i++) {
        /* with a descriptor the event wakes the loop: only the watchdog */
        int64_t due = e->f[i].start + (e->c->fd(e->c) < 0 ? e->f[i].ms : CTRL_STALL_MS) - now;
        if (due < 1) due = e->c->fd(e->c) < 0 ? 5 : 1;
        if (t < 0 || due < t) t = due;
    }
    if (e->balance_due && !e->nq && !e->nf) {
        t = e->rest_from + CTRL_BALANCE_REST_MS - now;
        if (t < 1) t = 1;
    }
    return (int)t;
}
static void ctrl_close(epd_backend *b)
{
    epd_be_ctrl *e = (epd_be_ctrl *)b;
    ctrl_drain(e);
    if (!*e->why) e->c->close(e->c);
    free(e->asked);
    free(e->shown);
    e->asked = e->shown = NULL;
}

static const epd_be_ops ctrl_ops = {
    .set_content = ctrl_set_content, .update = ctrl_update, .free_ms = ctrl_free_ms, .unclaimed = ctrl_unclaimed,
    .set_temp = ctrl_nothing, .set_cut = ctrl_nothing, .keepalive = ctrl_nothing, .sleep = ctrl_sleep,
    .lost = ctrl_lost, .failed = ctrl_failed, .fd = ctrl_fd, .dispatch = ctrl_dispatch, .timeout = ctrl_timeout,
    .close = ctrl_close,
};

/* open controller c, a panel of w x h by the device's settings, as a back end.
 * NULL (and a message) if it says it drives another size. One that does not
 * open is a failed back end, tried again like one that fails later (scenario 6) */
static inline epd_backend *epd_be_ctrl_open(epd_be_ctrl *e, epd_ctrl *c, int w, int h, int flip)
{
    int settle = e->settle, a2_any = e->a2_any, balance = e->balance;      /* (settings: kept) */
    memset(e, 0, sizeof *e);
    e->settle = settle;
    e->a2_any = a2_any;
    e->balance = balance;
    e->c = c;
    e->flip = flip;
    e->be.ops = &ctrl_ops;
    e->be.caps = (epd_be_caps){ .name = c->name, .width = w, .height = h };
    e->asked = malloc((size_t)w * h);
    e->shown = malloc((size_t)w * h);
    if (!e->asked || !e->shown) { free(e->asked); free(e->shown); return NULL; }
    memset(e->asked, 0xff, (size_t)w * h);
    memset(e->shown, 0xff, (size_t)w * h);
    e->fresh = 1;
    int r = c->open(c);
    if (r) ctrl_fail(e, "open", r);
    else if (c->width != w || c->height != h) {
        fprintf(stderr, "glassine-epdd-desktop: %s: the settings name a panel of %dx%d, the controller drives %dx%d\n",
                c->name, w, h, c->width, c->height);
        ctrl_close(&e->be);
        return NULL;
    } else ctrl_caps(e);
    return &e->be;
}
#endif
