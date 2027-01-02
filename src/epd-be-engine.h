/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-be-engine: the Note Air's engine (epd-engine.c through epd-drm.c's stream)
 * as a back end (epd-backend.h). Header only, like the daemon's other helpers:
 * other repositories' host tests build the daemon from a fixed list of sources.
 *
 * The stream is opened and set up by the daemon, which also keeps the engine's
 * own settings and counters (they are no part of the boundary): this maps the
 * daemon's updates to the engine's. */
#ifndef EPD_BE_ENGINE_H
#define EPD_BE_ENGINE_H
#include "epd-backend.h"
#include "epd-drm.h"

typedef struct {
    epd_backend be;
    epd_stream *s;
    int a2;                     /* a2=on|off: DU updates as A2 where all black/white */
    const char *levels;         /* where close keeps the panel's levels (a reexec) */
} epd_be_engine;

static inline epd_stream *beng_s(epd_backend *b) { return ((epd_be_engine *)b)->s; }
static inline epd_rect beng_rect(epd_area a) { return (epd_rect){ a.x, a.y, a.w, a.h }; }

static void beng_set_content(epd_backend *b, const uint8_t *grey, int stride) { epd_stream_set_content(beng_s(b), grey, stride); }

static void beng_update(epd_backend *b, const epd_be_update *u)
{
    const epd_be_engine *e = (epd_be_engine *)b;
    const int melt = u->wave == EPD_WAVE_CLEAN && (u->flags & EPD_UPD_SETTLE) && __atomic_load_n(&epd_settle_melt, __ATOMIC_RELAXED);
    int rail_n = melt ? __atomic_load_n(&epd_melt_rail, __ATOMIC_RELAXED) : 0;      /* melt_rail: N frames into the own rail for black/white targets (0: the GC16's cells) */
    if (rail_n < 0) rail_n = 0;
    if (rail_n > 8) rail_n = 8;
    int mode = u->wave == EPD_WAVE_GREY4 ? EPD_DU4 : u->wave != EPD_WAVE_FAST ?
               (melt ? EPD_MODE_A2LEN(EPD_MELT, rail_n) | (u->flags & EPD_UPD_CALM ? EPD_MODE_DIRECT : 0) : EPD_GC16) :
               u->cut == EPD_CUT_DIRECT ? EPD_DU | EPD_MODE_DIRECT :
               e->a2 || u->cut ? EPD_MODE_A2LEN(EPD_A2_OR_DU, u->cut) : EPD_DU;
    if (u->wave == EPD_WAVE_FAST && (u->flags & EPD_UPD_GREYINK)) mode = EPD_GREYINK;
    /* EPD_FULL_CHANGED: a flash of just the pixels that need one (epd_submit full 2) */
    epd_rect r = beng_rect(u->a);
    int full = u->full == EPD_FULL_CHANGED ? 2 : u->full == EPD_FULL_ALL;
    if (rail_n && full == 0) full = 2;      /* (melt_rail: the stale pixels' rail frames, not only the changed ones') */
    if (full == 1 && (u->flags & EPD_UPD_SLEEP)) full = 3;
    if ((u->flags & EPD_UPD_WFLASH) && (full == 0 || full == 2)) full += EPD_FULL_WIN;   /* (dc_pay_flash) */
    if (u->flags & EPD_UPD_INK) epd_stream_submit_ink(e->s, r, mode, full);
    else if (u->flags & EPD_UPD_SETTLE) epd_stream_submit_runend(e->s, r, mode, full);     /* (a run's end, melt or GC16: run_end_preempt) */
    else epd_stream_submit(e->s, r, mode, full);
}

static int beng_free_ms(epd_backend *b, epd_area a) { return epd_stream_free_ms(beng_s(b), beng_rect(a)); }
static int beng_unclaimed(epd_backend *b, epd_area a) { return epd_stream_unclaimed(beng_s(b), beng_rect(a)); }
static void beng_set_temp(epd_backend *b, int c) { epd_stream_set_temp(beng_s(b), c); }
static void beng_set_cut(epd_backend *b, int n) { epd_stream_set_cut(beng_s(b), n); }
static void beng_keepalive(epd_backend *b, int ms) { epd_stream_keepalive(beng_s(b), ms); }
static void beng_sleep(epd_backend *b, int on) { epd_stream_park(beng_s(b), on); }
static int beng_lost(epd_backend *b) { return epd_stream_levels_lost(beng_s(b)); }
static const char *beng_failed(epd_backend *b) { return epd_stream_gpu_dead(beng_s(b)) ? "the GPU hung" : NULL; }
/* wait for the running updates, rails down, keep the levels */
static void beng_close(epd_backend *b)
{
    epd_be_engine *e = (epd_be_engine *)b;
    if (e->levels) epd_stream_save_levels(e->s, e->levels);
    epd_stream_close(e->s);
    e->s = NULL;
}

static const epd_be_ops beng_ops = {
    .set_content = beng_set_content, .update = beng_update, .free_ms = beng_free_ms, .unclaimed = beng_unclaimed,
    .set_temp = beng_set_temp, .set_cut = beng_set_cut, .keepalive = beng_keepalive, .sleep = beng_sleep,
    .lost = beng_lost, .failed = beng_failed, .close = beng_close,
};

/* the engine over an open stream */
static inline epd_backend *epd_be_engine_bind(epd_be_engine *e, epd_stream *s)
{
    e->s = s;
    e->be.ops = &beng_ops;
    e->be.caps = (epd_be_caps){ .name = "engine", .width = EPD_W, .height = EPD_H,
        .waves = 1u << EPD_WAVE_FAST | 1u << EPD_WAVE_GREY4 | 1u << EPD_WAVE_CLEAN,
        .features = EPD_CAP_CUT | EPD_CAP_PEN };
    return &e->be;
}
#endif
