/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* stag-cpu.h — the stagger's lanes driven on the CPU alone, for the CPU
 * tests (epd-stagger-test part 1, epd-handover-test). Test code.
 *
 * The daemon runs the stagger's pass on the GPU, on the engine's D and T
 * (claim_state packed): a lane is armed in T, the pass takes its cold state
 * from D on its group's frame, steps it and writes D; an evict parks it and
 * its word acks; the takeover hands the levels back (T := D's level). Here
 * epd_stag_rows (the CPU reference) is the pass, and sc_store writes the
 * armed lanes' cold state back into D, as the GPU's pass does.
 *
 * sc_park: every lane parked, nothing loaded (cold, targets, ld zero).
 * sc_load: r's lanes not loaded yet taken from the engine at once (cold from
 * its state, hot from that; the target its level; ld 2): what an arm does on
 * the lane's group frame, a frame earlier (so a test can set up a state and
 * look at it before the first frame). The number taken.
 * sc_target: r's targets := levels (r.w apart; no request bits: loaded lanes
 * step toward them, parked ones stay parked).
 * sc_evict: r's loaded lanes evicted (EVICT and the word's next TOG in their
 * target bytes): each parks when its step is done, its word acks.
 * sc_parked: r's loaded lanes not parked yet.
 * sc_store: the loaded lanes' cold state into D (the GPU's write).
 * sc_takeover: sc_store, then the engine takes the loaded lanes back
 * (epd_stag_lane_takeover: T := D's level), every lane parked again. */
#ifndef STAG_CPU_H
#define STAG_CPU_H

#include <string.h>
#include "../epd-engine.h"
#include "../epd-stagger.h"

static epd_rect sc_clip(epd_rect r)
{
    if (r.x < 0) { r.w += r.x; r.x = 0; }
    if (r.y < 0) { r.h += r.y; r.y = 0; }
    if (r.x + r.w > EPD_W) r.w = EPD_W - r.x;
    if (r.y + r.h > EPD_H) r.h = EPD_H - r.y;
    if (r.w < 0) r.w = 0;
    if (r.h < 0) r.h = 0;
    return r;
}

static void sc_park(epd_stag *s)
{
    epd_stag_lanes_park(s);
    memset(s->cold, 0, (size_t)EPD_W * EPD_H * sizeof *s->cold);
    memset(s->tgt, 0, (size_t)EPD_W * EPD_H);
    memset(s->ld, 0, (size_t)EPD_W * EPD_H);
}

static long sc_load(epd_stag *s, const epd_engine *e, const epd_stag_par *p, epd_rect r)
{
    r = sc_clip(r);
    int keep = e->op_ready && e->op_r == p->R;
    long n = 0;
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            size_t i = (size_t)y * EPD_W + x;
            if (s->ld[i]) continue;
            int l = epd_px_level(e, i), dc = epd_px_dc(e, i);
            int op = keep ? epd_px_op(e, i) : l >= 30 ? p->R : p->R * l / 30;
            s->cold[i] = epd_stag_cold(l, op, epd_px_stale(e, i), dc);
            s->hot[i] = (uint16_t)epd_stag_hotbits(l, op, dc, p);
            s->tgt[i] = (uint8_t)l;
            s->ld[i] = 2;
            n++;
        }
    return n;
}

static void sc_target(epd_stag *s, epd_rect r, const uint8_t *levels)
{
    for (int y = 0; y < r.h; y++)
        memcpy(s->tgt + (size_t)(r.y + y) * EPD_W + r.x, levels + (size_t)y * r.w, (size_t)r.w);
}

static void sc_evict(epd_stag *s, epd_rect r)
{
    r = sc_clip(r);
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            size_t i = (size_t)y * EPD_W + x;
            if (!s->ld[i]) continue;
            int tog = (s->ack[(size_t)y * (EPD_W / 8) + x / 8] >> 1) & 1 ? 0 : EPD_PK_TOG;
            s->tgt[i] = (uint8_t)((s->tgt[i] & 31) | EPD_PK_EVICT | tog);
        }
}

static long sc_parked(const epd_stag *s, epd_rect r)
{
    long n = 0;
    r = sc_clip(r);
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            size_t i = (size_t)y * EPD_W + x;
            n += s->ld[i] && EPD_STAG_LV(s->hot[i]) != 3;
        }
    return n;
}

static void sc_store(const epd_stag *s, epd_engine *e)
{
    for (size_t i = 0; i < (size_t)EPD_W * EPD_H; i++)
        if (s->ld[i]) e->pk->D[epd_pk_at(i)] = s->cold[i];
}

static void sc_takeover(epd_stag *s, epd_engine *e)
{
    sc_store(s, e);
    for (size_t i = 0; i < (size_t)EPD_W * EPD_H; i++)       /* (T's request bits: the ones takeover clears) */
        if (s->ld[i]) e->pk->T[epd_pk_at(i)] = s->tgt[i];
    epd_stag_lane_takeover(e, (epd_rect){ 0, 0, EPD_W, EPD_H }, s->ld);
    epd_stag_lanes_park(s);
}

#endif
