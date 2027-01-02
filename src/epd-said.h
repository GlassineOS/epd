/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-said: what apps said their frames are (glassine_ink_surface_v1.set_content,
 * through sway's FRAME), for glassine-epdd-desktop: the newest said frame not yet
 * painted, its kind (CONTENT_*) and where it holds.
 * Said frames that meet there before a paint: the strongest stays (flash > page >
 * motion > ui), so a footer's ui frame doesn't undo the page's. A later frame
 * nobody said anything about, changing something there, takes it back: the burst
 * is then what the newest frame is. "hints=off" ignores them all.
 * A flash also keeps what its frames damaged: that area is flashed even where
 * nothing changed. Header only, so the host test (src/test/epd-said-test.c)
 * drives the very rules the daemon runs. */
#ifndef EPD_SAID_H
#define EPD_SAID_H
#include <string.h>
#include "epd-policy.h"

typedef struct {
    int off;                    /* hints=off */
    int kind;                   /* 0: nothing said */
    box b;                      /* where it holds (the app's surface) */
    box flash;                  /* CONTENT_FLASH: the damage of its frames, inside b */
    unsigned long n[6];         /* frames said, by kind (stats) */
} epd_said;

static inline int epd_said_rank(int kind) { return kind == CONTENT_FLASH ? 5 : kind == CONTENT_PAGE ? 4 : kind == CONTENT_FOLLOW ? 3 : kind == CONTENT_MOTION ? 2 : 1; }

static inline const char *epd_said_name(int kind)
{
    static const char *const n[] = { "nothing", "page", "motion", "flash", "ui", "follow" };
    return n[kind];
}

/* a control line (the FIFO's, eink.conf's) */
static inline void epd_said_cmd(epd_said *s, const char *cmd)
{
    if (strstr(cmd, "hints=on")) s->off = 0;
    if (strstr(cmd, "hints=off")) { s->off = 1; s->kind = 0; }
}

/* a frame at its arrival: kind (0: nothing said) over hr, its damage r[n] */
static inline void epd_said_frame(epd_said *s, int kind, box hr, const box *r, int n)
{
    if (s->off) return;
    if (kind < CONTENT_PAGE || kind > CONTENT_FOLLOW) {
        for (int k = 0; k < n && s->kind; k++)
            if (!box_empty(box_clip(r[k], s->b))) s->kind = 0;
        return;
    }
    s->n[kind]++;
    int meets = s->kind && !box_empty(box_clip(hr, s->b));
    box dmg = {0};
    for (int k = 0; k < n; k++) dmg = box_union(dmg, box_clip(r[k], hr));
    if (!meets || s->kind != CONTENT_FLASH) s->flash = (box){0};
    if (kind == CONTENT_FLASH) s->flash = box_union(s->flash, dmg);
    if (meets && epd_said_rank(s->kind) > epd_said_rank(kind)) s->b = box_union(hr, s->b);
    else { s->kind = kind; s->b = hr; }
}

/* what holds at b (0: nothing) */
static inline int epd_said_at(const epd_said *s, box b) { return s->kind && !box_empty(box_clip(b, s->b)) ? s->kind : 0; }

/* the flash's area if one is said and a read of r[n] takes some of it, else empty */
static inline box epd_said_flash(const epd_said *s, const box *r, int n)
{
    if (s->kind == CONTENT_FLASH)
        for (int k = 0; k < n; k++)
            if (!box_empty(box_clip(r[k], s->flash))) return s->flash;
    return (box){0};
}

/* a burst is painted (or void): the next frames say for themselves. A flash
 * whose area is still held back (held[n]) waits for that read */
static inline void epd_said_painted(epd_said *s, const box *held, int n)
{
    if (box_empty(epd_said_flash(s, held, n))) s->kind = 0;
}
#endif
