/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-backend: the boundary between the panel daemon and what differs between
 * kinds of panel (specs/001-panel-back-ends). The daemon keeps one picture, what
 * the panel should show (8-bit grey, panel order), and says which area of it to
 * show how. A back end gets it onto its panel: the Note Air's engine
 * (epd-be-engine.h), a display controller (epd-be-ctrl.h).
 *
 * After its last update has finished the panel shows what the picture held,
 * or lost() says so and the area is painted again (FR-004). Voltages are no
 * part of this (FR-008). */
#ifndef EPD_BACKEND_H
#define EPD_BACKEND_H
#include <stdint.h>

typedef struct { int x, y, w, h; } epd_area;    /* panel pixels */

/* how an area is to be shown, from fastest to calmest */
enum { EPD_WAVE_FAST,           /* black and white, quickly */
       EPD_WAVE_GREY4,          /* four greys */
       EPD_WAVE_CLEAN,          /* all greys */
       EPD_WAVES };
enum { EPD_FULL_NONE,           /* what changed */
       EPD_FULL_ALL,            /* every pixel: the refresher's and sleep's */
       EPD_FULL_CHANGED };      /* a flash of the pixels that need one */
#define EPD_UPD_SETTLE  1       /* a clean-up of what stands in black and white: a calm one will do */
#define EPD_UPD_CALM    2       /* ... that never darkens a pixel below its grey */
#define EPD_UPD_INK     4       /* a piece of the pen's ink: goes first */
#define EPD_UPD_SLEEP   8       /* the sleep screen's full refresh */
#define EPD_UPD_WFLASH  16      /* a flash of the window being repainted */
#define EPD_UPD_GREYINK 32      /* a pen piece in greys (with EPD_UPD_INK): partial one-way drives, only darker */
#define EPD_CUT_DIRECT  16      /* cut: the direct black/white step (the policy's DU_DIRECT) */

typedef struct {
    epd_area a;
    int wave;                   /* EPD_WAVE_* */
    int cut;                    /* EPD_WAVE_FAST: frames it is cut to (0: not cut), or EPD_CUT_DIRECT */
    int full;                   /* EPD_FULL_* */
    unsigned flags;             /* EPD_UPD_* */
} epd_be_update;

/* features */
#define EPD_CAP_CUT     1       /* a fast drive can be cut short (and the record kept, FR-004b) */
#define EPD_CAP_PEN     2       /* updates are quick enough for direct pen ink */

/* what a back end can do; the daemon decides from this, never from a name */
typedef struct {
    const char *name;
    int width, height;          /* the panel */
    unsigned waves;             /* 1 << EPD_WAVE_* */
    unsigned features;          /* EPD_CAP_* */
    int max_running;            /* updates at once; 0: no limit */
} epd_be_caps;

typedef struct epd_backend epd_backend;
typedef struct {
    /* the picture every later update shows (kept by the daemon) */
    void (*set_content)(epd_backend *b, const uint8_t *grey, int stride);
    void (*update)(epd_backend *b, const epd_be_update *u);
    /* ms until an update of a could start */
    int (*free_ms)(epd_backend *b, epd_area a);
    /* 1: an update over a has not read the picture yet */
    int (*unclaimed)(epd_backend *b, epd_area a);
    void (*set_temp)(epd_backend *b, int celsius);
    void (*set_cut)(epd_backend *b, int frames);        /* EPD_CAP_CUT only */
    void (*keepalive)(epd_backend *b, int ms);
    void (*sleep)(epd_backend *b, int on);              /* 1: sleep or pause, 0: wake */
    /* 1, once: the panel may not show the picture; all of it has to be painted again */
    int (*lost)(epd_backend *b);
    /* NULL: fine; else why nothing is shown at the moment (FR: scenario 6) */
    const char *(*failed)(epd_backend *b);
    /* for the daemon's loop, all optional: a descriptor to poll (-1: none), what
     * arrived or became due, and the ms until dispatch wants to run again (-1) */
    int (*fd)(epd_backend *b);
    void (*dispatch)(epd_backend *b, int64_t now);
    int (*timeout)(epd_backend *b, int64_t now);
    void (*close)(epd_backend *b);
} epd_be_ops;

struct epd_backend {
    const epd_be_ops *ops;
    epd_be_caps caps;
};
#endif
