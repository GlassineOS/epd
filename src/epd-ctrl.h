/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-ctrl: a display controller as the controller back end (epd-be-ctrl.h)
 * sees it: a framebuffer, "show this rectangle in this mode", and an event when
 * it is done. The i.MX EPDC is one (epd-ctrl-mxc.h), the simulated one for
 * tests another (epd-ctrl-sim.h). */
#ifndef EPD_CTRL_H
#define EPD_CTRL_H
#include <stdint.h>
#include "epd-backend.h"

/* the waveform modes a controller may offer */
enum { EPD_CW_DU,       /* from anything to black or white */
       EPD_CW_A2,       /* from black or white to black or white, the fastest */
       EPD_CW_GC4,      /* to four greys */
       EPD_CW_GC16,     /* to sixteen greys */
       EPD_CW_N };

/* flags of a submit, for a controller with push set (the i.MX driver's, epd-mxc-uapi.h): */
#define EPD_CTRL_PUSH 1         /* drive the black and white pixels that moved since their last full drive once more, from the other end */
#define EPD_CTRL_BALANCE 2      /* drive each black or white pixel pushed to the other side back by one step: nothing changes colour */

typedef struct { uint64_t cookie; int status; } epd_ctrl_done;     /* status 0, or -errno: the panel may not show it */

typedef struct epd_ctrl epd_ctrl;
struct epd_ctrl {
    /* set by open */
    const char *name;
    int width, height;
    unsigned waves;                     /* 1 << EPD_CW_* */
    int max_running;                    /* updates it drives at once */
    int push;                           /* takes EPD_CTRL_PUSH and EPD_CTRL_BALANCE, only while nothing runs */
    int ms[EPD_CW_N];                   /* about how long each takes */
    uint8_t *fb;                        /* the panel's size */
    int fb_stride;                      /* pixels a row */
    int fb_cpp;                         /* bytes a pixel: 1 grey, 4 XRGB8888 */

    /* (re)open: sets the above. 0 or -errno */
    int (*open)(epd_ctrl *c);
    /* everything off, the panel's supplies included; open may follow */
    void (*close)(epd_ctrl *c);
    /* show a of fb. full: drive every pixel, else what changed. 0, -EBUSY (try
     * again after events), -EOPNOTSUPP (the flags), else it failed */
    int (*submit)(epd_ctrl *c, epd_area a, int wave, int full, uint64_t cookie, unsigned flags);
    /* finished updates into out, at most n: how many, or -errno */
    int (*events)(epd_ctrl *c, epd_ctrl_done *out, int n);
    /* sleep until there may be events, at most ms */
    void (*wait)(epd_ctrl *c, int ms);
    int (*fd)(epd_ctrl *c);             /* readable when there are events; -1: none */
    int64_t (*now)(epd_ctrl *c);        /* monotonic ms */
};
#endif
