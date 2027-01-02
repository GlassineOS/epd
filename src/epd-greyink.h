/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-greyink — live pen ink in greys (ink_grey): a pixel driven toward black for a few
 * frames from where it is and then left alone rests at a grey. Frames from white by level are
 * the own curve's (epd-melt.h, photo-measured at 24 C; MODELLED here: not measured for pen
 * pieces, other temperatures, or a second drive on a grey). Shared by the engine (the table of
 * EPD_GREYINK), the brush (the levels it writes) and the tests. One-way: it only darkens. */
#ifndef EPD_GREYINK_H
#define EPD_GREYINK_H

#include <stdio.h>
#include "epd-melt.h"

#define EPD_GI_MIN 6            /* the darkest grey (EPD_MELT_NMAX frames); 0 = black takes the A2's frames */

/* the frames from white to a level this mode lands on (0: not one of them). a2: the A2's frames */
static inline int epd_gi_n(int level, int a2)
{
    switch (level) {
    case 26: return 2;
    case 22: return 3;
    case 16: return 4;
    case 14: return 5;
    case 10: return 6;
    case 8: return 7;
    case EPD_GI_MIN: return 8;
    case 0: return a2 > 8 ? a2 : 9;
    }
    return 0;
}

/* frames from white a pixel at this level has had, along the curve (0..8) */
static inline double epd_gi_had(int level)
{
    if (level >= 30) return 0;
    for (int i = 2; i < EPD_NCUR; i++) {
        const double *p = epd_cur_from_white[i - 1], *q = epd_cur_from_white[i];
        if (level >= q[1]) return p[0] + (q[0] - p[0]) * (p[1] - level) / (p[1] - q[1]);
    }
    return EPD_MELT_NMAX;
}

/* the black frames that take a pixel from level o to level t (0: this mode cannot: t is not
 * darker, or not one of its levels) */
static inline int epd_gi_frames(int o, int t, int a2)
{
    const int n = epd_gi_n(t, a2);
    if (!n || t >= o) return 0;
    const int k = n - (int)(epd_gi_had(o) + .5);
    return k < 1 ? 1 : k;
}
static inline int epd_gi_fits(int o, int t) { return epd_gi_frames(o, t, 0) > 0; }

/* the table, as a waveform's: nframes x 1024 phases [new * 32 + old], 1 = black; the last
 * frame holds (as the panel's waveforms end). malloc'd, NULL: no memory */
static inline uint8_t *epd_gi_table(int a2, int *nframes)
{
    const int nf = epd_gi_n(0, a2) + 1;
    uint8_t *f = (uint8_t *)calloc((size_t)nf, 1024);
    if (!f) return NULL;
    for (int t = 0; t < 32; t++)
        for (int o = 0; o < 32; o++)
            for (int k = epd_gi_frames(o, t, a2); k-- > 0;) f[(size_t)k * 1024 + (t << 5 | o)] = 1;
    *nframes = nf;
    return f;
}

/* a wanted darkness (0 white .. 255 black) -> the 8-bit grey to write: the nearest level's,
 * 255 = leave the paper white. The levels are ((grey >> 4) * 2), as epd_levels reads them */
static inline uint8_t epd_gi_grey(int dark)
{
    static const struct { uint8_t level, grey; } L[] = {
        { 30, 255 }, { 26, 221 }, { 22, 187 }, { 16, 136 }, { 14, 119 }, { 10, 85 }, { 8, 68 }, { 6, 51 }, { 0, 0 } };
    int best = 0, bd = 1 << 30;
    for (int i = 0; i < 9; i++) {
        int d = dark - (30 - L[i].level) * 255 / 30;
        d = d < 0 ? -d : d;
        if (d < bd) bd = d, best = i;
    }
    return L[best].grey;
}
#endif
