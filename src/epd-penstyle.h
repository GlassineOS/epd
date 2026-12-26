/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-penstyle: the user's default pen ink (glassine-settings > Pen).
 * The pen preview's brush when neither the app (glassine_ink_v1 brush) nor
 * its eink.conf line (brush=) names one. The eink.conf globals, each read
 * from any "@key=value ..." line or control line, a missing one keeps its value:
 *
 *   pen=pen|brush|charcoal|calligraphy|default
 *                                       the kind; "default" (and no pen= at all) = the built-in
 *                                       brush (a hard disc, 3-7 px), nothing below applies
 *   pen_width=MM                        diameter at full pressure, mm (0.3 .. 3)
 *   pen_soft=PCT                        charcoal: edge falloff, 0 hard .. 100 soft
 *   pen_density=PCT                     charcoal: the share of the body that is ink, 20 .. 100
 *   pen_nib=PCT                         calligraphy: nib thickness / nib width, 10 .. 100
 *   pen_angle=DEG                       calligraphy: the nib's slope on the page, degrees
 *                                       counter-clockwise from horizontal (0 .. 180, default 45)
 *
 * brush: a round, crisp dab; a stroke starts as a fine point that swells over PS_TAPER widths
 * of path (the preview cannot know where a stroke ends: it thins only as the pressure does; an
 * app that draws the finished stroke tapers the end too). charcoal: a mask of full-ink specks
 * (each 255 or 0: dabs darken, they never add up, and a grey would dither to a regular dot lattice)
 *
 * The page's orientation: a nib angle is on the page, so it turns with the screen
 * (rot = the output rotation, 0/90/180/270, as /run/glassine-rotation). */
#ifndef EPD_PENSTYLE_H
#define EPD_PENSTYLE_H
#include "epd-brush.h"

enum { PS_PEN, PS_BRUSH, PS_CALLIGRAPHY, PS_CHARCOAL };
#define PS_TAPER 2.5f           /* a brush stroke's taper, in widths of path, each end */
#define PS_GRAIN_S 32           /* charcoal's mask: PS_GRAIN_S^2 px, PS_GRAIN_V variants */
#define PS_GRAIN_V 8

typedef struct {
    int active;                 /* pen= named a kind (else: the built-in default) */
    int kind;
    float width_mm, soft, nib, angle;   /* soft, nib: 0..1; angle: degrees */
    float density;              /* charcoal: 0.2..1 */
} ps_style;

void ps_init(ps_style *s);      /* inactive, with the page's defaults (pen, 0.8 mm, soft 0.5, density 1, nib 0.35, 45 deg) */
/* read the keys above from cmd (a line of "key=value" words, whole words only);
 * returns 1 when the style changed */
int ps_apply(ps_style *s, const char *cmd);

typedef struct {
    int custom;                 /* 0: the plain disc (epdb_disc) at dmin..dmax; 1: desc */
    float dmin, dmax, exp;      /* the line's diameter range in panel px, pressure exponent */
    epdb_desc desc;             /* custom only */
    float taper;                /* the start taper in widths of dmax (epdb_set_taper), 0 none */
    uint8_t grain[PS_GRAIN_S * PS_GRAIN_S * PS_GRAIN_V];    /* desc.tip of charcoal */
} ps_brush;

/* charcoal's mask (S x S x V, each byte 255 or 0), as the painters of finished strokes make it:
 * xorshift32 seeded PS_GRAIN_SEED, one draw per pixel in row order, variant after variant; a pixel at
 * radius r (0..1 of the mask's half width) is ink with probability pd * edge(r), edge = 1 up to the
 * core radius 1 - 0.85 soft, then falling linearly to 0 at 1. pd is chosen so the union of the
 * dabs a line lays over a point at its centre (spacing, in diameters) is `density` ink */
#define PS_GRAIN_SEED 0x2545F491u
float ps_grain_pd(float density, float soft, float spacing);
void ps_grain(uint8_t *out, int S, int V, float pd, float soft);

/* the brush for s on a panel of px_per_mm, the output turned by rot */
void ps_build(const ps_style *s, float px_per_mm, int rot, ps_brush *out);
/* a page angle (degrees, y up, counter-clockwise) in panel buffer degrees (what epdb_desc.angle_deg means) */
float ps_panel_angle(float deg_ccw, int rot);

#endif
