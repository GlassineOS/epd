/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-penstyle: the user's default pen ink (glassine-settings > Pen).
 * The pen preview's brush when neither the app (glassine_ink_v1 brush) nor
 * its eink.conf line (brush=) names one. Four eink.conf globals, each read
 * from any "@key=value ..." line or control line, a missing one keeps its value:
 *
 *   pen=pen|brush|calligraphy|default   the kind; "default" (and no pen= at all) = the built-in
 *                                       brush (a hard disc, 3-7 px), nothing below applies
 *   pen_width=MM                        diameter at full pressure, mm (0.3 .. 3)
 *   pen_soft=PCT                        brush: edge falloff, 0 hard .. 100 soft
 *   pen_nib=PCT                         calligraphy: nib thickness / nib width, 10 .. 100
 *   pen_angle=DEG                       calligraphy: the nib's slope on the page, degrees
 *                                       counter-clockwise from horizontal (0 .. 180, default 45)
 *
 * The page's orientation: a nib angle is on the page, so it turns with the screen
 * (rot = the output rotation, 0/90/180/270, as /run/glassine-rotation). */
#ifndef EPD_PENSTYLE_H
#define EPD_PENSTYLE_H
#include "epd-brush.h"

enum { PS_PEN, PS_BRUSH, PS_CALLIGRAPHY };

typedef struct {
    int active;                 /* pen= named a kind (else: the built-in default) */
    int kind;
    float width_mm, soft, nib, angle;   /* soft, nib: 0..1; angle: degrees */
} ps_style;

void ps_init(ps_style *s);      /* inactive, with the page's defaults (pen, 0.8 mm, soft 0.5, nib 0.35, 45 deg) */
/* read the keys above from cmd (a line of "key=value" words, whole words only);
 * returns 1 when the style changed */
int ps_apply(ps_style *s, const char *cmd);

typedef struct {
    int custom;                 /* 0: the plain disc (epdb_disc) at dmin..dmax; 1: desc */
    float dmin, dmax, exp;      /* the line's diameter range in panel px, pressure exponent */
    epdb_desc desc;             /* custom only */
} ps_brush;

/* the brush for s on a panel of px_per_mm, the output turned by rot */
void ps_build(const ps_style *s, float px_per_mm, int rot, ps_brush *out);
/* a page angle (degrees, y up, counter-clockwise) in panel buffer degrees (what epdb_desc.angle_deg means) */
float ps_panel_angle(float deg_ccw, int rot);

#endif
