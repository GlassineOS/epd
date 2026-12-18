/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-penstyle: the user's default pen ink (epd-penstyle.h) */
#include "epd-penstyle.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float clampf(float v, float lo, float hi) { return !(v >= lo) ? lo : v > hi ? hi : v; }

void ps_init(ps_style *s)
{
    *s = (ps_style){ 0, PS_PEN, 0.8f, 0.5f, 0.35f, 45 };
}

/* the value of whole-word key in cmd (word starts at the line's start, after
 * blanks or after '@'), NULL if absent; the last one wins */
static const char *word(const char *cmd, const char *key)
{
    size_t n = strlen(key);
    const char *hit = NULL;
    for (const char *p = cmd; (p = strstr(p, key)); p += n) {
        if (p[n] != '=') continue;
        if (p != cmd && p[-1] != ' ' && p[-1] != '\t' && p[-1] != '\n' && p[-1] != '@') continue;
        hit = p + n + 1;
    }
    return hit;
}

static int num(const char *v, float lo, float hi, float *out)
{
    char *e;
    float f = strtof(v, &e);
    if (e == v || !(f == f)) return 0;
    *out = clampf(f, lo, hi);
    return 1;
}

int ps_apply(ps_style *s, const char *cmd)
{
    ps_style o = *s;
    const char *v;
    float f;
    if ((v = word(cmd, "pen"))) {
        if (!strncmp(v, "pen", 3)) { s->active = 1; s->kind = PS_PEN; }
        else if (!strncmp(v, "brush", 5)) { s->active = 1; s->kind = PS_BRUSH; }
        else if (!strncmp(v, "calligraphy", 11)) { s->active = 1; s->kind = PS_CALLIGRAPHY; }
        else if (!strncmp(v, "default", 7)) s->active = 0;
    }
    if ((v = word(cmd, "pen_width")) && num(v, 0.3f, 3, &f)) s->width_mm = f;
    if ((v = word(cmd, "pen_soft")) && num(v, 0, 100, &f)) s->soft = f / 100;
    if ((v = word(cmd, "pen_nib")) && num(v, 10, 100, &f)) s->nib = f / 100;
    if ((v = word(cmd, "pen_angle")) && num(v, 0, 180, &f)) s->angle = f;
    return memcmp(&o, s, sizeof o) != 0;
}

/* the same turn as sway's panel_angle (glassine-ink-area.c): layout angle (clockwise, y down)
 * through the rotation, then portrait -> panel buffer (bx = PW-1-py, by = px) */
static float panel_angle_cw(float deg, int rot)
{
    double a = deg * M_PI / 180, x = cos(a), y = sin(a), px, py;
    switch (rot) {
    case 270: px = y; py = -x; break;
    case 90: px = -y; py = x; break;
    case 180: px = -x; py = -y; break;
    default: px = x; py = y;
    }
    return (float)(atan2(px, -py) * 180 / M_PI);
}
float ps_panel_angle(float deg_ccw, int rot) { return panel_angle_cw(-deg_ccw, rot); }

void ps_build(const ps_style *s, float ppmm, int rot, ps_brush *o)
{
    memset(o, 0, sizeof *o);
    float W = clampf(s->width_mm * ppmm, 2, 60);        /* diameter at full pressure, px */
    o->exp = 1;
    epdb_desc_default(&o->desc);
    switch (s->kind) {
    case PS_BRUSH: {
        /* a soft round dab, close together, each a part of full ink; light pressure = thinner and lighter */
        epdb_desc *d = &o->desc;
        o->custom = 1;
        o->dmin = clampf(W * 0.35f, 1.5f, W);
        o->dmax = W;
        d->hardness = 1 - 0.85f * clampf(s->soft, 0, 1);
        d->spacing = 0.12f;
        d->opacity = 115;                   /* ~45 % a dab: the dabs build up to a full core and a graded edge */
        d->curves_present = 1 << NB_CURVE_P_OPACITY;
        for (int i = 0; i < 16; i++)        /* 35 % at a touch, full from 60 % pressure */
            d->curve[NB_CURVE_P_OPACITY][i] = (uint8_t)lrintf(255 * clampf(0.35f + 0.65f * (i / 15.0f) / 0.6f, 0, 1));
        break;
    }
    case PS_CALLIGRAPHY: {
        /* a flat nib: an ellipse with a fixed slope on the page; the line is thick across the nib, thin along it */
        epdb_desc *d = &o->desc;
        float e = clampf(s->nib, 0.1f, 1);
        o->custom = 1;
        o->dmin = W * 0.8f;
        o->dmax = W;
        d->elongation = e;
        d->angle_mode = NB_ANG_FIXED;
        d->angle_deg = ps_panel_angle(s->angle, rot);
        d->spacing = clampf(0.2f * e, 0.04f, 0.25f);
        break;
    }
    default:                                            /* the built-in disc, at this width (3:7 as the default) */
        o->dmin = clampf(W * 3 / 7, 1, W);
        o->dmax = W;
    }
}
