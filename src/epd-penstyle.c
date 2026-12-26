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
    *s = (ps_style){ 0, PS_PEN, 0.8f, 0.5f, 0.35f, 45, 1 };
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
        else if (!strncmp(v, "charcoal", 8)) { s->active = 1; s->kind = PS_CHARCOAL; }
        else if (!strncmp(v, "calligraphy", 11)) { s->active = 1; s->kind = PS_CALLIGRAPHY; }
        else if (!strncmp(v, "default", 7)) s->active = 0;
    }
    if ((v = word(cmd, "pen_width")) && num(v, 0.3f, 3, &f)) s->width_mm = f;
    if ((v = word(cmd, "pen_soft")) && num(v, 0, 100, &f)) s->soft = f / 100;
    if ((v = word(cmd, "pen_density")) && num(v, 20, 100, &f)) s->density = f / 100;
    if ((v = word(cmd, "pen_nib")) && num(v, 10, 100, &f)) s->nib = f / 100;
    if ((v = word(cmd, "pen_angle")) && num(v, 0, 180, &f)) s->angle = f;
    return memcmp(&o, s, sizeof o) != 0;
}

static float edge(float r, float soft)
{
    float rc = 1 - 0.85f * soft;
    return r <= rc ? 1 : r >= 1 ? 0 : (1 - r) / (1 - rc);
}

/* pd for a target density at the centre of a line: the dabs that lay over a point there are the ones whose centre is
 * within +-1 mask radius along the line, one every 2 * spacing radii; the point is at mask offset u from each, ink with
 * probability pd * edge(|u|); the union is 1 - prod(1 - pd edge). Solved by bisection */
float ps_grain_pd(float density, float soft, float spacing)
{
    if (density >= 0.999f) return 1;
    float lo = 0, hi = 1;
    int n = (int)(1 / spacing + 0.5f);
    for (int it = 0; it < 30; it++) {
        float pd = (lo + hi) / 2, none = 1;
        for (int i = 0; i < n; i++) {
            float u = fabsf((i + 0.5f) / n * 2 - 1);
            none *= 1 - pd * edge(u, soft);
        }
        if (1 - none < density) lo = pd; else hi = pd;
    }
    return (lo + hi) / 2;
}

void ps_grain(uint8_t *out, int S, int V, float pd, float soft)
{
    uint32_t x = PS_GRAIN_SEED;
    for (int v = 0; v < V; v++)
        for (int j = 0; j < S; j++)
            for (int i = 0; i < S; i++) {
                float u = (i + 0.5f) / S * 2 - 1, w = (j + 0.5f) / S * 2 - 1, r = sqrtf(u * u + w * w);
                x ^= x << 13; x ^= x >> 17; x ^= x << 5;
                float q = (x >> 8) * (1.0f / 16777216);
                out[((size_t)v * S + j) * S + i] = r < 1 && q < pd * edge(r, soft) ? 255 : 0;
            }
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
        /* a round, crisp dab that starts as a fine point: the taper (epdb_set_taper) is the hairs touching the paper,
         * the pressure the hairs bending; light pressure = a seventh of the width. Every dab is full ink: dabs darken
         * (the darkest wins, they never add up), so a part-opacity dab would leave the line grey, and a grey pen
         * line is dots on the panel (the preview is dithered) */
        epdb_desc *d = &o->desc;
        o->custom = 1;
        o->dmin = clampf(W / 7, 1.5f, W);
        o->dmax = W;
        d->hardness = 1;
        d->spacing = 0.1f;
        o->taper = PS_TAPER;
        break;
    }
    case PS_CHARCOAL: {
        /* grain: a mask of full-ink specks (255 or nothing), the edge's specks thinning out with the softness,
         * the body of the density chosen. light pressure = thinner (0.35) */
        epdb_desc *d = &o->desc;
        float sp = 0.2f, soft = clampf(s->soft, 0, 1);
        o->custom = 1;
        o->dmin = clampf(W * 0.35f, 1.5f, W);
        o->dmax = W;
        d->hardness = 1;
        d->spacing = sp;
        d->tip_size = PS_GRAIN_S;
        d->tip_variants = PS_GRAIN_V;
        d->tip = o->grain;
        ps_grain(o->grain, PS_GRAIN_S, PS_GRAIN_V, ps_grain_pd(clampf(s->density, 0.2f, 1), soft, sp), soft);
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
