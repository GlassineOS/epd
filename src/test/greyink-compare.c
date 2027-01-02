/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* live stroke against the app's final one, today's black dots and the greys of ink_grey, for
 * the app's pencils (its paper.c; not part of run.sh: it needs the drawing app's sources):
 *   cc -O2 -I. -ID test/greyink-compare.c epd-brush.c D/paper.c -lm   (D: draw/src)
 * MODELLED: a level's darkness is linear in the level, a live grey rests on the level written,
 * the final picture is cut to the panel's 16 levels. Darkness 0 white .. 255 black.
 * peak: the darkest row's mean; rows: rows of mean darkness > 8; total: all ink, live / final;
 * off: rms difference after a 5x5 blur, where either has ink */
#include "epd-brush.h"
#include "epd-greyink.h"
#include "paper.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define W 512
#define H 160

static uint8_t fin[W * H], live[W * H], thr[64 * 64], gi[256];
static float bf[W * H], bl[W * H];

static void to_panel(uint8_t *p)        /* grey -> the darkness its level shows */
{
    for (int i = 0; i < W * H; i++) p[i] = (uint8_t)((30 - (p[i] >> 4) * 2) * 255 / 30);
}
static void blur(const uint8_t *in, float *out)
{
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            float s = 0;
            int n = 0;
            for (int j = -2; j <= 2; j++)
                for (int i = -2; i <= 2; i++)
                    if (x + i >= 0 && y + j >= 0 && x + i < W && y + j < H) s += in[(y + j) * W + x + i], n++;
            out[y * W + x] = s / n;
        }
}
typedef struct { double peak, total, off; int rows; } tone;
static tone measure(const uint8_t *p, const uint8_t *ref)
{
    tone t = { 0 };
    double e = 0, a = 0, b = 0;
    long n = 0;
    blur(p, bl); blur(ref, bf);
    for (int y = 0; y < H; y++) {
        double r = 0;
        for (int x = 40; x < 470; x++) {
            int i = y * W + x;
            r += p[i]; a += p[i]; b += ref[i];
            if (bl[i] > 2 || bf[i] > 2) e += (bl[i] - bf[i]) * (bl[i] - bf[i]), n++;
        }
        r /= 430;
        if (r > t.peak) t.peak = r;
        t.rows += r > 8;
    }
    t.total = b ? 100 * a / b : 0;
    t.off = n ? sqrt(e / n) : 0;
    return t;
}

int main(void)
{
    sheet *s = sheet_new(W, H);
    static uint8_t g[8 + 512 * 512];
    memcpy(g, "EPGR\1\0\0\2", 8);
    sheet_grain(s, g + 8);
    char err[99] = "";
    epd_brush *gb = epdb_load_grain(g, sizeof g, err, sizeof err);
    int gs;
    const uint8_t *gr = epdb_grain(gb, &gs);
    srand(3);
    for (int i = 0; i < 4096; i++) thr[i] = (uint8_t)(rand() % 255);
    for (int d = 0; d < 256; d++) gi[d] = epd_gi_grey(d);
    const pencil *P[] = { &PENCIL_4H, &PENCIL_2B, &CHARCOAL };
    printf("tool tilt press | final: peak rows | dots: peak rows total  off | greys: peak rows total  off\n");
    for (int k = 0; k < 3; k++)
        for (int ti = 0; ti < 2; ti++)
            for (int pi = 0; pi < 3; pi++) {
                float tilt = ti ? 50 : 0, pr = (float[]){ .3f, .5f, .8f }[pi];
                uint8_t m[64 * 64], op[16];
                float rate;
                int limit;
                float D = pencil_stamp(s, P[k], tilt, m, 64, op, &rate, &limit);
                epdb_desc d;
                epdb_desc_default(&d);
                d.tip = m; d.tip_size = 64; d.tip_variants = 1; d.spacing = ti ? .12f : .3f; d.angle_mode = NB_ANG_TILT;
                memcpy(d.curve[NB_CURVE_P_OPACITY], op, 16);
                d.curves_present = 1 << NB_CURVE_P_OPACITY;
                if (rate > 0) { d.build = (uint8_t)fminf(255, rate * 8 + .5f); d.build_max = (uint8_t)limit; }
                static uint8_t f[NB_MAXFILE], tt[NB_TONE];
                pencil_tone(s, P[k], tilt, tt);
                if (!getenv("NO_TONE")) d.tone = tt;
                epd_brush *b = epdb_load(f, epdb_encode(&d, f), err, sizeof err);
                tone r[2], tf = { 0 };
                for (int greys = 0; greys < 2; greys++) {
                    static uint16_t acc[W * H];
                    memset(acc, 0, sizeof acc);
                    memset(live, 255, sizeof live);
                    epdb_target t = { .grey = live, .w = W, .h = H, .stride = W, .thresh = greys ? NULL : thr, .tw = 64, .th = 64,
                                      .grain = gr, .gsize = gs, .acc = acc, .greys = greys ? gi : NULL };
                    epdb_stroke st;
                    epdb_point q = { 20, 80, pr, 0, tilt, 1, 0 };
                    epdb_stroke_begin(&st, &q, 7);
                    pen_point a = { 20, 80, pr, 0, tilt };
                    pencil_begin(s, P[k], a);
                    for (int x = 24; x <= 490; x += 4) {
                        q.x = x; q.t += .003; a.x = x;
                        epdb_segment(b, D, D, 1, &st, &q, &t, 0);
                        pencil_move(s, P[k], a);
                    }
                    sheet_shade(s, (box){ 0, 0, W, H }, fin, W);
                    sheet_undo(s);
                    to_panel(fin); to_panel(live);
                    r[greys] = measure(live, fin);
                    tf = measure(fin, fin);
                }
                if (getenv("ROWS")) {
                    for (int o = 0; o < 2; o++) {
                        printf("%s", o ? "  live " : "  final");
                        for (int y = 60; y < 100; y++) {
                            double v = 0;
                            for (int x = 40; x < 470; x++) v += (o ? live : fin)[y * W + x];
                            printf(" %.0f", v / 430);
                        }
                        puts("");
                    }
                }
                printf("%-4s %4.0f  %.1f  |       %5.1f %4d |      %5.1f %4d %4.0f%% %5.1f |       %5.1f %4d %4.0f%% %5.1f\n", k == 2 ? "Coal" : k ? "2B" : "4H", tilt, pr,
                       tf.peak, tf.rows, r[0].peak, r[0].rows, r[0].total, r[0].off, r[1].peak, r[1].rows, r[1].total, r[1].off);
                epdb_unref(b);
            }
    return 0;
}
