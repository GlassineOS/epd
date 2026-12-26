/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* host test of epd-penstyle.c (the user's default pen ink): the eink.conf keys, the brush each
 * kind builds, and what epdb_segment draws with it, in every direction on the page.
 * PENSTYLE_DUMP=FILE.pgm also writes the sheet of strokes (columns: pen, brush, calligraphy, charcoal; rows: seven directions) */
#include "../epd-penstyle.h"
#include "../epd-dither.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define W 700
#define H 760
static uint8_t grey[W * H];
static uint32_t xrgb[W * H];
static int fails;
static uint8_t dith[64][64];       /* the engine's blue-noise threshold map, as the panel's pen goes out as DU */
static int use_dither = 1;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define GRAIN_FNV 0xc45e9a2cu
#define GRAIN_INK 819
#define NEAR(a, b, e) (fabsf((a) - (b)) <= (e))

static void clear(void)
{
    memset(grey, 255, sizeof grey);
    for (int i = 0; i < W * H; i++) xrgb[i] = 0xFFFFFFFFu;
}
static epd_brush *mk(const epdb_desc *d)
{
    static uint8_t buf[NB_HDR + 64 * 64 * 16];
    char err[128] = "";
    size_t n = epdb_encode(d, buf);
    epd_brush *b = epdb_load(buf, n, err, sizeof err);
    if (!b) printf("load: %s\n", err);
    return b;
}

static epd_brush *mkb(const ps_brush *pb)
{
    epd_brush *b = mk(&pb->desc);
    epdb_set_taper(b, pb->taper);
    return b;
}

static void t_parse(void)
{
    ps_style s;
    ps_init(&s);
    CHECK(!s.active, "inactive by default");
    CHECK(!ps_apply(&s, "ink=off dither=on"), "unrelated keys change nothing");
    CHECK(!ps_apply(&s, "open=1 spen=brush xpen=brush pen_width"), "not whole words / no value");
    CHECK(!s.active, "still inactive");
    CHECK(ps_apply(&s, "pen=calligraphy pen_width=1.2 pen_nib=25 pen_angle=30"), "changed");
    CHECK(s.active && s.kind == PS_CALLIGRAPHY && NEAR(s.width_mm, 1.2f, 1e-4f) && NEAR(s.nib, 0.25f, 1e-4f) && NEAR(s.angle, 30, 1e-4f), "values");
    ps_style z;
    ps_init(&z);
    CHECK(z.kind == PS_PEN && z.width_mm == 0.8f && NEAR(z.soft, 0.5f, 1e-6f) && NEAR(z.nib, 0.35f, 1e-6f) && z.angle == 45 && z.density == 1, "the page's defaults");
    CHECK(!ps_apply(&s, "@pen=calligraphy"), "same again: unchanged");
    CHECK(ps_apply(&s, "ink=on pen=brush pen_soft=80"), "mid-line keys");
    CHECK(s.kind == PS_BRUSH && NEAR(s.soft, 0.8f, 1e-4f) && NEAR(s.nib, 0.25f, 1e-4f), "a missing key keeps its value");
    ps_apply(&s, "pen_width=99 pen_soft=-5 pen_nib=1 pen_angle=720");
    CHECK(NEAR(s.width_mm, 3, 1e-4f) && s.soft == 0 && NEAR(s.nib, 0.1f, 1e-4f) && NEAR(s.angle, 180, 1e-4f), "clamped");
    ps_apply(&s, "pen_width=abc pen=chisel");
    CHECK(NEAR(s.width_mm, 3, 1e-4f) && s.kind == PS_BRUSH, "garbage ignored");
    ps_apply(&s, "pen=pen pen=brush");
    CHECK(s.kind == PS_BRUSH, "the last one wins");
    CHECK(ps_apply(&s, "pen=charcoal pen_density=60") && s.kind == PS_CHARCOAL && NEAR(s.density, 0.6f, 1e-4f), "charcoal + density");
    ps_apply(&s, "pen_density=5");
    CHECK(NEAR(s.density, 0.2f, 1e-4f), "density clamped to 20 %%");
    ps_apply(&s, "pen_density=500");
    CHECK(NEAR(s.density, 1, 1e-4f), "density clamped to 100 %%");
    CHECK(ps_apply(&s, "pen=default") && !s.active, "default = off");
    CHECK(ps_apply(&s, "pen=pen\npen_width=0.5\n") && s.active && s.kind == PS_PEN && NEAR(s.width_mm, 0.5f, 1e-4f), "newline separated");
}

static void t_build(void)
{
    ps_style s;
    ps_brush b;
    ps_init(&s);
    ps_build(&s, 9, 0, &b);
    CHECK(!b.custom && NEAR(b.dmax, 7.2f, 0.01f) && NEAR(b.dmin, 3.09f, 0.05f) && b.exp == 1,
          "pen at the page's default = the built-in 3-7 disc: %.2f-%.2f", b.dmin, b.dmax);
    s.width_mm = 3;
    ps_build(&s, 9, 0, &b);
    CHECK(NEAR(b.dmax, 27, 0.01f), "3 mm = 27 px");
    ps_build(&s, 18, 0, &b);
    CHECK(NEAR(b.dmax, 54, 0.01f), "a denser panel: more px");
    s.width_mm = 0.3f;
    ps_build(&s, 9, 0, &b);
    CHECK(b.dmax >= 2 && b.dmin >= 1 && b.dmin <= b.dmax, "never thinner than 2 px");
    s.kind = PS_BRUSH; s.width_mm = 1; s.soft = 0;
    ps_build(&s, 9, 0, &b);
    uint8_t buf[NB_HDR + 64 * 64 * 16];
    CHECK(b.custom && b.desc.hardness == 1 && b.desc.tip_size == 0 && b.taper == PS_TAPER && NEAR(b.dmin, 1.5f, 0.01f) && b.dmax == 9,
          "brush: a crisp round dab, the taper, a light touch is a seventh of the width (1.5 px at least)");
    CHECK(b.desc.opacity == 255 && !(b.desc.curves_present & (1 << NB_CURVE_P_OPACITY)),
          "every dab at full ink (dabs darken, never add up: a part-opacity dab = a grey line = dots on the panel)");
    CHECK(epdb_encode(&b.desc, buf) == NB_HDR, "brush encodes");
    s.soft = 1;
    ps_build(&s, 9, 0, &b);
    CHECK(b.desc.hardness == 1, "pen_soft does not change the brush (it is charcoal's)");
    s.width_mm = 0.3f;
    ps_build(&s, 9, 0, &b);
    CHECK(b.dmin >= 1.5f && b.dmin <= b.dmax, "brush: never thinner than 1.5 px at a light touch");
    s.width_mm = 1;
    s.kind = PS_CHARCOAL; s.soft = 0.5f; s.density = 1;
    ps_build(&s, 9, 0, &b);
    CHECK(b.custom && b.desc.tip == b.grain && b.desc.tip_size == PS_GRAIN_S && b.desc.tip_variants == PS_GRAIN_V && b.taper == 0, "charcoal: the grain mask");
    CHECK(epdb_encode(&b.desc, buf) == NB_HDR + PS_GRAIN_S * PS_GRAIN_S * PS_GRAIN_V, "charcoal encodes with its mask");
    int grey_px = 0, core_ink = 0, core_n = 0;
    for (int v = 0; v < PS_GRAIN_V; v++)
        for (int j = 0; j < PS_GRAIN_S; j++)
            for (int i = 0; i < PS_GRAIN_S; i++) {
                uint8_t m = b.grain[(v * PS_GRAIN_S + j) * PS_GRAIN_S + i];
                float u = (i + 0.5f) / PS_GRAIN_S * 2 - 1, w = (j + 0.5f) / PS_GRAIN_S * 2 - 1;
                grey_px += m != 0 && m != 255;
                if (u * u + w * w < 0.5f * 0.5f) { core_n++; core_ink += m == 255; }
            }
    CHECK(!grey_px, "the grain is full ink or nothing, never a grey");
    CHECK(core_ink == core_n, "density 100 %%: no speck missing in the body (%d of %d)", core_ink, core_n);
    s.density = 0.5f;
    ps_build(&s, 9, 0, &b);
    core_ink = core_n = 0;
    for (int v = 0; v < PS_GRAIN_V; v++)
        for (int j = 0; j < PS_GRAIN_S; j++)
            for (int i = 0; i < PS_GRAIN_S; i++) {
                float u = (i + 0.5f) / PS_GRAIN_S * 2 - 1, w = (j + 0.5f) / PS_GRAIN_S * 2 - 1;
                if (u * u + w * w < 0.5f * 0.5f) { core_n++; core_ink += b.grain[(v * PS_GRAIN_S + j) * PS_GRAIN_S + i] == 255; }
            }
    CHECK(core_ink > 0.08f * core_n && core_ink < 0.5f * core_n, "density 50 %%: one dab has fewer specks than the union of its neighbours (%d of %d)", core_ink, core_n);
    CHECK(ps_grain_pd(0.3f, 0.5f, 0.2f) < ps_grain_pd(0.6f, 0.5f, 0.2f) && ps_grain_pd(1, 0.5f, 0.2f) == 1, "a denser line = a denser mask");
    {   /* the painters of finished strokes make this very mask: the checksum is in their tests too (glassine_ui test_penstyle) */
        uint8_t m[PS_GRAIN_S * PS_GRAIN_S * PS_GRAIN_V];
        ps_grain(m, PS_GRAIN_S, PS_GRAIN_V, ps_grain_pd(0.6f, 0.5f, 0.2f), 0.5f);
        uint32_t h = 2166136261u;
        int ink = 0;
        for (size_t i = 0; i < sizeof m; i++) { h = (h ^ m[i]) * 16777619u; ink += m[i] == 255; }
        printf("grain checksum fnv32 %08x ink %d (pd %.6f)\n", h, ink, ps_grain_pd(0.6f, 0.5f, 0.2f));
        CHECK(h == GRAIN_FNV && ink == GRAIN_INK, "the mask the painters mirror: %08x / %d", h, ink);
    }
    CHECK(NEAR(epdb_taper_gain(0), 0.1f, 1e-6f) && NEAR(epdb_taper_gain(1), 1, 1e-6f) && NEAR(epdb_taper_gain(0.5f), 0.775f, 1e-5f), "the taper's curve");
    s.kind = PS_CALLIGRAPHY; s.nib = 0.3f; s.angle = 40;
    ps_build(&s, 9, 0, &b);
    CHECK(b.custom && NEAR(b.desc.elongation, 0.3f, 1e-4f) && b.desc.angle_mode == NB_ANG_FIXED && b.desc.hardness == 1, "nib");
    CHECK(b.desc.spacing <= 0.2f * 0.3f + 1e-4f, "dabs overlap along the thin axis: %.3f", b.desc.spacing);
    CHECK(epdb_encode(&b.desc, buf) == NB_HDR, "encodes");
    /* the page's angle in panel degrees: sway's panel_angle, ccw input */
    CHECK(NEAR(ps_panel_angle(0, 0), 90, 1e-3f), "horizontal on the page = 90 in the buffer");
    CHECK(NEAR(ps_panel_angle(90, 0), 0, 1e-3f), "vertical on the page = 0");
    CHECK(NEAR(fabsf(ps_panel_angle(0, 90)), 180, 1e-3f), "turned 90: horizontal");
}

/* draw one stroke of length len through (cx,cy) on the PAGE at page angle dir (degrees ccw), the page's y down:
 * portrait px (x, y) = (cx + cos(dir) t, cy - sin(dir) t); to the buffer: bx = W - 1 - y, by = x (rot 0) */
static void page_to_buf(float px, float py, float *bx, float *by) { *bx = (float)W - 1 - py; *by = px; }
static void draw_page(const epd_brush *b, const ps_brush *pb, float cx, float cy, float dir, float len, float pressure)
{
    epdb_target t = { grey, xrgb, W, H, W, NULL, use_dither ? &dith[0][0] : NULL, 64, 64 };
    epdb_stroke st;
    int n = (int)(len / 3);
    double tm = 0;
    for (int i = 0; i <= n; i++) {
        float u = (i / (float)n - 0.5f) * len, bx, by;
        page_to_buf(cx + cosf(dir * (float)M_PI / 180) * u, cy - sinf(dir * (float)M_PI / 180) * u, &bx, &by);
        epdb_point p = { bx, by, pressure, 0, 0, 0, tm };
        tm += 0.003;
        if (i == 0) epdb_stroke_begin(&st, &p, 1);
        else epdb_segment(b, pb->dmin, pb->dmax, pb->exp, &st, &p, &t, NULL);
    }
}
/* average ink thickness (px) of what was drawn: ink area / length (pixels < 128) */
static float thickness(float len)
{
    long n = 0;
    for (int i = 0; i < W * H; i++) n += grey[i] < 128;
    return n / len;
}
/* does the stroke have a gap: along the stroke's axis (page dir) every sample in the middle 80 % has ink within 1 px */
static int gaps(float cx, float cy, float dir, float len)
{
    int g = 0;
    for (float u = -0.4f * len; u <= 0.4f * len; u += 1) {
        float bx, by;
        page_to_buf(cx + cosf(dir * (float)M_PI / 180) * u, cy - sinf(dir * (float)M_PI / 180) * u, &bx, &by);
        int ok = 0;
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++) {
                int x = (int)lrintf(bx) + dx, y = (int)lrintf(by) + dy;
                if (x >= 0 && x < W && y >= 0 && y < H && grey[y * W + x] < 200) ok = 1;
            }
        g += !ok;
    }
    return g;
}

static void t_draw(void)
{
    ps_style s;
    ps_brush pb;
    ps_init(&s);
    s.active = 1;
    /* calligraphy: thick across the nib, thin along it, every direction continuous */
    s.kind = PS_CALLIGRAPHY; s.width_mm = 1.2f; s.nib = 0.2f; s.angle = 40;
    ps_build(&s, 9, 0, &pb);
    epd_brush *b = mkb(&pb);
    float D = pb.dmax, len = 160, thick[12];
    for (int k = 0; k < 12; k++) {
        float dir = 15.0f * k;
        clear();
        draw_page(b, &pb, 300, 380, dir, len, 1);
        thick[k] = thickness(len);
        CHECK(gaps(300, 380, dir, len) == 0, "calligraphy: gap in a stroke at %g deg", dir);
    }
    /* along the nib (40, nearest sample 45): about nib*D; across it (130, sample 135): about D */
    CHECK(thick[3] < 0.45f * D && thick[3] > 0.15f * D, "along the nib: %.1f px of D %.1f", thick[3], D);
    CHECK(thick[9] > 0.8f * D, "across the nib: %.1f px of D %.1f", thick[9], D);
    CHECK(thick[9] > 2 * thick[3], "contrast");
    /* the nib is on the page: the same page stroke through a turned output keeps its contrast shape */
    ps_build(&s, 9, 90, &pb);
    CHECK(NEAR(pb.desc.angle_deg, ps_panel_angle(40, 90), 1e-3f), "rot 90 angle");
    epdb_desc_default(&pb.desc);
    epdb_unref(b);
    /* every pixel of every kind is ink or paper: the dithered pen preview must not hold a grey */
    int greys = 0;
    /* brush: starts as a fine point, grows over PS_TAPER widths; light pressure is thinner */
    s.kind = PS_BRUSH; s.width_mm = 1.5f;
    ps_build(&s, 9, 0, &pb);
    b = mkb(&pb);
    clear();
    draw_page(b, &pb, 300, 380, 0, 200, 1);
    for (int i = 0; i < W * H; i++) greys += grey[i] != 0 && grey[i] != 255;
    {   /* ink per page column (the buffer's row): the stroke's width at that distance from its start */
        float colw[200];
        int x0 = 200;                                   /* page x of the stroke's start */
        for (int u = 0; u < 200; u++) {
            int by = x0 + u, n = 0;
            for (int bx = 0; bx < W; bx++) n += grey[by * W + bx] < 128;
            colw[u] = (float)n;
        }
        float mid = 0, first = colw[1], tl = PS_TAPER * pb.dmax;
        for (int u = (int)tl + 10; u < 190; u++) mid += colw[u];
        mid /= 190 - ((int)tl + 10);
        printf("brush 1.5 mm at 9 px/mm, ink px per column at u = 1 5 10 20 30 40 60 100: %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f\n",
               colw[1], colw[5], colw[10], colw[20], colw[30], colw[40], colw[60], colw[100]);
        CHECK(NEAR(mid, pb.dmax, 2), "brush: full width after the taper: %.1f of %.1f", mid, pb.dmax);
        CHECK(first < 0.3f * mid, "brush: the start is a fine point: %.1f vs %.1f", first, mid);
        CHECK(colw[(int)(tl / 2)] > first && colw[(int)(tl / 2)] < mid, "brush: half way along the taper it is in between: %.1f", colw[(int)(tl / 2)]);
        for (int u = 2; u < (int)tl; u++) CHECK(colw[u] + 1.5f >= colw[u - 2], "brush: the taper only swells (u %d: %.0f after %.0f)", u, colw[u], colw[u - 2]);
        CHECK(colw[150] > 0.85f * mid, "brush: the preview does not taper the end it cannot know");
        CHECK(!gaps(300, 380, 0, 200 - 80), "brush: no gap");
    }
    float full = thickness(200);
    clear();
    draw_page(b, &pb, 300, 380, 0, 200, 0.15f);
    CHECK(thickness(200) < 0.6f * full, "brush: light pressure is thinner: %.1f vs %.1f", thickness(200), full);
    epdb_unref(b);
    /* charcoal: the body is the density's share of ink, never a grey; the edge breaks up with the softness */
    s.kind = PS_CHARCOAL; s.width_mm = 2; s.soft = 0.5f;
    int body_ink[3] = {0};
    float dens[3] = { 1, 0.6f, 0.3f };
    for (int k = 0; k < 3; k++) {
        s.density = dens[k];
        ps_build(&s, 9, 0, &pb);
        b = mkb(&pb);
        clear();
        draw_page(b, &pb, 300, 380, 0, 400, 1);
        for (int i = 0; i < W * H; i++) greys += grey[i] != 0 && grey[i] != 255;
        /* the body: |offset| < 0.2 D from the line's axis, along the middle of the stroke */
        int n = 0, ink = 0;
        for (int u = -150; u <= 150; u++)
            for (int v = -(int)(0.2f * pb.dmax); v <= (int)(0.2f * pb.dmax); v++) {
                float bx, by;
                page_to_buf(300 + u, 380 + v, &bx, &by);
                n++;
                ink += grey[(int)lrintf(by) * W + (int)lrintf(bx)] < 128;
            }
        body_ink[k] = (int)(100.0f * ink / n);
        printf("charcoal density %.0f %%: body ink %d %%\n", dens[k] * 100, body_ink[k]);
        epdb_unref(b);
    }
    CHECK(body_ink[0] == 100, "charcoal 100 %%: the body is solid (%d %%)", body_ink[0]);
    CHECK(body_ink[1] < body_ink[0] - 8 && body_ink[2] < body_ink[1] - 8, "a lower density = fewer ink pixels: %d / %d / %d", body_ink[0], body_ink[1], body_ink[2]);
    CHECK(NEAR((float)body_ink[1], 60, 14) && NEAR((float)body_ink[2], 30, 14), "the body's ink is about the density: %d / %d", body_ink[1], body_ink[2]);
    {   /* the edge: firm is ink out to its rim, soft breaks up into specks (never to nothing, never grey) */
        int band[2];
        for (int k = 0; k < 2; k++) {
            s.density = 1; s.soft = k ? 1.0f : 0.0f;
            ps_build(&s, 9, 0, &pb);
            b = mkb(&pb);
            clear();
            draw_page(b, &pb, 300, 380, 0, 300, 1);
            int n = 0, tot = 0;
            for (int u = -100; u <= 100; u++)
                for (int v = (int)(0.3f * pb.dmax); v <= (int)(0.46f * pb.dmax); v++) {
                    float bx, by;
                    page_to_buf(300 + u, 380 + v, &bx, &by);
                    tot++;
                    n += grey[(int)lrintf(by) * W + (int)lrintf(bx)] < 128;
                }
            band[k] = 100 * n / tot;
            epdb_unref(b);
        }
        printf("charcoal edge band ink: firm %d %%, soft %d %%\n", band[0], band[1]);
        CHECK(band[0] >= 95, "firm charcoal: ink out to the rim (%d %%)", band[0]);
        CHECK(band[1] > 8 && band[1] < band[0] - 25, "soft charcoal: specks at the edge, fewer than firm (%d %% vs %d %%)", band[1], band[0]);
    }
    CHECK(!greys, "no grey pixel in a dithered brush or charcoal stroke (%d)", greys);
    s.soft = 0.5f; s.density = 1;
    /* pen: the disc range */
    s.kind = PS_PEN; s.width_mm = 1;
    ps_build(&s, 9, 0, &pb);
    CHECK(!pb.custom, "pen has no file");
    epd_brush *disc = epdb_disc(0);
    clear();
    draw_page(disc, &pb, 300, 380, 0, 160, 1);
    CHECK(NEAR(thickness(160), 9, 1.5f), "1 mm pen = 9 px: %.1f", thickness(160));
    epdb_unref(disc);

    const char *dump = getenv("PENSTYLE_DUMP");
    if (dump) {
        /* the sheet: four columns (pen, brush, calligraphy, charcoal) of strokes at 0..150 deg, rot 0; dithered as the panel shows it
         * (PENSTYLE_GREY=1: undithered) */
        clear();
        int kinds[4] = { PS_PEN, PS_BRUSH, PS_CALLIGRAPHY, PS_CHARCOAL };
        for (int col = 0; col < 4; col++) {
            s.kind = kinds[col]; s.width_mm = 1.2f; s.soft = 0.5f; s.nib = 0.25f; s.angle = 40; s.density = col == 3 ? (getenv("PENSTYLE_DENS") ? (float)atof(getenv("PENSTYLE_DENS")) : 0.7f) : 1;
            ps_build(&s, 9, 0, &pb);
            epd_brush *bb = pb.custom ? mkb(&pb) : epdb_disc(0);
            for (int k = 0; k < 6; k++)
                draw_page(bb, &pb, 90 + col * 175, 80 + k * 120, k * 30.0f, 100, 0.4f + 0.12f * k);
            epdb_unref(bb);
        }
        FILE *f = fopen(dump, "wb");
        if (f) {
            fprintf(f, "P5\n%d %d\n255\n", H, W);       /* the page, upright: buffer (bx, by) -> page (x = by, y = W-1-bx) */
            for (int y = 0; y < W; y++)
                for (int x = 0; x < H; x++) fputc(grey[x * W + (W - 1 - y)], f);
            fclose(f);
        }
    }
}

int main(void)
{
    epd_dither_table(dith, EPD_DITHER_BLUE);
    t_parse();
    t_build();
    t_draw();
    printf(fails ? "epd-penstyle-test: %d FAILED\n" : "epd-penstyle-test: all passed\n", fails);
    return fails != 0;
}
