/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* host test of epd-penstyle.c (the user's default pen ink): the eink.conf keys, the brush each
 * kind builds, and what epdb_segment draws with it, in every direction on the page.
 * PENSTYLE_DUMP=FILE.pgm also writes the sheet of strokes (rows: pen, brush, calligraphy; columns: rot 0, 90) */
#include "../epd-penstyle.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define W 700
#define H 760
static uint8_t grey[W * H];
static uint32_t xrgb[W * H];
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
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
    CHECK(z.kind == PS_PEN && z.width_mm == 0.8f && NEAR(z.soft, 0.5f, 1e-6f) && NEAR(z.nib, 0.35f, 1e-6f) && z.angle == 45, "the page's defaults");
    CHECK(!ps_apply(&s, "@pen=calligraphy"), "same again: unchanged");
    CHECK(ps_apply(&s, "ink=on pen=brush pen_soft=80"), "mid-line keys");
    CHECK(s.kind == PS_BRUSH && NEAR(s.soft, 0.8f, 1e-4f) && NEAR(s.nib, 0.25f, 1e-4f), "a missing key keeps its value");
    ps_apply(&s, "pen_width=99 pen_soft=-5 pen_nib=1 pen_angle=720");
    CHECK(NEAR(s.width_mm, 3, 1e-4f) && s.soft == 0 && NEAR(s.nib, 0.1f, 1e-4f) && NEAR(s.angle, 180, 1e-4f), "clamped");
    ps_apply(&s, "pen_width=abc pen=chisel");
    CHECK(NEAR(s.width_mm, 3, 1e-4f) && s.kind == PS_BRUSH, "garbage ignored");
    ps_apply(&s, "pen=pen pen=brush");
    CHECK(s.kind == PS_BRUSH, "the last one wins");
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
    CHECK(b.custom && b.desc.hardness == 1 && b.dmin < b.dmax, "firm brush");
    s.soft = 1;
    ps_build(&s, 9, 0, &b);
    CHECK(NEAR(b.desc.hardness, 0.15f, 1e-4f), "softest brush");
    CHECK(b.desc.opacity == 255 && !(b.desc.curves_present & (1 << NB_CURVE_P_OPACITY)),
          "every dab at full ink (dabs darken, never add up: a part-opacity dab = a grey line = dots on the panel)");
    uint8_t buf[NB_HDR + 64 * 64 * 16];
    CHECK(epdb_encode(&b.desc, buf) == NB_HDR, "encodes");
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
    epdb_target t = { grey, xrgb, W, H, W, NULL, NULL, 0, 0 };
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
    epd_brush *b = mk(&pb.desc);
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
    /* brush: soft edge falls off; light pressure is thinner */
    s.kind = PS_BRUSH; s.soft = 1; s.width_mm = 1.5f;
    ps_build(&s, 9, 0, &pb);
    b = mk(&pb.desc);
    clear();
    draw_page(b, &pb, 300, 380, 0, 160, 1);
    float full = thickness(160);
    int mid = 0, black = 0;
    for (int i = 0; i < W * H; i++) { mid += grey[i] > 20 && grey[i] < 235; black += grey[i] <= 20; }
    CHECK(mid > 0, "soft brush: a graded edge (%d px, %d at ink)", mid, black);
    {   /* the softer, the wider the graded band; the core still reaches ink */
        int minv = 255;
        for (int i = 0; i < W * H; i++) if (grey[i] < minv) minv = grey[i];
        CHECK(minv < 40, "the soft brush's core is ink: %d", minv);
        epdb_unref(b);
        s.soft = 0; s.width_mm = 1.5f;
        ps_build(&s, 9, 0, &pb);
        b = mk(&pb.desc);
        clear();
        draw_page(b, &pb, 300, 380, 0, 160, 1);
        int mid0 = 0;
        for (int i = 0; i < W * H; i++) mid0 += grey[i] > 20 && grey[i] < 235;
        CHECK(mid > 2 * mid0, "a soft edge is wider than a firm one: %d vs %d graded px", mid, mid0);
        s.soft = 1;
        ps_build(&s, 9, 0, &pb);
    }
    for (float pr = 0.15f; pr <= 1; pr += 0.425f) {     /* the line's middle is ink at any pressure, also soft */
        clear();
        draw_page(b, &pb, 300, 380, 0, 160, pr);
        int on = 0, n = 0;
        for (float u = -64; u <= 64; u += 1) {
            float bx, by;
            page_to_buf(300 + u, 380, &bx, &by);
            on += grey[(int)lrintf(by) * W + (int)lrintf(bx)] < 64;
            n++;
        }
        CHECK(on == n, "soft brush at pressure %.2f: the middle is ink all along (%d of %d px)", pr, on, n);
    }
    clear();
    draw_page(b, &pb, 300, 380, 0, 160, 0.15f);
    CHECK(thickness(160) < full, "light pressure is thinner: %.1f vs %.1f", thickness(160), full);
    epdb_unref(b);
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
        /* the sheet: three columns (pen, brush, calligraphy) of strokes at 0..165 deg, rot 0 */
        clear();
        for (int col = 0; col < 3; col++) {
            s.kind = col; s.width_mm = 1.2f; s.soft = 0.7f; s.nib = 0.25f; s.angle = 40;
            ps_build(&s, 9, 0, &pb);
            epd_brush *bb = pb.custom ? mk(&pb.desc) : epdb_disc(0);
            for (int k = 0; k < 6; k++)
                draw_page(bb, &pb, 120 + col * 230, 80 + k * 120, k * 30.0f, 100, 0.4f + 0.12f * k);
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
    t_parse();
    t_build();
    t_draw();
    printf(fails ? "epd-penstyle-test: %d FAILED\n" : "epd-penstyle-test: all passed\n", fails);
    return fails != 0;
}
