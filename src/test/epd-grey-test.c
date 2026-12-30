/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-grey-test — the grey value q (epd-grey.h): luma and luminance
 * the S table against the sRGB decode, epd_grey_isqrt exact, every colour's
 * luminance q against a double reference, fixed colours against the numpy
 * prototype, the gamma LUTs
 * (greys keep their luma levels, monotonic), luma unchanged, and on arm64
 * the NEON rect against the scalar one, byte for byte, both formulas.
 * cc -O2 -Wall -Wextra -o /tmp/epd-grey-test epd-grey-test.c -lm */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include "../epd-grey.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

static double srgb_lin(int c)
{
    double v = c / 255.0;
    return v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4);
}

/* round(sqrt(y)) in double: exact for these y (no y is a half-integer's square) */
static uint32_t ref_isqrt(uint32_t y) { return (uint32_t)floor(sqrt((double)y) + 0.5); }

/* fixed colours and the prototype's q (approx2.py q_of_s) */
static const uint8_t col[][3] = { { 0, 0, 0 }, { 255, 255, 255 }, { 255, 0, 0 }, { 0, 255, 0 }, { 0, 0, 255 }, { 255, 255, 0 }, { 53, 132, 228 }, { 224, 27, 36 }, { 46, 194, 126 }, { 145, 65, 172 }, { 200, 150, 120 }, { 128, 128, 128 }, { 1, 2, 3 }, { 250, 1, 128 }, { 17, 200, 9 }, { 99, 99, 100 } };
static const uint8_t col_q[] = { 0, 255, 118, 216, 69, 246, 122, 104, 162, 91, 152, 118, 6, 119, 164, 90 };

static uint32_t rnd_s = 1;
static uint32_t rnd(void) { rnd_s ^= rnd_s << 13; rnd_s ^= rnd_s >> 17; rnd_s ^= rnd_s << 5; return rnd_s; }

/* n bytes between two pages no access is allowed to */
static uint8_t *fenced(size_t n, size_t *room)
{
    size_t pg = (size_t)sysconf(_SC_PAGESIZE);
    *room = (n + pg - 1) / pg * pg;
    uint8_t *m = mmap(NULL, *room + 2 * pg, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (m == MAP_FAILED || mprotect(m + pg, *room, PROT_READ | PROT_WRITE)) { perror("mmap"); exit(1); }
    return m + pg;
}

/* a picture in 8 x 8 patches, so every kind of block comes up: one grey, black and white,
 * greys, one colour, colours, greys with one coloured pixel; X is noise */
static void patches(uint32_t *p, int w, int h, int stride)
{
    static uint32_t kind[1024], val[1024];
    for (int i = 0; i < 1024; i++) { kind[i] = rnd() % 6; val[i] = rnd(); }
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            int k = ((y >> 3) * 37 + (x >> 3)) & 1023;
            uint32_t r = rnd(), c;
            switch (kind[k]) {
            case 0: c = (val[k] & 0xff) * 0x010101u; break;
            case 1: c = r & 0x100 ? 0xffffffu : 0; break;
            case 2: c = (r & 0xff) * 0x010101u; break;
            case 3: c = val[k]; break;
            case 4: c = r; break;
            default: c = r % 61 ? (val[k] & 0xff) * 0x010101u : (val[k] & 0xff) * 0x010101u ^ (1u << (r % 24));
            }
            p[(size_t)y * stride + x] = (c & 0xffffffu) | (rnd() << 24);
        }
}

/* the forms a rect can go through besides the public one */
static const struct { int rows, pld; } form[] = { { 8, 0 }, { 16, 1 }, { 32, 3 }, { 64, 2 } };
enum { NFORM = sizeof form / sizeof *form };

/* one rect by every form against the scalar one: the source ends (or begins) at a fenced
 * page, so does the panel buffer, and the whole buffer is compared, guard bytes too */
static void one_rect(int w, int h, int x, int y, int stride, int pw, int rows, int lum, const uint8_t *lut, int at_end)
{
    static uint8_t *src, *dbuf, *ref;
    static size_t sroom, droom;
    if (!src) { src = fenced(2 << 20, &sroom); dbuf = fenced(1 << 20, &droom); ref = malloc(droom); }
    size_t n = (size_t)(h - 1) * stride + w, skew = rnd() % 16;
    uint32_t *px = (uint32_t *)(at_end ? src + sroom - 4 * n : src);
    size_t dn = (size_t)pw * rows;
    uint8_t *dst = at_end ? dbuf + droom - dn - (skew & 7) : dbuf + skew;
    size_t lo = (size_t)(dst - dbuf) > 64 ? (size_t)(dst - dbuf) - 64 : 0;
    size_t hi = (size_t)(dst - dbuf) + dn + 64 < droom ? (size_t)(dst - dbuf) + dn + 64 : droom;
    patches(px, w, h, stride);      /* (the last row ends with its w pixels) */
    memset(dbuf + lo, 0x5a, hi - lo);
    epd_grey_rect_scalar_mode(lut, lum, dst, pw, px, stride, x, y, w, h);
    memcpy(ref, dbuf + lo, hi - lo);
#define SAME(call, name, ...) do { \
        memset(dbuf + lo, 0x5a, hi - lo); \
        call; \
        if (memcmp(ref, dbuf + lo, hi - lo)) \
            CHECK(0, name " %s %dx%d at %d,%d stride %d panel %dx%d", __VA_ARGS__, lum ? "luminance" : "luma", \
                  w, h, x, y, stride, pw, rows); \
    } while (0)
    SAME(epd_grey_rect_mode(lut, lum, dst, pw, px, stride, x, y, w, h), "rect%s", "");
    SAME(epd_grey_rect_tiled_mode(lut, lum, dst, pw, px, stride, x, y, w, h), "tiled%s", "");
#ifdef EPD_GREY_NEON32
    if (epd_grey_have_neon())
        for (int f = 0; f < NFORM; f++)
            SAME(epd_grey_neon_rect(lut, lum, dst, pw, px, stride, x, y, w, h, form[f].rows, form[f].pld),
                 "neon rows %d pld %d", form[f].rows, form[f].pld);
#endif
}

static void table(uint8_t lut[256], int kind, int lum)
{
    if (kind == 0) (lum ? epd_grey_lum_lut : epd_grey_luma_lut)(lut, 1.6);
    else if (kind == 1) for (int i = 0; i < 256; i++) lut[i] = (uint8_t)i;
    else for (int i = 0; i < 256; i++) lut[i] = (uint8_t)rnd();
}

static void rects(void)
{
    uint8_t lut[256];
    int before = fails;
    /* every small size, with offsets, strides and alignments that vary */
    for (int h = 1; h <= 34 && fails == before; h++)
        for (int w = 1; w <= 34; w++) {
            int x = rnd() % 9, y = rnd() % 9, lum = (w + h) & 1;
            table(lut, rnd() % 3, lum);
            one_rect(w, h, x, y, w + (int)(rnd() % 4 ? rnd() % 9 : 0), y + h + (int)(rnd() % 17),
                     x + w + (int)(rnd() % 5), lum, lut, rnd() & 1);
        }
    /* larger ones: the public function takes its fast forms from 1024 pixels on */
    for (int i = 0; i < 600 && fails == before; i++) {
        int w = 1 + rnd() % 200, h = 1 + rnd() % 160, x = rnd() % 40, y = rnd() % 40, lum = i & 1;
        if (w * h < 1024) w += 1024 / h;
        int pw = y + h + (int)(rnd() % 40);
        if (i % 3 == 0) pw = (pw + 7) & ~7;
        table(lut, i % 3, lum);
        one_rect(w, h, x, y, w + (int)(i % 4 ? rnd() % 70 : 0), pw, x + w + (int)(rnd() % 20), lum, lut, i >> 1 & 1);
    }
    /* every offset against the panel's words and lines */
    table(lut, 2, 1);
    for (int y = 0; y < 40 && fails == before; y++)
        for (int lum = 0; lum < 2; lum++) one_rect(43, 41, y % 11, y, 43, 128, 60, lum, lut, y & 1);
    /* every colour through the fast form */
    uint32_t *px = malloc(4096 * 4);
    uint8_t *a = malloc(4096), *b = malloc(4096);
    for (int lum = 0; lum < 2; lum++) {
        table(lut, 1, lum);
        long off = 0;
        for (uint32_t p = 0; p < (1u << 24); p += 4096) {
            for (uint32_t i = 0; i < 4096; i++) px[i] = (p + i) | (i << 24);
            epd_grey_rect_scalar_mode(lut, lum, a, 64, px, 64, 0, 0, 64, 64);
            epd_grey_rect_mode(lut, lum, b, 64, px, 64, 0, 0, 64, 64);
            off += memcmp(a, b, 4096) != 0;
        }
        CHECK(!off, "every colour %s: %ld squares of 4096 differ", lum ? "luminance" : "luma", off);
    }
    free(px); free(a); free(b);
#ifdef EPD_GREY_NEON32
    printf("rects: all sizes, fences and colours; ARMv7 NEON %s\n", epd_grey_have_neon() ? "checked" : "not on this processor");
#else
    printf("rects: all sizes, fences and colours\n");
#endif
}

int main(void)
{
    /* S */
    for (int c = 0; c < 256; c++)
        CHECK(epd_grey_sq[c] == (uint8_t)lround(sqrt(65025.0 * srgb_lin(c))), "S[%d] = %d", c, epd_grey_sq[c]);
    /* isqrt over Y's range (and well past it) */
    for (uint32_t y = 0; y <= (1u << 20); y++)
        if (epd_grey_isqrt(y) != ref_isqrt(y)) { CHECK(0, "isqrt(%u) = %u, want %u", y, epd_grey_isqrt(y), ref_isqrt(y)); break; }
    /* every colour: no overflow (Y <= 65025), q = round(sqrt(Y)) */
    long bad = 0;
    for (uint32_t p = 0; p < (1u << 24); p++) {
        uint32_t r = p >> 16, g = (p >> 8) & 0xff, b = p & 0xff;
        uint64_t y = ((uint64_t)EPD_GREY_WR * epd_grey_sq[r] * epd_grey_sq[r] + (uint64_t)EPD_GREY_WG * epd_grey_sq[g] * epd_grey_sq[g]
                      + (uint64_t)EPD_GREY_WB * epd_grey_sq[b] * epd_grey_sq[b]) >> 15;
        if (y > 65025 || epd_grey_q_lum(r, g, b) != ref_isqrt((uint32_t)y)) bad++;
    }
    CHECK(bad == 0, "%ld colours' luminance q off", bad);
    for (size_t i = 0; i < sizeof col_q; i++)
        CHECK(epd_grey_q_lum(col[i][0], col[i][1], col[i][2]) == col_q[i], "q(%d,%d,%d) = %u, want %d", col[i][0], col[i][1],
              col[i][2], epd_grey_q_lum(col[i][0], col[i][1], col[i][2]), col_q[i]);
    /* LUTs: greys keep luma's level (all but a few, 1 apart), ends fixed, monotonic */
    const double gms[] = { 1.0, 1.6, 1.8 };
    for (int k = 0; k < 3; k++) {
        uint8_t la[256], lb[256];
        epd_grey_luma_lut(la, gms[k]);
        epd_grey_lum_lut(lb, gms[k]);
        int same = 0, worst = 0, mono = 1;
        for (int v = 0; v < 256; v++) {
            int d = abs(lb[epd_grey_q_lum(v, v, v)] - la[(v * 77 + v * 150 + v * 29) >> 8]);
            same += d == 0;
            if (d > worst) worst = d;
            if (v && lb[v] < lb[v - 1]) mono = 0;
        }
        CHECK(same >= 240 && worst <= 1, "gamma %.1f: greys equal %d/256, worst %d", gms[k], same, worst);
        CHECK(mono && lb[0] == 0 && lb[255] == 255, "gamma %.1f: LUT not monotonic or ends moved", gms[k]);
        printf("gamma %.1f: greys keep their level %d/256 (else 1 apart)\n", gms[k], same);
        if (gms[k] == 1.6) {   /* the levels of research doc's table (level = grey >> 4) */
            CHECK(lb[epd_grey_q_lum(0, 255, 0)] >> 4 == 12 && lb[epd_grey_q_lum(255, 0, 0)] >> 4 == 5
                  && la[(150 * 255) >> 8] >> 4 == 6 && la[(77 * 255) >> 8] >> 4 == 2, "gamma 1.6: green/red levels");
        }
    }
    /* luma: the old formula */
    uint8_t id[256];
    for (int i = 0; i < 256; i++) id[i] = (uint8_t)i;
    for (uint32_t p = 0; p < (1u << 24); p += 257)
        if (epd_grey_px(id, p) != (((p >> 16) & 0xff) * 77 + ((p >> 8) & 0xff) * 150 + (p & 0xff) * 29) >> 8) { CHECK(0, "luma %06x", p); break; }
    rects();
    /* the rect: NEON (arm64) vs scalar, odd sizes, both formulas */
    enum { PW = 64, PH = 80, W = 61, H = 75 };
    uint32_t *px = malloc(sizeof(uint32_t) * W * H);
    uint8_t *a = malloc(PW * PH), *b = malloc(PW * PH), lut[256];
    uint32_t s = 12345;
    for (int i = 0; i < W * H; i++) { s = s * 1664525u + 1013904223u; px[i] = s ^ (s >> 13); }
    for (int i = 0; i < 64; i++) px[i] = 0x01010101u * (uint32_t)(i * 4);   /* some greys */
    for (int lum = 0; lum < 2; lum++) {
        (lum ? epd_grey_lum_lut : epd_grey_luma_lut)(lut, 1.6);
        memset(a, 7, PW * PH);
        memset(b, 7, PW * PH);
        epd_grey_rect_scalar_mode(lut, lum, a, PW, px, W, 1, 2, W, H);
        epd_grey_rect_mode(lut, lum, b, PW, px, W, 1, 2, W, H);
        CHECK(!memcmp(a, b, PW * PH), "rect %s: NEON != scalar", lum ? "luminance" : "luma");
        for (int band = 8; band <= 64; band *= 8) {
            memset(b, 7, PW * PH);
            epd_grey_rect_band_mode(lut, lum, b, PW, px, W, 1, 2, W, H, band);
            CHECK(!memcmp(a, b, PW * PH), "rect %s band %d: != scalar", lum ? "luminance" : "luma", band);
        }
    }
#ifdef __aarch64__
    printf("NEON vs scalar: checked\n");
#else
    printf("NEON vs scalar: not this host (arm64 only)\n");
#endif
    free(px); free(a); free(b);
    printf(fails ? "epd-grey: %d FAILED\n" : "epd-grey: ok\n", fails);
    return fails != 0;
}
