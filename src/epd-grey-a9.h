/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-grey-a9 — epd-grey.h's turned conversion for one Cortex-A9 (slow memory, 32-byte
 * lines, no square root in NEON). Included by epd-grey.h; same bytes as its scalar forms.
 *
 * The picture is walked in bands of source rows, 8 pixels at a time along x, in 8 x 8
 * blocks. A band of 32 rows fills 32 bytes of 8 panel rows at once, so a line of the
 * panel's buffer is written in one visit. The source lines are preloaded, the panel's not.
 *
 * A block is turned by core registers: the gamma table has 256 entries, NEON on ARMv7
 * looks up 32 at a time, and moving NEON registers to core ones is slow. A block of one
 * value (paper) is a plain fill.
 *
 * XRGB: NEON first makes the block's grey values into a small buffer. In luminance a
 * block of neutral greys keeps the grey and uses a table of its own; a colour block
 * adds three tables per pixel in core registers and takes the square roots in NEON. */
#ifndef EPD_GREY_A9_H
#define EPD_GREY_A9_H

#include <stdint.h>
#include <string.h>

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "epd-grey-a9.h stores little-endian words"
#endif

#define EPD_GREY_A9_ROWS 32     /* source rows per band, a multiple of 8 */
#define EPD_GREY_PLD_SRC 1
#define EPD_GREY_PLD_DST 2
/* the source only: on a Cortex-A9 the fastest form at every size and picture tried, and
 * preloading the panel lines as well was slower than that everywhere */
#define EPD_GREY_A9_PLD EPD_GREY_PLD_SRC

/* a preload never faults, so it may point outside the buffers */
static inline void epd_grey_pld(const void *p, size_t off) { __builtin_prefetch((const void *)((uintptr_t)p + off)); }

/* the panel rows one step further on than the next (16 rows ahead), at column o */
static inline void epd_grey_pld_dst(const uint8_t *o, size_t pw)
{
    for (int i = 0; i < 8; i++) epd_grey_pld(o, (size_t)(16 + i) * pw);
}

/* rows to do before the blocks' 8-byte stores are aligned (where pw is a multiple of 8) */
static inline int epd_grey_skew(const uint8_t *dst, int pw, int y, int h)
{
    int n = (int)(((uintptr_t)dst + (uintptr_t)(pw - 1 - y - 7)) & 7);
    return n < h ? n : h;
}

/* one 8 x 8 block of bytes (rows s apart) through t, turned; o: where row 7's first pixel goes.
 * __builtin_memcpy: Alpine's fortified memcpy checks every word for overlap */
static inline __attribute__((always_inline)) void epd_grey_turn8(const uint8_t *t, const uint8_t *g, size_t s,
                                                                 uint8_t *o, size_t pw)
{
    uint32_t v = g[0] * 0x01010101u, d = 0;
    for (int j = 0; j < 8 && !d; j++) {
        uint32_t r[2];
        __builtin_memcpy(r, g + (size_t)j * s, 8);
        d = (r[0] ^ v) | (r[1] ^ v);
    }
    if (!d) {
        v = t[g[0]] * 0x01010101u;
        for (int i = 0; i < 8; i++, o += pw) {
            __builtin_memcpy(o, &v, 4);
            __builtin_memcpy(o + 4, &v, 4);
        }
        return;
    }
    for (int half = 0; half < 2; half++) {      /* four source rows: four panel columns */
        const uint8_t *a = g + (size_t)(7 - 4 * half) * s, *b = a - s, *c = b - s, *e = c - s;
        uint8_t *p = o + 4 * half;
        for (int i = 0; i < 8; i++, p += pw) {
            v = t[a[i]] | (uint32_t)t[b[i]] << 8 | (uint32_t)t[c[i]] << 16 | (uint32_t)t[e[i]] << 24;
            __builtin_memcpy(p, &v, 4);
        }
    }
}

/* a block cut short by the rect's edge: bw x bh pixels, the first at portrait (x, y) */
static inline void epd_grey_turn_part(const uint8_t *t, const uint8_t *g, size_t s, uint8_t *dst, int pw,
                                      int x, int y, int bw, int bh)
{
    for (int j = 0; j < bh; j++)
        for (int i = 0; i < bw; i++) dst[(size_t)(x + i) * pw + (pw - 1 - (y + j))] = t[g[(size_t)j * s + i]];
}

#if defined(__arm__) && (defined(__ARM_NEON) || (__ARM_ARCH >= 7 && __ARM_ARCH_PROFILE == 'A' && \
    defined(__ARM_FP) && !defined(__clang__)))
/* distributions build ARMv7 without NEON (Alpine: vfpv3-d16): these functions ask the
 * compiler for it themselves, and the processor is asked before they are called */
#define EPD_GREY_NEON32 1
#include <arm_neon.h>
#include <sys/auxv.h>
#ifdef __ARM_NEON
#define EPD_GREY_NEON_FN
static inline int epd_grey_have_neon(void) { return 1; }
#else
#define EPD_GREY_NEON_FN __attribute__((target("fpu=neon")))
static inline int epd_grey_have_neon(void)
{
    static int have = -1;
    if (have < 0) have = !!(getauxval(AT_HWCAP) & (1u << 12));      /* HWCAP_NEON */
    return have;
}
#endif

/* epd_grey_isqrt on 4 lanes: an estimate within 1 (one Newton step), then the same exact
 * corrections; 0 is taken as 1 for the estimate, which the correction takes back */
EPD_GREY_NEON_FN static inline uint32x4_t epd_grey_isqrt4_a9(uint32x4_t y)
{
    float32x4_t f = vcvtq_f32_u32(vmaxq_u32(y, vdupq_n_u32(1)));
    float32x4_t e = vrsqrteq_f32(f);
    e = vmulq_f32(e, vrsqrtsq_f32(vmulq_f32(f, e), e));
    uint32x4_t q = vcvtq_u32_f32(vaddq_f32(vmulq_f32(f, e), vdupq_n_f32(0.5f)));
    uint32x4_t q2 = vmulq_u32(q, q);
    uint32x4_t up = vcgtq_u32(y, vaddq_u32(q2, q));
    uint32x4_t dn = vbicq_u32(vandq_u32(vcleq_u32(y, vsubq_u32(q2, q)), vtstq_u32(q, q)), up);
    return vaddq_u32(vsubq_u32(q, up), dn);
}

struct epd_grey_weights { int built; uint32_t c[3][256]; };     /* B, G, R: weight x S^2 */

/* a colour block's 64 Y. Its own function, not vectorised: NEON would hand every byte back to
 * the core registers for the table lookups */
#ifndef __clang__
__attribute__((optimize("no-tree-vectorize")))
#endif
static __attribute__((noinline, unused)) void epd_grey_y64(const uint32_t *p, size_t s,
                                                           const struct epd_grey_weights *wt, uint16_t y[64])
{
    for (int j = 0; j < 8; j++, p += s)
        for (int i = 0; i < 8; i++) {
            uint32_t c = p[i];
            y[8 * j + i] = (uint16_t)((wt->c[0][c & 0xff] + wt->c[1][c >> 8 & 0xff] + wt->c[2][c >> 16 & 0xff]) >> 15);
        }
}

/* 8 x 8 XRGB pixels (rows s pixels apart) -> 8 x 8 bytes: 0, they are q (table: the gamma
 * LUT); 1, a neutral block in luminance, they are the grey itself */
EPD_GREY_NEON_FN static inline int epd_grey_neon_q(const uint32_t *p, size_t s, int lum, uint8_t q[64],
                                                   struct epd_grey_weights *wt)
{
    if (!lum) {
        for (int j = 0; j < 8; j++) {
            uint8x8x4_t c = vld4_u8((const uint8_t *)(p + (size_t)j * s));
            uint16x8_t l = vmull_u8(c.val[2], vdup_n_u8(77));
            l = vmlal_u8(l, c.val[1], vdup_n_u8(150));
            l = vmlal_u8(l, c.val[0], vdup_n_u8(29));
            vst1_u8(q + 8 * j, vshrn_n_u16(l, 8));
        }
        return 0;
    }
    uint8x8_t colour = vdup_n_u8(0);
    for (int j = 0; j < 8; j++) {
        uint8x8x4_t c = vld4_u8((const uint8_t *)(p + (size_t)j * s));
        colour = vorr_u8(colour, vorr_u8(veor_u8(c.val[0], c.val[1]), veor_u8(c.val[1], c.val[2])));
        vst1_u8(q + 8 * j, c.val[0]);
    }
    if (!vget_lane_u64(vreinterpret_u64_u8(colour), 0)) return 1;
    if (!wt->built) {
        const uint32_t w[3] = { EPD_GREY_WB, EPD_GREY_WG, EPD_GREY_WR };
        for (int k = 0; k < 3; k++)
            for (int v = 0; v < 256; v++) wt->c[k][v] = w[k] * epd_grey_sq[v] * epd_grey_sq[v];
        wt->built = 1;
    }
    uint16_t y[64];
    epd_grey_y64(p, s, wt, y);
    for (int j = 0; j < 8; j++) {
        uint16x8_t v = vld1q_u16(y + 8 * j);
        uint32x4_t lo = epd_grey_isqrt4_a9(vmovl_u16(vget_low_u16(v)));
        uint32x4_t hi = epd_grey_isqrt4_a9(vmovl_u16(vget_high_u16(v)));
        vst1_u8(q + 8 * j, vmovn_u16(vcombine_u16(vmovn_u32(lo), vmovn_u32(hi))));
    }
    return 0;
}

/* XRGB -> grey, turned; rows: per band (a multiple of 8); pld: EPD_GREY_PLD_* */
EPD_GREY_NEON_FN static __attribute__((noinline, unused)) void epd_grey_neon_rect(
    const uint8_t *lut, int lum, uint8_t *dst, int pw, const uint32_t *px, int stride, int x, int y, int w, int h,
    int rows, int pld)
{
    uint8_t g[256], q[64];
    struct epd_grey_weights wt;
    wt.built = 0;
    if (w <= 0 || h <= 0) return;
    if (lum) for (uint32_t v = 0; v < 256; v++) g[v] = epd_grey_px_mode(lut, lum, v * 0x010101u);
    for (int ty = 0, th = epd_grey_skew(dst, pw, y, h); ty < h; ty += th, th = rows) {
        if (!th) th = rows;
        if (th > h - ty) th = h - ty;
        for (int tx = 0; tx < w; tx += 8) {
            int bw = w - tx < 8 ? w - tx : 8;
            for (int sb = 0; sb < th; sb += 8) {
                int bh = th - sb < 8 ? th - sb : 8, full = bw == 8 && bh == 8;
                const uint32_t *p = px + (size_t)(ty + sb) * stride + tx;
                uint8_t *o = dst + (size_t)(x + tx) * pw + (pw - 1 - (y + ty + sb + bh - 1));
                if (pld & EPD_GREY_PLD_SRC)
                    for (int j = 0; j < bh; j++) epd_grey_pld(p, (size_t)j * stride * 4 + 96);
                if (pld & EPD_GREY_PLD_DST) epd_grey_pld_dst(o, pw);
                if (full) {
                    int grey = epd_grey_neon_q(p, stride, lum, q, &wt);
                    epd_grey_turn8(grey ? g : lut, q, 8, o, pw);
                } else {        /* the rect's edge: its pixels alone, padded */
                    uint32_t part[64] = { 0 };
                    for (int j = 0; j < bh; j++) memcpy(part + 8 * j, p + (size_t)j * stride, (size_t)bw * 4);
                    int grey = epd_grey_neon_q(part, 8, lum, q, &wt);
                    epd_grey_turn_part(grey ? g : lut, q, 8, dst, pw, x + tx, y + ty + sb, bw, bh);
                }
            }
        }
    }
}
#endif
#endif
