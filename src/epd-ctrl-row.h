/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-ctrl-row: the per-pixel work of epd-be-ctrl.h, a row at a time. A pixel
 * changes when its high nibble (the 16 greys) does; "full": every one counts.
 * NEON on arm64 and, where the processor has it, on 32-bit ARM (asked once: an
 * armv7 build may run without); the scalar form gives the same bytes
 * (test/epd-ctrl-test). Header only. */
#ifndef EPD_CTRL_ROW_H
#define EPD_CTRL_ROW_H
#include <stdint.h>
#include <string.h>

enum { ROW_ANY = 1,             /* something changes */
       ROW_TO_GREY = 2,         /* ... to a value that is neither black nor white */
       ROW_FROM_GREY = 4 };     /* ... from one */

static inline int ctrl_bw(uint8_t v) { return (v >> 4) == 0 || (v >> 4) == 15; }
/* the nearest of the four greys GC4 shows */
static inline uint8_t ctrl_grey4(uint8_t v) { return (uint8_t)((v + 40) / 80 * 80); }

static unsigned row_look_c(const uint8_t *n, const uint8_t *o, const uint8_t *s, int w, int full)
{
    unsigned r = 0;
    for (int x = 0; x < w; x++)
        if (full || (n[x] ^ o[x]) & 0xf0) r |= ROW_ANY | (ctrl_bw(n[x]) ? 0 : ROW_TO_GREY) | (ctrl_bw(s[x]) ? 0 : ROW_FROM_GREY);
    return r;
}
static void row_shows_c(uint8_t *v, const uint8_t *n, const uint8_t *o, const uint8_t *s, int w, int grey4, int full)
{
    for (int x = 0; x < w; x++) v[x] = !full && !((n[x] ^ o[x]) & 0xf0) ? s[x] : grey4 ? ctrl_grey4(n[x]) : n[x];
}
static void row_took_c(const uint8_t *n, uint8_t *o, uint8_t *s, int w, int grey4, int full)
{
    for (int x = 0; x < w; x++) {
        if (!full && !((n[x] ^ o[x]) & 0xf0)) continue;
        s[x] = grey4 ? ctrl_grey4(n[x]) : n[x];
        o[x] = n[x];
    }
}

#if defined(__aarch64__) || (defined(__arm__) && __ARM_ARCH >= 7)
#include <arm_neon.h>
#ifdef __aarch64__
#define ROW_NEON
static inline int row_neon(void) { return 1; }
#else
#include <sys/auxv.h>
#define ROW_NEON __attribute__((target("fpu=neon")))
static inline int row_neon(void)
{
    static int has = -1;
    if (has < 0) has = getauxval(AT_HWCAP) >> 12 & 1;           /* HWCAP_NEON */
    return has;
}
#endif

ROW_NEON static inline uint8x16_t row_changes(uint8x16_t n, uint8x16_t o, uint8x16_t all)
{
    return vorrq_u8(vtstq_u8(veorq_u8(n, o), vdupq_n_u8(0xf0)), all);
}
ROW_NEON static inline uint8x16_t row_grey(uint8x16_t v)        /* neither black nor white */
{
    uint8x16_t h = vandq_u8(v, vdupq_n_u8(0xf0));
    return vmvnq_u8(vorrq_u8(vceqq_u8(h, vdupq_n_u8(0)), vceqq_u8(h, vdupq_n_u8(0xf0))));
}
ROW_NEON static inline uint8x16_t row_mode(uint8x16_t n, int grey4)
{
    if (!grey4) return n;
    const uint8x16_t step = vdupq_n_u8(80);                     /* (v + 40) / 80 * 80 */
    return vaddq_u8(vandq_u8(vcgeq_u8(n, vdupq_n_u8(40)), step),
                    vaddq_u8(vandq_u8(vcgeq_u8(n, vdupq_n_u8(120)), step), vandq_u8(vcgeq_u8(n, vdupq_n_u8(200)), step)));
}
ROW_NEON static inline int row_set(uint8x16_t m)
{
    uint8x8_t h = vorr_u8(vget_low_u8(m), vget_high_u8(m));
    return vget_lane_u64(vreinterpret_u64_u8(h), 0) != 0;
}
ROW_NEON static unsigned row_look_neon(const uint8_t *n, const uint8_t *o, const uint8_t *s, int w, int full)
{
    const uint8x16_t all = vdupq_n_u8(full ? 0xff : 0);
    uint8x16_t any = vdupq_n_u8(0), to = any, from = any;
    int x = 0;
    for (; x + 16 <= w; x += 16) {
        uint8x16_t nv = vld1q_u8(n + x), d = row_changes(nv, vld1q_u8(o + x), all);
        any = vorrq_u8(any, d);
        to = vorrq_u8(to, vandq_u8(d, row_grey(nv)));
        from = vorrq_u8(from, vandq_u8(d, row_grey(vld1q_u8(s + x))));
    }
    return (row_set(any) ? ROW_ANY : 0) | (row_set(to) ? ROW_TO_GREY : 0) | (row_set(from) ? ROW_FROM_GREY : 0) |
           row_look_c(n + x, o + x, s + x, w - x, full);
}
ROW_NEON static void row_shows_neon(uint8_t *v, const uint8_t *n, const uint8_t *o, const uint8_t *s, int w, int grey4, int full)
{
    const uint8x16_t all = vdupq_n_u8(full ? 0xff : 0);
    int x = 0;
    for (; x + 16 <= w; x += 16) {
        uint8x16_t nv = vld1q_u8(n + x);
        vst1q_u8(v + x, vbslq_u8(row_changes(nv, vld1q_u8(o + x), all), row_mode(nv, grey4), vld1q_u8(s + x)));
    }
    row_shows_c(v + x, n + x, o + x, s + x, w - x, grey4, full);
}
ROW_NEON static void row_took_neon(const uint8_t *n, uint8_t *o, uint8_t *s, int w, int grey4, int full)
{
    const uint8x16_t all = vdupq_n_u8(full ? 0xff : 0);
    int x = 0;
    for (; x + 16 <= w; x += 16) {
        uint8x16_t nv = vld1q_u8(n + x), ov = vld1q_u8(o + x), d = row_changes(nv, ov, all);
        if (!row_set(d)) continue;                              /* (most of an update: nothing to write) */
        vst1q_u8(s + x, vbslq_u8(d, row_mode(nv, grey4), vld1q_u8(s + x)));
        vst1q_u8(o + x, vbslq_u8(d, nv, ov));
    }
    row_took_c(n + x, o + x, s + x, w - x, grey4, full);
}
#define ROW_CALL(f, ...) (row_neon() ? f##_neon(__VA_ARGS__) : f##_c(__VA_ARGS__))
#else
#define ROW_CALL(f, ...) f##_c(__VA_ARGS__)
#endif

static inline unsigned row_look(const uint8_t *n, const uint8_t *o, const uint8_t *s, int w, int full) { return ROW_CALL(row_look, n, o, s, w, full); }
static inline void row_shows(uint8_t *v, const uint8_t *n, const uint8_t *o, const uint8_t *s, int w, int grey4, int full) { ROW_CALL(row_shows, v, n, o, s, w, grey4, full); }
static inline void row_took(const uint8_t *n, uint8_t *o, uint8_t *s, int w, int grey4, int full) { ROW_CALL(row_took, n, o, s, w, grey4, full); }
#endif
