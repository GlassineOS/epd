/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-commit-row: what a commit makes of a row of greys. Plain loops the compiler
 * vectorizes. An armv7 build may run without NEON, so there each loop is compiled twice
 * and the processor is asked once (epd-ctrl-row.h); both give the same bytes
 * (test/epd-commit-row-test). Header only. */
#ifndef EPD_COMMIT_ROW_H
#define EPD_COMMIT_ROW_H
#include "epd-ctrl-row.h"

#define COMMIT_BODY static inline __attribute__((always_inline))
/* commit's rows, branch-free (byte masks: 0xff = true), so they vectorize;
 * shadow = what the pixel becomes */
#define M8(c) ((uint8_t)-(uint8_t)(c))
COMMIT_BODY long commit_bw_row_body(uint8_t *restrict sh, const uint8_t *restrict g, int n)
{
    unsigned left = 0;
    for (int i = 0; i < n; i++) {
        uint8_t v = g[i], s = sh[i], hv = v >> 4;
        uint8_t keep = M8(((s ^ v) >> 4) != 0) & M8(hv != 0) & M8(hv != 15);
        left += keep & 1;
        sh[i] = (uint8_t)((s & keep) | (v & ~keep));
    }
    return left;
}
/* greys to q (C_Q4: ordered dither to 0/85/170/255, else black/white at thr);
 * !all: an unchanged pixel stays */
COMMIT_BODY void commit_q4_row_body(uint8_t *restrict sh, const uint8_t *restrict g, const uint8_t *restrict thr, int n, uint8_t all)
{
    for (int i = 0; i < n; i++) {
        uint8_t v = g[i], s = sh[i], hv = v >> 4;
        uint16_t t3 = (uint16_t)(v * 3);
        uint16_t k = (uint16_t)((t3 >= 255) + (t3 >= 510) + (t3 >= 765));
        k = (uint16_t)(k + ((uint16_t)(t3 - k * 255) > thr[i]));
        uint8_t q = (uint8_t)(k * 85);
        uint8_t bw = M8(hv == 0) | M8(hv == 15), stay = M8(s == v) & (uint8_t)~all;
        uint8_t nv = (uint8_t)((v & bw) | (q & ~bw));
        sh[i] = (uint8_t)((s & stay) | (nv & ~stay));
    }
}
COMMIT_BODY void commit_bw2_row_body(uint8_t *restrict sh, const uint8_t *restrict g, const uint8_t *restrict thr, int n, uint8_t all)
{
    for (int i = 0; i < n; i++) {
        uint8_t v = g[i], s = sh[i], hv = v >> 4;
        uint8_t q = M8(v > thr[i]);
        uint8_t bw = M8(hv == 0) | M8(hv == 15), stay = M8(s == v) & (uint8_t)~all;
        uint8_t nv = (uint8_t)((v & bw) | (q & ~bw));
        sh[i] = (uint8_t)((s & stay) | (nv & ~stay));
    }
}

/* commit_bw2_row with dizzy's dots l (levels 0 / 30, maybe | EPD_DZ_FIXED)
 * for the threshold (restrict: the plain loop in commit_dizzy didn't
 * vectorize, 16 ms a commit on the device) */
COMMIT_BODY void commit_dz_row_body(uint8_t *restrict sh, const uint8_t *restrict g, const uint8_t *restrict l, int n, uint8_t all)
{
    for (int i = 0; i < n; i++) {
        uint8_t v = g[i], s = sh[i], hv = v >> 4;
        uint8_t q = M8((l[i] & 0x7f) != 0);
        uint8_t bw = M8(hv == 0) | M8(hv == 15), stay = M8(s == v) & (uint8_t)~all;
        uint8_t nv = (uint8_t)((v & bw) | (q & ~bw));
        sh[i] = (uint8_t)((s & stay) | (nv & ~stay));
    }
}

#define COMMIT_O3 __attribute__((optimize("O3")))
#if defined(__arm__) && __ARM_ARCH >= 7
#define COMMIT_ROW(type, name, params, args) \
    COMMIT_O3 static type name##_c params { return name##_body args; } \
    COMMIT_O3 ROW_NEON static type name##_neon params { return name##_body args; } \
    static inline type name params { return row_neon() ? name##_neon args : name##_c args; }
#else
#define COMMIT_ROW(type, name, params, args) COMMIT_O3 static type name params { return name##_body args; }
#endif
COMMIT_ROW(long, commit_bw_row, (uint8_t *restrict sh, const uint8_t *restrict g, int n),
           (sh, g, n))
COMMIT_ROW(void, commit_q4_row, (uint8_t *restrict sh, const uint8_t *restrict g, const uint8_t *restrict thr, int n, uint8_t all),
           (sh, g, thr, n, all))
COMMIT_ROW(void, commit_bw2_row, (uint8_t *restrict sh, const uint8_t *restrict g, const uint8_t *restrict thr, int n, uint8_t all),
           (sh, g, thr, n, all))
COMMIT_ROW(void, commit_dz_row, (uint8_t *restrict sh, const uint8_t *restrict g, const uint8_t *restrict l, int n, uint8_t all),
           (sh, g, l, n, all))
#endif
