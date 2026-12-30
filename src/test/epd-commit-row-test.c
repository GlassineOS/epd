/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-commit-row-test: the vectorized rows of epd-commit-row.h against a pixel at a time:
 * every pair of grey and shadow value, then random rows of every short length and offset. */
#include <stdio.h>
#include <stdlib.h>
#include "../epd-commit-row.h"

enum { N = 400 };
static int bad;

static int bw(uint8_t v) { return v >> 4 == 0 || v >> 4 == 15; }
static uint8_t want(int how, uint8_t s, uint8_t v, uint8_t t, int all)
{
    if (how == 0) return (s ^ v) >> 4 && !bw(v) ? s : v;
    if (s == v && !all) return s;
    if (bw(v)) return v;
    if (how == 1) return v > t ? 255 : 0;
    if (how == 2) return t & 0x7f ? 255 : 0;
    int k = v * 3 / 255;
    return (uint8_t)((k + (v * 3 - k * 255 > t)) * 85);
}
static void row(int how, const uint8_t *s, const uint8_t *g, const uint8_t *t, int n, int all)
{
    static uint8_t buf[N + 64];
    long left = 0, got = 0;
    uint8_t *d = buf + 16 + rand() % 16;
    memset(buf, 0xa5, sizeof buf);
    memcpy(d, s, n);
    if (how == 0) got = commit_bw_row(d, g, n);
    else if (how == 1) commit_bw2_row(d, g, t, n, M8(all));
    else if (how == 2) commit_dz_row(d, g, t, n, M8(all));
    else commit_q4_row(d, g, t, n, M8(all));
    for (int i = 0; i < n; i++) {
        uint8_t w = want(how, s[i], g[i], t[i], all);
        left += how == 0 && (s[i] ^ g[i]) >> 4 && !bw(g[i]);
        if (d[i] != w && bad++ < 5) printf("FAIL: how %d all %d s %d g %d t %d: %d, want %d\n", how, all, s[i], g[i], t[i], d[i], w);
    }
    if (got != left && bad++ < 5) printf("FAIL: left %ld, want %ld\n", got, left);
    if ((d[-1] != 0xa5 || d[n] != 0xa5) && bad++ < 5) printf("FAIL: written outside the row\n");
}

int main(void)
{
    static uint8_t s[N + 16], g[N + 16], t[N + 16];
    for (int how = 0; how < 4; how++)
        for (int all = 0; all < 2; all++) {
            for (int v = 0; v < 256; v++) {
                for (int i = 0; i < 256; i++) { s[i] = (uint8_t)i; g[i] = (uint8_t)v; t[i] = (uint8_t)rand(); }
                row(how, s, g, t, 256, all);
            }
            for (int k = 0; k < 4000; k++) {
                int n = k % N, o = rand() % 16;
                for (int i = 0; i < n + o; i++) { g[i] = (uint8_t)rand(); s[i] = rand() & 1 ? g[i] : (uint8_t)rand(); t[i] = (uint8_t)(rand() % 3 ? rand() : 0); }
                row(how, s + o, g + o, t + o, n, all);
            }
        }
    printf("epd-commit-row: %s\n", bad ? "FAILED" : "ok");
    return bad != 0;
}
