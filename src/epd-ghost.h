/* Ghost score (docs/knobs.md "Ghost clean-up"): an estimate of the ghost each place of the panel holds, from what was
 * driven there. Optical only: the DC record has no part in it. One sample per 4x4 pixels (shifted from row to row,
 * so text lines and grids do not line up with them) keeps its own history: the level it last took and a score
 * (0..255) that grows with every fast step that changed it, shrinks with a melt and is gone with a GC16 that drove it.
 * The weights are first guesses, to be fitted to what the eye or a photo of the panel says.
 * Summed up per 32x32 tile (what the refresher goes by, epd-refresh.h): the mean score of its samples, each weighted by how well a ghost shows there (most
 * on flat white and light grey, hardly inside text). Header only, no engine, no allocation: epd-ghost-test.c */
#ifndef EPD_GHOST_H
#define EPD_GHOST_H
#include <stdint.h>
#include <string.h>

#define GH_W 1872                   /* the panel */
#define GH_H 1404
#define GH_CELL 4
#define GH_SW (GH_W / GH_CELL)      /* samples a row */
#define GH_SH (GH_H / GH_CELL)
#define GH_TILE 8                   /* samples a tile side (32 px) */
#define GH_TW ((GH_SW + GH_TILE - 1) / GH_TILE)
#define GH_TH ((GH_SH + GH_TILE - 1) / GH_TILE)
#define GH_LIMIT 60                 /* a tile's weighted mean that counts as worn (ghost_limit=) */

enum { GH_FAST, GH_MELT, GH_GC16, GH_ALL };     /* what drove it: a fast step, a melt, a partial GC16, a GC16 of every pixel */
typedef struct {
    uint8_t lev[GH_SH][GH_SW];      /* the 4-bit level a sample took last */
    uint8_t fast[GH_SH][GH_SW];     /* a fast step changed it since its last melt or GC16 (a melt drives only these again) */
    uint8_t score[GH_SH][GH_SW];
    int on;                         /* lev holds the picture */
} epd_ghost;
typedef struct { int x0, y0, x1, y1; } gh_box;
typedef struct { int worn, very, worst; } gh_debt;      /* tiles at or over the limit, over twice the limit, the highest tile */

/* one offset a sample row, for x and y (a row's samples are one line of the picture: the pass vectorizes) */
static inline void gh_at(int sx, int sy, int *x, int *y)
{
    static const uint8_t ox[8] = { 0, 2, 1, 3, 2, 0, 3, 1 }, oy[8] = { 1, 3, 0, 2, 0, 3, 1, 2 };
    *x = sx * GH_CELL + ox[sy & 7]; *y = sy * GH_CELL + oy[sy & 7];
}
/* a fast step's points: n = the frames it was cut to (0: the uncut DU or A2, DU_DIRECT counts as one) */
static inline int gh_fast_points(int n) { return n <= 0 || n >= 8 ? 1 : n >= 4 ? 2 : 3; }

/* an update of b (panel px, half open) to the picture g (stride s) was sent */
static inline void epd_ghost_note(epd_ghost *h, const uint8_t *g, int s, gh_box b, int kind, int n)
{
    if (b.x0 < 0) b.x0 = 0;
    if (b.y0 < 0) b.y0 = 0;
    if (b.x1 > GH_W) b.x1 = GH_W;
    if (b.y1 > GH_H) b.y1 = GH_H;
    if (!h->on) {                   /* the first update: the picture as it is, nothing known before it */
        for (int sy = 0; sy < GH_SH; sy++)
            for (int sx = 0; sx < GH_SW; sx++) { int x, y; gh_at(sx, sy, &x, &y); h->lev[sy][sx] = g[(size_t)y * s + x] >> 4; }
        memset(h->score, 0, sizeof h->score);
        memset(h->fast, 0, sizeof h->fast);
        h->on = 1;
    }
    const uint8_t pts = (uint8_t)gh_fast_points(n);
    for (int sy = b.y0 / GH_CELL; sy < GH_SH && sy * GH_CELL < b.y1; sy++) {
        int ox, y;
        gh_at(0, sy, &ox, &y);
        if (y < b.y0 || y >= b.y1) continue;
        int s0 = (b.x0 - ox + GH_CELL - 1) / GH_CELL, s1 = (b.x1 - 1 - ox + GH_CELL) / GH_CELL;     /* samples with x0 <= x < x1 */
        if (b.x0 <= ox) s0 = 0;
        if (b.x1 <= ox || s1 <= s0) continue;
        const uint8_t *restrict p = g + (size_t)y * s + ox + (size_t)s0 * GH_CELL;
        uint8_t *restrict lv = h->lev[sy] + s0, *restrict q = h->score[sy] + s0, *restrict f = h->fast[sy] + s0;
        const int m = s1 - s0;
        uint8_t l[GH_SW];
        for (int i = 0; i < m; i++) l[i] = p[GH_CELL * i] >> 4;
        if (kind == GH_FAST) for (int i = 0; i < m; i++) {
            uint8_t c = l[i] != lv[i], v = (uint8_t)(q[i] + (c ? pts : 0));
            q[i] = v < q[i] ? 255 : v; f[i] |= c; lv[i] = l[i];
        } else if (kind == GH_MELT) for (int i = 0; i < m; i++) {
            uint8_t c = l[i] != lv[i], v = (uint8_t)(q[i] - (q[i] >> 2) + c);
            q[i] = c | f[i] ? v : q[i]; f[i] = 0; lv[i] = l[i];
        } else if (kind == GH_GC16) for (int i = 0; i < m; i++) {
            uint8_t c = l[i] != lv[i];
            q[i] = c ? 0 : q[i]; f[i] = c ? 0 : f[i]; lv[i] = l[i];
        } else { memset(q, 0, (size_t)m); memset(f, 0, (size_t)m); memcpy(lv, l, (size_t)m); }
    }
}

/* how well a ghost shows at a sample (0..4): flat white / light grey 4, other flat ground 2, text and pictures 1 */
static inline int gh_seen(const epd_ghost *h, int sx, int sy)
{
    int l = h->lev[sy][sx], r = h->lev[sy][sx + 1 < GH_SW ? sx + 1 : sx - 1], d = h->lev[sy + 1 < GH_SH ? sy + 1 : sy - 1][sx];
    int flat = (l > r ? l - r : r - l) <= 1 && (l > d ? l - d : d - l) <= 1;
    return !flat ? 1 : l >= 11 ? 4 : 2;
}
static inline int gh_tile(const epd_ghost *h, int tx, int ty)
{
    long v = 0, n = 0;
    for (int sy = ty * GH_TILE; sy < (ty + 1) * GH_TILE && sy < GH_SH; sy++)
        for (int sx = tx * GH_TILE; sx < (tx + 1) * GH_TILE && sx < GH_SW; sx++) { v += h->score[sy][sx] * gh_seen(h, sx, sy); n++; }
    return n ? (int)(v / (4 * n)) : 0;
}

static inline gh_debt epd_ghost_debt(const epd_ghost *h, int limit)
{
    gh_debt d = { 0, 0, 0 };
    for (int ty = 0; h->on && ty < GH_TH; ty++)
        for (int tx = 0; tx < GH_TW; tx++) {
            int v = gh_tile(h, tx, ty);
            if (v > d.worst) d.worst = v;
            d.worn += v >= limit; d.very += v >= 2 * limit;
        }
    return d;
}
#endif
