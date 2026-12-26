/* epd-ghost.h: what adds to a place's ghost score, what takes it away, what it adds up to */
#include <stdio.h>
#include <stdlib.h>
#include "../epd-ghost.h"
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)
static uint8_t g[GH_W * GH_H];
static epd_ghost h;
static const gh_box all = { 0, 0, GH_W, GH_H };
static void fill(gh_box b, int v) { for (int y = b.y0; y < b.y1; y++) memset(g + (size_t)y * GH_W + b.x0, v, (size_t)(b.x1 - b.x0)); }
static long sum(gh_box b)
{
    long s = 0;
    for (int y = b.y0 / GH_CELL; y < b.y1 / GH_CELL; y++) for (int x = b.x0 / GH_CELL; x < b.x1 / GH_CELL; x++) s += h.score[y][x];
    return s;
}
static void start(void) { memset(&h, 0, sizeof h); fill(all, 255); epd_ghost_note(&h, g, GH_W, all, GH_ALL, 0); }
static void flip(gh_box b, int cut) { fill(b, 0); epd_ghost_note(&h, g, GH_W, b, GH_FAST, cut); fill(b, 255); epd_ghost_note(&h, g, GH_W, b, GH_FAST, cut); }
int main(void)
{
    gh_box a = { 320, 320, 640, 640 };
    gh_debt d;
    start();
    for (int i = 0; i < 50; i++) epd_ghost_note(&h, g, GH_W, all, GH_FAST, 2);
    CHECK(sum(all) == 0, "updates that change nothing leave a score (%ld)", sum(all));
    flip(a, 2);
    long two = sum(a);
    CHECK(two > 0 && sum(all) == two, "the score is not the changed area's alone");
    start(); flip(a, 0);
    CHECK(sum(a) > 0 && sum(a) < two, "an uncut step leaves as much as a cut one");
    /* the sampling: each 4x4 has one place inside it */
    for (int sy = 0; sy < GH_SH; sy++) for (int sx = 0; sx < GH_SW; sx++) {
        int x, y; gh_at(sx, sy, &x, &y);
        if (x / GH_CELL != sx || y / GH_CELL != sy) { CHECK(0, "sample %d,%d at %d,%d", sx, sy, x, y); return 1; }
    }
    /* worn there and only there */
    start();
    int k = 0;
    while (d = epd_ghost_debt(&h, GH_LIMIT), d.worn < 100 && k < 200) { flip(a, 2); k++; }
    CHECK(d.worn == 100 && d.worst >= GH_LIMIT && !d.very, "after %d: %d worn, %d very, worst %d", k, d.worn, d.very, d.worst);
    CHECK(k > 5 && k < 40, "worn after %d passes over a place", k);
    while (d = epd_ghost_debt(&h, GH_LIMIT), d.very < 100 && k < 200) { flip(a, 2); k++; }
    CHECK(d.very == 100 && d.worn == 100, "very: %d of %d", d.very, d.worn);
    /* a melt takes part of it and only once; a GC16 of every pixel all */
    long b0 = sum(a), b1, b2;
    epd_ghost_note(&h, g, GH_W, a, GH_MELT, 0); b1 = sum(a);
    epd_ghost_note(&h, g, GH_W, a, GH_MELT, 0); b2 = sum(a);
    CHECK(b1 < b0 && b1 > b0 / 2 && b2 == b1, "melts: %ld %ld %ld", b0, b1, b2);
    epd_ghost_note(&h, g, GH_W, a, GH_GC16, 0);
    CHECK(sum(a) == b1, "a partial GC16 that changed nothing cleaned");
    epd_ghost_note(&h, g, GH_W, a, GH_ALL, 0);
    CHECK(sum(all) == 0, "a full one left %ld", sum(all));
    /* the same on busy ground counts for less */
    start();
    for (int y = a.y0; y < a.y1; y++) for (int x = a.x0; x < a.x1; x++) g[(size_t)y * GH_W + x] = (uint8_t)(rand() & 1 ? 255 : 0);
    epd_ghost_note(&h, g, GH_W, a, GH_ALL, 0);
    for (int sy = 80; sy < 160; sy++) for (int sx = 80; sx < 160; sx++) h.score[sy][sx] = 60;
    d = epd_ghost_debt(&h, 1);
    CHECK(d.worst > 5 && d.worst < 45, "text ground: %d", d.worst);
    /* the panel's edges, boxes past them */
    start();
    gh_box e = { GH_W - 130, GH_H - 130, GH_W + 50, GH_H + 50 }, ee = { GH_W - 130, GH_H - 130, GH_W, GH_H };
    for (int i = 0; i < 40; i++) { fill(ee, 0); epd_ghost_note(&h, g, GH_W, e, GH_FAST, 2); fill(ee, 255); epd_ghost_note(&h, g, GH_W, e, GH_FAST, 2); }
    d = epd_ghost_debt(&h, GH_LIMIT);
    CHECK(d.worn >= 9 && d.worn <= 25, "the corner: %d", d.worn);
    for (int i = 0; i < 400; i++) flip(a, 2);
    CHECK(h.score[100][100] == 255, "no end: %d", h.score[100][100]);
    printf("epd-ghost: %s\n", fails ? "FAILED" : "ok");
    return fails != 0;
}
