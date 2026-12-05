/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* the flash's owed boxes (flash_owe_left / flash_owed_release, epd-engine.c): a flash over pixels
 * still driving owes them; the owed box is held at about one row scanned per frame (its row hint),
 * not rescanned from the top; once idle they are flashed and nothing stays stale. Prints the
 * time of one flash_owe_left over the full panel and of one held release, with and without the hint.
 * epd-flash-owed-test WBF   exit 0 = ok */
#include "../epd-engine.c"
#include <time.h>
static uint8_t img[EPD_W * EPD_H];
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL " __VA_ARGS__); printf("\n"); } else { printf("ok   " __VA_ARGS__); printf("\n"); } } while (0)
static double now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
static void drain(epd_engine *e) { while (epd_schedule(e) || !epd_idle(e)) epd_advance(e, NULL, NULL); }
static long nstale(epd_engine *e) { long n = 0; for (size_t i = 0; i < EPD_NPX; i++) n += epd_px_stale(e, i); return n; }
int main(int c, char **v)
{
    if (c < 2) return 2;
    FILE *f = fopen(v[1], "rb"); fseek(f, 0, 2); long n = ftell(f); rewind(f);
    uint8_t *w = malloc(n); if (fread(w, 1, n, f) != (size_t)n) return 2; fclose(f);
    epd_engine *e = calloc(1, sizeof *e);
    if (epd_init(e, w, n, 28)) return 2;
    epd_set_content(e, img, EPD_W);
    epd_rect all = { 0, 0, EPD_W, EPD_H };
    memset(img, 255, sizeof img);
    epd_submit(e, all, EPD_GC16, 1); drain(e);          /* all white, exact */
    /* the bottom rows driven by A2 and left running: stale and busy */
    for (int y = EPD_H - 6; y < EPD_H; y++) for (int x = 0; x < EPD_W; x++) img[(size_t)y * EPD_W + x] = 0;
    epd_rect bot = { 0, EPD_H - 6, EPD_W, 6 };
    epd_submit(e, bot, EPD_A2, 0); epd_schedule(e);
    CHECK(epd_px_busy(e, (size_t)(EPD_H - 1) * EPD_W) && epd_px_stale(e, (size_t)(EPD_H - 1) * EPD_W), "bottom pixels are stale and in flight");
    /* flash_owe_left over the full panel */
    epd_pend fp = { .r = all, .mode = EPD_GC16, .full = 1, .flash = 1, .id = 0xFFFF };
    double t0 = now_ms();
    flash_owe_left(e, &fp, all);
    double t_owe = now_ms() - t0;
    CHECK(e->nfowed == 1 && e->fowed[0].y == EPD_H - 6 && e->fowed[0].h == 6, "the box is the in-flight rows (y %d h %d)", e->fowed[0].y, e->fowed[0].h);
    printf("     flash_owe_left, full-panel rect: %.2f ms\n", t_owe);
    /* a held full-panel box with the busy pixels in the bottom row: first pass, then held frames */
    e->fowed[0] = all; e->fowed_row[0] = 0; e->flash_owed_rows = 0;
    t0 = now_ms(); flash_owed_release(e); double t_first = now_ms() - t0;
    unsigned long long r1 = e->flash_owed_rows;
    CHECK(e->nfowed == 1 && r1 >= (unsigned long long)(EPD_H - 6), "first pass finds them at the bottom (%llu rows)", r1);
    double t_held = 0, t_old = 0; int F = 20;
    for (int i = 0; i < F; i++) { t0 = now_ms(); flash_owed_release(e); t_held += now_ms() - t0; }
    CHECK(e->flash_owed_rows - r1 == (unsigned long long)F, "held: %llu rows for %d frames", e->flash_owed_rows - r1, F);
    for (int i = 0; i < F; i++) { e->fowed_row[0] = 0; t0 = now_ms(); flash_owed_release(e); t_old += now_ms() - t0; }   /* (no hint: as before) */
    printf("     flash_owed_release, held full-panel box, busy in the bottom rows: %.3f ms/frame with the row hint, %.3f ms/frame rescanning from the top (first pass %.2f ms)\n",
           t_held / F, t_old / F, t_first);
    /* the whole path: the flash over everything, the leftovers flashed when they are idle, nothing stale */
    e->nfowed = 0;
    for (int y = 100; y < 300; y++) for (int x = 300; x < 900; x++) img[(size_t)y * EPD_W + x] = (uint8_t)(((x + y) / 7) & 1 ? 255 : 0);
    epd_rect mid = { 300, 100, 600, 200 };
    epd_submit(e, mid, EPD_A2, 0);
    epd_submit(e, all, EPD_GC16, 2);
    drain(e);
    CHECK(e->nfowed == 0, "no box left");
    CHECK(nstale(e) == 0, "no stale pixel left: %ld", nstale(e));
    CHECK(e->flash_owed_boxes > 0, "the flash owed %llu box(es)", (unsigned long long)e->flash_owed_boxes);
    return fails != 0;
}
