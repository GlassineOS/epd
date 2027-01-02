/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-said-test: what the daemon keeps of the apps' content hints (epd-said.h):
 * the strongest of the said frames that meet stays, an unsaid one takes it back,
 * hints=off, and a flash's area */
#include <stdio.h>
#include "../epd-said.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__); fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); fails++; } } while (0)

static int same(box a, box b) { return a.x0 == b.x0 && a.y0 == b.y0 && a.x1 == b.x1 && a.y1 == b.y1; }

int main(void)
{
    static const int kinds[] = { CONTENT_UI, CONTENT_MOTION, CONTENT_FOLLOW, CONTENT_PAGE, CONTENT_FLASH };  /* weakest first */
    const box win = { 0, 100, 1000, 900 }, body = { 0, 100, 1000, 800 }, foot = { 0, 860, 1000, 900 }, other = { 1100, 0, 1400, 90 };

    /* every pair, over each other: the stronger stays, whichever came first */
    for (int i = 0; i < 5; i++)
        for (int k = 0; k < 5; k++) {
            epd_said s = {0};
            epd_said_frame(&s, kinds[i], win, &body, 1);
            epd_said_frame(&s, kinds[k], win, &foot, 1);
            int want = kinds[i > k ? i : k];
            CHECK(epd_said_at(&s, body) == want, "%s then %s: %s", epd_said_name(kinds[i]), epd_said_name(kinds[k]), epd_said_name(s.kind));
        }
    /* apart from each other: the newest */
    for (int i = 0; i < 5; i++) {
        epd_said s = {0};
        epd_said_frame(&s, CONTENT_FLASH, win, &body, 1);
        epd_said_frame(&s, kinds[i], other, &other, 1);
        CHECK(s.kind == kinds[i] && !epd_said_at(&s, body), "apart, %s: %s", epd_said_name(kinds[i]), epd_said_name(s.kind));
        CHECK(kinds[i] == CONTENT_FLASH ? same(s.flash, other) : box_empty(s.flash), "apart: the old flash area stayed");
    }
    /* the flash's area: its frames' damage inside the surface, not a later page's */
    epd_said s = {0};
    const box dmg[2] = { { 10, 0, 50, 140 }, { 60, 200, 90, 260 } }, both = { 10, 100, 90, 260 };
    epd_said_frame(&s, CONTENT_FLASH, win, dmg, 2);
    CHECK(same(s.flash, both), "flash area %d,%d-%d,%d", s.flash.x0, s.flash.y0, s.flash.x1, s.flash.y1);
    epd_said_frame(&s, CONTENT_PAGE, win, &foot, 1);
    CHECK(same(epd_said_flash(&s, &body, 1), both), "flash then page: the area changed");
    epd_said_frame(&s, CONTENT_FLASH, win, &foot, 1);
    CHECK(same(s.flash, box_union(both, foot)), "two flashes: not both areas");
    CHECK(box_empty(epd_said_flash(&s, &other, 1)), "a read elsewhere takes the flash");
    /* held back: it waits; painted: gone, and the next flash starts anew */
    epd_said_painted(&s, &body, 1);
    CHECK(s.kind == CONTENT_FLASH, "a held flash was dropped");
    epd_said_painted(&s, &other, 1);
    CHECK(!s.kind && box_empty(epd_said_flash(&s, &body, 1)), "painted, still said");
    epd_said_frame(&s, CONTENT_FLASH, win, &foot, 1);
    CHECK(same(s.flash, foot), "a painted flash's area came back");
    /* an unsaid frame: elsewhere it changes nothing, over it it takes it back */
    epd_said_frame(&s, 0, (box){0}, &other, 1);
    CHECK(s.kind == CONTENT_FLASH, "unsaid elsewhere");
    epd_said_frame(&s, 0, (box){0}, &body, 1);
    CHECK(!s.kind, "unsaid over it: still %s", epd_said_name(s.kind));
    epd_said_frame(&s, 7, win, &body, 1);
    CHECK(!s.kind, "an unknown kind");

    /* hints=off: what was said is dropped and nothing is taken; on again: as before */
    unsigned long n = s.n[CONTENT_PAGE];
    epd_said_frame(&s, CONTENT_PAGE, win, &body, 1);
    epd_said_cmd(&s, "@hints=off\n");
    CHECK(!epd_said_at(&s, body), "hints=off: a said frame stayed");
    for (int i = 0; i < 5; i++) {
        epd_said_frame(&s, kinds[i], win, &body, 1);
        CHECK(!epd_said_at(&s, body) && box_empty(epd_said_flash(&s, &body, 1)), "hints=off: %s taken", epd_said_name(kinds[i]));
    }
    CHECK(s.n[CONTENT_PAGE] == n + 1, "hints=off: counted");
    epd_said_cmd(&s, "quiet_ms=100");
    CHECK(s.off, "another line turned hints on");
    epd_said_cmd(&s, "hints=on");
    epd_said_frame(&s, CONTENT_UI, win, &body, 1);
    CHECK(epd_said_at(&s, body) == CONTENT_UI, "hints=on again");

    printf("epd-said: %s\n", fails ? "FAILED" : "ok");
    return fails != 0;
}
