/* epd-refresh.h: which moment gets the full GC16, and when wear alone forces one */
#include <stdio.h>
#include "../epd-refresh.h"
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)
int main(void)
{
    refresher r; rf_init(&r);
    rf_view page = { 1, 1, .8, 100 }, small = { 1, 1, .1, 100 }, rest = { 1, 0, 0, RF_PAUSE_MS }, scroll = { 0, 1, .9, 0 }, game = { 0, 0, 0, 60000 };
    CHECK(rf_moment(&r, 0), "the first moment");
    rf_done(&r, RF_MOMENT, 1000);
    CHECK(!rf_moment(&r, 1000 + RF_GAP_MS - 1) && rf_moment(&r, 1000 + RF_GAP_MS), "the gap");
    /* a clean panel: nothing without a moment */
    CHECK(!rf_due(&r, &page) && !rf_due(&r, &rest) && rf_timeout(&r, &rest) == -1, "clean");
    rf_debt(&r, RF_TILES - 1, 0);
    CHECK(!rf_due(&r, &page), "a few tiles (a clock) count");
    /* worn: hidden in a large change, never in a pause, a small change or a movement */
    rf_debt(&r, RF_TILES, 0);
    CHECK(rf_due(&r, &page) == RF_HIDDEN && !rf_due(&r, &small) && !rf_due(&r, &rest) && !rf_due(&r, &scroll), "worn");
    /* very worn: the pause too, not before it is one */
    rf_debt(&r, 2 * RF_TILES, RF_TILES);
    rf_view soon = rest; soon.quiet = 1200;
    CHECK(rf_due(&r, &rest) == RF_PAUSE && !rf_due(&r, &soon) && !rf_due(&r, &game) && !rf_due(&r, &scroll), "very worn");
    CHECK(rf_timeout(&r, &soon) == RF_PAUSE_MS - 1200 && rf_timeout(&r, &rest) == 0 && rf_timeout(&r, &game) == -1, "the wake-up");
    /* a moment pays the debt, and so postpones the forced one */
    rf_done(&r, RF_MOMENT, 50000);
    CHECK(!rf_due(&r, &rest) && !rf_due(&r, &page), "paid");
    rf_debt(&r, 999, 999);
    r.mode = RF_MOMENTS;
    CHECK(rf_moment(&r, 99999) && !rf_due(&r, &rest) && !rf_due(&r, &page), "refresh=moments");
    r.mode = RF_OFF;
    CHECK(!rf_moment(&r, 99999) && !rf_due(&r, &rest), "refresh=off");
    CHECK(r.n[RF_MOMENT] == 2, "counted %lu", r.n[RF_MOMENT]);
    printf("epd-refresh: %s\n", fails ? "FAILED" : "ok");
    return fails != 0;
}
