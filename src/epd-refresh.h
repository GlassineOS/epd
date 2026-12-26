/* The refresher (docs/knobs.md "Full refresh"): when the panel gets its full GC16. Apart from the paints: they choose the
 * fastest and calmest way to show a change, and no model of the panel is right about every pixel, so now and then
 * the whole panel has to be driven, whatever the records say. All there is to choose is when it disturbs least:
 * - a moment: the person did something that interrupts them anyway (an app starts, goes, another screen). It gets the
 *   refresh, at most every gap ms, and what the panel owes is paid;
 * - no moment came and the panel is worn (the ghost score, epd-ghost.h): the next large change of the picture that is
 *   no movement (a page, a tab) takes it along;
 * - very worn: the next pause.
 * Pure: no clock, no engine (epd-refresh-test.c). The daemon holds the paints of a moment until the new screen is
 * there (settle_hold), then draws it once, as this refresh. */
#ifndef EPD_REFRESH_H
#define EPD_REFRESH_H
#include <stdint.h>
#define RF_GAP_MS 5000              /* refresh_gap=: moments sooner after a full refresh get none */
#define RF_TILES 130                /* worn tiles that count as a worn panel: 5 % of it (a clock never does) */
#define RF_LARGE 0.5                /* a change of this much of the screen hides one */
#define RF_PAUSE_MS 5000            /* very worn: no input for this long */
enum { RF_OFF, RF_MOMENTS, RF_ALL };            /* refresh=off|moments|all */
enum { RF_NONE, RF_MOMENT, RF_HIDDEN, RF_PAUSE };
typedef struct { int mode, gap; int64_t last; int worn, very; unsigned long n[4]; } refresher;
/* still: no run, no finger, wheel, pen or game going on; change: the share of the screen waiting to be painted; quiet: ms since input */
typedef struct { int still, waiting; double change; int64_t quiet; } rf_view;

static inline void rf_init(refresher *r) { *r = (refresher){ .mode = RF_ALL, .gap = RF_GAP_MS, .last = -100000000 }; }
static inline int rf_moment(const refresher *r, int64_t now) { return r->mode != RF_OFF && now - r->last >= r->gap; }
static inline void rf_debt(refresher *r, int worn, int very) { r->worn = worn >= RF_TILES; r->very = very >= RF_TILES; }
static inline int rf_due(const refresher *r, const rf_view *v)
{
    if (r->mode != RF_ALL || !v->still) return RF_NONE;
    if (r->worn && v->waiting && v->change >= RF_LARGE) return RF_HIDDEN;
    if (r->very && !v->waiting && v->quiet >= RF_PAUSE_MS) return RF_PAUSE;
    return RF_NONE;
}
/* ms until rf_due has to be asked again without an event, -1: never */
static inline int rf_timeout(const refresher *r, const rf_view *v)
{
    if (r->mode != RF_ALL || !r->very || !v->still || v->waiting) return -1;
    return v->quiet >= RF_PAUSE_MS ? 0 : (int)(RF_PAUSE_MS - v->quiet);
}
/* any full GC16 was sent, whoever asked for it */
static inline void rf_done(refresher *r, int why, int64_t now) { r->last = now; r->worn = r->very = 0; r->n[why]++; }
#endif
