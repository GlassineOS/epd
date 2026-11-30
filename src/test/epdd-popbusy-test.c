/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright GlassineOS contributors
 * epdd-popbusy-test — a popup that opens right behind a motion run's end:
 * glassine-epdd-desktop included (its policy, its action queue of I10, its
 * reads and commits), on a virtual clock, the frames from a buffer of this
 * test (the wl source's view), the stream replaced by a model of the engine:
 * an update claims at a frame boundary once no earlier update over its
 * pixels waits or runs, reads the content plane then (a black/white mode
 * shows only the black and white pixels, the greys are owed to a GC16, as the
 * engine's fit), and runs for its waveform's time. Scenario: a scroll run, its
 * end and flash, 120 ms later a popup (the card and two bar buttons), gone
 * 2 s later, the cleanups. Checked: no grab waits behind the flash (no I10
 * wait longer than a frame), the card's DU goes out at the popup's paint and
 * claims when its pixels come free, its greys come at the quiet cleanup (a
 * GC16 that reads them, after the DU ran), and at the end the content plane
 * and the panel are the app's picture, every pixel. POPBUSY_COEXIST=1: the
 * same scene with coexist=on (the one rule): the card's DU, grab and GC16 at
 * its paint; the grab waits for the DU's claim (I10: here behind the flash),
 * the GC16 claims after the DU ran; nothing lost. */
#define clock_gettime popbusy_clock_gettime     /* (the daemon's clock: virtual) */
#define main desktop_main
#include "../glassine-epdd-desktop.c"
#undef main
#undef clock_gettime

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; fprintf(stderr, "epdd-popbusy: FAIL " __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static int64_t vnow = 1000;
int popbusy_clock_gettime(clockid_t c, struct timespec *t)
{
    (void)c;
    t->tv_sec = vnow / 1000;
    t->tv_nsec = (vnow % 1000) * 1000000;
    return 0;
}
void __wrap_epd_wl_flush(epd_wl *w) { (void)w; }    /* (the frames are this test's buffer) */

/* ---- the engine's model ---- */
#define FRAME_MS 12
#define NUPD 4096
static struct { epd_rect r; int mode, full, owed; int64_t sub, claim, end; } u[NUPD];
static int nu;
static uint8_t panel[PH * PW];          /* what the panel shows (shadow's layout) */
static int ov(epd_rect a, epd_rect b) { return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h; }
static int clipr(epd_rect *r)
{
    if (r->x < 0) { r->w += r->x; r->x = 0; }
    if (r->y < 0) { r->h += r->y; r->y = 0; }
    if (r->x + r->w > PW) r->w = PW - r->x;
    if (r->y + r->h > PH) r->h = PH - r->y;
    return r->w > 0 && r->h > 0;
}
static uint32_t add(epd_rect r, int mode, int full, int owed)
{
    if (!clipr(&r) || nu == NUPD) return 0;
    u[nu].r = r; u[nu].mode = mode; u[nu].full = full; u[nu].owed = owed;
    u[nu].sub = vnow; u[nu].claim = -1; u[nu].end = -1;
    return (uint32_t)++nu;
}
uint32_t epd_stream_submit(epd_stream *s, epd_rect r, int mode, int full) { (void)s; return add(r, mode, full, 0); }
int epd_stream_unclaimed(epd_stream *s, epd_rect r)
{
    (void)s;
    for (int i = 0; i < nu; i++) if (u[i].claim < 0 && ov(u[i].r, r)) return 1;
    return 0;
}
int epd_stream_busy(epd_stream *s, epd_rect r)
{
    (void)s;
    for (int i = 0; i < nu; i++) if ((u[i].claim < 0 || u[i].end > vnow) && ov(u[i].r, r)) return 1;
    return 0;
}
static int bw(uint8_t g) { return g >> 4 == 0 || g >> 4 == 15; }
static int dur(int i)
{
    int b = EPD_MODE_BASE(u[i].mode);
    return b == EPD_GC16 ? (u[i].full ? 1000 : 600) : b == EPD_DU4 ? 250 : b == EPD_DU ? 150 : 50;
}
static void claim(int i)
{
    epd_rect r = u[i].r, o = { 0, 0, 0, 0 };
    int exact = EPD_MODE_BASE(u[i].mode) == EPD_GC16, x0 = PW, y0 = PH, x1 = -1, y1 = -1;
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) {
            uint8_t g = shadow[(size_t)y * PW + x];
            if (exact || bw(g)) panel[(size_t)y * PW + x] = g;
            else if (panel[(size_t)y * PW + x] != g) {          /* owed: the engine's GC16 */
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
        }
    u[i].claim = vnow;
    u[i].end = vnow + dur(i);
    if (x1 >= 0) { o = (epd_rect){ x0, y0, x1 - x0 + 1, y1 - y0 + 1 }; add(o, EPD_GC16, 0, 1); }
}
static void eng_tick(void)
{
    if (vnow % FRAME_MS) return;
    for (int i = 0; i < nu; i++) {
        if (u[i].claim >= 0) continue;
        int ok = 1;
        for (int j = 0; j < i && ok; j++) ok = !((u[j].claim < 0 || u[j].end > vnow) && ov(u[j].r, u[i].r));
        if (ok) claim(i);
    }
}

/* ---- the app's picture (the frame buffer, shadow's layout) ---- */
static const box chr = { 0, 994, 1402, 1870 };                  /* the scrolling part of the page */
static const box hint = { 659, 87, 1399, 1190 };                /* the popup's window (its hint) */
static const box card = { 676, 103, 1383, 1173 }, bar1 = { 1319, 13, 1386, 71 }, bar2 = { 291, 32, 904, 51 };
static uint8_t page_v(int px, int py, int off)
{
    int y = py + off;
    if ((px / 100 + y / 100) % 5 == 0) return 0x80;             /* a picture: greys */
    return (y / 20) % 3 == 0 && (px / 8) % 2 ? 0x00 : 0xff;     /* text lines */
}
static uint8_t card_v(int px, int py) { return (px / 40 + py / 40) % 3 == 0 ? 0x00 : (px / 40 + py / 40) % 3 == 1 ? 0xff : 0x80; }
static size_t at(int px, int py) { return (size_t)px * PW + (PW - 1 - py); }
static int scroll_off;
static void paint_app(int popup)
{
    for (int px = 0; px < PH; px++)
        for (int py = 0; py < PW; py++) {
            int in = py >= chr.y0 && py < chr.y1 && px >= chr.x0 && px < chr.x1;
            uint8_t v = page_v(px, py, in ? scroll_off : 0);
            if (popup) {
                if (px >= card.x0 && px < card.x1 && py >= card.y0 && py < card.y1) v = card_v(px, py);
                if (px >= bar1.x0 && px < bar1.x1 && py >= bar1.y0 && py < bar1.y1) v = 0x60;
                if (px >= bar2.x0 && px < bar2.x1 && py >= bar2.y0 && py < bar2.y1) v = 0xa0;
            }
            wlsrc[at(px, py)] = v;
        }
}
static epd_rect pr(box b) { return (epd_rect){ PW - b.y1, b.x0, b.y1 - b.y0, b.x1 - b.x0 }; }

/* ---- the main loop's part: damage, the burst it asks for, the steps ---- */
static boxlist pend;
static int64_t first_dmg;
static int moving, calm;
static int64_t popup_paint_t = -1;      /* the popup's burst */
static void damage(box b)
{
    if (!pend.n) first_dmg = vnow;
    list_add(&pend, b);
    pol_damage(&pol, vnow);
}
static void do_burst(void)
{
    boxlist hold = {0};
    dfr_split(&pend, &hold);            /* (over a waiting action: held, as the loop does) */
    burst_in in = { .now = vnow, .pm = PM_AUTO, .moving = moving, .speed = moving ? 1.2 : 0, .calm = calm };
    frame f[MAXBOX];
    int n = 0;
    for (int i = 0; i < pend.n; i++) {
        f[n] = snap(NULL, None, pend.b[i], 0);
        if (!f[n].g) continue;
        in.pwin = n ? box_union(in.pwin, pend.b[i]) : pend.b[i];
        n++;
    }
    pthread_mutex_lock(&buf_mu);
    for (int i = 0; i < n; i++) scan(&f[i], 0, &in.ch);
    pthread_mutex_unlock(&buf_mu);
    actions out = {0};
    int how = pol_burst(&pol, &in, &out);
    dz_prep(f, n, how);
    pthread_mutex_lock(&buf_mu);
    for (int i = 0; i < n; i++) commit(&f[i], 0, how);
    pthread_mutex_unlock(&buf_mu);
    dz_prep_drop();
    run_actions(NULL, None, &out);
    pend = hold;
    if (pend.n) first_dmg = vnow;
}
static void tick(int ms)
{
    for (int k = 0; k < ms; k++) {
        vnow++;
        eng_tick();
        if (dfr.n) dfr_step(NULL, None, 0);
        actions o = {0};
        int st = pol_step(&pol, vnow, 0, pend.n, first_dmg, &o);
        run_actions(NULL, None, &o);
        if (st == STEP_BURST) do_burst();
        else if (st == STEP_DROP) pend.n = 0;
    }
}
static int idle(void)
{
    for (int i = 0; i < nu; i++) if (u[i].claim < 0 || u[i].end > vnow) return 0;
    return !dfr.n && !pend.n;
}

int main(void)
{
    set_gamma(1.8);
    pol_init(&pol, PH, PW);
    pol.has_engine = 1;
    pol.whole = 1;
    pol.area_busy = area_busy;          /* (as desktop_main) */
    int co = getenv("POPBUSY_COEXIST") && atoi(getenv("POPBUSY_COEXIST"));
    pol.coexist = co;                   /* (the loop's copy of the stream's coexist) */
    pol_config(&pol, "burst=auto du_max=0.030 flash_min=0.350 clean=partial cut=auto/0 dither=on idle_ms=400 pace=engine "
                     "motion=adaptive run_ms=100 run_fold=1 run_end=partial quiet_ms=0 quiet_after=5000 mmin=a2_2 mmax=a2_2");
    static uint8_t app[PH * PW];
    wlsrc = app; wl_base = app; wl_st = PW;
    wl = (epd_wl *)app;                 /* (the frames: snap_wl's view of app) */
    eng = epd_stream_open("none", 24, 0);
    epd_stream_set_content(eng, shadow, PW);
    memset(shadow, 0xff, sizeof shadow);
    memset(panel, 0xff, sizeof panel);
    paint_app(0);
    tick(2500);                         /* (the first full refresh, then rest) */

    /* the scroll: a run */
    moving = 1;
    for (int s = 0; s < 30; s++) {
        pol_input(&pol, vnow);
        scroll_off += 24;
        paint_app(0);
        damage(chr);
        tick(25);
    }
    moving = 0;
    CHECK(pol.state == S_RUN, "the scroll: no run (state %s)", state_name(pol.state));
    int64_t t_scroll = vnow;
    while (pol.state == S_RUN && vnow - t_scroll < 5000) tick(1);
    int64_t t_end = vnow;
    int flash = -1;
    tick(120);
    for (int i = 0; i < nu; i++)
        if (u[i].sub >= t_end && EPD_MODE_BASE(u[i].mode) == EPD_GC16 && !u[i].owed && ov(u[i].r, pr(chr))) { flash = i; break; }
    CHECK(flash >= 0, "the run's end: no GC16 over the run's area within 120 ms");

    /* the popup, 120 ms after the run's end */
    unsigned long w0 = dfr.waits, s0 = dfr.ms_sum;
    dfr.ms_max = 0;
    calm = 1;
    pol_popup(&pol, hint, vnow);
    paint_app(1);
    int n_pop = nu;
    damage(card); damage(bar1); damage(bar2);
    int64_t t_hint = vnow;
    while (nu == n_pop && vnow - t_hint < 500) tick(1);
    popup_paint_t = vnow;
    tick(2000);
    /* gone, 2 s later */
    int n_gone = nu;
    pol_popup_gone(&pol, hint, vnow);
    paint_app(0);
    damage(card); damage(bar1); damage(bar2);
    calm = 0;
    tick(3000);
    for (int k = 0; k < 5000 && !idle(); k++) tick(1);
    CHECK(idle(), "the engine never came to rest");

    /* the card's DU: out at the popup's paint, claimed as soon as its pixels came free */
    int du = -1;
    for (int i = n_pop; i < n_gone && du < 0; i++)
        if (EPD_MODE_BASE(u[i].mode) != EPD_GC16 && ov(u[i].r, pr(card))) du = i;
    int64_t free_t = 0;
    for (int j = 0; du >= 0 && j < du; j++) if (ov(u[j].r, u[du].r) && u[j].end > free_t) free_t = u[j].end;
    CHECK(du >= 0 && u[du].sub == popup_paint_t, "the card's DU: #%d submitted at %lld (the popup's paint %lld)", du,
          du >= 0 ? (long long)u[du].sub : -1LL, (long long)popup_paint_t);
    CHECK(du >= 0 && u[du].claim >= free_t && u[du].claim < free_t + FRAME_MS, "the card's DU claimed at %lld, its pixels free at %lld",
          du >= 0 ? (long long)u[du].claim : -1LL, (long long)free_t);
    /* its greys: a GC16 over the card (no owed one), after the DU ran, reading them */
    int gc = -1;
    for (int i = du + 1; du >= 0 && i < n_gone && gc < 0; i++)
        if (EPD_MODE_BASE(u[i].mode) == EPD_GC16 && !u[i].owed && ov(u[i].r, pr(card))) gc = i;
    if (!co)
        CHECK(gc >= 0 && u[gc].sub >= u[du].end, "the card's greys: GC16 #%d submitted at %lld, the DU ran until %lld", gc,
              gc >= 0 ? (long long)u[gc].sub : -1LL, du >= 0 ? (long long)u[du].end : -1LL);
    else                                /* (its grab waited for the DU's claim, the GC16 for the DU's end) */
        CHECK(gc >= 0 && u[gc].sub >= u[du].claim && u[gc].sub < u[du].claim + 2 * FRAME_MS && u[gc].claim >= u[du].end,
              "the card's greys (coexist): GC16 #%d submitted at %lld, claimed %lld; the DU claimed %lld, ran until %lld", gc,
              gc >= 0 ? (long long)u[gc].sub : -1LL, gc >= 0 ? (long long)u[gc].claim : -1LL, du >= 0 ? (long long)u[du].claim : -1LL,
              du >= 0 ? (long long)u[du].end : -1LL);
    /* no grab waited behind the flash (I10: none longer than a frame; the bars'
     * own DU claims at the next frame) */
    unsigned long waits = dfr.waits - w0, wsum = dfr.ms_sum - s0, wmax = dfr.ms_max;
    /* coexist: the card's grab waits for its DU's claim (behind the flash),
     * nothing else does: the bars' grabs and GC16s in the same burst go out
     * within a frame (the deferral is per area, not per action list) */
    int bars_late = 0, ngc = 0;               /* (ngc: GC16s after the popup, each behind a grab) */
    for (int i = n_pop; i < nu; i++) ngc += EPD_MODE_BASE(u[i].mode) == EPD_GC16 && !u[i].owed;
    for (int i = n_pop; co && i < n_gone; i++)
        if (EPD_MODE_BASE(u[i].mode) == EPD_GC16 && !u[i].owed && (ov(u[i].r, pr(bar1)) || ov(u[i].r, pr(bar2))) && !ov(u[i].r, pr(card)))
            bars_late += u[i].sub > popup_paint_t + FRAME_MS;
    int64_t card_w = du >= 0 ? u[du].claim - popup_paint_t : -1;
    if (co) CHECK(!bars_late && ngc > 0 && wsum - wmax <= (unsigned long)(FRAME_MS * (ngc - 1)) && wmax + FRAME_MS >= (unsigned long)card_w && wmax <= (unsigned long)card_w + FRAME_MS,
                  "I10 after the popup (coexist): %d bar GC16s later than a frame, %lu waits, %lu ms total, max %lu (want the card's grab only: "
                  "its DU's claim %lld ms after the paint, every other <= %d ms: %d GC16s)", bars_late, waits, wsum, wmax, (long long)card_w, FRAME_MS, ngc);
    if (!co) CHECK(wmax <= FRAME_MS, "I10 after the popup: %lu waits, %lu ms total, max %lu (want none longer than a frame)", waits, wsum, wmax);
    /* nothing lost: the content plane and the panel are the app's picture */
    long gbad = 0, pbad = 0;
    for (size_t i = 0; i < sizeof shadow; i++) { gbad += shadow[i] != app[i]; pbad += panel[i] != app[i]; }
    if (getenv("POPBUSY_V")) {         /* (the updates, and where the picture is wrong) */
        for (int i = 0; i < nu; i++) fprintf(stderr, "  #%d mode %d full %d owed %d %d,%d %dx%d sub %lld claim %lld end %lld\n", i, EPD_MODE_BASE(u[i].mode), u[i].full, u[i].owed,
                                             u[i].r.x, u[i].r.y, u[i].r.w, u[i].r.h, (long long)u[i].sub, (long long)u[i].claim, (long long)u[i].end);
        int x0 = PW, y0 = PH, x1 = -1, y1 = -1;
        for (int y = 0; y < PH; y++) for (int x = 0; x < PW; x++) if (shadow[(size_t)y * PW + x] != app[(size_t)y * PW + x]) {
            x0 = x < x0 ? x : x0; x1 = x > x1 ? x : x1; y0 = y < y0 ? y : y0; y1 = y > y1 ? y : y1;
        }
        fprintf(stderr, "  plane differs over panel %d,%d-%d,%d\n", x0, y0, x1, y1);
        long zc = 0, zb = 0, zr = 0, zo = 0;
        for (int px = 0; px < PH; px++) for (int py = 0; py < PW; py++) {
            if (shadow[at(px, py)] == app[at(px, py)]) continue;
            if (px >= card.x0 && px < card.x1 && py >= card.y0 && py < card.y1) zc++;
            else if ((px >= bar1.x0 && px < bar1.x1 && py >= bar1.y0 && py < bar1.y1) || (px >= bar2.x0 && px < bar2.x1 && py >= bar2.y0 && py < bar2.y1)) zb++;
            else if (py >= chr.y0) zr++;
            else zo++;
        }
        fprintf(stderr, "  wrong: card %ld bars %ld run area %ld other %ld\n", zc, zb, zr, zo);
    }
    CHECK(gbad == 0 && pbad == 0, "at rest: %ld pixels of the content plane and %ld of the panel are not the app's", gbad, pbad);
    fprintf(stderr, "epdd-popbusy: run end at %lld, flash #%d %lld..%lld; popup paint at %lld (%lld ms after the end): card DU #%d "
            "claimed %lld, greys GC16 #%d at %lld; I10 after the popup %lu waits, %lu ms, max %lu; %d updates; %s\n",
            (long long)t_end, flash, flash >= 0 ? (long long)u[flash].claim : -1LL, flash >= 0 ? (long long)u[flash].end : -1LL,
            (long long)popup_paint_t, (long long)(popup_paint_t - t_end), du, du >= 0 ? (long long)u[du].claim : -1LL, gc,
            gc >= 0 ? (long long)u[gc].sub : -1LL, waits, wsum, wmax, nu, fails ? "FAIL" : "ok");
    if (co) fprintf(stderr, "epdd-popbusy: coexist=on: the card's grab waited for its DU's claim (I10), the GC16 claimed at %lld\n",
                    gc >= 0 ? (long long)u[gc].claim : -1LL);
    return fails != 0;
}
