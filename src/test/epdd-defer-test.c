/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright GlassineOS contributors
 * epdd-defer-test — glassine-epdd-desktop's grab waits for the claim (I10):
 * the daemon included, the stream stubbed (epd-stream-stub.c) with this
 * test's own submit and claim model: every submit is recorded with the
 * panel content (shadow) as it is then, and stays unclaimed until the test
 * says the engine claimed. A popup's paint (the main loop's burst: a fast
 * paint, the grab, a GC16; the frames from a buffer of this test, the wl
 * source's view) over an area with an update that has not claimed; meanwhile
 * a burst elsewhere, damage over the area
 * and beside it (dfr_split), an action list over the area, and a pen stroke
 * into the area; then the claim. Checked: the order of the submits, what
 * each one read, and that the grab kept the pen's ink. ("DU" below: a DU or
 * its cut, A2/A2_OR_DU.) */
#define main desktop_main
#include "../glassine-epdd-desktop.c"
#undef main

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; fprintf(stderr, "epdd-defer: FAIL " __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

#define NSUB 64
static struct { epd_rect r; int mode, claimed; uint8_t *g; } subs[NSUB];
static int nsubs;
uint32_t epd_stream_submit(epd_stream *s, epd_rect r, int mode, int full)
{
    (void)s; (void)full;
    if (nsubs == NSUB) return 0;
    subs[nsubs].r = r; subs[nsubs].mode = EPD_MODE_BASE(mode); subs[nsubs].claimed = 0;
    subs[nsubs].g = malloc(sizeof shadow);
    memcpy(subs[nsubs].g, shadow, sizeof shadow);
    return (uint32_t)++nsubs;
}
static int ov(epd_rect a, epd_rect b) { return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h; }
int epd_stream_unclaimed(epd_stream *s, epd_rect r)
{
    (void)s;
    for (int i = 0; i < nsubs; i++) if (!subs[i].claimed && ov(subs[i].r, r)) return 1;
    return 0;
}
static void claim_all(void) { for (int i = 0; i < nsubs; i++) subs[i].claimed = 1; }
static epd_rect pr(box b) { return (epd_rect){ PW - b.y1, b.x0, b.y1 - b.y0, b.x1 - b.x0 }; }  /* portrait -> panel, as send */
static size_t at(int px, int py) { return (size_t)px * PW + (PW - 1 - py); }   /* portrait pixel -> shadow */
static int find(int from, int mode, box b)                  /* the first submit from `from` of mode over b's panel rect */
{
    for (int i = from; i < nsubs; i++) {
        int m = subs[i].mode;
        if (mode == EPD_DU ? m == EPD_DU || m == EPD_A2_OR_DU || m == EPD_A2 :
            mode == EPD_GC16 ? m == EPD_GC16 || m == EPD_MELT : m == mode)    /* (EPD_DU: a DU or its cut; EPD_GC16: the settle, a melt with settle=melt) */
            if (ov(subs[i].r, pr(b))) return i;
    }
    return -1;
}
void __wrap_epd_wl_flush(epd_wl *w) { (void)w; }   /* (the frames are this test's buffer) */
static uint8_t app[PH * PW];            /* what the apps show (shadow's layout) */
/* the app draws v(px, py) over b */
static void draw(box b, uint8_t (*v)(int, int))
{
    for (int px = b.x0; px < b.x1; px++)
        for (int py = b.y0; py < b.y1; py++) app[at(px, py)] = v(px, py);
}
/* the app draws b, and it is painted as a burst (popup: a popup's) */
static void paint(box b, uint8_t (*v)(int, int), int popup)
{
    draw(b, v);
    frame f = snap(b);
    burst_in in = { .now = now_ms(), .pwin = b, .pm = PM_AUTO };
    if (popup) {
        list_add(&in.ch, b);
        pol_popup(&pol, b, in.now);
    } else {
        pthread_mutex_lock(&buf_mu);
        scan(&f, 0, &in.ch);
        pthread_mutex_unlock(&buf_mu);
    }
    actions out = {0};
    int how = pol_burst(&pol, &in, &out);
    dz_prep(&f, 1, how);
    pthread_mutex_lock(&buf_mu);
    commit(&f, 0, how);
    pthread_mutex_unlock(&buf_mu);
    dz_prep_drop();
    run_actions(&out);
}
static uint8_t card_v(int px, int py) { return (px / 40 + py / 40) % 3 == 0 ? 0x00 : (px / 40 + py / 40) % 3 == 1 ? 0xff : 0x80; }
static uint8_t grey_v(int px, int py) { (void)px; (void)py; return 0x80; }
static uint8_t else_v(int px, int py) { return (px / 16 + py / 16) & 1 ? 0x00 : 0xff; }
static const box card = { 200, 300, 800, 900 }, inkb = { 400, 500, 440, 540 }, elsewhere = { 1000, 1400, 1300, 1700 };

int main(void)
{
    set_gamma(1.8);
    pol_init(&pol, PH, PW);
    pol.has_engine = 1;
    static struct epd_stream *fake;
    eng = fake = epd_stream_open("none", 24, 0);
    pbe = epd_be_engine_bind(&be_engine, eng);
    pbe->ops->set_content(pbe, shadow, PW);
    memset(shadow, 0xff, sizeof shadow);
    memset(app, 0xff, sizeof app);
    wlsrc = app; wl_base = app; wl_st = PW;
    wl = (epd_wl *)app;                 /* (the frames: snap_wl's view of app) */

    /* the area busy: an update over the card not claimed yet */
    pthread_mutex_lock(&buf_mu);
    for (int px = card.x0; px < card.x1; px++) for (int py = card.y0; py < card.y1; py++) shadow[at(px, py)] = 0x40;
    pthread_mutex_unlock(&buf_mu);
    actions busy = { .n = 1 };
    busy.a[0] = (action){ A_SEND, card, WF_GC16, M_PART, 0 };
    run_actions(&busy);
    int n0 = nsubs;
    CHECK(n0 == 1, "the busy area's update: %d submits", n0);

    /* the popup over it (dithered DU, grab, GC16) */
    paint(card, card_v, 1);
    int du = find(n0, EPD_DU, card);
    CHECK(du >= 0, "popup: no DU over the card (%d submits after the busy one)", nsubs - n0);
    CHECK(dfr.n > 0, "popup: the grab did not wait for the claim");
    CHECK(find(n0, EPD_GC16, card) < 0, "popup: the GC16 went out before the claim");
    long greys = 0;
    for (int px = card.x0; du >= 0 && px < card.x1; px++)
        for (int py = card.y0; py < card.y1; py++) { uint8_t g = subs[du].g[at(px, py)]; greys += g != 0 && g != 0xff; }
    CHECK(du < 0 || greys == 0, "popup: the DU's content holds %ld greys (the grab ran before its claim)", greys);
    /* meanwhile: a burst elsewhere goes out at once */
    int nb = nsubs;
    paint(elsewhere, else_v, 0);
    CHECK(nsubs > nb && find(nb, EPD_GC16, elsewhere) + find(nb, EPD_DU, elsewhere) > -2,
          "a burst elsewhere waited for the card's claim (%d submits)", nsubs - nb);
    CHECK(dfr.n > 0, "the burst elsewhere ran the waiting grab");
    /* the main loop's damage: over the card held, beside it read */
    boxlist pend = {0}, hold = {0};
    list_add(&pend, (box){ 250, 350, 300, 400 });
    list_add(&pend, (box){ 1100, 100, 1200, 200 });
    dfr_split(&pend, &hold);
    CHECK(pend.n == 1 && pend.b[0].x0 == 1100 && hold.n == 1 && hold.b[0].x0 == 250, "damage: %d read, %d held (want the one beside, the one over)", pend.n, hold.n);
    /* one box across the card's edge (sway's damage, merged): only the part over it held */
    pend.n = hold.n = 0;
    box across = { 100, 250, 1300, 400 };
    list_add(&pend, across);
    dfr_split(&pend, &hold);
    long apx = 0, hpx = 0, bad = 0;
    for (int i = 0; i < pend.n; i++) { apx += (long)(pend.b[i].x1 - pend.b[i].x0) * (pend.b[i].y1 - pend.b[i].y0); bad += !box_empty(box_clip(pend.b[i], card)); }
    for (int i = 0; i < hold.n; i++) hpx += (long)(hold.b[i].x1 - hold.b[i].x0) * (hold.b[i].y1 - hold.b[i].y0);
    box hc = box_clip(across, card);
    CHECK(bad == 0 && hold.n == 1 && hold.b[0].x0 == hc.x0 && hold.b[0].y0 == hc.y0 && hold.b[0].x1 == hc.x1 && hold.b[0].y1 == hc.y1 &&
          apx + hpx == (long)(across.x1 - across.x0) * (across.y1 - across.y0),
          "damage across the edge: %d pieces read (%ld px, %ld over the card), %d held (%ld px)", pend.n, apx, bad, hold.n, hpx);
    /* an action over the card waits behind the grab; one beside it goes at
     * once, of the same list too (the order is per area: a popup's quiet bar
     * does not wait for its card behind a flash) */
    int na = nsubs;
    actions over = { .n = 2 };
    over.a[0] = (action){ A_SEND, (box){ 600, 700, 700, 800 }, WF_DU, M_PART, 0 };
    over.a[1] = (action){ A_SEND, (box){ 1100, 100, 1200, 200 }, WF_DU, M_PART, 0 };
    actions beside = { .n = 1 };
    beside.a[0] = (action){ A_SEND, (box){ 1100, 300, 1200, 400 }, WF_DU, M_PART, 0 };
    run_actions(&over);
    run_actions(&beside);
    CHECK(find(na, EPD_DU, (box){ 600, 700, 700, 800 }) < 0, "an update over the waiting area went out before the grab");
    CHECK(find(na, EPD_DU, (box){ 1100, 100, 1200, 200 }) >= 0, "the action beside the waiting area, after a waiting one in its list, waited");
    CHECK(find(na, EPD_DU, (box){ 1100, 300, 1200, 400 }) >= 0, "an update beside the waiting area waited");
    /* the pen draws into the card (the pen thread's way: shadow, ink_note, its DU) */
    pthread_mutex_lock(&buf_mu);
    for (int px = inkb.x0; px < inkb.x1; px++) for (int py = inkb.y0; py < inkb.y1; py++) shadow[at(px, py)] = 0x00;
    ink_note(inkb);
    send(inkb, WF_DU, M_PART, 0);
    pthread_mutex_unlock(&buf_mu);
    int pen = find(na, EPD_DU, inkb);
    CHECK(pen >= 0, "the pen's DU waited");
    /* then the ink cleanup (a grab of the app's pixels + GC16, queued after
     * the ink): it waits behind the popup, and it does replace the ink */
    draw(inkb, grey_v);
    unsigned L = ++dfr.lists;
    dfr_do(&(action){ A_GRAB, inkb, 0, 0, 0 }, L);
    dfr_do(&(action){ A_SEND, inkb, WF_GC16, M_PART, 0 }, L);
    CHECK(find(pen + 1, EPD_GC16, inkb) < 0, "the ink cleanup went out before the popup's grab");

    /* the engine claims: the grab, its GC16, then what waited behind it */
    int nc = nsubs, rounds = 0;
    while (dfr.n && rounds++ < 4) { claim_all(); dfr_step(0); }   /* (the cleanup's grab waits for the popup GC16's claim in turn) */
    CHECK(dfr.n == 0 && rounds == 2, "after the claims %d actions still wait (%d rounds, want 2)", dfr.n, rounds);
    int gc = find(nc, EPD_GC16, card), ov1 = find(nc, EPD_DU, (box){ 600, 700, 700, 800 }), ov2 = find(0, EPD_DU, (box){ 1100, 100, 1200, 200 });
    CHECK(gc >= 0 && ov1 > gc && ov2 >= 0 && ov2 < nc, "after the claim: GC16 #%d, the waiting DU #%d (want after it), the one beside #%d (before the claim)", gc, ov1, ov2);
    long wrong = 0, inkl = 0;
    for (int px = card.x0; gc >= 0 && px < card.x1; px++)
        for (int py = card.y0; py < card.y1; py++) {
            int in = px >= inkb.x0 && px < inkb.x1 && py >= inkb.y0 && py < inkb.y1;
            uint8_t g = subs[gc].g[at(px, py)];
            if (in) inkl += g != 0x00;
            else wrong += g != card_v(px, py);
        }
    CHECK(wrong == 0, "the GC16 read %ld card pixels that are not the popup's greys", wrong);
    CHECK(inkl == 0, "the grab overwrote %ld pixels of the pen's ink", inkl);
    int cl = find(gc + 1, EPD_GC16, inkb);
    long clw = 0;
    for (int px = inkb.x0; cl >= 0 && px < inkb.x1; px++)
        for (int py = inkb.y0; py < inkb.y1; py++) clw += subs[cl].g[at(px, py)] != 0x80;
    CHECK(cl > gc && clw == 0, "the ink cleanup: GC16 #%d, %ld pixels not its content (the ink kept against it)", cl, clw);
    /* two areas waiting, each on its own claim */
    static const box ca = { 100, 1300, 300, 1500 }, cb = { 900, 1300, 1100, 1500 };
    actions bz = { .n = 2 };
    bz.a[0] = (action){ A_SEND, ca, WF_GC16, M_PART, 0 };
    bz.a[1] = (action){ A_SEND, cb, WF_GC16, M_PART, 0 };
    run_actions(&bz);
    draw(ca, grey_v); draw(cb, grey_v);
    dfr_do(&(action){ A_GRAB, ca, 0, 0, 0 }, ++dfr.lists);
    dfr_do(&(action){ A_GRAB, cb, 0, 0, 0 }, ++dfr.lists);
    CHECK(dfr.n == 2, "two areas: %d waiting (want 2)", dfr.n);
    /* a waiting full-panel send counts as over everything */
    dfr.e[dfr.n] = (struct dent){ .a = { A_SEND, (box){ 0, 0, 1, 1 }, WF_GC16, M_SCREEN, 0 }, .list = ++dfr.lists };
    dfr.n++;
    CHECK(dfr_over((box){ 1300, 1800, 1310, 1810 }), "a waiting M_SCREEN send is not over the whole panel");
    dfr.n--;
    claim_all();
    dfr_step(0);
    CHECK(dfr.n == 0, "the two areas: %d still waiting after its claim", dfr.n);
    fprintf(stderr, "epdd-defer: %d submits; popup DU #%d (no grey), burst elsewhere at once, pen DU #%d, after the claim GC16 #%d then #%d #%d, ink cleanup #%d; %s\n",
            nsubs, du, pen, gc, ov1, ov2, cl, fails ? "FAIL" : "ok");
    return fails != 0;
}
