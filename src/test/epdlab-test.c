/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* glassine-epdlab (host): the raw frames hit the words the engine itself drives for
 * the same pixels, frame by frame; the layout, the label image, the programs (the dc
 * suite's: frame counts, isolated pulses, the payback frames only inside the GC16's
 * black stretch, final levels white), the blind plans, and a dry pipeline run on the
 * fake DRM device (the programs reach the wire, frame by frame, cell by cell).
 *   cc -O2 -Wall -Wextra -DEPD_HOST -I/usr/include/libdrm -o epdlab epdlab-test.c ../epd-engine.c ../epd-drm.c -lm -lpthread
 *   ./epdlab WAVEFORM.wbf   (a waveform whose GC16 white -> white has a black stretch:
 *                         gen-test-wbf.py OUT shake) */
#define LAB_NO_MAIN
#include "../glassine-epdlab.c"
#include "epd-test-pin.h"

static int bad;
#define FAIL(...) do { printf("FAIL: " __VA_ARGS__); printf("\n"); bad++; } while (0)

static uint32_t wa[EPD_WORDS], wb[EPD_WORDS];
static const char *wbf_path;

static int count(const seq *s, int ph) { int n = 0; for (int i = 0; i < s->n; i++) n += s->ph[i] == ph; return n; }

/* the dc suite's programs */
static void dc_check(const char *suite, const char *c, int n, int pay, int T)
{
    seq s = { 0 };
    if (compile_suite(suite, c, &s)) { FAIL("%s: does not compile", c); return; }
    int g = gc16_w2w.n, gw = count(&gc16_w2w, 2), gb = count(&gc16_w2w, 1);
    /* the whole program: T frames of imbalance + idle, then the GC16 (+ n black frames for P) */
    if (s.n != T + g + (pay ? n : 0)) FAIL("%s: %d frames, want %d", c, s.n, T + g + (pay ? n : 0));
    /* the imbalance: isolated white pulses only, DC_GAP idle after each, then idle to T */
    for (int i = 0; i < T && i < s.n; i++) {
        int want = i < n * (1 + DC_GAP) && i % (1 + DC_GAP) == 0 ? 2 : 0;
        if (s.ph[i] != want) { FAIL("%s: frame %d is %d (want %d)", c, i, s.ph[i], want); break; }
    }
    for (int i = 1; i < s.n && i < T; i++) if (s.ph[i] && s.ph[i - 1]) { FAIL("%s: two driven frames in a row at %d", c, i); break; }
    /* the GC16: the waveform's own, the P arms with n black frames inserted before gc16_ins */
    int in = pay ? gc16_ins : g + 1;
    for (int k = 0; k < g; k++) {
        int at = T + k + (pay && k >= in ? n : 0);
        if (s.ph[at] != gc16_w2w.ph[k]) { FAIL("%s: GC16 frame %d differs", c, k); break; }
    }
    if (pay) {
        for (int k = 0; k < n; k++) if (s.ph[T + in + k] != 1) { FAIL("%s: inserted frame %d not black", c, k); break; }
        /* inside the black stretch: black right before and the stretch is long (the engine's PAY_RUNMIN) */
        int run = 0;
        for (int k = in - 1; k >= 0 && gc16_w2w.ph[k] == 1; k--) run++;
        if (run < PAY_RUNMIN) FAIL("%s: payback at GC16 frame %d after a black run of only %d", c, in, run);
        if (in < g && gc16_w2w.ph[in] == 1) FAIL("%s: inserted before a black frame (not at the end of the run)", c);
    }
    int w = count(&s, 2), b = count(&s, 1);
    if (w != n * !!n + gw || b != gb + (pay ? n : 0)) FAIL("%s: %d white, %d black frames (want %d, %d)", c, w, b, n * !!n + gw, gb + (pay ? n : 0));
    /* final levels: the last driven frame of the GC16 is white (the pixel ends white) */
    int last = 0;
    for (int i = 0; i < s.n; i++) if (s.ph[i]) last = s.ph[i];
    if (last != 2) FAIL("%s: the last driven frame is %d, not white", c, last);
    free(s.ph);
}

static void dc_tests(void)
{
    if (gc16_ins <= 0) { FAIL("the waveform's GC16 white -> white has no black stretch (use gen-test-wbf.py OUT shake)"); return; }
    plan p;
    plan_make(&p, "dc", 5, 0);
    dc_set_t(p.cond);
    if (dc_t != 20000 * (1 + DC_GAP)) FAIL("dc_t %d", dc_t);
    const struct { const char *c; int n, pay; } ds[] = {
        { "C", 0, 0 }, { "D1000", 1000, 0 }, { "D5000", 5000, 0 }, { "D20000", 20000, 0 },
        { "D1000P", 1000, 1 }, { "D5000P", 5000, 1 }, { "D20000P", 20000, 1 } };
    for (unsigned k = 0; k < sizeof ds / sizeof *ds; k++) dc_check("dc", ds[k].c, ds[k].n, ds[k].pay, dc_t);
    plan_make(&p, "dctest", 5, 0);
    dc_set_t(p.cond);
    if (dc_t != 60 * (1 + DC_GAP)) FAIL("dctest: dc_t %d", dc_t);
    dc_check("dctest", "D30P", 30, 1, dc_t);
    dc_check("dctest", "D60", 60, 0, dc_t);
    seq s = { 0 };
    if (!compile_suite("dc", "D", &s) || !compile_suite("dc", "D0", &s) || !compile_suite("dc", "D5X", &s) || !compile_suite("dc", "W5", &s))
        FAIL("dc: a bad name compiles");
    /* every cell of the dc plan: its program ends by the same frame + n (the payback cells' GC16 starts together) */
    plan_make(&p, "dc", 9, 0);
    lab_compile(&p, &(const char *){ NULL });
    int cells = 0;
    for (int i = 0; i < NCELL; i++) {
        if (!strcmp(p.cond[i], "-")) { if (epdlab.s[i].n) FAIL("empty cell %d has a program", i); continue; }
        cells++;
        int n = 0, pay = 0;
        dc_parse(p.cond[i], &n, &pay);
        if (epdlab.s[i].n != dc_t + gc16_w2w.n + (pay ? n : 0)) FAIL("cell %d (%s): %d frames", i, p.cond[i], epdlab.s[i].n);
    }
    if (cells != 22) FAIL("dc: %d cells with a program, want 22", cells);
    int maxn = 0;
    for (int i = 0; i < NCELL; i++) if (epdlab.s[i].n > maxn) maxn = epdlab.s[i].n;
    if (epdlab.total != maxn + 3) FAIL("dc: total %d (longest program %d)", epdlab.total, maxn);
    printf("dc: %d frames (%.1f min at %.1f ms): T %d, GC16 %d (payback inserted at %d), longest program %d; programs ok\n",
           epdlab.total, lab_drive_s() / 60, FRAME_MS, dc_t, gc16_w2w.n, gc16_ins, maxn);
}

/* the melt suite: the own-curve table, the geometry, the per-pixel programs of every arm (checked against the
 * waveform itself, not against the code that builds them), and the engine's own frames for the same pixels */
static uint8_t m_cont[PW * PH];
static uint32_t m_wf[EPD_WORDS];
static int m_black_only;       /* melt_engine_run: compare only the pixels that go to black (the white ones the engine leaves alone) */

/* the engine runs the update of rect r (mode, content m_cont) to its end; if cmp: its frame k's words over r == melt_image(kind, base + k) */
static long melt_engine_run(epd_engine *E, epd_rect r, int mode, int kind, int base, int cmp, int *nfr)
{
    const int line0 = EPD_DATA0 / EPD_LINE, col0 = EPD_DATA0 % EPD_LINE;
    static uint16_t img[CELL * CW];
    long diff = 0;
    int f = 0, ed[2] = { 0, 0 };
    epd_submit(E, r, mode, 0);
    while (epd_schedule(E) || !epd_idle(E)) {
        memcpy(m_wf, E->tpl, sizeof m_wf);
        if (E->nrun > 0) { epd_render(E, m_wf, ed); epd_advance(E, NULL, NULL); }
        if (cmp) {
            melt_image(kind, base + f, img);
            for (int ly = 0; ly < CELL; ly++)
                for (int q = 0; q < CW; q++) {
                    uint32_t ew = m_wf[(size_t)(line0 + PH - 1 - (r.y + ly)) * EPD_LINE + col0 + r.x / 8 + q] & 0xFFFFu, iw = img[ly * CW + q];
                    if (!m_black_only) { diff += ew != iw; continue; }
                    for (int j = 0; j < 8; j++) {       /* (the engine does not redrive a pixel that is not to change: the white rails; only the black ones compare) */
                        int sh = 14 - 2 * j;
                        if (!(m_hist[ly * CELL + q * 8 + j] >> (mcfg->steps - 1) & 1)) diff += (ew >> sh & 3) != (iw >> sh & 3);
                        else diff += (ew >> sh & 3) != 0;       /* (and it drives nothing) */
                    }
                }
        }
        if (++f > 400) break;
    }
    *nfr = f;
    return diff;
}

static void melthist_tests(const uint8_t *wbf, size_t wn);
static void meltshake_tests(const uint8_t *wbf, size_t wn);
static void meltstrength_tests(const uint8_t *wbf, size_t wn);
static void meltdark_tests(const uint8_t *wbf, size_t wn);
static void meltdark2_tests(const uint8_t *wbf, size_t wn);
static void meltrail_tests(const uint8_t *wbf, size_t wn);
static void melt_tests(const uint8_t *wbf, size_t wn)
{
    /* the own curves: the table the suite derives (documented in docs/epdlab.md) */
    static const int want_w[MB] = { 2, 3, 4, 5 }, want_b[MB] = { 5, 3, 2, 1 };
    for (int b = 0; b < MB; b++) {
        if (own_n(1, melt_lvl[b]) != want_w[b] || own_n(0, melt_lvl[b]) != want_b[b])
            FAIL("own curves: level %d needs %d / %d frames (from white / black), want %d / %d", melt_lvl[b], own_n(1, melt_lvl[b]),
                 own_n(0, melt_lvl[b]), want_w[b], want_b[b]);
        if (fabs(own_level(1, want_w[b]) - melt_lvl[b]) > 2 || fabs(own_level(0, want_b[b]) - melt_lvl[b]) > 2)
            FAIL("own curves: level %d lands %.1f / %.1f", melt_lvl[b], own_level(1, want_w[b]), own_level(0, want_b[b]));
        if (melt_gray(melt_lvl[b]) >> 4 << 1 != melt_lvl[b] || melt_lvl[b] % 2) FAIL("band %d: grey %d is not level %d", b, melt_gray(melt_lvl[b]), melt_lvl[b]);
    }
    if (!melt_ok) { FAIL("melt: the waveform's tables did not load"); return; }
    if (own_level(1, 1) < 29 || own_level(0, 1) < 11) FAIL("own curves: dead zone / black n=1");
    /* the geometry: band 0 is the top of the view; a band is whole words */
    for (int i = 0; i < NCELL; i += 11) {
        epd_rect r = cell_panel(i);
        int vx, vy;
        cell_view(i, &vx, &vy);
        for (int lx = 0; lx < CELL; lx += 7) {
            int view_y = PW - 1 - (r.x + lx);
            int want = (view_y - vy) / MELT_BAND;
            if ((CELL - 1 - lx) / MELT_BAND != want) { FAIL("band of lx %d: %d, the view says %d", lx, (CELL - 1 - lx) / MELT_BAND, want); break; }
        }
    }
    if (MELT_BAND % 8 || MB * MELT_BAND != CELL) FAIL("bands are not whole words");
    const char *sn[] = { "melttest", "melt" };
    for (int cfg = 0; cfg < 2; cfg++) {
        melt_select(sn[cfg]);
        const int S = mcfg->steps, per = melt_period(), he = melt_hist_end(), pe = melt_pre_end(), a0 = melt_arm0(), A = a2_b2w.n;
        if (he != S * per || pe != he + mcfg->pre || a0 != pe + mcfg->rest || mcfg->pre % MELT_HAMMER) FAIL("%s: timeline", sn[cfg]);
        /* the dither: every band's white share is its level's */
        for (int b = 0; b < MB; b++) {
            long wh = 0, tot = 0;
            for (int ly = 0; ly < CELL; ly++)
                for (int lx = 0; lx < CELL; lx++)
                    if (m_band[ly * CELL + lx] == b) { tot++; wh += m_hist[ly * CELL + lx] >> (S - 1) & 1; }
            double got = (double)wh / tot, want = melt_gray(melt_lvl[b]) / 255.0;
            if (fabs(got - want) > 0.04) FAIL("band %d: %.3f white, want %.3f", b, got, want);
        }
        /* an independent decode of the waveform for the R and F arms */
        epd_wbf w;
        uint8_t *fr;
        int nf;
        if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
        nf = epd_wbf_frames(&w, EPD_GC16, epd_wbf_temp_index(&w, 24), &fr);
        if (nf <= 0) { FAIL("wbf frames"); return; }
        long checked = 0, pulses = 0;
        for (int kind = 0; kind < MELT_NKIND; kind++) {
            const int type = melt_kinds[kind].type;
            for (int idx = 0; idx < CELL * CELL; idx += 37) {
                const int h = m_hist[idx], rail = h >> (S - 1) & 1, band = m_band[idx];
                int first = -1, bad_arm = 0;
                for (int f = 0; f < a0 + 100; f++) {
                    int got = melt_ph(kind, idx, f), want = 0;
                    if (f < he) {
                        int s = f / per, o = f % per, prev = s ? h >> (s - 1) & 1 : 1, now = h >> s & 1;
                        if (o < A && prev != now) want = now ? a2_b2w.ph[o] : a2_w2b.ph[o];
                    } else if (f < pe) want = melt_kinds[kind].hammer && (f - he) % 8 == 0 ? (rail ? 2 : 1) : 0;
                    else if (f >= a0) {
                        int o = f - a0;
                        if (type == MT_M) want = o < own_n(rail, melt_lvl[band]) ? (rail ? 1 : 2) : 0;
                        else if (type == MT_F) want = o < nf ? fr[o * 1024 + (melt_lvl[band] << 5 | (rail ? 30 : 0))] & 3 : 0;
                    }
                    if (got != want) { FAIL("kind %s pixel %d frame %d: phase %d, want %d", melt_kinds[kind].name, idx, f, got, want); bad_arm = 1; break; }
                    if (f >= he && f < pe && got) pulses++;
                    if (f >= a0 && got && first < 0) first = f - a0;
                    if (f >= a0 && got && type != MT_F && got != (rail ? 1 : 2)) { FAIL("kind %s pixel %d: a frame turns back at %d", melt_kinds[kind].name, idx, f); bad_arm = 1; break; }
                }
                if (bad_arm) goto next_kind;
                if (type == MT_D && first >= 0) FAIL("D pixel %d drives in its arm", idx);
                if (type == MT_M && first != 0) FAIL("M pixel %d: the arm starts at %d, not at once", idx, first);
                if (type != MT_D && first > 40) FAIL("kind %s pixel %d: arm starts late (%d)", melt_kinds[kind].name, idx, first);
                checked++;
            }
        next_kind:;
        }
        /* the hammer: the same pulse frames for every pixel, mcfg->pre / 8 of them, only in H kinds; the N kinds drive nothing between history and arm */
        long hp = 0, np = 0;
        for (int f = he; f < pe; f++) {
            hp += !!melt_ph(0, 5, f); np += !!melt_ph(1, 5, f);
            if (melt_ph(0, 5, f) != melt_ph(2, 5, f) || melt_ph(0, 5, f) != melt_ph(3, 5, f)) FAIL("MH / F / D differ in the pre at %d", f);
        }
        if (hp != mcfg->pre / MELT_HAMMER || np) FAIL("%s: hammer pulses %ld (want %d), N %ld", sn[cfg], hp, mcfg->pre / MELT_HAMMER, np);
        /* the rest is idle for every kind and pixel sampled; one one-way move per pixel in the arm */
        for (int kind = 0; kind < MELT_NKIND; kind++)
            for (int idx = 11; idx < CELL * CELL; idx += 997)
                for (int f = pe; f < a0; f++) if (melt_ph(kind, idx, f)) FAIL("the rest is not idle (kind %d, frame %d)", kind, f);
        /* the melt arms' final levels by the model: from each rail the own curve lands within 2 levels of the band's */
        for (int rail = 0; rail < 2; rail++)
            for (int b = 0; b < MB; b++) {
                const seq *sq = melt_armseq(0, rail, b);
                if (sq->n != own_n(rail, melt_lvl[b]) || fabs(own_level(rail, sq->n) - melt_lvl[b]) > 2) FAIL("M arm rail %d band %d: %d frames", rail, b, sq->n);
            }
        printf("melt %s: history %d steps of %d frames, pre %d, rest %d, arm at frame %d, run %d frames; %ld sampled pixel programs ok, %ld pulses\n",
               sn[cfg], S, per, mcfg->pre, mcfg->rest, a0, melt_len(), checked, pulses);
        free(fr);
    }
    melthist_tests(wbf, wn);
    meltshake_tests(wbf, wn);
    meltstrength_tests(wbf, wn);
    meltdark_tests(wbf, wn);
    meltdark2_tests(wbf, wn);
    meltrail_tests(wbf, wn);
    /* the engine: the history's first A2 step, and the GC16 from the dithered state to the band levels, frame for frame over a cell */
    melt_select("melttest");
    static epd_engine E;
    const int S = mcfg->steps;
    int ci = 17, nfr;
    epd_rect r = cell_panel(ci);
    for (int pass = 0; pass < 2; pass++) {
        if (epd_init(&E, wbf, wn, 24)) { FAIL("melt: engine"); return; }
        epd_assume(&E, 30);
        memset(m_cont, 255, sizeof m_cont);
        epd_set_content(&E, m_cont, PW);
        const int bit = pass ? S - 1 : 0;
        for (int ly = 0; ly < CELL; ly++)
            for (int lx = 0; lx < CELL; lx++) m_cont[(size_t)(r.y + ly) * PW + r.x + lx] = (m_hist[ly * CELL + lx] >> bit & 1) ? 255 : 0;
        long d = melt_engine_run(&E, r, EPD_A2, MELT_NKIND - 1, 0, pass == 0, &nfr);       /* (kind D: history only before the arm) */
        if (pass == 0) {
            if (d) FAIL("melt: the first A2 step: %ld words differ from the engine's frames (%d frames)", d, nfr);
            printf("melt vs engine: the A2 step 0 over cell %d: %d frames, %ld words differ\n", ci, nfr, d);
            continue;
        }
        for (int ly = 0; ly < CELL; ly++)
            for (int lx = 0; lx < CELL; lx++) m_cont[(size_t)(r.y + ly) * PW + r.x + lx] = (uint8_t)melt_gray(melt_lvl[m_band[ly * CELL + lx]]);
        d = melt_engine_run(&E, r, EPD_GC16, 2, melt_arm0(), 1, &nfr);                      /* (kind F) */
        if (d) FAIL("melt: the GC16 from the dither: %ld words differ from the engine's frames (%d frames)", d, nfr);
        printf("melt vs engine: GC16 rail -> band levels over cell %d: %d frames, %ld words differ\n", ci, nfr, d);
    }
}

/* the melthist suite: R's rail set-up by the waveform's GC16, the rests, the history = the melt suite's, the melts identical */
static void melthist_tests(const uint8_t *wbf, size_t wn)
{
    const char *sn[] = { "melthisttest", "melthist" }, *mn[] = { "melttest", "melt" };
    epd_wbf w;
    uint8_t *fr;
    if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
    const int nf = epd_wbf_frames(&w, EPD_GC16, epd_wbf_temp_index(&w, 24), &fr);
    if (nf <= 0) { FAIL("wbf frames"); return; }
    for (int cfg = 0; cfg < 2; cfg++) {
        /* the melt suite's history of the same step count, as a reference (kind MN: history, idle, arm) */
        melt_select(mn[cfg]);
        const int S = mcfg->steps, per = melt_period(), hl = S * per, A = a2_b2w.n;
        static uint8_t ref[CELL * CELL / 37 + 2][512];
        int nref = 0;
        if (hl > 512) { FAIL("melthist: history too long for the test"); return; }
        for (int idx = 0; idx < CELL * CELL; idx += 37, nref++)
            for (int f = 0; f < hl; f++) ref[nref][f] = (uint8_t)melt_ph(1, idx, f);
        melt_select(sn[cfg]);
        if (mcfg->steps != S || melt_period() != per || MELT_NKIND != 6) FAIL("%s: history differs from the melt suite's", sn[cfg]);
        const int a0 = melt_arm0(), R = mcfg->rrest, rest[3] = { mcfg->hrest[0], mcfg->hrest[1], mcfg->hrest[2] };
        if (nf != melt_g) FAIL("%s: GC16 length %d, the suite has %d", sn[cfg], nf, melt_g);
        if (a0 < nf + R || a0 < hl + rest[2] || rest[0] != 0) FAIL("%s: timeline a0 %d", sn[cfg], a0);
        if (cfg && (R < 5 * 85 || rest[1] < 80 || rest[1] > 90 || rest[2] < 250 || rest[2] > 260)) FAIL("melthist: the rests are not 5+ s / 1 s / 3 s");
        long checked = 0;
        for (int kind = 0; kind < MELT_NKIND; kind++) {
            const mkind k = melt_kinds[kind];
            const int hs = a0 - rest[k.rk] - hl, he = hs + hl;       /* (independent of melt_hs) */
            if (!k.rset && hs < 0) FAIL("%s: kind %s starts at %d", sn[cfg], k.name, hs);
            if (k.hammer) FAIL("melthist: kind %s has a hammer", k.name);
            for (int ci = 0, idx = 0; idx < CELL * CELL; idx += 37, ci++) {
                const int rail = m_hist[idx] >> (S - 1) & 1, band = m_band[idx];
                for (int f = 0; f < a0 + 60; f++) {
                    int got = melt_ph(kind, idx, f), want = 0;
                    if (k.rset) {
                        if (f < nf) want = fr[f * 1024 + ((rail ? 30 : 0) << 5 | 30)] & 3;     /* GC16: white -> the rail */
                    } else if (f >= hs && f < he) {
                        if (got != ref[ci][f - hs]) { FAIL("kind %s pixel %d frame %d: history differs from the melt suite's", k.name, idx, f); break; }
                        int o = (f - hs) % per, s = (f - hs) / per, prev = s ? m_hist[idx] >> (s - 1) & 1 : 1, now = m_hist[idx] >> s & 1;
                        if (o < A && prev != now) want = now ? a2_b2w.ph[o] : a2_w2b.ph[o];
                    }
                    if (f >= a0) {
                        int o = f - a0;
                        if (k.type == MT_M) want = o < own_n(rail, melt_lvl[band]) ? (rail ? 1 : 2) : 0;
                        else if (k.type == MT_F) want = o < nf ? fr[o * 1024 + (melt_lvl[band] << 5 | (rail ? 30 : 0))] & 3 : 0;
                        if (kind != 0 && k.type == MT_M && got != melt_ph(0, idx, f)) { FAIL("melt arms differ at %d (%s)", f, k.name); break; }
                    }
                    if (got != want) { FAIL("%s kind %s pixel %d frame %d: phase %d, want %d", sn[cfg], k.name, idx, f, got, want); break; }
                    if (k.rset && f >= nf && f < a0 && got) { FAIL("R drives in its rest at %d", f); break; }
                }
                checked++;
            }
        }
        /* the rests cost: the idle frames between the pixel's last drive and the melt */
        printf("melthist %s: history %d frames, R: GC16 %d + rest %d, H0/H1/H3 rest %d/%d/%d, melt at frame %d, run %d frames (%.1f s); %ld sampled pixel programs ok\n",
               sn[cfg], hl, nf, a0 - nf, rest[0], rest[1], rest[2], a0, melt_len(), melt_len() * FRAME_MS / 1e3, checked);
    }
    free(fr);
    /* the engine's own GC16 white -> the rails over a cell, frame for frame with R's rail set */
    melt_select("melthisttest");
    static epd_engine E;
    epd_rect r = cell_panel(17);
    int nfr;
    if (epd_init(&E, wbf, wn, 24)) { FAIL("melthist: engine"); return; }
    epd_assume(&E, 30);
    memset(m_cont, 255, sizeof m_cont);
    epd_set_content(&E, m_cont, PW);
    for (int ly = 0; ly < CELL; ly++)
        for (int lx = 0; lx < CELL; lx++) m_cont[(size_t)(r.y + ly) * PW + r.x + lx] = (m_hist[ly * CELL + lx] >> (mcfg->steps - 1) & 1) ? 255 : 0;
    m_black_only = 1;
    long d = melt_engine_run(&E, r, EPD_GC16, 0, 0, 1, &nfr);
    m_black_only = 0;
    if (d) FAIL("melthist: R's GC16 rail set: %ld words differ from the engine's frames (%d frames)", d, nfr);
    printf("melthist vs engine: R's GC16 white -> black over cell 17 (the white ones idle): %d frames, %ld words differ\n", nfr, d);
}

/* the meltshake suite: every pixel's program decoded independently from the waveform, frame by frame; the shake is
 * DC-balanced and the same length for every pixel; S0 is melthist's R; the melts are identical across the arms */
static void meltshake_tests(const uint8_t *wbf, size_t wn)
{
    const char *sn[] = { "meltshaketest", "meltshake" }, *hn[] = { "melthisttest", "melthist" };
    epd_wbf w;
    uint8_t *g16, *a2;
    if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
    const int ti = epd_wbf_temp_index(&w, 24);
    const int nf = epd_wbf_frames(&w, EPD_GC16, ti, &g16), na = epd_wbf_frames(&w, EPD_A2, ti, &a2);
    if (nf <= 0 || na <= 0) { FAIL("wbf frames"); return; }
    int pw[64], pb[64];     /* the waveform's A2 black -> white, white -> black, read here again (new * 32 + old) */
    if (na > 64) { FAIL("A2 too long for the test"); return; }
    for (int k = 0; k < na; k++) { pw[k] = a2[k * 1024 + (30 << 5 | 0)] & 3; pb[k] = a2[k * 1024 + (0 << 5 | 30)] & 3; }
    for (int cfg = 0; cfg < 2; cfg++) {
        melt_select(hn[cfg]);
        static uint8_t R[CELL * CELL / 37 + 2][1100];
        int nref = 0;
        const int ra0 = melt_arm0(), rlen = ra0 + 60;
        if (rlen > 1100) { FAIL("meltshake: the melthist reference is too long"); return; }
        for (int idx = 0; idx < CELL * CELL; idx += 37, nref++)
            for (int f = 0; f < rlen; f++) R[nref][f] = (uint8_t)melt_ph(0, idx, f);
        melt_select(sn[cfg]);
        const int a0 = melt_arm0(), A = a2_b2w.n, T[5] = { mcfg->trips[0], mcfg->trips[1], mcfg->trips[2], mcfg->trips[3], mcfg->trips[4] };
        if (MELT_NKIND != 7 || !mcfg->shake || A != na || a2_w2b.n != na) FAIL("%s: kinds %d, A2 %d / %d / %d", sn[cfg], MELT_NKIND, A, a2_w2b.n, na);
        if (nf != melt_g) FAIL("%s: GC16 length %d, the suite has %d", sn[cfg], nf, melt_g);
        if (T[0] != 0 || a0 != nf + mcfg->rrest + 2 * A * T[4]) FAIL("%s: S0 has %d trips, a0 %d", sn[cfg], T[0], a0);
        if (cfg && (T[1] != 1 || T[2] != 2 || T[3] != 4 || T[4] != 8 || mcfg->rrest < 5 * 85)) FAIL("meltshake: the arms are not 0/1/2/4/8 trips after a 10 s rest");
        if (mcfg->rrest != (cfg ? 850 : 20)) FAIL("%s: rest %d", sn[cfg], mcfg->rrest);
        long checked = 0;
        for (int kind = 0; kind < MELT_NKIND; kind++) {
            const mkind k = melt_kinds[kind];
            const int tr = k.st >= 0 ? T[k.st] : 0, s0 = a0 - 2 * A * tr;
            if (k.hammer) FAIL("meltshake: kind %s has a hammer", k.name);
            for (int ci = 0, idx = 0; idx < CELL * CELL; idx += 37, ci++) {
                const int rail = m_hist[idx] >> (mcfg->steps - 1) & 1, band = m_band[idx];
                int drive = 0, shaken = 0;
                for (int f = 0; f < a0 + 60; f++) {
                    int got = melt_ph(kind, idx, f), want = 0;
                    if (k.rset) {
                        if (f < nf) want = g16[f * 1024 + ((rail ? 30 : 0) << 5 | 30)] & 3;
                        else if (f >= s0 && f < a0) {
                            const int j = (f - s0) % (2 * A);
                            want = rail ? (j < A ? pb[j] : pw[j - A]) : (j < A ? pw[j] : pb[j - A]);
                            drive += (want == 2) - (want == 1);
                            shaken += want != 0;
                        }
                        if (f >= nf && f < s0 && got) { FAIL("%s drives in its rest at %d", k.name, f); break; }
                    } else if (f >= a0 - mcfg->steps * melt_period() && f < a0) {      /* F, D: the history (melthist's H0) */
                        int hs = a0 - mcfg->steps * melt_period(), o = (f - hs) % melt_period(), s = (f - hs) / melt_period();
                        int prev = s ? m_hist[idx] >> (s - 1) & 1 : 1, now = m_hist[idx] >> s & 1;
                        if (o < A && prev != now) want = now ? pw[o] : pb[o];
                    }
                    if (f >= a0) {
                        int o = f - a0;
                        if (k.type == MT_M) want = o < own_n(rail, melt_lvl[band]) ? (rail ? 1 : 2) : 0;
                        else if (k.type == MT_F) want = o < nf ? g16[o * 1024 + (melt_lvl[band] << 5 | (rail ? 30 : 0))] & 3 : 0;
                        if (k.type == MT_M && got != melt_ph(0, idx, f)) { FAIL("melt arms differ at %d (%s)", f, k.name); break; }
                        if (k.name[1] == '0' && k.type == MT_M && got != R[ci][o + ra0]) { FAIL("S0 != melthist R at melt frame %d", o); break; }
                    }
                    if (k.name[1] == '0' && k.type == MT_M && f < ra0 && f < a0 && got != R[ci][f]) { FAIL("S0 != melthist R at %d", f); break; }
                    if (got != want) { FAIL("%s kind %s pixel %d frame %d: phase %d, want %d", sn[cfg], k.name, idx, f, got, want); break; }
                }
                if (k.rset) {
                    if (drive != 0 && cfg) FAIL("%s pixel %d: the shake's net drive %d", k.name, idx, drive);
                    if (!cfg && drive != 0) printf("note: the test waveform's A2 round trip is not DC-balanced (net %d)\n", drive);
                    if (shaken != tr * (count(&a2_b2w, 1) + count(&a2_b2w, 2) + count(&a2_w2b, 1) + count(&a2_w2b, 2)) / 1)
                        FAIL("%s pixel %d: %d shake frames driven, want %d", k.name, idx, shaken, tr * (count(&a2_b2w, 1) + count(&a2_b2w, 2) + count(&a2_w2b, 1) + count(&a2_w2b, 2)));
                }
                checked++;
            }
        }
        printf("meltshake %s: GC16 %d + rest %d, shakes of 0/%d/%d/%d/%d round trips (%d frames each) end at a0 %d, melt run %d frames (%.1f s); %ld sampled pixel programs ok\n",
               sn[cfg], nf, a0 - nf - 2 * A * T[4], T[1], T[2], T[3], T[4], 2 * A, a0, melt_len(), melt_len() * FRAME_MS / 1e3, checked);
    }
    free(g16); free(a2);
}

/* the meltstrength suite: every pixel's program decoded independently from the waveform (shake, melt count per band and
 * scale); T2x1 is meltshake's S2 (the same frames, a0 aside); T3x1's shake is 3 trips of the same frames; the shakes are
 * DC-balanced; the melts scale as specified (x1, x1.5, x2 of the own-curve count, at least x1, at most the curves' 8) */
static void meltstrength_tests(const uint8_t *wbf, size_t wn)
{
    const char *sn[] = { "meltstrengthtest", "meltstrength" }, *kn[] = { "meltshaketest", "meltshake" };
    /* the specified melt frames [scale][rail: 0 black, 1 white][band]: the own-curve counts x1, x1.5 (halves up), x2, capped at 8 */
    static const int want_n[3][2][MB] = {
        { { 5, 3, 2, 1 }, { 2, 3, 4, 5 } }, { { 8, 5, 3, 2 }, { 3, 5, 6, 8 } }, { { 8, 6, 4, 2 }, { 4, 6, 8, 8 } } };
    epd_wbf w;
    uint8_t *g16, *a2;
    if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
    const int ti = epd_wbf_temp_index(&w, 24);
    const int nf = epd_wbf_frames(&w, EPD_GC16, ti, &g16), na = epd_wbf_frames(&w, EPD_A2, ti, &a2);
    if (nf <= 0 || na <= 0 || na > 64) { FAIL("wbf frames"); return; }
    int pw[64], pb[64];
    for (int k = 0; k < na; k++) { pw[k] = a2[k * 1024 + (30 << 5 | 0)] & 3; pb[k] = a2[k * 1024 + (0 << 5 | 30)] & 3; }
    for (int cfg = 0; cfg < 2; cfg++) {
        static uint8_t R[CELL * CELL / 37 + 2][1400];
        int nref = 0;
        melt_select(kn[cfg]);
        const int ka0 = melt_arm0();
        if (ka0 + 60 > 1400 || strcmp(melt_kinds[2].name, "S2") || mcfg->trips[2] != 2) { FAIL("meltstrength: the meltshake reference"); return; }
        for (int idx = 0; idx < CELL * CELL; idx += 37, nref++)
            for (int f = 0; f < ka0 + 60; f++) R[nref][f] = (uint8_t)melt_ph(2, idx, f);
        melt_select(sn[cfg]);
        const int a0 = melt_arm0(), A = a2_b2w.n, d = ka0 - a0;
        if (MELT_NKIND != 8 || !mcfg->shake || A != na || a2_w2b.n != na) FAIL("%s: kinds %d, A2 %d", sn[cfg], MELT_NKIND, A);
        if (nf != melt_g || mcfg->trips[0] != 2 || mcfg->trips[1] != 3 || a0 != nf + mcfg->rrest + 2 * A * 3) FAIL("%s: trips %d/%d, a0 %d", sn[cfg], mcfg->trips[0], mcfg->trips[1], a0);
        if (mcfg->rrest != (cfg ? 850 : 20)) FAIL("%s: rest %d", sn[cfg], mcfg->rrest);
        if (d != 2 * A * ((cfg ? 8 : 4) - 3)) FAIL("%s: a0 %d, meltshake's %d", sn[cfg], a0, ka0);      /* (meltshake's longest shake: 8 trips, its test config 4) */
        /* the scaled tables: per band and scale, white and black pixels */
        for (int sc = 0; sc < 3; sc++)
            for (int rail = 0; rail < 2; rail++)
                for (int b = 0; b < MB; b++) {
                    const seq *q = &m_own[sc][rail][b];
                    const int n1 = own_n(rail, melt_lvl[b]);
                    double x = n1 * (sc + 2) / 2.0;
                    int e = (int)(x + 0.5);
                    if (e > 8) e = 8;
                    if (q->n != want_n[sc][rail][b] || q->n != e || q->n < n1) FAIL("melt x%d rail %d band %d: %d frames, want %d", sc + 2, rail, b, q->n, want_n[sc][rail][b]);
                    for (int i = 0; i < q->n; i++) if (q->ph[i] != (rail ? 1 : 2)) { FAIL("melt x%d rail %d band %d: frame %d is %d", sc + 2, rail, b, i, q->ph[i]); break; }
                }
        long checked = 0;
        int t2kind = -1;
        for (int kind = 0; kind < MELT_NKIND; kind++) if (!strcmp(melt_kinds[kind].name, "T2x1")) t2kind = kind;
        for (int kind = 0; kind < MELT_NKIND; kind++) {
            const mkind k = melt_kinds[kind];
            const int tr = k.st >= 0 ? mcfg->trips[k.st] : 0, s0 = a0 - 2 * A * tr, sc = k.sc ? k.sc : 2;
            if (k.hammer) FAIL("meltstrength: kind %s has a hammer", k.name);
            for (int ci = 0, idx = 0; idx < CELL * CELL; idx += 37, ci++) {
                const int rail = m_hist[idx] >> (mcfg->steps - 1) & 1, band = m_band[idx];
                int drive = 0, shaken = 0;
                for (int f = 0; f < a0 + 60; f++) {
                    int got = melt_ph(kind, idx, f), want = 0;
                    if (k.rset) {
                        if (f < nf) want = g16[f * 1024 + ((rail ? 30 : 0) << 5 | 30)] & 3;
                        else if (f >= s0 && f < a0) {
                            const int j = (f - s0) % (2 * A);
                            want = rail ? (j < A ? pb[j] : pw[j - A]) : (j < A ? pw[j] : pb[j - A]);
                            drive += (want == 2) - (want == 1);
                            shaken += want != 0;
                        }
                    } else if (f >= a0 - mcfg->steps * melt_period() && f < a0) {      /* F, D: the history (melthist's H0) */
                        int hs = a0 - mcfg->steps * melt_period(), o = (f - hs) % melt_period(), s = (f - hs) / melt_period();
                        int prev = s ? m_hist[idx] >> (s - 1) & 1 : 1, now = m_hist[idx] >> s & 1;
                        if (o < A && prev != now) want = now ? pw[o] : pb[o];
                    }
                    if (f >= a0) {
                        int o = f - a0;
                        if (k.type == MT_M) {
                            int n1 = own_n(rail, melt_lvl[band]), e = (int)(n1 * sc / 2.0 + 0.5);
                            if (e > 8) e = 8;
                            want = o < e ? (rail ? 1 : 2) : 0;
                        } else if (k.type == MT_F) want = o < nf ? g16[o * 1024 + (melt_lvl[band] << 5 | (rail ? 30 : 0))] & 3 : 0;
                    }
                    if (got != want) { FAIL("%s kind %s pixel %d frame %d: phase %d, want %d", sn[cfg], k.name, idx, f, got, want); break; }
                    if (kind == t2kind) {      /* T2x1 == meltshake's S2: the GC16 at the same frames, the shake and melt a0 apart */
                        if (f < nf && got != R[ci][f]) { FAIL("T2x1 != S2 at %d", f); break; }
                        if (f >= s0 && got != R[ci][f + d]) { FAIL("T2x1 != S2 at %d", f); break; }
                    }
                    if (k.st == 1 && f >= s0 && f < a0 - 2 * A && got != melt_ph(kind, idx, f + 2 * A)) { FAIL("%s: trip not periodic at %d", k.name, f); break; }
                    if (k.st == 1 && f >= a0 - 4 * A && f < a0 && got != melt_ph(t2kind, idx, f)) { FAIL("%s: last 2 trips != T2x1's shake at %d", k.name, f); break; }
                }
                if (k.rset) {
                    const int per = count(&a2_b2w, 1) + count(&a2_b2w, 2) + count(&a2_w2b, 1) + count(&a2_w2b, 2);
                    if (drive != 0 && cfg) FAIL("%s pixel %d: the shake's net drive %d", k.name, idx, drive);
                    if (shaken != tr * per) FAIL("%s pixel %d: %d shake frames driven, want %d", k.name, idx, shaken, tr * per);
                }
                checked++;
            }
        }
        printf("meltstrength %s: GC16 %d + rest %d, shakes of 2 / 3 round trips (%d frames each) end at a0 %d (meltshake's %d), melt run %d frames (%.1f s); %ld sampled pixel programs ok\n",
               sn[cfg], nf, a0 - nf - 2 * A * 3, 2 * A, a0, ka0, melt_len(), melt_len() * FRAME_MS / 1e3, checked);
        if (cfg) {
            printf("meltstrength melt frames (white / black pixel), bands 26 / 22 / 18 / 14:");
            for (int sc = 0; sc < 3; sc++) {
                printf(" x%s", sc == 0 ? "1" : sc == 1 ? "1.5" : "2");
                for (int b = 0; b < MB; b++) printf(" %d/%d", m_own[sc][1][b].n, m_own[sc][0][b].n);
                printf(";");
            }
            printf("\n");
        }
    }
    free(g16); free(a2);
}
/* the meltdark suite: every pixel's program decoded independently from the waveform. C is meltstrength's T3x1 (same
 * frames, same a0); every arm's light band (band 0) is C's; the dark bands (1..3) per arm: DX2 = x2 melt (== T3x2's),
 * DBK = a white pixel A2 to black then the black rail's count of white frames, DSH = two more round trips (DC-balanced)
 * then the x1 melt, DG16 = the x1 melt, idle, then one GC16 level -> level at one common frame for every dark pixel */
static void meltdark_tests(const uint8_t *wbf, size_t wn)
{
    const char *sn[] = { "meltdarktest", "meltdark" }, *kn[] = { "meltstrengthtest", "meltstrength" };
    static const int n1[2][MB] = { { 5, 3, 2, 1 }, { 2, 3, 4, 5 } };      /* the x1 melt frames [rail: 0 black, 1 white][band] */
    epd_wbf w;
    uint8_t *g16, *a2;
    if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
    const int ti = epd_wbf_temp_index(&w, 24);
    const int nf = epd_wbf_frames(&w, EPD_GC16, ti, &g16), na = epd_wbf_frames(&w, EPD_A2, ti, &a2);
    if (nf <= 0 || na <= 0 || na > 64) { FAIL("wbf frames"); return; }
    int pw[64], pb[64];
    for (int k = 0; k < na; k++) { pw[k] = a2[k * 1024 + (30 << 5 | 0)] & 3; pb[k] = a2[k * 1024 + (0 << 5 | 30)] & 3; }
    for (int cfg = 0; cfg < 2; cfg++) {
        static uint8_t R[2][CELL * CELL / 37 + 2][1400];       /* meltstrength's T3x1, T3x2 */
        int nref = 0;
        melt_select(kn[cfg]);
        const int ka0 = melt_arm0(), t31 = 3, t32 = 5;
        if (ka0 + 60 > 1400 || strcmp(melt_kinds[t31].name, "T3x1") || strcmp(melt_kinds[t32].name, "T3x2")) { FAIL("meltdark: the meltstrength reference"); return; }
        for (int idx = 0; idx < CELL * CELL; idx += 37, nref++)
            for (int f = 0; f < ka0 + 60; f++) { R[0][nref][f] = (uint8_t)melt_ph(t31, idx, f); R[1][nref][f] = (uint8_t)melt_ph(t32, idx, f); }
        melt_select(sn[cfg]);
        const int a0 = melt_arm0(), A = a2_b2w.n;
        if (MELT_NKIND != 7 || a0 != ka0 || A != na || nf != melt_g || mcfg->trips[1] != 3) FAIL("%s: kinds %d, a0 %d, meltstrength's %d", sn[cfg], MELT_NKIND, a0, ka0);
        /* the common GC16 start: after the longest dark x1 melt + DK_GAP */
        int g0 = 0;
        for (int rail = 0; rail < 2; rail++) for (int b = DARK_B0; b < MB; b++) if (n1[rail][b] > g0) g0 = n1[rail][b];
        g0 += DK_GAP;
        if (g0 != dk_g0) FAIL("%s: DG16 starts %d frames after a0, want %d", sn[cfg], dk_g0, g0);
        int nzg = 0;
        for (int b = DARK_B0; b < MB; b++) for (int k = 0; k < nf; k++) nzg += (g16[k * 1024 + (melt_lvl[b] << 5 | melt_lvl[b])] & 3) != 0;
        if (!nzg) FAIL("%s: the GC16 level -> level drives nothing in the dark bands", sn[cfg]);
        long checked = 0;
        int dsh_check = 0;
        for (int kind = 0; kind < MELT_NKIND; kind++) {
            const mkind k = melt_kinds[kind];
            const int s0 = a0 - 6 * A;
            for (int ci = 0, idx = 0; idx < CELL * CELL; idx += 37, ci++) {
                const int rail = m_hist[idx] >> (mcfg->steps - 1) & 1, band = m_band[idx], dark = band >= DARK_B0, lvl = melt_lvl[band];
                const int mph = rail ? 1 : 2, nb = n1[rail][band];
                int drive = 0;
                for (int f = 0; f < melt_len() + 4; f++) {
                    int got = melt_ph(kind, idx, f), want = 0;
                    if (k.rset) {
                        if (f < nf) want = g16[f * 1024 + ((rail ? 30 : 0) << 5 | 30)] & 3;
                        else if (f >= s0 && f < a0) { const int j = (f - s0) % (2 * A); want = rail ? (j < A ? pb[j] : pw[j - A]) : (j < A ? pw[j] : pb[j - A]); }
                    } else if (f >= a0 - mcfg->steps * melt_period() && f < a0) {      /* F, D: the history (melthist's H0) */
                        int hs = a0 - mcfg->steps * melt_period(), o = (f - hs) % melt_period(), s = (f - hs) / melt_period();
                        int prev = s ? m_hist[idx] >> (s - 1) & 1 : 1, now = m_hist[idx] >> s & 1;
                        if (o < A && prev != now) want = now ? pw[o] : pb[o];
                    }
                    if (f >= a0) {
                        const int o = f - a0;
                        if (k.type == MT_F) want = o < nf ? g16[o * 1024 + (lvl << 5 | (rail ? 30 : 0))] & 3 : 0;
                        else if (k.type == MT_M && (!dark || !k.dk)) want = o < nb ? mph : 0;
                        else if (k.type == MT_M && k.dk == DK_X2) { int e = nb * 2 > 8 ? 8 : nb * 2; want = o < e ? mph : 0; }
                        else if (k.type == MT_M && k.dk == DK_BK) {
                            const int nk = n1[0][band];
                            if (rail) want = o < A ? pb[o] : o < A + nk ? 2 : 0;
                            else want = o < nk ? 2 : 0;
                        } else if (k.type == MT_M && k.dk == DK_SH) {
                            if (o < 4 * A) { const int j = o % (2 * A); want = rail ? (j < A ? pb[j] : pw[j - A]) : (j < A ? pw[j] : pb[j - A]); drive += (want == 2) - (want == 1); }
                            else want = o - 4 * A < nb ? mph : 0;
                        } else if (k.type == MT_M && k.dk == DK_G16) {
                            if (o < nb) want = mph;
                            else if (o >= g0 && o - g0 < nf) want = g16[(o - g0) * 1024 + (lvl << 5 | lvl)] & 3;
                        }
                    }
                    if (got != want) { FAIL("%s kind %s pixel %d frame %d: phase %d, want %d", sn[cfg], k.name, idx, f, got, want); break; }
                    if (k.type == MT_M) {      /* C == meltstrength's T3x1; the light band of every arm == C; DX2's dark bands == T3x2 */
                        if (f < ka0 + 60 && (!k.dk || !dark) && got != R[0][ci][f]) { FAIL("%s pixel %d != T3x1 at %d", k.name, idx, f); break; }
                        if (f < ka0 + 60 && k.dk == DK_X2 && dark && got != R[1][ci][f]) { FAIL("DX2 pixel %d != T3x2 at %d", idx, f); break; }
                        if (f < a0 && got != R[0][ci][f]) { FAIL("%s pixel %d: before a0 != T3x1 at %d", k.name, idx, f); break; }
                    }
                }
                if (k.dk == DK_SH && dark) { if (drive != 0) FAIL("DSH pixel %d: the extra shake's net drive %d", idx, drive); dsh_check++; }
                checked++;
            }
        }
        if (!dsh_check) FAIL("%s: no DSH dark pixel checked", sn[cfg]);
        /* one common start of the GC16: every dark pixel of DG16 is idle (after its melt) until g0, light pixels all the way */
        for (int k = 0; k < MELT_NKIND; k++) if (melt_kinds[k].dk == DK_G16) {
            for (int rail = 0; rail < 2; rail++)
                for (int b = 0; b < MB; b++) {
                    const seq *q = melt_armseq(k, rail, b);
                    int first = -1;
                    for (int i = n1[rail][b]; i < q->n && first < 0; i++) if (q->ph[i]) first = i;
                    if (b >= DARK_B0 ? first < g0 || q->n != g0 + nf : q->n != n1[rail][b]) FAIL("DG16 rail %d band %d: first GC16 frame %d, length %d", rail, b, first, q->n);
                }
        }
        printf("meltdark %s: a0 %d (meltstrength's), run %d frames (%.1f s); %ld sampled pixel programs ok\n", sn[cfg], a0, melt_len(), melt_len() * FRAME_MS / 1e3, checked);
        if (cfg) {
            printf("meltdark arm lengths after a0 in frames (white / black pixel), bands 26 / 22 / 18 / 14 (A2 %d, GC16 %d):\n", A, nf);
            for (int k = 0; k < MELT_NKIND; k++) {
                if (melt_kinds[k].type != MT_M) continue;
                printf("  %-5s", melt_kinds[k].name);
                for (int b = 0; b < MB; b++) {
                    const seq *qw = melt_armseq(k, 1, b), *qb = melt_armseq(k, 0, b);
                    int cw = 0, cb = 0;
                    for (int i = 0; i < qw->n; i++) cw += qw->ph[i] != 0;
                    for (int i = 0; i < qb->n; i++) cb += qb->ph[i] != 0;
                    printf("  %d/%d (driven %d/%d)", qw->n, qb->n, cw, cb);
                }
                printf("\n");
            }
        }
    }
    free(g16); free(a2);
}

/* the meltdark2 suite: every sampled pixel's program decoded from the waveform. Light band (0) of every arm == meltdark's C;
 * DBK and DG16 == meltdark's DBK and DG16 frame for frame; G16B / G16W = x1 melt, A2 (uncut) to the black / white rail, idle,
 * one GC16 rail -> level; BKG = (white pixel: A2 to black), idle, one GC16 black -> level. A tiny model: the level the pixel
 * stands on when its GC16 pass starts is the rail (the rail drive is the A2 transition that ends there, nothing else drives
 * between it and the GC16), the GC16 frames are the waveform's [to << 5 | from] column of exactly that rail level. */
static void meltdark2_tests(const uint8_t *wbf, size_t wn)
{
    const char *sn[] = { "meltdark2test", "meltdark2" }, *dn[] = { "meltdarktest", "meltdark" };
    static const int n1[2][MB] = { { 5, 3, 2, 1 }, { 2, 3, 4, 5 } };      /* the x1 melt frames [rail: 0 black, 1 white][band] */
    epd_wbf w;
    uint8_t *g16, *a2;
    if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
    const int ti = epd_wbf_temp_index(&w, 24);
    const int nf = epd_wbf_frames(&w, EPD_GC16, ti, &g16), na = epd_wbf_frames(&w, EPD_A2, ti, &a2);
    if (nf <= 0 || na <= 0 || na > 64) { FAIL("wbf frames"); return; }
    int pw[64], pb[64];
    for (int k = 0; k < na; k++) { pw[k] = a2[k * 1024 + (30 << 5 | 0)] & 3; pb[k] = a2[k * 1024 + (0 << 5 | 30)] & 3; }
    for (int cfg = 0; cfg < 2; cfg++) {
        static uint8_t R[3][CELL * CELL / 37 + 2][1400];       /* meltdark's C, DBK, DG16 */
        int nref = 0;
        melt_select(dn[cfg]);
        const int ka0 = melt_arm0();
        if (ka0 + 80 > 1400 || strcmp(melt_kinds[0].name, "C") || strcmp(melt_kinds[2].name, "DBK") || strcmp(melt_kinds[4].name, "DG16")) { FAIL("meltdark2: the meltdark reference"); return; }
        const int kdg0 = dk_g0;
        for (int idx = 0; idx < CELL * CELL; idx += 37, nref++)
            for (int f = 0; f < ka0 + 80; f++) { R[0][nref][f] = (uint8_t)melt_ph(0, idx, f); R[1][nref][f] = (uint8_t)melt_ph(2, idx, f); R[2][nref][f] = (uint8_t)melt_ph(4, idx, f); }
        melt_select(sn[cfg]);
        const int a0 = melt_arm0(), A = a2_b2w.n;
        if (MELT_NKIND != 7 || a0 != ka0 || A != na || nf != melt_g) FAIL("%s: kinds %d, a0 %d, meltdark's %d", sn[cfg], MELT_NKIND, a0, ka0);
        int pre = 0;
        for (int rail = 0; rail < 2; rail++) for (int b = DARK_B0; b < MB; b++) if (n1[rail][b] + A > pre) pre = n1[rail][b] + A;
        int g0 = kdg0 > pre + DK_RGAP ? kdg0 : pre + DK_RGAP;
        if (g0 != dk2_g0 || g0 != kdg0) FAIL("%s: the common GC16 start %d, want %d (meltdark's %d)", sn[cfg], dk2_g0, g0, kdg0);
        long checked = 0;
        int rails_seen = 0;
        for (int kind = 0; kind < MELT_NKIND; kind++) {
            const mkind k = melt_kinds[kind];
            for (int ci = 0, idx = 0; idx < CELL * CELL; idx += 37, ci++) {
                const int rail = m_hist[idx] >> (mcfg->steps - 1) & 1, band = m_band[idx], dark = band >= DARK_B0, lvl = melt_lvl[band];
                const int mph = rail ? 1 : 2, nb = n1[rail][band];
                for (int f = 0; f < melt_len() + 4; f++) {
                    int got = melt_ph(kind, idx, f), want = 0;
                    if (k.type == MT_M && f < a0) want = R[0][ci][f];                  /* T3x1's history and shake */
                    else if (f >= a0 - mcfg->steps * melt_period() && f < a0 && k.type != MT_M) {      /* F, D: the history (melthist's H0) */
                        int hs = a0 - mcfg->steps * melt_period(), o = (f - hs) % melt_period(), s = (f - hs) / melt_period();
                        int prev = s ? m_hist[idx] >> (s - 1) & 1 : 1, now = m_hist[idx] >> s & 1;
                        if (o < A && prev != now) want = now ? pw[o] : pb[o];
                    }
                    if (f >= a0) {
                        const int o = f - a0;
                        if (k.type == MT_F) want = o < nf ? g16[o * 1024 + (lvl << 5 | (rail ? 30 : 0))] & 3 : 0;
                        else if (k.type == MT_M && !dark) want = o < nb ? mph : 0;            /* the light band: C's x1 melt */
                        else if (k.type == MT_M) {
                            const int from = k.dk == DK_G16B || k.dk == DK_BKG ? 0 : k.dk == DK_G16W ? 30 : lvl;     /* the level the GC16 pass starts from */
                            int rail_end = -1;                          /* the frame (after a0) the rail drive ends on, -1 none */
                            if (k.dk == DK_BK) {
                                const int nk = n1[0][band];
                                if (rail) want = o < A ? pb[o] : o < A + nk ? 2 : 0;
                                else want = o < nk ? 2 : 0;
                            } else {
                                if (k.dk != DK_BKG && o < nb) want = mph;
                                if (k.dk == DK_G16B) { if (o >= nb && o < nb + A) want = pb[o - nb]; rail_end = nb + A; }
                                if (k.dk == DK_G16W) { if (o >= nb && o < nb + A) want = pw[o - nb]; rail_end = nb + A; }
                                if (k.dk == DK_BKG) { if (rail && o < A) want = pb[o]; rail_end = rail ? A : 0; }
                                if (k.dk == DK_G16P) rail_end = nb;
                                if (o >= g0 && o - g0 < nf) want = g16[(o - g0) * 1024 + (lvl << 5 | from)] & 3;
                                if (rail_end < 0 || (k.dk != DK_G16P && g0 - rail_end < DK_RGAP)) FAIL("%s pixel %d: only %d idle frames on the rail before the GC16", k.name, idx, g0 - rail_end);
                                if (k.dk != DK_G16P && o == g0 && f == a0 + g0) rails_seen++;
                            }
                        }
                    }
                    if (got != want) { FAIL("%s kind %s pixel %d frame %d: phase %d, want %d", sn[cfg], k.name, idx, f, got, want); break; }
                    if (k.type == MT_M) {      /* the light band == meltdark's C, DBK and DG16 == meltdark's, frame for frame */
                        if (f < ka0 + 80 && !dark && got != R[0][ci][f]) { FAIL("%s pixel %d != meltdark C at %d", k.name, idx, f); break; }
                        if (f < ka0 + 80 && k.dk == DK_BK && got != R[1][ci][f]) { FAIL("DBK pixel %d != meltdark DBK at %d", idx, f); break; }
                        if (f < ka0 + 80 && k.dk == DK_G16P && got != R[2][ci][f]) { FAIL("DG16 pixel %d != meltdark DG16 at %d", idx, f); break; }
                    }
                }
                checked++;
            }
        }
        if (!rails_seen) FAIL("%s: no rail-start GC16 pixel checked", sn[cfg]);
        /* the GC16 rail -> level drives something in every dark band (else the arm would be only its rail drive) */
        for (int b = DARK_B0; b < MB; b++) for (int from = 0; from <= 30; from += 30) {
            int nz = 0;
            for (int k = 0; k < nf; k++) nz += (g16[k * 1024 + (melt_lvl[b] << 5 | from)] & 3) != 0;
            if (!nz) FAIL("%s: the GC16 level %d from %d drives nothing", sn[cfg], melt_lvl[b], from);
        }
        printf("meltdark2 %s: a0 %d (meltdark's), GC16 start %d frames after a0 (meltdark's DG16: %d), run %d frames (%.1f s); %ld sampled pixel programs ok\n",
               sn[cfg], a0, g0, kdg0, melt_len(), melt_len() * FRAME_MS / 1e3, checked);
        if (cfg) {
            printf("meltdark2 arm lengths after a0 in frames (white / black pixel), bands 26 / 22 / 18 / 14 (A2 %d, GC16 %d):\n", A, nf);
            for (int k = 0; k < MELT_NKIND; k++) {
                if (melt_kinds[k].type != MT_M) continue;
                printf("  %-5s", melt_kinds[k].name);
                for (int b = 0; b < MB; b++) {
                    const seq *qw = melt_armseq(k, 1, b), *qb = melt_armseq(k, 0, b);
                    int cw = 0, cb = 0;
                    for (int i = 0; i < qw->n; i++) cw += qw->ph[i] != 0;
                    for (int i = 0; i < qb->n; i++) cb += qb->ph[i] != 0;
                    printf("  %d/%d (driven %d/%d)", qw->n, qb->n, cw, cb);
                }
                printf("\n");
            }
        }
    }
    free(g16); free(a2);
}


/* ---- dcleak: the schedule, the drive frames and the reveal, decoded from the waveform ---- */

static void dcleak_tests(const uint8_t *wbf, size_t wn)
{
    const char *sn[] = { "dcleaktest", "dcleak", "dcdrainofftest", "dcdrainbursttest", "dcdrainscantest", "dcdrainoff", "dcdrainburst", "dcdrainscan" };
    const dcl_cfg *wantcfg[] = { &dcl_test, &dcl_full, &dcl_draintest, &dcl_draintest, &dcl_draintest, &dcl_drain, &dcl_drain, &dcl_drain };
    const int wantcells[] = { 18, 35, 15, 15, 15, 35, 35, 35 }, wantmode[] = { 0, 0, 1, 2, 0, 1, 2, 0 };
    epd_wbf w;
    uint8_t *g16, *a2;
    if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
    const int ti = epd_wbf_temp_index(&w, 24);
    const int nf = epd_wbf_frames(&w, EPD_GC16, ti, &g16), na = epd_wbf_frames(&w, EPD_A2, ti, &a2);
    if (nf <= 0 || na <= 0) { FAIL("wbf frames"); return; }
    /* the reveal and the A2, decoded here again (new * 32 + old; 30 = white, 0 = black) */
    int rev[2][128], pb[128], pw[128];
    if (nf > 128 || na > 128) { FAIL("dcleak: waveform too long for the test"); return; }
    for (int k = 0; k < nf; k++) { rev[0][k] = g16[k * 1024 + (16 << 5 | 30)] & 3; rev[1][k] = g16[k * 1024 + (24 << 5 | 30)] & 3; }
    for (int k = 0; k < na; k++) { pb[k] = a2[k * 1024 + (0 << 5 | 30)] & 3; pw[k] = a2[k * 1024 + (30 << 5 | 0)] & 3; }
    int rdiff = 0;
    for (int k = 0; k < nf; k++) rdiff += rev[0][k] != rev[1][k];
    if (!rdiff) FAIL("dcleak: the mid and the light reveal are the same frames (no second grey to compare)");
    for (int cfg = 0; cfg < 8; cfg++) {
        plan p;
        plan_make(&p, sn[cfg], 5 + cfg, 0);
        const char *bad = NULL;
        if (lab_compile(&p, &bad)) { FAIL("%s: %s does not compile", sn[cfg], bad); continue; }
        const int T = dcl_t, A = a2_w2b.n;
        if (!epdlab.split || dcl != wantcfg[cfg]) FAIL("%s: split %d / config", sn[cfg], epdlab.split);
        if (A != na || a2_b2w.n != na) FAIL("%s: A2 %d / %d vs %d", sn[cfg], A, a2_b2w.n, na);
        /* the waits as stated: 5 s, 2 min, 15 min at FRAME_MS */
        if (cfg == 1 && (dcl->w[0] != (int)(5000 / FRAME_MS + .5) || dcl->w[1] != (int)(120000 / FRAME_MS + .5) || dcl->w[2] != (int)(900000 / FRAME_MS + .5)))
            FAIL("dcleak: the waits %d / %d / %d frames are not 5 s / 2 min / 15 min", dcl->w[0], dcl->w[1], dcl->w[2]);
        if (wantcfg[cfg]->chunk == 64 && dcl->chunk != 64) FAIL("dcleak: chunk %d", dcl->chunk);
        long cells = 0, driven_cells = 0;
        int longest = 0;
        for (int i = 0; i < NCELL; i++) {
            char k = 0; int n = 0, wi = 0;
            const int c = !strcmp(p.cond[i], "C");
            if (!strcmp(p.cond[i], "-")) { if (epdlab.s[i].n || epdlab.s2[i].n) FAIL("%s: an empty cell has a program", sn[cfg]); continue; }
            if (!c && dcl_parse(p.cond[i], &k, &n, &wi)) { FAIL("%s: cell %d: %s", sn[cfg], i, p.cond[i]); continue; }
            cells++;
            for (int h = 0; h < 2; h++) {
                const seq *q = h ? &epdlab.s2[i] : &epdlab.s[i];
                /* the reveal: from frame T, the same frames in every cell (rev), idle after */
                if (q->n != T + nf) { FAIL("%s cell %s half %d: %d frames, want %d", sn[cfg], p.cond[i], h, q->n, T + nf); continue; }
                for (int f = 0; f < nf; f++) if (q->ph[T + f] != rev[h][f]) { FAIL("%s cell %s half %d: reveal frame %d is %d, want %d", sn[cfg], p.cond[i], h, f, q->ph[T + f], rev[h][f]); break; }
                /* the drive: the two halves drive the same frames */
                if (memcmp(q->ph, epdlab.s[i].ph, (size_t)T)) FAIL("%s cell %s: the halves drive different frames before the reveal", sn[cfg], p.cond[i]);
            }
            const seq *q = &epdlab.s[i];
            if (c) { for (int f = 0; f < T; f++) if (q->ph[f]) { FAIL("%s: a C cell drives at %d", sn[cfg], f); break; } continue; }
            driven_cells++;
            /* frames of the program before the reveal, decoded: the drive proper = the last chunk's end is at T - W - 1; nothing between it and the reveal but idle (D),
             * or the A2 back to white and idle (B, H) */
            const int last = T - dcl->w[wi] - 1, nch = n / dcl->chunk;
            const int first = last - dcl_span(n) + 1;            /* the first chunk's first frame */
            if (k == 'D') {
                for (int f = 0; f < T; f++) {
                    int in = f >= first && f <= last && (f - first) % (dcl->chunk + dcl->gap) < dcl->chunk;
                    if (q->ph[f] != (in ? 2 : 0)) { FAIL("%s %s: frame %d is %d (want %d: a pure white rail frame in a chunk, idle else)", sn[cfg], p.cond[i], f, q->ph[f], in ? 2 : 0); break; }
                }
                if (first < 0) FAIL("%s %s: starts before frame 0", sn[cfg], p.cond[i]);
                int wf = 0, bf = 0;
                for (int f = 0; f < T; f++) { wf += q->ph[f] == 2; bf += q->ph[f] == 1; }
                if (wf != n || bf) FAIL("%s %s: %d white, %d black frames before the reveal (want %d, 0)", sn[cfg], p.cond[i], wf, bf, n);
                if (q->ph[last] != 2 || (last + 1 < T && q->ph[last + 1])) FAIL("%s %s: the drive does not end at T - W - 1", sn[cfg], p.cond[i]);
            } else {
                const int a0 = first - A;
                if (a0 < 0) { FAIL("%s %s: starts before frame 0", sn[cfg], p.cond[i]); continue; }
                for (int f = 0; f < T; f++) {
                    int want = 0;
                    if (f >= a0 && f < first) want = pb[f - a0];
                    else if (f >= first && f <= last && (f - first) % (dcl->chunk + dcl->gap) < dcl->chunk) want = k == 'B' ? 1 : 0;
                    else if (f > last && f - last - 1 < A) want = pw[f - last - 1];
                    if (q->ph[f] != want) { FAIL("%s %s: frame %d is %d (want %d)", sn[cfg], p.cond[i], f, q->ph[f], want); break; }
                }
                /* the black-ward chunks are pure black frames on a black pixel: the n of them after the A2 to black, none before it ends */
                int bl = 0;
                for (int f = first; f <= last; f++) bl += q->ph[f] == 1;
                if (bl != (k == 'B' ? n : 0)) FAIL("%s %s: %d black frames in the chunks", sn[cfg], p.cond[i], bl);
                if (dcl->w[wi] <= A) FAIL("%s %s: the wait is shorter than the A2 back", sn[cfg], p.cond[i]);
            }
            /* the chunks: nch runs, gaps of cfg->gap */
            int runs = 0;
            for (int f = first; f <= last; f++) if ((f - first) % (dcl->chunk + dcl->gap) == 0) runs++;
            if (runs != nch) FAIL("%s %s: %d chunks, want %d", sn[cfg], p.cond[i], runs, nch);
            if (T - first > longest) longest = T - first;
        }
        /* one longest program ends its wait at T (so T is the earliest start's frame + its length) and starts at frame 0 */
        int zero = 0;
        for (int i = 0; i < NCELL; i++) {
            if (!strcmp(p.cond[i], "C")) continue;
            for (int f = 0; f < T; f++) if (epdlab.s[i].ph[f]) { zero += f == 0; break; }
        }
        (void)zero;
        int maxlen = 0;
        for (int i = 0; i < NCELL; i++) if (dcl_len(p.cond[i]) > maxlen) maxlen = dcl_len(p.cond[i]);
        if (maxlen != T) FAIL("%s: the longest program is %d, the reveal at %d", sn[cfg], maxlen, T);
        if (epdlab.total != T + nf + 3) FAIL("%s: total %d, want %d", sn[cfg], epdlab.total, T + nf + 3);
        /* the key's description names D and W for every cell */
        for (int i = 0; i < NCELL; i++) {
            char d[200];
            dcl_describe(p.cond[i], d, sizeof d);
            if (strcmp(p.cond[i], "C") && strcmp(p.cond[i], "-") && (!strstr(d, "frames") || !strstr(d, "W "))) FAIL("describe %s: %s", p.cond[i], d);
        }
        /* an unknown name, an n that is no multiple of the chunk, a wait letter out of range */
        seq z = { 0 };
        if (!compile_suite(sn[cfg], "D7a", &z) || !compile_suite(sn[cfg], "D64d", &z) || !compile_suite(sn[cfg], "D0a", &z) || !compile_suite(sn[cfg], "X64a", &z))
            FAIL("%s: a bad name compiles", sn[cfg]);
        printf("%s: %ld cells (%ld driven), reveal at frame %d (%.1f s), %d frames in all (%.1f min of drive; ~%.1f min with the calibration), longest program %d; programs ok\n",
               sn[cfg], cells, driven_cells, T, T * FRAME_MS / 1e3, epdlab.total, lab_drive_s() / 60, (lab_drive_s() + CALIB_S) / 60, longest);
        if (cells != wantcells[cfg]) FAIL("%s: %ld cells", sn[cfg], cells);
        /* dcdrain: the wait mode: the run's segments (off / burst: the first run ends 3 idle frames after the last drive frame or the burst,
         * the second starts at the reveal; the frames between are not played = the rails down); one wait for every cell */
        if (!strncmp(sn[cfg], "dcdrain", 7)) {
            if (dcl_mode(sn[cfg]) != wantmode[cfg]) FAIL("%s: mode %d", sn[cfg], dcl_mode(sn[cfg]));
            const int last = T - dcl->w[0] - 1, want_end = last + 1 + (wantmode[cfg] == 2 ? dcl->burst : 0) + 3;
            if (wantmode[cfg]) {
                if (epdlab.seg_end != want_end || epdlab.resume != T || epdlab.skipped != T - want_end) FAIL("%s: segments %d / %d / %d, want %d / %d", sn[cfg], epdlab.seg_end, epdlab.resume, epdlab.skipped, want_end, T);
                /* nothing is driven in the frames that are not played, in any cell, either half; the last played frame of the first run is idle */
                for (int i = 0; i < NCELL; i++)
                    for (int f = epdlab.seg_end - 1; f < T && f < epdlab.s[i].n; f++)
                        if (epdlab.s[i].ph[f] || epdlab.s2[i].ph[f]) { FAIL("%s: cell %d drives at the unplayed frame %d", sn[cfg], i, f); i = NCELL; break; }
                /* the last drive frame is inside the first run: nothing driven after seg_end (the whole program's drive is before it) */
                int lastdrv = -1;
                for (int i = 0; i < NCELL; i++) for (int f = 0; f < T && f < epdlab.s[i].n; f++) if (epdlab.s[i].ph[f] && f > lastdrv) lastdrv = f;
                if (lastdrv != last) FAIL("%s: the last drive frame %d, want %d", sn[cfg], lastdrv, last);
                printf("%s: the first run to frame %d (%d neutral frames after the drive), %d frames not played (rails down ~%.1f s), reveal at %d; panel on %d of %d frames (%.1f s)\n",
                       sn[cfg], epdlab.seg_end, epdlab.seg_end - last - 1, epdlab.skipped, epdlab.skipped * FRAME_MS / 1e3, T, epdlab.total - epdlab.skipped, epdlab.total,
                       (epdlab.total - epdlab.skipped) * FRAME_MS / 1e3);
            } else if (epdlab.seg_end || epdlab.skipped) FAIL("%s: scan has segments", sn[cfg]);
        } else if (epdlab.seg_end) FAIL("%s: segments", sn[cfg]);
    }
    free(g16); free(a2);
}

/* the ranking of dcleak: the order given is kept, ranks scored per condition */
static void dcleak_judge_tests(void)
{
    char pp[256], jp[256];
    const char *td = getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp";
    snprintf(pp, sizeof pp, "%s/glassine-epdlab-plan-XXXXXX", td);
    snprintf(jp, sizeof jp, "%s/glassine-epdlab-judge-XXXXXX", td);
    int f1 = mkstemp(pp), f2 = mkstemp(jp);
    if (f1 < 0 || f2 < 0) { FAIL("mkstemp"); return; }
    close(f1); close(f2);
    unlink(jp);
    plan_path = pp; judge_path = jp;
    plan p;
    plan_make(&p, "dcleaktest", 4, 0);
    plan_write(&p);
    /* rank the D32c cells first, then the C ones last-named; light: only one cell */
    char names[NCELL][3];
    char *lb[NCELL + 1];
    int n = 1, first = -1;
    lb[0] = "mid";
    for (int i = NCELL - 1; i >= 0; i--) if (!strcmp(p.cond[i], "D32c")) { label(i, names[n]); lb[n] = names[n]; n++; if (first < 0) first = i; }
    if (judge(n, lb)) FAIL("dcleak judge");
    if (judge(2, (char *[]){ "light", names[1] })) FAIL("dcleak judge light");
    int ord[NCELL + 1];
    if (!judge_order(0, ord) || ord[0] != first || ord[3] != -1) FAIL("dcleak: the ranking order is not kept (first %d, want %d)", ord[0], first);
    if (!judge_order(1, ord) || ord[0] != first || ord[1] != -1) FAIL("dcleak: the light ranking");
    printf("dcleak judge: ok (the order given is the ranking; mid and light recorded)\n");
    key();
    unlink(pp); unlink(jp);
    plan_path = PLAN; judge_path = JUDGE;
}

/* the pipeline: a dctest run on the fake DRM device (-DEPD_HOST, 85 Hz timer), dry; every flipped
 * frame's words in every cell's rect are what the cell's program says, in order */
#define FMAX 4096
static uint8_t fsig[FMAX][NCELL], fsig2[FMAX][NCELL];
static uint32_t fhash[FMAX][NCELL];           /* the melt suite: a hash of the cell's words */
static uint32_t fmm[FMAX][MM_NROWMAX];          /* meltmatch: a hash of each block's words */
static int nflip;
static void on_flip(uint32_t fb, const uint32_t *w, int lines)
{
    (void)fb; (void)lines;
    int j = __atomic_load_n(&nflip, __ATOMIC_ACQUIRE);
    if (j >= FMAX) return;
    const int line0 = EPD_DATA0 / EPD_LINE, col0 = EPD_DATA0 % EPD_LINE;
    if (epdlab.mm) {
        for (int r = 0; r < mm_nr; r++) {
            const epd_rect b = mm_panel(r);
            uint32_t h = 2166136261u;
            for (int ly = 0; ly < MM_BLW; ly++) {
                const uint32_t *q = w + (size_t)(line0 + PH - 1 - (b.y + ly)) * EPD_LINE + col0 + b.x / 8;
                for (int k = 0; k < MM_WPL; k++) h = (h ^ (q[k] & 0xFFFFu)) * 16777619u;
            }
            fmm[j][r] = h;
        }
        __atomic_store_n(&nflip, j + 1, __ATOMIC_RELEASE);
        return;
    }
    for (int i = 0; i < NCELL; i++) {
        epd_rect r = epdlab.r[i];
        int sig = -1;
        for (int y = r.y; y < r.y + r.h; y += 17) {
            const uint32_t *q = w + (size_t)(line0 + PH - 1 - y) * EPD_LINE + col0 + r.x / 8;
            for (int k = 0; k < r.w / 8; k++) {
                uint32_t v = q[k] & 0xFFFFu;
                int ph = v == 0 ? 0 : v == 0x5555u ? 1 : v == 0xAAAAu ? 2 : 3;
                if (sig == -1) sig = ph; else if (sig != ph) sig = 3;
            }
        }
        fsig[j][i] = (uint8_t)sig;
        if (epdlab.split) {             /* dcleak: the two halves of the cell, each its own signature */
            for (int h = 0; h < 2; h++) {
                int sg = -1;
                const int y0 = r.y + h * (r.h / 2);
                for (int y = y0; y < y0 + r.h / 2; y += 7) {
                    const uint32_t *q = w + (size_t)(line0 + PH - 1 - y) * EPD_LINE + col0 + r.x / 8;
                    for (int k = 0; k < r.w / 8; k++) {
                        uint32_t v = q[k] & 0xFFFFu;
                        int ph = v == 0 ? 0 : v == 0x5555u ? 1 : v == 0xAAAAu ? 2 : 3;
                        if (sg == -1) sg = ph; else if (sg != ph) sg = 3;
                    }
                }
                if (h) fsig2[j][i] = (uint8_t)sg; else fsig[j][i] = (uint8_t)sg;
            }
        }
        if (epdlab.melt) {
            uint32_t h = 2166136261u;
            for (int y = r.y; y < r.y + r.h; y++) {
                const uint32_t *q = w + (size_t)(line0 + PH - 1 - y) * EPD_LINE + col0 + r.x / 8;
                for (int k = 0; k < r.w / 8; k++) h = (h ^ (q[k] & 0xFFFFu)) * 16777619u;
            }
            fhash[j][i] = h;
        }
    }
    __atomic_store_n(&nflip, j + 1, __ATOMIC_RELEASE);
}

/* the flipped frame fl against the program frame j of every cell */
static int frame_matches(int fl, int j, uint32_t (*want_h)[NCELL])
{
    for (int i = 0; i < NCELL; i++) {
        if (epdlab.melt) { if (fhash[fl][i] != want_h[j][i]) return 0; continue; }
        if (fsig[fl][i] != (j < epdlab.s[i].n ? epdlab.s[i].ph[j] : 0)) return 0;
        if (epdlab.split && fsig2[fl][i] != (j < epdlab.s2[i].n ? epdlab.s2[i].ph[j] : 0)) return 0;
    }
    return 1;
}

static void pipeline(const char *suite)
{
    char tmp[256];
    snprintf(tmp, sizeof tmp, "%s/glassine-epdlab-test-XXXXXX", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
    int fd = mkstemp(tmp);
    if (fd < 0) { FAIL("mkstemp"); return; }
    close(fd);
    status_path = tmp;
    plan p;
    plan_make(&p, suite, 11, 1);
    epd_stream_qos = -2;
    epd_stream_host_flip = on_flip;
    setenv("GLASSINE_EPDLAB_NOSETTLE", "1", 1);
    const char *bad = NULL;
    if (lab_compile(&p, &bad)) { FAIL("pipeline: %s", bad); return; }
    int rc = lab_run(&p, wbf_path, 24);
    if (rc) FAIL("pipeline: lab_run %d", rc);
    int n = __atomic_load_n(&nflip, __ATOMIC_ACQUIRE), at = -1;
    static uint16_t img[CELL * CW];
    static uint32_t want_h[FMAX][NCELL];
    if (epdlab.melt) {          /* (every pixel of every cell, by a hash of the cell's words) */
        for (int j = 0; j < epdlab.total && j < FMAX; j++)
            for (int i = 0; i < NCELL; i++) {
                uint32_t h = 2166136261u;
                int any = epdlab.kind[i] >= 0 && j < melt_len() ? melt_image(epdlab.kind[i], j, img) : (memset(img, 0, sizeof img), 0);
                (void)any;
                for (int k = 0; k < CELL * CW; k++) h = (h ^ img[k]) * 16777619u;
                want_h[j][i] = h;
            }
    }
    /* the played frames in order: all of them (one run), or [0, seg_end) then [resume, total) (dcdrain off / burst: two runs; the flips
     * between them (the stream's link going down and up) are not the programs': the second run is searched after the first) */
    const int e1 = epdlab.seg_end ? epdlab.seg_end : epdlab.total, e2 = epdlab.seg_end ? epdlab.total - epdlab.resume : 0;
    int at2 = -1;
    for (int o = 0; o + e1 <= n && at < 0; o++) {
        int ok = 1;
        for (int q = 0; q < e1 && ok; q++) ok = frame_matches(o + q, q, want_h);
        if (ok) at = o;
    }
    if (at >= 0 && e2) {
        for (int o = at + e1; o + e2 <= n && at2 < 0; o++) {
            int ok = 1;
            for (int q = 0; q < e2 && ok; q++) ok = frame_matches(o + q, epdlab.resume + q, want_h);
            if (ok) at2 = o;
        }
        if (at2 < 0) at = -1;
    }
    if (at < 0) FAIL("pipeline: the %d programs' frames are not in the %d flipped frames", epdlab.total, n);
    else printf("pipeline %s (dry, fake DRM): %d flipped frames; the %d program frames of %d cells found at flip %d\n", suite, n, epdlab.total, NCELL, at);
    FILE *f = fopen(tmp, "r");
    char line[512];
    int valid = 0;
    while (f && fgets(line, sizeof line, f)) valid |= !!strstr(line, "valid: every frame");
    if (f) fclose(f);
    if (!valid) FAIL("pipeline: the log does not say valid");
    unlink(tmp);
    (void)start; (void)serve;
}

/* meltmatch: the dry run on the fake DRM device; every flipped frame's words of every block are what mm_row_frame says */
static void pipeline_mm(const char *suite)
{
    char tmp[256];
    snprintf(tmp, sizeof tmp, "%s/glassine-epdlab-test-XXXXXX", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
    int fd = mkstemp(tmp);
    if (fd < 0) { FAIL("mkstemp"); return; }
    close(fd);
    status_path = tmp;
    plan p;
    plan_make(&p, suite, 11, 1);
    epd_stream_qos = -2;
    epd_stream_host_flip = on_flip;
    setenv("GLASSINE_EPDLAB_NOSETTLE", "1", 1);
    const char *bad = NULL;
    nflip = 0;
    if (lab_compile(&p, &bad)) { FAIL("pipeline: %s", bad); return; }
    int rc = lab_run(&p, wbf_path, 24);
    if (rc) FAIL("pipeline: lab_run %d", rc);
    const int n = __atomic_load_n(&nflip, __ATOMIC_ACQUIRE), T = epdlab.total;
    static uint32_t want[FMAX][MM_NROWMAX];
    static uint16_t img[MM_NWMAX];
    for (int j = 0; j < T && j < FMAX; j++)
        for (int r = 0; r < mm_nr; r++) {
            uint32_t h = 2166136261u;
            mm_row_frame(r, j, img);
            for (size_t k = 0; k < MM_NW; k++) h = (h ^ img[k]) * 16777619u;
            want[j][r] = h;
        }
    int at = -1;
    for (int o = 0; o + T <= n && at < 0; o++) {
        int ok = 1;
        for (int q = 0; q < T && ok; q++) ok = !memcmp(fmm[o + q], want[q], sizeof want[q]);
        if (ok) at = o;
    }
    if (at < 0) FAIL("pipeline %s: the %d program frames of %d blocks are not in the %d flipped frames", suite, T, mm_nr, n);
    else printf("pipeline %s (dry, fake DRM): %d flipped frames; the %d program frames of %d blocks found at flip %d\n", suite, n, T, mm_nr, at);
    FILE *f = fopen(tmp, "r");
    char line[512];
    int valid = 0;
    while (f && fgets(line, sizeof line, f)) valid |= !!strstr(line, "valid: every frame");
    if (f) fclose(f);
    if (!valid) FAIL("pipeline: the log does not say valid");
    unlink(tmp);
}

/* judge + key: two judgments recorded and scored per condition and time */
static void judge_tests(void)
{
    char pp[256], jp[256];
    const char *td = getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp";
    snprintf(pp, sizeof pp, "%s/glassine-epdlab-plan-XXXXXX", td);
    snprintf(jp, sizeof jp, "%s/glassine-epdlab-judge-XXXXXX", td);
    int f1 = mkstemp(pp), f2 = mkstemp(jp);
    if (f1 < 0 || f2 < 0) { FAIL("mkstemp"); return; }
    close(f1); close(f2);
    unlink(jp);
    plan_path = pp; judge_path = jp;
    plan p;
    plan_make(&p, "dc", 21, 0);
    plan_write(&p);
    /* mark every D5000 cell at t0, nothing at t10 */
    char *lb[NCELL + 1];
    char names[NCELL][3];
    int n = 1;
    lb[0] = "t0";
    for (int i = 0; i < NCELL; i++) if (!strcmp(p.cond[i], "D5000")) { label(i, names[n]); lb[n] = names[n]; n++; }
    if (judge(n, lb) || judge(1, (char *[]){ "t10" })) FAIL("judge");
    int mark[NCELL], have;
    judge_read(0, mark, &have);
    int m = 0;
    for (int i = 0; i < NCELL; i++) m += mark[i] && !strcmp(p.cond[i], "D5000");
    if (!have || m != 3) FAIL("t0: %d D5000 cells marked", m);
    judge_read(1, mark, &have);
    m = 0;
    for (int i = 0; i < NCELL; i++) m += mark[i];
    if (!have || m) FAIL("t10: %d marked", m);
    for (int i = 0; i < NCELL; i++) if (!strcmp(p.cond[i], "-")) { char l[3]; label(i, l); if (!judge(2, (char *[]){ "t0", l })) FAIL("an empty cell was judged"); break; }
    printf("judge: ok (t0 and t10 recorded, scored per condition)\n");
    key();
    unlink(pp); unlink(jp);
    plan_path = PLAN; judge_path = JUDGE;
}

/* ---- meltrail: the picture, the arms (== the engine's EPD_MELT frames for the same pixels), the payback ---- */

/* the engine runs EPD_MELT (rn rail frames) over the cell as a flash of the stale pixels from the history's end state: its frame f's words
 * over the cell == melt_image(kind, a0 + f) (or the kind's own frame, all kinds share the pre-arm); returns the words that differ */
static long rail_engine_run(const uint8_t *wbf, size_t wn, int kind, int rn, int cap, int *nfr)
{
    static epd_engine E;
    const int line0 = EPD_DATA0 / EPD_LINE, col0 = EPD_DATA0 % EPD_LINE, S = mcfg->steps, a0 = melt_arm0();
    epd_rect r = cell_panel(17);
    static uint16_t img[CELL * CW];
    if (epd_init(&E, wbf, wn, 24)) { FAIL("meltrail: engine"); return -1; }
    epd_assume(&E, 30);
    memset(m_cont, 255, sizeof m_cont);
    epd_set_content(&E, m_cont, PW);
    for (int ly = 0; ly < CELL; ly++)
        for (int lx = 0; lx < CELL; lx++) m_cont[(size_t)(r.y + ly) * PW + r.x + lx] = (m_hist[ly * CELL + lx] >> (S - 1) & 1) ? 255 : 0;
    int n0;
    melt_engine_run(&E, r, EPD_A2, MELT_NKIND - 1, 0, 0, &n0);          /* (the panel on the history's last rails) */
    int nm = 0;
    for (int ly = 0; ly < CELL; ly++)
        for (int lx = 0; lx < CELL; lx++) {
            const size_t i = (size_t)(r.y + ly) * PW + r.x + lx;
            const int idx = ly * CELL + lx, cls = m_band[idx] & 7;
            /* the record the history leaves, and stale where the scroll touched the pixel (the engine only ran the last A2 step) */
            epd_px_put(&E, i, EPD_F_DC, 0, 0, 0, 0, m_dc[idx], 0);
            epd_px_put(&E, i, EPD_F_STALE, 0, 0, 0, 0, 0, cls != RC_IDLE);
            m_cont[i] = cls == RC_BLACK ? 0 : cls == RC_WHITE || cls == RC_IDLE ? 255 : (uint8_t)melt_gray(melt_lvl[cls]);
        }
    epd_dc_pay_melt = cap;
    epd_dc_pay_white = 0;       /* (the arms model the black frames of the payback only) */
    long diff = 0;
    int f = 0, ed[2] = { 0, 0 };
    epd_submit(&E, r, EPD_MODE_A2LEN(EPD_MELT, rn), 2);
    while (epd_schedule(&E) || !epd_idle(&E)) {
        memcpy(m_wf, E.tpl, sizeof m_wf);
        if (E.nrun > 0) { epd_render(&E, m_wf, ed); epd_advance(&E, NULL, NULL); }
        melt_image(kind, a0 + f, img);
        for (int ly = 0; ly < CELL; ly++)
            for (int q = 0; q < CW; q++)
                diff += (m_wf[(size_t)(line0 + PH - 1 - (r.y + ly)) * EPD_LINE + col0 + r.x / 8 + q] & 0xFFFFu) != img[ly * CW + q];
        if (++f > 400) break;
        nm++;
    }
    *nfr = f;
    for (int ly = 0; ly < CELL && !diff; ly++)       /* every driven pixel ends on its content */
        for (int lx = 0; lx < CELL; lx++) {
            const size_t i = (size_t)(r.y + ly) * PW + r.x + lx;
            const int cls = m_band[ly * CELL + lx] & 7, want = cls == RC_BLACK ? 0 : cls == RC_WHITE ? 30 : cls == RC_IDLE ? 30 : melt_lvl[cls];
            if (epd_px_level(&E, (size_t)(r.y + ly) * EPD_W + r.x + lx) != want) { diff++; (void)i; break; }
        }
    epd_free(&E);
    (void)nm;
    return diff;
}

static void meltrail_tests(const uint8_t *wbf, size_t wn)
{
    if (!melt_ok) { FAIL("meltrail: the waveform's tables did not load"); return; }
    const char *sn[] = { "meltrailtest", "meltrail" };
    for (int cfg = 0; cfg < 2; cfg++) {
        melt_select(sn[cfg]);
        const int S = mcfg->steps, per = melt_period(), a0 = melt_arm0(), A = a2_b2w.n, PL = 2 * mdcpre;
        if (MELT_NKIND != 6 || strcmp(melt_kinds[0].name, "G") || strcmp(melt_kinds[5].name, "RP4")) FAIL("%s: the kinds", sn[cfg]);
        if (a0 != PL + S * per + mcfg->rest || melt_hs(0) != PL) FAIL("%s: timeline (a0 %d)", sn[cfg], a0);
        if (cfg && melt_len() + 3 > 1000) FAIL("%s: %d frames, the suite should be short", sn[cfg], melt_len() + 3);
        /* the classes: white / grey 26 / grey 22 areas, black text, and the white the scroll never touched */
        long cnt[MBX] = { 0 }, ink = 0, kcn[KC_N] = { 0 };
        for (int i = 0; i < CELL * CELL; i++) { cnt[m_band[i] & 7]++; kcn[m_band[i] >> KC_SHIFT]++; }
        for (int c = 0; c < MBX; c++) if (c != 2 && c != 3 && c != RC_IDLE && !cnt[c]) FAIL("%s: no pixel of class %d", sn[cfg], c);
        if (cnt[2] || cnt[3]) FAIL("%s: pixels of the bands 18 / 14", sn[cfg]);
        ink = cnt[RC_BLACK];
        if (ink < CELL * CELL / 8 || ink > CELL * CELL / 2) FAIL("%s: the text covers %ld of %d pixels", sn[cfg], ink, CELL * CELL);
        for (int i = 0; i < CELL * CELL; i++) {
            const int cls = m_band[i] & 7, h = m_hist[i];
            if (cls == RC_IDLE && h != (1 << S) - 1) { FAIL("%s: an untouched white pixel has a history", sn[cfg]); break; }
            if (cls == RC_BLACK && (h >> (S - 1) & 1)) { FAIL("%s: a text pixel ends on the white rail", sn[cfg]); break; }
            if (cls == RC_WHITE && !(h >> (S - 1) & 1)) { FAIL("%s: a white pixel ends on the black rail", sn[cfg]); break; }
        }
        /* the programs: pulses first (every kind, every pixel), the history as the A2 steps say, idle, then the kind's cells */
        epd_wbf w;
        uint8_t *g, *a2;
        if (epd_wbf_load(&w, wbf, wn)) { FAIL("wbf"); return; }
        const int t = epd_wbf_temp_index(&w, 24), ng = epd_wbf_frames(&w, EPD_GC16, t, &g), na = epd_wbf_frames(&w, EPD_A2, t, &a2);
        if (ng <= 0 || na <= 0 || na != A) { FAIL("meltrail: waveform frames"); return; }
        uint8_t *tabs[4];
        const int rns[4] = { 0, 2, 4, 8 };
        int nms[4];
        for (int v = 0; v < 4; v++) tabs[v] = epd_melt_table_r(g, ng, a2, na, rns[v], 1, &nms[v]);
        long checked = 0, paid = 0, white_wh = 0;
        for (int kind = 0; kind < MELT_NKIND; kind++) {
            const int rl = kind_rl(kind);
            for (int idx = 0; idx < CELL * CELL; idx += 13) {
                const int h = m_hist[idx], rail = h >> (S - 1) & 1, cls = m_band[idx] & 7, kc = m_band[idx] >> KC_SHIFT;
                const int lvl = cls == RC_BLACK ? 0 : cls >= RC_WHITE ? 30 : melt_lvl[cls];
                int bad_arm = 0;
                for (int f = 0; f < a0 + 60 && !bad_arm; f++) {
                    int got = melt_ph(kind, idx, f), want = 0;
                    if (f < PL) want = f % 2 == 0 ? 2 : 0;
                    else if (f < a0 - mcfg->rest) {
                        int hf = f - PL, s = hf / per, o = hf % per, prev = s ? h >> (s - 1) & 1 : 1, now = h >> s & 1;
                        if (o < A && prev != now) want = now ? a2_b2w.ph[o] : a2_w2b.ph[o];
                    } else if (f >= a0 && cls != RC_IDLE) {
                        const int o = f - a0, cell = lvl << 5 | (rail ? 30 : 0);
                        if (!rl) want = o < ng ? g[o * 1024 + cell] & 3 : 0;                                /* G: the GC16's */
                        else if (rl != RL_RP4) { int v = rl - RL_M; want = o < nms[v] ? tabs[v][o * 1024 + cell] & 3 : 0; }
                        else {                                                                            /* RP4: R4's with kc_k black frames before the cell's insertion point */
                            int ins = 0, pay = epd_melt_pay_cell(lvl, rail ? 30 : 0, na, 4, 1, &ins), k = pay ? kc_k[kc] : 0;
                            int src = o < ins + (k ? 0 : 0) ? o : o < ins + k ? -1 : o - k;
                            if (!k) src = o;
                            want = src < 0 ? 1 : src < nms[2] ? tabs[2][src * 1024 + cell] & 3 : 0;
                        }
                    }
                    if (got != want) { FAIL("%s kind %s pixel %d (class %d, rail %d) frame %d: phase %d, want %d", sn[cfg], melt_kinds[kind].name, idx, cls, rail, f, got, want); bad_arm = 1; }
                }
                if (!bad_arm) checked++;
                if (kind == 5 && kc) paid++;
                if (kind == 3 && cls == RC_WHITE && rail) white_wh += count(melt_armseq(kind, rail, m_band[idx]), 2);
            }
        }
        /* the unified arms drive no black frame into a white pixel on white and no white frame into a black one on black (no flash) */
        for (int kind = 2; kind <= 5; kind++)
            for (int idx = 0; idx < CELL * CELL; idx += 7) {
                const int rail = m_hist[idx] >> (S - 1) & 1, cls = m_band[idx] & 7;
                if (cls != RC_WHITE && cls != RC_BLACK) continue;
                const seq *q = melt_armseq(kind, rail, m_band[idx]);
                const int rn = kind == 2 ? 2 : kind == 3 || kind == 5 ? 4 : 8;
                if (cls == RC_WHITE && (count(q, 1) || count(q, 2) != rn)) FAIL("%s %s: a white pixel on white gets %d black / %d white frames (want 0 / %d)", sn[cfg], melt_kinds[kind].name, count(q, 1), count(q, 2), rn);
                if (cls == RC_BLACK && (count(q, 2) || count(q, 1) < rn)) FAIL("%s %s: a black pixel on black gets %d white / %d black frames (want 0 / >= %d)", sn[cfg], melt_kinds[kind].name, count(q, 2), count(q, 1), rn);
            }
        /* RP4 vs R4: the same frames plus the payback's black frames, so the DC differs by exactly the payback */
        long dcdiff = 0, pxk = 0;
        for (int idx = 0; idx < CELL * CELL; idx += 3) {
            const int rail = m_hist[idx] >> (S - 1) & 1, band = m_band[idx];
            const seq *a = melt_armseq(3, rail, band), *b = melt_armseq(5, rail, band);
            if (!a || !b) continue;
            const int k = kc_k[band >> KC_SHIFT];
            dcdiff += net_of_seq(b) - net_of_seq(a) + k;
            pxk += k > 0;
            if (b->n != a->n + k) FAIL("RP4 pixel %d: %d frames, R4 %d, payback %d", idx, b->n, a->n, k);
        }
        if (dcdiff) FAIL("%s: RP4's net drive differs from R4's by more than the payback (%ld)", sn[cfg], dcdiff);
        if (!pxk && cfg) FAIL("%s: no pixel pays (the preload leaves no surplus)", sn[cfg]);
        for (int v = 0; v < 4; v++) free(tabs[v]);
        free(g); free(a2);
        printf("meltrail %s: classes 26 %ld, 22 %ld, black %ld, white %ld, white untouched %ld; %d steps of %d frames, %d white pulses, arm at frame %d, run %d frames; %ld sampled pixel programs ok, %ld pixels pay (kc %ld/%ld/%ld/%ld)\n",
               sn[cfg], cnt[0], cnt[1], cnt[RC_BLACK], cnt[RC_WHITE], cnt[RC_IDLE], S, per, mdcpre, a0, melt_len(), checked, pxk, kcn[0], kcn[1], kcn[2], kcn[3]);
        (void)paid; (void)white_wh;
    }
    /* the engine's own frames for the same cell: M, R2, R4, R8 (no payback), RP4 (payback 4 from the suite's record) */
    melt_select("meltrailtest");
    static const struct { int kind, rn, cap; } er[] = { { 1, 0, 0 }, { 2, 2, 0 }, { 3, 4, 0 }, { 4, 8, 0 }, { 5, 4, 4 }, { 3, 4, 0 } };
    for (unsigned j = 0; j < sizeof er / sizeof *er; j++) {
        int nfr;
        long d = rail_engine_run(wbf, wn, er[j].kind, er[j].rn, er[j].cap, &nfr);
        if (d) FAIL("meltrail: engine EPD_MELT (rail %d, payback %d) differs from the %s arm in %ld words", er[j].rn, er[j].cap, melt_kinds[er[j].kind].name, d);
        else printf("meltrail: the engine's EPD_MELT (melt_rail %d, dc_pay_melt %d) == the %s arm frame by frame (%d frames)\n", er[j].rn, er[j].cap, melt_kinds[er[j].kind].name, nfr);
    }
}

/* ---- meltmatch: the candidates, the plan, the picture, the programs (== the engine's frames), the picks ---- */
static uint8_t mm_cont[PW * PH];
static uint32_t mm_wf[EPD_WORDS];
static long mm_driven;         /* the engine words compared that drive some pixel */

/* the engine runs the update of rect r (mode, content mm_cont) to its end; its frame k's words over r against the block's frame a0 + k of
 * region (row, pos: MM_CMAX = the bar); the differing words (the frames up to nfr, beyond the engine's last the suite's must be idle) */
static long mm_engine_run(epd_engine *E, epd_rect r, int mode, int row, int nfr_min, int *nfr)
{
    const int line0 = EPD_DATA0 / EPD_LINE, col0 = EPD_DATA0 % EPD_LINE;
    static uint16_t img[MM_NWMAX];
    const epd_rect b = mm_panel(row);
    long diff = 0;
    int f = 0, ed[2] = { 0, 0 };
    epd_submit(E, r, mode, 0);
    for (;;) {
        const int more = epd_schedule(E) || !epd_idle(E);
        if (!more && f >= nfr_min) break;
        memcpy(mm_wf, E->tpl, sizeof mm_wf);
        if (E->nrun > 0) { epd_render(E, mm_wf, ed); epd_advance(E, NULL, NULL); }
        mm_row_frame(row, mm.a0 + f, img);
        for (int ly = r.y - b.y; ly < r.y - b.y + r.h; ly++)
            for (int q = (r.x - b.x) / 8; q < (r.x - b.x + r.w) / 8; q++) {
                uint32_t ew = mm_wf[(size_t)(line0 + PH - 1 - (b.y + ly)) * EPD_LINE + col0 + b.x / 8 + q] & 0xFFFFu, iw = img[(size_t)ly * MM_WPL + q];
                diff += ew != iw;
                mm_driven += ew != 0;
            }
        if (++f > 400) break;
    }
    *nfr = f;
    return diff;
}

static void meltmatch_suite_tests(const uint8_t *wbf, size_t wn, const char *su)
{
    char sut[32];
    snprintf(sut, sizeof sut, "%stest", su);
    mm_use(su);
    const int v2 = mm_var == 2, v3 = mm_var == 3;
    /* the candidates */
    int total = 0;
    for (int r = 0; r < mm_nr; r++) {
        mm_cand c[MM_CMAX];
        const int lv = mm_lvl[r], rl = mm_rail(lv), n = mm_cands(lv, c, MM_CMAX), n0 = own_n(rl, lv);
        const char push = rl ? 'B' : 'W';
        int today = 0, uniq = 1;
        total += n;
        if (n < 4 || n > MM_CMAX) FAIL("meltmatch %d: %d candidates", lv, n);
        if (v3) {       /* the listed rows: the two reference ends first (the darker, the lighter), then candidates strictly between by the model */
            int uq = 1;
            if (n < 6 || n > 8) FAIL("meltmatch3 %d: %d cells, want 6..8", lv, n);
            if (c[0].ref != 1 || c[1].ref != 2) FAIL("meltmatch3 %d: the reference ends are not first", lv);
            if (!(c[0].lvl < lv && lv < c[1].lvl)) FAIL("meltmatch3 %d: the reference ends %s (%.1f) and %s (%.1f) do not bracket the target", lv, c[0].s, c[0].lvl, c[1].s, c[1].lvl);
            for (int i = 0; i < n; i++) {
                const int len = (int)strlen(c[i].s);
                if (len < 1 || len > MM_MAXLEN || len > EPD_MELT_SEQMAX) FAIL("meltmatch3 %d: %s has %d frames", lv, c[i].s, len);
                if (c[i].s[0] != push) FAIL("meltmatch3 %d: %s does not start with a push frame", lv, c[i].s);
                if (strspn(c[i].s, "WB0") != (size_t)len) FAIL("meltmatch3 %d: %s has a bad frame", lv, c[i].s);
                if (fabs(mm_model(rl, c[i].s) - c[i].lvl) > 1e-9) FAIL("meltmatch3 %d: %s model level mismatch", lv, c[i].s);
                if (i >= 2 && (c[i].ref || c[i].lvl < c[0].lvl - 1e-9 || c[i].lvl > c[1].lvl + 1e-9)) FAIL("meltmatch3 %d: %s (%.1f) is not between the reference ends (%.1f, %.1f)", lv, c[i].s, c[i].lvl, c[0].lvl, c[1].lvl);
                for (int j = 0; j < i; j++) uq &= !!strcmp(c[i].s, c[j].s);
                char e[64], er[96];
                epd_melt_cfg cf;
                snprintf(e, sizeof e, "%d%c:%s", lv, rl ? 'w' : 'b', c[i].s);
                if (epd_melt_seq_parse(e, &cf, er, sizeof er) != 1) FAIL("meltmatch3 %d: melt_seq %s refused: %s", lv, e, er);
            }
            if (!uq) FAIL("meltmatch3 %d: a candidate twice", lv);
            continue;
        }
        if (v2) {       /* the listed candidates: a live one first, valid, unique, the model's level, up to 8 */
            int uq = 1, live = 0;
            if (n != 8) FAIL("meltmatch2 %d: %d candidates, want 8", lv, n);
            for (int i = 0; i < n; i++) {
                const int len = (int)strlen(c[i].s);
                if (len < 1 || len > MM_MAXLEN || len > EPD_MELT_SEQMAX) FAIL("meltmatch2 %d: %s has %d frames", lv, c[i].s, len);
                if (c[i].s[0] != push) FAIL("meltmatch2 %d: %s does not start with a push frame", lv, c[i].s);
                if (strspn(c[i].s, "WB0") != (size_t)len) FAIL("meltmatch2 %d: %s has a bad frame", lv, c[i].s);
                if (fabs(mm_model(rl, c[i].s) - c[i].lvl) > 1e-9) FAIL("meltmatch2 %d: %s model level mismatch", lv, c[i].s);
                for (int j = 0; j < i; j++) uq &= !!strcmp(c[i].s, c[j].s);
                live += c[i].live;
                /* every sequence is a melt_seq entry the engine accepts */
                char e[64], er[96];
                epd_melt_cfg cf;
                snprintf(e, sizeof e, "%d%c:%s", lv, rl ? 'w' : 'b', c[i].s);
                if (epd_melt_seq_parse(e, &cf, er, sizeof er) != 1) FAIL("meltmatch2 %d: melt_seq %s refused: %s", lv, e, er);
            }
            if (!uq) FAIL("meltmatch2 %d: a candidate twice", lv);
            if (live != 1 || !c[0].live) FAIL("meltmatch2 %d: the live candidate", lv);
            const char *want = lv >= 24 ? "BBWBW" : lv >= 20 ? "WWWW" : lv == 18 ? "WWW" : lv == 16 ? "WW" : lv == 14 ? "WW" : lv == 12 ? "W" : "WW";
            if (strcmp(c[0].s, want)) FAIL("meltmatch2 %d: the live candidate is %s, want %s", lv, c[0].s, want);
            continue;
        }
        for (int i = 0; i < n; i++) {
            const int len = (int)strlen(c[i].s);
            if (len < 1 || len > MM_MAXLEN || len > EPD_MELT_SEQMAX) FAIL("meltmatch %d: %s has %d frames", lv, c[i].s, len);
            if (c[i].s[0] != push) FAIL("meltmatch %d: %s does not start with a push frame", lv, c[i].s);
            if (strspn(c[i].s, "WB0") != (size_t)len) FAIL("meltmatch %d: %s has a bad frame", lv, c[i].s);
            if (fabs(mm_model(rl, c[i].s) - c[i].lvl) > 1e-9) FAIL("meltmatch %d: %s model level %.2f, listed %.2f", lv, c[i].s, mm_model(rl, c[i].s), c[i].lvl);
            if (c[i].pure) { for (int k = 0; k < len; k++) if (c[i].s[k] != push) FAIL("meltmatch %d: %s is no pure count", lv, c[i].s); today += len == n0; }
            else if (fabs(c[i].lvl - lv) > MM_REACH + 1e-9) FAIL("meltmatch %d: %s model level %.1f is out of reach", lv, c[i].s, c[i].lvl);
            for (int j = 0; j < i; j++) if (!strcmp(c[i].s, c[j].s)) uniq = 0;
        }
        if (!uniq) FAIL("meltmatch %d: a candidate twice", lv);
        if (today != 1) FAIL("meltmatch %d: today's count (%d frames) is %d times in the candidates", lv, n0, today);
        /* pure ones come first (n - 1, n, n + 1), the first pure one never leaves the pixel where it is */
        for (int i = 0; i < n && c[i].pure; i++) if (fabs(own_level(rl, (int)strlen(c[i].s)) - own_level(rl, 0)) < 0.5) FAIL("meltmatch %d: %s does nothing", lv, c[i].s);
        /* at least one candidate each side of the target in the model (the pure ones alone may not bracket it) */
        int lo = 0, hi = 0;
        for (int i = 0; i < n; i++) { lo += c[i].lvl < lv - 0.5; hi += c[i].lvl > lv + 0.5; }
        if (lv >= 14 && (!lo || !hi)) FAIL("meltmatch %d: the candidates do not bracket the target (%d below, %d above)", lv, lo, hi);
    }
    if (v3) {
        /* the round-2 fit: every observation of the eye is on the right side of its bar by the model */
        static const struct { int rail, lv; const char *dark, *light; } ob[] = {
            { 0, 22, "WWWW WWWWWB WWWWBW", "WWWWW WWWW0W WWWWWW WBWWWWW WWWWWWW" },
            { 0, 14, "WWBW WWWB", "WW0W WWW" },
            { 0, 10, "WWB WBW W", "WWW WWBW W0W WBWW WW" },
            { 0, 18, "WWW", "WWWW" },
            { 1, 26, "BBWBW", "BBWBWW" },
        };
        for (size_t i = 0; i < sizeof ob / sizeof *ob; i++) {
            char t[128], *sv;
            snprintf(t, sizeof t, "%s", ob[i].dark);
            for (char *q = strtok_r(t, " ", &sv); q; q = strtok_r(NULL, " ", &sv)) if (mm_model(ob[i].rail, q) >= ob[i].lv) FAIL("meltmatch3: fit: %s (%.1f) should be darker than %d", q, mm_model(ob[i].rail, q), ob[i].lv);
            snprintf(t, sizeof t, "%s", ob[i].light);
            for (char *q = strtok_r(t, " ", &sv); q; q = strtok_r(NULL, " ", &sv)) if (mm_model(ob[i].rail, q) <= ob[i].lv) FAIL("meltmatch3: fit: %s (%.1f) should be lighter than %d", q, mm_model(ob[i].rail, q), ob[i].lv);
        }
        static const struct { int rail; const char *s; double lv; } ex[] = { { 0, "WW", 12 }, { 0, "WBWW", 12 }, { 0, "WWWB", 12 }, { 0, "WWBW", 12 }, { 0, "W0W", 12 }, { 0, "W0WW", 16 },
                                                                            { 0, "WWWW", 20 }, { 1, "BBWBW", 24 } };
        for (size_t i = 0; i < sizeof ex / sizeof *ex; i++)
            if (fabs(mm_model(ex[i].rail, ex[i].s) - ex[i].lv) > 1.6) FAIL("meltmatch3: fit: %s %.1f, the eye matched %.0f", ex[i].s, mm_model(ex[i].rail, ex[i].s), ex[i].lv);
        double prev = -1;
        for (int u = 0; u <= 10; u++) { const double l = mm_model(0, "WWWWWWWWWW" + 10 - u); if (l < prev) FAIL("meltmatch3: the fitted curve falls at %d frames", u); prev = l; }
        prev = 31;
        for (int u = 0; u <= 6; u++) { const double l = mm_model(1, "BBBBBB" + 6 - u); if (l > prev) FAIL("meltmatch3: the white curve rises at %d frames", u); prev = l; }
        printf("meltmatch3: %d rows of 2 reference ends + candidates between them by the model; unique, valid melt_seq entries, <= %d frames; the refitted curves put every round-2 observation on its side of its bar\n", mm_nr, MM_MAXLEN);
    } else
    if (v2) {
        /* the re-fitted from-black curve: monotonic, and it reproduces round 1's picks (WW ~ 10..13, WWW ~ 18, WWWW under 20) */
        double prev = -1;
        for (int u = 0; u <= 10; u++) { const double l = mm_model(0, "WWWWWWWWWW" + 10 - u); if (l < prev) FAIL("meltmatch2: the fitted curve falls at %d frames", u); prev = l; }
        if (mm_model(0, "WW") < 10 || mm_model(0, "WW") > 13) FAIL("meltmatch2: fit WW %.1f", mm_model(0, "WW"));
        if (fabs(mm_model(0, "WWW") - 18) > 1) FAIL("meltmatch2: fit WWW %.1f", mm_model(0, "WWW"));
        if (mm_model(0, "WWWW") >= 20) FAIL("meltmatch2: fit WWWW %.1f is not below 20", mm_model(0, "WWWW"));
        if (mm_model(0, "WWWWWWW") <= 22) FAIL("meltmatch2: the 7-frame candidate does not reach 22 (%.1f)", mm_model(0, "WWWWWWW"));
        if (fabs(mm_model(1, "BBWBW") - 26) > 1e-9) FAIL("meltmatch2: the white curve changed");
        printf("meltmatch2: %d rows of 8 candidates, a live one first; unique, valid melt_seq entries, <= %d frames; the fitted from-black curve reproduces the picks\n", mm_nr, MM_MAXLEN);
    } else
    printf("meltmatch: %d candidates in %d rows (%d at least each); unique, <= %d frames, today's count among them, within reach of the target by the model\n", total, mm_nr, 4, MM_MAXLEN);

    /* the geometry: whole words, inside the view, the rows apart, clear of the photo marks, the labels in the free part */
    for (int r = 0; r < mm_nr; r++) {
        int vx, vy;
        mm_view(r, &vx, &vy);
        const epd_rect b = mm_panel(r);
        if (b.x % 8 || b.w % 8 || (vy + MM_BLH) % 8) FAIL("meltmatch row %d: not whole words (panel x %d)", r, b.x);
        if (vx + MM_BLW > VW - 40 || vy + MM_BLH + 40 > fid_xy[2][1] || vx < 100) FAIL("meltmatch row %d: outside the free part of the view", r);
        if (r && vy < MM_Y0 + (r - 1) * MM_YP + MM_BLH + 8 + 21) FAIL("meltmatch row %d: overlaps the labels of the row above", r);
        if (b.x < 0 || b.x + b.w > PW || b.y + b.h > PH) FAIL("meltmatch row %d: outside the panel", r);
    }
    if (MM_WPL * 8 != MM_BLH || MM_CELL % 8 || MM_BAR % 8) FAIL("meltmatch: the block is not whole words");

    /* the plan: deterministic, a permutation per row, another seed another order, written and read back the same */
    plan p1, p2, p3, p4;
    plan_make(&p1, su, 7, 0); plan_make(&p2, su, 7, 0); plan_make(&p3, su, 8, 0);
    if (memcmp(&p1, &p2, sizeof p1)) FAIL("meltmatch: a seed is not deterministic");
    if (!memcmp(p1.mm_perm, p3.mm_perm, sizeof p1.mm_perm)) FAIL("meltmatch: two seeds, one order");
    for (int r = 0; r < mm_nr; r++) {
        int seen[MM_CMAX] = { 0 };
        for (int i = 0; i < p1.mm_n[r]; i++) { if (p1.mm_perm[r][i] < 0 || p1.mm_perm[r][i] >= p1.mm_n[r] || seen[p1.mm_perm[r][i]]++) FAIL("meltmatch row %d: not a permutation", r); }
    }
    {
        char pp[256], jp[256];
        const char *td = getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp";
        snprintf(pp, sizeof pp, "%s/glassine-epdlab-plan-XXXXXX", td);
        snprintf(jp, sizeof jp, "%s/glassine-epdlab-judge-XXXXXX", td);
        int f1 = mkstemp(pp), f2 = mkstemp(jp);
        if (f1 < 0 || f2 < 0) { FAIL("mkstemp"); return; }
        close(f1); close(f2);
        unlink(jp);
        plan_path = pp; judge_path = jp;
        plan_write(&p1);
        if (plan_read(&p4) || strcmp(p4.suite, su) || p4.seed != 7 || memcmp(p4.mm_n, p1.mm_n, sizeof p1.mm_n) || memcmp(p4.mm_perm, p1.mm_perm, sizeof p1.mm_perm)) FAIL("meltmatch: the plan does not read back");
        /* the picks: judge writes them, the last pick of a row wins, a bad call records nothing */
        char *j1[] = { "t22", "c3", "t18", "c5", "t26", "c0" }, *j2[] = { "t22", "c2" }, *bad1[] = { "t23", "c1" }, *bad2[] = { "t22", "c9" }, *bad3[] = { "t22" }, *bad4[] = { "c1", "t22" };
        char *b10[] = { "t10", "c1" };
        if (judge(6, j1) || judge(2, j2) || judge(2, b10)) FAIL("meltmatch judge: a good call is refused");
        if (judge(2, bad1) != 2 || judge(2, bad2) != 2 || judge(1, bad3) != 2 || judge(2, bad4) != 2) FAIL("meltmatch judge: a bad call is taken");
        int pick[MM_NROWMAX];
        mm_picks(&p1, pick);
        const int r22 = mm_row_of("t22"), r18 = mm_row_of("t18"), r10 = mm_row_of("t10"), r26 = mm_row_of("t26");
        for (int r = 0; r < mm_nr; r++) {
            const int want = r == r22 ? 2 : r == r18 ? 5 : r == r26 ? 0 : r == r10 ? 1 : -1;
            if (pick[r] != want) FAIL("meltmatch judge: row %d (level %d) pick %d, want %d", r, mm_lvl[r], pick[r], want);
        }
        char line[512];
        mm_pick_text(&p1, pick, line, sizeof line);
        epd_melt_cfg cfg;
        char err[160];
        int ne = epd_melt_seq_parse(line, &cfg, err, sizeof err);
        mm_cand c22[MM_CMAX], c18[MM_CMAX], c10[MM_CMAX];
        mm_cands(22, c22, MM_CMAX); mm_cands(18, c18, MM_CMAX); mm_cands(10, c10, MM_CMAX);
        char want[512];
        snprintf(want, sizeof want, "22b:%s,18b:%s,10b:%s", c22[p1.mm_perm[r22][1]].s, c18[p1.mm_perm[r18][4]].s, c10[p1.mm_perm[r10][0]].s);
        if (ne != 3 || (strcmp(line, want) && (printf("%s != %s\n", line, want), 1))) FAIL("meltmatch: the picks' melt_seq line %s (%d entries): %s", line, ne, err);
        else printf("meltmatch judge: ok (picks recorded, the last of a row wins, a bad call refused); key line %s\n", line);
        key();
        unlink(pp); unlink(jp);
        plan_path = PLAN; judge_path = JUDGE;
    }

    /* the label image: the level digits at the left of each row, a number under every candidate, nothing of the 5 x 7 grid's labels */
    {
        static uint8_t g[PW * PH];
        label_image(g, &p1);
        for (int r = 0; r < mm_nr; r++) {
            int vx, vy, ink = 0, cellink = 0;
            mm_view(r, &vx, &vy);
            for (int y = 0; y < 30; y++) for (int x = 30; x < 100; x++) { int px = PW - 1 - (vy + MM_BAR + MM_CELL / 2 - 10 + y), py = x; ink += g[(size_t)py * PW + px] == 0; }
            for (int k = 0; k < p1.mm_n[r]; k++)
                for (int y = 0; y < 21; y++) for (int x = 0; x < 15; x++) { int px = PW - 1 - (vy + MM_BLH + 8 + y), py = vx + k * MM_PITCH + MM_CELL / 2 - 7 + x; cellink += g[(size_t)py * PW + px] == 0; }
            if (ink < 60 || cellink < 30 * p1.mm_n[r]) FAIL("meltmatch row %d: labels missing (%d, %d black pixels)", r, ink, cellink);
            for (int y = 0; y < 21; y++) for (int x = 0; x < 15; x++) { int px = PW - 1 - (vy + MM_BLH + 8 + y), py = vx + p1.mm_n[r] * MM_PITCH + MM_CELL / 2 - 7 + x; if (p1.mm_n[r] < MM_CMAX && g[(size_t)py * PW + px] == 0) { FAIL("meltmatch row %d: a label under an empty position", r); y = 99; break; } }
        }
        /* the digits 0, 8, 9 draw (the first labels had only 1-7 and A-E) */
        int ok = 1;
        for (const char *d = "0189"; *d; d++) { int ink = 0; for (int y = 0; y < 7; y++) for (int x = 0; x < 5; x++) ink += glyph_ink(*d, x, y); ok &= ink > 8; }
        if (!ok) FAIL("meltmatch: a digit has no glyph");
    }

    /* the programs: the timeline, every pixel's phases against an independent decode, one-way arms */
    for (int cfg = 0; cfg < 2; cfg++) {
        plan pp;
        plan_make(&pp, cfg ? su : sut, 5, 0);
        if (mm_compile(&pp)) { FAIL("meltmatch: compile"); return; }
        const int S = mm.c.steps, A = a2_b2w.n, per = A + mm.c.gap;
        if (mm.a0 != 2 * mm.c.pre + S * per + mm.c.rest || mm.per != per) FAIL("meltmatch: timeline");
        if (cfg && mm.len + 3 > 700) FAIL("meltmatch: %d frames, the suite should be short", mm.len + 3);
        epd_wbf w;
        uint8_t *gc;
        epd_wbf_load(&w, wbf, wn);
        const int ng = epd_wbf_frames(&w, EPD_GC16, epd_wbf_temp_index(&w, 24), &gc);
        static uint16_t img[MM_NWMAX];
        long checked = 0;
        for (int r = 0; r < mm_nr; r++) {
            const int lv = mm_lvl[r], rl = mm_rail(lv);
            const int gr = melt_gray(lv);
            /* the dither's white share in the bar and the cells is the level's */
            long wh = 0, tot = 0;
            for (int ly = 0; ly < MM_BLW; ly += 3)
                for (int lx = 0; lx < MM_BLH; lx += 3) {
                    if (mm_region(r, ly, lx) < 0) continue;
                    tot++; wh += mm.rail[r][(size_t)(S - 1) * MM_NW + (size_t)ly * MM_WPL + lx / 8] >> (14 - 2 * (lx % 8)) & 1;
                }
            if (fabs((double)wh / tot - gr / 255.0) > 0.04) FAIL("meltmatch row %d: %.3f white, want %.3f", r, (double)wh / tot, gr / 255.0);
            /* positions past n and the gaps between cells are not drawn */
            for (int ly = 0; ly < MM_BLW; ly += 5)
                for (int lx = 0; lx < MM_BLH; lx += 7) {
                    const int reg = mm_region(r, ly, lx), mem = mm.mem[r][(size_t)ly * MM_WPL + lx / 8] >> (14 - 2 * (lx % 8)) & 3;
                    if ((reg >= 0) != (mem == 3) || (reg < 0 && mem)) { FAIL("meltmatch row %d: membership at %d,%d", r, ly, lx); ly = MM_BLW; break; }
                }
            /* every frame of the run, sampled pixels */
            for (int f = 0; f < mm.len + 2; f++) {
                mm_row_frame(r, f, img);
                for (int ly = 1; ly < MM_BLW; ly += 11)
                    for (int lx = 0; lx < MM_BLH; lx += 5) {
                        const int reg = mm_region(r, ly, lx);
                        const int got = img[(size_t)ly * MM_WPL + lx / 8] >> (14 - 2 * (lx % 8)) & 3;
                        if (reg < 0) { if (got) { FAIL("meltmatch row %d: drives a pixel that is not in use at frame %d", r, f); f = mm.len; break; } continue; }
                        int bits[32], want = 0;
                        for (int st = 0; st < S; st++) {
                            const int rank = epd_dither_rank(lx % MM_CELL + (S - 1 - st) * MELT_DX, ly % MM_PITCH, EPD_DITHER_BLUE) * 255 >> 12;
                            bits[st] = gr > rank;
                        }
                        const int rail = bits[S - 1];
                        if (f < 2 * mm.c.pre) want = f % 2 ? 0 : 2;
                        else if (f < mm.a0 - mm.c.rest) {
                            const int hf = f - 2 * mm.c.pre, st = hf / per, o = hf % per, prev = st ? bits[st - 1] : 1;
                            if (o < A && prev != bits[st]) want = bits[st] ? a2_b2w.ph[o] : a2_w2b.ph[o];
                        } else if (f >= mm.a0) {
                            const int o = f - mm.a0;
                            if (reg == 1 + 0 && 0) want = 0;
                            if (lx >= MM_CELL) {                        /* the bar: the waveform's GC16 rail -> level */
                                want = o < ng ? gc[o * 1024 + (lv << 5 | (rail ? 30 : 0))] & 3 : 0;
                            } else {
                                const char *cs = mm.cand[r][mm.perm[r][reg - 1]].s;
                                const int len = (int)strlen(cs);
                                if (!rl) {                              /* dark: black the sequence, white the A2 to black and the sequence */
                                    const int oo = rail ? o - A : o;
                                    if (rail && o < A) want = a2_w2b.ph[o];
                                    else if (oo >= 0 && oo < len) want = cs[oo] == 'W' ? 2 : cs[oo] == 'B' ? 1 : 0;
                                } else if (rail) want = o < len ? (cs[o] == 'W' ? 2 : cs[o] == 'B' ? 1 : 0) : 0;      /* light: white the sequence */
                                else { uint8_t d[EPD_MELT_SEQMAX]; const int nd = epd_melt_seq_of(NULL, 0, lv, d); want = o < nd ? d[o] : 0; }   /* black: today's count */
                            }
                        }
                        if (got != want) { FAIL("meltmatch row %d pixel (%d,%d) frame %d: phase %d, want %d", r, ly, lx, f, got, want); f = mm.len + 5; break; }
                        checked++;
                    }
            }
        }
        free(gc);
        printf("meltmatch %s: history %d steps of %d frames, pre %d pulses, rest %d, arm at frame %d, run %d frames; %ld sampled pixel programs ok\n",
               cfg ? su : sut, S, per, mm.c.pre, mm.c.rest, mm.a0, mm.len, checked);
    }

    /* the engine's own frames: every candidate cell is the EPD_MELT update with melt_seq set to its sequence, the bar the GC16, frame for frame */
    {
        plan pp;
        plan_make(&pp, sut, 9, 0);
        if (mm_compile(&pp)) { FAIL("meltmatch: compile"); return; }
        static epd_engine E;
        long diff = 0;
        int runs = 0;
        for (int r = 0; r < mm_nr; r++) {
            const int lv = mm_lvl[r], rl = mm_rail(lv), S = mm.c.steps;
            const epd_rect b = mm_panel(r);
            for (int pos = 0; pos <= mm.n[r]; pos++) {
                const int bar = pos == mm.n[r];
                const epd_rect rg = bar ? (epd_rect){ b.x + MM_CELL, b.y, MM_BAR, MM_BLW } : (epd_rect){ b.x, b.y + pos * MM_PITCH, MM_CELL, MM_CELL };
                if (epd_init(&E, wbf, wn, 24)) { FAIL("meltmatch: engine"); return; }
                epd_assume(&E, 30);
                memset(mm_cont, 255, sizeof mm_cont);
                epd_set_content(&E, mm_cont, PW);
                /* the pixels on their rails: the A2 from white to the final dither (only the black pixels drive) */
                for (int ly = rg.y - b.y; ly < rg.y - b.y + rg.h; ly++)
                    for (int lx = rg.x - b.x; lx < rg.x - b.x + rg.w; lx++)
                        mm_cont[(size_t)(b.y + ly) * PW + b.x + lx] = mm.rail[r][(size_t)(S - 1) * MM_NW + (size_t)ly * MM_WPL + lx / 8] >> (14 - 2 * (lx % 8)) & 1 ? 255 : 0;
                int nfr;
                mm_engine_run(&E, rg, EPD_A2, r, 0, &nfr);
                for (int ly = rg.y - b.y; ly < rg.y - b.y + rg.h; ly++)
                    for (int lx = rg.x - b.x; lx < rg.x - b.x + rg.w; lx++) mm_cont[(size_t)(b.y + ly) * PW + b.x + lx] = (uint8_t)melt_gray(lv);
                char sq[EPD_MELT_SEQMAX + 8];
                snprintf(sq, sizeof sq, "%d%c:%s", lv, rl ? 'w' : 'b', bar ? "" : mm.cand[r][mm.perm[r][pos]].s);
                if (epd_melt_seq_set(sq, NULL, 0) < 0) { FAIL("meltmatch: melt_seq %s refused", sq); return; }
                /* (the engine's frames over the A2 are not compared: mm_row_frame(.., a0 + k) is the arm; the engine run starts at its first arm frame) */
                int nf = 0;
                long d = mm_engine_run(&E, rg, bar ? EPD_GC16 : EPD_MELT, r, 1, &nf);
                (void)nf;
                if (d) FAIL("meltmatch row %d %s: %ld words differ from the engine's frames", r, bar ? "bar" : sq, d);
                diff += d; runs++;
                epd_melt_seq_set("", NULL, 0);
                for (int ly = rg.y - b.y; ly < rg.y - b.y + rg.h && !bar; ly += 37) {   /* (and the engine ends on the level) */
                    for (int lx = rg.x - b.x; lx < rg.x - b.x + rg.w; lx += 29)
                        if (epd_px_level(&E, (size_t)(b.y + ly) * PW + b.x + lx) != lv) { FAIL("meltmatch row %d %s: a pixel does not end on level %d", r, sq, lv); ly = 1 << 20; break; }
                }
                epd_free(&E);
            }
        }
        printf("meltmatch vs engine: %d runs (every candidate cell as the engine's EPD_MELT with melt_seq set, every bar as its GC16), %ld words differ, %ld of the engine's words drive\n", runs, diff, mm_driven);
        if (mm_driven < 100000) FAIL("meltmatch vs engine: only %ld driven words compared", mm_driven);
    }
    epd_melt_seq_set("", NULL, 0);
}

static void meltmatch_tests(const uint8_t *wbf, size_t wn)
{
    meltmatch_suite_tests(wbf, wn, "meltmatch");
    meltmatch_suite_tests(wbf, wn, "meltmatch2");
    meltmatch_suite_tests(wbf, wn, "meltmatch3");
    mm_use("meltmatch");
}

int main(int argc, char **argv)
{
    epd_test_pin_old();      /* (the lab models the melt as counts with the old payback; the shipped defaults have their own tests) */
    if (argc < 2) { fprintf(stderr, "usage: %s <waveform.wbf (shake)>\n", argv[0]); return 2; }
    const int C = 24;
    wbf_path = argv[1];
    if (load_a2(argv[1], C)) { printf("FAIL: the waveform's A2 (codes or file)\n"); return 1; }
    printf("A2 at %d C: %d frames (white -> black %d / %d pulses black / white, black -> white %d / %d)\n", C, a2_b2w.n,
           count(&a2_w2b, 1), count(&a2_w2b, 2), count(&a2_b2w, 1), count(&a2_b2w, 2));

    /* 0: the engine's EPD_MELT table (epd-melt.h, the run end) is meltdark's DBK, frame for frame, in the suites' bands */
    {
        FILE *wf = fopen(argv[1], "rb");
        static uint8_t wd[4 << 20];
        size_t wn = wf ? fread(wd, 1, sizeof wd, wf) : 0;
        if (wf) fclose(wf);
        epd_wbf w;
        uint8_t *gc, *a2f, *tab;
        int ng, na, nm, bad = 0;
        if (epd_wbf_load(&w, wd, wn) || (ng = epd_wbf_frames(&w, EPD_GC16, epd_wbf_temp_index(&w, C), &gc)) <= 0 ||
            (na = epd_wbf_frames(&w, EPD_A2, epd_wbf_temp_index(&w, C), &a2f)) <= 0 || !(tab = epd_melt_table(gc, ng, a2f, na, &nm)))
            FAIL("epd_melt_table: no tables");
        else {
            for (int rail = 0; rail < 2; rail++)
                for (int b = 0; b < MB; b++) {
                    const seq *q = &m_dk[DK_BK - 1][rail][b];
                    for (int k = 0; k < nm; k++)
                        if ((tab[k * 1024 + (melt_lvl[b] << 5 | (rail ? 30 : 0))] & 3) != (k < q->n ? q->ph[k] : 0)) { bad++; break; }
                }
            if (bad) FAIL("the engine's DBK table differs from meltdark's DBK in %d of 8 (rail, band) cells", bad);
            else printf("epd_melt_table: the engine's run-end table == meltdark's DBK in all 8 (rail, band) cells (%d frames)\n", nm);
            free(gc); free(a2f); free(tab);
        }
    }

    /* 1: the layout: in the panel, word-aligned, apart; labels clear of every cell */
    static uint8_t g[PW * PH];
    label_image(g, NULL);
    for (int i = 0; i < NCELL; i++) {
        epd_rect r = cell_panel(i);
        if (r.x < 0 || r.y < 0 || r.x + r.w > PW || r.y + r.h > PH || r.x % 8 || r.w % 8) FAIL("cell %d: %d,%d %dx%d", i, r.x, r.y, r.w, r.h);
        for (int j = 0; j < i; j++) {
            epd_rect q = cell_panel(j);
            if (r.x < q.x + q.w + 40 && q.x < r.x + r.w + 40 && r.y < q.y + q.h + 40 && q.y < r.y + r.h + 40) FAIL("cells %d and %d closer than 40 px", i, j);
        }
        long ink = 0;
        for (int y = r.y - 20; y < r.y + r.h + 20; y++)
            for (int x = r.x - 20; x < r.x + r.w + 20; x++)
                if (x >= 0 && y >= 0 && x < PW && y < PH && g[(size_t)y * PW + x] != 255) ink++;
        if (ink) FAIL("cell %d: %ld label pixels within 20 px", i, ink);
    }
    long black = 0;
    for (size_t i = 0; i < sizeof g; i++) black += !g[i];
    if (black < NCELL * 2 * 10 * 9) FAIL("the labels: %ld black pixels", black);
    printf("layout: %d cells of %d px, labels %ld px, none within 20 px of a cell\n", NCELL, CELL, black);

    /* 2: raw frames == the engine's own frames: an A2 white -> black over one
     * cell (the engine) vs that cell's program = the A2's phases (the epdlab) */
    size_t n;
    FILE *f = fopen(argv[1], "rb");
    static uint8_t wbf[4 << 20];
    n = fread(wbf, 1, sizeof wbf, f);
    fclose(f);
    static epd_engine E;
    if (epd_init(&E, wbf, n, C)) { printf("FAIL: engine\n"); return 1; }
    epd_assume(&E, 30);
    static uint8_t blk[PW * PH];
    epd_set_content(&E, blk, PW);
    int ci = 17;                                /* a middle cell */
    epd_rect r = cell_panel(ci);
    epd_submit(&E, r, EPD_A2, 0);              /* (all black) */
    memset(&epdlab, 0, sizeof epdlab);
    epdlab.s[ci] = (seq){ 0 };                  /* (a copy: the later lab_compile calls reuse epdlab.s's buffers) */
    cat(&epdlab.s[ci], &a2_w2b);
    epdlab.r[ci] = r;
    epdlab.total = a2_w2b.n + 3;
    epdlab.lo = EPD_LINES; epdlab.hi = 0;
    epdlab.lo = EPD_DATA0 / EPD_LINE + PH - r.y - r.h; epdlab.hi = EPD_DATA0 / EPD_LINE + PH - r.y;
    memcpy(wa, E.tpl, sizeof wa);
    memcpy(wb, E.tpl, sizeof wb);
    int dirty[2] = { 0, 0 }, ed[2] = { 0, 0 }, frames = 0, driven = 0, more = 1;
    long diff = 0;
    while (epd_schedule(&E) || !epd_idle(&E) || more) {
        int busy = E.nrun > 0;
        if (busy) { epd_render(&E, wb, ed); epd_advance(&E, NULL, NULL); }
        else for (int l = ed[0]; l < ed[1]; l++) for (int k = 0; k < EPD_LINE; k++) wb[(size_t)l * EPD_LINE + k] &= ~0xFFFFu;
        epd_render_begin(&E, wa, dirty);        /* (as the stream: the last raw frame's lines cleared) */
        dirty[0] = epdlab.lo; dirty[1] = epdlab.hi;   /* (epd_render_begin found no runs once E finished) */
        more = more && raw_frame(NULL, wa, dirty);
        for (size_t k = 0; k < EPD_WORDS; k++) {
            if ((wa[k] ^ wb[k]) & 0xFFFFu) diff++;
            if (wa[k] & 0xFFFFu) driven++;
        }
        if (wa[0] != wb[0] || (wa[EPD_WORDS - 1] >> 16) != (wb[EPD_WORDS - 1] >> 16)) diff++;   /* (control bits kept) */
        if (++frames > 400) break;
    }
    if (diff) FAIL("raw vs engine: %ld words differ over %d frames", diff, frames);
    if (!driven) FAIL("raw: nothing driven");
    printf("raw vs engine (A2 white -> black over cell %d): %d frames, %d driven words, %ld differ\n", ci, frames, driven, diff);

    /* 3: the programs */
    seq s = { 0 };
    struct { const char *c; int len, w, b; } pc[] = {
        { "C", 0, 0, 0 }, { "W1", 1, 1, 0 }, { "W32", 32, 32, 0 }, { "I8", 64, 8, 0 }, { "N8", 64, 8, 8 }, { "N32", 256, 32, 32 },
    };
    for (unsigned k = 0; k < sizeof pc / sizeof *pc; k++) {
        if (compile(pc[k].c, &s) || s.n != pc[k].len || count(&s, 2) != pc[k].w || count(&s, 1) != pc[k].b)
            FAIL("program %s: %d frames, %d white, %d black", pc[k].c, s.n, count(&s, 2), count(&s, 1));
    }
    seq a = { 0 };
    compile("A", &a);
    if (a.n != a2_w2b.n + 85 + a2_b2w.n) FAIL("program A: %d frames", a.n);
    struct { const char *c; int extra, w, b; } pa[] = {
        { "AW2", 2, 2, 0 }, { "AW8", 8, 8, 0 }, { "AG4", 28, 4, 0 }, { "AI4", 32, 4, 0 }, { "AN4", 32, 4, 4 },
    };
    for (unsigned k = 0; k < sizeof pa / sizeof *pa; k++) {
        if (compile(pa[k].c, &s) || s.n != a.n + pa[k].extra || memcmp(s.ph, a.ph, (size_t)a.n) ||
            count(&s, 2) - count(&a, 2) != pa[k].w || count(&s, 1) - count(&a, 1) != pa[k].b)
            FAIL("program %s: %d frames (the arrival's %d + %d)", pa[k].c, s.n, a.n, pa[k].extra);
    }
    if (!compile("X3", &s) || !compile("AZ", &s)) FAIL("unknown conditions accepted");
    /* grey: B stops partway (n black frames only), K from black, H after an arrival */
    struct { const char *c; int len, w, b; } pg[] = {
        { "B1", 1, 0, 1 }, { "B8", 8, 0, 8 },
        { "BL", a2_w2b.n, count(&a2_w2b, 2), count(&a2_w2b, 1) },
        { "K2", a2_w2b.n + 85 + 2, count(&a2_w2b, 2) + 2, count(&a2_w2b, 1) },
        { "H4", a.n + 24 + 4, count(&a, 2), count(&a, 1) + 4 },
    };
    for (unsigned k = 0; k < sizeof pg / sizeof *pg; k++)
        if (compile(pg[k].c, &s) || s.n != pg[k].len || count(&s, 2) != pg[k].w || count(&s, 1) != pg[k].b)
            FAIL("program %s: %d frames, %d white, %d black (want %d, %d, %d)", pg[k].c, s.n, count(&s, 2), count(&s, 1),
                 pg[k].len, pg[k].w, pg[k].b);
    /* the photo marks: the corner squares black, the strip's 16 levels, all clear of the cells (above) */
    for (int k = 0; k < 4; k++) {
        int vx = fid_xy[k][0] + FID / 2, vy = fid_xy[k][1] + FID / 2;
        if (g[(size_t)vx * PW + (PW - 1 - vy)]) FAIL("corner square %d not black", k);
    }
    for (int k = 0; k < 16; k++) {
        int vx = STRIP_X + k * STRIP_W + STRIP_W / 2, vy = STRIP_Y + STRIP_H / 2;
        if (g[(size_t)vx * PW + (PW - 1 - vy)] != 255 - 17 * k) FAIL("strip swatch %d", k);
    }
    /* grey2: the moves and their gaps */
    {
        seq b = { 0 }, z = { 0 };
        struct { const char *c; int len, w, b; } p2[] = {
            { "B4L2", 4 + GAP2 + 2, 2, 4 }, { "B4D2", 4 + GAP2 + 2, 0, 6 }, { "B2D2", 2 + GAP2 + 2, 0, 4 },
            { "Z4", 4 + 4 * (2 * GAP2 + 4), 8, 12 }, { "P2", 3, 0, 2 }, { "P4", 7, 0, 4 },
            { "NP4", 8, 4, 4 }, { "NP8", 16, 8, 8 },
            { "CY20", 20 * (8 + 2 * GAP2), 80, 80 }, { "CYB20", 20 * (8 + 2 * GAP2) + 4, 80, 84 },
            /* topup */
            { "R4", 8 + 2 * GAP2, 4, 4 }, { "R4T2", 10 + 2 * GAP2, 6, 4 }, { "R4T2B4", 14 + 2 * GAP2, 6, 8 },
            { "Y20T2B4", 20 * (10 + 2 * GAP2) + 4, 120, 84 }, { "Y20", 20 * (8 + 2 * GAP2), 80, 80 },
        };
        for (unsigned k = 0; k < sizeof p2 / sizeof *p2; k++)
            if (compile(p2[k].c, &s) || s.n != p2[k].len || count(&s, 2) != p2[k].w || count(&s, 1) != p2[k].b)
                FAIL("program %s: %d frames, %d white, %d black (want %d, %d, %d)", p2[k].c, s.n, count(&s, 2), count(&s, 1),
                     p2[k].len, p2[k].w, p2[k].b);
        compile("H2", &b); compile("HT24", &z);
        if (b.n != z.n || memcmp(b.ph, z.ph, (size_t)b.n)) FAIL("HT24 != H2");
        compile("HT850", &z);
        if (z.n != a.n + 850 + 2 || z.ph[z.n - 1] != 1 || z.ph[z.n - 3] != 0) FAIL("HT850: %d frames", z.n);
        compile("Y20B4", &b); compile("CYB20", &z);
        if (b.n != z.n || memcmp(b.ph, z.ph, (size_t)b.n)) FAIL("Y20B4 != CYB20");
        if (!compile("R", &z) || !compile("R4X", &z) || !compile("R0B4", &z)) FAIL("topup: a bad name compiles");
        compile("R4T2B4", &z);
        if (z.ph[0] != 1 || z.ph[4] != 0 || z.ph[4 + GAP2] != 2 || z.ph[4 + GAP2 + 5] != 2 || z.ph[4 + GAP2 + 6] != 0 || z.ph[z.n - 1] != 1)
            FAIL("R4T2B4: not 4 black, gap, 6 white, gap, 4 black");
        compile("P4", &z);
        if (z.ph[0] != 1 || z.ph[1] != 0 || z.ph[2] != 1 || z.ph[6] != 1) FAIL("P4: not black, idle, black, ...");
        /* heal: Y20 then the swing / at once / deferred pulses, then the cut */
        compile("Y20", &b);
        int y = b.n;
        compile("Y20SB4", &z);
        if (!gc16_w2w.n || z.n != y + gc16_w2w.n + GAP2 + 4 || memcmp(z.ph + y, gc16_w2w.ph, (size_t)gc16_w2w.n) || z.ph[z.n - 1] != 1)
            FAIL("Y20SB4: %d frames (swing %d)", z.n, gc16_w2w.n);
        if (count(&gc16_w2w, 1) < 4 || count(&gc16_w2w, 2) < 4) FAIL("the GC16 white -> white swing: %d black, %d white", count(&gc16_w2w, 1), count(&gc16_w2w, 2));
        compile("Y20W4B4", &z);
        if (z.n != y + 4 + GAP2 + 4 || z.ph[y] != 2 || z.ph[y + 3] != 2 || z.ph[y + 4] != 0) FAIL("Y20W4B4: %d frames", z.n);
        compile("Y20I4B4", &z);
        if (z.n != y + 170 + 4 * 8 + GAP2 - 7 + 4 || z.ph[y + 169] != 0 || z.ph[y + 170] != 2 || z.ph[y + 171] != 0 || z.ph[y + 178] != 2 ||
            count(&z, 2) != 84 || count(&z, 1) != 84)
            FAIL("Y20I4B4: %d frames, %d white", z.n, count(&z, 2));
        if (!compile("Y20I0B4", &z) || !compile("Y20SX", &z)) FAIL("heal: a bad name compiles");
        fprintf(stderr, "heal: the GC16 white -> white swing: %d frames, %d black, %d white\n", gc16_w2w.n, count(&gc16_w2w, 1), count(&gc16_w2w, 2));
    }
    /* AW: the extra white frames right after the arrival's last (contiguous) */
    compile("AW4", &s);
    for (int i = a.n; i < s.n; i++) if (s.ph[i] != 2) FAIL("AW4: frame %d not white", i);
    printf("programs: ok (an arrival %d frames)\n", a.n);

    dc_tests();
    dcleak_tests(wbf, n);
    melt_tests(wbf, n);
    meltmatch_tests(wbf, n);

    /* 4: the plans: every suite fills all cells, by its counts, shuffled by the seed */
    const char *su[] = { "static", "arrival", "grey", "grey2", "topup", "heal", "dc", "dctest", "melt", "melttest", "melthist", "melthisttest", "meltshake", "meltshaketest", "meltstrength", "meltstrengthtest", "meltdark", "meltdarktest", "meltdark2", "meltdark2test", "meltrail", "meltrailtest", "dcleak", "dcleaktest", "dcdrainoff", "dcdrainburst", "dcdrainscan", "dcdrainofftest", "dcdrainbursttest", "dcdrainscantest" };
    for (int k = 0; k < 30; k++) {
        plan p1, p2, p3;
        plan_make(&p1, su[k], 7, 0); plan_make(&p2, su[k], 7, 0); plan_make(&p3, su[k], 8, 0);
        if (memcmp(&p1, &p2, sizeof p1)) FAIL("%s: a seed is not deterministic", su[k]);
        if (!memcmp(p1.cond, p3.cond, sizeof p1.cond)) FAIL("%s: two seeds, one layout", su[k]);
        const cond *cs = suite_of(su[k]);
        for (const cond *c = cs; c->name; c++) {
            int m = 0;
            for (int i = 0; i < NCELL; i++) m += !strcmp(p1.cond[i], c->name);
            if (m != c->n) FAIL("%s: %s in %d cells, want %d", su[k], c->name, m, c->n);
            if (is_dc(su[k])) dc_set_t(p1.cond);
            if (compile_suite(su[k], c->name, &s)) FAIL("%s: %s does not compile", su[k], c->name);
        }
    }
    for (int i = 0; i < NCELL; i++) { char l[3]; label(i, l); if (label_index(l) != i) FAIL("label %s", l); }
    {   /* the plans: only "-" fills a suite of fewer cells; a key line each */
        plan q;
        plan_make(&q, "dc", 3, 0);
        int blank = 0;
        for (int i = 0; i < NCELL; i++) blank += !strcmp(q.cond[i], "-");
        if (blank != NCELL - 22) FAIL("dc: %d empty cells, want %d", blank, NCELL - 22);
    }
    if (label_index("F1") >= 0 || label_index("A8") >= 0 || label_index("a1") != 0) FAIL("label_index bounds");
    printf("plans: ok\n");
    judge_tests();
    dcleak_judge_tests();
    pipeline("dctest");
    pipeline("dcleaktest");
    pipeline("dcdrainofftest");
    pipeline("dcdrainbursttest");
    pipeline("dcdrainscantest");
    pipeline("melttest");
    pipeline("melthisttest");
    pipeline("meltshaketest");
    pipeline("meltstrengthtest");
    pipeline("meltdarktest");
    pipeline("meltdark2test");
    pipeline("meltrailtest");
    pipeline_mm("meltmatchtest");
    pipeline_mm("meltmatch2test");
    pipeline_mm("meltmatch3test");
    printf(bad ? "epdlab: FAILED\n" : "epdlab: ok\n");
    return bad != 0;
}
