/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-melt — the "own curves" of a one-way partial drive and DBK, the way a motion run ends:
 * the dithered picture of an A2 run melts into its greys with no flash. Shared by the
 * engine (EPD_MELT, epd-engine.c) and glassine-epdlab (the suites that chose it).
 *
 * The own curves (photo-measured at 24 C, GC16 levels, 30 = white; points n frames -> level):
 * n black frames from the calibrated white, n white frames from black. Linear between the
 * points, the last two (8 frames) extended by a guess. They are approximate on purpose. */
#ifndef EPD_MELT_H
#define EPD_MELT_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static const double epd_cur_from_white[][2] = { { 0, 30 }, { 1, 30 }, { 2, 26 }, { 4, 17 }, { 6, 10 }, { 8, 7 } };
static const double epd_cur_from_black[][2] = { { 0, 0 }, { 1, 12 }, { 2, 17 }, { 4, 25 }, { 6, 28 }, { 8, 29 } };
#define EPD_NCUR 6
#define EPD_MELT_NMAX 8
/* DBK: a grey level up to this one is "dark" (see docs/epdlab.md, "DBK as the run end") */
#define EPD_MELT_DARK_MAX 22

/* the level after n frames (a fraction too: linear between the points) */
static inline double epd_own_levelf(int rail, double n)
{
    const double (*c)[2] = rail ? epd_cur_from_white : epd_cur_from_black;
    if (n <= 0) return c[0][1];
    if (n >= c[EPD_NCUR - 1][0]) return c[EPD_NCUR - 1][1];
    for (int i = 1; i < EPD_NCUR; i++)
        if (n <= c[i][0]) return c[i - 1][1] + (c[i][1] - c[i - 1][1]) * (n - c[i - 1][0]) / (c[i][0] - c[i - 1][0]);
    return c[EPD_NCUR - 1][1];
}
static inline double epd_own_level(int rail, int n) { return epd_own_levelf(rail, (double)n); }

static inline double epd_melt_abs(double v) { return v < 0 ? -v : v; }

/* the frame count that lands nearest the level (ties: fewer frames) */
static inline int epd_own_n(int rail, int level)
{
    int best = 0;
    for (int n = 1; n <= EPD_MELT_NMAX; n++)
        if (epd_melt_abs(epd_own_level(rail, n) - level) < epd_melt_abs(epd_own_level(rail, best) - level) - 1e-9) best = n;
    return best;
}

/* The melt's frame sequences. By default a grey target's melt is the own curve's count of one-way frames (from
 * black n white frames, from white n black frames). melt_seq overrides it with an explicit short sequence of
 * phases per target level and rail: W (a white frame), B (a black frame), 0 (an idle frame), at most
 * EPD_MELT_SEQMAX frames. GC16 reaches its greys with mixed push / pull / pause sequences, not counts; a
 * sequence lands between the counts. The rail is the pixel's own rail when the run end starts ("b" black, "w"
 * white, index 0 / 1 here); a dark target (<= EPD_MELT_DARK_MAX) from white first goes to black with the panel's
 * A2 and then takes the "b" sequence, so a dark level has only "b"; a light level has both.
 * Text: "22b:WWBW,18b:W0WW,26w:BB" (see epd_melt_seq_parse); an entry with an empty sequence ("22b:") is the
 * shipped default again (EPD_MELT_SEQ_DEFAULT), the empty text clears every override. The engine starts from that
 * table; cfg NULL here is the pure counts (epdlab's "today's count", the tests' baseline). */
/* The shipped melt_seq: the user's blind eye-match picks against a GC16 reference bar (epdlab meltmatch, rounds 1..3,
 * epd#73..#75; round 3 reached the eye's noise floor). The engine's table when nothing is set; "melt_seq=counts" is the
 * pure own-curve counts. */
#define EPD_MELT_SEQ_DEFAULT "26w:BBWBWW,24w:BBWBW,22b:W0WWWW,20b:WWWW,18b:WWWW,16b:W0WW,14b:WW0W,12b:WW,10b:W0W"
#define EPD_MELT_SEQMAX 12
typedef struct {
    uint8_t set[2][16];                         /* [rail][level / 2]: 1 = overridden */
    uint8_t n[2][16];                           /* its frames */
    uint8_t ph[2][16][EPD_MELT_SEQMAX];         /* its phases: 0 idle, 1 black, 2 white (the waveform's codes) */
} epd_melt_cfg;

/* level lv (even 2..28), rail (0 black, 1 white): the sequence the table uses, into ph (EPD_MELT_SEQMAX frames
 * at most); returns its frames. cfg NULL: the defaults. A dark level has no white-rail sequence (0 frames) */
static inline int epd_melt_seq_of(const epd_melt_cfg *cfg, int rail, int lv, uint8_t *ph)
{
    const int x = lv >> 1;
    if (cfg && x > 0 && x < 16 && cfg->set[rail][x]) {
        memcpy(ph, cfg->ph[rail][x], cfg->n[rail][x]);
        return cfg->n[rail][x];
    }
    if (rail && lv <= EPD_MELT_DARK_MAX) return 0;
    const int n = epd_own_n(rail, lv);
    memset(ph, rail ? 1 : 2, (size_t)n);
    return n;
}

/* The text of melt_seq: entries "LEVEL" + "b" or "w" + ":" + the phases, separated by commas, up to the first
 * whitespace. LEVEL: even 2..28; the phases W, B, 0 (also w, b), 1..EPD_MELT_SEQMAX of them, or none (that entry is
 * the default). "w" only for a light level (24 and up). All or nothing: a bad text leaves *cfg alone, err (if
 * given) says where. Returns the entries that override (0 for the empty text), or -1 */
static inline int epd_melt_seq_parse(const char *text, epd_melt_cfg *cfg, char *err, size_t en)
{
    epd_melt_cfg c;
    memset(&c, 0, sizeof c);
    const char *p = text ? text : "";
    int n = 0;
#define EPD_MS_BAD(...) do { if (err && en) snprintf(err, en, __VA_ARGS__); return -1; } while (0)
    while (*p && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r') {
        char *e;
        long lv = strtol(p, &e, 10);
        if (e == p) EPD_MS_BAD("at \"%.12s\": a level (even, 2..28) first", p);
        if (lv < 2 || lv > 28 || (lv & 1)) EPD_MS_BAD("level %ld: even, 2..28", lv);
        const int rail = *e == 'w' ? 1 : *e == 'b' ? 0 : -1;
        if (rail < 0) EPD_MS_BAD("level %ld: b (from black) or w (from white) after it", lv);
        if (rail && lv <= EPD_MELT_DARK_MAX) EPD_MS_BAD("level %ld is dark (<= %d): it takes b only (from white it goes to black first)", lv, EPD_MELT_DARK_MAX);
        if (e[1] != ':') EPD_MS_BAD("level %ld%c: a colon and the frames (W, B, 0)", lv, *e);
        p = e + 2;
        int k = 0;
        uint8_t ph[EPD_MELT_SEQMAX];
        for (; *p && *p != ',' && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r'; p++, k++) {
            if (k >= EPD_MELT_SEQMAX) EPD_MS_BAD("level %ld%c: at most %d frames", lv, rail ? 'w' : 'b', EPD_MELT_SEQMAX);
            if (*p == 'W' || *p == 'w') ph[k] = 2;
            else if (*p == 'B' || *p == 'b') ph[k] = 1;
            else if (*p == '0') ph[k] = 0;
            else EPD_MS_BAD("level %ld%c: '%c' is no frame (W, B, 0)", lv, rail ? 'w' : 'b', *p);
        }
        const int x = (int)lv >> 1;
        if (k) { c.set[rail][x] = 1; c.n[rail][x] = (uint8_t)k; memcpy(c.ph[rail][x], ph, (size_t)k); }
        else c.set[rail][x] = 0;
        if (*p == ',') { p++; if (!*p || *p == ' ') EPD_MS_BAD("a comma at the end"); }
    }
#undef EPD_MS_BAD
    for (int r = 0; r < 2; r++) for (int x = 0; x < 16; x++) n += c.set[r][x];
    if (cfg) *cfg = c;
    return n;
}

/* the text of a cfg (for the key and the logs): the same syntax, "" for none; returns the length */
static inline int epd_melt_seq_text(const epd_melt_cfg *cfg, char *out, size_t on)
{
    size_t o = 0;
    if (on) out[0] = 0;
    for (int x = 1; x < 15; x++)
        for (int rail = 0; rail < 2; rail++) {
            if (!cfg->set[rail][x]) continue;
            o += (size_t)snprintf(out + o, on > o ? on - o : 0, "%s%d%c:", o ? "," : "", x * 2, rail ? 'w' : 'b');
            for (int i = 0; i < cfg->n[rail][x]; i++)
                if (o + 1 < on) { out[o++] = cfg->ph[rail][x][i] == 2 ? 'W' : cfg->ph[rail][x][i] == 1 ? 'B' : '0'; out[o] = 0; }
        }
    return (int)o;
}

/* The DBK table: the frames of a GC16 table (gc, ng frames of 1024 phases, [frame][new * 32 + old])
 * with the cells of a grey target (an even level 2..28) from a rail (old 0 or 30) replaced by the
 * melt: from black n white frames (n = the own-curve count of the target), from white n black frames;
 * a dark target (<= EPD_MELT_DARK_MAX) from white first goes to black with the panel's own A2 (a2,
 * na frames, its uncut white -> black transition) and then the black rail's count of white frames.
 * Every other cell is the GC16's (black/white targets, a grey from a grey, the same level). The
 * phases are the waveform's own codes (1 black, 2 white).
 *
 * rn > 0 (melt_rail, 1..EPD_MELT_NMAX) also replaces the black/white target cells whose old level is
 * a rail: from the same rail (old = new, the diagonal: only when the table has it, diag, i.e. a table
 * of a full or flash update; a partial one never drives an unchanged pixel) rn frames toward that rail
 * (white: rn white frames, black: rn black frames), the pixel does not leave it; from the opposite rail
 * the panel's own uncut A2 transition (a2 frames), a full swing without the GC16's flash. Cells from a
 * grey level keep the GC16's.
 *
 * cfg (epd_melt_table_c; NULL = the counts above, bit for bit) replaces the count of a level and rail by an explicit
 * sequence (epd_melt_cfg). A dark target from white is the A2 and then the black rail's sequence.
 *
 * Returns the frames (malloc'd, at least ng) in *nout, NULL if out of memory. */
static inline uint8_t *epd_melt_table_c(const uint8_t *gc, int ng, const uint8_t *a2, int na, int rn, int diag, const epd_melt_cfg *cfg, int *nout)
{
    int nf = ng;
    uint8_t sb[EPD_MELT_SEQMAX], sw[EPD_MELT_SEQMAX];
    if (rn < 0) rn = 0;
    if (rn > EPD_MELT_NMAX) rn = EPD_MELT_NMAX;
    for (int lv = 2; lv <= 28; lv += 2) {
        const int b = epd_melt_seq_of(cfg, 0, lv, sb), w = (lv <= EPD_MELT_DARK_MAX ? na + b : epd_melt_seq_of(cfg, 1, lv, sw));
        if (w > nf) nf = w;
        if (b > nf) nf = b;
    }
    if (rn && na > nf) nf = na;
    uint8_t *t = calloc((size_t)nf, 1024);
    if (!t) return NULL;
    memcpy(t, gc, (size_t)ng * 1024);
    for (int lv = 2; lv <= 28; lv += 2)
        for (int rail = 0; rail < 2; rail++) {
            const int old = rail ? 30 : 0, idx = lv << 5 | old;
            for (int k = 0; k < nf; k++) t[(size_t)k * 1024 + idx] = 0;
            int k = 0;
            if (!rail) {
                const int n = epd_melt_seq_of(cfg, 0, lv, sb);
                for (int i = 0; i < n; i++) t[(size_t)k++ * 1024 + idx] = sb[i];
                continue;
            }
            if (lv <= EPD_MELT_DARK_MAX) {
                const int n = epd_melt_seq_of(cfg, 0, lv, sb);
                for (int i = 0; i < na; i++) t[(size_t)k++ * 1024 + idx] = a2[(size_t)i * 1024 + (0 << 5 | 30)] & 3;
                for (int i = 0; i < n; i++) t[(size_t)k++ * 1024 + idx] = sb[i];
            } else {
                const int n = epd_melt_seq_of(cfg, 1, lv, sw);
                for (int i = 0; i < n; i++) t[(size_t)k++ * 1024 + idx] = sw[i];
            }
        }
    if (rn)
        for (int nw = 0; nw <= 30; nw += 30)
            for (int old = 0; old <= 30; old += 30) {
                const int idx = nw << 5 | old;
                if (nw == old && !diag) continue;
                for (int k = 0; k < nf; k++) t[(size_t)k * 1024 + idx] = 0;
                if (nw == old) { for (int k = 0; k < rn; k++) t[(size_t)k * 1024 + idx] = nw ? 2 : 1; continue; }
                for (int k = 0; k < na; k++) t[(size_t)k * 1024 + idx] = a2[(size_t)k * 1024 + idx] & 3;
            }
    *nout = nf;
    return t;
}

/* The direct melt (a calm paint): epd_melt_table_c, but a dark target from white darkens straight from there by the own
 * curve's black frames, no A2 to black first. A target the curve does not reach that way (the darkest levels) keeps the
 * A2: it goes to black and stays there. The price, why a motion run does not end like this: the dots of a dark grey
 * land a little apart from black and from white (docs/epdlab.md, DBK beat T3x1) */
static inline int epd_melt_direct_n(int lv)     /* black frames from white for a dark level, 0: by the A2 */
{
    return lv <= EPD_MELT_DARK_MAX && lv >= epd_own_level(1, EPD_MELT_NMAX) ? epd_own_n(1, lv) : 0;
}
static inline uint8_t *epd_melt_table_d(const uint8_t *gc, int ng, const uint8_t *a2, int na, int rn, int diag, const epd_melt_cfg *cfg, int *nout)
{
    uint8_t *t = epd_melt_table_c(gc, ng, a2, na, rn, diag, cfg, nout);
    for (int lv = 2; t && lv <= EPD_MELT_DARK_MAX; lv += 2) {
        const int n = epd_melt_direct_n(lv);
        for (int k = 0; n && k < *nout; k++) t[(size_t)k * 1024 + (lv << 5 | 30)] = k < n;
    }
    return t;
}

/* The direct black/white step: the A2's table (a2, na frames) with the cells of a black or white target from a grey
 * filled in: frames toward that rail only, as many of the A2's drive frames as the own curve says are left (a grey on
 * the way from black to white has had the rest). Returns the frames (malloc'd, na of them), NULL if out of memory */
static inline uint8_t *epd_direct_table(const uint8_t *a2, int na)
{
    uint8_t *t = malloc((size_t)na * 1024);
    if (!t) return NULL;
    memcpy(t, a2, (size_t)na * 1024);
    for (int up = 0; up < 2; up++) {
        const int nw = up ? 30 : 0;
        int full = 0;
        for (int k = 0; k < na; k++) full += (a2[(size_t)k * 1024 + (nw << 5 | (30 - nw))] & 3) == (up ? 2 : 1);
        for (int old = 1; old < 30; old++) {
            int n = full - epd_own_n(up ? 0 : 1, old);
            if (n < 2) n = 2;                   /* (the curve is approximate next to the rail: never less) */
            if (n > full) n = full;
            for (int k = 0; k < na; k++) t[(size_t)k * 1024 + (nw << 5 | old)] = k < n ? (up ? 2 : 1) : 0;
        }
    }
    return t;
}

static inline uint8_t *epd_melt_table_r(const uint8_t *gc, int ng, const uint8_t *a2, int na, int rn, int diag, int *nout)
{
    return epd_melt_table_c(gc, ng, a2, na, rn, diag, NULL, nout);
}

static inline uint8_t *epd_melt_table(const uint8_t *gc, int ng, const uint8_t *a2, int na, int *nout)
{
    return epd_melt_table_r(gc, ng, a2, na, 0, 1, nout);
}

/* Is the cell (new, old) one the melt table replaced (rn as in epd_melt_table_r, diag: the table has the
 * diagonal)? */
static inline int epd_melt_cell(int nw, int old, int rn, int diag)
{
    if ((old == 0 || old == 30) && nw >= 2 && nw <= 28 && !(nw & 1)) return 1;
    return rn > 0 && (nw == 0 || nw == 30) && (old == 0 || old == 30) && (nw != old || diag);
}

/* The DC payback of the melt table's own cells (a pixel pays its white-ward surplus with extra black
 * frames where it already sits at black: dc_pay_melt, epd-engine.c pay_tab). Returns 1 if the cell can
 * pay, *ins = the frame the extra black frames go before:
 *   a grey from black      before the first white frame (frame 0): the pixel is on the black rail;
 *   a dark grey from white after the A2's na frames, the pixel is at black there, before the white melt;
 *   a light grey from white never: it is white, black frames would darken it (it only drives black);
 *   black from black (rn)  before the rn black frames: more black on black;
 *   white from white, the cells from the opposite rail (rn): never (white drive on white cannot pay;
 *                          the A2 swing is the panel's own and a pixel on black pays at the next GC16).
 * Not a melt cell: the caller's GC16 rule. */
static inline int epd_melt_pay_cell(int nw, int old, int na, int rn, int diag, int *ins)
{
    *ins = 0;
    if ((old == 0 || old == 30) && nw >= 2 && nw <= 28 && !(nw & 1)) {
        if (old == 0) return 1;
        if (nw <= EPD_MELT_DARK_MAX) { *ins = na; return 1; }
        return 0;
    }
    return rn > 0 && nw == 0 && old == 0 && diag;
}

/* The black-ward debt's payback (dc_pay_white): extra WHITE frames where the pixel sits at white. Every melt cell that
 * starts from white can pay it, before frame 0: the light and dark greys from white (white frames, then the black melt
 * or the A2 to black), white on white (rn), the A2 swing from white to black (rn). Returns 1 if the cell can */
static inline int epd_melt_payw_cell(int nw, int old, int rn, int diag)
{
    return old == 30 && epd_melt_cell(nw, old, rn, diag);
}

/* The payback class a surplus pays with the cap dc_pay_melt (the engine's ladder, epd-engine.c pay_pass): the
 * largest of 1, 2, 4, ... and the cap itself that is within min(surplus, cap); 0 for no surplus */
static inline int epd_melt_pay_class(int surplus, int cap)
{
    if (surplus <= 0 || cap <= 0) return 0;
    int w = surplus < cap ? surplus : cap, k = 0;
    for (int c = 1; c < cap; c *= 2) if (c <= w) k = c;
    return cap <= w ? cap : k;
}

#endif
