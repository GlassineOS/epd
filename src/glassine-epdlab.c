/* glassine-epdlab: blind synthetic panel tests in isolation (mainline, userspace engine).
 *
 * The questions it was built for: does drive past a saturated white rail ("a whiter
 * white") grey the pixel, and is it the extra drive itself or how it comes (contiguous
 * like a payback or a matched cut, a later short run like the heal, isolated single
 * pulses like the rail hammer)? And, the dc suite: does a lasting net drive imbalance
 * leave visible retention after a full GC16, and does payback remove it?
 *
 * Isolation: glassine-epdd-desktop hands its process over (ctl "epdlab=start": an exec,
 * same PID, the session keeps running) and nothing of it runs during a test: no
 * compositor input, no policy, no stagger, no payback, no heal, no model, no GPU. The
 * epdlab opens the panel itself, INIT-flashes it white, shows a label image with a full
 * GC16 (every cell gets the waveform's white -> white drive: a calibrated start), waits,
 * then plays per-cell drive programs as raw frames (epd_stream_raw: 2-bit phases
 * straight onto the wire, frame-exact), and execs the daemon back in a dry run (rails
 * off: the panel keeps showing the test while the desktop runs on) until "end".
 *
 * Blind: the cells' conditions are shuffled (seed) into a plan only the key shows;
 * judge first, then decode:
 *
 *   glassine-epdlab start SUITE [SEED] [dry]   run a suite (dry: rails off, a pipeline check)
 *   glassine-epdlab status                     the epdlab's log (frames, late frames, timings)
 *   glassine-epdlab judge [t0|t10] LABEL...    the labels that look different from white
 *                                              (greyer or lighter); no label = none; scored per condition
 *   glassine-epdlab key                        the plan, and the scores per condition and judgment time
 *   glassine-epdlab end                        rails on again + a full refresh
 *
 * Suites (every cell 160 x 160 px, labels A1..E7 below the cells, portrait; a "-" cell
 * is empty and has no label):
 *   melt     does a dithered (A2) picture melt into greys with a one-way partial drive from
 *            the rails, no flash? Every cell: four bands of target levels (26, 22, 18, 14),
 *            the daemon's ordered dither shown by A2 and shifted by a few px per step (a
 *            scroll's history), then a precondition (H: ~3 s of isolated single pulses into
 *            each pixel's own rail, 1:7, the rail hammer; N: idle), 1 s rest, then the arm:
 *            MH/MN the own curves (n frames from the rail toward the target), F full
 *            GC16 (flashing reference, after H), D nothing (the dither stays). MH 8, MN 8,
 *            F 4, D 3 cells (the device waveform has no non-flashing grey mode to compare).
 *            Judge: the labels with visible dither texture or a clearly different tone.
 *   melttest the melt suite, seconds long (a pipeline check)
 *   melthist is the cloudiness of the melt the pixels' own history? The same bands and melt drive
 *            (own curves, no hammer); the arms differ only in how the pixel got onto its rail
 *            and how long it rested before the melt: R (rail set by a GC16, a flash that erases
 *            the history, rest 10 s), H0/H1/H3 (the melt suite's A2 history, rest 0 / 1 / 3 s),
 *            F (GC16 after H0's history), D (the dither stays). R/H0/H1/H3 5 cells, F 3, D 2.
 *   melthisttest  the melthist suite, seconds long (a pipeline check)
 *   meltshake does an equal recent history before the melt give a smooth grey? Every arm but F and D
 *            starts like melthist's R (the pattern on the rails by the waveform's GC16, ~10 s rest:
 *            no history), then a uniform DC-balanced shake (S1/S2/S4/S8: that many round trips of
 *            every pixel to the opposite rail and back with A2, S0: none), then the same melt at
 *            once. S0..S8 5 cells each, F 3, D 2 (as melthist).
 *   meltshaketest  the meltshake suite, seconds long (a pipeline check)
 *   meltstrength  how many round trips and how strong a melt? The meltshake start (GC16 rails, ~10 s
 *            rest, DC-balanced shake ending at a0, melts together at a0), arms of 2 or 3 round trips
 *            times the own-curve melt's frame count x1, x1.5, x2 (T2x1..T3x2, 5 cells each), F 3, D 2.
 *   meltstrengthtest  the meltstrength suite, seconds long (a pipeline check)
 *   meltdark what removes the dither noise in the DARK grey tones? The meltstrength T3x1 start and melt for
 *            every arm (GC16 rails, ~10 s rest, 3 round trips ending at a0); the arms change only the dark
 *            bands (22 / 18 / 14; the light band 26 stays T3x1): C (T3x1, the control), DX2 (the dark
 *            melts doubled), DBK (the dark pixels on white first to black, then melted up), DSH (two more
 *            round trips before the dark melt), DG16 (then one area GC16 of the dark pixels to their own
 *            level). C/DX2/DBK/DSH/DG16 5 cells each, F 3, D 2 (as meltstrength).
 *   meltdarktest  the meltdark suite, seconds long (a pipeline check)
 *   meltdark2 the meltdark follow-up (meltdark's DG16 gave smooth dark bands but shifted tones: a GC16 level -> same
 *            level assumes the pixel sits at the level). Light band T3x1 in every arm; dark bands: DBK and DG16 as in
 *            meltdark, G16B (x1 melt, A2 to the black rail, idle, one GC16 black -> level), G16W (the same via the
 *            white rail), BKG (A2 to black without the melt-up, idle, GC16 black -> level). 5 cells each, F 3, D 2.
 *   meltdark2test  the meltdark2 suite, seconds long (a pipeline check)
 *   meltrail does the melt run end look like one system with no flash for the black and white pixels too? The
 *            daily situation: black text on a white, a light grey (26) and a dark grey (22) area, white-ward
 *            drive on every pixel first (12 isolated white pulses), then 16 A2 steps of a scroll (the text moves
 *            7 px a step, the greys dithered), a short rest, then the run end of the area: G (today's
 *            GC16 run end: every cell the waveform's GC16, the flashing control), M (run_end=melt as shipped: the
 *            greys melt, black and white targets keep the GC16's cells), R2, R4, R8 (the unified end: greys as
 *            M, black and white targets 2 / 4 / 8 frames into their own rail, no GC16, no flash; only the pixels
 *            the scroll touched), RP4 (R4 plus the DC payback inside the melt: dc_pay_melt 4, from the record the
 *            cell's own history leaves). 5 cells each. Judge t0 only: do ghosts of the scrolled text remain,
 *            and does the cell look like one system?
 *   meltrailtest  the meltrail suite, seconds long (a pipeline check)
 *   meltmatch which frame sequence lands a grey like the GC16 does? Per target level (26 24 22 20 18 14 10) a bar the
 *            GC16 paints (from the same A2 history to the level) and under it a row of candidate cells, each melted by
 *            its own short sequence of W / B / 0 frames (the engine's melt_seq). No grid of conditions: judge names the
 *            candidate closest to its bar per target (`judge t22 c3 t18 c5`); the key prints the picks as melt_seq=
 *   meltmatchtest the meltmatch suite, seconds long (a pipeline check)
 *   meltmatch2 round 2 of meltmatch: nine rows (26 24 22 20 18 16 14 12 10), the candidates re-centred on round 1's blind
 *            picks (the real from-black curve after the motion history is far weaker than the photo curve), the
 *            same flow, judge and key. meltmatch2test: seconds long
 *   meltmatch3 round 3 of meltmatch: five rows (26 22 18 14 10), eight cells each: the two reference ends round 2's picks
 *            bracket, and six candidates between them (fractional steps by pull frames, idles and order); bigger cells.
 *            Same flow, judge and key. meltmatch3test: seconds long
 *   dc       (the new one) from the calibrated white. C: nothing (4). Dn: a white-ward
 *            imbalance of n frames on a white pixel, as isolated single white pulses
 *            (one white frame, DC_GAP idle: the hammer's shape), n = 1000, 5000, 20000,
 *            3 cells each. DnP: the same, then the payback inside the final GC16: n
 *            extra black frames inserted into the GC16 white -> white's black stretch
 *            (where the pixel already sits at black: the place of the engine's dc
 *            payback, epd-engine.c pay_pass), 3 cells each. All programs run in
 *            parallel frame by frame; then every cell gets the same full GC16 white ->
 *            white at the same frame (the payback cells' is n frames longer). Judge
 *            right after (t0) and ~10 minutes later (t10).
 *   dctest   the dc suite with n = 30, 60 (a pipeline check of seconds)
 *   dcleak   how much DC residue does one-way drive leave, and how fast does it leak? Pure
 *            DC without an optical change (white frames on a white pixel, black frames on a
 *            black one) in chunks, then a wait W (5 s, 2 min, 15 min) since the drive's end
 *            that ends at the same moment for every cell, then ONE neutral reveal (the
 *            waveform's GC16 white -> a mid grey on the left half of every cell, -> a light
 *            grey on the right half). Documented in docs/epdlab.md.
 *   dcleaktest  the dcleak suite with small numbers (a pipeline check of seconds)
 *   static   on the calibrated white: C (nothing), W1..W32 (n white frames at once:
 *            contiguous over-drive), I8/I32 (single white pulses, 7 idle frames apart:
 *            the hammer's shape), N8/N32 (black + white pulse pairs, 6 idle apart:
 *            DC-neutral). 3 cells each, C 5.
 *   arrival  every cell but C first goes white -> black -> white with the panel's own
 *            uncut A2 (1 s black between): an arrival. Then A (nothing more), AW2/4/8
 *            (n white frames at once: a payback or a longer matched cut), AG4/8 (24 idle
 *            frames, then n white: a heal run), AI4/8 (single pulses: the hammer), AN4
 *            (DC-neutral pairs). 3 cells each, C 8.
 *   grey     can a cut A2 make a repeatable grey? From the calibrated white: B1..B8 (n
 *            black frames, then nothing), from black (the uncut A2 to black, 1 s): K1..K6
 *            (n white frames), after an arrival: H2, H4 (n black); references C, BL.
 *   grey2, topup, heal: the grey-mode, arrival top-up and heal questions (programs
 *            documented at compile()).
 *
 * Protocol: start; look (and photo) at once, never telling which label is what; judge;
 * key; end. A second seed swaps the places. Phases: 1 toward black, 2 toward white
 * (checked against the waveform's A2 at start). */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#include "epd-engine.h"
#include "epd-drm.h"
#include "epd-adapter.h"
#include "epd-dither.h"
#include "epd-melt.h"

#define PW EPD_W                /* panel, landscape */
#define PH EPD_H
#define VW EPD_H                /* the view, portrait (glassine-epd-show's ccw: upright) */
#define VH EPD_W
#define CTL "/run/glassine-epdd-desktop.ctl"
#define PLAN "/run/glassine-epdlab.plan"
#define STATUS "/run/glassine-epdlab.status"
#define LEVELS "/run/glassine-epdd-desktop.levels"
#define JUDGE "/run/glassine-epdlab.judge"
#define EDP "/usr/sbin/glassine-epdd-desktop"
#define NCOL 5
#define NROW 7
#define NCELL (NCOL * NROW)
#define CELL 160
#define COL0 60                 /* view x of column A, pitch 280 */
#define COLP 280
#define ROW0 16                 /* view y of row 1, pitch 264 (multiples of 8: panel x = PW - 1 - view y) */
#define ROWP 264
#define FRAME_MS 11.8           /* a frame at ~85 Hz (the run time estimate) */
#define MIN_BATTERY 40          /* percent: a run refuses below it */
#define DC_GAP 1                /* dc: idle frames after each isolated pulse */
#define GAP2 12                 /* grey2: idle frames between two moves (~0.14 s) */

static const char *plan_path = PLAN, *status_path = STATUS, *judge_path = JUDGE;

typedef struct { const char *name; int n; } cond;
static const cond suite_static[] = {
    { "C", 5 }, { "W1", 3 }, { "W2", 3 }, { "W4", 3 }, { "W8", 3 }, { "W16", 3 }, { "W32", 3 },
    { "I8", 3 }, { "I32", 3 }, { "N8", 3 }, { "N32", 3 }, { NULL, 0 } };
static const cond suite_arrival[] = {
    { "C", 8 }, { "A", 3 }, { "AW2", 3 }, { "AW4", 3 }, { "AW8", 3 }, { "AG4", 3 }, { "AG8", 3 },
    { "AI4", 3 }, { "AI8", 3 }, { "AN4", 3 }, { NULL, 0 } };
static const cond suite_grey[] = {
    { "C", 3 }, { "BL", 2 }, { "B1", 3 }, { "B2", 3 }, { "B3", 3 }, { "B4", 3 }, { "B6", 3 }, { "B8", 3 },
    { "K1", 2 }, { "K2", 2 }, { "K4", 2 }, { "K6", 2 }, { "H2", 2 }, { "H4", 2 }, { NULL, 0 } };
static const cond suite_grey2[] = {
    { "C", 2 }, { "B2", 2 }, { "B4", 3 }, { "B6", 2 },
    { "B4L2", 2 }, { "B4D2", 2 }, { "B2D2", 2 }, { "Z4", 2 },
    { "P2", 2 }, { "P4", 2 }, { "NP4", 2 }, { "NP8", 2 },
    { "H2", 2 }, { "HT170", 2 }, { "HT850", 2 }, { "CY20", 2 }, { "CYB20", 2 }, { NULL, 0 } };
static const cond suite_topup[] = {
    { "C", 3 }, { "B2", 2 }, { "B4", 3 }, { "R4", 2 }, { "R4T2", 2 }, { "R4T4", 2 },
    { "R4B4", 3 }, { "R4T2B4", 3 }, { "R4T4B4", 3 }, { "Y20", 2 }, { "Y20T2", 2 }, { "Y20B4", 2 }, { "Y20T2B4", 2 },
    { "R2B4", 2 }, { "R2T2B4", 2 }, { NULL, 0 } };
static const cond suite_heal[] = {
    { "C", 4 }, { "B4", 3 }, { "Y20B4", 3 }, { "Y20SB4", 3 }, { "Y20W4B4", 3 }, { "Y20I4B4", 3 }, { "Y20I8B4", 2 },
    { "R4B4", 2 }, { "R4SB4", 2 }, { "R4I4B4", 2 }, { "Y20", 2 }, { "Y20S", 2 }, { "Y20W4", 2 }, { "Y20I4", 2 },
    { NULL, 0 } };

static const cond suite_dc[] = {
    { "C", 4 }, { "D1000", 3 }, { "D5000", 3 }, { "D20000", 3 }, { "D1000P", 3 }, { "D5000P", 3 }, { "D20000P", 3 }, { NULL, 0 } };
static const cond suite_dctest[] = {
    { "C", 4 }, { "D30", 3 }, { "D60", 3 }, { "D30P", 3 }, { "D60P", 3 }, { NULL, 0 } };

/* dcleak: D<n><w> white frames on white, B<n><w> black frames on black (after an A2 round trip), H<n><w> the same
 * round trip and hold without the black frames, C nothing; n frames in chunks, w = the wait a (5 s), b (2 min), c (15 min) */
static const cond suite_dcleak[] = {
    { "C", 4 }, { "D64a", 3 }, { "D256a", 4 }, { "D1024a", 4 }, { "D256b", 3 }, { "D1024b", 4 }, { "D256c", 3 }, { "D1024c", 4 },
    { "B256a", 3 }, { "H256a", 3 }, { NULL, 0 } };
static const cond suite_dcleaktest[] = {
    { "C", 3 }, { "D8a", 2 }, { "D32a", 3 }, { "D32b", 3 }, { "D32c", 3 }, { "B32a", 2 }, { "H32a", 2 }, { NULL, 0 } };
/* dcdrain (a run per mode: dcdrainoff, dcdrainburst, dcdrainscan, and the ...test ones): the same drive, one wait (a = 2 min) */
static const cond suite_dcdrain[] = { { "C", 7 }, { "D256a", 14 }, { "D1024a", 14 }, { NULL, 0 } };
static const cond suite_dcdraintest[] = { { "C", 5 }, { "D8a", 5 }, { "D32a", 5 }, { NULL, 0 } };

static const cond suite_melt[] = {
    { "MH", 8 }, { "MN", 8 }, { "F", 4 }, { "D", 3 }, { NULL, 0 } };
static const cond suite_melttest[] = {
    { "MH", 3 }, { "MN", 3 }, { "F", 2 }, { "D", 2 }, { NULL, 0 } };
static const cond suite_melthist[] = {
    { "R", 5 }, { "H0", 5 }, { "H1", 5 }, { "H3", 5 }, { "F", 3 }, { "D", 2 }, { NULL, 0 } };
static const cond suite_melthisttest[] = {
    { "R", 2 }, { "H0", 2 }, { "H1", 2 }, { "H3", 2 }, { "F", 2 }, { "D", 2 }, { NULL, 0 } };

static const cond suite_meltshake[] = {
    { "S0", 5 }, { "S1", 5 }, { "S2", 5 }, { "S4", 5 }, { "S8", 5 }, { "F", 3 }, { "D", 2 }, { NULL, 0 } };
static const cond suite_meltshaketest[] = {
    { "S0", 2 }, { "S1", 2 }, { "S2", 2 }, { "S4", 2 }, { "S8", 2 }, { "F", 2 }, { "D", 2 }, { NULL, 0 } };

static const cond suite_meltstrength[] = {
    { "T2x1", 5 }, { "T2x15", 5 }, { "T2x2", 5 }, { "T3x1", 5 }, { "T3x15", 5 }, { "T3x2", 5 }, { "F", 3 }, { "D", 2 }, { NULL, 0 } };
static const cond suite_meltstrengthtest[] = {
    { "T2x1", 2 }, { "T2x15", 2 }, { "T2x2", 2 }, { "T3x1", 2 }, { "T3x15", 2 }, { "T3x2", 2 }, { "F", 2 }, { "D", 2 }, { NULL, 0 } };

static const cond suite_meltdark[] = {
    { "C", 5 }, { "DX2", 5 }, { "DBK", 5 }, { "DSH", 5 }, { "DG16", 5 }, { "F", 3 }, { "D", 2 }, { NULL, 0 } };
static const cond suite_meltdarktest[] = {
    { "C", 2 }, { "DX2", 2 }, { "DBK", 2 }, { "DSH", 2 }, { "DG16", 2 }, { "F", 2 }, { "D", 2 }, { NULL, 0 } };

static const cond suite_meltdark2[] = {
    { "DBK", 5 }, { "DG16", 5 }, { "G16B", 5 }, { "G16W", 5 }, { "BKG", 5 }, { "F", 3 }, { "D", 2 }, { NULL, 0 } };
static const cond suite_meltdark2test[] = {
    { "DBK", 2 }, { "DG16", 2 }, { "G16B", 2 }, { "G16W", 2 }, { "BKG", 2 }, { "F", 2 }, { "D", 2 }, { NULL, 0 } };

static const cond suite_meltrail[] = {
    { "G", 5 }, { "M", 5 }, { "R2", 5 }, { "R4", 5 }, { "R8", 5 }, { "RP4", 5 }, { NULL, 0 } };
static const cond suite_meltrailtest[] = {
    { "G", 2 }, { "M", 2 }, { "R2", 2 }, { "R4", 2 }, { "R8", 2 }, { "RP4", 2 }, { NULL, 0 } };

static const cond *suite_of(const char *s)
{
    return !strncmp(s, "dcdrain", 7) ? (strstr(s, "test") ? suite_dcdraintest : suite_dcdrain) : !strcmp(s, "dcleak") ? suite_dcleak : !strcmp(s, "dcleaktest") ? suite_dcleaktest :
           !strcmp(s, "meltrail") ? suite_meltrail : !strcmp(s, "meltrailtest") ? suite_meltrailtest :
           !strcmp(s, "meltdark2") ? suite_meltdark2 : !strcmp(s, "meltdark2test") ? suite_meltdark2test :
           !strcmp(s, "meltdark") ? suite_meltdark : !strcmp(s, "meltdarktest") ? suite_meltdarktest :
           !strcmp(s, "meltstrength") ? suite_meltstrength : !strcmp(s, "meltstrengthtest") ? suite_meltstrengthtest :
           !strcmp(s, "melt") ? suite_melt : !strcmp(s, "melttest") ? suite_melttest :
           !strcmp(s, "meltshake") ? suite_meltshake : !strcmp(s, "meltshaketest") ? suite_meltshaketest :
           !strcmp(s, "melthist") ? suite_melthist : !strcmp(s, "melthisttest") ? suite_melthisttest :
           !strcmp(s, "dc") ? suite_dc : !strcmp(s, "dctest") ? suite_dctest : !strcmp(s, "static") ? suite_static : !strcmp(s, "arrival") ? suite_arrival : !strcmp(s, "grey") ? suite_grey :
           !strcmp(s, "grey2") ? suite_grey2 : !strcmp(s, "topup") ? suite_topup : !strcmp(s, "heal") ? suite_heal : NULL;
}

#define MB 4                    /* the melt suite's bands */
#define MELT_BAND 40            /* px per band (5 words: word-aligned) */
static const int melt_lvl[MB] = { 26, 22, 18, 14 };     /* their GC16 levels (30 = white), band 0 = top of the view */
static int is_melt(const char *suite)
{
    return !strcmp(suite, "melt") || !strcmp(suite, "melttest") || !strcmp(suite, "melthist") || !strcmp(suite, "melthisttest") ||
           !strcmp(suite, "meltshake") || !strcmp(suite, "meltshaketest") ||
           !strcmp(suite, "meltstrength") || !strcmp(suite, "meltstrengthtest") ||
           !strcmp(suite, "meltdark") || !strcmp(suite, "meltdarktest") ||
           !strcmp(suite, "meltdark2") || !strcmp(suite, "meltdark2test") ||
           !strcmp(suite, "meltrail") || !strcmp(suite, "meltrailtest");
}
static int is_rail(const char *suite) { return !strncmp(suite, "meltrail", 8); }
static int is_dcleak(const char *suite) { return !strncmp(suite, "dcleak", 6) || !strncmp(suite, "dcdrain", 7); }     /* (dcdrain: the same cells, below) */

/* ---- the meltmatch suite's targets and candidates ---------------------------------- */

/* The question: the melt's counts land too dark (from black 1 / 2 / 3 white frames reach about 12 / 17 / 21 for the
 * targets 14 / 18 / 22), while the GC16 reaches its greys with mixed sequences. Which short sequence of W (white),
 * B (black) and 0 (idle) frames lands a target like the GC16 does? One row per target level: a bar the GC16 paints
 * (from the same history to the level: the daemon's run_end=gc16), and directly under it up to MM_CMAX candidate cells,
 * each melted by a sequence of its own (the engine's melt_seq for that level and rail). The user names the candidate
 * closest to its bar per row; the key prints the picks as the melt_seq= line. */
#define MM_NROWMAX 9
#define MM_CMAX 8
/* two suites share everything: meltmatch (7 rows, the candidates generated by the model of the photo curves) and
 * meltmatch2 (9 rows, the candidates listed by hand around round 1's picks, the model's from-black curve re-fitted
 * to them: mm_cur_black2). mm_use selects the suite; the plan, the picture, the judge and the key follow it. */
static const int mm_lvl1[7] = { 26, 24, 22, 20, 18, 14, 10 };           /* the rows, top of the view first */
static const int mm_lvl2[9] = { 26, 24, 22, 20, 18, 16, 14, 12, 10 };
static const int mm_lvl3[5] = { 26, 22, 18, 14, 10 };
static int mm_nr = 7, mm_var;
static const int *mm_lvl = mm_lvl1;
static int is_mm(const char *suite)
{
    return !strcmp(suite, "meltmatch") || !strcmp(suite, "meltmatchtest") || !strcmp(suite, "meltmatch2") || !strcmp(suite, "meltmatch2test") ||
           !strcmp(suite, "meltmatch3") || !strcmp(suite, "meltmatch3test");
}
/* the picture's geometry follows the suite (the macros MM_CELL.. below read these): meltmatch / meltmatch2 112 px cells for 9 rows,
 * meltmatch3 144 px cells for 5 */
static int mm_cell = 112, mm_pitch = 120, mm_yp = 192;
static void mm_use(const char *suite)
{
    mm_var = !strncmp(suite, "meltmatch3", 10) ? 3 : !strncmp(suite, "meltmatch2", 10) ? 2 : 0;
    mm_nr = mm_var == 3 ? 5 : mm_var ? 9 : 7;
    mm_lvl = mm_var == 3 ? mm_lvl3 : mm_var ? mm_lvl2 : mm_lvl1;
    mm_cell = mm_var == 3 ? 144 : 112;
    mm_pitch = mm_var == 3 ? 152 : 120;
    mm_yp = mm_var == 3 ? 272 : 192;
}
/* a light target (24 and up) is varied from the white rail ("w": it gets black frames), a dark one from black ("b":
 * white frames; a pixel on white goes to black with the A2 first, the DBK step) */
static int mm_rail(int lv) { return lv > EPD_MELT_DARK_MAX; }

/* The candidates are proposed with a simple model of the own curves (epd-melt.h); it only proposes, the eye decides.
 * Latent position u along the rail's own curve (frames from the rail): a push frame (W from black, B from white)
 * adds 1, a pull frame (the other colour) takes back MM_BETA of one, an idle frame changes nothing, u >= 0; the
 * level is the curve at u. Pure counts (n frames) are the curve itself, so today's count is its own candidate.
 * The candidates of a target T from the rail:
 *   1. the pure counts n - 1, n (today's: epd_own_n), n + 1, left out where one frame does nothing (the curve from
 *      white is flat for the first frame: one black frame leaves the pixel white);
 *   2. mixed sequences (a push first, up to MM_MAXLEN frames, at most 2 pulls, at most 1 idle, at most 6 pushes, never
 *      two pulls in a row) whose model level is within MM_REACH of T, nearest first (then shorter, fewer pulls),
 *      one for each shape: its counts (pushes / pulls / idles) and where the first pull or idle stands (early =
 *      frame 1 or 2, late = the last frame, else middle); at most 3 on each side of T, at most 1 with an idle. */
#define MM_BETA 0.5
#define MM_MAXLEN 8
#define MM_REACH 3.5
typedef struct { char s[EPD_MELT_SEQMAX + 1]; double lvl; int pure, live, ref; } mm_cand;   /* ref (meltmatch3): 1 the darker, 2 the lighter reference end */

/* meltmatch2: the from-black curve re-fitted to round 1's blind picks (panel, 23 C, from black after the DBK A2 and the
 * hammer's history): after the motion history the pixels start deeper in black than the photo curve's, and the real
 * curve is far weaker. The picks: 26 and 24 from white BBWBW; from black 22 and 20 none (WWWW, model 25, was darker
 * than both bars), 18 WWW (closest), 14 none (WW close), 10 WW. So: WW lands about 10 to 13 (we take 11.5), WWW about 18
 * (17.5), WWWW still below 20 (19.5); the points past 4 are a guess (about 2 levels a frame, flattening) the
 * candidates of 22 and 20 have to test. The from-white curve is the photo's (BBWBW stayed the pick). */
static const double mm_cur_black2[][2] = { { 0, 0 }, { 1, 5 }, { 2, 11.5 }, { 3, 17.5 }, { 4, 19.5 }, { 5, 21.5 }, { 6, 23 }, { 7, 24.5 }, { 8, 26 }, { 10, 28 } };
#define MM_NCUR2 10

/* meltmatch3: both curves re-fitted to round 2's blind eye results (panel, 24 C, from black after the DBK A2 / from white).
 * From black (the levels the bars have): WW 12 (WBWW, WWWB, WWBW and W0W looked the same), W0WW 16, WWWW 20, 22 between
 * WWWWWB / WWWWBW (4.5 white frames) and WWWW0W (4.8) and WWWWW (5), 18 between WWW and WWWW, 14 between WWBW / WWWB (2.5)
 * and WW0W (2.8) / WWW, 10 between WWB / WBW (1.5) and WW / W0W (1.8..2). So the curve rises slowly to 2.5 frames
 * (13), steeply to 3 (17), then about 3 levels a frame (20 at 4, 23 at 5), flattening; one idle frame takes back MM_IDLE of a
 * frame (W0WW 16 against WWW 17), a pull frame half (as before). From white (the pushes are B): BBWBW (2 frames from white)
 * matched 24 and BBWBWW (1.5) was a tad too light for 26, so 24.5 at 2 and 27 at 1.5. Order matters beyond this (a pause
 * before the last white frame keeps more than a trailing pull): the model has no place for it, so the candidates of a row
 * stand at the same model level in several orders. It only proposes. */
#define MM_IDLE 0.2
static const double mm_cur_black3[][2] = { { 0, 0 }, { 1, 5 }, { 1.5, 9 }, { 2, 11.5 }, { 2.5, 13 }, { 2.8, 16 }, { 3, 17 }, { 4, 20 }, { 5, 23 },
                                           { 6, 25 }, { 7, 26.5 }, { 8, 28 }, { 10, 29.5 } };
static const double mm_cur_white3[][2] = { { 0, 30 }, { 1, 30 }, { 1.5, 27 }, { 2, 24.5 }, { 3, 21 }, { 4, 17 }, { 6, 10 }, { 8, 7 } };
static double mm_interp(const double (*c)[2], int n, double u)
{
    if (u <= c[0][0]) return c[0][1];
    if (u >= c[n - 1][0]) return c[n - 1][1];
    for (int i = 1; i < n; i++)
        if (u <= c[i][0]) return c[i - 1][1] + (c[i][1] - c[i - 1][1]) * (u - c[i - 1][0]) / (c[i][0] - c[i - 1][0]);
    return c[n - 1][1];
}
static double mm_levelf(int rail, double u)
{
    if (mm_var == 3) return rail ? mm_interp(mm_cur_white3, 8, u) : mm_interp(mm_cur_black3, 13, u);
    if (rail || !mm_var) return epd_own_levelf(rail, u);
    return mm_interp(mm_cur_black2, MM_NCUR2, u);
}

static double mm_model(int rail, const char *s)
{
    const char push = rail ? 'B' : 'W';
    double u = 0;
    for (; *s; s++) {
        if (*s == push) u += 1;
        else if (*s != '0') { u -= MM_BETA; if (u < 0) u = 0; }
        else if (mm_var == 3) { u -= MM_IDLE; if (u < 0) u = 0; }
    }
    return mm_levelf(rail, u);
}

/* meltmatch2's candidates by target level (the first of a row is the one now live: the melt_seq entry, else today's count): the live picks of round 1 and what
 * lies around them by the re-fitted curve. Every one starts with a push frame and is at most MM_MAXLEN frames. */
static const struct { int lv; const char *s[MM_CMAX + 1]; } mm_list2[] = {
    { 26, { "BBWBW", "BB", "BBW", "BBWBWW", "BBWB", "BBWBWB", "BBBW", "BBB", 0 } },
    { 24, { "BBWBW", "BB", "BBWB", "BBWBWB", "BBB", "BBBW", "BBWBWW", "BBWBBW", 0 } },
    { 22, { "WWWW", "WWWWW", "WWWWWW", "WWWWWWW", "WWWWBW", "WWWWWB", "WWWW0W", "WBWWWWW", 0 } },
    { 20, { "WWWW", "WWWWW", "WWWWWW", "WWWWWWW", "WWWWBW", "WWWWWB", "WWWW0W", "WBWWWWW", 0 } },
    { 18, { "WWW", "WW", "WWWB", "W0WW", "WBWWW", "WWWBW", "WWWWB", "WWWW", 0 } },
    { 16, { "WW", "WBWW", "WWBW", "WWWB", "WWW", "W0WW", "WWWBW", "WBWWW", 0 } },
    { 14, { "WW", "WWBW", "WBWW", "WWWB", "WW0W", "WWW", "W0W", "WBW", 0 } },
    { 12, { "W", "WW", "W0W", "WWWBB", "WBWW", "WWBW", "WWWB", "WBW", 0 } },
    { 10, { "WW", "W", "WBW", "WWB", "W0W", "WBWW", "WWBW", "WWW", 0 } },
};

/* meltmatch3's rows: the darker and the lighter reference end first (the sequences round 2 bracketed the target with), then six
 * candidates in between: fractional steps by pull frames, idles and order. Every one starts with a push frame. */
static const struct { int lv; const char *s[MM_CMAX + 1]; } mm_list3[] = {
    { 26, { "BBWBW", "BBWBWW", "B0BWBW", "BB0WBW", "BBW0BW", "BBWB0W", "BB0WB0W", "BBW0B0W", 0 } },
    { 22, { "WWWWWB", "WWWW0W", "WWWW00W", "WW0WW0W", "WWW0WW", "W0WWWW", "WWBWWW", "WWWBWW", 0 } },
    { 18, { "WWW", "WWWW", "WBW0W0W", "WWBW0W", "WBW0WW", "WBWWW", "WWWBW", "W0WW0W", 0 } },
    { 14, { "WWBW", "WW0W", "WBWW", "WWWB", "W00WW", "W0W0W", "WW00W", "WBW0WBW", 0 } },
    { 10, { "WWB", "W0W", "WBWBWB", "W00W", "WB00WBW", "WWBB00W", "WBW0WB", "W0WBBW", 0 } },
};

typedef struct { char s[MM_MAXLEN + 1]; double d; int len, nq; } mm_pool;
static int mm_cmp(const void *a, const void *b)
{
    const mm_pool *x = a, *y = b;
    if (x->d < y->d - 1e-9) return -1;
    if (x->d > y->d + 1e-9) return 1;
    if (x->len != y->len) return x->len - y->len;
    if (x->nq != y->nq) return x->nq - y->nq;
    return strcmp(x->s, y->s);
}

/* the candidates of level lv (even 2..28), at most max, into out; returns how many. The first of them with .pure and
 * the count epd_own_n gives is today's */
static int mm_cands(int lv, mm_cand *out, int max)
{
    const int rail = mm_rail(lv);
    const char push = rail ? 'B' : 'W', pull = rail ? 'W' : 'B';
    const int n0 = epd_own_n(rail, lv);
    int n = 0;
    if (mm_var) {
        const size_t nl = mm_var == 3 ? sizeof mm_list3 / sizeof *mm_list3 : sizeof mm_list2 / sizeof *mm_list2;
        for (size_t i = 0; i < nl; i++) {
            const int llv = mm_var == 3 ? mm_list3[i].lv : mm_list2[i].lv;
            const char *const *ls = mm_var == 3 ? mm_list3[i].s : mm_list2[i].s;
            if (llv != lv) continue;
            for (int k = 0; ls[k] && n < max; k++, n++) {
                memset(&out[n], 0, sizeof out[n]);
                snprintf(out[n].s, sizeof out[n].s, "%s", ls[k]);
                out[n].lvl = mm_model(rail, out[n].s);
                if (mm_var == 3) out[n].ref = k < 2 ? k + 1 : 0;      /* (the first two: the reference ends, darker and lighter) */
                else out[n].live = k == 0;                           /* (the first: the one now live) */
            }
        }
        return n;
    }
    for (int k = n0 - 1; k <= n0 + 1 && n < max; k++) {
        if (k < 1 || fabs(epd_own_level(rail, k) - epd_own_level(rail, 0)) < 0.5) continue;
        memset(&out[n], 0, sizeof out[n]);
        memset(out[n].s, push, (size_t)k);
        out[n].lvl = epd_own_level(rail, k);
        out[n++].pure = 1;
    }
    static mm_pool pool[8000];
    int np = 0;
    for (int len = 2; len <= MM_MAXLEN; len++) {
        int total = 1;
        for (int i = 0; i < len; i++) total *= 3;
        for (int code = 0; code < total; code++) {
            char t[MM_MAXLEN + 1];
            int c = code, npu = 0, nq = 0, ni = 0, bad = 0;
            for (int i = 0; i < len; i++, c /= 3) {
                const int d = c % 3;          /* 0 push, 1 pull, 2 idle */
                t[i] = d == 0 ? push : d == 1 ? pull : '0';
                npu += d == 0; nq += d == 1; ni += d == 2;
                if (i && d == 1 && t[i - 1] == pull) bad = 1;
            }
            t[len] = 0;
            if (bad || t[0] != push || t[len - 1] == '0' || nq > 2 || ni > 1 || npu > 6 || (!nq && !ni)) continue;
            if (np >= (int)(sizeof pool / sizeof *pool)) break;
            memcpy(pool[np].s, t, (size_t)len + 1);
            pool[np].d = fabs(mm_model(rail, t) - lv);
            pool[np].len = len; pool[np].nq = nq;
            np++;
        }
    }
    qsort(pool, (size_t)np, sizeof *pool, mm_cmp);
    char seen[MM_MAXLEN + 1][3][2][3];
    memset(seen, 0, sizeof seen);
    int below = 0, above = 0, idle = 0;
    for (int i = 0; i < np && n < max; i++) {
        const mm_pool *q = &pool[i];
        if (q->d > MM_REACH) break;
        int j = 0, npu = 0, nq = 0, ni = 0;
        for (const char *c = q->s; *c; c++) { npu += *c == push; nq += *c == pull; ni += *c == '0'; }
        while (q->s[j] == push) j++;
        const int pos = j <= 2 ? 0 : j >= q->len - 1 ? 2 : 1;
        const double l = mm_model(rail, q->s);
        if (ni && idle) continue;
        if (l < lv - 0.05 && below >= 3) continue;
        if (l > lv + 0.05 && above >= 3) continue;
        if (seen[npu][nq][ni][pos]) continue;
        seen[npu][nq][ni][pos] = 1;
        below += l < lv - 0.05; above += l > lv + 0.05; idle += ni > 0;
        memset(&out[n], 0, sizeof out[n]);
        memcpy(out[n].s, q->s, (size_t)q->len + 1);
        out[n].lvl = l;
        n++;
    }
    return n;
}

/* ---- the plan --------------------------------------------------------------- */

typedef struct {
    char suite[24];
    unsigned seed;
    int dry;
    char cond[NCELL][8];        /* by cell: column-major index c * NROW + r */
    int mm_n[MM_NROWMAX];          /* meltmatch: the candidates of a target row, and the order they stand in (position -> candidate) */
    int mm_perm[MM_NROWMAX][MM_CMAX];
} plan;

static void label(int i, char out[3]) { out[0] = (char)('A' + i / NROW); out[1] = (char)('1' + i % NROW); out[2] = 0; }

static int label_index(const char *l)
{
    if (strlen(l) != 2) return -1;
    int c = l[0] >= 'a' ? l[0] - 'a' : l[0] - 'A', r = l[1] - '1';
    return c < 0 || c >= NCOL || r < 0 || r >= NROW ? -1 : c * NROW + r;
}

static int plan_make(plan *p, const char *suite, unsigned seed, int dry)
{
    const cond *cs = suite_of(suite);
    if (!cs && !is_mm(suite)) return -1;
    if (is_mm(suite)) mm_use(suite);
    memset(p, 0, sizeof *p);
    snprintf(p->suite, sizeof p->suite, "%s", suite);
    p->seed = seed; p->dry = dry;
    if (!cs) {                  /* meltmatch: no cells of conditions; per target row the candidates in a shuffled order (blind) */
        for (int i = 0; i < NCELL; i++) snprintf(p->cond[i], sizeof p->cond[0], "-");
        srand(seed);
        for (int r = 0; r < mm_nr; r++) {
            mm_cand c[MM_CMAX];
            p->mm_n[r] = mm_cands(mm_lvl[r], c, MM_CMAX);
            for (int i = 0; i < p->mm_n[r]; i++) p->mm_perm[r][i] = i;
            for (int i = p->mm_n[r] - 1; i > 0; i--) {
                int j = rand() % (i + 1), t = p->mm_perm[r][i];
                p->mm_perm[r][i] = p->mm_perm[r][j]; p->mm_perm[r][j] = t;
            }
        }
        return 0;
    }
    int k = 0;
    for (const cond *c = cs; c->name; c++)
        for (int j = 0; j < c->n; j++) {
            if (k >= NCELL) return -1;
            snprintf(p->cond[k++], sizeof p->cond[0], "%s", c->name);
        }
    while (k < NCELL) snprintf(p->cond[k++], sizeof p->cond[0], "-");     /* (a suite of fewer cells: empty ones) */
    srand(seed);
    for (int i = NCELL - 1; i > 0; i--) {       /* Fisher-Yates */
        int j = rand() % (i + 1);
        char t[8];
        memcpy(t, p->cond[i], 8); memcpy(p->cond[i], p->cond[j], 8); memcpy(p->cond[j], t, 8);
    }
    return 0;
}

static int plan_write(const plan *p)
{
    FILE *f = fopen(plan_path, "w");
    if (!f) return -1;
    fchmod(fileno(f), 0600);
    fprintf(f, "suite %s\nseed %u\ndry %d\n", p->suite, p->seed, p->dry);
    if (is_melt(p->suite) && !is_rail(p->suite)) {       /* the photo tool reads the band levels (top of the view first) and their height */
        fprintf(f, "bands");
        for (int b = 0; b < MB; b++) fprintf(f, " %d", melt_lvl[b]);
        fprintf(f, "\nbandpx %d\n", MELT_BAND);
    }
    for (int i = 0; i < NCELL; i++) { char l[3]; label(i, l); fprintf(f, "cell %s %s\n", l, p->cond[i]); }
    if (is_mm(p->suite))        /* meltmatch: "mm ROW LEVEL N P0 P1 ...": the candidate standing at each position of the row */
        for (int r = 0; r < mm_nr; r++) {
            fprintf(f, "mm %d %d %d", r, mm_lvl[r], p->mm_n[r]);
            for (int i = 0; i < p->mm_n[r]; i++) fprintf(f, " %d", p->mm_perm[r][i]);
            fprintf(f, "\n");
        }
    return fclose(f);
}

static int plan_read(plan *p)
{
    FILE *f = fopen(plan_path, "r");
    if (!f) return -1;
    memset(p, 0, sizeof *p);
    char line[160], a[16], b[8];
    int n = 0, nmm = 0;
    while (fgets(line, sizeof line, f)) {
        if (sscanf(line, "suite %23s", p->suite) == 1) { if (is_mm(p->suite)) mm_use(p->suite); continue; }
        int mr, ml, mn, off = 0;
        if (sscanf(line, "mm %d %d %d %n", &mr, &ml, &mn, &off) >= 3 && mr >= 0 && mr < mm_nr && ml == mm_lvl[mr] && mn > 0 && mn <= MM_CMAX) {
            const char *q = line + off;
            int i = 0;
            for (; i < mn; i++) { char *e; long v = strtol(q, &e, 10); if (e == q || v < 0 || v >= mn) break; p->mm_perm[mr][i] = (int)v; q = e; }
            if (i == mn) { p->mm_n[mr] = mn; nmm++; }
            continue;
        }
        if (sscanf(line, "seed %u", &p->seed) == 1) continue;
        if (sscanf(line, "dry %d", &p->dry) == 1) continue;
        if (sscanf(line, "cell %15s %7s", a, b) == 2) {
            int i = label_index(a);
            if (i >= 0) { snprintf(p->cond[i], sizeof p->cond[0], "%s", b); n++; }
        }
    }
    fclose(f);
    return n == NCELL && (!is_mm(p->suite) || nmm == mm_nr) ? 0 : -1;
}

/* ---- programs ----------------------------------------------------------------- */

/* a cell's program: one 2-bit phase per frame (0 idle, 1 toward black, 2 toward white) */
typedef struct { uint8_t *ph; int n, cap; } seq;

static void put(seq *s, int ph, int k)
{
    if (k <= 0) return;
    if (s->n + k > s->cap) {
        int c = s->cap ? s->cap : 4096;
        while (c < s->n + k) c *= 2;
        uint8_t *q = realloc(s->ph, (size_t)c);
        if (!q) abort();
        s->ph = q; s->cap = c;
    }
    memset(s->ph + s->n, ph, (size_t)k);
    s->n += k;
}
static void cat(seq *s, const seq *t) { for (int i = 0; i < t->n; i++) put(s, t->ph[i], 1); }

/* the panel's A2 (uncut) of one transition, its phases as they are */
static seq a2_w2b, a2_b2w;
#define DCL_MID 16                      /* dcleak: the reveal's GC16 levels (30 = white): the left half of a cell, */
#define DCL_LIGHT 24                    /* the right half */
static seq gc16_rev[2];                 /* the waveform's GC16 white -> DCL_MID, white -> DCL_LIGHT */
static seq gc16_w2w;                    /* GC16 white -> white (the run end's swing of a stale white; the dc suite's last step) */
static int gc16_ins = -1;               /* the frame the dc payback's black frames go before (-1: the waveform has no black stretch) */
#define PAY_RUNMIN 12                   /* black frames in a row that count as the black phase (epd-engine.c) */

/* where the engine's dc payback inserts its extra black frames in a GC16 transition
 * (epd-engine.c pay_tab): the end of the longest run of >= PAY_RUNMIN black frames
 * that a white frame follows (or that ends a black target's), -1 if none */
static int pay_insert_at(const seq *g, int target_black)
{
    int lastw = -1, run = 0, bl = 0, best = -1;
    for (int k = 0; k < g->n; k++) if (g->ph[k] == 2) lastw = k;
    for (int k = 0; k <= g->n; k++) {
        if (k < g->n && g->ph[k] == 1) { run++; continue; }
        if (run >= PAY_RUNMIN && run > bl && (lastw >= k || target_black)) { bl = run; best = k; }
        run = 0;
    }
    return best;
}

static int melt_load(const epd_wbf *w, int temp);

static int load_a2(const char *wbf_path, int celsius)
{
    FILE *f = fopen(wbf_path, "rb");
    if (!f) return -1;
    static uint8_t d[4 << 20];
    size_t n = fread(d, 1, sizeof d, f);
    fclose(f);
    epd_wbf w;
    if (epd_wbf_load(&w, d, n)) return -1;
    uint8_t *fr;
    int nf = epd_wbf_frames(&w, EPD_A2, epd_wbf_temp_index(&w, celsius), &fr);
    if (nf <= 0) return -1;
    a2_w2b.n = a2_b2w.n = 0;
    int cw[4] = { 0 }, cb[4] = { 0 };
    for (int k = 0; k < nf; k++) {
        int pb = fr[k * 1024 + (0 << 5 | 30)] & 3, pw = fr[k * 1024 + (30 << 5 | 0)] & 3;   /* [new * 32 + old] */
        put(&a2_w2b, pb, 1); put(&a2_b2w, pw, 1);
        cb[pb]++; cw[pw]++;
    }
    free(fr);
    gc16_w2w.n = 0;
    nf = epd_wbf_frames(&w, EPD_GC16, epd_wbf_temp_index(&w, celsius), &fr);
    if (nf <= 0) return -1;
    for (int k = 0; k < nf; k++) put(&gc16_w2w, fr[k * 1024 + (30 << 5 | 30)] & 3, 1);
    for (int h = 0; h < 2; h++) {
        gc16_rev[h].n = 0;
        for (int k = 0; k < nf; k++) put(&gc16_rev[h], fr[k * 1024 + ((h ? DCL_LIGHT : DCL_MID) << 5 | 30)] & 3, 1);
    }
    free(fr);
    gc16_ins = pay_insert_at(&gc16_w2w, 0);
    melt_load(&w, epd_wbf_temp_index(&w, celsius));
    int dw = 1, db = 1;
    for (int v = 1; v < 4; v++) { if (cw[v] > cw[dw]) dw = v; if (cb[v] > cb[db]) db = v; }
    return dw == 2 && db == 1 ? 0 : -2;         /* the phase codes this epdlab writes */
}

/* ---- the dc suite ---------------------------------------------------------- */

/* The imbalance of D<n>: n isolated white pulses, each followed by DC_GAP idle frames
 * (the hammer's shape: one white frame on a white pixel, never two in a row). All
 * programs end their imbalance by dc_t (the longest one's), idle until then, and then
 * play the same GC16 white -> white; the P arms have n black frames inserted into its
 * black stretch (gc16_ins), so the payback is paid where the pixel is already black. */
static int dc_t;                        /* the common frame the GC16 starts at */

static int dc_parse(const char *c, int *n, int *pay)
{
    char *e;
    if (c[0] != 'D') return -1;
    long v = strtol(c + 1, &e, 10);
    if (v <= 0 || v > 1000000) return -1;
    *pay = *e == 'P';
    if (*pay) e++;
    if (*e) return -1;
    *n = (int)v;
    return 0;
}

static int dc_len(const char *c)
{
    int n, pay;
    return dc_parse(c, &n, &pay) ? 0 : n * (1 + DC_GAP);
}

/* dc_t of a plan: the longest imbalance program */
static void dc_set_t(const char (*cond)[8])
{
    dc_t = 0;
    for (int i = 0; i < NCELL; i++) if (dc_len(cond[i]) > dc_t) dc_t = dc_len(cond[i]);
}

static int compile_dc(const char *c, seq *s)
{
    int n = 0, pay = 0;
    s->n = 0;
    if (!strcmp(c, "-")) return 0;
    if (strcmp(c, "C") && dc_parse(c, &n, &pay)) return -1;
    if (!gc16_w2w.n || (pay && gc16_ins <= 0)) return -1;
    for (int i = 0; i < n; i++) { put(s, 2, 1); put(s, 0, DC_GAP); }
    put(s, 0, dc_t - s->n);
    for (int k = 0; k < gc16_w2w.n; k++) {
        if (pay && k == gc16_ins) put(s, 1, n);
        put(s, gc16_w2w.ph[k], 1);
    }
    return 0;
}

/* ---- the dcleak suite -------------------------------------------------------- */

/* The question: how does the DC residue on the film depend on the amount of one-way drive and on the time since it?
 * (sizes the daemon's DC record: its saturation and its leak.) The drive is DC without an optical change: white frames
 * on a white pixel (D<n>), or, for the black-ward arm, black frames on a black pixel (B<n>: an uncut A2 to black, the
 * n black frames, an uncut A2 back to white; H<n> is the control with the same round trip and the same hold, no black
 * frames). The n frames come in chunks of cfg->chunk with cfg->gap idle frames between (the panel is not held long).
 * The wait w is the idle time from the last drive frame to the reveal (w a, b, c = cfg->w[0..2]); every program is laid
 * out from the end, so all waits end at the reveal frame dcl_tr(): the longest wait is driven first, the panel idles
 * between. The reveal is the same for every cell: the waveform's GC16 white -> DCL_MID on the left half of the cell,
 * white -> DCL_LIGHT on the right half; residue shows as a patch against the C (nothing driven) cells. */
typedef struct { int chunk, gap, w[3], burst; } dcl_cfg;      /* burst: dcdrainburst's neutral frames after the drive */
static const dcl_cfg dcl_full = { 64, 8, { 424, 10169, 76271 }, 0 };      /* 5 s, 2 min, 15 min at FRAME_MS */
static const dcl_cfg dcl_test = { 4, 2, { 40, 80, 160 }, 0 };
static const dcl_cfg dcl_drain = { 64, 8, { 10169, 10169, 10169 }, 256 };  /* dcdrain: every wait letter is 2 min; the burst 256 frames (~3 s) */
static const dcl_cfg dcl_draintest = { 4, 2, { 80, 80, 80 }, 8 };
static const dcl_cfg *dcl = &dcl_full;
static void dcl_use(const char *suite)
{
    const int t = strstr(suite, "test") != NULL;
    dcl = !strncmp(suite, "dcdrain", 7) ? (t ? &dcl_draintest : &dcl_drain) : t ? &dcl_test : &dcl_full;
}
/* dcdrain's wait mode of a suite: 0 powered, neutral frames the whole wait (scan; dcleak's own), 1 the rails down for the whole wait (off),
 * 2 a burst of dcl->burst neutral frames, then the rails down (burst) */
static int dcl_mode(const char *suite) { return strncmp(suite, "dcdrain", 7) ? 0 : strncmp(suite + 7, "off", 3) == 0 ? 1 : strncmp(suite + 7, "burst", 5) == 0 ? 2 : 0; }

/* "D256b": kind D/B/H, n frames (a multiple of the chunk, 1.. for D and B, 0 allowed nowhere), the wait index 0..2; "C": nothing */
static int dcl_parse(const char *c, char *kind, int *n, int *wi)
{
    if (c[0] != 'D' && c[0] != 'B' && c[0] != 'H') return -1;
    char *e;
    long v = strtol(c + 1, &e, 10);
    if (e == c + 1 || v <= 0 || v > 100000 || v % dcl->chunk) return -1;
    if (e[0] < 'a' || e[0] > 'c' || e[1]) return -1;
    *kind = c[0]; *n = (int)v; *wi = e[0] - 'a';
    return 0;
}

static int dcl_span(int n) { return n + (n / dcl->chunk - 1) * dcl->gap; }
/* frames before the first chunk (the A2 to black) and the length from the program's first frame to the reveal's start */
static int dcl_pre(char kind) { return kind == 'D' ? 0 : a2_w2b.n; }
static int dcl_len(const char *c)
{
    char k; int n, wi;
    return dcl_parse(c, &k, &n, &wi) ? 0 : dcl_pre(k) + dcl_span(n) + dcl->w[wi];
}

/* the frame the reveal starts at: the longest program of the suite ends its wait there (the same for every plan of the suite) */
static int dcl_tr(const char *suite)
{
    int t = 0;
    for (const cond *c = suite_of(suite); c && c->name; c++) if (dcl_len(c->name) > t) t = dcl_len(c->name);
    return t;
}
static int dcl_t;
static void dcl_set(const char *suite) { dcl_use(suite); dcl_t = dcl_tr(suite); }

/* half 0: the reveal to DCL_MID (left), 1: to DCL_LIGHT (right) */
static int compile_dcleak(const char *c, seq *s, int half)
{
    char k = 0; int n = 0, wi = 0;
    s->n = 0;
    if (!strcmp(c, "-")) return 0;
    if (!gc16_rev[half].n || !dcl_t) return -1;
    if (strcmp(c, "C")) {
        if (dcl_parse(c, &k, &n, &wi)) return -1;
        if (k != 'D' && dcl->w[wi] <= a2_b2w.n + 2) return -1;       /* the A2 back to white fits in the wait */
        const int len = dcl_len(c);
        if (len > dcl_t) return -1;
        put(s, 0, dcl_t - len);
        if (k != 'D') cat(s, &a2_w2b);
        for (int j = 0; j < n / dcl->chunk; j++) {
            if (j) put(s, 0, dcl->gap);
            put(s, k == 'D' ? 2 : k == 'B' ? 1 : 0, dcl->chunk);
        }
        if (k != 'D') cat(s, &a2_b2w);
    }
    if (s->n > dcl_t) return -1;
    put(s, 0, dcl_t - s->n);
    cat(s, &gc16_rev[half]);
    return 0;
}

/* the key's line of a cell */
static void dcl_describe(const char *c, char *out, size_t sz)
{
    char k; int n, wi;
    if (!strcmp(c, "-")) snprintf(out, sz, "empty");
    else if (!strcmp(c, "C")) snprintf(out, sz, "D 0 (nothing driven)");
    else if (dcl_parse(c, &k, &n, &wi))
        snprintf(out, sz, "?");
    else
        snprintf(out, sz, "%s %d frames in %d chunks (%d idle between), W %d frames (~%.0f s)%s",
                 k == 'D' ? "white-ward" : k == 'B' ? "black-ward" : "control, no drive (A2 round trip and hold as the black-ward arm):", n, n / dcl->chunk,
                 dcl->gap, dcl->w[wi], dcl->w[wi] * FRAME_MS / 1e3, k == 'D' ? "" : "; W from the last chunk, the A2 back included");
}

/* ---- the melt suite ---------------------------------------------------------- */

/* The question: after motion the content is A2-dithered (every pixel on the black or the
 * white rail). If the rails are surely saturated (the rail hammer), a pixel's state is
 * known, so each pixel can go straight from its rail to its target grey with a one-way
 * partial drive: no flash, the dither "melts" into grey.
 *
 * Every cell shows the same picture: MB horizontal bands (view rows, so panel-x ranges of
 * MELT_BAND px) of target levels melt_lvl, as the daemon's ordered dither (epd-dither.h,
 * blue noise, the daemon's default; cell-relative coordinates: the same pixels in every
 * cell). The program of a cell, all cells frame by frame in parallel:
 *   history  steps A2 drives, one per period (the A2's length + gap idle frames): step 0
 *            from the calibrated white to the dither, every next step the pattern shifted
 *            by MELT_DX px (a scroll's A2 steps), ending on the unshifted pattern;
 *   pre      H: isolated single pulses into the pixel's own rail, every MELT_HAMMER-th
 *            frame (one pulse, seven idle: the hammer's shape; all pixels in the same
 *            frame); N: idle for the same time;
 *   rest     idle;
 *   arm      M: the own curves, n frames toward the target from the rail (one way);
 *            F: the waveform's GC16 transition rail -> target (the flashing reference);
 *            D: nothing (the dither stays).
 * The arms start at the same frame in every cell. */
#define MELT_DX 3               /* px the dither shifts per history step */
#define MELT_HAMMER 8           /* pre: a pulse every 8th frame (1:7) */
#define CW (CELL / 8)           /* words per cell row */

/* The melthist suite (the melt's follow-up: is the cloudiness the pixels' own history?) isolates the
 * history before the same melt drive (no hammer in any arm). Every kind's melt (or GC16, or nothing)
 * starts at the same frame a0; they differ only in how the pixel got onto its rail and how long it rested:
 *   R   rail set by the waveform's own GC16 (white -> black or white per pixel: a flashing drive that
 *       erases the history), then idle until a0 (rrest frames: a rest of seconds);
 *   H0, H1, H3   the melt suite's history (steps A2 drives shifting the pattern), ending hrest[0/1/2]
 *       frames before a0 (0, ~1 s, ~3 s of rest): the history starts later the shorter the rest;
 *   F, D   as H0 (the history ends at a0), then the GC16 / nothing. */
typedef struct { int steps, gap, pre, rest; int hist; int hrest[3]; int rrest; int shake; int trips[5]; } melt_cfg;
static const melt_cfg melt_cfg_full = { 11, 10, 256, 85, 0, { 0, 0, 0 }, 0, 0, { 0 } };    /* 2.6 s history, 3.0 s pre, 1 s rest */
static const melt_cfg melt_cfg_test = { 3, 2, 16, 4, 0, { 0, 0, 0 }, 0, 0, { 0 } };
static const melt_cfg melt_cfg_hfull = { 11, 10, 0, 0, 1, { 0, 85, 255 }, 850, 0, { 0 } };  /* rests 0 / 1 s / 3 s, R rests 10 s */
static const melt_cfg melt_cfg_htest = { 3, 2, 0, 0, 1, { 0, 4, 12 }, 20, 0, { 0 } };
/* meltshake: R's rail set-up and rest, then the shake (trips[st] round trips of 2 * A2 frames each), then the melt at a0;
 * F and D keep the melthist H0 history ending at a0 */
static const melt_cfg melt_cfg_sfull = { 11, 10, 0, 0, 1, { 0, 0, 0 }, 850, 1, { 0, 1, 2, 4, 8 } };
static const melt_cfg melt_cfg_stest = { 3, 2, 0, 0, 1, { 0, 0, 0 }, 20, 1, { 0, 1, 2, 3, 4 } };
/* meltstrength: the same, two arms of round trips (trips[0] = 2, trips[1] = 3) */
static const melt_cfg melt_cfg_tfull = { 11, 10, 0, 0, 1, { 0, 0, 0 }, 850, 1, { 2, 3, 0, 0, 0 } };
static const melt_cfg melt_cfg_ttest = { 3, 2, 0, 0, 1, { 0, 0, 0 }, 20, 1, { 2, 3, 0, 0, 0 } };
/* meltrail: 12 white pulses (the hammer's shape: one white frame, one idle) on every pixel, 16 A2 steps of 7 px, a rest of 24 frames (~0.3 s) */
static const melt_cfg melt_cfg_rfull = { 16, 6, 0, 24, 0, { 0, 0, 0 }, 0, 0, { 0 } };
static const melt_cfg melt_cfg_rtest = { 4, 2, 0, 4, 0, { 0, 0, 0 }, 0, 0, { 0 } };
static int mdcpre;                      /* meltrail: the white pulses before the history (2 frames each): 12, the test's 3 */
static const melt_cfg *mcfg = &melt_cfg_full;

enum { MT_M, MT_F, MT_D };        /* arm types */
typedef struct { const char *name; int type, hammer, rset, rk, st, sc, dk; } mkind;     /* dk: the dark-band arm (DK_*, 0 = none); rset: the rail by GC16 instead of A2 steps; rk: the rest (mcfg->hrest); sc: the melt's frame count in halves of x1 (2, 3, 4 = x1, x1.5, x2; 0 = x1) */
static const mkind kinds_melt[] = {
    { "MH", MT_M, 1, 0, 0, -1, 0, 0 }, { "MN", MT_M, 0, 0, 0, -1, 0, 0 }, { "F", MT_F, 1, 0, 0, -1, 0, 0 }, { "D", MT_D, 1, 0, 0, -1, 0, 0 } };
static const mkind kinds_hist[] = {
    { "R", MT_M, 0, 1, 0, -1, 0, 0 }, { "H0", MT_M, 0, 0, 0, -1, 0, 0 }, { "H1", MT_M, 0, 0, 1, -1, 0, 0 }, { "H3", MT_M, 0, 0, 2, -1, 0, 0 },
    { "F", MT_F, 0, 0, 0, -1, 0, 0 }, { "D", MT_D, 0, 0, 0, -1, 0, 0 } };
/* st: the index of the kind's round trips in mcfg->trips (-1: no shake) */
static const mkind kinds_shake[] = {
    { "S0", MT_M, 0, 1, 0, 0, 0, 0 }, { "S1", MT_M, 0, 1, 0, 1, 0, 0 }, { "S2", MT_M, 0, 1, 0, 2, 0, 0 }, { "S4", MT_M, 0, 1, 0, 3, 0, 0 },
    { "S8", MT_M, 0, 1, 0, 4, 0, 0 }, { "F", MT_F, 0, 0, 0, -1, 0, 0 }, { "D", MT_D, 0, 0, 0, -1, 0, 0 } };
static const mkind kinds_strength[] = {
    { "T2x1", MT_M, 0, 1, 0, 0, 2, 0 }, { "T2x15", MT_M, 0, 1, 0, 0, 3, 0 }, { "T2x2", MT_M, 0, 1, 0, 0, 4, 0 },
    { "T3x1", MT_M, 0, 1, 0, 1, 2, 0 }, { "T3x15", MT_M, 0, 1, 0, 1, 3, 0 }, { "T3x2", MT_M, 0, 1, 0, 1, 4, 0 },
    { "F", MT_F, 0, 0, 0, -1, 0, 0 }, { "D", MT_D, 0, 0, 0, -1, 0, 0 } };
/* meltdark: every arm is T3x1 (3 round trips of the GC16 rails' shake, ending at a0; own-curve melt x1 at a0) for the
 * light band (band 0) and differs in the dark bands (DARK_B0 and up) as the dk code says (tables m_dk) */
enum { DK_X2 = 1, DK_BK, DK_SH, DK_G16, DK_G16P, DK_G16B, DK_G16W, DK_BKG, DK_N = 8 };     /* (meltdark2: DK_BK, DK_G16P = DG16 at its own common start, G16B, G16W, BKG) */
#define DARK_B0 1               /* the first dark band (levels 22, 18, 14; band 0 = 26 is light) */
#define DK_RGAP 6               /* meltdark2: the least idle frames of a pixel on its rail before the common GC16 start */
#define DK_GAP 24               /* DG16: idle frames between the longest dark melt and the common GC16 start */
static const mkind kinds_dark[] = {
    { "C", MT_M, 0, 1, 0, 1, 2, 0 }, { "DX2", MT_M, 0, 1, 0, 1, 2, DK_X2 }, { "DBK", MT_M, 0, 1, 0, 1, 2, DK_BK },
    { "DSH", MT_M, 0, 1, 0, 1, 2, DK_SH }, { "DG16", MT_M, 0, 1, 0, 1, 2, DK_G16 },
    { "F", MT_F, 0, 0, 0, -1, 0, 0 }, { "D", MT_D, 0, 0, 0, -1, 0, 0 } };
static const mkind kinds_dark2[] = {
    { "DBK", MT_M, 0, 1, 0, 1, 2, DK_BK }, { "DG16", MT_M, 0, 1, 0, 1, 2, DK_G16P }, { "G16B", MT_M, 0, 1, 0, 1, 2, DK_G16B },
    { "G16W", MT_M, 0, 1, 0, 1, 2, DK_G16W }, { "BKG", MT_M, 0, 1, 0, 1, 2, DK_BKG },
    { "F", MT_F, 0, 0, 0, -1, 0, 0 }, { "D", MT_D, 0, 0, 0, -1, 0, 0 } };
/* meltrail: G is the GC16 (MT_F), the others the run end's cells (kind_rl) */
enum { RL_M = 1, RL_R2, RL_R4, RL_R8, RL_RP4 };
static const mkind kinds_rail[] = {
    { "G", MT_F, 0, 0, 0, -1, 0, 0 }, { "M", MT_M, 0, 0, 0, -1, 0, 0 }, { "R2", MT_M, 0, 0, 0, -1, 0, 0 },
    { "R4", MT_M, 0, 0, 0, -1, 0, 0 }, { "R8", MT_M, 0, 0, 0, -1, 0, 0 }, { "RP4", MT_M, 0, 0, 0, -1, 0, 0 } };
#define MELT_KMAX 8
static const mkind *melt_kinds = kinds_melt;
static int melt_nkind = 4;
static int mrail;                       /* the meltrail suites: their own picture, classes and arms */
static int kind_rl(int kind)            /* meltrail's arm of a kind: RL_M .. RL_RP4, 0 for G */
{
    const char *n = melt_kinds[kind].name;
    return !mrail ? 0 : !strcmp(n, "M") ? RL_M : !strcmp(n, "R2") ? RL_R2 : !strcmp(n, "R4") ? RL_R4 : !strcmp(n, "R8") ? RL_R8 : !strcmp(n, "RP4") ? RL_RP4 : 0;
}
#define MELT_NKIND melt_nkind

/* the kinds and timeline of a suite (light: the pixel maps are melt_select's) */
static void melt_use(const char *suite)
{
    const int hist = !strncmp(suite, "melthist", 8);
    int test = !strcmp(suite, "melttest") || !strcmp(suite, "melthisttest");
    const int strength = !strncmp(suite, "meltstrength", 12), shake = strength || !strncmp(suite, "meltshake", 9);
    const int dark = !strncmp(suite, "meltdark", 8), dark2 = !strncmp(suite, "meltdark2", 9);
    mrail = is_rail(suite);
    mdcpre = !mrail ? 0 : !strcmp(suite, "meltrailtest") ? 3 : 12;
    if (shake) test = !strcmp(suite, "meltshaketest") || !strcmp(suite, "meltstrengthtest");
    if (dark) test = !strcmp(suite, "meltdarktest") || !strcmp(suite, "meltdark2test");
    mcfg = mrail ? (!strcmp(suite, "meltrailtest") ? &melt_cfg_rtest : &melt_cfg_rfull) : strength || dark ? (test ? &melt_cfg_ttest : &melt_cfg_tfull) : shake ? (test ? &melt_cfg_stest : &melt_cfg_sfull) : hist ? (test ? &melt_cfg_htest : &melt_cfg_hfull) : (test ? &melt_cfg_test : &melt_cfg_full);
    melt_kinds = mrail ? kinds_rail : dark2 ? kinds_dark2 : dark ? kinds_dark : strength ? kinds_strength : shake ? kinds_shake : hist ? kinds_hist : kinds_melt;
    melt_nkind = mrail ? 6 : dark ? 7 : strength ? 8 : shake ? 7 : hist ? 6 : 4;
}

static int melt_kind(const char *c)
{
    for (int k = 0; k < MELT_NKIND; k++) if (!strcmp(c, melt_kinds[k].name)) return k;
    return -1;
}

/* the own curves and own_n: epd-melt.h (shared with the engine's EPD_MELT) */
#define cur_from_white epd_cur_from_white
#define cur_from_black epd_cur_from_black
#define NCUR EPD_NCUR
#define MELT_NMAX EPD_MELT_NMAX
#define own_level epd_own_level
#define own_n epd_own_n

static int melt_gray(int level) { return 255 - 17 * (30 - level) / 2; }       /* (g >> 4) * 2 == level */

/* the own-curve frame count n scaled by sc / 2 (sc 2, 3, 4), rounded to nearest (halves up), at least n and at
 * most MELT_NMAX: the end of the own curves (the table's last point, 8 frames; beyond it the curve is only a guess) */
static int melt_scaled(int n, int sc)
{
    int m = (n * sc + 1) / 2;
    if (m < n) m = n;
    return m > MELT_NMAX && n <= MELT_NMAX ? MELT_NMAX : m;
}

/* the tables: [rail][band], rail 1 = white (level 30), 0 = black (level 0) */
/* the pixel classes: the bands 0..MB-1 (greys), and meltrail's black target, white target the scroll touched, white target it did not */
#define RC_BLACK MB
#define RC_WHITE (MB + 1)
#define RC_IDLE (MB + 2)
#define MBX (MB + 3)
#define KC_SHIFT 3                      /* m_band: the class in the low bits, meltrail's RP4 payback class above */
#define KC_N 4
static const int kc_k[KC_N] = { 0, 1, 2, 4 };      /* ... as extra black frames (the ladder of dc_pay_melt 4) */
static seq m_own[3][2][MBX];            /* M: n frames toward the target, x1 / x1.5 / x2 (melt_scaled) */
static seq m_arm[2][MBX];               /* F: the waveform's GC16 rail -> level frames */
static seq m_dk[DK_N][2][MBX];          /* meltdark: the arm of a dark-band pixel by dk - 1 (light bands: m_own x1) */
static seq m_rl[4][2][MBX];             /* meltrail: the run end's cells (epd_melt_table_r) for melt_rail 0 / 2 / 4 / 8: M, R2, R4, R8 */
static seq m_rp[KC_N][2][MBX];          /* ... RP4: R4's with kc_k extra black frames where the cell pays (epd_melt_pay_cell) */
static int m_rnet[2][MBX], m_rpay[2][MBX];      /* R4's cell: its net drive (white-ward positive), whether it pays */
static int dk_g0;                       /* DG16: the common start of the GC16 (frames after a0) */
static int dk2_g0;                      /* meltdark2: the same for every GC16 arm there (>= dk_g0, so DG16 stays meltdark's unless a long A2 forces more) */
static seq m_rset[2];                   /* R: the GC16 white -> the rail (0 black, 1 white) */
static seq mm_bar_src[16][2];           /* meltmatch: the GC16's rail -> a level (by level / 2), the bar's drive */
static int melt_g;                      /* the GC16's length in frames */
static int melt_ok;

/* the frames of GC16 for rail -> band level */
static int melt_class_level(int b) { return b < MB ? melt_lvl[b] : b == RC_BLACK ? 0 : 30; }
static void melt_tab(const uint8_t *fr, int nf, seq tab[2][MBX])
{
    for (int rail = 0; rail < 2; rail++)
        for (int b = 0; b < RC_IDLE; b++) {
            tab[rail][b].n = 0;
            for (int k = 0; k < nf; k++) put(&tab[rail][b], fr[k * 1024 + (melt_class_level(b) << 5 | (rail ? 30 : 0))] & 3, 1);
        }
}

/* the waveform's tables: F = GC16 (the device's grey modes 3, 4, 5 equal it for these moves: docs/epdlab.md).
 * 0, or -1 if the waveform lacks GC16. */
static int melt_load(const epd_wbf *w, int temp)
{
    melt_ok = 0;
    for (int rail = 0; rail < 2; rail++)
        for (int b = 0; b < MB; b++) {
            for (int k = 0; k < 3; k++) {
                m_own[k][rail][b].n = 0;
                put(&m_own[k][rail][b], rail ? 1 : 2, melt_scaled(own_n(rail, melt_lvl[b]), k + 2));
            }
        }
    uint8_t *g;
    int ng = epd_wbf_frames(w, EPD_GC16, temp, &g);
    if (ng <= 0) return -1;
    melt_tab(g, ng, m_arm);
    melt_g = ng;
    for (int x = 1; x < 15; x++)
        for (int rail = 0; rail < 2; rail++) {
            mm_bar_src[x][rail].n = 0;
            for (int k = 0; k < ng; k++) put(&mm_bar_src[x][rail], g[k * 1024 + ((x * 2) << 5 | (rail ? 30 : 0))] & 3, 1);
        }
    for (int rail = 0; rail < 2; rail++) {
        m_rset[rail].n = 0;
        for (int k = 0; k < ng; k++) put(&m_rset[rail], g[k * 1024 + ((rail ? 30 : 0) << 5 | 30)] & 3, 1);
    }
    /* meltdark: after the x1 melt of each pixel (from a0), by dk code */
    for (int rail = 0; rail < 2; rail++)
        for (int b = 0; b < MB; b++) {
            const int n1 = own_n(rail, melt_lvl[b]), dark = b >= DARK_B0;
            for (int k = 0; k < DK_N; k++) {
                seq *q = &m_dk[k][rail][b];
                q->n = 0;
                if (!dark) { cat(q, &m_own[0][rail][b]); continue; }
                switch (k + 1) {
                case DK_X2: put(q, rail ? 1 : 2, melt_scaled(n1, 4)); break;
                case DK_BK:     /* a white pixel to black first (A2 uncut), then up from black: the black rail's own count */
                    if (rail) cat(q, &a2_w2b);
                    put(q, 2, own_n(0, melt_lvl[b]));
                    break;
                case DK_SH:     /* two more round trips (to the opposite rail and back), then the melt */
                    for (int t = 0; t < 2; t++) { cat(q, rail ? &a2_w2b : &a2_b2w); cat(q, rail ? &a2_b2w : &a2_w2b); }
                    put(q, rail ? 1 : 2, n1);
                    break;
                case DK_G16: put(q, rail ? 1 : 2, n1); break;       /* (the GC16 is appended below) */
                }
            }
        }
    dk_g0 = 0;
    for (int rail = 0; rail < 2; rail++)
        for (int b = DARK_B0; b < MB; b++) if (m_dk[DK_G16 - 1][rail][b].n > dk_g0) dk_g0 = m_dk[DK_G16 - 1][rail][b].n;
    dk_g0 += DK_GAP;
    for (int rail = 0; rail < 2; rail++)
        for (int b = DARK_B0; b < MB; b++) {
            seq *q = &m_dk[DK_G16 - 1][rail][b];
            put(q, 0, dk_g0 - q->n);
            for (int k = 0; k < ng; k++) put(q, g[k * 1024 + (melt_lvl[b] << 5 | melt_lvl[b])] & 3, 1);
        }
    /* meltdark2: the GC16 arms, all starting at one frame dk2_g0 */
    {
        int pre = 0;
        for (int rail = 0; rail < 2; rail++)
            for (int b = DARK_B0; b < MB; b++) {
                const int n1 = own_n(rail, melt_lvl[b]);
                if (n1 + a2_w2b.n > pre) pre = n1 + a2_w2b.n;
                if (n1 + a2_b2w.n > pre) pre = n1 + a2_b2w.n;
            }
        dk2_g0 = dk_g0 > pre + DK_RGAP ? dk_g0 : pre + DK_RGAP;
    }
    for (int rail = 0; rail < 2; rail++)
        for (int b = 0; b < MB; b++) {
            const int n1 = own_n(rail, melt_lvl[b]), dark = b >= DARK_B0;
            for (int k = DK_G16P; k <= DK_BKG; k++) {
                seq *q = &m_dk[k - 1][rail][b];
                q->n = 0;
                if (!dark) { cat(q, &m_own[0][rail][b]); continue; }
                const int from = k == DK_G16W ? 30 : k == DK_G16P ? melt_lvl[b] : 0;      /* the GC16's start level: the rail, or DG16's own level */
                if (k != DK_BKG) put(q, rail ? 1 : 2, n1);
                if (k == DK_G16B || (k == DK_BKG && rail)) cat(q, &a2_w2b);            /* A2 (uncut) to the black rail */
                if (k == DK_G16W) cat(q, &a2_b2w);                                     /* ... or the white rail */
                put(q, 0, dk2_g0 - q->n);
                for (int j = 0; j < ng; j++) put(q, g[j * 1024 + (melt_lvl[b] << 5 | from)] & 3, 1);
            }
        }
    /* meltrail: the cells of the engine's own table (epd-melt.h), per melt_rail; RP4: R4 with the payback inserted */
    {
        uint8_t *a2f;
        const int na = epd_wbf_frames(w, EPD_A2, temp, &a2f);
        if (na <= 0) { free(g); return -1; }
        static const int rns[4] = { 0, 2, 4, 8 };
        for (int v = 0; v < 4; v++) {
            int nm;
            uint8_t *tab = epd_melt_table_r(g, ng, a2f, na, rns[v], 1, &nm);
            if (!tab) { free(g); free(a2f); return -1; }
            for (int rail = 0; rail < 2; rail++)
                for (int c = 0; c < RC_IDLE; c++) {
                    seq *q = &m_rl[v][rail][c];
                    q->n = 0;
                    for (int k = 0; k < nm; k++) put(q, tab[k * 1024 + (melt_class_level(c) << 5 | (rail ? 30 : 0))] & 3, 1);
                    while (q->n && !q->ph[q->n - 1]) q->n--;
                    if (v == 2) {
                        int net = 0, ins;
                        for (int k = 0; k < q->n; k++) net += (q->ph[k] == 2) - (q->ph[k] == 1);
                        m_rnet[rail][c] = net;
                        m_rpay[rail][c] = epd_melt_pay_cell(melt_class_level(c), rail ? 30 : 0, na, 4, 1, &ins);
                        for (int kc = 0; kc < KC_N; kc++) {
                            seq *r = &m_rp[kc][rail][c];
                            r->n = 0;
                            for (int k = 0; k < q->n; k++) { if (m_rpay[rail][c] && k == ins) put(r, 1, kc_k[kc]); put(r, q->ph[k], 1); }
                        }
                    }
                }
            free(tab);
        }
        free(a2f);
    }
    free(g);
    melt_ok = 1;
    return 0;
}

/* the pixel maps of the cell (cell-relative, the same in every cell): the dither's rail per history step */
static uint16_t m_hist[CELL * CELL];
static uint8_t m_band[CELL * CELL];
static int16_t m_dc[CELL * CELL];     /* meltrail: the pixel's DC record when the arm starts (the white pulses and the A2 history's net drive; the cell's own drive not yet) */

/* meltrail's picture (cell-relative; the view's x is ly, its y is CELL - 1 - lx): lines of black text, 10 px a line, a
 * white, a light grey (26) and a dark grey (22) area; the scroll moves the text 7 px a step, the dither stays */
#define RAIL_DY 7
static const int rail_bg[3] = { 30, 26, 22 };
static int rail_ink(int vx, int vy, int sh)
{
    int yy = vy + sh, line = yy / 10, row = yy % 10, c = vx / 3;
    return row >= 2 && row <= 7 && (((c * 7 + line * 13) ^ c) % 3) != 0;
}
static int net_of_seq(const seq *q) { int n = 0; for (int i = 0; i < q->n; i++) n += (q->ph[i] == 2) - (q->ph[i] == 1); return n; }

static void melt_rail_maps(void)
{
    const int S = mcfg->steps;
    const int nw2b = net_of_seq(&a2_w2b), nb2w = net_of_seq(&a2_b2w);
    for (int ly = 0; ly < CELL; ly++)
        for (int lx = 0; lx < CELL; lx++) {
            const int vx = ly, vy = CELL - 1 - lx, area = vy * 3 / CELL, idx = ly * CELL + lx;
            const int rank = epd_dither_rank(lx, ly, EPD_DITHER_BLUE) * 255 >> 12;
            int h = 0, dc = mdcpre;
            for (int st = 0; st < S; st++) {
                const int bit = rail_ink(vx, vy, (S - 1 - st) * RAIL_DY) ? 0 : area == 0 ? 1 : melt_gray(rail_bg[area]) > rank;
                const int prev = st ? h >> (st - 1) & 1 : 1;
                dc += prev == bit ? 0 : bit ? nb2w : nw2b;
                h |= bit << st;
            }
            const int cls = rail_ink(vx, vy, 0) ? RC_BLACK : area == 0 ? (h == (1 << S) - 1 ? RC_IDLE : RC_WHITE) : area - 1;
            const int rail = h >> (S - 1) & 1;
            int kc = 0;
            if (cls != RC_IDLE && m_rpay[rail][cls]) {
                const int k = epd_melt_pay_class(dc + m_rnet[rail][cls], 4);
                kc = k >= 4 ? 3 : k;       /* (the ladder 1, 2, 4: kc_k) */
            }
            m_hist[idx] = (uint16_t)h;
            m_band[idx] = (uint8_t)(cls | kc << KC_SHIFT);
            m_dc[idx] = (int16_t)dc;
        }
}

static void melt_maps(void)
{
    const int S = mcfg->steps;
    if (mrail) { melt_rail_maps(); return; }
    for (int ly = 0; ly < CELL; ly++)
        for (int lx = 0; lx < CELL; lx++) {
            int band = (CELL - 1 - lx) / MELT_BAND, g = melt_gray(melt_lvl[band]), h = 0;
            for (int s = 0; s < S; s++) {
                int t = epd_dither_rank(lx + (S - 1 - s) * MELT_DX, ly, EPD_DITHER_BLUE) * 255 >> 12;
                h |= (g > t) << s;
            }
            m_hist[ly * CELL + lx] = (uint16_t)h;
            m_band[ly * CELL + lx] = (uint8_t)band;
        }
}

/* the timeline (frames) */
static int melt_period(void) { return a2_b2w.n + mcfg->gap; }
static int melt_hist_end(void) { return mcfg->steps * melt_period(); }
static int melt_pre_end(void) { return melt_hist_end() + mcfg->pre; }
static int melt_arm0(void)
{
    if (!mcfg->hist) return 2 * mdcpre + melt_pre_end() + mcfg->rest;
    int a = melt_g + mcfg->rrest, b = melt_hist_end() + mcfg->hrest[2];      /* (R's rest, or the longest history + rest) */
    if (mcfg->shake) {          /* (R's rest, then the longest shake) */
        int t = 0;
        for (int i = 0; i < 5; i++) if (mcfg->trips[i] > t) t = mcfg->trips[i];
        a += 2 * a2_b2w.n * t;
    }
    return a > b ? a : b;
}
/* the history's first frame, and the frame its rail is set (the history's end; R: the GC16's end) */
static int melt_hs(int kind) { return mcfg->hist ? melt_arm0() - mcfg->hrest[melt_kinds[kind].rk] - melt_hist_end() : 2 * mdcpre; }
static int melt_he(int kind) { return melt_kinds[kind].rset ? melt_g : melt_hs(kind) + melt_hist_end(); }

/* band: the pixel's class, meltrail's payback class above (m_band) */
static const seq *melt_armseq(int kind, int rail, int band)
{
    const int cls = band & ((1 << KC_SHIFT) - 1), kc = band >> KC_SHIFT;
    if (cls >= MBX || kc >= KC_N) return NULL;
    if (cls == RC_IDLE) return NULL;                    /* (a white pixel the scroll never touched: no arm drives it) */
    switch (melt_kinds[kind].type) {
    case MT_M:
        if (kind_rl(kind) == RL_RP4) return &m_rp[kc][rail][cls];
        if (kind_rl(kind)) return &m_rl[kind_rl(kind) - RL_M][rail][cls];
        if (cls >= MB) return NULL;
        if (melt_kinds[kind].dk) return &m_dk[melt_kinds[kind].dk - 1][rail][cls];
        return &m_own[(melt_kinds[kind].sc ? melt_kinds[kind].sc : 2) - 2][rail][cls];
    case MT_F: return &m_arm[rail][cls];
    }
    return NULL;
}

/* the round trips of a kind's shake (0: none) */
static int melt_trips(int kind) { return mcfg->shake && melt_kinds[kind].st >= 0 ? mcfg->trips[melt_kinds[kind].st] : 0; }
/* the first frame of its shake (a0 for none): the shakes of all arms end at a0 */
static int melt_shake0(int kind) { return melt_arm0() - 2 * a2_b2w.n * melt_trips(kind); }

/* after the rail is set a pixel's phase depends only on its final rail and its band */
static int melt_ph_rb(int kind, int rail, int band, int f)
{
    const int he = melt_he(kind), a0 = melt_arm0();
    if (f < a0 && f >= melt_shake0(kind)) {     /* the shake: to the opposite rail (A2) and back, per trip: net drive 0 */
        const int n = a2_b2w.n, j = (f - melt_shake0(kind)) % (2 * n);
        const seq *there = rail ? &a2_w2b : &a2_b2w, *back = rail ? &a2_b2w : &a2_w2b;
        return j < n ? there->ph[j] : back->ph[j - n];
    }
    if (f < a0) return melt_kinds[kind].hammer && f >= he && f - he < mcfg->pre && (f - he) % MELT_HAMMER == 0 ? (rail ? 2 : 1) : 0;
    const seq *s = melt_armseq(kind, rail, band);
    return s && f - a0 < s->n ? s->ph[f - a0] : 0;
}

/* the phase of pixel idx (ly * CELL + lx) of a cell of this kind at frame f */
static int melt_ph(int kind, int idx, int f)
{
    const int S = mcfg->steps, per = melt_period();
    const int h = m_hist[idx], rail = h >> (S - 1) & 1;
    if (melt_kinds[kind].rset && f < melt_g) return f >= 0 ? m_rset[rail].ph[f] : 0;
    if (f >= melt_he(kind)) return melt_ph_rb(kind, rail, m_band[idx], f);
    if (mdcpre && f >= 0 && f < 2 * mdcpre) return f % 2 == 0 ? 2 : 0;      /* (meltrail: the white-ward drive, every pixel) */
    f -= melt_hs(kind);
    if (f < 0) return 0;
    int s = f / per, o = f % per;
    if (o >= a2_b2w.n) return 0;
    int prev = s ? h >> (s - 1) & 1 : 1, now = h >> s & 1;      /* (step 0 starts from the calibrated white) */
    return prev == now ? 0 : now ? a2_b2w.ph[o] : a2_w2b.ph[o];
}

/* the cell's words (CELL rows of CW 16-bit words, pixel x at shift 14 - 2 * (x % 8)) of a frame; 0 if it drives nothing */
static int melt_image(int kind, int f, uint16_t *img)
{
    int any = 0;
    memset(img, 0, (size_t)CELL * CW * sizeof *img);
    if (!melt_kinds[kind].rset && f < melt_hs(kind) && !mdcpre) return 0;
    if (f >= melt_he(kind)) {                   /* (the 8 classes of rail and band: a table lookup per pixel) */
        int p8[2 * 32], some = 0;
        for (int rail = 0; rail < 2; rail++)
            for (int b = 0; b < 32; b++) some |= p8[rail * 32 + b] = melt_ph_rb(kind, rail, b, f);
        if (!some) return 0;
        const int top = mcfg->steps - 1;
        for (int ly = 0; ly < CELL; ly++)
            for (int lx = 0; lx < CELL; lx++) {
                int idx = ly * CELL + lx, ph = p8[(m_hist[idx] >> top & 1) * 32 + m_band[idx]];
                if (ph) img[ly * CW + lx / 8] |= (uint16_t)(ph << (14 - 2 * (lx % 8)));
            }
        return 1;
    }
    for (int ly = 0; ly < CELL; ly++)
        for (int lx = 0; lx < CELL; lx++) {
            int ph = melt_ph(kind, ly * CELL + lx, f);
            if (ph) { img[ly * CW + lx / 8] |= (uint16_t)(ph << (14 - 2 * (lx % 8))); any = 1; }
        }
    return any;
}

/* the longest arm program, the last frame + 1 of a run */
static int melt_len(void)
{
    int m = 0;
    for (int k = 0; k < MELT_NKIND; k++)
        for (int rail = 0; rail < 2; rail++)
            for (int b = 0; b < 32; b++) { const seq *s = melt_armseq(k, rail, b); if (s && s->n > m) m = s->n; }
    return melt_arm0() + m;
}

static int compile_melt(const char *suite, const char *c, seq *s)
{
    s->n = 0;
    if (!strcmp(c, "-")) return 0;
    melt_use(suite);
    const int dk = melt_ok && melt_kind(c) >= 0 ? melt_kinds[melt_kind(c)].dk : 0;
    if (dk == DK_G16 || (dk >= DK_G16P && dk <= DK_BKG)) {     /* (a GC16 pass that drove nothing would make the arm = C, or the rail arms = their rail drive) */
        const int g0 = dk == DK_G16 ? dk_g0 : dk2_g0;
        int any = 0;
        for (int rail = 0; rail < 2; rail++)
            for (int b = DARK_B0; b < MB; b++)
                for (int k = g0; k < m_dk[dk - 1][rail][b].n; k++) any |= m_dk[dk - 1][rail][b].ph[k] != 0;
        if (!any) return -1;
    }
    return melt_ok && a2_b2w.n > 0 && a2_b2w.n == a2_w2b.n && melt_kind(c) >= 0 ? 0 : -1;
}

static void melt_select(const char *suite) { melt_use(suite); melt_maps(); }

/* the judging question of a suite (the start's and the key's wording) */
static const char *judge_ask(const char *suite)
{
    if (is_dcleak(suite))
        return "rank the cells by how strong a patch each shows against the cells around it, strongest first, named after the time: `judge mid LABEL...` for the left halves (the mid grey), `judge light LABEL...` for the right halves (the light grey); a cell not named shows no patch";
    if (is_mm(suite))
        return "per target row (the level at its left) the candidate number under the cells whose grey is closest to the bar above it: `judge t22 c3 t18 c5 ...` (c0: none of them; a row not named is not judged)";
    if (is_rail(suite))
        return "the labels whose cells show a ghost of the scrolled text, a flash of the white or black areas, or two systems at once (the greys and the black/white behaving differently); a ranking from the calmest cell down helps";
    if (!strncmp(suite, "meltstrength", 12) || !strncmp(suite, "meltdark", 8))
        return "rank the cells from best to worst and say per cell how the dark bands look (a ranking beats marks; judge may still list the cells with a visible dither pattern in the dark bands)";
    return is_melt(suite) ? "the labels whose cells show visible dither texture, or look clearly different in tone from the smooth cells"
                          : "the labels that look different from the white around them, greyer or lighter";
}

static int compile(const char *c, seq *s)
{
    s->n = 0;
    int n;
    if (!strcmp(c, "-")) return 0;
    if (!strcmp(c, "C")) return 0;
    if (sscanf(c, "W%d", &n) == 1 && n > 0) { put(s, 2, n); return 0; }
    if (sscanf(c, "I%d", &n) == 1 && n > 0) { for (int i = 0; i < n; i++) { put(s, 2, 1); put(s, 0, 7); } return 0; }
    if (sscanf(c, "N%d", &n) == 1 && n > 0) { for (int i = 0; i < n; i++) { put(s, 1, 1); put(s, 2, 1); put(s, 0, 6); } return 0; }
    /* topup: R<b>[T<t>][B<c>], Y<n>[T<t>][B<c>] (moves GAP2 apart); heal:
     * [S | W<k> | I<k>] before the B (then GAP2 idle) */
    if (c[0] == 'R' || c[0] == 'Y') {
        char *e;
        int v = (int)strtol(c + 1, &e, 10), t = 0, b = 0, hk = 0;
        char h = 0;
        if (v <= 0) return -1;
        if (*e == 'T') t = (int)strtol(e + 1, &e, 10);
        if (*e == 'S') h = *e++;
        else if (*e == 'W' || *e == 'I') { h = *e; hk = (int)strtol(e + 1, &e, 10); if (hk <= 0) return -1; }
        if (*e == 'B') b = (int)strtol(e + 1, &e, 10);
        if (*e || t < 0 || b < 0) return -1;
        for (int i = 0; i < (c[0] == 'R' ? 1 : v); i++) {
            int d = c[0] == 'R' ? v : 4;
            put(s, 1, d); put(s, 0, GAP2); put(s, 2, d + t); put(s, 0, GAP2);
        }
        if (h == 'S') { if (!gc16_w2w.n) return -1; cat(s, &gc16_w2w); put(s, 0, GAP2); }
        if (h == 'W') { put(s, 2, hk); put(s, 0, GAP2); }
        if (h == 'I') { put(s, 0, 170); for (int i = 0; i < hk; i++) { put(s, 2, 1); put(s, 0, 7); } put(s, 0, GAP2 - 7 > 0 ? GAP2 - 7 : 0); }
        put(s, 1, b);
        return 0;
    }
    /* grey2 (before grey's B/H: "B4L2" would read as B4): moves GAP2 apart */
    int m, k;
    if (sscanf(c, "B%dL%d", &n, &m) == 2 && n > 0 && m > 0) { put(s, 1, n); put(s, 0, GAP2); put(s, 2, m); return 0; }
    if (sscanf(c, "B%dD%d", &n, &m) == 2 && n > 0 && m > 0) { put(s, 1, n); put(s, 0, GAP2); put(s, 1, m); return 0; }
    if (sscanf(c, "Z%d", &n) == 1 && n > 0) {
        put(s, 1, 4);
        for (int i = 0; i < n; i++) { put(s, 0, GAP2); put(s, 2, 2); put(s, 0, GAP2); put(s, 1, 2); }
        return 0;
    }
    if (sscanf(c, "NP%d", &n) == 1 && n > 0) { for (int i = 0; i < n; i++) { put(s, 1, 1); put(s, 2, 1); } return 0; }
    if (sscanf(c, "P%d", &n) == 1 && n > 0) { for (int i = 0; i < n; i++) { if (i) put(s, 0, 1); put(s, 1, 1); } return 0; }
    if (sscanf(c, "HT%d", &k) == 1 && k > 0) { cat(s, &a2_w2b); put(s, 0, 85); cat(s, &a2_b2w); put(s, 0, k); put(s, 1, 2); return 0; }
    if (sscanf(c, "CYB%d", &n) == 1 && n > 0) {
        for (int i = 0; i < n; i++) { put(s, 1, 4); put(s, 0, GAP2); put(s, 2, 4); put(s, 0, GAP2); }
        put(s, 1, 4);
        return 0;
    }
    if (sscanf(c, "CY%d", &n) == 1 && n > 0) {
        for (int i = 0; i < n; i++) { put(s, 1, 4); put(s, 0, GAP2); put(s, 2, 4); put(s, 0, GAP2); }
        return 0;
    }
    /* grey: a pixel stopped partway */
    if (!strcmp(c, "BL")) { cat(s, &a2_w2b); return 0; }
    if (sscanf(c, "B%d", &n) == 1 && n > 0) { put(s, 1, n); return 0; }
    if (sscanf(c, "K%d", &n) == 1 && n > 0) { cat(s, &a2_w2b); put(s, 0, 85); put(s, 2, n); return 0; }
    if (sscanf(c, "H%d", &n) == 1 && n > 0) { cat(s, &a2_w2b); put(s, 0, 85); cat(s, &a2_b2w); put(s, 0, 24); put(s, 1, n); return 0; }
    if (c[0] != 'A') return -1;
    cat(s, &a2_w2b); put(s, 0, 85); cat(s, &a2_b2w);   /* an arrival: 1 s black */
    if (!c[1]) return 0;
    if (sscanf(c, "AW%d", &n) == 1 && n > 0) { put(s, 2, n); return 0; }
    if (sscanf(c, "AG%d", &n) == 1 && n > 0) { put(s, 0, 24); put(s, 2, n); return 0; }
    if (sscanf(c, "AI%d", &n) == 1 && n > 0) { for (int i = 0; i < n; i++) { put(s, 0, 7); put(s, 2, 1); } return 0; }
    if (sscanf(c, "AN%d", &n) == 1 && n > 0) { for (int i = 0; i < n; i++) { put(s, 0, 6); put(s, 1, 1); put(s, 2, 1); } return 0; }
    return -1;
}

static int is_dc(const char *suite) { return !strcmp(suite, "dc") || !strcmp(suite, "dctest"); }
static int compile_suite(const char *suite, const char *c, seq *s)
{
    return is_dcleak(suite) ? (dcl_set(suite), compile_dcleak(c, s, 0)) : is_dc(suite) ? compile_dc(c, s) : is_melt(suite) ? compile_melt(suite, c, s) : compile(c, s);
}

/* ---- geometry ----------------------------------------------------------------- */

/* the cell's view rect and its panel rect (ccw: panel x = PW - 1 - view y, panel y = view x) */
static void cell_view(int i, int *vx, int *vy) { *vx = COL0 + i / NROW * COLP; *vy = ROW0 + i % NROW * ROWP; }
static epd_rect cell_panel(int i)
{
    int vx, vy;
    cell_view(i, &vx, &vy);
    return (epd_rect){ PW - (vy + CELL), vx, CELL, CELL };
}

/* 5x7 glyphs for the labels */
static const struct { char c; uint8_t row[7]; } gl[] = {
    { 'A', { 0x0e, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11 } }, { 'B', { 0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e } },
    { 'C', { 0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e } }, { 'D', { 0x1e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1e } },
    { 'E', { 0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f } }, { '1', { 0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e } },
    { '2', { 0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f } }, { '3', { 0x1f, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0e } },
    { '4', { 0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02 } }, { '5', { 0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e } },
    { '6', { 0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e } }, { '7', { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 } },
    { '0', { 0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e } }, { '8', { 0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e } },
    { '9', { 0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c } },
};

static int glyph_ink(char c, int gx, int gy)
{
    for (unsigned k = 0; k < sizeof gl / sizeof *gl; k++)
        if (gl[k].c == c) return (gl[k].row[gy] >> (4 - gx)) & 1;
    return 0;
}

/* the photo marks (view coords, epdlab-photo.py has the same numbers): the
 * corner squares and the GC16 grey strip (16 levels, white left) */
#define FID 32
static const int fid_xy[4][2] = { { 4, 4 }, { VW - 4 - FID, 4 }, { 4, 1780 }, { VW - 4 - FID, 1780 } };
#define STRIP_X 120
#define STRIP_Y 1824
#define STRIP_W 72
#define STRIP_H 40

static void view_fill(uint8_t *g, int vx, int vy, int w, int h, uint8_t v)
{
    for (int y = vy; y < vy + h; y++)
        for (int x = vx; x < vx + w; x++) {
            int px = PW - 1 - y, py = x;
            if (px >= 0 && px < PW && py >= 0 && py < PH) g[(size_t)py * PW + px] = v;
        }
}

static void mm_labels(uint8_t *g, const plan *p);
/* the label image (panel order): white, black labels 24 px below each cell,
 * the photo marks */
static void label_image(uint8_t *g, const plan *p)
{
    memset(g, 255, (size_t)PW * PH);
    for (int k = 0; k < 4; k++) view_fill(g, fid_xy[k][0], fid_xy[k][1], FID, FID, 0);
    for (int k = 0; k < 16; k++) view_fill(g, STRIP_X + k * STRIP_W, STRIP_Y, STRIP_W, STRIP_H, (uint8_t)(255 - 17 * k));
    const int sc = 3;
    if (p && is_mm(p->suite)) { mm_labels(g, p); return; }
    for (int i = 0; i < NCELL; i++) {
        char l[3];
        if (p && !strcmp(p->cond[i], "-")) continue;      /* (an empty cell: no label) */
        label(i, l);
        int vx, vy;
        cell_view(i, &vx, &vy);
        int tx = vx + CELL / 2 - (2 * 6 * sc - sc) / 2, ty = vy + CELL + 24;
        for (int y = 0; y < 7 * sc; y++)
            for (int x = 0; x < 2 * 6 * sc; x++) {
                int ch = x / (6 * sc), gx = x % (6 * sc) / sc;
                if (gx >= 5 || !glyph_ink(l[ch], gx, y / sc)) continue;
                int px = PW - 1 - (ty + y), py = tx + x;
                if (px >= 0 && px < PW && py >= 0 && py < PH) g[(size_t)py * PW + px] = 0;
            }
    }
}

/* ---- the meltmatch suite ------------------------------------------------------ */

/* The picture: mm_nr blocks down the view, one per target level (mm_lvl), each MM_BLW px wide (view x from MM_X0) and
 * MM_BLH high: the reference bar on top (MM_BAR px, the whole width), directly under it the candidate cells (MM_CELL
 * px square, MM_PITCH apart, the first n of the row). Every pixel of the bar and of the cells is the dithered picture of
 * the row's level (epd-dither.h, blue noise, the daemon's default; block coordinates mod 64, a cell's own: the same
 * pixels in every cell). The program, all rows in parallel frame by frame, is meltrail's preamble without the text:
 *   pre      MM_PRE isolated white pulses on every pixel (one white frame, one idle: the hammer's shape);
 *   history  MM_STEPS A2 drives, one per period (the A2's length + MM_GAP idle frames): step 0 from the calibrated
 *            white to the dither, every next step the pattern shifted MELT_DX px (a scroll's A2 steps), ending on the
 *            unshifted pattern: every pixel on its rail;
 *   rest     MM_REST idle frames (~0.3 s);
 *   arm      at the same frame for every cell and bar: the bar the waveform's GC16 rail -> level, a cell its
 *            candidate's sequence. From the pixel's rail: a dark row's cell from black the sequence, from white the
 *            panel's uncut A2 to black (the DBK step) and then the sequence; a light row's cell from white the
 *            sequence, from black today's count of white frames (the table of the engine, epd_melt_seq_of). */
#define MM_CELL mm_cell                 /* (variables, per suite: mm_use) */
#define MM_PITCH mm_pitch
#define MM_YP mm_yp
#define MM_BAR 48
#define MM_BLH (MM_BAR + MM_CELL)
#define MM_BLW (7 * MM_PITCH + MM_CELL)
#define MM_WPL (MM_BLH / 8)             /* words per line of a block (a line: one view x) */
#define MM_NW ((size_t)MM_BLW * MM_WPL)
#define MM_NWMAX ((size_t)(7 * 152 + 144) * ((48 + 144) / 8))      /* the biggest block: for the arrays */
#define MM_X0 148
#define MM_Y0 8                         /* (MM_YP, the rows' pitch: a multiple of 8: panel x = PW - view y) */
typedef struct { int steps, gap, rest, pre; } mm_cfg;
static const mm_cfg mm_cfg_full = { 16, 6, 24, 12 }, mm_cfg_test = { 4, 2, 4, 3 };
static struct {
    mm_cfg c;
    int per, a0, len;                   /* the history's period, the arm's first frame, the run's length (frames) */
    int n[MM_NROWMAX];                     /* candidates per row */
    uint16_t *mem[MM_NROWMAX];             /* the pixels in use (field mask 3), one word per MM_WPL words of a line */
    uint16_t *rail[MM_NROWMAX];            /* [step][..]: the pixels on the white rail after the step */
    int nrail;                          /* steps allocated */
    seq arm[MM_NROWMAX][MM_CMAX + 1][2];   /* [row][position, MM_CMAX = the bar][rail of the pixel when the arm starts] */
    mm_cand cand[MM_NROWMAX][MM_CMAX];     /* the row's candidates (by candidate index; the plan says where each stands) */
    int perm[MM_NROWMAX][MM_CMAX];
} mm;

static void mm_view(int row, int *vx, int *vy) { *vx = MM_X0; *vy = MM_Y0 + row * MM_YP; }
static epd_rect mm_panel(int row)       /* the block's panel rect: x = PW - (view y + MM_BLH), y = view x */
{
    int vx, vy;
    mm_view(row, &vx, &vy);
    return (epd_rect){ PW - (vy + MM_BLH), vx, MM_BLH, MM_BLW };
}
/* the pixel (ly: view x offset, lx: panel x offset) of a block: -1 outside, 0 the bar, 1 + k the candidate position k */
static int mm_region(int row, int ly, int lx)
{
    if (lx >= MM_CELL) return 0;
    const int k = ly / MM_PITCH;
    return ly % MM_PITCH < MM_CELL && k < mm.n[row] ? 1 + k : -1;
}
static int mm_bit(int row, int ly, int lx, int s)       /* the dither's rail (1 white) of a pixel after history step s */
{
    const int rank = epd_dither_rank(lx % MM_CELL + (mm.c.steps - 1 - s) * MELT_DX, ly % MM_PITCH, EPD_DITHER_BLUE) * 255 >> 12;
    return melt_gray(mm_lvl[row]) > rank;
}
static uint16_t mm_p(int ph) { return ph == 1 ? 0x5555 : ph == 2 ? 0xAAAA : 0; }
static int mm_ph(const seq *q, int o) { return o >= 0 && o < q->n ? q->ph[o] : 0; }

static void mm_free(void)
{
    for (int r = 0; r < mm_nr; r++) { free(mm.mem[r]); free(mm.rail[r]); mm.mem[r] = mm.rail[r] = NULL; }
}

/* the picture's maps and the arms of a plan; 0, or -1 (no memory, or the waveform's tables are not loaded) */
static int mm_compile(const plan *p)
{
    mm_use(p->suite);
    if (!melt_ok || a2_b2w.n <= 0 || a2_b2w.n != a2_w2b.n) return -1;
    mm_free();
    mm.c = strstr(p->suite, "test") ? mm_cfg_test : mm_cfg_full;
    mm.per = a2_b2w.n + mm.c.gap;
    mm.a0 = 2 * mm.c.pre + mm.c.steps * mm.per + mm.c.rest;
    mm.len = 0;
    for (int r = 0; r < mm_nr; r++) {
        const int lv = mm_lvl[r], rl = mm_rail(lv);
        mm.n[r] = p->mm_n[r];
        if (mm_cands(lv, mm.cand[r], MM_CMAX) != mm.n[r]) return -1;
        memcpy(mm.perm[r], p->mm_perm[r], sizeof mm.perm[r]);
        mm.mem[r] = calloc(MM_NW, sizeof(uint16_t));
        mm.rail[r] = calloc(MM_NW * (size_t)mm.c.steps, sizeof(uint16_t));
        if (!mm.mem[r] || !mm.rail[r]) { mm_free(); return -1; }
        for (int ly = 0; ly < MM_BLW; ly++)
            for (int lx = 0; lx < MM_BLH; lx++) {
                if (mm_region(r, ly, lx) < 0) continue;
                const size_t i = (size_t)ly * MM_WPL + lx / 8;
                const uint16_t m = (uint16_t)(3 << (14 - 2 * (lx % 8)));
                mm.mem[r][i] |= m;
                for (int st = 0; st < mm.c.steps; st++) if (mm_bit(r, ly, lx, st)) mm.rail[r][(size_t)st * MM_NW + i] |= m;
            }
        for (int rail = 0; rail < 2; rail++) {
            seq *q = &mm.arm[r][MM_CMAX][rail];     /* the bar: the GC16 */
            q->n = 0;
            cat(q, &mm_bar_src[lv >> 1][rail]);
            if (q->n > mm.len) mm.len = q->n;
        }
        for (int pos = 0; pos < mm.n[r]; pos++) {
            seq t = { 0 };
            for (const char *c = mm.cand[r][mm.perm[r][pos]].s; *c; c++) put(&t, *c == 'W' ? 2 : *c == 'B' ? 1 : 0, 1);
            for (int rail = 0; rail < 2; rail++) {
                seq *q = &mm.arm[r][pos][rail];
                q->n = 0;
                if (!rl) { if (rail) cat(q, &a2_w2b); cat(q, &t); }     /* dark: from black the sequence, from white the A2 to black first */
                else if (rail) cat(q, &t);                              /* light: from white the sequence, from black today's count */
                else { uint8_t def[EPD_MELT_SEQMAX]; const int nd = epd_melt_seq_of(NULL, 0, lv, def); for (int i = 0; i < nd; i++) put(q, def[i], 1); }
                if (q->n > mm.len) mm.len = q->n;
            }
            free(t.ph);
        }
    }
    mm.len += mm.a0;
    return 0;
}

/* the words of a row's block at frame f (MM_BLW lines of MM_WPL words, pixel x at shift 14 - 2 * (x % 8)); 0 if it drives nothing */
static int mm_row_frame(int row, int f, uint16_t *out)
{
    const uint16_t *mem = mm.mem[row];
    int any = 0;
    memset(out, 0, MM_NW * sizeof *out);
    if (f < 0) return 0;
    if (f < 2 * mm.c.pre) {                       /* the white pulses */
        if (f & 1) return 0;
        for (size_t i = 0; i < MM_NW; i++) out[i] = mem[i] & 0xAAAA;
        return 1;
    }
    const int hf = f - 2 * mm.c.pre;
    if (hf < mm.c.steps * mm.per) {               /* the A2 history */
        const int st = hf / mm.per, o = hf % mm.per;
        if (o >= a2_b2w.n) return 0;
        const uint16_t up = mm_p(a2_b2w.ph[o]), dn = mm_p(a2_w2b.ph[o]);
        const uint16_t *now = mm.rail[row] + (size_t)st * MM_NW, *prev = st ? now - MM_NW : NULL;
        for (size_t i = 0; i < MM_NW; i++) {
            const uint16_t pv = prev ? prev[i] : mem[i];
            out[i] = (uint16_t)(((now[i] & ~pv & mem[i]) & up) | ((~now[i] & pv & mem[i]) & dn));
            any |= out[i];
        }
        return any != 0;
    }
    if (f < mm.a0) return 0;
    const int o = f - mm.a0;
    const uint16_t *fin = mm.rail[row] + (size_t)(mm.c.steps - 1) * MM_NW;
    for (int pos = 0; pos <= mm.n[row] && pos <= MM_CMAX; pos++) {
        const int bar = pos == mm.n[row], sp = bar ? MM_CMAX : pos;
        const uint16_t p1 = mm_p(mm_ph(&mm.arm[row][sp][1], o)), p0 = mm_p(mm_ph(&mm.arm[row][sp][0], o));
        if (!p1 && !p0) continue;
        const int l0 = bar ? 0 : pos * MM_PITCH, l1 = bar ? MM_BLW : l0 + MM_CELL, q0 = bar ? MM_CELL / 8 : 0, q1 = bar ? MM_WPL : MM_CELL / 8;
        for (int ly = l0; ly < l1; ly++)
            for (int q = q0; q < q1; q++) {
                const size_t i = (size_t)ly * MM_WPL + q;
                out[i] = (uint16_t)((fin[i] & p1) | (~fin[i] & mem[i] & p0));
                any |= out[i];
            }
    }
    return any != 0;
}

/* the label image's part: a level at the left of each row, the candidate numbers under the cells */
static void draw_str(uint8_t *g, const char *t, int vx, int vy, int sc)
{
    for (int k = 0; t[k]; k++)
        for (int y = 0; y < 7 * sc; y++)
            for (int x = 0; x < 5 * sc; x++) {
                if (!glyph_ink(t[k], x / sc, y / sc)) continue;
                const int px = PW - 1 - (vy + y), py = vx + k * 6 * sc + x;
                if (px >= 0 && px < PW && py >= 0 && py < PH) g[(size_t)py * PW + px] = 0;
            }
}
static void mm_labels(uint8_t *g, const plan *p)
{
    mm_use(p->suite);
    const int sc = 3;
    for (int r = 0; r < mm_nr; r++) {
        int vx, vy;
        char t[16];
        mm_view(r, &vx, &vy);
        snprintf(t, sizeof t, "%d", mm_lvl[r]);
        draw_str(g, t, 40, vy + MM_BAR + MM_CELL / 2 - 7 * sc / 2, sc);
        for (int k = 0; k < p->mm_n[r]; k++) {
            snprintf(t, sizeof t, "%d", k + 1);
            draw_str(g, t, vx + k * MM_PITCH + MM_CELL / 2 - (5 * sc) / 2, vy + MM_BLH + 8, sc);
        }
    }
}

/* ---- the server (exec'd by glassine-epdd-desktop) ------------------------------------------ */

static struct {
    seq s[NCELL];
    seq s2[NCELL];              /* dcleak: the right half of the cell (s: the left half; the same drive, the reveal differs) */
    int split;
    int seg_end, resume;        /* dcdrain off/burst: the raw run stops after this frame (the rails down), the next starts at resume; 0: one run */
    long cur;                   /* a battery current sample (uA) at sample_f, 0: none */
    int sample_f;
    int skipped;                /* frames never played (resume - seg_end) */
    epd_rect r[NCELL];
    int f, total;
    int lo, hi;                 /* the wire lines the cells span */
    int mm;                     /* the meltmatch suite: the blocks' pixels have programs of their own (mm_row_frame) */
    int melt;                   /* the melt suite: the cells' pixels have programs of their own (melt_ph), kind[] by cell (-1: empty) */
    int kind[NCELL];
} epdlab;

/* the melt suite's frame images, one per (kind, frame) in use: the history is the same for every cell */
static struct { int f; uint16_t img[CELL * CW]; int any; } mcache[2 * MELT_KMAX + 1];

/* the cache slot of a kind's frame, -1: it drives nothing. The arm: the kind's own; before it the kinds whose rail
 * history is the same share (the A2 history from the same start), the hammer's pulses are shared (slot 2 * KMAX) */
static int melt_slot(int k, int f)
{
    const int he = melt_he(k);
    if (f >= melt_arm0()) return k;
    if (f >= he && f >= melt_shake0(k)) return MELT_KMAX + k;
    if (f >= he) return melt_kinds[k].hammer && f - he < mcfg->pre && (f - he) % MELT_HAMMER == 0 ? 2 * MELT_KMAX : -1;
    if (melt_kinds[k].rset) return MELT_KMAX + k;
    if (f < melt_hs(k)) return mdcpre && f >= 0 && f % 2 == 0 && f < 2 * mdcpre ? 2 * MELT_KMAX : -1;
    for (int j = 0; j < k; j++) if (!melt_kinds[j].rset && melt_hs(j) == melt_hs(k)) return MELT_KMAX + j;
    return MELT_KMAX + k;
}

static void melt_raw(uint32_t *words)
{
    const int line0 = EPD_DATA0 / EPD_LINE, col0 = EPD_DATA0 % EPD_LINE, f = epdlab.f;
    for (int i = 0; i < NCELL; i++) {
        int k = epdlab.kind[i];
        if (k < 0) continue;
        int slot = melt_slot(k, f);
        if (slot < 0) continue;
        if (mcache[slot].f != f || f < 0) { mcache[slot].any = melt_image(k, f, mcache[slot].img); mcache[slot].f = f; }
        if (!mcache[slot].any) continue;
        epd_rect r = epdlab.r[i];
        for (int ly = 0; ly < CELL; ly++) {
            uint32_t *w = words + (size_t)(line0 + PH - 1 - (r.y + ly)) * EPD_LINE + col0 + r.x / 8;
            for (int q = 0; q < CW; q++) w[q] |= mcache[slot].img[ly * CW + q];
        }
    }
}

static void mm_raw(uint32_t *words)
{
    static uint16_t img[MM_NWMAX];
    const int line0 = EPD_DATA0 / EPD_LINE, col0 = EPD_DATA0 % EPD_LINE;
    for (int row = 0; row < mm_nr; row++) {
        if (!mm_row_frame(row, epdlab.f, img)) continue;
        const epd_rect r = mm_panel(row);
        for (int ly = 0; ly < MM_BLW; ly++) {
            uint32_t *w = words + (size_t)(line0 + PH - 1 - (r.y + ly)) * EPD_LINE + col0 + r.x / 8;
            for (int q = 0; q < MM_WPL; q++) w[q] |= img[(size_t)ly * MM_WPL + q];
        }
    }
}

static long battery_current_ua(void);
static int raw_frame(void *arg, uint32_t *words, int dirty[2])
{
    (void)arg;
    if (epdlab.sample_f && epdlab.f == epdlab.sample_f) epdlab.cur = battery_current_ua();
    const int line0 = EPD_DATA0 / EPD_LINE, col0 = EPD_DATA0 % EPD_LINE;
    if (epdlab.melt) melt_raw(words);
    if (epdlab.mm) mm_raw(words);
    for (int i = 0; i < NCELL && !epdlab.melt && !epdlab.mm; i++)
        for (int h = 0; h < (epdlab.split ? 2 : 1); h++) {
            const seq *q = h ? &epdlab.s2[i] : &epdlab.s[i];
            int ph = epdlab.f < q->n ? q->ph[epdlab.f] : 0;
            if (!ph) continue;
            uint32_t v = ph == 1 ? 0x5555u : ph == 2 ? 0xAAAAu : 0xFFFFu;
            epd_rect r = epdlab.r[i];
            const int y0 = epdlab.split ? r.y + h * (r.h / 2) : r.y, y1 = epdlab.split ? y0 + r.h / 2 : r.y + r.h;     /* (the halves by panel y = view x: left, right) */
            for (int y = y0; y < y1; y++) {
                uint32_t *w = words + (size_t)(line0 + PH - 1 - y) * EPD_LINE + col0 + r.x / 8;
                for (int k = 0; k < r.w / 8; k++) w[k] |= v;
            }
        }
    /* every frame the cells' lines whole: cleared (epd_render_begin) and copied */
    if (epdlab.lo < dirty[0]) dirty[0] = epdlab.lo;
    if (epdlab.hi > dirty[1]) dirty[1] = epdlab.hi;
    if (epdlab.seg_end && epdlab.f + 1 == epdlab.seg_end) { epdlab.f++; return 0; }       /* (this frame is idle: the run's last) */
    return ++epdlab.f < epdlab.total;
}

static char **back_argv;
static void logf_(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void logf_(const char *fmt, ...)
{
    FILE *f = fopen(status_path, "a");
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    struct tm tm;
    localtime_r(&t.tv_sec, &tm);
    char b[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (f) { fprintf(f, "%02d:%02d:%02d.%03ld %s\n", tm.tm_hour, tm.tm_min, tm.tm_sec, t.tv_nsec / 1000000, b); fclose(f); }
    fprintf(stderr, "glassine-epdlab: %s\n", b);
}

/* back to glassine-epdd-desktop (same PID); never returns unless the exec fails */
static void back(void)
{
    if (back_argv && back_argv[0]) execv(back_argv[0], back_argv);
    execl(EDP, "glassine-epdd-desktop", (char *)NULL);
    _exit(1);
}
static void on_alarm(int sig) { (void)sig; back(); }    /* (execv: async-signal-safe; the env was set before) */

/* the battery's charge in percent, -1 if no power supply of type Battery reads */
static int battery_percent(void)
{
    DIR *d = opendir("/sys/class/power_supply");
    struct dirent *e;
    int pct = -1;
    while (d && (e = readdir(d))) {
        char p[300], b[32];
        if (e->d_name[0] == '.') continue;
        snprintf(p, sizeof p, "/sys/class/power_supply/%s/type", e->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        int bat = fgets(b, sizeof b, f) && !strncmp(b, "Battery", 7);
        fclose(f);
        if (!bat) continue;
        snprintf(p, sizeof p, "/sys/class/power_supply/%s/capacity", e->d_name);
        if (!(f = fopen(p, "r"))) continue;
        if (fgets(b, sizeof b, f)) pct = atoi(b);
        fclose(f);
        if (pct >= 0) break;
    }
    if (d) closedir(d);
    return pct;
}

/* the battery's current_now in uA (sign as the supply reports it), 0 if none reads */
static long battery_current_ua(void)
{
    DIR *d = opendir("/sys/class/power_supply");
    struct dirent *e;
    long v = 0;
    while (d && (e = readdir(d))) {
        char p[300], b[32];
        if (e->d_name[0] == '.') continue;
        snprintf(p, sizeof p, "/sys/class/power_supply/%s/type", e->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        int bat = fgets(b, sizeof b, f) && !strncmp(b, "Battery", 7);
        fclose(f);
        if (!bat) continue;
        snprintf(p, sizeof p, "/sys/class/power_supply/%s/current_now", e->d_name);
        if (!(f = fopen(p, "r"))) continue;
        if (fgets(b, sizeof b, f)) v = atol(b);
        fclose(f);
        if (v) break;
    }
    if (d) closedir(d);
    return v;
}

/* the waveform and the temperature: the daemon's (env, epd.conf, the default) */
static int lab_env(char *wbf, size_t n)
{
    epd_adapter ad;
    epd_adapter_load(&ad, EPD_ADAPTER_CONF);
    epd_adapter_waveform(&ad, wbf, n);
    return epd_adapter_celsius(&ad, NULL);
}

/* the programs of a plan into epdlab (frames, rects); 0, or -1 with the condition in *bad */
static int lab_compile(const plan *p, const char **bad)
{
    if (is_dc(p->suite)) dc_set_t(p->cond);
    epdlab.split = is_dcleak(p->suite);
    if (epdlab.split) dcl_set(p->suite);
    epdlab.seg_end = epdlab.resume = epdlab.skipped = epdlab.sample_f = 0;
    if (epdlab.split && !strncmp(p->suite, "dcdrain", 7) && !dcl_mode(p->suite)) epdlab.sample_f = dcl_t - dcl->w[0] / 2;       /* (scan: the current mid-wait) */
    epdlab.total = 0; epdlab.lo = EPD_LINES; epdlab.hi = 0;
    epdlab.melt = is_melt(p->suite);
    epdlab.mm = is_mm(p->suite);
    if (epdlab.mm) {
        if (mm_compile(p)) { *bad = p->suite; return -1; }
        for (int r = 0; r < mm_nr; r++) {
            epd_rect b = mm_panel(r);
            int l0 = EPD_DATA0 / EPD_LINE + PH - b.y - b.h, l1 = EPD_DATA0 / EPD_LINE + PH - b.y;
            if (l0 < epdlab.lo) epdlab.lo = l0;
            if (l1 > epdlab.hi) epdlab.hi = l1;
        }
        epdlab.total = mm.len + 3;
        return 0;
    }
    if (epdlab.melt) {
        melt_select(p->suite);
        for (int j = 0; j < 2 * MELT_KMAX + 1; j++) mcache[j].f = -1;
    }
    for (int i = 0; i < NCELL; i++) {
        if (compile_suite(p->suite, p->cond[i], &epdlab.s[i])) { *bad = p->cond[i]; return -1; }
        epdlab.kind[i] = epdlab.melt ? melt_kind(p->cond[i]) : 0;
        epdlab.r[i] = cell_panel(i);
        if (epdlab.split && compile_dcleak(p->cond[i], &epdlab.s2[i], 1)) { *bad = p->cond[i]; return -1; }
        if (epdlab.s[i].n > epdlab.total) epdlab.total = epdlab.s[i].n;
        if (epdlab.split && epdlab.s2[i].n > epdlab.total) epdlab.total = epdlab.s2[i].n;
        int l0 = EPD_DATA0 / EPD_LINE + PH - epdlab.r[i].y - epdlab.r[i].h, l1 = EPD_DATA0 / EPD_LINE + PH - epdlab.r[i].y;
        if (l0 < epdlab.lo) epdlab.lo = l0;
        if (l1 > epdlab.hi) epdlab.hi = l1;
    }
    if (epdlab.melt) epdlab.total = melt_len();
    epdlab.total += 3;                             /* ending in frames that drive nothing */
    if (epdlab.split && dcl_mode(p->suite)) {
        /* the last drive frame of every cell is dcl_t - w - 1 (all the suite's cells share the wait); the first run ends 3 idle frames
         * after it (off) or after the burst (burst), and every neutral frame of the wait after that is not played: the rails are down */
        const int w = dcl->w[0], last = dcl_t - w - 1;
        epdlab.seg_end = last + 1 + (dcl_mode(p->suite) == 2 ? dcl->burst : 0) + 3;
        epdlab.resume = dcl_t;
        epdlab.skipped = epdlab.resume - epdlab.seg_end;
        if (epdlab.skipped <= 0) { *bad = p->suite; return -1; }
    }
    return 0;
}

/* the drive's expected duration in seconds (frames at FRAME_MS) and the whole run's (+ the calibration) */
static double lab_drive_s(void) { return epdlab.total * FRAME_MS / 1e3; }
#define CALIB_S 12.0                            /* INIT + GC16 + 3 s settle, roughly */

/* the run: open the panel, calibrate, play the programs; the stream stays closed after it.
 * 0 = valid run, -1 = failed, 1 = ran but invalid (frames lost) */
static int lab_run(const plan *p, const char *wbf, int celsius)
{
    const char *bad = NULL;
    if (lab_compile(p, &bad)) { logf_("failed: condition %s", bad); return -1; }
    logf_("suite %s seed %u%s: %d cells, %d frames (~%.1f min), %d C; A2 %d frames", p->suite, p->seed, p->dry ? " DRY (rails off)" : "",
          NCELL, epdlab.total, lab_drive_s() / 60, celsius, a2_b2w.n);
    if (epdlab.split)
        logf_("dcleak: chunks of %d frames, %d idle between; reveal (GC16 white -> %d left, -> %d right) at frame %d (%.1f s); waits %d / %d / %d frames (~%.0f / %.0f / %.0f s at %.1f ms) from the last drive frame; "
              "frames per cell in the key", dcl->chunk, dcl->gap, DCL_MID, DCL_LIGHT, dcl_t, dcl_t * FRAME_MS / 1e3, dcl->w[0], dcl->w[1], dcl->w[2],
              dcl->w[0] * FRAME_MS / 1e3, dcl->w[1] * FRAME_MS / 1e3, dcl->w[2] * FRAME_MS / 1e3, FRAME_MS);
    if (epdlab.melt && mcfg->shake) {
        int net = 0;
        for (int k = 0; k < a2_b2w.n; k++) net += (a2_b2w.ph[k] == 2) - (a2_b2w.ph[k] == 1) + (a2_w2b.ph[k] == 2) - (a2_w2b.ph[k] == 1);
        logf_("shake: a round trip is %d + %d A2 frames, net drive %d (0 = DC-balanced)", a2_b2w.n, a2_w2b.n, net);
    }
    epd_stream_gpu = 0;
    epd_stream *s = epd_stream_open(wbf, celsius, !p->dry);
    if (!s) { logf_("failed: the panel would not open"); return -1; }
    static uint8_t g[PW * PH];
    epd_rect all = { 0, 0, PW, PH };
    memset(g, 255, sizeof g);
    epd_stream_set_content(s, g, PW);
    epd_stream_submit(s, all, EPD_INIT, 1);
    epd_stream_wait_idle(s);
    label_image(g, p);
    epd_stream_submit(s, all, EPD_GC16, 1);
    epd_stream_wait_idle(s);
    logf_("calibrated: INIT + full GC16 done; 3 s settle");
    sleep(getenv("GLASSINE_EPDLAB_NOSETTLE") ? 0 : 3);
    epd_stats st0, st1;
    epd_stream_stats_reset(s);
    epd_stream_stats(s, &st0);
    epdlab.f = 0;
    struct timespec t0, t1;
    struct rusage ru0, ru1;
    getrusage(RUSAGE_SELF, &ru0);
    clock_gettime(CLOCK_MONOTONIC, &t0);
    long cur_off = 0;                               /* the battery's current_now (uA) mid-wait with the rails down (off, burst) */
    epdlab.cur = 0;
    for (int seg = 0; seg < 2; seg++) {
        if (epd_stream_raw(s, raw_frame, NULL)) { logf_("failed: raw frames refused"); epd_stream_close(s); return -1; }
        epd_stream_wait_idle(s);
        if (!epdlab.seg_end || seg) break;
        /* dcdrain off / burst: the rails go down (the stream's linger) and stay down until the reveal; the wait is counted from the last drive frame */
        const int ahead = epdlab.f - (dcl_t - dcl->w[0]);       /* frames since the last drive frame, ~ the wait's start */
        double wait_s = dcl->w[0] * FRAME_MS / 1e3 - ahead * FRAME_MS / 1e3;
        logf_("dcdrain: the first run ended at frame %d (the neutral frames since the last drive frame: %d); the rails stay down for %.1f s, then the reveal", epdlab.f, ahead - 1, wait_s);
        usleep((useconds_t)(wait_s * 0.5e6));
        cur_off = battery_current_ua();
        usleep((useconds_t)(wait_s * 0.5e6));
        epdlab.f = epdlab.resume;
        if (cur_off) logf_("dcdrain: battery current_now %ld uA with the rails down (mid-wait)", cur_off);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    getrusage(RUSAGE_SELF, &ru1);
    epd_stream_stats(s, &st1);
    double ms = (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
    const int frames_played = epdlab.total - epdlab.skipped;
    logf_("T0 drive done: %d of %d frames played, %llu flipped, %llu late (> 0.7 ms after the event), %llu link ups, %llu rail drops, %.0f ms (%.1f ms a frame)",
          frames_played, epdlab.total, (unsigned long long)(st1.frames - st0.frames), (unsigned long long)(st1.late - st0.late),
          (unsigned long long)(st1.links - st0.links), (unsigned long long)(st1.rail_drops - st0.rail_drops), ms, ms / (frames_played ? frames_played : 1));
    double cpu = (ru1.ru_utime.tv_sec - ru0.ru_utime.tv_sec) + (ru1.ru_utime.tv_usec - ru0.ru_utime.tv_usec) / 1e6 +
                 (ru1.ru_stime.tv_sec - ru0.ru_stime.tv_sec) + (ru1.ru_stime.tv_usec - ru0.ru_stime.tv_usec) / 1e6;
    if (epdlab.split)
        logf_("panel on: %d frames scanned (~%.1f s) of the run's %d (~%.1f s with the wait); this process used %.2f s of CPU in the run (%.1f %% of one core while scanning)%s",
              frames_played, frames_played * FRAME_MS / 1e3, epdlab.total, epdlab.total * FRAME_MS / 1e3, cpu, ms > 0 ? 100 * cpu / (frames_played * FRAME_MS / 1e3) : 0.0,
              "");
    if (epdlab.cur) logf_("battery current_now %ld uA mid-wait with the panel scanned (neutral frames)", epdlab.cur);
    unsigned long long fl = st1.frames - st0.frames, late = st1.late - st0.late;
    int rc = 0;
    if (fl != (unsigned long long)frames_played) { logf_("INVALID RUN: %llu of %d frames reached the panel (a link drop?): discard it", fl, frames_played); rc = 1; }
    else logf_("valid: every frame reached the panel%s", late ? "; some flipped late (a frame may have shown twice): note it" : "");
    if (!p->dry) epd_stream_save_levels(s, LEVELS);  /* (dry: the panel is unchanged, the daemon's own levels stay right) */
    epd_stream_close(s);
    return rc;
}

static int serve(char **argv)
{
    back_argv = argv;
    setenv("GLASSINE_EPDD_REEXEC", "1", 1);     /* the daemon takes the saved levels */
    signal(SIGALRM, on_alarm);
    alarm(300);                                 /* a epdlab that hangs: the daemon comes back anyway (re-armed below to the run's length) */
    unlink(status_path);
    plan p;
    if (plan_read(&p)) { logf_("failed: no plan (%s)", plan_path); back(); }
    const char *hv = getenv("GLASSINE_EPDD_HV");
    if (!p.dry && hv && !strcmp(hv, "0")) { logf_("failed: the daemon is in a dry run (dry=off first)"); back(); }
    int bat = battery_percent();
    if (!p.dry && bat >= 0 && bat < MIN_BATTERY) { logf_("failed: battery %d %% (< %d %%)", bat, MIN_BATTERY); back(); }
    char wbf[256];
    int celsius = lab_env(wbf, sizeof wbf), e = load_a2(wbf, celsius);
    if (e) { logf_(e == -2 ? "failed: the waveform's A2 codes are not 2 white / 1 black" : "failed: waveform %s", wbf); back(); }
    const char *bad = NULL;
    if (lab_compile(&p, &bad)) { logf_("failed: condition %s", bad); back(); }
    alarm((unsigned)(lab_drive_s() * 1.3 + 120));
    int rc = lab_run(&p, wbf, celsius);
    alarm(0);
    if (rc < 0) back();
    if (!p.dry) setenv("GLASSINE_EPDD_HV", "0", 1);   /* the panel keeps the test: the daemon runs dry until "glassine-epdlab end" */
    logf_("glassine-epdd-desktop back%s", p.dry ? "" : " in a dry run (rails off) until glassine-epdlab end");
    back();
    return 1;
}

/* ---- the client ------------------------------------------------------------------ */

static int ctl_send(const char *cmd)
{
    int f = open(CTL, O_WRONLY | O_NONBLOCK | O_CLOEXEC);
    if (f < 0) { fprintf(stderr, "glassine-epdlab: %s: %s (glassine-epdd-desktop not running?)\n", CTL, strerror(errno)); return -1; }
    ssize_t n = write(f, cmd, strlen(cmd));
    close(f);
    return n == (ssize_t)strlen(cmd) ? 0 : -1;
}

static int status_has(const char *what)
{
    FILE *f = fopen(status_path, "r");
    if (!f) return 0;
    char line[512];
    int hit = 0;
    while (fgets(line, sizeof line, f)) if (strstr(line, what)) hit = 1;
    fclose(f);
    return hit;
}

static void status_print(void)
{
    FILE *f = fopen(status_path, "r");
    if (!f) { printf("no epdlab run (%s)\n", status_path); return; }
    char line[512];
    while (fgets(line, sizeof line, f)) fputs(line, stdout);
    fclose(f);
}

static int start(const char *suite, unsigned seed, int dry)
{
    plan p;
    if (plan_make(&p, suite, seed, dry)) { fprintf(stderr, "glassine-epdlab: suite: melt, melttest, melthist, melthisttest, meltshake, meltshaketest, meltstrength, meltstrengthtest, meltdark, meltdarktest, meltdark2, meltdark2test, meltrail, meltrailtest, meltmatch, meltmatchtest, meltmatch2, meltmatch2test, meltmatch3, meltmatch3test, dcleak, dcleaktest, dcdrainoff, dcdrainburst, dcdrainscan (and ...test), dc, dctest, static, arrival, grey, grey2, topup or heal\n"); return 2; }
    if (access("/dev/ebc", F_OK) == 0) { fprintf(stderr, "glassine-epdlab: the stock kernel's /dev/ebc: mainline only\n"); return 1; }
    int bat = battery_percent();
    if (!dry && bat >= 0 && bat < MIN_BATTERY) {
        fprintf(stderr, "glassine-epdlab: battery %d %%: charge to %d %% first\n", bat, MIN_BATTERY);
        return 1;
    }
    if (bat < 0) fprintf(stderr, "glassine-epdlab: no battery charge readable: not checked\n");
    char wbf[256];
    int celsius = lab_env(wbf, sizeof wbf), e = load_a2(wbf, celsius);
    if (e) { fprintf(stderr, "glassine-epdlab: waveform %s: %s\n", wbf, e == -2 ? "A2 codes not 2 white / 1 black" : "not readable"); return 1; }
    const char *bad = NULL;
    if (lab_compile(&p, &bad)) { fprintf(stderr, "glassine-epdlab: condition %s does not compile for this waveform\n", bad); return 1; }
    double drive = lab_drive_s();
    printf("suite %s, seed %u%s: %d frames: the drive takes ~%.1f min (%.0f ms a frame), ~%.1f min with the calibration; "
           "battery %d %%\n", suite, seed, dry ? ", DRY RUN" : "", epdlab.total, drive / 60, FRAME_MS, (drive + CALIB_S) / 60, bat);
    if (plan_write(&p)) { perror(plan_path); return 1; }
    unlink(status_path);
    unlink(judge_path);
    if (ctl_send("epdlab=start\n")) return 1;
    printf("glassine-epdd-desktop hands over (the screen INIT-flashes, then shows the labels); waiting for it\n");
    fflush(stdout);
    int waits = (int)((drive * 1.3 + CALIB_S + 90) * 10);
    for (int i = 0; i < waits; i++) {
        usleep(100000);
        if (status_has("desktop back") || status_has("failed")) break;
    }
    status_print();
    if (!status_has("T0 drive done")) { fprintf(stderr, "glassine-epdlab: the run did not finish\n"); return 1; }
    printf("\nT0 = the drive's end (above). Look at the panel now and judge:  glassine-epdlab judge t0 LABEL...\n"
           "(%s; none: judge t0)\n", judge_ask(suite));
    if (is_mm(suite)) printf("One look only (judge per target row, then key, then end). The key prints the picks as a melt_seq= line.\n");
    else if (is_dcleak(suite)) printf("One look only (t0 = mid, the left halves; t10 = light, the right halves; both are this one look). Then key, then end.\n");
    else if (is_rail(suite)) printf("Only t0 for this suite. Then key, then end.\n");
    else printf("Then once more ~10 minutes later: glassine-epdlab judge t10 LABEL...; then key, then end.\n");
    return 0;
}

/* the judgments: JUDGE has one line per call, "t0 A3 C5" (the last of a time wins) */
static int judge_read(int when, int mark[NCELL], int *have)
{
    static const char *tn[] = { "t0", "t10" };
    FILE *f = fopen(judge_path, "r");
    char line[512];
    *have = 0;
    memset(mark, 0, sizeof(int) * NCELL);
    if (!f) return 0;
    while (fgets(line, sizeof line, f)) {
        char *tok = strtok(line, " \n");
        if (!tok || strcmp(tok, tn[when])) continue;
        *have = 1;
        memset(mark, 0, sizeof(int) * NCELL);
        while ((tok = strtok(NULL, " \n"))) { int k = label_index(tok); if (k >= 0) mark[k] = 1; }
    }
    fclose(f);
    return 0;
}

/* the cells of the last judgment of a time, in the order given (a ranking); -1 ends the list */
static int judge_order(int when, int ord[NCELL + 1])
{
    static const char *tn[] = { "t0", "t10" };
    FILE *f = fopen(judge_path, "r");
    char line[512];
    int n = 0, have = 0;
    ord[0] = -1;
    if (!f) return 0;
    while (fgets(line, sizeof line, f)) {
        char *tok = strtok(line, " \n");
        if (!tok || strcmp(tok, tn[when])) continue;
        have = 1; n = 0;
        while ((tok = strtok(NULL, " \n"))) { int k = label_index(tok); if (k >= 0 && n < NCELL) ord[n++] = k; }
        ord[n] = -1;
    }
    fclose(f);
    return have;
}

/* dcleak: per condition the ranks its cells got (1 = the strongest patch) and the mean rank, an unnamed cell counting as
 * "no patch" (rank = the number of named cells + 1, tied) */
static void dcl_score_print(const plan *p, int when, const int *ord)
{
    int rank[NCELL], nr = 0;
    for (int i = 0; i < NCELL; i++) rank[i] = 0;
    for (; ord[nr] >= 0; nr++) rank[ord[nr]] = nr + 1;
    printf("  ranked %d cell%s, strongest first:", nr, nr == 1 ? "" : "s");
    for (int j = 0; j < nr; j++) { char l[3]; label(ord[j], l); printf(" %s(%s)", l, p->cond[ord[j]]); }
    printf("\n  %-8s %-5s %-30s ranks (- = no patch)\n", "cond", "mean", when ? "light (right halves)" : "mid (left halves)");
    for (const cond *c = suite_of(p->suite); c->name; c++) {
        double sum = 0;
        int t = 0;
        char ls[160] = "";
        for (int i = 0; i < NCELL; i++)
            if (!strcmp(p->cond[i], c->name)) {
                t++;
                sum += rank[i] ? rank[i] : nr + 1;
                char b[16];
                if (rank[i]) snprintf(b, sizeof b, " %d", rank[i]); else snprintf(b, sizeof b, " -");
                strncat(ls, b, sizeof ls - strlen(ls) - 1);
            }
        printf("  %-8s %-5.1f %-30s%s\n", c->name, t ? sum / t : 0.0, "", ls);
    }
}

static void score_print(const plan *p, int when, const int mark[NCELL])
{
    const cond *cs = suite_of(p->suite);
    for (const cond *c = cs; cs && c->name; c++) {
        int m = 0, t = 0;
        char ls[128] = "";
        for (int i = 0; i < NCELL; i++)
            if (!strcmp(p->cond[i], c->name)) {
                t++;
                if (mark[i]) { char l[3]; label(i, l); m++; strncat(ls, " ", sizeof ls - strlen(ls) - 1); strncat(ls, l, sizeof ls - strlen(ls) - 1); }
            }
        printf("  %-8s %-3s %d / %d%s\n", c->name, when ? "t10" : "t0", m, t, ls);
    }
}

/* ---- meltmatch: the picks ------------------------------------------------------ */

static int mm_row_of(const char *tok)
{
    if (tok[0] != 't' || tok[1] < '0' || tok[1] > '9') return -1;
    const int v = atoi(tok + 1);
    for (int r = 0; r < mm_nr; r++) if (mm_lvl[r] == v) return r;
    return -1;
}

/* "c3" -> 3, "c0" or "none" -> 0, a candidate number up to n; -1 otherwise */
static int mm_pick_of(const char *tok, int n)
{
    if (!strcmp(tok, "none")) return 0;
    if (tok[0] != 'c' || tok[1] < '0' || tok[1] > '9') return -1;
    char *e;
    long v = strtol(tok + 1, &e, 10);
    return *e || v < 0 || v > n ? -1 : (int)v;
}

/* the picks recorded in JUDGE ("mm t22 c3 t18 c5" per call, the last pick of a row wins): pick[row] -1 not judged, 0 none, else the position 1.. */
static void mm_picks(const plan *p, int pick[MM_NROWMAX])
{
    mm_use(p->suite);
    FILE *f = fopen(judge_path, "r");
    char line[512];
    for (int r = 0; r < mm_nr; r++) pick[r] = -1;
    while (f && fgets(line, sizeof line, f)) {
        char *tok = strtok(line, " \n");
        if (!tok || strcmp(tok, "mm")) continue;
        int r = -1;
        while ((tok = strtok(NULL, " \n"))) {
            if (r < 0) r = mm_row_of(tok);
            else { pick[r] = mm_pick_of(tok, p->mm_n[r]); r = -1; }
        }
    }
    if (f) fclose(f);
}

static int mm_judge(const plan *p, int n, char **lb)
{
    mm_use(p->suite);
    int row[2 * MM_NROWMAX], pk[2 * MM_NROWMAX], np = 0;
    for (int i = 0; i < n; i += 2) {
        const int r = mm_row_of(lb[i]);
        const int k = r >= 0 && i + 1 < n ? mm_pick_of(lb[i + 1], p->mm_n[r]) : -1;
        if (r < 0 || k < 0 || np >= 2 * MM_NROWMAX) {
            fprintf(stderr, "glassine-epdlab: %s: judge tLEVEL cN [tLEVEL cN ...] with LEVEL one of", i + 1 < n && r >= 0 ? lb[i + 1] : lb[i]);
            for (int j = 0; j < mm_nr; j++) fprintf(stderr, " %d", mm_lvl[j]);
            fprintf(stderr, " and N the candidate's number under the cells (c0: none of them)\n");
            return 2;
        }
        row[np] = r; pk[np++] = k;
    }
    FILE *f = fopen(judge_path, "a");
    if (f) {
        fprintf(f, "mm");
        for (int i = 0; i < np; i++) fprintf(f, " t%d c%d", mm_lvl[row[i]], pk[i]);
        fprintf(f, "\n");
        fclose(f);
    }
    printf("suite %s, seed %u: %d pick%s recorded; the key decodes them\n", p->suite, p->seed, np, np == 1 ? "" : "s");
    return 0;
}

/* the picks (mm_picks) as the daemon's melt_seq= text */
static void mm_pick_text(const plan *p, const int pick[MM_NROWMAX], char *out, size_t on)
{
    mm_use(p->suite);
    size_t o = 0;
    if (on) out[0] = 0;
    for (int r = 0; r < mm_nr; r++) {
        mm_cand c[MM_CMAX];
        if (pick[r] <= 0 || pick[r] > p->mm_n[r] || mm_cands(mm_lvl[r], c, MM_CMAX) != p->mm_n[r]) continue;
        o += (size_t)snprintf(out + o, on > o ? on - o : 0, "%s%d%c:%s", o ? "," : "", mm_lvl[r], mm_rail(mm_lvl[r]) ? 'w' : 'b', c[p->mm_perm[r][pick[r] - 1]].s);
    }
}

static void mm_key(const plan *p)
{
    mm_use(p->suite);
    int pick[MM_NROWMAX];
    char all[512];
    mm_picks(p, pick);
    mm_pick_text(p, pick, all, sizeof all);
    printf("suite %s, seed %u%s: one block per target level down the panel, the GC16's bar on top, the candidates c1.. left to right under it\n",
           p->suite, p->seed, p->dry ? ", dry" : "");
    for (int r = 0; r < mm_nr; r++) {
        const int lv = mm_lvl[r], rl = mm_rail(lv);
        mm_cand c[MM_CMAX];
        const int nc = mm_cands(lv, c, MM_CMAX);
        uint8_t def[EPD_MELT_SEQMAX];
        const int nd = epd_melt_seq_of(NULL, rl, lv, def);
        char today[EPD_MELT_SEQMAX + 1] = "";
        for (int i = 0; i < nd; i++) today[i] = def[i] == 2 ? 'W' : def[i] == 1 ? 'B' : '0';
        printf("\n%d, %s; today's count %s\n", lv, rl ? "light, varied from white (black-start pixels keep today's white frames)" : "dark, varied from black (white-start pixels go to black with the A2 first)", today);
        for (int pos = 0; pos < p->mm_n[r] && nc == p->mm_n[r]; pos++) {
            const mm_cand *q = &c[p->mm_perm[r][pos]];
            printf("  c%-2d %-9s model %4.1f%s%s%s%s\n", pos + 1, q->s, q->lvl, q->pure ? "  pure count" : "", !strcmp(q->s, today) ? "  (today)" : "", q->live ? "  (live)" : "",
                   q->ref == 1 ? "  (reference: the darker end, round 2 saw it darker than the bar)" : q->ref == 2 ? "  (reference: the lighter end, round 2 saw it lighter than the bar)" : "");
        }
        if (pick[r] > 0 && pick[r] <= p->mm_n[r] && nc == p->mm_n[r]) {
            const mm_cand *q = &c[p->mm_perm[r][pick[r] - 1]];
            printf("  picked c%d = %s\n", pick[r], q->s);
        } else if (pick[r] == 0) printf("  picked none: no candidate matched the bar\n");
        else printf("  not judged\n");
    }
    printf("\nthe picks as the daemon's line (control FIFO, or eink.conf):\n  melt_seq=%s\n", all);
}

static int judge(int n, char **lb)
{
    plan p;
    if (plan_read(&p)) { fprintf(stderr, "glassine-epdlab: no plan\n"); return 1; }
    if (is_mm(p.suite)) return mm_judge(&p, n, lb);
    int when = 0;
    if (n > 0 && (!strcmp(lb[0], "t0") || !strcmp(lb[0], "t10") || (is_dcleak(p.suite) && (!strcmp(lb[0], "mid") || !strcmp(lb[0], "light"))))) {
        when = lb[0][1] == '1' || lb[0][0] == 'l';
        n--; lb++;
    }
    int mark[NCELL] = { 0 }, ord[NCELL], no = 0;
    for (int i = 0; i < n; i++) {
        int k = label_index(lb[i]);
        if (k < 0) { fprintf(stderr, "glassine-epdlab: %s: not a label (A1..E7)\n", lb[i]); return 2; }
        if (!strcmp(p.cond[k], "-")) { fprintf(stderr, "glassine-epdlab: %s is an empty cell\n", lb[i]); return 2; }
        if (!mark[k]) ord[no++] = k;      /* (the order given is kept: a ranking, strongest first) */
        mark[k] = 1;
    }
    FILE *f = fopen(judge_path, "a");
    if (f) {
        fprintf(f, "%s", when ? "t10" : "t0");
        for (int i = 0; i < no; i++) { char l[3]; label(ord[i], l); fprintf(f, " %s", l); }
        fprintf(f, "\n");
        fclose(f);
    }
    printf("suite %s, seed %u: judgment %s recorded (%d labels); the key scores it\n", p.suite, p.seed, when ? "t10" : "t0", n);
    return 0;
}

static int key(void)
{
    plan p;
    if (plan_read(&p)) { fprintf(stderr, "glassine-epdlab: no plan\n"); return 1; }
    if (is_mm(p.suite)) { mm_key(&p); return 0; }
    printf("suite %s, seed %u%s (the labels on the panel name the cells)\n", p.suite, p.seed, p.dry ? ", dry" : "");
    if (!strncmp(p.suite, "dcdrain", 7)) { dcl_use(p.suite); printf("wait mode: %s\n", dcl_mode(p.suite) == 1 ? "off (the rails down for the whole wait)" : dcl_mode(p.suite) == 2 ? "burst (neutral frames right after the drive, then the rails down)" : "scan (neutral frames the whole wait, the rails up)"); }
    for (int r = 0; r < NROW; r++) {
        for (int c = 0; c < NCOL; c++) { char l[3]; label(c * NROW + r, l); printf("  %s %-8s", l, p.cond[c * NROW + r]); }
        putchar('\n');
    }
    if (is_dcleak(p.suite)) {
        dcl_set(p.suite);
        printf("the cells' drive (W: from the last drive frame to the reveal; the reveal is the same for every cell):\n");
        for (int i = 0; i < NCELL; i++) { char l[3], d[200]; if (!strcmp(p.cond[i], "-")) continue; label(i, l); dcl_describe(p.cond[i], d, sizeof d); printf("  %s %-7s %s\n", l, p.cond[i], d); }
    }
    for (int w = 0; w < 2; w++) {
        int mark[NCELL], have;
        judge_read(w, mark, &have);
        if (!have) continue;
        if (is_dcleak(p.suite)) {
            int ord[NCELL + 1];
            judge_order(w, ord);
            printf("\nranked at the %s reveal:\n", w ? "light" : "mid");
            dcl_score_print(&p, w, ord);
            continue;
        }
        printf("\nmarked at %s (%s), by condition (marked / cells):\n", w ? "t10" : "t0", is_rail(p.suite) ? "ghost, flash or two systems" : is_melt(p.suite) ? "texture or tone" : "different from white");
        score_print(&p, w, mark);
    }
    return 0;
}

#ifndef LAB_NO_MAIN
int main(int argc, char **argv)
{
    if (argc >= 3 && !strcmp(argv[1], "serve")) return serve(argv + 2);
    if (argc >= 3 && !strcmp(argv[1], "start")) {
        unsigned seed = argc >= 4 && strcmp(argv[3], "dry") ? (unsigned)strtoul(argv[3], NULL, 10) : (unsigned)time(NULL);
        int dry = (argc >= 4 && !strcmp(argv[argc - 1], "dry"));
        return start(argv[2], seed, dry);
    }
    if (argc >= 2 && !strcmp(argv[1], "status")) { status_print(); return 0; }
    if (argc >= 2 && !strcmp(argv[1], "judge")) return judge(argc - 2, argv + 2);
    if (argc >= 2 && !strcmp(argv[1], "key")) return key();
    if (argc >= 2 && !strcmp(argv[1], "end")) {
        if (ctl_send("dry=off\n")) return 1;
        sleep(1);
        return ctl_send("full\n") ? 1 : 0;
    }
    fprintf(stderr, "usage: glassine-epdlab start melt|melthist|meltshake|meltstrength|meltdark|meltdark2|meltrail|meltmatch|meltmatch2|meltmatch3|dcleak|dcdrainoff|dcdrainburst|dcdrainscan|dc|static|arrival|grey|grey2|topup|heal [SEED] [dry] | status | judge [t0|t10|mid|light] LABEL... | judge tLEVEL cN [tLEVEL cN ...] (meltmatch) | key | end\n");
    return 2;
}
#endif
