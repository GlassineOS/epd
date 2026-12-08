# Panel test (`glassine-epdlab`)

A blind test bench for the panel. `glassine-epdd-desktop` hands its process over on its
control FIFO (`epdlab=start`: an exec, same PID, so the session keeps running). The epdlab
opens the panel itself, flashes it white (INIT), shows a label image with a full GC16
(every cell starts from the waveform's own white), plays one raw drive program per cell
(2-bit phases straight onto the wire, frame by frame: no engine, no policy, no payback,
no GPU), and then execs the daemon back in a dry run (rails off, the panel keeps the
test) until `glassine-epdlab end`.

The cells (160 x 160 px, 5 columns A..E, 7 rows 1..7, labels below them) get their
conditions shuffled by a seed. You judge by eye without knowing which is which; `key`
decodes and scores.

Mainline kernel only (the userspace engine). The epdlab refuses on the stock kernel's
`/dev/ebc`, and refuses to start below 40 % battery (a dry run skips this).

## Commands

| Command | |
|---|---|
| `glassine-epdlab start SUITE [SEED] [dry]` | prints the expected duration, hands over, waits, prints the log. `dry`: rails off, nothing changes on the panel (a pipeline check) |
| `glassine-epdlab status` | the log: frames, late frames, link drops |
| `glassine-epdlab judge [t0\|t10\|mid\|light] [LABEL...]` | the labels that look different from the white around them (greyer or lighter; the `melt` suite asks for visible dither texture or a clearly different tone instead). No label: none. Recorded per time; the last call per time wins |
| `glassine-epdlab judge tLEVEL cN [tLEVEL cN ...]` | `meltmatch`, `meltmatch2` and `meltmatch3` only: per target row the candidate number (under the cells) closest to the bar above it; `c0` = none of them. A row not named is not judged, the last pick of a row wins |
| `glassine-epdlab key` | the plan (which cell is which) and the score per condition and per judgment time (`meltmatch`, `meltmatch2`, `meltmatch3`: the candidates' sequences and the picks as a `melt_seq=` line) |
| `glassine-epdlab end` | rails on (`dry=off`) and a full refresh |

Suites: `melt`, `melttest`, `melthist`, `melthisttest`, `meltshake`, `meltshaketest`, `meltmatch`, `meltmatchtest`, `meltmatch2`, `meltmatch2test`, `meltmatch3`, `meltmatch3test` (below), `dc`, `dctest` (below), `dcleak`, `dcleaktest`, `dcdrainoff`, `dcdrainburst`, `dcdrainscan` (and their `...test`) (below), `static`, `arrival`, `grey`, `grey2`, `topup`, `heal`
(the header comment of `src/glassine-epdlab.c` describes the older ones).
`src/glassine-epdlab-photo.py` measures a run from a photo against the GC16 grey
strip under the grid.

## Suite `dc`: lasting drive imbalance and its payback

The question: does a lasting net drive imbalance leave visible retention after a full
GC16, and does payback remove it?

Every cell starts from the calibrated white. The programs run in parallel, frame by
frame.

| Condition | Cells | Program |
|---|---|---|
| `C` | 4 | control: nothing until the GC16 |
| `D1000`, `D5000`, `D20000` | 3 each | a white-ward imbalance of n frames on a white pixel: n isolated single white pulses, each followed by one idle frame (`DC_GAP`), then idle until the longest program's imbalance ends |
| `D1000P`, `D5000P`, `D20000P` | 3 each | the same imbalance, then the payback inside the final GC16: n extra black frames inserted into the GC16 white to white at the end of its black stretch, where the pixel already sits at black (the place of the engine's `dc_pay_*`; `pay_pass` in `src/epd-engine.c`) |

The other 13 cells are empty (no label). After the imbalance every cell gets the same
full GC16 white to white at the same frame (the payback cells' is n frames longer, the
imbalance cells' ends first). The epdlab then hands back.

Deviations from the plain wish, on purpose:

- The pulses sit one idle frame apart, not seven (the hammer's own 1:7 shape): 20000
  pulses at 1:7 would take half an hour. 1:1 keeps them isolated single pulses and
  the run at about 12 minutes. `DC_GAP` in the source changes it.
- The payback is not capped at the engine's per-refresh cap (`dc_pay_full`, 48
  frames): the epdlab tests the principle with the whole n.
- The black-ward symmetry cells (`Bn`) are not in the suite.

Expected duration (printed by `start`): 60 031 frames at about 11.8 ms, so about 11.8
minutes of drive plus about 12 s of calibration, so about 12 minutes until T0. Then
about 10 minutes of waiting for the second judgment.

### Results

One run (seed 7), judged by eye once, about ten minutes after the drive (no look at the
drive's end). Grades: perfect, off-white (not grey yet), light grey, nearly black.

| Condition | Cells | Grade |
|---|---|---|
| `C` | 4 | 3 perfect, 1 off-white |
| `D1000` | 3 | off-white |
| `D1000P` | 3 | light grey |
| `D5000`, `D5000P` | 3 + 3 | light grey |
| `D20000` | 3 | nearly black |
| `D20000P` | 3 | light grey |

- The imbalance is real on the panel: a lasting white-ward drive on a white pixel
  leaves retention that one balanced GC16 white to white does not remove, growing with
  n. It shows toward the opposite rail (darker), not as a whiter white.
- It is not lasting: one more ordinary full refresh (`glassine-epdlab end`) left no
  visible trace of any cell, the nearly black ones included.
- Payback as one block of black frames inside the GC16 helps only at the largest
  imbalance (nearly black to light grey), changes nothing visible at 5000, and makes
  1000 worse (light grey instead of off-white): a long black hold followed by the
  waveform's normal white stretch leaves grey of its own. Payback should come in small
  parts, often, not as one block.
- Limits: the pulses are 1:1 (far denser than the hammer's), n is far above the
  engine's payback caps, one seed, one late look; one control cell looked off-white.

## Suite `melt`: does a dithered picture melt into greys without a flash?

The question: after motion the daemon's content is A2-dithered, every pixel on the black
or the white rail. Today a full GC16 (it flashes through both rails) restores the real
greys. If the rails are surely saturated (the rail hammer: isolated single pulses into a
pixel's own rail), a pixel's state is known, so each dithered pixel could go straight
from its rail to its target grey with a one-way partial drive: no flash, the dither
"melts". Does that leave (a) no visible dither residue, (b) levels close to GC16's, (c) a
picture that is stable after 10 minutes? (The panel's own grey mode is not compared: the
device's waveform has none, see below.)

Every cell shows the same picture: four horizontal bands (40 px each, top of the view
first) of the GC16 levels 26, 22, 18, 14 (0..30, 30 = white), as the daemon's own ordered
dither (`epd-dither.h`, the blue-noise table the daemon uses by default; coordinates
relative to the cell, so every cell holds the same pixels). Every cell starts from the
calibrated white; the programs run in parallel, frame by frame, and every arm starts at
the same frame:

1. History: 11 A2 steps, 20 frames apart (A2 is 10 frames, then 10 idle: 2.6 s). Step 0
   draws the dither from the white (every pixel to its rail); each next step is the
   pattern shifted by 3 px (a scroll's A2 steps), ending on the unshifted pattern.
2. Precondition, 256 frames (3.0 s): H = the rail hammer's shape, an isolated single pulse
   into each pixel's own rail every 8th frame (one pulse, seven idle; all pixels in the
   same frame, as the `I8` program of `static`; 32 pulses); N = idle for the same time.
3. Rest: 85 frames (1 s), idle for all.
4. The arm:

| Condition | Cells | Precondition | Arm |
|---|---|---|---|
| `MH` | 8 | H | the own curves (below): n frames from the rail toward the target, one way |
| `MN` | 8 | N | the same |
| `F` | 4 | H | a full GC16, rail level -> target level (the flashing reference) |
| `D` | 3 | H | nothing: the dither stays (the control, residue at its largest) |

The other 12 cells are empty (no label). `melttest` is the same with a 3-step history, a
16-frame precondition and 4 frames of rest, and 3, 3, 2, 2 cells: about 1 s of drive.

### The own curves

From the 10-12 blind grey suites (photo-measured, GC16 levels 0..30, 30 = white). From a
calibrated white, n black frames land at: 1 -> 30 (the dead zone), 2 -> 26, 4 -> 17, 6 ->
10, 8 -> about 7. From black, n white frames: 1 -> 12, 2 -> 17, 4 -> 25, 6 -> 28 (8 -> 29,
a guess). Linear between the points; the suite takes the whole frame count that lands
nearest the target (ties: fewer frames):

| Band (top first) | target | from the white rail: black frames (lands) | from the black rail: white frames (lands) |
|---|---|---|---|
| 0 | 26 | 2 (26.0) | 5 (26.5) |
| 1 | 22 | 3 (21.5) | 3 (21.0) |
| 2 | 18 | 4 (17.0) | 2 (17.0) |
| 3 | 14 | 5 (13.5) | 1 (12.0) |

Approximate on purpose: the suite tells how approximate. The levels are the even ones
because only those are GC16 states (the strip under the grid is 30 - 2k): the F arm
can only reach those, so the targets are 26, 22, 18, 14 and not the 15 / 27 of the first
sketch. Nothing above 26 is reachable from white (n = 1 is the dead zone, n = 2 lands at
26), and from black n = 1 already lands at 12, so 14 is the one band where the black rail
lands 2 levels dark. The darkening after an arrival (the same frames land 4 levels darker
at 0.3 s, 2 at 10 s) is not compensated: that is what the 10-minute judgment shows.

### The waveform's modes

The device's own waveform file has no non-flashing grey mode for these moves: its modes 3,
4 and 5 (GL16, GLR16, GLD16) are frame for frame identical to each other and to GC16 (38
frames at 24 C), except for 9 near-white same-level transitions (29 and 30). A rail -> grey
move in any of them flashes (a black stretch and a white stretch in one transition). DU only
reaches black and white, DU4 only four levels (0, 10, 20, 30). So there is no arm for the
panel's own grey mode; the suite compares the own-curve melt with GC16 only.

### Deviations from the plain wish

- The cell counts are MH 8, MN 8, F 4, D 3 (23 cells): an arm for the panel's own grey
  mode would only repeat F (see above), so its cells went to the melt arms.
- All pixels pulse in the same frame in the hammer; the daemon's hammer may stagger them.
- D is given the H precondition (like F), so F against D differs only by the GC16.
- The history shifts the pattern only: the bands stay put (a pixel keeps its band's
  threshold), as a scroll of a smooth ramp would not.
- The 4 bands' dither is sampled by the photo as a mean, so a dithered band reads as the
  grey it averages to; the residue shows in the texture column instead.

### Results

The first run on the device (2026-12-06 00:15, seed 7, 602 frames, 0 late), judged by eye at T0 and
T10 (marked = visible dither texture or a clearly different tone):

| Condition | Cells | Marked at T0 | Marked at T10 | Said |
|---|---|---|---|---|
| `F` (GC16) | 4 | 0 / 4 | 0 / 4 | "pretty perfect" |
| `D` (dither kept) | 3 | 3 / 3 | 3 / 3 | "gritty, the sharp dithering is still very visible" |
| `MH` (melt after the hammer) | 8 | 8 / 8 | 8 / 8 | "cloudy: mostly about the greys being off" |
| `MN` (melt, no hammer) | 8 | 8 / 8 | 8 / 8 | the same |

- The dither texture is gone in the melt cells; the grey is mottled and uneven instead.
- The cloudiness is the same in all four bands (26 / 22 / 18 / 14). So it is not the
  whole-frame quantisation: the own-curve table predicts band 18 exact and band 14 the worst.
- No change between T0 and T10.
- The hammer made no difference that was seen (both 8 / 8; no finer judgment than marked or not).
- Hypothesis, not tested yet: per-pixel history. After the 11 A2 history steps each pixel has its own
  recent past (the time since its last arrival, and from which rail), and the same frames land up to
  about 4 levels darker after a recent arrival (the dc suite, the earlier curves). GC16's flash erases
  the history, hence `F` is clean. The `melthist` suite below isolates it.

### Expected duration

`start` prints it: 602 frames at about 11.8 ms, so about 7.1 s of drive (history 2.6 s,
pre 3.0 s, rest 1 s, the arm up to 0.45 s) plus about 12 s of calibration. Then about 10
minutes of waiting for the second judgment.

### Judging and the key

Judge at T0 and ten minutes later: the labels whose cells show visible dither texture, or
look clearly different in tone from the smooth cells (the F-like ones; you do not know which
they are). `key` scores marked / cells per condition and time: a melt that works is marked
about as often as `F`; `D` is the texture control (marked at both times).

For numbers: `glassine-epdlab-photo.py PLAN PHOTO [PHOTO2]` reads the plan's `bands` lines
and prints, per condition, each band's mean level, its error to the target, and its texture
(the spread of its pixels); the second photo gives the drift.

## Suite `melthist`: is the melt's cloudiness the pixels' own history?

The question (the hypothesis in the melt suite's results): does the grey of a melt depend on how the
pixel got onto its rail and how long ago? The cells, bands, dither and melt drive are the melt
suite's (the own curves, the same frames in every melt arm; no hammer in any arm, it showed no
effect). The arms differ only in the pixels' history before the melt. Every melt (and the F, D
arms) starts at the same frame `a0`; the arms' histories start at different frames so that they
end the wanted rest before it.

| Condition | Cells | Before the melt | Rest before the melt |
|---|---|---|---|
| `R` | 5 | the rail set by the waveform's own GC16 white -> black or white per pixel (a flashing drive through both rails: no A2 history) | about 10 s (the GC16, then idle) |
| `H0` | 5 | the melt suite's history: 11 A2 steps shifting the pattern (= the first run's `MN` without the hammer: the link between the runs) | 0 |
| `H1` | 5 | the same history | 85 frames (1 s) |
| `H3` | 5 | the same history | 255 frames (3 s) |
| `F` | 3 | the same history, ending at `a0` | the GC16 rail -> target at `a0` (the flashing reference) |
| `D` | 2 | the same history, ending at `a0` | nothing: the dither stays (texture control) |

25 cells, 10 empty. The rest means no frame driven for the pixel between the last frame of its
rail set-up and the melt (the panel's own drift is the point). Timeline of the full suite: GC16
38 frames + 850 idle (R's rest, 10.0 s) = `a0` 888, so `H3`'s history runs frames 413..633,
`H1`'s 583..803, `H0`'s, `F`'s and `D`'s 668..888; the melts take at most 5 more frames. About 893
frames: about 10.5 s of drive (plus about 12 s calibration), 5 s of the rest more than the minimum
asked for, the 1 s / 3 s rests cost nothing extra (the histories are started later). Then about
10 minutes of waiting for the second judgment. (The GC16 length depends on the waveform and
temperature: 38 frames at 24 C.)

Judging, the key and the photo tool are as in `melt` (texture or tone at T0 and T10; `bandpx` and
`bands` lines in the plan: `glassine-epdlab-photo.py` reports each condition's band means and
texture spread). The reading: if `R` is smooth and `H0` cloudy, with `H1` / `H3` in between, the
history is the cause (and a rest, or a rail set that erases it, is the fix to find); if all melt
arms are equally cloudy the cause is the own-curve drive itself (the same frames from a rail land
unevenly).

`melthisttest` is the same with a 3-step history, rests 0 / 4 / 12 frames, R's rest 20 frames,
2 cells per condition: about 1 s of drive, a pipeline check.

### Results

Run on the device 2026-12-06 (seed 7, 945 frames, 0 late, valid), judged blind at T0 and T10
(the two judgments were identical):

| Condition | Cells | Marked | Said |
|---|---|---|---|
| `R` (rail by GC16, 10 s rest) | 5 | 5 / 5 | all gritty: the dither is still visible (cell D1 "could almost be both") |
| `H0` | 5 | 5 / 5 | all cloudy: dither gone, greys mottled |
| `H1` | 5 | 5 / 5 | all cloudy |
| `H3` | 5 | 5 / 5 | all cloudy |
| `F` (GC16) | 3 | 0 / 3 | "pretty perfect" |
| `D` (dither kept) | 2 | 2 / 2 | gritty (E6 "clearly still sharply dithered") |

- Nothing changed over the 10 minutes. The label bar at the bottom also looked cloudy.
- The rest (0 / 1 / 3 s) made no difference between `H0`, `H1` and `H3`.
- Hypothesis, not tested: from clean rails (`R`, no history) the melt is too weak to blend the
  dither; with the A2 history it blends, but every pixel's different history gives a different
  response, hence the mottling. The `meltshake` suite below tests whether an equal, recent,
  DC-balanced history gives a smooth grey.

## Suite `meltshake`: does an equal recent history before the melt give a smooth grey?

The question: in `melthist`, a clean rail (`R`) left the dither visible and the mixed A2 history
(`H0`..`H3`) blended it but mottled it. If the blending needs a recent history and the mottling
comes from each pixel's different one, then a history that is the same for every pixel should
blend without mottling. Cells, bands, dither, the own-curve melt (no hammer) and the way every
melt starts together at `a0` are `melthist`'s.

Every arm except `F` and `D` starts like `R`: the pattern set on the rails with the waveform's
own GC16, then the same rest of about 10 s, so every pixel starts with no history. Then the
**shake**: N round trips in which every pixel of the cell, black or white, goes to the opposite
rail and back to its own rail with the waveform's real A2 transitions (a black pixel: black ->
white, then white -> black; a white one the other way round). A rail-to-rail A2 transition takes
the waveform's own frame count (the same number as the history's steps use, `A` frames, about 10),
so a round trip is 2 A frames, with no gap between the transitions, and the net drive of a
round trip is zero for every pixel (the log line `shake:` shows the net, which must be 0).
The melt follows at once, with no rest. The shakes end at `a0` (the fewer round trips, the
later they start, so the rest before the shake is 10 s plus the missing trips).

| Condition | Cells | Before the melt |
|---|---|---|
| `S0` | 5 | no shake: the same as `melthist`'s `R` (the link to that run) |
| `S1` | 5 | 1 round trip |
| `S2` | 5 | 2 round trips |
| `S4` | 5 | 4 round trips |
| `S8` | 5 | 8 round trips |
| `F` | 3 | `melthist`'s history ending at `a0`, then the GC16 (the flashing reference) |
| `D` | 2 | the same history, then nothing (the dither stays; the texture control) |

30 cells, 5 empty. Timeline of the full suite: GC16 38 frames + 850 idle + 8 round trips of 2 A
frames = `a0` about 1048 (A = 10 frames at 24 C: the shakes are 20 frames per trip; the GC16 and A
lengths depend on the waveform and temperature), then the arms: `F`'s GC16 38 frames, the own-curve
melts at most 5. About 1086 frames: about 12.8 s of drive (plus about 12 s calibration), then
about 10 minutes of waiting for the second judgment. `meltshaketest` is the same with a 3-step history, a rest of 20
frames and 0 / 1 / 2 / 3 / 4 round trips, 2 cells per condition: about 1 s of drive, a pipeline check.

Judging, the key and the photo tool are as in `melt`. The reading: smooth cells that grow with the
number of round trips mean an equal history is the fix (and how many trips it takes); cloudy cells
at every N mean the mottling is not the history's difference but the melt drive itself; `S0` marked
as gritty again confirms the link to `melthist`.

### Results

Run on the device 2026-12-06 13:03 (seed 7, 1137 frames, 0 late, valid). The shake's round trip was
12 + 12 A2 frames, with a logged net drive of 0 on the real waveform (23 C). Only the T10 look was
judged (T0 was missed). Marked = visible dither texture or a clearly different tone:

| Condition | Cells | Marked at T10 | Said |
|---|---|---|---|
| `S0` (no shake) | 5 | 5 / 5 | all gritty, as `melthist`'s `R` |
| `S1` (1 round trip) | 5 | 5 / 5 | mixed: B2, A3, E7 cloudy; C3, D4 gritty |
| `S2` (2) | 5 | 5 / 5 | all cloudy, none gritty |
| `S4` (4) | 5 | 5 / 5 | all cloudy |
| `S8` (8) | 5 | 5 / 5 | all cloudy |
| `F` (GC16) | 3 | 0 / 3 | |
| `D` (dither kept) | 2 | 2 / 2 | gritty (C5 "one of the grittiest", first missed in the list) |

- The user: the cloudy cells "definitely improved" over `melthist`, "some look really really good".
  Ranking: best C2, E4, A5 (all `S2`); worst B2, C3, A3 (all `S1`); `S4` and `S8` in between.
- New, not seen in `melthist` (whose cloudiness looked the same in every band): "the darker the grey
  bars were, the worse and noisier it got. The top-most light grey was good to a degree where the
  differences would only matter for solid colors, whereas the darker greys seemed to keep a dither
  pattern always."
- Interpretation (hypothesis, not tested): one round trip is too little, two is the best so far, more
  adds unevenness. With the history evened out, the melt's own limit shows: in the dark bands the white
  minority of the dither is not driven far enough toward the dark grey (the melt is at most about 5
  frames, from the own curves). The `meltstrength` suite below tests longer melts.

## Suite `meltstrength`: do longer melts reach the dark bands?

The question: in `meltshake` two round trips gave the smoothest greys, but the dark bands kept a
dither pattern. Does a stronger melt (more frames than the own curves say) fix them, and does the
number of round trips (2 or 3) still matter? The start, cells, bands, dither, plan lines, judging
(T0 and T10) and photo tool are `meltshake`'s: the pattern on the rails by the waveform's GC16,
about 10 s rest, then the DC-balanced shake ending at `a0`, and every melt starts together at `a0`
(the shakes with fewer trips start later).

The melt: each pixel's drive is the own curves' one-way push off its rail (a white pixel black
frames, a black pixel white frames, per band), its frame count scaled by k. The count is the
own-curve count times k, rounded to nearest (halves up), at least the x1 count, and **clamped at 8
frames**: the last point of the own curves (`MELT_NMAX`, 8 frames); beyond it the curve is only a
guess. The cap is not raised: nothing else limits the melt (the sequences grow as needed). The
frames per band (26 / 22 / 18 / 14, top first):

| k | white pixels | black pixels |
|---|---|---|
| x1 | 2 / 3 / 4 / 5 | 5 / 3 / 2 / 1 |
| x1.5 | 3 / 5 / 6 / 8 | 8 / 5 / 3 / 2 |
| x2 | 4 / 6 / 8 / 8 | 8 / 6 / 4 / 2 |

Clamped: x2 white band 14 (10 -> 8), x2 black band 26 (10 -> 8). The x1.5 counts reach 8 only
where 7.5 rounds up. At 8 frames the own curves land at level 7 (white pixel) or 29 (black pixel):
the scaled melts deliberately drive past their band's grey, which is the point of the test.

| Condition | Cells | Round trips | Melt frames |
|---|---|---|---|
| `T2x1` | 5 | 2 | x1 (= `meltshake`'s `S2`) |
| `T2x15` | 5 | 2 | x1.5 |
| `T2x2` | 5 | 2 | x2 |
| `T3x1` | 5 | 3 | x1 |
| `T3x15` | 5 | 3 | x1.5 |
| `T3x2` | 5 | 3 | x2 |
| `F` | 3 | the history ending at `a0`, then the GC16 (the flashing reference) | |
| `D` | 2 | the history, then nothing (the texture control) | |

35 cells, none empty. Timeline of the full suite: GC16 38 frames + 850 idle + 3 round trips of 20
frames = `a0` 948 (the GC16 and A2 lengths depend on the waveform and temperature), the melts at
most 8 more: about 959 frames, about 11.4 s of drive (plus about 12 s calibration), then about 10
minutes of waiting for the second judgment. `meltstrengthtest` is the same with a 3-step history, a
rest of 20 frames, 2 cells per condition: about 1.6 s of drive, a pipeline check.

Judging: rank the cells from best to worst and say per cell how the dark bands look (the two
darker bands: do they keep a dither pattern, are they noisy or smooth?). A ranking beats yes / no
marks; `judge t0` / `judge t10` may still list the cells whose dark bands show a visible pattern.
The reading: if the dark bands smooth out with k, the melt was too short for them (and the
number of trips shows whether 3 adds unevenness); if no k helps, the dither's leftover is not the
melt's length.

### Result of `meltstrength` (blind eye test, the user; T0 and T10 the same)

- Best cells: all `T3x1` (3 of the 5 `T3x1` cells). Worst: `T2x2`, `T2x15`, `T3x2`, `T3x15`.
- A stronger melt is worse, and 3 round trips beat 2 at x1. In every arm, the best included, the
  three darkest grey tones stay "rather noisy" (the dither is still visible); the light greys are
  perfect in `T3x1`.
- So the dark tones' noise is not the melt being too short; `meltdark` takes `T3x1` as the base.

## Suite `meltdark`: what removes the dither noise in the dark tones?

The question: with `T3x1` (the best start and melt so far) the light grey is smooth and the three
darker bands (22 / 18 / 14) are still noisy. Which change that touches only the dark bands helps?
Every arm is `T3x1` for the light band (26; band 0): the same GC16 rails, about 10 s rest, 3 round
trips ending at `a0`, the own-curve x1 melt at `a0`. The cells, bands, dither, plan lines, judging
(T0 and T10, ranking) and photo tool are `meltstrength`'s. An arm differs in the dark bands only
(bands 1..3), and only from `a0` on (everything before `a0` is `T3x1`'s, frame for frame):

| Condition | Cells | Dark bands (from `a0`) |
|---|---|---|
| `C` | 5 | `T3x1` exactly (the control) |
| `DX2` | 5 | the melt frames doubled (the x2 counts of `meltstrength`, clamped at 8: `T3x2`'s frames in the dark bands) |
| `DBK` | 5 | a white pixel is driven to black first (the panel's own A2 white -> black, uncut), then up from black with the black rail's own-curve count; a black pixel is `C`'s (it is already there) |
| `DSH` | 5 | two more round trips (`meltshake`'s `S2`: to the opposite rail with A2 and back, twice; net drive 0), straight after the 3 trips' end, then the x1 melt: 5 contiguous trips, the melt 4 A2 lengths later than in `C` |
| `DG16` | 5 | the x1 melt, `DK_GAP` (24) idle frames after the longest dark melt, then one area GC16 of the dark pixels, each from its band's level to the same level (one common start frame; the light band stays idle) |
| `F` | 3 | the history ending at `a0`, then the GC16 (the flashing reference) |
| `D` | 2 | the history, then nothing (the texture control) |

30 cells, 5 empty. The melt frames after `a0` per band (26 / 22 / 18 / 14), for the synthetic test
waveform (A2 10 frames, GC16 28; the device's lengths depend on the waveform and temperature), as
"length white pixel / black pixel":

| Arm | 26 | 22 | 18 | 14 |
|---|---|---|---|---|
| `C` | 2 / 5 | 3 / 3 | 4 / 2 | 5 / 1 |
| `DX2` | 2 / 5 | 6 / 6 | 8 / 4 | 8 / 2 |
| `DBK` | 2 / 5 | 13 / 3 | 12 / 2 | 11 / 1 |
| `DSH` | 2 / 5 | 43 / 43 | 44 / 42 | 45 / 41 |
| `DG16` | 2 / 5 | 57 / 57 | 57 / 57 | 57 / 57 |

The full suite is `a0` 938 frames (as `meltstrength`) plus the longest arm, 57: about 995 frames, about
11.7 s of drive (plus about 12 s calibration). `meltdarktest` is the same with a 3-step history, a
rest of 20 frames, 2 cells per condition (a pipeline check).

Judging: as `meltstrength` (rank the cells, say how the dark bands look). The reading: an arm that
beats `C` in the dark bands without costing the light band shows what the dark tones need (more
drive per pixel, a start from black, a longer shake, or a final repaint); if none does, the
leftover is not a drive-shape problem these arms can reach.

### Result of `meltdark` (blind eye test, the user: "much better")

- `DG16` (the x1 melt, then one GC16 of each dark pixel from its band's level to the same level): all 5
  cells almost free of noise and cloudiness, but the tones shifted: the two top bands look the same
  ("the lightest grey simply isn't there"), the darkest bar is not dark enough.
- `DBK` (white pixels to black first, then melted up): best overall (3 of 5 cells), some dark noise left.
- `C` and `DX2`/`DSH` worst, `F` as expected.
- The reading: a GC16 transition from a level to the same level assumes the pixel is already exactly at
  that level; after the melt it is not, so the result lands off-level. `meltdark2` starts the GC16 from
  a known rail instead.

## Suite `meltdark2`: a final GC16 from a known rail

Everything up to `a0` is `meltdark`'s (so are the cells, the bands, the dither, judging and the photo
tool), and the light band (26) is `T3x1` in every arm. The dark bands (22 / 18 / 14) from `a0` on:

| Condition | Cells | Dark bands (from `a0`) |
|---|---|---|
| `DBK` | 5 | `meltdark`'s `DBK`, frame for frame (the reference) |
| `DG16` | 5 | `meltdark`'s `DG16`, frame for frame (the reference for the tone shift) |
| `G16B` | 5 | the x1 melt, then the A2 (uncut) white -> black transition of the panel as a drive to the black rail, idle, then one area GC16 from black to the band's level |
| `G16W` | 5 | the same via the white rail (A2 black -> white, then GC16 from white to the band's level) |
| `BKG` | 5 | `DBK`'s approach without the melt-up: a white pixel is driven to black with the A2 (uncut), a black pixel stays, idle, then one GC16 from black to the band's level |
| `F` | 3 | the history ending at `a0`, then the GC16 (the flashing reference) |
| `D` | 2 | the history, then nothing (the texture control) |

30 cells, 5 empty. The rail drive is the panel's own uncut A2 transition (not the GC16 waveform's
level -> rail path: that one, too, assumes a known start level, which the melted pixel lacks; the A2
swing is a saturating drive). The idle: every GC16 pass starts at one common frame after `a0`, the
same as `meltdark`'s `DG16` (the longest dark melt plus 24 frames, 29 for the synthetic test waveform);
a pixel is on its rail for at least `DK_RGAP` (6) idle frames before it (at least 14 for the synthetic
waveform: the longest melt plus an A2 transition is 15 frames; `BKG`'s black pixels wait the whole 29). Should an A2 transition be long enough
to need more, the common start moves later for the whole suite (the test checks it equals `meltdark`'s
for the test waveform).

Frames after `a0` per band (26 / 22 / 18 / 14), synthetic test waveform (A2 10 frames, GC16 28), as
"length white pixel / black pixel":

| Arm | 26 | 22 | 18 | 14 |
|---|---|---|---|---|
| `DBK` | 2 / 5 | 13 / 3 | 12 / 2 | 11 / 1 |
| `DG16`, `G16B`, `G16W`, `BKG` | 2 / 5 | 57 / 57 | 57 / 57 | 57 / 57 |

The suite is `a0` 938 frames plus 57: about 995 frames, about 11.7 s of drive (plus about 12 s
calibration), the same as `meltdark`. `meltdark2test` is the same with a 3-step history, a rest of 20
frames, 2 cells per condition (a pipeline check).

Judging: as `meltdark` (rank the cells, say how the dark bands look and whether the top two grey bands
differ and the darkest bar is dark enough). The reading: if `G16B` or `G16W` keep `DG16`'s smoothness
and the tones come back, the shift was the unknown start level; if `BKG` is as good, the melt is not
needed in the dark bands.

## DBK as the run end

Blind eye tests (`meltstrength`, `meltdark`, `meltdark2`) decided: DBK, with `T3x1` for the light greys, beat
every other arm, in `meltdark2` in all 5 cells, with better contrast than a full GC16; a GC16 from a rail, or
from a level to the same level, landed off tone. It is the end of a motion run now (`run_end=melt`, the
default; `docs/knobs.md`, "Run end"): the engine's `EPD_MELT` mode, whose table `src/epd-melt.h` builds and
`epdlab-test` compares with `meltdark`'s DBK frame for frame in the four bands.

The suites measured four bands, 26 (light) and 22 / 18 / 14 (dark). The engine needs a rule for every grey
level, and takes it from the own curves. From the white rail the melt needs 2 frames for level 26 and for
24 (the count that lands nearest: 3 frames would land on 21.5), 3 for level 22, 4 for 18, 5 for 14; the dark
bands are the ones whose melt from white takes 3 frames or more. So dark is level 22 and below
(`EPD_MELT_DARK_MAX`), light is 24 and above, which is the split the suites used (26 light, 22 dark) with
the one level between them, 24, put with the light band whose frame count it shares. Levels 2 and 4 are
dark: they go to black with the A2 and need no white frames. A black or white target is not a grey and
keeps the GC16's cells.

## Suite `meltrail`: does the melt look like one system, with no flash for black and white?

The first daily use of `run_end=melt` ("DBK as the run end") showed white areas flashing to black with ghosts of
the text that had scrolled by, while the greys melted: two systems at once. The melt had replaced only the cells
of a grey target; black and white targets kept the GC16's cells. `meltrail` compares that with a unified end:
the black and white targets get `N` frames into their own rail instead of a GC16 (`melt_rail`, `docs/knobs.md`,
"Rail frames and payback in the melt"), for the pixels the scroll touched.

Every cell shows the situation of the daily use: black text lines (10 px a line) on a white, a light grey
(level 26) and a dark grey (22) area. The programs, all cells in parallel, frame by frame:

1. 12 isolated white pulses on every pixel (one white frame, one idle: the hammer's shape): a white-ward
   record of +12, so the payback of `RP4` has something to pay;
2. 16 A2 steps of a scroll, a step a period (the A2's length and 6 idle frames): the text moves 7 px a step, the
   greys are the dithered picture on the rails, the last step the picture itself; the first step starts from
   the calibrated white;
3. a rest of 24 frames (0.3 s);
4. the run end of the arm, the same frame for every cell.

| arm | cells | the run end |
|---|---|---|
| `G` | 5 | the GC16's own cells for every pixel, the flashing control of today's `run_end=gc16` (no payback, unlike the daemon's `dc_pay_run`) |
| `M` | 5 | `run_end=melt` as shipped: the greys melt (`epd_melt_table_r` with `melt_rail=0`), black and white targets keep the GC16's cells |
| `R2` | 5 | the greys as `M`; white on white 2 white frames, black on black 2 black frames, no GC16 and no flash; pixels the scroll never touched are not driven |
| `R4` | 5 | the same with 4 frames |
| `R8` | 5 | the same with 8 frames |
| `RP4` | 5 | `R4` plus the payback inside the melt: `dc_pay_melt=4` from each pixel's own record (the white pulses, the A2 steps' net drive and the cell's own drive), the extra black frames where `epd_melt_pay_cell` puts them |

The arms are the engine's own table cells (`epd_melt_table_r`), so `epdlab-test` compares each arm with the
engine's `EPD_MELT` frames over a cell, frame by frame, including `RP4` against the engine's payback. With 30
cells of 35 the other five are empty. The whole drive is about 330 frames (4 s), plus the calibration.

Judge **t0 only** (the second look is skipped: the question is about the picture at the end of the drive):

- do ghosts of the scrolled text remain, in the white area or around the text, and which arm has the fewest;
- is there a flash of the white or the black areas at the run end (the `G` cells flash by construction);
- does the cell look like one system (the greys and the text/white behaving alike), or two.

Name the labels with ghosts or two systems, or rank the cells from the calmest down; `key` decodes after.

```sh
glassine-epdlab start meltrailtest 1 dry      # the pipeline check, rails off
glassine-epdlab start meltrail 7              # ~4 s of drive
glassine-epdlab judge t0 A3 C5 ...            # none: judge t0
glassine-epdlab key
glassine-epdlab end
```

## Suite `meltmatch`: which frame sequence lands a grey like the GC16 does?

The melt run end (`run_end=melt`, "DBK as the run end") rounds the own curve's frame count to a whole frame, and the counts land
dark: from black 1 / 2 / 3 white frames reach about 12 / 17 / 21, the targets 14 / 18 / 22. In daily use ("images come out a little
too dark after the melt; during motion and after a GC16 they look lighter") the melt is darker than the GC16 it replaced. The GC16
reaches its levels with mixed sequences (push, pull, pause), not with counts. The engine takes explicit sequences
(`melt_seq`, `docs/knobs.md`, "Frame sequences instead of counts"); this suite shows candidates side by side with the GC16's own
result, so the eye names the sequence to use. No photos.

The picture is seven blocks down the panel, one per target level: **26, 24** (light: varied from white), **22, 20, 18, 14, 10**
(dark: varied from black). A block is a **bar** (the whole width, 48 px) painted by the waveform's GC16 and, directly under it, a row of
**candidate cells** (144 x 144 px, 8 px apart, 4 to 8 of them), each melted by a sequence of its own. The level is written at the left of
the block; a number 1..N stands under every cell. The bar and the cells show the same dithered picture of the level, brought to its
rails the way a motion run does (`meltrail`'s preamble without the text): 12 isolated white pulses on every pixel (the hammer's shape),
16 A2 steps that shift the dither 3 px each and end on the unshifted pattern (every pixel on its rail), 24 idle frames (~0.3 s). Then,
at the same frame for the whole panel, the arm:

- the bar: the waveform's GC16 from the pixel's rail to the level (what `run_end=gc16` paints);
- a cell of a dark row: a pixel on black takes the candidate's sequence; a pixel on white first goes to black with the panel's uncut A2
  (the DBK step stays) and then takes the same sequence;
- a cell of a light row: a pixel on white takes the candidate's sequence (black frames); a pixel on black keeps today's count of white
  frames, so only the white-start pixels, the majority of a light level, differ between the cells.

The cells are the engine's own cells: `epdlab-test` runs every candidate as the engine's `EPD_MELT` update with `melt_seq` set to its
sequence and every bar as its `EPD_GC16` update, over the same pixels, and the frames are equal word for word. The whole drive is ~330
frames (4 s) on the test waveform, a little more with the real GC16, plus the calibration.

**The candidates.** They are proposed with a simple model of the own curves (`src/epd-melt.h`); it only proposes, the eye decides.
The model has one latent position `u` along the rail's own curve, in frames from the rail: a push frame (W from black, B from white)
adds 1, a pull frame (the other colour) takes back 0.5 of one frame, an idle frame changes nothing, `u >= 0`, and the level is the
curve at `u`. A pure count of n frames is then the curve itself. Per target:

1. the pure counts n - 1, n and n + 1, where n is today's count (`epd_own_n`); one that leaves the pixel where it is is left out
   (the curve from white is flat for the first frame, so one black frame does nothing);
2. mixed sequences (a push first, at most 8 frames, at most 2 pulls, at most 1 idle, no two pulls in a row) whose model level is within
   3.5 of the target, nearest first, one for each shape (its counts and where the first pull or idle stands: early, middle, late), at
   most 3 on each side of the target and at most 1 with an idle.

A mixed sequence is the same position `u` as a pure one and can land between the counts; where the pull or the pause stands is what
the model does not know, so the same counts appear with the pull early, in the middle and late. In the notation of the key (W white, B
black, 0 idle):

| target | rail | candidates (model level in brackets) |
|---|---|---|
| 26 | white | BB (26, today's), BBB (21.5), B0B (26), BBW (28), BBBW (23.8), BBWB (23.8), BBWBW (26) |
| 24 | white | BB (26, today's), BBB (21.5), BBBW (23.8), BBWB (23.8), B0BBW (23.8), BBWBW (26) |
| 22 | black | WW (17), WWW (21, today's), WWWW (25), W0WW (21), WBWWW (23), WWWBW (23), WWWWB (23), WBWBWW (21) |
| 20 | black | WW (17), WWW (21, today's), WWWW (25), W0WW (21), WBWW (19), WWWB (19), WBWBWW (21), WWWBWB (21) |
| 18 | black | W (12), WW (17, today's), WWW (21), W0W (17), WBWW (19), WWWB (19), WBWBW (17), WBWBWW (21) |
| 14 | black | W (12, today's), WW (17), WBW (14.5), W0BW (14.5), WBWB (12), WBWBW (17) |
| 10 | black | W (12, today's), WW (17), WBWB (12), W0BWB (12) |

Level 10 is below what one white frame reaches (12):
the model has few ways down, so the row has only four cells.

**Blind.** The order of the candidates in a row is shuffled by the seed (a different seed, another order); the numbers under the
cells say nothing about the sequence, and the key decodes them after the judgment. The bar is always on top.

**Judging.** One look at the drive's end (the second look is skipped). Per row, look at the bar and name the candidate whose grey is
closest to it, in the same call or several (the last pick of a row wins; a row not named is not judged; `c0` says no candidate
matched):

```sh
glassine-epdlab judge t22 c3 t18 c5 t14 c2 t26 c1 t24 c4 t20 c1 t10 c0
glassine-epdlab key
```

Level 10 is written `t10` here, like the other levels: this suite has no judgment times. `key` lists every row's candidates in the
order they stand in on the panel (`c1`, `c2`, ... with the sequence, the model level and which one is today's count), the picks, and the
picks as the line for the daemon:

```
melt_seq=26w:BBBW,22b:WWWBW,18b:WBWW,14b:WBW
```

Write that line to the daemon's control FIFO (or `@melt_seq=...` in eink.conf, or `GLASSINE_MELT_SEQ`) to try it live; the sequences take
effect at the next run end.

```sh
glassine-epdlab start meltmatchtest 1 dry      # the pipeline check, rails off
glassine-epdlab start meltmatch 7              # ~4-5 s of drive
glassine-epdlab judge t22 c3 t18 c5 ...        # per target the candidate closest to its bar
glassine-epdlab key
glassine-epdlab end
```

## Suite `meltmatch2`: round 2 of the sequence match

Round 1 (`meltmatch`, blind, 23 C, from the motion history of the suite; picks per target) showed that the model behind its
candidates was off from black. The picks, and `melt_seq` as it was run live after them:

| target | rail | round 1 pick |
|---|---|---|
| 26, 24 | white | `BBWBW` (both) |
| 22, 20 | black | none matched; every candidate, `WWWW` (model 25) included, was darker than the GC16's bar |
| 18 | black | `WWW` (the closest, not perfect) |
| 14 | black | none; `WW` was close |
| 10 | black | `WW` |

`meltmatch2` has the same layout, flow, judge and key as `meltmatch` (read that section first: the bar from the GC16 on top, the
candidate cells under it, shuffled blind by the seed, `judge tLEVEL cN`, `key` prints a `melt_seq=` line that merges with the live
one), with these differences:

- nine rows, top of the view first: **26, 24** (from white), **22, 20, 18, 16, 14, 12, 10** (from black). To fit nine rows the cells are
  112 px square (8 px apart) and the bar is 48 px high; `meltmatch` has the same cells now, with its seven rows spread out.
- the candidates are listed by hand around the picks, eight in every row, the one that runs today first (`key` marks it `(live)`: the `melt_seq` entry of round 1, else today's count; the cell
  of the row that is live today is a cell like the others, its position is shuffled). Every sequence is at most 7 frames, well
  within `melt_seq`'s 12 (`EPD_MELT_SEQMAX`) and the suite's 8 (`MM_MAXLEN`); the engine's limit needed no raising.
- the model that proposes them is re-fitted: from black the curve is no longer the photo curve of `src/epd-melt.h` (the engine's
  counts are untouched) but a curve fitted to the picks, `mm_cur_black2` in `src/glassine-epdlab.c`:

| white frames from black | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| photo curve (round 1's model) | 0 | 12 | 17 | 21 | 25 | 26.5 | 28 | 28.5 | 29 | |
| re-fitted, level reached | 0 | 5 | 11.5 | 17.5 | 19.5 | 21.5 | 23 | 24.5 | 26 | 28 |

Fit: `WW` landed about 10 (it matched 10, was close to 14) so 11.5; `WWW` was the closest to 18 so 17.5; `WWWW` was darker than both
the 20 and the 22 bars so below 20 (19.5); one white frame from black reaches less than 10 (5). The points from 5 frames on are a
guess (about 2 levels a frame, flattening) that the 22 / 20 rows test. A pull frame still takes back half a frame, an idle frame
changes nothing; the curve from white is the photo's (`BBWBW` stayed the pick). It only proposes: the eye decides.

| target | rail | candidates (re-fitted model level in brackets) |
|---|---|---|
| 26 | white | `BBWBW` (26, live), `BB` (26), `BBW` (28), `BBWBWW` (28), `BBWB` (23.8), `BBWBWB` (21.5), `BBBW` (23.8), `BBB` (21.5) |
| 24 | white | `BBWBW` (26, live), `BB` (26), `BBWB` (23.8), `BBWBWB` (21.5), `BBB` (21.5), `BBBW` (23.8), `BBWBWW` (28), `BBWBBW` (21.5) |
| 22 | black | `WWWW` (19.5, live), `WWWWW` (21.5), `WWWWWW` (23), `WWWWWWW` (24.5), `WWWWBW` (20.5), `WWWWWB` (20.5), `WWWW0W` (21.5), `WBWWWWW` (22.2) |
| 20 | black | the same eight as 22 |
| 18 | black | `WWW` (17.5, live), `WW` (11.5), `WWWB` (14.5), `W0WW` (17.5), `WBWWW` (18.5), `WWWBW` (18.5), `WWWWB` (18.5), `WWWW` (19.5) |
| 16 | black | `WW` (11.5, live), `WBWW` (14.5), `WWBW` (14.5), `WWWB` (14.5), `WWW` (17.5), `W0WW` (17.5), `WWWBW` (18.5), `WBWWW` (18.5) |
| 14 | black | `WW` (11.5, live), `WWBW` (14.5), `WBWW` (14.5), `WWWB` (14.5), `WW0W` (17.5), `WWW` (17.5), `W0W` (11.5), `WBW` (8.2) |
| 12 | black | `W` (5, today's count), `WW` (11.5), `W0W` (11.5), `WWWBB` (11.5), `WBWW` (14.5), `WWBW` (14.5), `WWWB` (14.5), `WBW` (8.2) |
| 10 | black | `WW` (11.5, live), `W` (5), `WBW` (8.2), `WWB` (8.2), `W0W` (11.5), `WBWW` (14.5), `WWBW` (14.5), `WWW` (17.5) |

Several candidates share a model level (the model does not know where a pull or a pause stands); the eye does.

```sh
glassine-epdlab start meltmatch2test 1 dry     # the pipeline check, rails off
glassine-epdlab start meltmatch2 7             # ~4-5 s of drive
glassine-epdlab judge t22 c3 t18 c5 t16 c2 ... # per target the candidate closest to its bar, c0 = none
glassine-epdlab key                            # prints the melt_seq= line of the picks
glassine-epdlab end
```

`epdlab-test` runs every candidate cell of both suites as the engine's `EPD_MELT` update with `melt_seq` set to its sequence, and
every bar as its `EPD_GC16` update (54 + 81 runs), frame for frame.

## Suite `meltmatch3`: round 3 of the sequence match

Round 2 (`meltmatch2`, blind, 24 C, from black after the DBK A2; 26 from white) narrowed every row to a gap between two sequences.
"Darker" and "lighter" are against the GC16's bar:

| target | rail | darker than the bar | lighter than the bar |
|---|---|---|---|
| 22 | black | `WWWW`, `WWWWWB`, `WWWWBW` | `WWWWW`, `WWWW0W`, `WWWWWW`, `WBWWWWW`, `WWWWWWW` |
| 14 | black | none matched; `WWBW`, `WWWB` | `WW0W`, `WWW` |
| 10 | black | `WWB`, `WBW`, `W` | `WWW`, `WWBW`, `W0W`, `WBWW`, `WW` |
| 26 | white | `BBWBW` was not chosen | `BBWBWW` matched but a tad too light |
| 18 | black | `WWW` (round 1's closest) | `WWWW` matched but a little too light |

Matched exactly: 24 `BBWBW`, 20 `WWWW`, 16 `W0WW`, 12 `WW` (`WBWW`, `WWWB`, `WWBW` and `W0W` looked the same).

`meltmatch3` has the layout, flow, judge and key of `meltmatch2`, with these differences:

- five rows, top of the view first: **26** (from white), **22, 18, 14, 10** (from black); the rows that matched are not asked again.
  With five rows the cells are 144 px square (8 px apart, 272 px between the rows), the bar 48 px high. `meltmatch` and `meltmatch2` keep their
  112 px cells.
- eight cells in every row: **c-numbers are shuffled by the seed like before, but two of them are references**: the darker and the
  lighter end of the gap above (`key` marks them `(reference: the darker end ...)` / `(... the lighter end ...)`), and six
  candidates that stand between them by the model. The row is meant to be read as a ladder: where do the references fall against the bar
  (the darker one should be darker, the lighter one lighter, else the bracket moved) and which candidate between them lands on it.
  `c0` still means none of them. A pick of a reference end is a valid pick (it goes into the `melt_seq=` line like the others).
- the candidates are fractional steps: a pull frame (the other colour) takes back about half a frame, an idle frame a fifth, so
  `WWWW00W` stands at 4.6 white frames, `WWWWWB` at 4.5, `WWWW0W` at 4.8. Several share a model level and differ in order (where the
  pause or the pull stands): round 2 showed that order matters beyond what the model knows (`WWWW0W` was lighter than the bar, `WWWWWB` darker),
  so the same level in several orders is the point of the row, not a flaw. Every sequence is at most 7 frames (`melt_seq` takes 12,
  `EPD_MELT_SEQMAX`; the engine needed no change).
- the model is re-fitted to round 2 (`mm_cur_black3`, `mm_cur_white3`, an idle frame costs `MM_IDLE`):

| white frames from black | 0 | 1 | 1.5 | 2 | 2.5 | 2.8 | 3 | 4 | 5 | 6 | 7 | 8 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| round 2's curve | 0 | 5 | | 11.5 | | | 17.5 | 19.5 | 21.5 | 23 | 24.5 | 26 | 28 |
| round 3's curve, level reached | 0 | 5 | 9 | 11.5 | 13 | 16 | 17 | 20 | 23 | 25 | 26.5 | 28 | 29.5 |

  From white (black frames pushing): 30 at 0 and 1, 27 at 1.5, 24.5 at 2, 21 at 3, 17 at 4, 10 at 6, 7 at 8 (the photo curve had 26 at 2).
  It rises slowly to 2.5 frames, steeply to 3, then about 3 levels a frame; `epdlab-test` checks that every observation above lies on
  its side of its bar by the model. It only proposes: the eye decides.

| target | rail | cells (model level in brackets): the references first, then the candidates |
|---|---|---|
| 26 | white | `BBWBW` (24.5, darker end), `BBWBWW` (27, lighter end), `B0BWBW` (25.5), `BB0WBW` (25.5), `BBW0BW` (25.5), `BBWB0W` (25.5), `BB0WB0W` (26.5), `BBW0B0W` (26.5) |
| 22 | black | `WWWWWB` (21.5, darker end), `WWWW0W` (22.4, lighter end), `WWWW00W` (21.8), `WW0WW0W` (21.8), `WWW0WW` (22.4), `W0WWWW` (22.4), `WWBWWW` (21.5), `WWWBWW` (21.5) |
| 18 | black | `WWW` (17, darker end), `WWWW` (20, lighter end), `WBW0W0W` (17.3), `WWBW0W` (17.9), `WBW0WW` (17.9), `WBWWW` (18.5), `WWWBW` (18.5), `W0WW0W` (18.8) |
| 14 | black | `WWBW` (13, darker end), `WW0W` (16, lighter end), `WBWW` (13), `WWWB` (13), `W00WW` (14), `W0W0W` (14), `WW00W` (14), `WBW0WBW` (16) |
| 10 | black | `WWB` (9, darker end), `W0W` (10.5, lighter end), `WBWBWB` (9), `W00W` (9.5), `WB00WBW` (9.5), `WWBB00W` (9.5), `WBW0WB` (10.5), `W0WBBW` (10.5) |

The two ends of a row bracket its target by the model (the test checks that); a candidate may tie with an end in the model and differ in order.

```sh
glassine-epdlab start meltmatch3test 1 dry     # the pipeline check, rails off
glassine-epdlab start meltmatch3 7             # ~4-5 s of drive
glassine-epdlab judge t22 c3 t18 c5 t14 c2 ... # per target the candidate closest to its bar, c0 = none
glassine-epdlab key                            # prints the melt_seq= line of the picks
glassine-epdlab end
```

`epdlab-test` runs every candidate cell of the three suites as the engine's `EPD_MELT` update with `melt_seq` set to its sequence, and
every bar as its `EPD_GC16` update, frame for frame.

## Suite `dcleak`: how much DC residue does one-way drive leave, and how fast does it leak?

The daemon keeps a per-pixel DC record (+1 a white frame, -1 a black frame; `dc_wide`: 16 bits or +-127) and
pays a white-ward surplus back with extra black frames (`docs/knobs.md`, "DC payback"). The record is unbounded
in the code. The film's residual charge probably relaxes over time and saturates, so a record that keeps every
frame forever overstates the debt. The `dc` suite showed the residue is real (a lasting one-way drive left
retention one balanced GC16 did not erase); it did not vary the time since the drive, and its drive was isolated
pulses (n up to 20000) that took 12 minutes. `dcleak` measures the amount D and the wait W on their own, so the
record's saturation and leak can be sized from data.

The drive is pure DC without an optical change, as the `hammer_idle` finding allows (extra white drive on a
saturated white does not grey it): white frames on a white pixel (white-ward), or black frames on a black one
(black-ward). It comes in chunks of 64 frames with 8 idle frames between, so the panel is not held on one rail for
long; D = 1024 is 16 chunks, 1144 frames (13.5 s). Every cell starts from the calibrated white; the programs run
in parallel frame by frame (the drive is per pixel, so groups cost no extra time).

The wait W is the idle time from a cell's last drive frame to the reveal. Every program is laid out from the end,
so all the waits end at the same frame (the reveal), the longest wait is driven first and the panel idles
between. The reveal is one balanced GC16 for every cell: the waveform's own white to a mid grey (level 16 of 30)
on the left half of the cell and white to a light grey (level 24) on the right half. Residue then shows as a
lighter or darker patch against the `C` cells, which were never driven.

| Condition | Cells | Drive | W |
|---|---|---|---|
| `C` | 4 | nothing (D = 0, the control) | - |
| `D64a` | 3 | 64 white frames (1 chunk) | 5 s (424 frames) |
| `D256a`, `D1024a` | 4 + 4 | 256 (4 chunks), 1024 (16 chunks) white frames | 5 s |
| `D256b`, `D1024b` | 3 + 4 | the same | 2 min (10169 frames) |
| `D256c`, `D1024c` | 3 + 4 | the same | 15 min (76271 frames) |
| `B256a` | 3 | black-ward: an uncut A2 to black, 256 black frames in 4 chunks, an uncut A2 back to white | 5 s from the last chunk |
| `H256a` | 3 | the control of `B256a`: the same A2 round trip and the same hold, no black frames | 5 s |

The black-ward arm needs the pixel on the black rail, so it goes there and back with the A2; `H256a` has the same
round trip, hold and wait, so the difference between `B256a` and `H256a` is the 256 black frames alone. The
cells are 35 of 35, no empty ones. Counts: four cells for the conditions the question rests on (D = 1024 at
every W, D = 256 at 5 s), three for the rest. D = 0 has no W, one control group serves every W.

Timeline of the full suite: 77415 frames from the first drive frame to the reveal (the `D1024c` cells' 1144 drive
frames plus their 76271-frame wait), then the reveal's GC16 (28 frames on the test waveform; the daemon's real
waveform has its own length). That is about 15.2 min of drive plus about 12 s of calibration: **about 15.4 min,
nearly all of it idle**. `start` prints the exact figure. The waits are counted in frames at 11.8 ms; a panel
running at 11.76 ms a frame (85 Hz) shortens them by 0.3 % (the log's ms a frame says).

Judge once, at the end of the drive (no second look): rank the cells by how visible the patch is against the cells
around it, strongest first, separately for the two halves (`judge mid LABEL...` for the left halves,
`judge light LABEL...` for the right halves; an unnamed cell shows no patch; `t0` and `t10` are the same two
slots). The order given is kept. `key` prints every cell's drive (white-ward or black-ward, n, chunks, W), the
ranking, and per condition the ranks of its cells and the mean rank (an unnamed cell counts as one below the last
named). What to read: the D = 0 cells give the floor; the patch strength against D (64, 256, 1024) at 5 s gives the
saturation; against W (5 s, 2 min, 15 min) at D = 1024 and 256 the leak; `B256a` against `H256a` the black-ward
side. `dcleaktest` is the same program with 4-frame chunks and waits of 40 / 80 / 160 frames (seconds; a
pipeline check).

In `dcleak` the panel is scanned for the whole run: during a wait every cell gets a neutral frame at the frame rate
(phase 00, nothing driven, the rails up). The wait is therefore a neutral-scanned one, not an unpowered one. Whether the
neutral frames themselves drain residue is the question of `dcdrain` (next section).

```sh
glassine-epdlab start dcleaktest 1 dry        # the pipeline check, rails off
glassine-epdlab start dcleak 7                # ~15.4 min, mostly idle: leave the device alone
glassine-epdlab judge mid B3 C5 ...           # the left halves, strongest patch first
glassine-epdlab judge light C5 ...            # the right halves
glassine-epdlab key
glassine-epdlab end
```

## Suites `dcdrainoff`, `dcdrainburst`, `dcdrainscan`: do neutral (0 V) frames drain the residue?

Power is panel-wide: the rails are up while frames are scanned and down when the stream stops. A cell cannot be
unpowered while its neighbour is scanned, so the wait mode is a property of the run, not of a cell. The question
therefore gets one run per mode (a separate suite family, so `dcleak`'s single run and its 35 cells stay as they are),
with the same cells in each:

| Suite | During the 2 min wait | Panel on |
|---|---|---|
| `dcdrainscan` | neutral frames the whole wait (the rails up; what `dcleak` does) | whole run, 11344 frames, ~134 s |
| `dcdrainoff` | the first run ends 3 idle frames after the last drive frame; the stream stops and the rails drop after its linger; nothing is scanned for the rest of the wait; a second run starts at the reveal | 1178 frames, ~14 s (the drive and 3 frames) |
| `dcdrainburst` | 256 neutral frames (~3 s) right after the drive, then the rails down for the rest of the wait | 1434 frames, ~17 s |

Cells in each run (35, blind, shuffled): `C` 7 (nothing driven), `D256a` 14, `D1024a` 14 (the `dcleak` chunks of
64 frames, `a` = the one wait, 2 min = 10169 frames). The reveal is the single one of `dcleak` (mid grey left,
light grey right) and there is one look, ranked as there (`judge mid ...`, `judge light ...`). The key prints the
wait mode. Run all three (about 2.4 min each with the calibration) and compare the ranking of `D1024a` against `C`
across the runs: a neutral scan that drains shows `scan` weaker than `off`; if `burst` already matches `scan`, the
drain is quick. The comparison across runs is not blind (the mode is known), the cells within a run are.
`dcdrainscan` is the same programs as `dcleak`'s with one wait, so it also checks the two suites agree.

Cost of scanning, read from the log: the run prints the panel-on frames (`panel on: ... frames scanned`) and this
process's CPU seconds in the run with the percentage of one core while scanning. It also logs the battery's
`current_now` once in the middle of the wait (`scan`: with the panel scanned; `off`, `burst`: with the rails down), so the
difference between the runs is the scanning's electrical cost (a rough number, and only meaningful off the charger).
The host tests do not measure either; `dcdrain*test` run the same schedule with 4-frame chunks and an 80-frame wait
as the pipeline check, and decode that nothing is driven in the frames that are not played.

```sh
glassine-epdlab start dcdrainofftest 1 dry     # the pipeline check
glassine-epdlab start dcdrainscan 7            # then judge mid / light, key, end; again with dcdrainoff and dcdrainburst
```

## Run sheet

On the device, as root, with the session running on the mainline kernel, charged to
at least 40 %, the cover open, and the device left alone (no touching: the daemon is
replaced for the length of the run).

```sh
# 1. bind both binaries over the installed ones (a new image installs them for good)
mount --bind /path/to/glassine-epdd-desktop /usr/sbin/glassine-epdd-desktop
mount --bind /path/to/glassine-epdlab       /usr/sbin/glassine-epdlab
echo reexec > /run/glassine-epdd-desktop.ctl       # the daemon runs the new binary

# 2. pipeline check (rails off, nothing changes on the panel; seconds with dctest)
glassine-epdlab start dctest 1 dry
glassine-epdlab start melttest 1 dry                # (or the melt suite's own pipeline check, ~1 s)
glassine-epdlab key                                 # (a dry plan; no need to judge)

# 3. the run (a seed fixes the shuffle; omit it for a random one)
glassine-epdlab start dc 7                          # prints the expected time, then waits ~12 min
glassine-epdlab start melt 7                        # the melt suite: ~7 s of drive (the dither melt; see the section)
glassine-epdlab start melthist 7                    # the melt history suite: ~10.5 s of drive
glassine-epdlab start meltshake 7                   # the shake suite: ~12.8 s of drive
glassine-epdlab start meltstrength 7                # the melt strength suite: ~11.4 s of drive (judge: rank, dark bands)
glassine-epdlab start meltdark 7                    # the dark-band suite: ~11.7 s of drive (judge: rank, dark bands)
glassine-epdlab start meltdark2 7                   # the dark-band suite, GC16 from a rail: ~11.7 s of drive (judge: rank, dark bands, tones)
glassine-epdlab start meltrail 7                    # the run end with and without rail frames: ~4 s of drive (judge t0 only: ghosts, flash, one system)
glassine-epdlab start meltmatch 7                   # the sequences against the GC16's bar: ~4-5 s of drive (judge tLEVEL cN per target row, see the section)
glassine-epdlab start meltmatch2 7                  # round 2 of it, nine rows: ~4-5 s of drive (the same judge and key)
glassine-epdlab start meltmatch3 7                  # round 3, five rows, bigger cells: ~4-5 s of drive (the same judge and key)
glassine-epdlab start dcleak 7                      # DC residue against drive and wait: ~15.4 min, mostly idle (judge mid / light: rank the patches)

# 4. T0: look at once, judge. Write down the labels that look greyer OR lighter than white
#    (melt: the labels with visible dither texture or a clearly different tone)
glassine-epdlab judge t0 A3 C5 ...                  # none: glassine-epdlab judge t0

# 5. T0 + 10 minutes: look again, judge again (the second and last judgment)
glassine-epdlab judge t10 A3 ...

# 6. decode: the plan and the score per condition and per time
glassine-epdlab key

# 7. give the panel back
glassine-epdlab end                                 # rails on, a full refresh
```

For a photo measurement copy `/run/glassine-epdlab.plan` off the device and run
`glassine-epdlab-photo.py PLAN PHOTO` on the host.

## If something goes wrong

- The epdlab hands the panel back by itself when the drive is over, or when it fails to
  start (the log says `failed:` and why), or when its alarm fires (1.3 times the
  expected drive plus two minutes).
- To stop early: `kill -ALRM $(pidof glassine-epdlab)` execs the daemon back at once
  (still in the dry run: then `glassine-epdlab end`).
- `glassine-epdlab end` always works once the daemon is back: it writes `dry=off`
  and `full`.
- The daemon does not come back: `echo reexec > /run/glassine-epdd-desktop.ctl` if
  the FIFO answers, otherwise restart the session, otherwise reboot. The panel keeps
  its last image either way, and the next start of the daemon refreshes it.
- A run with frames missing on the wire is marked `INVALID RUN` in the log: discard it.
  A frame that flipped late is noted (`valid ... some flipped late`).
