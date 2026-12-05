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
| `glassine-epdlab judge [t0\|t10] [LABEL...]` | the labels that look different from the white around them (greyer or lighter; the `melt` suite asks for visible dither texture or a clearly different tone instead). No label: none. Recorded per time; the last call per time wins |
| `glassine-epdlab key` | the plan (which cell is which) and the score per condition and per judgment time |
| `glassine-epdlab end` | rails on (`dry=off`) and a full refresh |

Suites: `melt`, `melttest`, `dc`, `dctest` (below), `static`, `arrival`, `grey`, `grey2`, `topup`, `heal`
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
picture that is stable after 10 minutes? And does the panel's own grey mode do it as well?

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
| `MH` | 5 | H | the own curves (below): n frames from the rail toward the target, one way |
| `MN` | 5 | N | the same |
| `RH` | 3 | H | the waveform's own grey mode, rail level -> target level at the device temperature (below) |
| `RN` | 3 | N | the same |
| `F` | 4 | H | a full GC16, rail level -> target level (the flashing reference) |
| `D` | 3 | H | nothing: the dither stays (the control, residue at its largest) |

The other 12 cells are empty (no label). `melttest` is the same with a 3-step history, a
16-frame precondition and 4 frames of rest, and 2 cells per condition: about 1 s of drive.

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
because only those are GC16 states (the strip under the grid is 30 - 2k): the F and R arms
can only reach those, so the targets are 26, 22, 18, 14 and not the 15 / 27 of the first
sketch. Nothing above 26 is reachable from white (n = 1 is the dead zone, n = 2 lands at
26), and from black n = 1 already lands at 12, so 14 is the one band where the black rail
lands 2 levels dark. The darkening after an arrival (the same frames land 4 levels darker
at 0.3 s, 2 at 10 s) is not compensated: that is what the 10-minute judgment shows.

### The waveform's modes

The start looks at modes 5, 4, 3 (GLD16, GLR16, GL16 of a mode version 0x19 file) at the
device temperature and uses the first whose rail -> level moves never turn back (no
opposite-direction frame) and differ from GC16's; none such: GLD16 anyway, and the start
prints and the log keeps which (`GLASSINE_EPDLAB_RMODE=n` forces a mode). GLD16 first
because it is the reduced-flash grey mode made for dithered pictures.

On the Note Air 1's own waveform file (checked on the host: modes 2 to 5 are 38 frames at
24 C) the modes 3, 4 and 5 are frame for frame identical to each other and to GC16 for
every transition except the near-white same-level ones (29 and 30), so for the dither's
rail -> grey moves there is **no non-flashing grey mode**: the R arms drive exactly what
GC16 drives (77 opposite-direction frames over the 8 moves: it flashes). `RH` is then `F`
repeated, and `RN` is `F` after N instead of H (so it measures whether the hammer matters
for GC16). The start prints this note. DU (22 frames) only reaches black and white, DU4 only
four levels (0, 10, 20, 30).

### Deviations from the plain wish

- The cell counts are MH 5, MN 5, RH 3, RN 3, F 4, D 3 (23 cells), not 4, 4, 4, 4, 4, 3:
  on the file above RH repeats F, so the melt arms (the question) got the cells.
- All pixels pulse in the same frame in the hammer; the daemon's hammer may stagger them.
- D is given the H precondition (like F), so F against D differs only by the GC16.
- The history shifts the pattern only: the bands stay put (a pixel keeps its band's
  threshold), as a scroll of a smooth ramp would not.
- The 4 bands' dither is sampled by the photo as a mean, so a dithered band reads as the
  grey it averages to; the residue shows in the texture column instead.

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
