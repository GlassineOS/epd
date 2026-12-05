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
| `glassine-epdlab judge [t0\|t10] [LABEL...]` | the labels that look different from the white around them (greyer or lighter). No label: none. Recorded per time; the last call per time wins |
| `glassine-epdlab key` | the plan (which cell is which) and the score per condition and per judgment time |
| `glassine-epdlab end` | rails on (`dry=off`) and a full refresh |

Suites: `dc`, `dctest` (below), `static`, `arrival`, `grey`, `grey2`, `topup`, `heal`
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
glassine-epdlab key                                 # (a dry plan; no need to judge)

# 3. the run (a seed fixes the shuffle; omit it for a random one)
glassine-epdlab start dc 7                          # prints the expected time, then waits ~12 min

# 4. T0: look at once, judge. Write down the labels that look greyer OR lighter than white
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
