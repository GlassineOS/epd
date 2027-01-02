# Runtime knobs

Where the list of the daemon's runtime knobs is, and how one is set.

**From source** untested on hardware
{ .gl-untested }

Read from `src/epd-knobs.h`, `src/epd-knobs-ctl.h` and `src/glassine-epdd-desktop.c` at
commit `1302819` (2026-11-15). No knob was set for this page.

## Purpose

The engine, the drive, the GPU and the ingest expose their tuning as process globals.
`src/epd-knobs.h` is the one list of them. This page doesn't repeat that list: a copy
would be out of date at the next knob. It says how to read the list and how a knob
gets its value.

## Design

`src/epd-knobs.h` is a table of rows. The head comment of that file defines the row
format (`var, init, def, name, kind, lo, hi, words, env, when`) and what each column
means; read it there. From one table the code makes the declarations, the definitions
with their first values, the parser of control lines (`epd_knobs_ctl`, in
`src/epd-knobs-ctl.h`, called by `apply_cmd`), the `stats` output of the named ones, and
the engine's environment reading.

Rows are grouped by the file that owns the knob: `EPD_KNOBS_ENGINE`, `EPD_KNOBS_DRM`,
`EPD_KNOBS_GPU` (only when built with `-DEPD_GPU`) and `EPD_KNOBS_INGEST`.

## Interfaces

**The three ways to set a knob.** A row's `name` column is its control name; its `env`
column is its `GLASSINE_*` variable. Either may be empty: `""` in `name` means the knob
is set by the environment or by code only.

| Way | Form | When it is read |
|---|---|---|
| Control line | `name=value`, on the [control FIFO](control-fifo.md), in `GLASSINE_EPDD` at start, or as an `@name=value` line in `/etc/glassine/eink.conf` | on every line |
| Environment | the row's `GLASSINE_*` variable | the engine's rows once, by `epd_init`; the others by their owner when it opens or first uses it, or by the daemon (noted per row) |

**When a change takes effect.** The row's `when` column: `EPD_KN_LIVE` is read where it
is used, so a change applies from then on; `EPD_KN_OPEN` is taken when its owner opens
(the engine, the stream, the GPU), so a later change waits for the next open, which for
the daemon means a re-exec or a restart.

**How a value is read** (the `kind` column): `EPD_KN_INT` is `atoi`, clamped to
`lo`..`hi`; `EPD_KN_WORD` matches words like `a|b|c` (a control value counts when it
starts with the word; an environment value only when it is the whole word, otherwise
the row's `def`); `EPD_KN_NZ` is `atoi` ≠ 0; `EPD_KN_FN` is parsed by the daemon
(`knob_fn` in `src/glassine-epdd-desktop.c`).

**The names are an interface.** The control names and the `GLASSINE_*` variables are
listed under "Runtime interfaces" in the README as used by other components. The
`epd-knobs.h` head comment says to keep them as they are; renaming one needs its
consumers changed in the same release (`CLAUDE.md`).

**Not every control word is a knob row.** The refresh policy's words (`du_max=`,
`idle_ms=` and the like) are parsed in `src/epd-policy.c` (`pol_config`), and the
daemon parses some itself in `apply_cmd`. The help comment at the top of
`src/glassine-epdd-desktop.c` lists all control words with their values and defaults;
the table in `src/epd-knobs.h` lists the knobs' variables.

`GLASSINE_EPDD_WBF` (the waveform file) and `GLASSINE_EPD_GROUP` (the panel group) are
not rows of the table: see `src/epd-adapter.h` and `src/epd-group.h`.

## Open questions

- The table was not walked row by row for this page; the statements above come from the
  head comment of `src/epd-knobs.h` and from the code that reads the table. The
  repository's host test (`src/test/epd-knobs-test.c`, run by `make check`) compares the
  parser against the one it replaced; it is the check on the table's behaviour, not
  this page.
- Which knobs have a measured effect on a panel isn't recorded here. The help comment
  quotes some measurements; this page didn't verify them.

## DC payback

`dc_pay_run` (default 4), `dc_pay_flash` (default 16), `dc_pay_full` (default 48), all `0..48`, `dc_pay_sleep` (default 96, `0..96`), and `dc_pay_melt` (default 4, `0..16`: the melt run end's, see "Run end"), live. A GC16 pays a pixel's
white-ward surplus in the DC record by driving it extra black frames at the end of its black
phase, where it already sits at black; the pixel then goes on to the same level as without. The
cap is per pixel and per refresh: `dc_pay_full` for a full-panel GC16 (`update_mode=1`, the top
bar's refresh), `dc_pay_flash` for the GC16s of a window or app change (below), `dc_pay_run` for every other
GC16 (an idle DU cleanup, a ghost clear, the ink debt, a wake: partial, or an area flash),
`dc_pay_sleep` for the full refresh of the `sleep` command (the banner or sleep pill; the daemon
submits it as a full update marked for the sleep screen, `epd_submit` full 3): nobody watches the panel
then, so most of the payback goes there, at the cost of about 11 ms a frame (a cap of 96: about a second)
before the suspend. The refresh gets as many frames longer as the largest class used. A pixel pays the
largest of 1, 2, 4, ... cap within min(surplus, cap); the rest follows in later refreshes. `0`
turns it off (the frames are then those of an engine without payback). Black-ward surplus is
not paid.

**Window and app changes (`dc_pay_flash`).** Opening or closing an app and switching a workspace repaint a
large part of the panel at once. The policy sends those GC16s marked (`SEND_WFLASH`, the daemon passes
`epd_submit` `full` 4 for a partial and 5 for an area flash, which the engine reads as 0 and 2 with the
payback class `flash`): the flash of the window being repainted (a change of at least `flash_min` of the
panel) and the one GC16 partial of everything when a rect is larger than `du_max` (or the app is a quality
app, or a calm large shell change). Nobody is scrolling there, so they pay more of the debt than a
cleanup in the middle of work does: default 16 against 4. `dc_pay_flash=4` gives the frames of a build
without the knob, bit for bit (`epd-pay-test` hash `5c83c8d235e46182`, and the window sends with
`dc_pay_flash` equal to `dc_pay_run` give that same hash). It is read in the engine where the payback
pass picks its cap (`pay_pass`), the one place the CPU and the GPU engines share (the GPU renders the
run's frames from the same tables; the lanes carry no GC16).

**The run end under `settle=melt`.** The default run end is not a GC16 (see "Run end" below), so it has no
black stretch of its own and `dc_pay_run` is not applied to it. The A2 to black and the melt frames count in
the DC record like any drive (the record moves by each table cell's net drive). Its payback is `dc_pay_melt`
(default 0 since the shipped melt defaults, below, "Rail frames and payback in the melt"): extra black frames where
a melted pixel already sits at black. With `settle=gc16` the run end pays `dc_pay_run` as before.

The record survives a reexec or a restart of the daemon within one boot: `/run/glassine-epdd-desktop.levels.dc`
is saved and loaded beside the levels file (same writer, same reader, same lifetime). It does not survive
a reboot (`/run` is empty then): the film's charge relaxes over the hours the panel is off, and a record
from before would pay too much toward black.

A pixel is paid only where its GC16 transition has a black stretch (a run of 12 or more black frames
that a white frame follows, or the last stretch of a black target): that is where it sits at black and
the extra frames change nothing. Where the waveform has none (a grey that stays the same grey may have
no drive at all) the pixel keeps its surplus until it changes. `dcmap` prints, besides the |dc| summary,
how many surplus pixels were left unpaid for that reason (black/white targets, grey targets) and how
many transitions of the waveform have a stretch, by target class and for the same level.

## Opportunistic hammer

`hammer_idle=N` (default 8, `0..32`, `0` = off, live from the next run; only with `stagger_ctl=4`,
the daily path). The rail hammer (`hammer_top`) fires at an arrival the model counts as a
reversal. The model of the panel is not exact, so a white background pixel that came back from a
short black excursion and still looks grey may get at most `hammer_top` frames and is never
touched again. `hammer_idle` adds a second rule: while a run is on, every pixel that rests at a
rail (its level is its target, it has no frames left to the rail, nothing is owed, no payback
waits), whatever the model says about it, gets one frame into its own rail about every `N`
cycles. A blind panel test found that extra white drive on a saturated white does not grey it
(up to 32 contiguous frames, and isolated single pulses); black is assumed to be symmetric.

- Only pixels the run has driven pulse: each pixel has a mark, set when it drives any frame
  of real work in the run (arrival, hammer or payback frames; not a pulse) and cleared when
  its lane is armed or evicted, so a pixel the run never touched is never pulsed. It is
  history, not the model's opinion of the level.
- It uses only slots a pixel would not use: the pixel's group frame, with no real work; the next
  frame is idle. A pixel never gets two frames in a row from it, and the K idle count is not
  touched.
- The pixel's phase is `(blue-noise rank + cycle) % N == 0`, so the pixels of a tile do not
  pulse together, and one pixel pulses at most once in `N` cycles.
- The frame counts in the DC record like any frame (+1 on white, -1 on black). The record
  never gates it; payback is a separate rule.
- The levels at the end of a run are unchanged. The cost is one more mask fetch a word and,
  in words with a candidate, the accumulator planes (`src/test/epd-hammer-idle-test.c` prints
  the CPU twin's time a frame; the GPU pass was compared against the twin, not timed on a panel).
- `hammer_idle=0` gives the frames of a build without the rule, bit for bit.

## Payback in small parts (stagger_ctl 4; all default off)

A blind panel test (docs/epdlab.md, "Results") found that a lasting one-way drive leaves
retention that one balanced GC16 does not erase, and that payback given as one block inside the
GC16 is too blunt. These four knobs pay the DC debt during the motion run instead, in small parts.
Each is live from the next run, each alone is bit-exact off (the scroll hash in
`src/test/epd-hammer-idle-test.c` is frozen), and each runs in the CPU twin (`src/epd-bp4.h`) and the
GPU engine (`src/epd-gpu.c`), compared frame by frame and plane by plane
(`epd-stagger-test.c`, `STAG_DCWIDE`, `STAG_PAYREST`, `STAG_PAYSEP`, `STAG_HSAT`).

Hard rule, unchanged: the DC record never gates or suppresses the optical hammer. A rail frame has
two reasons, optical (the pixel is not yet surely saturated) and DC (a debt this rail pays: white-ward
debt on a black pixel, black-ward debt on a white pixel). Neither gates the other. `hammer_sat` below
looks only at optical certainty.

- `dc_wide=1` (default 0): the CPU record is 16 bits, saturating at +-32767 (the GPU's cold word
  already held 16 bits; the planes were 8 bits, +-127). Arm clamps the cold word's record to the
  same limit, so a record saved in `levels.dc` (int16 a pixel, format unchanged: no version bump) survives a
  reexec at its full value. Without it a debt above 127 is forgotten. Next run.
- `dc_pay_rest=N` (default 2, `0` = off, `1..3`): in the maintenance visit (each row once in `M` cycles) a
  pixel resting at its rail (frames to its rail 0, nothing owed, no arrival waiting) whose rail pays
  its debt is owed `N` frames into that rail, every visit, while the debt is at least 3 frames (below
  that it counts as small and is left). The cap is its own (`N`), not `hammer_top`. The frames count
  in the record like any drive and do not mark the pixel stale (it stays where it is). A resting white
  pixel with white-ward debt (or black with black-ward) is never touched. With `dc_wide` off the debt
  is the 8-bit record.
- `dc_pay_sep=0|1` (default 1): payback frames owed have their own 2-bit counter and a rail bit,
  not the hammer's counter. Before, an arrival replaced the owed frames (the counter then held the
  hammer or the payback, whichever was bigger: `max`). Now the arrival's hammer frames and the payback
  are kept apart: at the arrival's visit the hammer keeps what it owes and the payback becomes the rest of
  the same total budget (the sum is what the shared counter held, same cap `pcap`). A payback already owed
  on the rail the pixel lands on is kept (`max`); owed for the other rail it waits and is not paid on
  the wrong rail, and is replaced at the arrival's visit. Order when both are owed: the hammer's frames
  are paid first, then the payback's (frames past the need of a move, at most 2 a cycle, as before).
- `hammer_sat=M` (default 4, `0` = off, `1..7`; 4 since 2026-12-06: the eye test found the ghosting nearly gone and the scroll smooth): the opportunistic hammer (`hammer_idle`) stops pulsing a
  pixel after `M` pulses since its last arrival; a new arrival starts the count again. A 3-bit counter
  a pixel; only optical certainty (the pulses since the pixel last changed) decides, never the record.
  On a white page it ends the white-ward debt the pulses piled up.

Cost of the knobs on the GPU: the engine's programs are built per knob set (`b4_key` in
`src/epd-gpu.c`: dc_wide, dc_pay_rest 0..3, dc_pay_sep, hammer_sat on/off; a set is built when the first
run asks for it and kept). The knobs' code is in the source behind `XDCW`, `XPREST`, `XPSEP`, `XHSAT`; with all
of them off the program is the text of a build without the knobs (the lead-store row apart), reading and writing
the same 8 layers: `src/test/run.sh` freezes the hash of that text (`glsl-pp.py`). A first
version compiled one program for every set (a 16-bit loop with a run-time width, array indexes by uniform) and
cost the whole panel 50 % more GPU time a frame with every knob off. What each knob adds now:

- `hammer_sat` alone: the pulse count SAT sits in layer 10, read and written only by the words that have a
  pulse candidate or an arrival (one more fetch there); no other word, no visit pass changes.
- `dc_wide`: the visit reads and writes layers 8 and 9 of words with an accumulator; the lanes at arm and evict.
- `dc_pay_sep`, `dc_pay_rest`: the payback counter PW (layer 10 and the spare planes of layers 6 and 7) is read by
  every word of the drive; `dc_pay_rest` also walks every word of the visit row (no early return).

`dc_pay_rest=2`, `dc_pay_sep=1` and `hammer_sat=4` are the defaults; `dc_wide` stays 0 (see "Shipped melt
defaults" below). The daily `hammer_idle=8 hammer_top=2` are defaults as well.

## Run end

`settle=melt|gc16` (default `melt`, live; the environment variable is `GLASSINE_SETTLE`; "Soft refresh" in the
settings app) says how a picture that stands in black and white settles into its greys. It covers two cases: the end
of a motion run (this section) and the calm paints ("Calm paints" below). The refresh policy's own
`run_end=partial|flash` is separate: which area mode the run end uses.

A motion run of A2 steps ends with one refresh of the area it touched. With `gc16` that is a GC16: a partial
one, or an area flash where the area is ghosted or `run_end=flash`. With `melt` the policy sends the same
area in the same mode, marked as the run end (`SEND_MELT`), and the daemon submits it as the engine's
`EPD_MELT` mode instead of `EPD_GC16`. The melt (DBK, chosen by blind eye tests, `docs/epdlab.md`,
"DBK as the run end"): the table of GC16 with the cells of a grey target on a rail replaced:

- a light grey (level 24 and up; 30 is white) gets the melt only: from white the black frames, from black the
  white frames, as many as the own curve of that level needs (`src/epd-melt.h`, the same curves as the test
  suites' "T3x1");
- a dark grey (level 22 and below) on the white rail first goes to black with the panel's own uncut A2
  white -> black transition, then gets the black rail's count of white frames; a dark grey already on the
  black rail gets that count only;
- every other cell is GC16's, frame for frame: a black or white target, a grey from a grey, the same
  level, and in an area flash the pixels that are only flashed.

The update is as long as GC16 (the other cells need it), and its pixels stop driving when their own
sequence ends. `gc16` gives the frames of the build before the knob, bit for bit: the daemon then submits
`EPD_GC16` exactly as before (`src/test/unified-ref.txt` and the pay-test hash are unchanged).

A new motion step over pixels still melting: see `run_end_preempt` below.

### Calm paints

Under `settle=melt` every still repaint is painted without a black flash: the shell's own surfaces (the bar, its
popups), a popup that opens or closes, an app's still change (a settings tab), a window's new content. Not a
`mode=quality` app, one with one paint for everything (`paint=gc16`), or a `pages=` app ("Page turns" below). With
`settle=gc16` a small change (no rect over `du_max`) is a black/white DU whose greys wait for a partial GC16 at the
cleanup (`idle_ms`), and a large one a partial GC16 or a flash of the window. Every pixel the GC16 drives swings through
black on its way, which is what one sees as a black flash.

The melt has no such swing, but only for a pixel that starts on a rail. So the change goes to black and white first
(`popupdu=dither`, the default: greys as dots; `popupdu=bw`: greys cut at mid grey), and the melt brings the greys from
there. That first step is direct (the engine's `EPD_MODE_DIRECT`): a grey is driven toward its rail only, where the
waveform's DU would take it through black.

- A small change melts at the cleanup, a large one right behind its black/white step.
- A spot repainted often (`GHOST_MAX`) melts as well, where the GC16 rule flashes it; the refresher counts it ("Full refresh").
- The rail frames, payback and preemption of the run end's melt apply as they are.

The price is the GC16's cleaning: a faint trace of what stood there can stay until the next full refresh (below).

### Full refresh (`refresh`, `refresh_gap`, `ghost_limit`)

No record of the panel is right about every pixel, and a melt does not clear a ghost for good: now and then the whole panel
needs a full GC16. The paints do not decide that. The refresher (`src/epd-refresh.h`) does, and it only chooses when the
refresh disturbs least:

1. **A moment**: the person did something that interrupts them anyway. `glassine-swayd` says so on the control FIFO
   (`moment start|close|switch`: an app's window appeared or went, another workspace). The paints wait until the new screen
   has settled, then it is drawn once, as the full refresh. At most one every `refresh_gap` ms (default `5000`). Home and
   popups are no moments.
2. **Worn, and no moment came**: the next change of half the screen or more that is no movement (a page, a tab) is drawn as
   the full refresh.
3. **Very worn**: the next 5 s without input.

Every full refresh, whoever asked for it, starts the count over, so a moment postpones the other two. `refresh=all` (default),
`moments` (only 1) or `off`.

Worn is measured by the ghost score (`src/epd-ghost.h`): one sample per 4x4 pixels; a fast step that changes it adds 1
(uncut) to 3 (cut to two frames), a melt that drives it takes a quarter off, a GC16 that drives it clears it. A 32x32 tile's
score is the mean of its samples, weighted by how well a ghost shows there (flat white and light grey 4, other flat ground 2,
text and pictures 1). A tile is worn at `ghost_limit` (default `60`) and very worn at twice that; the panel is when 130 tiles
(5 %) are. The weights and limits are estimates. The score is optical only: the DC record has no part in it. `stats` shows the
refreshes by reason and the score; each refresh is logged with its reason.

### A new step during the run end (`run_end_preempt`)

`run_end_preempt=on|off` (default `on`, live; `GLASSINE_RUN_END_PREEMPT`). Measured on the engine (`epd-runend-test WBF measure`,
synthetic waveform with a 38-frame GC16): without it a motion step over pixels a run end still drives waits for the whole
rest of the table (37 of 38 frames when it comes one frame after the run end, about 0.4 s on the device), for the melt and
the GC16 alike (the table is as long as GC16's; `dc_pay_melt` adds its payback frames to it). The idle payback
(`dc_pay_idle`) is a run of at most 5 frames over the resting rail pixels; a step waited for what was left of it.

Why the melt feels worse than the GC16: the policy's GC16 run end is a partial update, which claims only the pixels
whose level changes; when the A2 run already left the content's rails (text) it claims nothing (0 % of the area busy, the next
step waits 0). `melt_rail=N` sends the run end as a flash of the stale pixels, so every pixel the A2 run touched stays
busy for the whole table (43 % of the test area, every step over it waits).

With `on`, a black/white partial update (A2, A2_OR_DU, DU, a pen piece) and a lane's line (stagger: a PARKED line with a busy
pixel waited for it, I5) take the pixels of the run end's runs (the melt, the GC16 sent with `epd_submit_runend`, their
payback class runs, the idle payback) at the next frame boundary; the other pixels finish. The pacing (`epd_frames_until_free`,
the stream's view, so the policy's `eng_wait`) leaves these runs out like payback runs. A taken pixel leaves its run:
- with no drive frame left in its cell it finishes now (level := target), exactly as the run would;
- otherwise the DC record gets the frames still to come credited back (DC = the frames really driven), the panel model
  (`op`) = a walk from the old level over the frames driven so far, saturating at black and white on every frame (the GC16
  shake reverses), stale = 1. Its level is the rail the update needs (the plane's rail if the model is there, else the
  other rail, so the step's claim drives the model's distance), where it was if nothing was driven, else the nearer rail
  for a grey plane level (a grey that differs from its pixel is owed to a GC16 as always).
- a lane line is taken whole (it cannot arm with a busy pixel) only if no other run holds a pixel in it and some black/white
  plane pixel differs from its pixel's level or target.

It needs the panel model (`model=panel`, the default) and `payback=preempt`; a plain GC16 (a popup's, a page's) is not a run end
and is waited for. Risk to look for in the eye test: a faint ghost where a run end was cut and the step did not drive the
pixel (a grey plane pixel left owed, a line's unchanged pixels): the next run end or the owed GC16 repaints them.
Tests: `src/test/epd-runend-test.c` (a step at every frame of each run end kind: starts at once, content reached, same
levels as without the knob; DC / model / level of the taken pixels against the tables; three claim states identical).

### Frame sequences instead of counts (`melt_seq`)

Eye test of the melt in daily use: "images come out a little too dark after the melt; during motion and after a
GC16 they look lighter". The melt gives a grey level the own curve's count of one-way frames, rounded to a whole
frame, and the counts land dark: the targets 14 / 18 / 22 from black get 1 / 2 / 3 white frames, which reach about
12 / 17 / 21. A GC16 reaches its levels with mixed sequences (push, pull, pause), not with counts. `melt_seq`
(live; `GLASSINE_MELT_SEQ` is the first value) sets an explicit short sequence per target level and rail instead:

```
melt_seq=22b:WWBW,18b:W0WW,14b:WBW,26w:B0B
```

| part | |
|---|---|
| `LEVEL` | the target, even `2..28` (30 is white) |
| `b` / `w` | the pixel's rail when the run end starts: `b` black (the sequence is white-ward from black), `w` white. A dark level (22 and below) has `b` only: from white it first goes to black with the panel's own uncut A2 (the DBK step stays) and then takes its `b` sequence. A light level (24 and up) has both |
| `SEQ` | up to 12 frames of `W` (a white frame), `B` (a black frame) and `0` (an idle frame); `w`, `b` also read |

What is not named keeps the shipped default (no `melt_seq`, or `melt_seq=` with nothing after it, is the shipped table,
`EPD_MELT_SEQ_DEFAULT` in `src/epd-melt.h`, below). `melt_seq=counts` is the pure own-curve counts, the table of the
build before the knob (`src/test/epd-meltseq-test.c` freezes the hash of the counts and of the shipped table). A line
is put on the shipped table (it does not merge with the line before); an entry with no frames (`22b:`) is the shipped
sequence for that level and rail. A bad line is
refused whole and the sequences stay as they were (the daemon says why on stderr); the control name is searched like
the others, the value ends at the first blank. The table is rebuilt at the next run end: a melt that is running keeps
the table it started with, the next melt update has the new one, and the replaced tables are freed once no update is
left running. Everything else follows from the table: the frames are drawn as they are (the GPU draws the run's table like
any run), the DC record counts them, the payback of `dc_pay_melt` / `dc_pay_white` is unchanged and sees the cells as before
(a pixel from black pays before the first frame, a dark grey from white after the A2). `stats` shows `melt_seq=N`, the
number of levels the line overrides (0 with no line; the shipped table is not counted). The eye-matching suites `meltmatch`, `meltmatch2` and `meltmatch3` (`docs/epdlab.md`) propose sequences, and its
`key` prints the picks as a `melt_seq=` line.

### Rail frames and payback in the melt (`melt_rail`, `dc_pay_melt`)

Eye test of the melt in daily use: "white areas still flashing to black with ghosts of text that has scrolled by,
greys behave differently: two systems at once". The melt replaced only the cells of a grey target, so the black and
white targets kept the GC16's cells, and a white page flashes through black in them. Two knobs, both live:

`melt_rail=N` (`0..8`, default `4`; `GLASSINE_MELT_RAIL`). `0` is the melt as above, bit for bit. With `N > 0` the
run end replaces the cells of a black or white target too, wherever the pixel starts on a rail:

- white target on white, black target on black: `N` frames into the pixel's own rail (white frames on white, black
  frames on black), nothing else, no flash. Retained ghosts of a rail pixel are driven toward the rail they belong to;
- the other rail (a black pixel that must be white, or the reverse): the panel's own uncut A2 transition, a full swing
  with no GC16 flash;
- a target from a grey level keeps the GC16's cells (a pixel not on a rail needs the full waveform).

The rail frames are only for pixels the update drives. With `N > 0` the daemon always sends the run end as a flash
of the stale pixels (`update_mode=2`, as the area flash of a ghosted area; a partial run end would drive only
the pixels whose content changed and leave a white-on-white ghost alone): every pixel an A2 step touched since its
last exact update gets its frames, the pixels of the area no step touched get none. The mode carries `N` in its
length bits (`EPD_MODE_A2LEN(EPD_MELT, N)`), so the table cache, the merge of equal updates and the owed flash of
pixels still in flight all keep `N`: such a flash is again a melt, not a GC16.

`dc_pay_melt=N` (`0..16`, default `0`; `GLASSINE_DC_PAY_MELT`). The melt's DC payback, with the rule of the GC16's
(above): a pixel pays the largest of 1, 2, 4, ... `N` within min(its surplus, `N`) as extra black frames, where it
already sits at black, so nothing shows. The surplus is the DC record **after the cell's own drive** (the engine
decides when the claim has added the cell's net frames): a black pixel melted up to a light grey with 5 white
frames owes those 5, whether or not it had a surplus before. Where the extra frames go (`epd_melt_pay_cell` in
`src/epd-melt.h`):

| cell | pays | where |
|---|---|---|
| a grey from black | yes | before the first white frame (the pixel is on the black rail) |
| a dark grey (22 and below) from white | yes | after the uncut A2, before the white melt frames (the pixel is at black there) |
| a light grey from white | no | the pixel is white and only gets black frames: more of them would darken it |
| black on black (`melt_rail > 0`) | yes | before its `N` black frames (black on black cannot show it) |
| white on white, the A2 swings | no | white drive on white cannot pay |
| cells that are the GC16's (`melt_rail = 0`: black/white targets, a grey from a grey) | as the GC16 | in its black stretch, with the melt's cap |

`dc_pay_melt=0` (the default) gives the frames of the melt before the knob, bit for bit (`epd-meltrail-test` hash; the
update is also not longer). With `4` the frames differ from that build wherever a melt leaves a surplus, which
it does for every pixel melted up from black. The update is as many frames longer as the largest class used (at
most 4 with `4`). The cap does not apply to `dc_pay_run` and the others: they stay as they were.

**White-ward debt of the rail frames.** A white pixel that gets `N` white frames on white gains `+N` in the record at
every run end, and it cannot pay it back there: only a pixel on the black rail can absorb black frames unseen,
and a white pixel never visits black in a run end without a flash (that is the point). The record is also per pixel,
so black-target pixels cannot pay for white ones. What was decided: the debt is paid where a pixel does go through
black anyway, the GC16s with payback (a window or app change, `dc_pay_flash`, the top bar's refresh, the sleep
screen's: above), and the rail frames are not gated on the record. The DC record never gates a drive: a
threshold that skipped the white frames of pixels with surplus would stop the ghost drive on exactly the pixels
that scrolled, after a few run ends, and would make the optical result depend on the history. `N` is small
(`melt_rail=2` or `4` is what the eye test `meltrail` compares) and the frames are only for pixels an A2 step
touched; whether the record then grows too fast is something the daemon's DC statistics show over days. If it
does, the next step is a payback-only visit of white pixels (the way `dc_pay_rest` does), not a condition on the
rail frames.

### Two-way payback, idle payback and the leak (`dc_pay_white`, `dc_pay_idle`, `dc_leak`)

The DC record counts net drive frames, white-ward positive. The GC16 payback (`dc_pay_run`, `dc_pay_flash`, ...) and the
melt's (`dc_pay_melt`) paid only a white-ward surplus: black frames where a pixel sits at black. A black-ward debt (a
pixel that was driven toward black more than toward white) was never paid there. Three live knobs, all off or bit for
bit as before where noted.

**`dc_pay_white=0|1`** (default `0`; `GLASSINE_DC_PAY_WHITE`). The melt run end pays a black-ward debt too: a pixel
whose cell starts from white gets `min(debt, dc_pay_melt)` (the same 1, 2, 4, ... ladder) extra WHITE frames before
frame 0, where it sits at white and white frames show nothing. Cells that can: every melt cell with the old level 30
(`epd_melt_payw_cell`): a light or dark grey from white, white on white (`melt_rail > 0`), the A2 swing from white to
black. The debt is the record after the cell's own drive (a white pixel melted down to a grey owes the black frames it
is given, so those are paid with white ones first). The mirror of the black-stretch payback; the update is as many
frames longer as the largest class used (black or white), and a class takes a run slot like the black ones (no slot:
the pixel pays at the next run end). `dc_pay_white=0` and the knobs off give the frames of the melt before it. With
`dc_pay_melt=0` nothing pays in either direction. The GC16's payback is not changed (its black stretch only pays
white-ward debt; black-ward debt there is the stagger's, below).

**`dc_pay_rest` already pays both ways** (confirmed in `src/epd-bp4.h`, `bp4_visit_nb`: `owe = lw ? -d : d`): a pixel
resting at the white rail with black-ward debt gets frames into white, one at the black rail with white-ward debt into
black, `N` frames a visit while the debt is at least 3. It runs inside the stagger drive (a motion run), so it
never runs while the panel is idle: that is what `dc_pay_idle` is for.

**`dc_pay_idle=N`** (`0..16`, default `4`, `0` = off, nothing changes; `GLASSINE_DC_PAY_IDLE`). Idle payback. While the
panel is idle (no run, nothing pending or owed, the stagger's lines all parked, the link up) and has been quiet for
0.4 s, the drive loop takes 64 rows a visit, a visit at most every 250 ms, round robin over the panel
(`epd_idle_pay_tick`). In those rows a pixel that rests at its rail (level = target = black or white, not busy) and
has a debt that rail pays (black: white-ward, white: black-ward) of at least `min(3, N)` frames gets
`min(debt, N)` (the 1, 2, 4, ... ladder) frames into its own rail: invisible. Never a grey, never the wrong sign, never
a pixel busy in a run. The frames are payback runs started directly (the same classes and slots as the run end's, a
base table that drives nothing, `pay_core` in `src/epd-engine.c`), not an update: nothing is queued, a new update
stops the visits at once (the rows already in a run finish, `<= 16 + 1` frames) and the next visit waits for the
engine to be idle again. Visits never wake the panel: they happen only while the link is up (its linger after the
last activity), so a long-idle device is paid in the lingers only. Costs: a frame of about 12 ms a visit on the
visited rows' lines, nothing when no pixel has a debt.

**`dc_leak=N`** (`0..3600` seconds, default `20`, `0` = off: the integer record as before, bit for bit;
`GLASSINE_DC_LEAK`). The record leaks: its magnitude halves every `N` seconds. Lazy: every row remembers when its
record was last seen; a row's pixels are scaled by `2^(-dt / N)` (Q16, truncated toward 0) when something looks at the
row and `dt >= N / 16` since the last time. Looked at = a payback pass over the row (the claim's) and the drive thread's
idle tick (32 rows a wake). The scale truncates, so a record of a few frames falls to 0 at the first visit with a factor
below 1 (the film saturates and relaxes; an integer record is only an estimate of the charge). The record stays
`int16`; `dc_wide` is the stagger's own saturation and is not changed. A row the stagger's GPU lanes hold (armed or evicting) is not decayed: the GPU reads, changes and writes the
pixels' D itself while it holds the line, so a store from the engine would be lost or land on top of its final D. Such a
row is skipped and not stamped; the first visit after the hand-back decays it by the whole time since its last decay (the
factor is exact in the elapsed time). The idle payback visits only while no line is armed or evicting.
**Measured on the panel** (blind reveal tests `dcleak` and `dcdrain`, the user, 2026-12-07; these are the numbers the
three knobs are designed against):

| rail frames driven into a pixel | seen after 5 s | after 2 min | after 15 min |
|---|---|---|---|
| 1024 white-ward | visible residue (the reveal grey DARKER) in 4 of 4 cells | not visible | not visible |
| 256 white-ward | not visible | | |
| 64 white-ward | not visible | | |
| 256 black-ward | visible (reveal LIGHTER) in 2 of 3 cells | | |

- The residue of a one-sided drive decays to invisible in under 2 minutes: the record is not a permanent charge. So
  `dc_leak` is a real decay with a time constant of tens of seconds; the unit is the half-life in seconds, and the
  shipped value is **`dc_leak=20`**.
- The black-ward side is at least as sensitive as the white-ward: payback in both directions is needed (`dc_pay_white`,
  the melt's, and `dc_pay_rest`'s, are two-way).
- Neutral frames (a scan with the rails off, or a burst) do not drain a white-ward 256 or 1024 record at 2 min: nothing
  is left to drain by then, and no effect was measurable. So no neutral-frame payback is built: the payback frames are
  frames into the pixel's own rail, where they show nothing.
- Because the residue is gone within 2 minutes, `dc_pay_idle` is useful only in the seconds after motion (its
  window: the link's linger after the last activity), not minutes later; do not raise the visit rate to chase a debt that
  has already relaxed.

## Page turns (`page_turn`)

`page_turn=melt|gc16` (default `melt`, live) says how the page change of a `pages=` app (a reader) is painted.
`gc16` is one GC16 partial, about 0.45 s until the text stands. `melt` sends a cut A2 of the changed box first
(`steps=`'s first length, 8 frames), so the text is readable after about 0.1 s, and the run end's melt over the
same box right behind it. A new page's step takes the pixels of a melt still going (`run_end_preempt`). It covers
every change over `du_max`, so a nearly empty page and a menu too. Every Nth page of `pages=N` still ends in a flash
of the box, behind the same black/white step.

**Leafing.** On every panel, a page less than 0.7 s after the last one is black and white alone: its greys would hold up
the next page. They come once, when no page has come for the last gap and 0.25 s more, with the flash if one fell due
meanwhile. `page_quiet=MS` makes the greys of a calmly turned page wait too: 0 (right behind it) with the engine, 600
on a panel with its own controller, whose waiting flash also takes the whole panel instead of the pages' area.

**An app that says `flash` itself** (below) gets no flash from the count of `pages=on`: it knows when it wants one. A
number other than the default (`pages=N`) still counts for it too.

**What the app says about a frame** (`glassine_ink_surface_v1.set_content`, `hints=on|off`, default on). No debounce
hold for any of `page`, `flash` and `ui`, and none of them starts a motion run or a press.

| said | in a `pages=` app with `page_turn=melt` | elsewhere |
|---|---|---|
| `page` | as a page nobody said anything about, whatever its size; counts towards `pages=N`, the Nth flashes | `settle=melt` without `pages=`: black and white, then the melt; else one GC16 partial, every Nth large one flashes |
| `flash` | the cut step, then every pixel of the said area driven; the count starts anew | every pixel of the said area driven, whatever its size; the count starts anew |
| `ui` | as the shell's surfaces: small a DU, large without a flash; not counted | the same |

`motion` is a step of a run; the first other frame in its window ends the run. `page`, `flash` and `ui` end a finger's
run too. Where a page's greys wait ("Leafing"), a `flash`'s flash waits with them.

The said area of a `flash` is what that frame damaged, in the app's window, together with what changed there: a reader's
full refresh clears earlier pages' traces even where nothing changed. Where a page's greys would wait and nothing changed it goes at
once, or, when a page's greys are waiting, as one flash with them. Flashes faster than the panel wait for the one
before. A page's flash still waiting comes even if another paint took the page's place. A frame of any other kind with
no changed pixel paints nothing. A `mode=quality` app, `burst=du`, one with
one paint for everything and the shell's surfaces ignore the hints' paint rules.

With `melt` the damage of such an app starts no debounce hold (`debounce_ms`): it draws a page once, whole.
An app with one paint for everything (`paint=gc16`) or `mode=quality` keeps the GC16. The frame counts here come from
the waveform at 24-27 C; the eye test on a panel is still owed. `settle=gc16` puts a partial GC16 in the melt's place
behind the black/white step; `page_turn=gc16` drops the step too.

## Shipped melt defaults (2026-12-08)

The melt run end's settings the user chose after the eye tests are the defaults; an empty `eink.conf` line set gives them.
`settle=melt` was the default already, and `dc_wide` stays `0` (its default before; the debts stay inside the 8-bit
record the eye tests ran with).

| knob | default | why |
|---|---|---|
| `settle` | `melt` | DBK, chosen by blind eye tests (above) |
| `melt_rail` | `4` | white/black targets get 4 frames into their own rail instead of the GC16's flash (eye test `meltrail`) |
| `melt_seq` | the table below | the user's blind picks against a GC16 reference bar, `meltmatch`, `meltmatch2`, `meltmatch3` (epd#73..#75); round 3 reached the eye's noise floor |
| `dc_pay_melt` | `0` | payback inside the melt visibly darkened dark greys |
| `dc_pay_white` | `0` | the same: no extra white frames in the melt |
| `dc_leak` | `20` | the `dcleak` / `dcdrain` measurements (epd#70..#72): the residue is short-lived, in both polarities |
| `dc_pay_idle` | `4` | the same measurements: payback in the seconds after motion, invisible on the rails |
| `dc_pay_rest` | `2` | maintenance-visit payback of a resting pixel (stagger_ctl 4) |
| `dc_pay_sep` | `1` | payback frames kept apart from the hammer's (stagger_ctl 4) |

```
melt_seq=26w:BBWBWW,24w:BBWBW,22b:W0WWWW,20b:WWWW,18b:WWWW,16b:W0WW,14b:WW0W,12b:WW,10b:W0W
```

Levels not in the table (2..8, 28) keep the own-curve counts. `melt_seq=counts` is the pure counts for every level.
`src/test/epd-meltseq-test.c` freezes both hashes (the counts, and the engine's table with nothing set).

## `ink_grey=tone|on|off`: the pen's live ink in greys

Default `tone`: only for a brush whose app gave it a tone table (`set_tone` of `glassine_ink_brush_v1`, version 7:
how dark each ink depth leaves each paper height, used here instead of the 0..2x rule below). `on`: every brush
it can apply to. **Seen on a panel, not measured there:** the levels are computed from the own curve (`src/epd-melt.h`,
photo-measured at 24 C for other uses), not measured for pen pieces.

A daemon knob like `ink_halo` (a control line, `GLASSINE_EPDD`, or `@ink_grey=on` in `eink.conf`), not a row of
`epd-knobs.h`. It needs the engine back end.

- **Which strokes.** A darkening ink brush that is not solid black: the canvas has paper (grain), or the brush
  has an opacity below full, a grey ink or a pressure-opacity curve (`epdb_greys`). Solid black ink is drawn
  and driven as with the knob off.
- **What the brush writes.** No dither, no halo. A dab's ink depth (coverage x opacity x ink; the build-up's
  total where the brush builds up), scaled on paper by the tooth's height (0..2x), becomes the nearest of the
  levels 26, 22, 16, 14, 10, 8, 6 and 0 (30 = white); below about half of level 26's darkness nothing is
  written. A pixel only gets darker: overlapping dabs and strokes give the deepest of them, not their sum.
- **How it is driven.** The piece goes out as `EPD_GREYINK` (`epd-greyink.h`): 2 to 8 black frames from white
  for levels 26 to 6, the A2's frames for 0; from a grey, the difference. It takes no pixel that should get
  lighter or is at a level it cannot reach: those are owed a GC16, as with the black/white modes.
- **DC and the repaint.** The DC record moves by the frames driven, the pixel's level is the grey reached,
  and it is marked stale (a flash drives it). The app's exact picture starts its waveform from that level.
  A pixel whose final level equals the live one is not driven again by a partial update.
- **Not modelled.** Temperature (the frame counts are 24 C's), a second drive on a grey adding up to the
  curve, the pen's own timing, and how the panel's GC16 behaves from these greys.
