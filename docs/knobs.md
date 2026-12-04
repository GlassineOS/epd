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

`dc_pay_run` (default 4), `dc_pay_full` (default 48), both `0..48`, and `dc_pay_sleep` (default 96, `0..96`), live. A GC16 pays a pixel's
white-ward surplus in the DC record by driving it extra black frames at the end of its black
phase, where it already sits at black; the pixel then goes on to the same level as without. The
cap is per pixel and per refresh: `dc_pay_full` for a full-panel GC16 (`update_mode=1`, the top
bar's refresh), `dc_pay_run` for every other GC16 (partial, or an area flash such as a run
end's), `dc_pay_sleep` for the full refresh of the `sleep` command (the banner or sleep pill; the daemon
submits it as a full update marked for the sleep screen, `epd_submit` full 3): nobody watches the panel
then, so most of the payback goes there, at the cost of about 11 ms a frame (a cap of 96: about a second)
before the suspend. The run end keeps a small cap so a motion's end is not held up by black frames. The refresh gets as many frames longer as the largest class used. A pixel pays the
largest of 1, 2, 4, ... cap within min(surplus, cap); the rest follows in later refreshes. `0`
turns it off (the frames are then those of an engine without payback). Black-ward surplus is
not paid.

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
