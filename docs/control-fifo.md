# Control FIFO

The control FIFO of `glassine-epdd-desktop`: settings, actions and test hooks, one line
at a time. Its path and owner are in the README's "Runtime interfaces".

**From source** untested on hardware
{ .gl-untested }

Read from `src/glassine-epdd-desktop.c` and `src/epd-policy.c` at commit `1302819`
(2026-11-15). No command below was run for this page.

## Purpose

To change a setting of the running daemon, or to ask it to do one thing (a full refresh,
a statistics dump), without restarting it and so without ending the desktop session.

## Design

- **Where.** `/run/glassine-epdd-desktop.ctl`. The daemon creates it at start: made with
  mode 0600, then given to the panel group (`GLASSINE_EPD_GROUP`, default `video`;
  `src/epd-group.h`), then set to 0660. With no such group it stays root's. A writer
  has to be root or in that group.
- **What a write is.** One line of words separated by blanks. The daemon opens the FIFO
  for reading and writing, so a write doesn't block when nothing else is reading.
- **How a line is read.** Each line goes through `apply_cmd`, and the daemon's
  main loop looks for the command words in it. Both look at the whole line with a
  substring search, not at a first word. Two things follow:
  - Several settings can share a line (`du_max=0.05 idle_ms=300`), and a setting is
    found wherever it stands in the line; the first `name=` wins.
  - A value must not contain the name of another command (`stats`, `sleep`, `mark`,
    `wake`, `shot` and the like): it would trigger that command too. The help comment
    says this about profile file names. `full` is matched as a whole word
    (`cmd_word`, `src/epd-policy.c`), so `clean=full` doesn't start a full refresh; this
    page didn't check whether any other word is.
- **How much is read at once.** A read takes at most 4095 bytes
  (`src/glassine-epdd-desktop.c`, the read of `ctl`). Keep a line short; the source comment says writes of up to `PIPE_BUF` are
  atomic, which several writers rely on (the compositor's window hints).
- **The same words elsewhere.** The words and settings are also read from the
  environment variable `GLASSINE_EPDD` at start, from the `@` lines of
  `/etc/glassine/eink.conf` (without the `@`), and, after a re-exec, from
  `GLASSINE_EPDD_LIVE`, which the daemon sets itself.
- **Writing safely from a shell.** Don't read the FIFO (`cat`, `grep -r` on `/run`): a
  read blocks and takes the commands from the daemon.

## Interfaces

A selection, each checked against the code for its existence and its effect as the
code states it. The full list, with every setting's values and its default, is the
help comment at the top of `src/glassine-epdd-desktop.c`, from the line
"FIFO commands (also env GLASSINE_EPDD=... at start)". It isn't copied here, so it can't
drift from the code. For the settings that are knobs (`src/epd-knobs.h`) see
[Runtime knobs](knobs.md).

| Line | Effect |
|---|---|
| `full` | a full-screen flashing GC16 refresh at the next opportunity (`want_full`) |
| `verbose` | toggles the update log (stderr) |
| `a2=any\|bw` | a panel with its own controller: may its fastest black and white mode go over greys too? Quicker page turns; the clean-up behind it pushes what it leaves (where the controller can't push, the mode stays black/white to black/white). `any` (default): yes. `bw`: only from black or white |
| `debounce_ms=MS` | a repaint after a quiet time waits until no new damage came for MS, so a short transition paints once; 0: off. Default 150, and 0 for a panel with its own controller |
| `settle=melt\|gc16` | how still repaints and a motion run's end settle into their greys ([Runtime knobs](knobs.md), "Run end") |
| `page_quiet=MS` | how long the greys of a calmly turned page wait: 0, right behind it (the engine), 600 (a panel with its own controller). While leafing they wait for a rest on every panel ([Runtime knobs](knobs.md), "Page turns") |
| `page_turn=melt\|gc16` | how a page of a `pages=` app is painted ("Page turns") |
| `refresh=all\|moments\|off` | when the panel gets its full GC16 by itself ("Full refresh") |
| `moment start\|close\|switch` | from `glassine-swayd`: an app's window appeared or went, another workspace; the new screen is drawn as a full refresh, at most one every `refresh_gap` ms |
| `reload` | re-reads `/etc/glassine/eink.conf` now (it is also re-read when it changes) |
| `reexec` | the daemon executes its own binary again with the same PID; refused with a message if the GPU is abandoned or the binary doesn't pass an exec probe |
| `epdlab=start` | hands the process over to `glassine-epdlab` (an exec, same PID) for one blind synthetic panel test; it execs the daemon back when the test is done. Written by `glassine-epdlab start`, not by hand ([epdlab run sheet](epdlab.md)). Refused with a message without the userspace engine or without `/usr/sbin/glassine-epdlab` |
| `stats` | prints the counters since the last `stats` to the log (stderr), then resets them |
| `mark` | logs a timestamp (milliseconds, the verbose log's clock) |
| `sleep`, `wake` | around suspend: a banner is painted and updates stop; the banner is replaced by the screen and updates resume |
| `pause`, `resume` | stop touching the panel; `resume` repaints with a full GC16 |
| `shot` | saves the panel buffer and a fresh read as panel-order PGMs, only into `/run/glassine-epdd-prof/` (README) |
| `du_max=F` | largest screen fraction sent as DU (default 0.03) |
| `flash_min=F` | smallest screen fraction sent as a flashing GC16 (default 0.35) |
| `idle_ms=N` | milliseconds without damage before the GC16 cleanup (default 250; values below 50 are raised to 50) |
| `gpu=off\|on\|check`, `dry=on\|off` | set an environment variable and re-exec the daemon (`dry=` is live when the userspace engine is open) |
| `drag …`, `impostor …` | removed with the X11 path: ignored, with a message |
| `ink begin` … `ink end` | the pen's ink areas, sent by the compositor (sway's `glassine-ink-area.c`) whenever they change: the areas, their brushes, and per owner (window, popup, layer surface) a key and, for owners with writing regions, the visible region. A pen stroke inks only if it starts in an area, and then only on its owner's part of the panel; the lines and that rule are in `src/epd-inkarea.h` |

The log goes to the daemon's stderr; where that ends up depends on how the session
starts the daemon, which isn't in this repository.

## Open questions

- None of this was run. `from source, untested` applies to every row, including the
  defaults, which are read from `src/epd-policy.c` (`du_max`, `flash_min`, `IDLE_GC_MS`).
- The help comment and the code can differ; the code wins. When they do, the comment
  is what to fix.
