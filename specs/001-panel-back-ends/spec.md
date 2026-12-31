# Feature Specification: One panel daemon, several kinds of panel

**Feature Branch**: `epd-backends`
**Created**: 2026-12-26
**Status**: Approved 2026-12-26
**Input**: "I would appreciate if we would modularize and reuse instead of double-maintaining a side channel"

## Context

The desktop's panel daemon drives one kind of panel: one without a controller of its own,
where our engine works out every drive frame. A second device, the Tolino Vision 3 HD, has
a display controller that plays the waveforms itself, one slow processor core and no 3D
graphics. It needs the same decisions (what to refresh, when, and how) and the same
connection to the desktop, but not the engine.

A second daemon would mean maintaining those decisions twice. Instead, the part that
differs, the **panel back end**, gets a boundary, and everything else is shared.

The daemon also still carries two paths no image ships: reading the screen from an X11
session, and the panel interface of the Note Air's original 4.4 kernel. The maintainer
decided on 2026-12-26 that both may go. This settles the question left open in
[#5](https://github.com/GlassineOS/epd/issues/5) and builds on
[#2](https://github.com/GlassineOS/epd/issues/2) (one description per panel) and
[#7](https://github.com/GlassineOS/epd/issues/7) (tests that don't depend on extracting
source text).

## User scenarios

### Scenario 1 – The Note Air stays as it is (Priority: P1)

**Given** a Note Air with the desktop running, **when** its daemon is replaced by the
restructured one, **then** the same input leads to the same refreshes: the same areas, in
the same order, with the same modes, and no slower. Settings, control commands and
per-application profiles work unchanged.

### Scenario 2 – A panel with its own controller (Priority: P1)

**Given** a device whose display controller plays the waveforms, **when** the desktop
starts, **then** it appears on the panel through the same daemon. Typing and scrolling use
a fast mode, a page or window that has come to rest gets clean greys, and ghosting is
cleared by the same rules as on the Note Air.

### Scenario 3 – A small device leaves out what it can't use (Priority: P1)

**Given** a device without 3D graphics, on 32-bit ARM, **when** the daemon is built for it,
**then** the build needs neither graphics libraries nor X11 libraries nor the engine, and
the daemon runs on the processor alone.

### Scenario 4 – A back end that can do less (Priority: P2)

**Given** a panel whose back end lacks a mode or a fine-tuning setting, **when** the rules
would choose it, **then** they use the nearest one the back end offers. A control command
for a setting this panel doesn't have is answered with that reason and changes nothing.

### Scenario 5 – Developing without a device (Priority: P2)

**Given** a computer without any e-ink panel, **when** the tests run, **then** a simulated
controller with limits like a real one's (a limited number of updates at once, waiting for
areas that overlap) takes the daemon's updates, and the tests check what the panel would
show in the end.

### Scenario 6 – The panel fails (Priority: P2)

**Given** a panel that doesn't power up or stops answering, **when** the daemon notices,
**then** it stops sending updates, says so in its status and its log, and the desktop keeps
running. It tries again at a bounded rate and never leaves the panel's high voltage on.

## Requirements

### The boundary

- **FR-001**: Everything that differs between kinds of panel MUST be behind one boundary.
  Receiving frames, greys and dithering, finding what changed, the refresh rules, control
  commands, status and profiles MUST exist once.
- **FR-002**: A back end MUST offer: open and close, update an area in a given mode, tell
  when an area is free, set the temperature, sleep and wake, and report a failure.
- **FR-003**: A back end MUST report what it can do: its size, its modes, whether it can
  shorten a fast mode, how many updates it can run at once, and which settings it knows.
  The shared part MUST decide from that report, never from the name of a device.
- **FR-004**: After the last update has finished, the panel MUST show what the shared part
  believes it shows. A back end that can't be sure MUST say so, and the area is then
  repainted cleanly. After a start or a failure nothing is certain, so the first update is a
  full clean one.
- **FR-005**: Which back ends a build contains MUST be a build choice. Which one runs
  MUST follow from the device's settings.

### What is known about the panel

- **FR-004a**: The picture the panel should show, and the estimate of how worn each area
  looks after fast refreshes, are shared: every back end gets them. The estimate MUST work
  at any panel size, and its weights MUST be adjustable per device.
- **FR-004b**: How far each pixel really got, and whether its drive is balanced, belongs to
  a back end that can cut a drive short. The Note Air's engine MUST keep this record, and
  the repairs based on it, unchanged.
- **FR-004c**: A back end whose controller always plays a drive to its end keeps no such
  record. It cleans by area, and the balance rests on the maker's waveform. Such a panel
  shows a change at once and takes its time for the rest:
  - a changed page of an app that replaces its pages (`pages=`) turns black and white at
    once, without waiting for more changes, and over greys too where the controller can
    push what that leaves;
  - its greys come once no further page has turned for `page_quiet` ms, or, while leafing (pages under 0.7 s apart), for
    the last gap and 0.25 s more: one rule for every panel, only `page_quiet` differs (0 with the engine);
  - every Nth page (the app's `pages=N`) is followed, at that rest, by a full refresh of the
    whole panel, and the pages count anew from that refresh.

  These are the build's starting settings (`debounce_ms=0`, `a2=any`); the device's settings
  and the control commands can change them. (Amended 2026-12-28.)

### Size and settings

- **FR-006**: The shared part MUST take the panel's size and rotation from the device's
  settings. No panel size may be fixed in it.
- **FR-007**: The engine MAY stay built for one size. If the device's settings name a size
  the back end doesn't support, the daemon MUST refuse to start with both sizes in the
  message.
- **FR-008**: The panel's voltages are not the daemon's business: it MUST NOT set, store
  or offer a setting for them.

### A panel with its own controller

- **FR-009**: The shared rules MUST be able to choose the mode of each update. Where the
  kernel's interface can't carry that choice, it is extended there, not worked around.
- **FR-010**: Updates that overlap a running one MUST end with the newest content. Newer
  content MUST replace waiting content instead of queueing behind it.
- **FR-011**: Such a back end has no pen support. A build without the engine contains no pen
  code.

### Removed

- **FR-016**: A daemon with such a back end MUST say at start, in
  `/run/glassine-epdd-desktop.caps`, which `eink.conf` settings have an effect on this panel:
  the per-app keys with their values, and each whole-panel setting it reads as `@key=` with the
  value that holds while `eink.conf` has no such line. Settings shows no other control. The
  engine build writes no file.
- **FR-012**: Reading the screen from an X11 session and the interface of the Note Air's
  original kernel are removed, with their settings, documentation and tests. A device's
  settings or a command that still names one MUST get a clear message, not silence.
- **FR-013**: Other programs in this repository (boot picture, recovery screen, panel
  tests) MUST keep working on the Note Air.

### Order of the change

- **FR-014**: The Note Air's behaviour MUST be compared before and after each step with
  recorded input. A step that changes it on purpose says so and is checked by eye.

## Contracts

| Contract | Owned / consumed | Version | Spec location |
|---|---|---|---|
| Desktop to panel daemon (frames, damage, pointer) | owned | unchanged | this repository |
| Control commands | owned | commands of the removed paths go | this repository |
| Device settings for the panel programs | owned | one new key: the kind of back end; without it, today's | this repository |
| Panel interface of the kernel for controllers | consumed | to be extended with the mode per update | GlassineOS/linux, `glassine/imx6sl-7.1` |

## Device scope and risk

Shared part: every e-ink device. Back ends: the Note Air's engine; controllers of the kind
in the Tolino Vision 3 HD.

A panel can be damaged by wrong voltages or by lasting imbalance in how it is driven. The
engine's own protections move with it unchanged. For a controller, the kernel sets the
voltages and the maker's waveform keeps the balance; the daemon only picks modes from it.
If the new daemon fails on the Note Air, the previous base stays bootable.

## Acceptance

- **Here:** all existing tests; recorded input compared before and after; the shared part
  tested at a second panel size; the simulated controller; a 32-bit ARM build without
  graphics and X11 libraries.
- **Note Air, supervised:** typing, scrolling, page turns, menus, pen, sleep and wake,
  compared by eye with the previous daemon before it becomes the default.
- **Tolino, supervised, started from memory:** the desktop appears, typing, scrolling, a
  page turn, ghosting after 20 page turns.

## Out of scope

- An engine for several panel sizes in one build.
- Colour panels.
- Pen support on the Tolino.
- The recovery's own panel daemon on the Tolino.
- Packages and images for 32-bit ARM.

## Success criteria

- **SC-001**: Recorded input gives identical refreshes on the Note Air before and after.
- **SC-002**: The Note Air's delay from a change to its refresh doesn't grow measurably.
- **SC-003**: The refresh rules exist once, and adding the controller changes none of the
  engine.
- **SC-004**: On the Tolino, the daemon uses under 30 MB of memory and no processor time
  while nothing changes. A typed character starts its refresh within 50 ms.
  [NEEDS CLARIFICATION: both limits are estimates until the first measurement.]
