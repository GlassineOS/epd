/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* glassine-epdd-desktop: e-ink refresh daemon for the sway desktop on the Note Air 1.
 *
 * Frames come from sway's glassine-epd output backend (epd-wl.c). The panel is
 * driven by the userspace engine, epd-engine.c + epd-drm.c (per pixel
 * scheduling, collisions queue, buffer copied at submit, DU frame cut, the
 * drive frames streamed over DRM). The daemon turns the damaged pixels into
 * grey (portrait screen -> landscape panel, same mapping as glassine-epd-show's
 * upright "ccw") and issues updates.
 *
 * The refresh decisions (which waveform, when to flash, cleanups, motion runs)
 * live in epd-policy.c: a pure state machine, host-tested (test/). This file is
 * its I/O: the frames, pen/touch evdev, the FIFO, and executing its actions.
 *
 * Damage is kept as a small list of rectangles (overlapping/nearby ones merged),
 * NOT one bounding box: a bounding box of e.g. a new window plus its panel task
 * button covers nearly the whole screen. Each burst (coalesced COALESCE_MS) is
 * sent per rectangle, waveform by size (fraction of the screen):
 * - small (<= du_max, pen strokes, typing, cursor): DU — fast, black/white only;
 * remembered and cleaned with GC16 after IDLE_GC_MS without damage
 * - medium: GC16 partial — correct greys, no flash (~0.5 s). While GC16s keep
 * coming (animation, scrolling) medium areas fall back to DU + cleanup
 * - large (>= flash_min, app switch, page turn): a flash of the area (inverted,
 * then real: see send_u) — leaves no ghosting
 * Each rectangle is first shrunk to the pixels that actually differ from what
 * the panel already shows (shadow): apps
 * repaint far more than they change (Xournal++ re-renders its whole canvas after
 * every stroke), and unchanged repaints must not flash.
 * DU on a large area left pixels half-transitioned (grey targets / old content)
 * until the cleanup: the "repaint does not complete" artifacts.
 * - at start, or on "full" via the control FIFO /run/glassine-epdd-desktop.ctl:
 * full-screen flashing GC16
 * - ghosting: DU updates are counted per 32 px tile; at an idle cleanup the
 * tiles with >= GHOST_MAX DUs since their last flash get a flashing GC16 —
 * only there (the old "full screen every 25 cleanups" flashed the
 * panel and other windows every ~20-80 s while scrolling)
 *
 * - windows: glassine-swayd and the shell report windows and popups (the FIFO's
 * hint lines, see is_hint): what repaints where one appeared, went or moved
 * gets one local flash at the idle cleanup. A popup that maps is painted fast
 * instead: dithered DU/A2 at once, the GC16 of its real greys queued behind it.
 *
 * FIFO commands (also env GLASSINE_EPDD="..." at start):
 * full full-screen GC16 now
 * verbose toggle the update log
 * du_max=F largest screen fraction sent as DU (default 0.03)
 * flash_min=F smallest screen fraction sent as flashing GC16 (default 0.35)
 * idle_ms=N the settle: GC16 cleanup after N ms without damage (default
 * 250, E-ink Center "Clean up after"; less = sooner after a stroke, but a pause mid-drawing
 * settles too)
 * pace=engine|fixed motion runs on the mainline engine: the next frame is read when
 * the engine can start it (default engine: what the panel takes,
 * no frame read only to be replaced in the queue) /
 * every run_ms
 * motion=binary|adaptive motion runs: one paint for every step (binary:
 * dithered A2/DU; the engine's default: adaptive mmin=mmax=a2_2,
 * i.e. fixed A2/2 with payback) / the paint follows the speed of the finger
 * or fling, GC16 .. DU4 .. A2 .. A2 cut to 8/6/4(/2) frames (engine
 * only; epd-policy.h "motion=adaptive")
 * ladder=a,b,c,d,e[,f] adaptive: the speeds (screen heights/s) between its seven
 * steps (default 0.12,0.3,0.8,1.6,3.2); f, into A2/2 (1 drive
 * frame, faint), is off unless given
 * steps=a,b,c[,d] adaptive: frames of the cut A2 steps (default 8,6,4,2;
 * 2..10, falling)
 * ahead=predict|run|off sway (wl), motion runs: when to answer a frame (DONE) so
 * sway and the app draw the next one. The frame is in wlsrc
 * once it arrived, so it may go early. predict (default):
 * when the next read is due within the time sway took to
 * deliver a frame after DONE (75th percentile of the last 16)
 * — the read is due when the engine frees the run's area
 * (epd_stream_free_ms: what runs there, by its real waveform
 * length) minus the read + hand-off lead; the next frame
 * then likely lands just before it. run: at once; off: only
 * after the read (one frame in flight, the apps at the
 * panel's pace)
 * ahead_ms=N ahead: at most one early DONE per N ms (default 23: <= 43.5 app frames/s, the A2/2 stagger shows a step every 2nd 85 Hz frame = 42.5/s; was 30)
 * ingest_kernel=row|tile|scalar the dma-buf ingest's convert: row =
 * today's (default; the WC-safe one), tile = R8 rows with
 * the LUT in registers / XRGB in 64 x 64 tiles + a NEON
 * transpose (for sway-heap's cached buffers), scalar = the
 * tile loop in plain C (the A/B). The same bytes. Also
 * GLASSINE_INGEST_KERNEL; live
 * ingest_bands=N dma-buf frames of >= 0.3 Mpx in N parts (1..4; default
 * 1) on the ingest's own pool (GLASSINE_INGEST_CPUS, default
 * 1-4); also GLASSINE_INGEST_BANDS; live
 * ingest_sync=off|on|N the ingest's DMA_BUF_IOCTL_SYNC on a helper pinned to
 * CPU N (on = 0, a Silver core): START waited for, END
 * not (default off; also GLASSINE_INGEST_SYNC; the helper keeps
 * its first CPU). "stats" prints the three when one is on
 * ingest_partial=on|off with an ingest switch on: the syncs cover
 * only the bytes read (DMA_BUF_IOCTL_SYNC_PARTIAL, GlassineOS
 * linux 9fbb3532981d; a kernel without it: the whole buffer,
 * as off). Default on; also GLASSINE_INGEST_PARTIAL; live
 * run_ms=N motion runs, pace=fixed: at most one update per N ms
 * (default 100)
 * run_fold=N motion runs: DU updates per burst (default 1)
 * run_end=partial|flash end of a run: partial GC16 (~0.5 s, no flash) unless its area
 * is ghosted (then a local flash, ~1 s) / always the local flash
 * run_end_preempt=on|off (default on) a new motion step takes the pixels of a run end (melt or GC16) and of the
 * idle payback at the next frame boundary instead of waiting for them (docs/knobs.md "Run end"). Live
 * settle=melt|gc16 how black and white settles into greys: a run's end (the area run_end= picks) and the calm
 * paints (the shell's bar and popups, a popup opening or closing). melt (default)
 * = DBK: each pixel of the A2 dither melts to its grey with the
 * T3x1 melt (a one-way partial drive, no flash); the dark greys
 * (level <= 22) on white go to black first with the uncut A2;
 * black/white targets as before; no dc_pay_run there / the GC16
 * (the frames of a build without the melt, bit for bit). Live. A calm
 * paint under melt is all black and white first (popupdu=), the melt behind it
 * melt_rail=N melt run end (0..8, default 4): 0 = black/white targets keep the
 * GC16's cells (as above); N > 0 = a pixel on a rail that stays on
 * it gets N frames into that rail (white on white white frames,
 * black on black black ones), the other rail the A2 swing, no GC16
 * flash; the run end is then always a flash of the stale pixels.
 * The white-ward debt of the white frames is not paid there
 * (docs/knobs.md). Live
 * melt_seq=LIST the melt run end's frames per grey level and rail as explicit short
 * sequences instead of the own-curve counts (the default is the shipped table
 * EPD_MELT_SEQ_DEFAULT, the picks of the eye-match rounds): LIST = LEVELb:SEQ,
 * LEVELw:SEQ,... (LEVEL even 2..28; b = from black, w = from white,
 * a dark level 22 and below has b only: from white it goes to black
 * with the A2 first; SEQ = up to 12 frames of W (white), B (black),
 * 0 (idle)), e.g. melt_seq=22b:WWBW,18b:W0WW,26w:BB. Each line
 * is put on the shipped table (what it does not name stays); an entry
 * with no frames ("22b:") and the empty "melt_seq=" give the shipped
 * table again, "melt_seq=counts" the pure own-curve counts; a bad line is refused
 * whole (stderr says why). From the next run end (a melt in flight
 * finishes on its table). GLASSINE_MELT_SEQ is the first value
 * dc_pay_white=0|1 melt run end (default 0): black-ward debts are paid too, with
 * white frames before frame 0 of a cell that starts from white
 * (dc_pay_melt's cap and ladder); 0 = white-ward debts only. Live
 * dc_pay_idle=N idle payback (0..16, default 4, 0 = off): while the panel is idle
 * and the link up, 64 rows a visit every 250 ms: a pixel resting at
 * its rail with a debt that rail pays (black: white-ward, white:
 * black-ward) of >= min(3, N) gets min(debt, N) frames into its own
 * rail, invisible; never a grey. Live
 * dc_leak=N the DC record leaks (0..3600 s half-life, default 20, 0 = off): rows are
 * scaled by 2^(-dt/N) when looked at (a payback pass, the idle tick),
 * truncated toward 0. Live
 * dc_pay_melt=N DC payback cap (0..16, default 0 = off: the frames of a build
 * without it) of the melt run end: extra black frames where a pixel
 * is at black (a grey melted up from black, a dark grey after the
 * A2, black on black with melt_rail), per pixel the largest of
 * 1, 2, 4, ... N within the surplus after the cell's drive. Live
 * quiet_ms=N no input for quiet_after ms: at most one update per N ms (default
 * 2000, 0 = off) — clocks, htop, progress bars collect instead of
 * repainting all the time; any touch/pen/key lifts it
 * quiet_after=N ms without input before quiet_ms applies (default 5000)
 * jit=on|off engine: each drive frame rendered just before its flip
 * (default on) / as soon as the last one flipped
 * jit_size=on|off jit: the render lead by the next frame's size (pen piece,
 * mid, whole panel, stagger; epd-jit.h, default on: one big
 * frame no longer holds the small frames' lead high) / one
 * decaying max over every frame (the old lead)
 * handoff=inbox|lock engine: a submit is a message the drive thread applies
 * (default; the main/pen thread never waits for the stream
 * lock) / the submitter takes the stream lock itself (the
 * old path: 10-16 ms per hand-off on a scroll; )
 * drive_prof=on|off engine (default off): the drive thread's
 * split per loop iteration (drain, schedule + claim parts,
 * upload, GPU submit, fence wait, CPU render, advance, flip
 * wait, flip, JIT sleep, slack; by frame type), a summary
 * every prof_every s on stderr ("epd-prof drive/update/
 * threads/cores" lines; fields: epd-drm.c "drive_prof"),
 * end-to-end records per update, the threads' CPU/wait
 * (schedstat), core busy and CPU pressure from a non-RT
 * sampler; "stats" also writes the newest 1024 records to
 * /run/glassine-epdd-desktop-frames.csv. eink.conf: @drive_prof=on
 * drive_prof_csv=PATH|off ... plus one CSV row per iteration into PATH (and
 * PATH.freq: the 20 Hz cpufreq samples); implies on. PATH must be a file
 * name in /run/glassine-epdd-prof (the daemon creates it; root's, 0750,
 * the panel group, video by default; epd-profpath.h): any other path is refused, and the file is
 * created at 0640. The path must not contain another command's word (stats,
 * sleep, state, heal, mark, wake, ...): e.g. /run/glassine-epdd-prof/dprof.csv
 * main_prof=on|off the main thread's split per burst (snap/ingest, scan,
 * policy, dizzy, commit, the sends; "epd-prof main" lines)
 * main_prof_csv=PATH|off ... one CSV row per burst into PATH (the same rule)
 * prof_every=N both summaries every N s (default 5)
 * busy=F busy content (video, animations): >= 3 bursts a second covering
 * >= F of the screen count as motion like a finger, so their run
 * waits for the app's frame gap (default 0.03, 0 = off; see BUSY_N
 * in epd-policy.h). Per app: eink.conf busy=on|off
 * shot save the panel buffer and a fresh full-screen read as
 * panel-order PGMs in /run/glassine-epdd-prof (glassine-shot-panel.pgm,
 * glassine-shot-src.pgm; dcmap writes its own there too)
 * burst=du old behaviour: every burst DU (+ idle cleanup); burst=auto: sized
 * clean=partial|full idle cleanup of DU areas as GC16 partial / full-mode (flash)
 * deadband=T sway's GPU keeps a pixel's last accepted grey while
 * |new - accepted| < T (0..16, default 0: off, no extra work;
 * a GLES grey sway only, others: nothing): fewer
 * dot flips in video and slow gradients, error < T. After a
 * quiet gap (idle_ms / 2) sway sends the true picture, which
 * the cleanup then reads. eink.conf: @deadband=T
 * hints=on|off what apps say their frames are (sway: the ink protocol's
 * set_content) is followed (default on): a page at once,
 * exact, in one refresh, no debounce hold (in a pages=
 * app painted as any page turn, page_turn=); a flash as a
 * page with every pixel of its damaged area driven,
 * changed or not (epd-said.h); the app's controls (ui) like the
 * shell's, never a run or a flash; a step of a
 * movement as a run, ended by the first other frame there
 * (CONTENT_* in epd-policy.h). off: such frames are
 * treated as any other. eink.conf: @hints=off
 * gamma=G grey curve out = 255*(in/255)^G (default 1.8). The panel
 * shows 16 levels (top nibble), so UI light greys (Adwaita's
 * #f6f5f4, #deddda) land on white; G > 1 darkens them into
 * visible levels. Triggers a full refresh.
 * grey=luminance|luma sway frames' grey value (epd-grey.h): true luminance
 * (default, saturated colours keep their
 * lightness, pure green no longer level 6) or the old luma.
 * Sway's own grey output (R8) follows @grey at sway's start
 * (its HELLO says which)
 * ink=off|apps direct pen preview (below): never / in the ink areas: under sway
 * the visible part (nothing above it) of each window whose app has
 * ink=on (eink.conf), from sway's "ink" lines
 * bench=start hand the panel to glassine-epd-bench for one synthetic test (it
 * execs back; see glassine-epd-bench.c: start it with glassine-epd-bench start)
 * epdlab=start hand the panel to glassine-epdlab for one blind synthetic test (it
 * execs back; start it with glassine-epdlab start SUITE, see docs/epdlab.md)
 * pointer=on|off sway: the mouse pointer on the panel (default on; see "the
 * mouse pointer" below) / never (one erase if it shows)
 * reexec exec /usr/sbin/glassine-epdd-desktop again (same PID: updates without
 * ending the desktop session)
 * temp=N|auto mainline engine: waveform temperature N C (A/B tests: the
 * adapter's source is not the panel, e.g. the battery warm while
 * charging) / the adapter's again; from the next update
 * dry=on|off mainline engine: link without the panel's high voltage (the
 * panel does not change; timing diagnosis) / normal. Live from
 * the next link up, no reexec (so also after a GPU hang); env
 * GLASSINE_EPDD_HV = 0 / 1 keeps it across later reexecs
 * gpu=off|on|check mainline engine: drive frames on the CPU / on the GPU / on the
 * GPU with the CPU rendering too, every 16th frame read back and
 * compared (a difference sends the CPU's and turns the GPU off);
 * gpu=pad: the CPU renders into the GPU's scanout buffers
 * (diagnosis). Reexecs (env GLASSINE_EPDD_GPU = 0 / 1 / 2 or check /
 * 3 or pad); default off. the old check read the scanout
 * mapping (~450 ms a frame) and so over-drove (inverted) the
 * panel: new GPU paths get dry=on runs first
 * reload re-read /etc/glassine/eink.conf (also done when it changes)
 * cut=auto|N DU frame cut (0..5: 22..17 frames at
 * 24 C, 267..210 ms; ). auto (default): 5 during motion runs,
 * 0 otherwise; only switched with no DU in flight (the driver
 * rebuilds the DU LUT in place)
 * matched=on|off motion runs' cut A2 steps: a pixel whose transition opposes
 * its DC record gets the length that cancels it (2..10 frames)
 * instead of the step's (epd_set_matched); default on (with
 * model=panel: the length the pixel needs, see model=)
 * matched_from=N matched_cap=N where it may lengthen: cut steps of >= N frames
 * only (default 2: every cut step), by <= N frames (default 3;
 * 0 = to any length, v1; 3 "made a hell of a
 * difference" over 0, paying pixels took new content sooner)
 * payback=on|off glassine-settings "Anti-ghosting": the defaults of matched=,
 * payback=, heal= and model= below / the paint alone
 * (matched=off payback=wait heal=0 model=dc snap=off)
 * payback=nonblock|preempt|wait matched cuts: pixels made longer than their step do
 * not hold up the next step (it starts around them; they take
 * the newest content when free; epd_set_nonblock). preempt:
 * as nonblock, and a paying pixel whose content changes takes
 * the new step at once (with model=panel). Default preempt
 * heal=N heal_from=N payback=nonblock: in scroll steps cut to >= heal_from frames
 * (default 2) or uncut, idle unchanged black/white pixels the
 * panel model finds >= N frames short of their level get a few
 * drive frames toward it, without holding up a step
 * (epd_set_heal; the leftovers of a fast scroll stayed while it
 * slowed down). Default 2; 0 = off
 * heal_len=N heal runs of up to N drive frames whatever the step's
 * length (A2/2 steps give 1, too few to heal; 0 = len - 1)
 * snap=on|off GC16/DU/DU4 start a black/white pixel from where the panel
 * model has it: one a cut A2 left nearer its target's rail
 * is not swung the whole way (+20 to the DC record per cycle)
 * and the heal tops up every idle pixel of the rect short of
 * its level (a partial GC16 skipped those: epd_set_snap).
 * Part of payback=on (default on)
 * model=dc|panel|optical|track matched cuts' lengths from the DC record or the
 * panel model (default: to what a pixel needs to reach its target,
 * longer where the DC record asks for more; optical: the model
 * alone, the record drifts); track:
 * keep the model only for the dc: stats' shortfall (epd_set_model)
 * claim_kernel=soa|packed|check the claim's pixel pass on the engine's six
 * arrays (soa, default) or on the unified state's packed
 * words D/W/T, one sweep per row (packed;
 * the same decisions bit for bit, the arrays still the
 * engine's state, each row packed and unpacked);
 * check: both, the arrays' result kept, differences
 * counted and logged (slow). Also GLASSINE_CLAIM_KERNEL; live
 * @claim_state=arrays|packed|check eink.conf only (or GLASSINE_CLAIM_STATE): the
 * engine's per-pixel state: today's six
 * arrays, the packed words D/W/T as the only state (W shared
 * with the GPU: no W upload; the default), or both compared
 * per claim. NOT live: read when the engine opens (a reexec).
 * The stagger runs on the engine's D and T in place (the
 * lanes: cut steps armed per 16-px line and evicted at rest); it needs claim_state=packed with D/T dma-bufs,
 * else the engine does the steps
 * claim_bands=N claims of >= 0.3 Mpx in N row bands (1..4; default 4; 1 = one band,
 * the old way) on the worker pool, either kernel, the same bytes
 * . Also GLASSINE_CLAIM_BANDS; live. With N > 1 the
 * stream thread runs at FIFO 51 (above the workers)
 * drive_overlap=on|off big claims go out as a job (its N bands on the workers)
 * and take effect two frames later; the stream thread never
 * waits for one (default off; live, from the next loop).
 * Refused while the stagger is on (a log line)
 * mixtick=X,Y,W,H[,MS]|off a test: a full GC16 over that panel rect every
 * MS ms (default 1000; a GC16 on the panel takes ~0.9 s, so at 1 s the
 * engine is rarely idle: 3000 leaves it gaps) (an exact update that drives every pixel of it, the
 * content unchanged; beside a scroll it makes mixed frames). Default off; not kept by a reexec
 * stagger_keep=on|off a grey pixel that stays grey is left alone when something moves beside it: the
 * fast steps know only black and white, and turned every grey of a changed box to dots (default on; live, from the next line that joins)
 * lane_par_lines=N the stagger's target phase in parts on the worker pool when it
 * places N lines or more (16-px lines with WANT, fresh arms and
 * new targets; default 2048; 0 = one part always; live). The
 * "stagger phases" stats line gives each side's ns per line
 * update_job=pool|main a burst's scan, commit and the levels of its big sends
 * (>= 0.25 Mpx) in parts on a pool, the main thread taking
 * parts too and waiting (default pool; main =
 * the old one pass). The same bytes. Also GLASSINE_UPDATE_JOB; live
 * update_cpus=gold|silver|LIST where the job's helpers run (default silver
 * since 10-27, ; LIST like 1-4). gold with update_rt=fifo =
 * the stream's own frame workers (shared with claim_bands:
 * a worker takes band and render parts first); every other
 * choice = 4 helpers of the job's own. GLASSINE_UPDATE_CPUS; live
 * update_rt=fifo|nice fifo (default): the stream's workers at SCHED_FIFO 50 (the
 * stream thread then at 51, above them); the own pool's
 * helpers at FIFO 39, below the pen thread (40). nice:
 * SCHED_OTHER nice -10, as the main thread. GLASSINE_UPDATE_RT;
 * live (at the next job)
 * worker_rt=fifo|nice the stream's frame workers (render, copy, claim bands,
 * gold+fifo update parts): SCHED_FIFO 50 (default, today) or
 * SCHED_OTHER nice -10 (no rt_umin then); the stream thread
 * stays FIFO either way. GLASSINE_WORKER_RT; live (at the next job)
 * stagger=on|off motion runs' cut A2 steps (gpu=on): staggered on the
 * GPU instead of stepped whole: each pixel steps
 * on its own blue-noise phase group, 1/len of the area starts a
 * step each frame, so new content shows from the next frame
 * on; greys dithered by the same pattern. Ends at the run's
 * cleanup. Live; default off. stagger=check: on, and the CPU
 * reference steps a copy in lockstep (every 4th frame's words and
 * each hand-back's state compared, differences logged; slow)
 * stagger_direct=0|1 stagger frames image-stored into the scanout buffer (1, the
 * default) or drawn through its framebuffer as the engine's
 * frames are (0); live
 * stagger_tskip=on|off the stagger pass skips tiles (256 x 8 px) idle for a
 * group cycle: no work, no target or state change (their
 * no-drive output only; the same result). Default on
 * (606afac; not with stripes in grey mode); live
 * stagger_lead=on|off a workaround for the A509's lost wave :
 * every stagger compute pass gets a leading workgroup row
 * whose stores go to scratch rows. Default off (also
 * GLASSINE_STAG_LEAD=1); NOT live: on only if on when the
 * stagger's GPU side opens (eink.conf "@stagger_lead=on"
 * at the start), a later "on" waits for the next open
 * stagger_ctl=0|1|2|3|4 stagger_pay=N the stagger's controller: steps only as long
 * as the panel model needs to reach the rail / and DC payback
 * steps for records >= N frames (0 = none); 2: payback also
 * through the idle slots, same-way steps without an idle
 * between (epd-stagger.h); 3: a pulse instead of the idle
 * frame (a step may drive its whole cycle, reversals too).
 * Default ctl 3, pay 0
 * 4: ctl 3's steps on GPU bit planes (epd-bp4.h,
 * the bit planes): lanes, stagger_pay=panel, cap <= 3 and a 64-row
 * layout only (else ctl 3 runs, said once); one-frame
 * steps (G 2); its idle period is fixed (not stagger_k)
 * stagger_pay=panel stagger_cap=N ctl 1-3: panel mode's payback rule instead
 * (matched cuts): a pixel going to the other rail drives
 * the longer of its need and the record against it, at most
 * N frames past its need; nothing at an idle rail. N
 * default -1 = matched_cap (0: none = 7, the most it holds;
 * 1-7). stagger_pay=N goes back to the frames rule. Default
 * off (epd-stagger.h)
 * stagger_stripe=0|64|blocks|cells[N|WxH]|wbayer the phase groups as 64 px column stripes instead of
 * the blue-noise ranks (faster on the GPU:
 * 18.1 -> 15.9 ms a full scroll, measured in the since
 * removed grey mode). Default 0 = the blue
 * noise (64 was the earlier default).
 * stagger_stripe=blocks: the stripes
 * cut into 64 x 64 blocks, a block's group by a 16 x 16
 * Bayer pattern over the block grid (G 2: a checkerboard;
 * no long vertical seams, the same work; 2).
 * Default off. stagger_stripe=cells (8 x 8), cells16,
 * cells32, cellsWxH (W 8 16 32 64, H 1..64, powers of
 * two): W x H cells, a cell's group by its blue-noise
 * rank inside its 64 x 64 tile (a word one group; the
 * GPU runs a tile's cells in rank order: a wave one
 * group; ). Default off. stagger_stripe=wbayer:
 * 8 x 1 cells (a word) in a Bayer order over (word, row):
 * G 2 a checkerboard of words (looks like
 * blue noise mid-scroll, a word one group). Default off.
 * All live, from the next motion run
 * stagger_k=K ctl 3: the most pulses without an idle frame (default 8)
 * stagger_idle=pixel|shared ctl 4: the idle per pixel as ctl 3's K (pixel,
 * default) or the shared word-diagonal mask (shared: cheaper
 * on the GPU, 32 px columns idle together). From the next run
 * stagger_a21=on|off ctl 3: A2/1 -- an A2/2 run's steps at G 1 (every pixel
 * decides on every panel frame, a pulse a frame, an idle
 * after K) instead of G 2. Default off, next run
 * stagger_rest=MS a line rests (for an exact update, at idle) MS after its targets last changed (default 250)
 * stagger_warm=on|off the next run's state work done once the panel rests
 * (the engine idle after its last update): its start then
 * finds nothing to resolve. Default on
 * hammer_top=N the rail hammer (stagger_pay=panel): an arrival at black /
 * white with a partial history (from a grey, or a reversal:
 * the model short of the whole drive) gets N frames (0..7)
 * past its need into the rail -- an optical reset (default
 * 2; 0 = off; next run)
 * hammer_idle=N the opportunistic hammer (stagger_ctl 4): while a run is on, a
 * pixel resting at a rail (nothing to drive, nothing owed)
 * gets one frame into its own rail about every N cycles
 * (0..32; phased per pixel by its blue-noise rank; only in a
 * slot with no real work; counted in the DC record, never
 * gated by it). Default 8; 0 = off; next run
 * dc_pay_flash=N DC payback cap (0..48, default 16, 0 = off) of the GC16s of a
 * window or app change: the flash of the window being repainted
 * and the big-change GC16 (a rect > du_max, or a quality app).
 * dc_pay_run (default 4) stays the cap of every other partial
 * GC16 (idle DU cleanup, ghost clear, ink debt, wake);
 * dc_pay_flash=4 = the frames of a build without it. Live
 * dc_wide=0|1 stagger_ctl 4: the DC record 16 bits (saturating at +-32767)
 * instead of 8 (+-127). Default 0; next run
 * dc_pay_rest=N stagger_ctl 4 (0..3, default 2, 0 = off): the maintenance visit
 * pays a pixel resting at its rail whose rail pays its debt
 * (white rail: black-ward, black rail: white-ward) N frames
 * into that rail, every visit while the debt is >= 3 frames.
 * Wants dc_wide=1 for debts above 127. Next run
 * dc_pay_sep=0|1 stagger_ctl 4 (default 1): payback frames owed in their own
 * counter, not the hammer's: a new arrival does not replace
 * them (hammer frames are paid first). Next run
 * hammer_sat=M stagger_ctl 4 (0..7, default 4, 0 = off): hammer_idle pulses
 * stop for a pixel after M pulses since its last arrival
 * (optical only: never gated by the DC record). Next run
 * gpu_hang_test=1 a test: the next GPU drive frame is not waited for and
 * taken as hung (the abandon), the revive brings the GPU
 * back once it finished (2 s later)
 * stagger_timer=0|1 GPU timer queries on the stagger's passes (stats: GPU ms)
 * dither=on|off motion runs: ordered-dither greys to black/white for DU (default
 * on) instead of leaving them for the cleanup; the run's end
 * GC16 restores real greys
 * popupdu=dither|bw the DU ahead of an exact refresh, and of a calm paint's melt: greys ordered-dithered (default) or thresholded
 * to black/white (the GC16 behind swings only the true greys)
 * page_turn=melt|gc16 a page change of a pages= app: a cut black/white step, the melt behind it (default) / one GC16 partial
 * dither_pattern=blue|bayer|dizzy the dither of dither= / popupdu=dither (C_DITHER)
 * and DU4 (C_Q4), CPU and GPU alike: 64 x 64 blue noise
 * (default; transposed + shifted by 32, independent of the
 * stagger's groups), the old 8 x 8 Bayer, or dizzy (error
 * diffusion in a random order, epd-dizzy.h, CPU only: its
 * commits are uploaded, not mirrored on the GPU; C_Q4 takes blue
 * noise). The stagger dithers
 * nothing. An app's own: dither= in its eink.conf
 * line. Live, from the next commit
 * dizzy_reuse=on|off dizzy: a scroll's dots move with the content (a tile
 * whose greys moved unchanged keeps its dots, the rest is
 * dithered; commit_dizzy). Default off (a feel check)
 * dizzy_where=gpu|cpu dizzy's dots on the GPU (the ingest's context, ES 3.1
 * compute; epd_ingest_dizzy) when the ingest is up, else
 * the CPU bands; motion runs and layered stills only (serial
 * stills and dizzy_reuse stay on the CPU). Default cpu: the
 * layered shader faults (barrier with >1 wave) or is 7x
 * slower on the A509; the block form (below)
 * is untested there
 * dizzy_form=block|layered which GPU shader (dizzy_where=gpu): block = one
 * invocation per 8x8 block, no shared memory or barriers,
 * the dots of epd_dizzy_block (not the CPU's layered dots:
 * dizzy-like), a wlsrc frame's rect read from
 * the ingest's own texture (no upload); layered = the
 * shader, = the CPU's dots. Default block. Live
 * dizzy_threads=N dizzy's threads, 1..8 (the main thread included;
 * default 8, ~15 % faster than 4). The 4th and later run on the slow cores
 * (the stream's SCHED_FIFO threads keep the fast ones).
 * The dots don't change with N (fixed 64-row bands). Live
 * dizzy_still=layered|serial dizzy outside motion runs (presses, popups):
 * the 8-layer form (default: the faster one) or the gist's
 * serial one (a little better near the rails, ~1.5x the time);
 * motion runs always layered
 * a2=any|bw a panel with its own controller: may its fastest black and white mode go over greys
 * too? Default any: quicker, and the clean-up behind it pushes what it leaves (where the
 * controller can't push, A2 stays black/white -> black/white). bw: only from black or white
 * debounce_ms=MS a repaint after a quiet time waits until no damage came for MS (0 = off).
 * Default 150; 0 for a panel with its own controller
 * a2=on|off engine only: DU updates run as the WBF's A2 (10 frames, ~120 ms
 * at 24 C) where every changed pixel is black/white -> black/white,
 * else DU (default on)
 * boost=N any touch/pen/key input raises every CPU cluster's minimum clock
 * to its top until N ms after the last input (default 0 = off:
 * no gain measured, see boost_set)
 * boost_run=on|off with boost=N: the boost also lasts while a motion run does, up to
 * 3 s after the last input (default off; no measured
 * gain over boost=150, 2+2 windows; )
 * main_nice=N the main loop's (ingest + policy) nice, -20..19 (default -10), and
 * main_slice=US its EEVDF slice in us (sched_attr.sched_runtime, 100..100000; 0 =
 * the kernel's 2.8 ms; default 1000). A device A/B (GNOME
 * Software scroll + 8 busy loops in the desktop's cgroup):
 * late frames per 30 s 13/15/19 -> 7/13/10; the slice alone did
 * nothing, the weight does. Nothing changes with idle CPUs. Only
 * this thread: the SCHED_FIFO stream/pen threads keep theirs, and
 * epdd starts no apps (sway would pass a nice on to every app)
 * nwork=N engine only: threads a frame's render/copy is split over, 1..4
 * (default 4; )
 * rt_umin=N|default engine only: uclamp.min (0..1024) of those SCHED_FIFO threads;
 * default = the kernel's RT default (1024: RT runs at fmax)
 * qos=global|off|cpu:N engine only, from the next link-up: CPU wakeup latency hold
 * while the link is up. global (default) = cpu_dma_latency 0, all
 * CPUs WFI only; cpu:N = only the stream's CPUs, N us (cpu:0 =
 * none; fast-cluster core pc exits in 563 us, the budget ~700 us)
 * keepalive=N engine only: link + rails stay up N ms (<= 5000) after input, so
 * the next update starts at once (default 2000; 0 = off)
 * link_warm=N engine only: after the 400 ms linger the rails go down but the
 * DSI pipe + bridge stay up N ms ("warm idle"), so the next update
 * or pen hover only raises the rails (kernel 0051 "rails" param;
 * without it: the old full link down). Default 30000; 0 = off.
 * sleep/pause park the stream: the link goes fully down at once
 * link_log=on|off engine only: log every link transition (cold / warm up, warm,
 * down) with its CLOCK_MONOTONIC time and durations (default off)
 * sleep / wake glassine-powerd around suspend: "SLEEPING" banner, updates off /
 * banner replaced by the screen, updates on
 * pause / resume stop touching the panel (e.g. while glassine-greytest owns it);
 * resume repaints everything with a full GC16
 * mark log the time (ms, the verbose log's clock): t0 for latency tests
 *
 * usage: glassine-epdd-desktop [-v|-vv]
 */
#define _GNU_SOURCE             /* CPU affinity (dizzy's slow-core workers) */
#include <dirent.h>
#include <stdarg.h>
#include <errno.h>
#include <sys/wait.h>
#include <linux/input.h>
#include <fcntl.h>
#include <math.h>
#include <linux/fb.h>
#include <poll.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <ctype.h>
#include <grp.h>
#include <signal.h>
#include <pthread.h>
#include <sys/syscall.h>
#include "epd-policy.h"
#include "epd-ghost.h"
#include "epd-refresh.h"
#include "epd-said.h"
#include "epd-motion.h"
#include "epd-backend.h"
/* Which back ends a build holds (FR-005): the engine, unless -DEPDD_NO_ENGINE;
 * then the controller back end (-DEPDD_BE_MXC, -DEPDD_BE_SIM), and nothing of
 * the engine, the GPU or the pen */
#ifndef EPDD_NO_ENGINE
#define EPDD_ENGINE 1
#include "epd-drm.h"
#include "epd-be-engine.h"
#else
#if !defined(EPDD_BE_MXC) && !defined(EPDD_BE_SIM)
#error "a build without the engine needs a back end: -DEPDD_BE_MXC and/or -DEPDD_BE_SIM"
#endif
#include "epd-be-ctrl.h"
#ifdef EPDD_BE_MXC
#include "epd-ctrl-mxc.h"
#endif
#ifdef EPDD_BE_SIM
#include "epd-ctrl-sim.h"
#endif
#endif
#include "epd-adapter.h"
#include "epd-upd.h"
#ifdef EPDD_ENGINE
#include "epd-stagger.h"
#endif
#include "epd-glyphs.h"
#include "epd-wl.h"
#ifdef EPDD_ENGINE
#include "epd-ingest.h"
#endif
#include "epd-grey.h"
#include "glassine-epd-output-proto.h"
#include "epd-dither.h"
#include "epd-dizzy.h"
#ifdef EPDD_ENGINE
#include "epd-brush.h"
#include "epd-penstyle.h"
#include "epd-inkarea.h"
#include "epd-greyink.h"
#endif
#include "epd-profpath.h"
#include "epd-group.h"
#ifdef EPDD_ENGINE
#include "epd-knobs-ctl.h"
#endif
#ifdef EPD_GPU
extern int epd_gpu_stag_timer;         /* epd-gpu.c: the stagger's timer queries */
extern double epd_gpu_stag_ms[3];
extern double epd_gpu_bp4_ms[4];         /* epd-gpu.c: stagger_ctl 4's pack, visit, drive, frames */
extern int epd_gpu_stag_tskip;         /* epd-gpu.c: stagger_tskip= */
extern int epd_gpu_stag_lead;          /* epd-gpu.c: stagger_lead= */
#endif

#define PW_MAX 1872             /* the largest panel (landscape): the arrays' size */
#define PH_MAX 1404
#ifdef EPDD_ENGINE
#define PW PW_MAX               /* the engine's one panel (FR-007: another is refused) */
#define PH PH_MAX
#else
static int PW = PW_MAX, PH = PH_MAX;    /* the device's settings (FR-006) */
#endif
#define CTL "/run/glassine-epdd-desktop.ctl"

/* one update for the panel, in its (landscape) coordinates */
struct panel_update {
    int x, y, width, height;
    int waveform_mode;          /* WF_* */
    int update_mode;            /* 0 partial, 1 full, 2 a flash of the pixels that need one */
};

static int verbose;
/* the panel, through the boundary (epd-backend.h): everything the daemon shows
 * goes to it. It reads the pixels straight from `shadow` (which is what an
 * update shows, see commit). NULL: not open, or closed for a reexec */
static epd_backend *pbe;
#ifndef EPDD_ENGINE
static epd_be_ctrl be_ctrl;     /* (its settle= is set before it opens) */
#endif
#ifdef EPDD_ENGINE
/* the engine back end's stream, for the engine's own settings, counters and
 * diagnostics; NULL on another back end */
static epd_stream *eng;
static epd_be_engine be_engine = { .a2 = 1, .levels = "/run/glassine-epdd-desktop.levels" };
#endif
#ifdef EPDD_ENGINE
static epd_rect mixtick_r;              /* (mixtick=: w 0 off) */
static int64_t mixtick_at;
static int mixtick_ms = 1000;
#endif
static int64_t eng_temp_ms;
static int temp_override = -100;     /* "temp=N": waveform temperature in C; -100 = the adapter's */
static epd_adapter adapter;             /* /etc/glassine/epd.conf (epd-adapter.h), read at start */
#ifdef EPDD_ENGINE
static int ingest_wait = 1;         /* ingwait=on|off: wait for the buffer's producer on the CPU first (the split) */
static int ingest_view = 1;         /* ingest_view=on|off: read sway's tagged R8 frames in place (no copy) */
static void wl_view_off(void);
static void dz_prep_drop(void);
#else
static void dz_prep_drop(void);
#endif
static int wl_lazy = 1;             /* lazy=on|off: convert a frame only when it is read (epd_wl_set_damage) */
static int band_t;                  /* deadband=T (0..16; sway's GPU) */
static epd_said said;               /* what an app said its newest frame is (wl_hint, epd-said.h) */
static void band_push(void);
static void wl_lazy_set(int on);
static int wl_ahead = 2, wl_ahead_ms = 23;  /* ahead=off|run|predict (0/1/2), ahead_ms= (sway: early DONE in runs) */
static box last_rd;                         /* the last burst's damage (portrait): the run's area */
static int64_t wl_done_at;
/* payback for every cut A2 (user, "panel mode is orthogonal to it
 * all and should always be active for anything A2"): matched cuts with the
 * panel model's DC-aware lengths, preemption and healing; the knobs stay for
 * comparisons (matched=off payback=wait heal=0 model=dc = the paint alone) */
#ifdef EPDD_ENGINE
static int eng_matched = 1;          /* matched=on|off: matched cuts (epd_set_matched) */
static int eng_matched_from = 2, eng_matched_cap = 3;  /* matched_from= / matched_cap= (epd_set_matched_rule) */
static int eng_nonblock = 2;        /* payback=nonblock|preempt|wait (epd_set_nonblock 1|2|0) */
static int eng_heal = 2, eng_heal_from = 2; /* heal= / heal_from= (epd_set_heal) */
static int eng_heal_len;                    /* heal_len= (epd_set_heal_len) */
static int eng_snap = 1;                    /* snap=on|off (epd_set_snap) */
static int eng_model = 2, eng_track;    /* model=panel / optical / track (epd_set_model) */
#endif
static int dither_pattern = EPD_DITHER_BLUE;    /* dither_pattern=blue|bayer|dizzy (dither_table, commit_dizzy) */
static int dizzy_still_serial;                  /* dizzy_still=serial|layered */
static int dizzy_gpu = 0;                       /* dizzy_where=gpu|cpu (not "dizzy_gpu=": "gpu=" reexecs) */
static int dizzy_form_layered = 0;              /* dizzy_form=block|layered: the GPU shader (epd_ingest_dizzy_form) */
static int eng_keepalive_ms = 2000; /* keepalive=N: link + rails stay up N ms after input */
static int boost_ms;                /* boost=N: CPU clocks up to N ms after input, see boost_set */
static int boost_run;               /* boost_run=on: the boost lasts while a motion run does, see boost_tick */
#define ENG_LEVELS be_engine.levels
static volatile sig_atomic_t quit_sig;
#ifdef EPDD_ENGINE
static ps_style user_pen;           /* the user's default pen ink (glassine-settings > Pen; epd-penstyle.h) */
#ifdef EPDD_ENGINE
static void ink_rebuild(void);
#endif
#endif
static int ink_mode = 1;            /* 0 off, 1 the ink areas (sway: the ink=on apps' visible windows) */
static int ptr_mode = 1;            /* pointer=on|off (sway: the mouse pointer, see ptr_cb) */
static policy pol;
static uint8_t lut[256];            /* luma's gamma LUT (the compositor, luma R8 frames) */
static uint8_t lut_lum[256];        /* luminance's (epd_grey_lum_lut) */
static int grey_lum = 1;            /* grey=: sway's XRGB frames by luminance */
static uint8_t shadow[PW_MAX * PH_MAX];     /* what the panel shows (grey), panel coords */
/* shadow and every update sent: the main loop and the pen thread
 * both write them. Held only while pixels are copied/drawn and updates
 * submitted. */
static pthread_mutex_t buf_mu = PTHREAD_MUTEX_INITIALIZER;

#ifdef EPDD_ENGINE
static void ingest_lut(void);
#endif
static void set_gamma(double g)
{
    if (!(g > 0.2 && g < 5)) g = 1.0;
    epd_grey_luma_lut(lut, g);
    epd_grey_lum_lut(lut_lum, g);
#ifdef EPDD_ENGINE
    ingest_lut();
#endif
    fprintf(stderr, "glassine-epdd-desktop: gamma %.2f\n", g);
}

/* an app's own run range (eink.conf "paint=", glassine-settings' per-app
 * responsiveness): the burst's profile sets pol.m_min/m_max over the global
 * ones, kept here while it is in force (-1: none); the next burst with another
 * profile, or any setting, puts the global ones back first. The app's range
 * is still=range: its stills paint at its low end, LO == HI = one mode.
 * curve: the app's "curve=" (Gradual speed-up), -1 = the global one;
 * it goes with paint= (glassine-settings writes both), so it applies with a range */
static int glob_mmin = -1, glob_mmax = -1, glob_still, glob_curve;
static void run_range(int lo, int hi, int curve)
{
    if (glob_mmin >= 0) {
        pol.m_min = glob_mmin; pol.m_max = glob_mmax; pol.still_range = glob_still; pol.m_curve = glob_curve;
        glob_mmin = glob_mmax = -1;
    }
    if (lo >= 0) {          /* an app's range covers its stills too (still=range: its low end) */
        glob_mmin = pol.m_min; glob_mmax = pol.m_max; glob_still = pol.still_range; glob_curve = pol.m_curve;
        pol.m_min = lo; pol.m_max = hi; pol.still_range = 1;
        if (curve >= 0) pol.m_curve = curve;
    }
}

static int dz_reuse;                    /* dizzy_reuse (see dz_take) */
static uint8_t *dz_pg, *dz_pd;
#ifdef EPDD_ENGINE
static void ink_halo_set(int on);
static void ink_grey_set(int on);   /* 0 off, 1 on, 2 tone */
#endif
static int dz_set_threads(int n);      /* (dizzy_threads=, after dzj below) */
/* main_nice= / main_slice=: the main loop's weight and slice (see the list above).
 * sched_setattr keeps SCHED_OTHER; threads the main thread creates later inherit both */
static int main_tid, main_nice = -10, main_slice_us = 1000;
struct main_sattr { uint32_t size, policy; uint64_t flags; int32_t nice; uint32_t prio; uint64_t runtime, deadline, period; uint32_t umin, umax; };
static void main_sched_apply(void)
{
    if (!main_tid) return;
    struct main_sattr a = { .size = sizeof a, .policy = 0, .nice = main_nice, .runtime = main_slice_us * 1000ull };
    if (syscall(SYS_sched_setattr, main_tid, &a, 0))
        fprintf(stderr, "glassine-epdd-desktop: main_nice=%d main_slice=%d: %s\n", main_nice, main_slice_us, strerror(errno));
    else fprintf(stderr, "glassine-epdd-desktop: main loop nice %d, slice %s%d us\n", main_nice, main_slice_us ? "" : "default ", main_slice_us);
}
/* settings: the policy's, plus gamma and pen ink (daemon side) */
/* main_prof (default off): the main thread's split
 * per burst (one read of the pending damage: snap, scan, commit, the sends).
 * Types: burst-run (the policy in a motion run) / burst-still. Fields (ms
 * unless named otherwise; the ingest ones = every frame ingested since the
 * last burst, at dispatch or in the burst's snap when lazy):
 * snap the reads (sway: epd_wl_flush, so the lazy ingest is in here)
 * ing_wait poll on the dma-buf's write fence + SYNC START
 * ing_read the convert from the mapping
 * ing_n frames ingested (count) conv the CPU convert of shm frames (wl_rect / wl_grey)
 * scan scan shift measure_shift (the motion estimate)
 * policy pol_step + the profile lookup + pol_burst dizzy dz_prep (dizzy's dots before the lock)
 * commit the commit loop (incl. dizzy's locked part)
 * send run_actions after the commit (the sends: the hand-offs)
 * append ... of which the inbox append (or the stream lock)
 * subs submits (count) total the burst, start to end
 * Summary every prof_every s on stderr ("epd-prof main ..."); main_prof_csv=PATH: one row per burst.
 * With drive_prof on the sends carry end-to-end stamps (epd_stream_set_origin): the burst's
 * first damage, the last fence seen, ingest done, scan done, commit done. */
#include "epd-prof.h"
enum { MT_RUN, MT_STILL, MT_N };
static const char *const mt_name[MT_N] = { "burst-run", "burst-still" };
enum { MF_SNAP, MF_ING_WAIT, MF_ING_READ, MF_ING_N, MF_CONV, MF_SCAN, MF_SHIFT, MF_POLICY, MF_DIZZY,
       MF_COMMIT, MF_SEND, MF_APPEND, MF_SUBS, MF_TOTAL, MF_N };
static const char *const mf_name[MF_N] = { "snap", "ing_wait", "ing_read", "ing_n", "conv", "scan", "shift",
                                           "policy", "dizzy", "commit", "send", "append", "subs", "total" };
static int main_prof;                   /* main_prof=on|off */
static epd_prof *mprof;                 /* (allocated at the first on) */
static float mcur[MF_N];                /* the burst being recorded */
static FILE *mprof_csv;
static char mprof_csv_path[256];
static int prof_every = 5;              /* prof_every=N s: both summaries */
static int drive_prof = -1;             /* drive_prof=on|off (-1: never said) */
static char drive_prof_csv[256];        /* drive_prof_csv=PATH|off: the last one sent */
static int drive_prof_csv_new;          /* ... not sent yet */
static double mo_fence_t, mo_ing_t;     /* (drive_prof) the last ingest's fence seen / done */
#define MP_ON __builtin_expect(main_prof, 0)
#ifdef EPDD_ENGINE
#define INGEST_LUT() ingest_lut()
#else
#define INGEST_LUT() ((void)0)
#endif
/* a clean-up may go calmly (the engine's settle=melt; a controller's four greys) */
#ifdef EPDD_ENGINE
#define SETTLE_MELTS __atomic_load_n(&epd_settle_melt, __ATOMIC_RELAXED)
#else
#define SETTLE_MELTS 1
#endif
#define MADD(f, v) do { if (MP_ON) mcur[f] += (float)(v); } while (0)
static pthread_t main_thread;           /* (set in main: eng_update counts only its submits) */

static void main_prof_print(void)
{
    if (!mprof) return;
    epd_prof_print(mprof, stderr, "main", NULL);
    if (mprof_csv) fflush(mprof_csv);
}

static void main_prof_close(int type, double t0)
{
    epd_prof_add(mprof, type, mcur);
    if (mprof_csv) epd_prof_csv_row(mprof, mprof_csv, t0, type, NULL, mcur);
    memset(mcur, 0, sizeof mcur);
}

static void main_prof_set(int on)
{
    if (on && !main_prof) {
        if (!mprof && !(mprof = calloc(1, sizeof *mprof))) return;
        epd_prof_init(mprof, MT_N, mt_name, MF_N, mf_name);
        memset(mcur, 0, sizeof mcur);
        main_prof = 1;
        fprintf(stderr, "glassine-epdd-desktop: main_prof on (every %d s)\n", prof_every);
    } else if (!on && main_prof) {
        main_prof_print();
        main_prof = 0;
        fprintf(stderr, "glassine-epdd-desktop: main_prof off\n");
    }
}

/* a ctl value: up to the next blank */
static void prof_token(char *d, size_t n, const char *v)
{
    size_t k = 0;
    while (v[k] && v[k] != ' ' && v[k] != '\t' && v[k] != '\n' && k + 1 < n) { d[k] = v[k]; k++; }
    d[k] = 0;
}

/* a file the daemon names itself (shot, dcmap, srccheck): in EPD_PROF_DIR, 0640,
 * never through a symlink; NULL (said on stderr) when it can't be had */
static FILE *prof_out(const char *name)
{
    char p[PATH_MAX];
    FILE *f = epd_prof_fopen(epd_prof_name(p, sizeof p, name));
    if (!f) fprintf(stderr, "glassine-epdd-desktop: %s: %s\n", p, strerror(errno));
    return f;
}

static void main_prof_csv_set(const char *v)
{
    char path[256];
    prof_token(path, sizeof path, v);
    if (!strcmp(path, mprof_csv_path)) return;      /* (an eink.conf reload: not truncated again) */
    int off = !*path || !strcmp(path, "off");
    if (!off && !epd_prof_path_ok(EPD_PROF_DIR, path)) {   /* (the FIFO and eink.conf are not trusted with a path) */
        fprintf(stderr, "glassine-epdd-desktop: main_prof_csv=%s: refused, a file name in %s only\n", path, EPD_PROF_DIR);
        return;
    }
    snprintf(mprof_csv_path, sizeof mprof_csv_path, "%s", path);
    if (mprof_csv) { fclose(mprof_csv); mprof_csv = NULL; }
    if (off) return;
    if (!mprof) main_prof_set(1);
    if (!mprof) return;
    if (!(mprof_csv = epd_prof_fopen(path))) { perror(path); return; }
    epd_prof_csv_head(mprof, mprof_csv, NULL);
}

/* drive_prof's settings into the stream (once it is open) */
static void drive_prof_apply(void)
{
#ifdef EPDD_ENGINE
    if (!eng || (drive_prof < 0 && !drive_prof_csv_new)) return;
#endif
#ifdef EPDD_ENGINE
    epd_stream_prof(eng, drive_prof, prof_every, drive_prof_csv_new ? drive_prof_csv : NULL);
#endif
    drive_prof_csv_new = 0;
}

/* live settings across a reexec (stagger_stripe=0 is a
 * live-only setting keeps, and every reexec dropped it): each
 * key=value of a ctl line is kept (the newest per key, in order), handed to the
 * new image in GLASSINE_EPDD_LIVE and applied after its first eink.conf. Not kept:
 * what reexecs or runs once by itself (gpu= bench= epdlab= src=
 * gpu_hang_test=, any =check), the mixtick= test and the CSV paths. */
#define LIVE_MAX 64
static char live_kv[LIVE_MAX][96];
static int live_n;
static void live_note(const char *line)
{
    static const char *skip[] = { "gpu", "bench", "epdlab", "src", "gpu_hang_test", "drive_prof_csv", "main_prof_csv", "mixtick" };
    const char *t = line;
    while (*t) {
        while (*t == ' ' || *t == '\t' || *t == '\n') t++;
        size_t n = strcspn(t, " \t\n");
        const char *eq = memchr(t, '=', n);
        if (n && n < sizeof live_kv[0] && eq && eq > t && strncmp(eq + 1, "check", 5)) {
            size_t kl = (size_t)(eq - t);
            int ok = 1;
            for (size_t i = 0; i < sizeof skip / sizeof *skip; i++) ok &= strlen(skip[i]) != kl || strncmp(t, skip[i], kl);
            for (size_t i = 0; i < kl; i++) ok &= isalnum((unsigned char)t[i]) || t[i] == '_';
            if (ok) {
                for (int i = 0; i < live_n; i++)
                    if (!strncmp(live_kv[i], t, kl + 1)) {         /* (key and '=') */
                        memmove(live_kv[i], live_kv[i + 1], sizeof live_kv[0] * (size_t)(live_n - i - 1));
                        live_n--;
                        break;
                    }
                if (live_n == LIVE_MAX) { memmove(live_kv[0], live_kv[1], sizeof live_kv[0] * (LIVE_MAX - 1)); live_n--; }
                memcpy(live_kv[live_n], t, n);
                live_kv[live_n++][n] = 0;
            }
        }
        t += n;
    }
}
static void live_export(void)
{
    char b[LIVE_MAX * 97] = "";
    size_t o = 0;
    for (int i = 0; i < live_n; i++) o += (size_t)snprintf(b + o, sizeof b - o, "%s%s", o ? " " : "", live_kv[i]);
    if (live_n) setenv("GLASSINE_EPDD_LIVE", b, 1); else unsetenv("GLASSINE_EPDD_LIVE");
}
/* update_job / update_cpus / update_rt, applied by
 * upd_apply (after commit, where the job's runner is) */
static int commit_skip;
static int update_job = 1;              /* 0 main, 1 pool (default since 10-26: the device A/B) */
static int update_rt;                   /* 0 fifo, 1 nice */
static int update_cpus = 1;             /* 0 gold, 1 silver (default since 10-27: Gold + the fg-boosted app contend), 2 update_list */
static char update_list[64];
static void upd_apply(void);
static void upd_parse(const char *cmd)
{
    const char *v;
    if (strstr(cmd, "update_job=pool")) update_job = 1;
    if (strstr(cmd, "update_job=main")) update_job = 0;
    if (strstr(cmd, "update_rt=fifo")) update_rt = 0;
    if (strstr(cmd, "update_rt=nice")) update_rt = 1;
    if ((v = strstr(cmd, "update_cpus="))) {
        v += 12;
        if (!strncmp(v, "gold", 4)) update_cpus = 0;
        else if (!strncmp(v, "silver", 6)) update_cpus = 1;
        else {
            size_t n = strcspn(v, " \t\n,;");
            while (v[n] == ',' && v[n + 1] >= '0' && v[n + 1] <= '9') n += 1 + strcspn(v + n + 1, " \t\n,;");
            if (n && n < sizeof update_list) { memcpy(update_list, v, n); update_list[n] = 0; update_cpus = 2; }
        }
    }
}

/* knobs whose code paths were deleted: a line that still names one (an old
 * eink.conf "@" line, a control line) is ignored, with one log line each */
static void removed_knobs(const char *cmd)
{
    static const char *const gone[] = { "gpe=", "gtarget=", "ingest=gpu", "ingest=check", "drive_state=tex", "stagger_state=", "target_pool=",
                                        "coexist=", "stagger_entry=", "stagger_linger=", "popup=",
                                        /* (the X11 path) */ "src=", "srccheck", "alpha_cut=", "park=", "bench=fb", "bench=x",
                                        /* (the old kernel's /dev/ebc) */ "flash_full=" };
    for (size_t i = 0; i < sizeof gone / sizeof *gone; i++)
        for (const char *v = cmd; (v = strstr(v, gone[i])); v++)
            if (v == cmd || !(isalnum((unsigned char)v[-1]) || v[-1] == '_'))
                fprintf(stderr, "glassine-epdd-desktop: %.*s: removed (its code path is gone), ignored\n", (int)strcspn(v, " \t\n"), v);
}

#ifndef EPDD_ENGINE
/* the settings this panel has (FR-003, scenario 4): the rules' and the daemon's
 * own. Another key=value is answered with that reason, once a line, and blanked,
 * so it changes nothing. motion=adaptive needs fast drives that can be cut */
static void panel_settings(char *cmd)
{
    static const char *const has[] = { "clean_motion", "busy", "dither", "burst", "clean", "du_max", "flash_min", "debounce_ms",
        "debounce_drag", "debounce_gap", "debounce_cap", "debounce_tap_ms", "debounce_tap_px", "debounce_osk", "osk_up",
        "idle_ms", "run_ms", "run_wait", "run_wait_max", "ptr_rest_ms", "wheel_hold_ms", "stall_ms", "run_fold", "motion",
        "pace", "run_end", "run_tail", "quiet_ms", "quiet_after", "popupdu", "page_turn", "page_quiet", "gamma", "deadband", "grey",
        "hints", "lazy", "ahead", "ahead_ms", "boost", "boost_run", "pointer", "commit_skip", "update_acct", "update_job",
        "update_cpus", "update_rt", "dither_pattern", "dizzy_reuse", "dizzy_threads", "dizzy_still", "prof_every",
        "main_prof", "main_prof_csv", "main_nice", "main_slice", "refresh", "refresh_gap", "ghost_limit", "settle", "balance", "a2" };
    for (char *t = cmd; *t;) {
        while (*t == ' ' || *t == '\t' || *t == '\n') t++;
        size_t n = strcspn(t, " \t\n");
        const char *eq = memchr(t, '=', n);
        if (eq) {
            size_t k = (size_t)(eq - t);
            int ok = 0;
            for (size_t i = 0; i < sizeof has / sizeof *has && !ok; i++) ok = strlen(has[i]) == k && !strncmp(t, has[i], k);
            if (ok && k == 6 && !strncmp(t, "motion", 6) && !strncmp(eq + 1, "adaptive", 8)) ok = 0;
            if (!ok) {
                fprintf(stderr, "glassine-epdd-desktop: %.*s: not a setting of this panel (%s), ignored\n", (int)n, t,
                        pbe ? pbe->caps.name : adapter.backend);
                memset(t, ' ', n);
            }
        }
        t += n;
    }
}
#endif

static int64_t now_ms(void);
static void apply_cmd(const char *cmd)
{
    const char *v;
#ifndef EPDD_ENGINE
    static char own[4096];
    snprintf(own, sizeof own, "%s", cmd);
    panel_settings(own);
    cmd = own;
    if (strstr(cmd, "settle=melt")) be_ctrl.settle = CTRL_SETTLE_GREY4;
    if (strstr(cmd, "settle=gc16")) be_ctrl.settle = CTRL_SETTLE_CLEAN;
    if (strstr(cmd, "a2=any")) be_ctrl.a2_any = 1;
    if (strstr(cmd, "a2=bw")) be_ctrl.a2_any = 0;
    if ((v = strstr(cmd, "balance="))) be_ctrl.balance = atoi(v + 8) > 0 ? atoi(v + 8) : -1;
#endif
    removed_knobs(cmd);
    /* the engine's, the drive's, the GPU's and the ingest's knobs: the list
     * (epd-knobs.h) and its parser (epd-knobs-ctl.h); the rest are the daemon's */
#ifdef EPDD_ENGINE
    epd_knobs_ctl(cmd, NULL, eng);
#endif
    if ((v = strstr(cmd, "main_nice=")) || strstr(cmd, "main_slice=")) {
        if (v) { int n = atoi(v + 10); if (n >= -20 && n <= 19) main_nice = n; }
        if ((v = strstr(cmd, "main_slice="))) { int u = atoi(v + 11); if (u == 0 || (u >= 100 && u <= 100000)) main_slice_us = u; }
        main_sched_apply();
    }
    run_range(-1, -1, -1);          /* mmin=/mmax= set the global range */
    pol_config(&pol, cmd);
    if ((v = strstr(cmd, "gamma="))) set_gamma(atof(v + 6));
    if ((v = strstr(cmd, "deadband="))) { band_t = atoi(v + 9); band_t = band_t < 0 ? 0 : band_t > GLASSINE_EPD_BAND_MAX ? GLASSINE_EPD_BAND_MAX : band_t; }
    band_push();                    /* (T, or idle_ms: the quiet gap follows it) */
    if (strstr(cmd, "grey=luminance")) { grey_lum = 1; INGEST_LUT(); }
    if (strstr(cmd, "grey=luma")) { grey_lum = 0; INGEST_LUT(); }
#ifdef EPDD_ENGINE
    if (ps_apply(&user_pen, cmd)) ink_rebuild();    /* pen=, pen_width=...: the default ink (epd-penstyle.h) */
    if (strstr(cmd, "ink=off")) ink_mode = 0;
    if (strstr(cmd, "ink=apps")) ink_mode = 1;
    if (strstr(cmd, "ink_halo=on")) ink_halo_set(1);
    if (strstr(cmd, "ink_halo=off")) ink_halo_set(0);
    if (strstr(cmd, "ink_grey=on")) ink_grey_set(1);
    if (strstr(cmd, "ink_grey=off")) ink_grey_set(0);
    if (strstr(cmd, "ink_grey=tone")) ink_grey_set(2);
    if (strstr(cmd, "ingest_view=on")) ingest_view = 1;
    if (strstr(cmd, "ingest_view=off")) { ingest_view = 0; wl_view_off(); }
    if (strstr(cmd, "ingwait=on")) ingest_wait = 1;
    if (strstr(cmd, "ingwait=off")) ingest_wait = 0;
#endif
    epd_said_cmd(&said, cmd);
    if (strstr(cmd, "lazy=on")) wl_lazy_set(1);
    if (strstr(cmd, "lazy=off")) wl_lazy_set(0);
    if (strstr(cmd, "ahead=run")) wl_ahead = 1;
    if (strstr(cmd, "ahead=predict")) wl_ahead = 2;
    if (strstr(cmd, "ahead=off")) wl_ahead = 0;
    if ((v = strstr(cmd, "ahead_ms="))) { wl_ahead_ms = atoi(v + 9); if (wl_ahead_ms < 0) wl_ahead_ms = 0; }
#ifdef EPDD_ENGINE
    if (strstr(cmd, "a2=on")) be_engine.a2 = 1;
    if (strstr(cmd, "a2=off")) be_engine.a2 = 0;
#endif
    if ((v = strstr(cmd, "keepalive="))) eng_keepalive_ms = atoi(v + 10);
    if ((v = strstr(cmd, "boost="))) boost_ms = atoi(v + 6);
    if (strstr(cmd, "boost_run=on")) boost_run = 1;
    if (strstr(cmd, "boost_run=off")) boost_run = 0;
    if (strstr(cmd, "pointer=on")) ptr_mode = 1;
    if (strstr(cmd, "pointer=off")) ptr_mode = 0;
#ifdef EPDD_ENGINE
    if ((v = strstr(cmd, "matched_from="))) eng_matched_from = atoi(v + 13);
    if ((v = strstr(cmd, "matched_cap="))) eng_matched_cap = atoi(v + 12);
    if (eng) epd_stream_set_matched_rule(eng, eng_matched_from, eng_matched_cap);
    /* payback=on|off (glassine-settings "Anti-ghosting"): the defaults below / the
     * paint alone, the knobs after it on the same line still apply */
    if (strstr(cmd, "payback=off")) { eng_matched = 0; eng_nonblock = 0; eng_heal = 0; eng_model = eng_track = 0; eng_snap = 0; }
    if (strstr(cmd, "payback=on")) { eng_matched = 1; eng_nonblock = 2; eng_heal = 2; eng_heal_from = 2; eng_model = 2; eng_track = 0; eng_snap = 1; }
    if ((strstr(cmd, "payback=off") || strstr(cmd, "payback=on")) && eng) {
        epd_stream_set_matched(eng, eng_matched);
        epd_stream_set_nonblock(eng, eng_nonblock);
        epd_stream_set_heal(eng, eng_heal, eng_heal_from);
        epd_stream_set_model(eng, eng_model, eng_track);
        epd_stream_set_snap(eng, eng_snap);
    }
    if (strstr(cmd, "snap=on")) { eng_snap = 1; if (eng) epd_stream_set_snap(eng, 1); }
    if (strstr(cmd, "snap=off")) { eng_snap = 0; if (eng) epd_stream_set_snap(eng, 0); }
    if (strstr(cmd, "payback=nonblock")) { eng_nonblock = 1; if (eng) epd_stream_set_nonblock(eng, 1); }
    if (strstr(cmd, "payback=preempt")) { eng_nonblock = 2; if (eng) epd_stream_set_nonblock(eng, 2); }
    if (strstr(cmd, "payback=wait")) { eng_nonblock = 0; if (eng) epd_stream_set_nonblock(eng, 0); }
    if (strstr(cmd, "matched=on")) { eng_matched = 1; if (eng) epd_stream_set_matched(eng, 1); }
    if (strstr(cmd, "matched=off")) { eng_matched = 0; if (eng) epd_stream_set_matched(eng, 0); }
    if ((v = strstr(cmd, "heal="))) eng_heal = atoi(v + 5);
    if ((v = strstr(cmd, "heal_from="))) eng_heal_from = atoi(v + 10);
    if ((v = strstr(cmd, "heal_len="))) eng_heal_len = atoi(v + 9);
    if (strstr(cmd, "heal")) { if (eng) { epd_stream_set_heal(eng, eng_heal, eng_heal_from); epd_stream_set_heal_len(eng, eng_heal_len); } }
    if (strstr(cmd, "model=dc")) eng_model = eng_track = 0;
    if (strstr(cmd, "model=panel")) eng_model = 2;
    if (strstr(cmd, "model=optical")) eng_model = 1;
    if (strstr(cmd, "model=track")) { eng_model = 0; eng_track = 1; }
    if (strstr(cmd, "model=") && eng) epd_stream_set_model(eng, eng_model, eng_track);
#endif
    /* the update job */
    if ((v = strstr(cmd, "commit_skip="))) __atomic_store_n(&commit_skip, v[12] != '0', __ATOMIC_RELAXED);
    if ((v = strstr(cmd, "update_acct="))) __atomic_store_n(&upd_acct, v[12] == '1', __ATOMIC_RELAXED);     /* (step 3) */
    if (strstr(cmd, "update_job=") || strstr(cmd, "update_cpus=") || strstr(cmd, "update_rt=") || strstr(cmd, "worker_rt=")) {
        upd_parse(cmd);
        upd_apply();
    }
    if ((v = strstr(cmd, "dither_pattern="))) {
        dither_pattern = epd_dither_parse(v + 15);
        fprintf(stderr, "glassine-epdd-desktop: dither_pattern=%s (from the next commit)\n", epd_dither_name(dither_pattern));
    }
    if ((v = strstr(cmd, "dizzy_reuse="))) {
        dz_reuse = !strncmp(v + 12, "on", 2);
        fprintf(stderr, "glassine-epdd-desktop: dizzy_reuse=%s\n", dz_reuse ? "on" : "off");
    }
#ifdef EPDD_ENGINE
    if ((v = strstr(cmd, "dizzy_where="))) {
        dizzy_gpu = !strncmp(v + 12, "gpu", 3);
        fprintf(stderr, "glassine-epdd-desktop: dizzy_where=%s\n", dizzy_gpu ? "gpu" : "cpu");
    }
    if ((v = strstr(cmd, "dizzy_form="))) {
        dizzy_form_layered = !strncmp(v + 11, "layered", 7);
        fprintf(stderr, "glassine-epdd-desktop: dizzy_form=%s\n", dizzy_form_layered ? "layered" : "block");
    }
#endif
    if ((v = strstr(cmd, "dizzy_threads="))) {
        fprintf(stderr, "glassine-epdd-desktop: dizzy_threads=%d\n", dz_set_threads(atoi(v + 14)));
    }
    if ((v = strstr(cmd, "dizzy_still="))) {
        dizzy_still_serial = !strncmp(v + 12, "serial", 6);
        fprintf(stderr, "glassine-epdd-desktop: dizzy_still=%s\n", dizzy_still_serial ? "serial" : "layered");
    }
#ifdef EPDD_ENGINE
    if ((v = strstr(cmd, "mixtick="))) {
        epd_rect r;
        int ms = 1000, n = sscanf(v + 8, "%d,%d,%d,%d,%d", &r.x, &r.y, &r.w, &r.h, &ms);
        if (n >= 4 && r.w > 0 && r.h > 0) { mixtick_r = r; mixtick_at = now_ms(); mixtick_ms = n == 5 && ms >= 100 ? ms : 1000; }
        else mixtick_r.w = 0;
        if (mixtick_r.w) fprintf(stderr, "glassine-epdd-desktop: mixtick: a full GC16 over %d,%d %dx%d every %d ms\n", r.x, r.y, r.w, r.h, mixtick_ms);
        else fprintf(stderr, "glassine-epdd-desktop: mixtick off\n");
    }
    if (strstr(cmd, "stagger"))
        fprintf(stderr, "glassine-epdd-desktop: stagger=%s ctl %d%s pay %s%d cap %d k %d rest %d ms direct %s stripe %d%s%.0d%s%.0d (needs gpu=on; from the next motion run)\n",
                epd_stream_stagger ? epd_stream_stag_check ? "check" : "on" : "off", epd_stream_stag_ctl,
                epd_stream_stag_a21 ? epd_stream_stag_ctl == 3 ? " A2/1" : " (a21 needs ctl 3)" : "",
                epd_stream_stag_payrule ? "panel, frames " : "", epd_stream_stag_pay, epd_stream_stag_cap, epd_stream_stag_k, epd_stream_stag_rest,
                epd_stream_stag_direct < 0 ? "default" : epd_stream_stag_direct ? "on" : "off", epd_stream_stag_stripe,
                epd_stream_stag_cellord ? " wbayer " : epd_stream_stag_cellw ? " cells " : epd_stream_stag_blocks ? " blocks" : "", epd_stream_stag_cellw,
                epd_stream_stag_cellw ? "x" : "", epd_stream_stag_cellh);
    /* the hand-off inbox (a device A/B: lock = the old path) */
    if (strstr(cmd, "handoff=")) fprintf(stderr, "glassine-epdd-desktop: handoff=%s\n", epd_stream_inbox ? "inbox" : "lock");
#endif
    /* the timing records (default off): drive_prof / main_prof */
    if ((v = strstr(cmd, "prof_every="))) { int n = atoi(v + 11); if (n >= 1 && n <= 3600) prof_every = n; }
    if (strstr(cmd, "main_prof=on")) main_prof_set(1);
    if (strstr(cmd, "main_prof=off")) main_prof_set(0);
    if ((v = strstr(cmd, "main_prof_csv="))) main_prof_csv_set(v + 14);
#ifdef EPDD_ENGINE
    if (strstr(cmd, "drive_prof=on")) drive_prof = 1;
    if (strstr(cmd, "drive_prof=off")) drive_prof = 0;
    if ((v = strstr(cmd, "drive_prof_csv="))) {
        char path[256];
        prof_token(path, sizeof path, v + 15);
        if (*path && strcmp(path, "off") && !epd_prof_path_ok(EPD_PROF_DIR, path))
            fprintf(stderr, "glassine-epdd-desktop: drive_prof_csv=%s: refused, a file name in %s only\n", path, EPD_PROF_DIR);
        else if (strcmp(path, drive_prof_csv)) {
            snprintf(drive_prof_csv, sizeof drive_prof_csv, "%s", path);
            drive_prof_csv_new = 1;
            if (drive_prof < 0 && *path && strcmp(path, "off")) drive_prof = 1;     /* (a CSV implies on) */
        }
    }
    if (strstr(cmd, "drive_prof") || strstr(cmd, "prof_every=")) drive_prof_apply();
    /* (engine only): threads per frame, their uclamp.min, CPU wakeup latency hold */
    if (strstr(cmd, "nwork=") || strstr(cmd, "rt_umin=") || strstr(cmd, "qos="))
        fprintf(stderr, "glassine-epdd-desktop: nwork=%d rt_umin=%d qos=%d (-1 global, -2 off, N us on the stream CPUs; "
                "qos: from the next link-up)\n", epd_stream_nwork, epd_stream_rt_umin, epd_stream_qos);
#endif
    if (strchr(cmd, '='))
        fprintf(stderr, "glassine-epdd-desktop: burst=%s du_max=%.3f flash_min=%.3f clean=%s ink=%s cut=%s%d dither=%s idle_ms=%d run_wait=%.2g/%d pace=%s motion=%s run_ms=%d run_fold=%d run_end=%s quiet_ms=%d quiet_after=%d\n",
                pol.burst_auto ? "auto" : "du", pol.du_max, pol.flash_min, pol.clean_full ? "full" : "partial",
                ink_mode == 0 ? "off" : "apps",
                pol.cut_auto ? "auto/" : "", pol.cut_auto ? pol.cut_cur : pol.cut_fixed, pol.dither_runs ? "on" : "off",
                pol.idle_ms, pol.run_wait, pol.run_wait_max, pol.pace ? "engine" : "fixed", pol.adaptive ? "adaptive" : "binary", pol.run_ms, pol.run_fold, pol.run_end == RUN_END_FLASH ? "flash" : "partial",
                pol.quiet_ms, pol.quiet_after);
}

static int64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* portrait rect -> panel rect. Portrait pixel (px,py) lands at panel
 * (x = PW-1-py, y = px) — the mapping glassine-epd-show uses for "ccw". */
#define TILE 32
#define TW ((PH_MAX + TILE - 1) / TILE)
#define TH ((PW_MAX + TILE - 1) / TILE)
static box tilebox[TW * TH];

/* where an update's time goes before the engine (the "stats" command): the
 * read, scan + commit into the shadow, the hand-off */
static struct { unsigned long n, sub; double snap, snap_max, commit, submit; } tm;

static double tsec(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}


/* pace=engine: ms until a run's next read should start — the engine frees the
 * pending damage's area (epd_stream_free_ms), the read + hand-off take lead_ms
 * (measured on the run's bursts), plus a frame of margin. -1: no engine, or
 * not in a run (the policy then keeps its fixed gaps) */
static double lead_ms = 40;
static int eng_wait_box(box b);
/* in a run: ms until the engine could start a burst of pd, or of the last read
 * when nothing is pending — the quiet while ahead_due holds sway's frame is ours,
 * and the policy must see it (an OpenMW A/B: with -1 there the
 * still-anim hold never fired, each run ended ~0.3-1.2 s after its first DU) */
static int eng_wait(const boxlist *pd)
{
    if (!pbe || !pol.pace || pol.state != S_RUN) return -1;
    if (!pd->n) return eng_wait_box(last_rd);
    box b = pd->b[0];
    for (int i = 1; i < pd->n; i++) b = box_union(b, pd->b[i]);
    return eng_wait_box(b);
}
static int eng_wait_box(box b)
{
    if (!pbe || box_empty(b)) return -1;
    /* screen (portrait) -> panel rect, as send does */
    epd_area r = { PW - b.y1, b.x0, b.y1 - b.y0, b.x1 - b.x0 };
    int w = pbe->ops->free_ms(pbe, r) - (int)(lead_ms + 12);
    return w > 0 ? w : 0;
}

/* stats: a pixel with more net drive frames than this (either polarity) counts
 * as DC-loaded — a full A2 one way is 9, so 60 = several unbalanced pushes */
#define DC_WARN 60
static int send_a2len;          /* send: the A2 cut of the update being sent (0 = none) */
static int send_gcf;            /* send: a GC16's SEND_* bits (epd-policy.h) */
static int send_sleep;          /* send: the sleep screen's full refresh (epd_submit full 3: dc_pay_sleep) */
static __thread int send_ink;   /* send: a pen piece (the engine's ink first: epd_stream_submit_ink); 2: in greys */
static epd_wl *wl;                 /* (defined with the wl source below) */
/* ahead=predict: ms until sway should be answered (<= 0: now) — the next read
 * minus how long sway likely takes to deliver after DONE */
static int ahead_due(const boxlist *pd)
{
    if (wl_ahead != 2) return 0;
    int r = pd->n ? eng_wait(pd) : eng_wait_box(last_rd);   /* (also outside runs) */
    if (r < 0) return 0;                    /* no engine view: as run */
    return r - (int)epd_wl_chain_pct(wl, 75, 80);
}

/* the dma-buf ingest (below); its GL context is the main thread's */
#ifdef EPDD_ENGINE
static epd_ingest *ing;
#endif
static pthread_t main_th;
#ifdef EPDD_ENGINE
static int ing_main(void) { return pthread_equal(pthread_self(), main_th); }
#endif

static void be_update(const struct panel_update *u)
{
    double t0 = tsec();
    if (now_ms() - eng_temp_ms > 60000) {           /* waveforms change per ~3 C */
        eng_temp_ms = now_ms();
        pbe->ops->set_temp(pbe, temp_override > -100 ? temp_override : epd_adapter_celsius(&adapter, NULL));
    }
    epd_be_update n = {
        .a = { u->x, u->y, u->width, u->height },
        .wave = u->waveform_mode == WF_DU4 ? EPD_WAVE_GREY4 : u->waveform_mode != WF_DU ? EPD_WAVE_CLEAN : EPD_WAVE_FAST,
        .cut = send_a2len,
        .full = u->update_mode == 2 ? EPD_FULL_CHANGED : u->update_mode == 1 ? EPD_FULL_ALL : EPD_FULL_NONE,
        .flags = (send_gcf & SEND_MELT ? EPD_UPD_SETTLE : 0) | (send_gcf & SEND_CALM ? EPD_UPD_CALM : 0) |
                 (send_gcf & SEND_WFLASH ? EPD_UPD_WFLASH : 0) | (send_ink ? EPD_UPD_INK : 0) | (send_ink == 2 ? EPD_UPD_GREYINK : 0) | (send_sleep ? EPD_UPD_SLEEP : 0),
    };
    pbe->ops->update(pbe, &n);
    tm.submit += tsec() - t0;
    tm.sub++;
#ifdef EPDD_ENGINE
    if (eng && MP_ON && pthread_equal(pthread_self(), main_thread)) {     /* (the pen thread's submits: not the burst's) */
        double lk, tg;
        epd_stream_last_submit(eng, &lk, &tg);
        mcur[MF_APPEND] += (float)lk; mcur[MF_SUBS] += 1;
    }
#endif
}

static void panel_submit(const struct panel_update *u, const char *what)
{
    if (!pbe) return;                 /* (closed for a reexec that then failed) */
    be_update(u);
    /* a2 = the cut (0: uncut); busy = how long the area is taken from now
     * on (the engine's epd_stream_free_ms, payback runs excluded) */
    /* hand-off = lock (the wait for the inbox or the stream thread) +
     * engine (epd_submit, on the drive thread): */
    if (verbose) {
        double lk = 0, tg = 0;
#ifdef EPDD_ENGINE
        if (eng) epd_stream_last_submit(eng, &lk, &tg);
#endif
        fprintf(stderr, "update %s %s panel x=%d y=%d w=%d h=%d t=%lld a2 %d busy %d ms, hand-off lock %.1f engine %.1f ms\n", u->waveform_mode == WF_DU ? "DU  " : "GC16",
                what, u->x, u->y, u->width, u->height, (long long)(now_ms() % 1000000), send_a2len,
                pbe->ops->free_ms(pbe, (epd_area){ u->x, u->y, u->width, u->height }), lk, tg);
    }
}

/* M_AREA: a flash of just this area (update_mode 2: the engine flashes only
 * what needs it there, so it costs nothing extra and nothing outside it) */
static void send_u(box b, int wf, int mode);
/* n: an A2 cut (WF_DU on the engine, motion=adaptive) */
static void send(box b, int wf, int mode, int n)
{
    send_a2len = wf != WF_GC16 ? n : 0;
    send_gcf = wf == WF_GC16 ? n : 0;
    send_u(b, wf, mode);
    send_a2len = send_gcf = 0;
}
/* the pen thread's ink: a DU marked as a pen piece */
#ifdef EPDD_ENGINE
static void ink_send(box b, int greys)
{
    send_ink = greys ? 2 : 1;
    send(b, WF_DU, M_PART, 0);
    send_ink = 0;
}
#endif
static void send_u(box b, int wf, int mode)
{
    struct panel_update u = {0};
    if (mode == M_SCREEN) {
        u.x = 0; u.y = 0; u.width = PW; u.height = PH;
    } else {
        u.x = PW - b.y1; u.y = b.x0; u.width = b.y1 - b.y0; u.height = b.x1 - b.x0;
    }
    u.waveform_mode = wf;
    u.update_mode = mode == M_SCREEN || mode == M_ALL ? 1 : mode == M_AREA ? 2 : 0;
    panel_submit(&u, mode == M_SCREEN ? "FULL " : mode == M_AREA ? "flash" : mode == M_ALL ? "all  " : "part ");
}

/* Input boost: a touch, pen or key raises every cpufreq policy's minimum to its
 * top frequency until boost_ms after the last input. schedutil starts from the
 * idle clock (300 MHz) and ramps over tens of ms (rate_limit 20 ms per step),
 * while the first frames after input matter most: the app's repaint, the
 * compositor's read, the engine. Nothing else sets scaling_min_freq on the Note Air 1
 * so "off" writes cpuinfo_min_freq back; also done at start and exit,
 * so a crash while boosted is undone by the supervisor's restart. */
static void vlog(const char *fmt, ...);
static int boosted;
static int64_t boost_until;
static unsigned long boosts;

static void boost_set(int on)
{
    if (!pbe) return;
    for (int i = 0; i < 8; i++) {
        char p[96], v[32] = "";
        snprintf(p, sizeof p, "/sys/devices/system/cpu/cpufreq/policy%d/cpuinfo_%s_freq", i, on ? "max" : "min");
        FILE *f = fopen(p, "r");
        if (!f) continue;
        int ok = fgets(v, sizeof v, f) != NULL;
        fclose(f);
        snprintf(p, sizeof p, "/sys/devices/system/cpu/cpufreq/policy%d/scaling_min_freq", i);
        if (ok && (f = fopen(p, "w"))) { fputs(v, f); fclose(f); }
    }
    boosted = on;
    if (on) boosts++;
}

static void boost(void)
{
    static int64_t last;
    if (now_ms() - last > 1000) vlog("input after idle (boost %s)\n", boost_ms > 0 ? "on" : "off");  /* latency reading */
    last = now_ms();
    if (boost_ms <= 0) return;
    boost_until = now_ms() + boost_ms;
    if (!boosted) {
        double t0 = tsec();
        boost_set(1);
        vlog("boost on: %.2f ms\n", (tsec() - t0) * 1e3);
    }
}

/* the ms until the boost ends (-1: none); ends it when due. boost_run=on holds it
 * while the policy is in a motion run (a fling coasts on after the finger lifts,
 * and schedutil drops to 300 MHz within it), up to 3 s after the last input. The
 * run's own steps wake the loop, so the hold returns the time to that cap, never
 * a short poll: a 20 ms one changed the run's pacing (gaps 90 -> 74 ms) and
 * brought 5x the GC16s) */
static int boost_tick(void)
{
    if (!boosted) return -1;
    int64_t dt = boost_until - now_ms();
    if (dt > 0 && boost_ms > 0) return (int)dt;
    if (boost_run && boost_ms > 0 && pol.state == S_RUN && dt > -3000) return (int)(3000 + dt);
    boost_set(0);
    return -1;
}

/* any pen/touch input: the policy's clock, the CPU boost, and (engine) keep
 * the link and rails up so the update it causes starts without the ~75 ms
 * wake-up */
static void on_input(void)
{
    pol_input(&pol, now_ms());
    boost();
    if (pbe && eng_keepalive_ms > 0) pbe->ops->keepalive(pbe, eng_keepalive_ms);
}

/* the engine's DU frame cut (the policy only asks with no DU in flight) */
static void set_cut(int n)
{
    if (!pbe) { pol.cut_cur = -1; return; }   /* not set: ask again next time */
    pbe->ops->set_cut(pbe, n);
    if (verbose) fprintf(stderr, "cut %d\n", n);
}


/* The controller keeps its own idea of every pixel's level (the "old" half of
 * the waveform index) and a partial update never drives a pixel whose old and
 * new level match. DU only drives pixels towards black/white: a grey target
 * is not driven, yet the controller records it as reached — and the later GC16
 * partial cleanup then skips it (grey text changes that never showed up, window
 * remains after a switch, menus painted half-way; ).
 * So `shadow` == the controller's belief, always, and a pixel enters it
 * only right before an update that can actually take it there:
 * C_ALL: everything (GC16 follows); C_BW: only black/white targets (DU follows),
 * greys keep their old value and stay "changed" until the idle GC16 cleanup. */
/* C_DITHER: greys become black/white by an ordered threshold in panel
 * coordinates (dith, below) — what DU actually shows, and what the controller
 * then believes, so the later GC16 drives them to the real grey. C_THRESH: the
 * same with one threshold (mid grey): clean black/white areas instead of dots */
static int bw_level(uint8_t g) { return (g >> 4) == 0 || (g >> 4) == 15; }

/* ---- where the pixels come from ---------------------------------------------
 * A frame = one portrait rect's pixels as panel-order grey levels (gamma
 * applied): row by = portrait px, column bx = PW-1-py, so every pass over it
 * (compare, commit into shadow) runs sequentially in panel memory. */
/* g: row r (portrait column b.x0 + r) at g + r * s; s = w for a frame of its
 * own, PW for one that is a view of wlsrc (sway: snap_wl, no copy) */
typedef struct { box b; int bx0, w, h; uint8_t *g; int s; } frame;
/* Frame buffers, reused: a read's 2.6 MB malloc'd and freed each time went
 * back to the kernel (musl unmaps large blocks), so every read page-faulted
 * ~640 fresh zeroed pages, billed to whoever wrote the frame first (the
 * compositor's rotation measured 8.5 ns/px in here, 2 in a benchmark). A few
 * slots, grown on demand; main thread only (snap's callers). */
#define NFBUF 8
static struct { uint8_t *p; size_t cap; int used; } fbuf[NFBUF];

static uint8_t *fbuf_get(size_t n)
{
    int k = -1;
    for (int i = 0; i < NFBUF; i++)
        if (!fbuf[i].used && (k < 0 || fbuf[i].cap > fbuf[k].cap)) k = i;
    if (k < 0) return malloc(n);                /* all in use: a plain one */
    if (fbuf[k].cap < n) {
        uint8_t *p = realloc(fbuf[k].p, n);
        if (!p) return NULL;
        fbuf[k].p = p;
        fbuf[k].cap = n;
    }
    fbuf[k].used = 1;
    return fbuf[k].p;
}

/* sway's frame, panel layout: wlsrc (ours, rows PW apart), or (ingest_view,
 * ) the backend's R8 buffer read in place (wl_vh: its ingest
 * handle, rows wl_st apart, mapped read-only). The readers take wl_base /
 * wl_st (snap_wl); anything that writes the frame calls wl_own first */
static uint8_t *wlsrc;
static const uint8_t *wl_base;
static int wl_st = PW_MAX, wl_vh = -1;    /* (main: wl_st = PW) */
static struct { unsigned long n, own; double sync, own_s; } tmv;   /* (stats: frames read in place, copies back) */

static void fbuf_put(uint8_t *p)
{
    if (!p || (wlsrc && p >= wlsrc && p < wlsrc + (size_t)PW * PH)) return;     /* (a view of wlsrc: snap_wl) */
#ifdef EPDD_ENGINE
    if (ing && epd_ingest_owns(ing, p)) return;                                 /* (a view of the buffer read in place) */
#endif
    for (int i = 0; i < NFBUF; i++)
        if (fbuf[i].p == p) { fbuf[i].used = 0; return; }
    free(p);
}

/* portrait rect b -> frame (NULL g on failure; give g back with fbuf_put) */
/* The frame source: the frames come
 * from sway's glassine-epd output backend (epd-wl.c). Each frame's
 * damaged pixels are turned into grey at once, into wlsrc (panel layout, like
 * shadow), and the frame is answered (DONE) once its damage has been read:
 * sway draws the next one only then, so apps draw at the panel's pace. Reads
 * (snap) copy from wlsrc. */
static epd_wl *wl;
static boxlist wl_dmg;              /* what the last frames changed (portrait), for the main loop */
/* the convert (XRGB -> grey, rotated into wlsrc); "stats" prints and resets */
static struct { unsigned long n; unsigned long long px; double s, max; } tmw;

static void grey_rect(uint8_t *dst, const uint32_t *px, int stride, int x, int y, int w, int h)
{
    epd_grey_rect_mode(grey_lum ? lut_lum : lut, grey_lum, dst, PW, px, stride, x, y, w, h);
}

/* sway's grey output carries q by the formula its HELLO announced */
static const uint8_t *r8_lut_real(void) { return epd_wl_caps(wl) & GLASSINE_EPD_CAP_LUM ? lut_lum : lut; }
/* ... unless that frame's buffer went through it already (sway's final pass,
 * GLASSINE_EPD_CAP_GAMMA): then the identity, which the ingest copies */
static const uint8_t *r8_lut(void)
{
    static uint8_t id[256];
    if (!id[255]) for (int i = 0; i < 256; i++) id[i] = (uint8_t)i;
    return epd_wl_prelut(wl) ? id : r8_lut_real();
}

/* the mouse pointer (sway): sway's glassine-epd backend forwards its
 * cursor (epd-wl: the sprite and its box, portrait). Its sprite is made
 * black/white once (alpha < 128: not part of it; else luminance < 128 black,
 * white), through the frames' LUT, in a frame's layout, and STAMPED into every
 * read that crosses it (snap: a copy of the wlsrc view, so commit uploads
 * it to the GPU mirror instead of committing the ingest's grey): an app's
 * repaint under the pointer, the cleanup's grabs all contain it. Where it
 * moves, ptr_step paints it itself (pol_pointer: the fast end of the motion
 * range), the GC16 partial when it rests. Never while the pen inks, nor
 * PTR_PEN_MS after pen input (sway hides it for the pen: 0009); pointer=off:
 * never. Main thread only */
#define PTR_PEN_MS 300
#define PTR_IMG_MS 1000                 /* a sprite-only change (an animated cursor): one repaint per this */
#define PTR_MIN_MS 24                   /* paints at least this far apart (RUN_FLOOR_MS: two drive frames) */
static struct {
    int img;                            /* a sprite (shown when ptr_vis) */
    box b;                              /* its box, portrait, not clipped */
    int fw;                             /* b.y1 - b.y0: a row's length (frame layout) */
    uint8_t g[GLASSINE_EPD_CUR_MAX * GLASSINE_EPD_CUR_MAX], m[GLASSINE_EPD_CUR_MAX * GLASSINE_EPD_CUR_MAX];   /* grey, mask */
    unsigned gen;                       /* sprite changes */
} ptr;
static int ptr_vis;                     /* shown now (ptr_mode, a sprite, no pen): set once per loop */
static struct { int on; box b; unsigned gen; int64_t t, t_img; } ptr_drawn;   /* what the last pointer paint showed */
static unsigned long ptr_paints;

static void ptr_cb(void *ctx, const epd_wl_cursor *c)
{
    (void)ctx;
    if (c->moved && c->on) on_input();  /* a mouse is input: the quiet pacing, the boost, the link */
    if (!c->on) { ptr.img = 0; return; }
    ptr.b = (box){ c->r.x, c->r.y, c->r.x + c->r.w, c->r.y + c->r.h };
    ptr.fw = c->r.h;
    if (c->img || !ptr.img) {
        const uint8_t *t = c->panel ? r8_lut_real() : grey_lum ? lut_lum : lut;
        for (int py = 0; py < c->r.h; py++)
            for (int px = 0; px < c->r.w; px++) {
                uint32_t p = c->px[(size_t)py * c->r.w + px];
                unsigned a = p >> 24, l = (((p >> 16) & 0xff) * 77 + ((p >> 8) & 0xff) * 150 + (p & 0xff) * 29) >> 8;
                size_t i = (size_t)px * ptr.fw + (ptr.fw - 1 - py);     /* row = portrait x, i = b.y1 - 1 - y */
                ptr.m[i] = a >= 128;
                ptr.g[i] = l * 255 < 128 * a ? t[0] : t[255];       /* (premultiplied) */
            }
        ptr.gen++;
    }
    ptr.img = 1;
}

/* the pointer into a read of sway's frames: f's pixels become a copy (fbuf) */
static void ptr_stamp(frame *f)
{
    if (!ptr_vis) return;
    box o = box_clip(f->b, ptr.b);
    if (box_empty(o)) return;
    uint8_t *g = fbuf_get((size_t)f->w * f->h);
    if (!g) return;
    for (int r = 0; r < f->h; r++) memcpy(g + (size_t)r * f->w, f->g + (size_t)r * f->s, (size_t)f->w);
    f->g = g;
    f->s = f->w;
    for (int px = o.x0; px < o.x1; px++) {
        uint8_t *d = f->g + (size_t)(px - f->b.x0) * f->w;
        const uint8_t *sg = ptr.g + (size_t)(px - ptr.b.x0) * ptr.fw, *sm = ptr.m + (size_t)(px - ptr.b.x0) * ptr.fw;
        for (int py = o.y0; py < o.y1; py++)
            if (sm[ptr.b.y1 - 1 - py]) d[f->b.y1 - 1 - py] = sg[ptr.b.y1 - 1 - py];
    }
}

/* the frame back into wlsrc (the whole picture, from the buffer read in place)
 * and that buffer let go: before anything writes wlsrc. Its DONE is epd-wl's
 * (the convert this runs in, or epd_wl_unkeep) */
static void wl_own(void)
{
    if (wl_vh < 0) return;
    double t0 = tsec();
    for (int r = 0; r < PH; r++) memcpy(wlsrc + (size_t)r * PW, wl_base + (size_t)r * wl_st, PW);
#ifdef EPDD_ENGINE
    if (ing) epd_ingest_view(ing, wl_vh, 0, NULL, NULL, NULL);
#endif
    wl_vh = -1; wl_base = wlsrc; wl_st = PW;
    dz_prep_drop();
    tmv.own++; tmv.own_s += tsec() - t0;
}

/* ingest_view=off: no frame read in place from now on */
#ifdef EPDD_ENGINE
static void wl_view_off(void)
{
    if (wl_vh < 0) return;
    wl_own();
    if (wl) epd_wl_unkeep(wl);
}
#endif

/* a grey frame's panel rect (sway's grey output): only the LUT */
static void grey_lut_rect(uint8_t *dst, const uint8_t *g, int stride, int x, int y, int w, int h)
{
    const uint8_t *t = r8_lut();
    for (int r = 0; r < h; r++) epd_grey_lut(t, dst + (size_t)(y + r) * PW + x, g + (size_t)r * stride, w);
}

static void wl_grey(void *ctx, const uint8_t *g, int stride, int x, int y, int w, int h)
{
    (void)ctx;
    wl_own();
    double t0 = tsec();
    grey_lut_rect(wlsrc, g, stride, x, y, w, h);
    int px = y, py = PW - x - w, pw = h, ph = w;        /* the portrait rect */
    if (!wl_lazy) list_add(&wl_dmg, (box){ px, py, px + pw, py + ph });
    double dt = tsec() - t0;
    MADD(MF_CONV, dt * 1e3);
    mo_ing_t = t0 + dt;
    tmw.n++; tmw.px += (unsigned long long)w * h; tmw.s += dt;
    if (dt > tmw.max) tmw.max = dt;
}

static void wl_rect(void *ctx, const uint32_t *px, int stride, int x, int y, int w, int h)
{
    (void)ctx;
    wl_own();
    double t0 = tsec();
    grey_rect(wlsrc, px, stride, x, y, w, h);
    if (!wl_lazy) list_add(&wl_dmg, (box){ x, y, x + w, y + h });   /* lazy: wl_damage had it */
    double dt = tsec() - t0;
    MADD(MF_CONV, dt * 1e3);
    mo_ing_t = t0 + dt;
    tmw.n++; tmw.px += (unsigned long long)w * h; tmw.s += dt;
    if (dt > tmw.max) tmw.max = dt;
}

/* dma-buf frames (GLES sway) through epd-ingest. Opened at the
 * first dma-buf; one that fails to open (or a dead GPU) leaves the CPU way */
#ifdef EPDD_ENGINE
static epd_ingest *ing;
#endif
#ifdef EPDD_ENGINE
static int ing_failed;
#endif
static struct { unsigned long n; unsigned long long px; double s, max; } tmg;
/* where a dma-buf ingest's time goes, per app (the "ingest" ms were
 * mostly the wait for the app's + sway's GPU work):
 * wait poll(POLLIN) on the dma-buf until its write fences signalled (the
 * app's frame, then sway's composite into this buffer; ingwait=on) + SYNC START
 * read the convert
 * the app: the one whose window has most of the frame's damage ("-": none) */
/* the visible windows (glassine-swayd's "app" hints, portrait), see hint_cmd */
#define MAXWL 32
static struct { box b; char cls[128]; } wlapp[MAXWL];
#define MAXSHELL 16
static box shellr[MAXSHELL];            /* the shell's mapped surfaces ("shell ID X Y W H" .. "shell gone ID") */
static unsigned shellid[MAXSHELL];
static int nshell;
static int nwlapp;
#ifdef EPDD_ENGINE
#define INGAPPS 8
static struct ingapp {
    char cls[48];
    unsigned long n, slow;              /* slow: frames > 20 ms in all */
    unsigned long long px;
    double wait, read, wmax, rmax;
} tmapp[INGAPPS];

static struct ingapp *ingapp_of(const epd_wl_rect *r, int n)
{
    long best = 0;
    const char *cls = "-";
    for (int i = 0; i < nwlapp; i++) {
        long a = 0;
        for (int k = 0; k < n; k++) {
            box d = box_clip((box){ r[k].x, r[k].y, r[k].x + r[k].w, r[k].y + r[k].h }, wlapp[i].b);
            if (!box_empty(d)) a += box_area(d);
        }
        if (a > best) { best = a; cls = wlapp[i].cls; }
    }
    struct ingapp *free_ = NULL;
    for (int i = 0; i < INGAPPS; i++) {
        if (!strncmp(tmapp[i].cls, cls, sizeof tmapp[i].cls - 1) && tmapp[i].cls[0]) return &tmapp[i];
        if (!tmapp[i].cls[0] && !free_) free_ = &tmapp[i];
    }
    if (!free_) free_ = &tmapp[INGAPPS - 1];   /* full: the last one takes the rest */
    if (!free_->cls[0]) snprintf(free_->cls, sizeof free_->cls, "%s", cls);
    return free_;
}

static void ingapp_stats(void)
{
    for (int i = 0; i < INGAPPS && tmapp[i].cls[0]; i++) {
        struct ingapp *a = &tmapp[i];
        double n = a->n ? a->n : 1;
        fprintf(stderr, "glassine-epdd-desktop: ingest %s: %lu frames (%lu > 20 ms), %.0f kpx avg; wait %.1f ms avg (max %.1f), "
                "read %.1f (max %.1f)\n", a->cls, a->n, a->slow, a->px / n / 1e3,
                a->wait * 1e3 / n, a->wmax * 1e3, a->read * 1e3 / n, a->rmax * 1e3);
    }
    memset(tmapp, 0, sizeof tmapp);
}

static const uint8_t *ing_lut8;      /* the R8 LUT the ingest has */
static void ingest_lut(void)
{
    if (wl) epd_wl_set_luts(wl, lut, lut_lum);     /* (sway may apply them on its GPU) */
    if (!ing) return;
    epd_ingest_lut(ing, grey_lum ? lut_lum : lut);
    epd_ingest_mode(ing, grey_lum);
    epd_ingest_lut8(ing, ing_lut8 = r8_lut());
}

static int wl_dma_import(void *ctx, epd_wl_dmabuf *b)
{
    (void)ctx;
    if (!ing && !ing_failed) {
        if ((ing = epd_ingest_open(PW, PH, lut))) {
            fprintf(stderr, "glassine-epdd-desktop: ingest on %s\n", epd_ingest_renderer(ing));
            ingest_lut();
        } else ing_failed = 1;
    }
    if (!ing) return -1;
    b->handle = epd_ingest_import(ing, b->fd, b->w, b->h, b->stride, b->offset, b->format, b->modifier);
    return b->handle < 0 ? -1 : 0;
}

static void wl_dma_drop(void *ctx, epd_wl_dmabuf *b)
{
    (void)ctx;
    if (b->handle >= 0 && b->handle == wl_vh) wl_own();    /* (the buffer read in place goes: its picture stays) */
    if (ing) epd_ingest_drop(ing, b->handle);
}

/* a dma-buf frame into wlsrc through the ingest's mapping of the buffer
 * (the CPU; works with a dead ingest context too), or (ingest_view) read in
 * place. -1: epd-wl's CPU way (no ingest, or it failed) */
static int wl_dma_frame(void *ctx, epd_wl_dmabuf *b, const epd_wl_rect *r, int n)
{
    (void)ctx;
    if (!ing) return -1;
    if (epd_ingest_dead(ing)) {         /* its GPU (the dizzy) slow, not hung: back after a while */
        static double next, gap = 2;
        double tn = tsec();
        if (tn >= next) {
            next = tn + gap;
            gap = gap < 30 ? gap * 2 : 60;
            if (epd_ingest_revive(ing)) fprintf(stderr, "glassine-epdd-desktop: the ingest's GPU context back (its timed-out job finished)\n");
        }
    }
    if (ing_lut8 != r8_lut()) ingest_lut();         /* (a new sway announced another formula) */
    double t0 = tsec();
    if (ingest_wait && b->fd >= 0) {    /* the producer's write fences (implicit sync) */
        struct pollfd pf = { b->fd, POLLIN, 0 };
        if (poll(&pf, 1, 500) == 0) vlog("ingest: the buffer's producer not done in 500 ms\n");
    }
    double tw = tsec() - t0;
    epd_ingest_times it;
    /* ingest_view : a frame that went through our table on sway's
     * GPU (its tag; the copy would be an identity) is read in place: the R8
     * buffer becomes the frame (wl_base), its DONE waits for the next one
     * (epd-wl's keep, answered NEXT now) */
    int kept = 0;
    if (ingest_view && epd_wl_prelut(wl) && b->format == 0x20203852u &&
        (epd_wl_caps(wl) & GLASSINE_EPD_CAP_NEXT)) {
        const uint8_t *m;
        int st;
        if (epd_ingest_view(ing, b->handle, 1, &m, &st, &it) == 0) {
            if (wl_vh >= 0 && wl_vh != b->handle) epd_ingest_view(ing, wl_vh, 0, NULL, NULL, NULL);
            wl_vh = b->handle; wl_base = m; wl_st = st;
            tmv.n++; tmv.sync += it.sync;
            kept = 1;
        }
    }
    if (!kept) {
        wl_own();
        if (epd_ingest_frame_cpu(ing, b->handle, (const epd_ingest_rect *)r, n, wlsrc, &it) < 0) return -1;
    }
    double dt = tsec() - t0;
    tw += it.sync;                      /* (the START ioctl's wait is the producer's fence, as the poll) */
    if (MP_ON) {
        mcur[MF_ING_WAIT] += (float)(tw * 1e3);
        mcur[MF_ING_READ] += (float)(it.read * 1e3); mcur[MF_ING_N] += 1;
    }
    mo_fence_t = t0 + tw;
    mo_ing_t = t0 + dt;
    tmg.n++; tmg.s += dt;
    if (dt > tmg.max) tmg.max = dt;
    unsigned long long fpx = 0;
    for (int k = 0; k < n; k++) {
        fpx += (unsigned long long)r[k].w * r[k].h;
        if (!wl_lazy) list_add(&wl_dmg, (box){ r[k].x, r[k].y, r[k].x + r[k].w, r[k].y + r[k].h });
    }
    tmg.px += fpx;
    struct ingapp *a = ingapp_of(r, n);
    a->n++; a->px += fpx; a->wait += tw; a->read += it.read;
    if (tw > a->wmax) a->wmax = tw;
    if (it.read > a->rmax) a->rmax = it.read;
    if (dt > 0.020) a->slow++;
    vlog("ingest %s: wait %.1f read %.1f ms, %d rects %llu kpx\n", a->cls, tw * 1e3, it.read * 1e3, n, fpx / 1000);
    return kept;
}

static const epd_wl_dmabuf_ops wl_dma_ops = { wl_dma_import, wl_dma_drop, wl_dma_frame };

#endif
/* lazy : a frame's damage at its arrival, its pixels only when a
 * read needs them (snap -> epd_wl_flush). In runs the early answer is NEXT:
 * sway draws the next frame while this one stays locked; a frame replaced
 * before a read is answered unread (~40 % of them in a scroll: the ingest's
 * GPU work + readback, or the CPU convert, saved) */
static void wl_damage(void *ctx, const epd_wl_rect *r, int n)
{
    (void)ctx;
    for (int k = 0; k < n; k++) list_add(&wl_dmg, (box){ r[k].x, r[k].y, r[k].x + r[k].w, r[k].y + r[k].h });
}

/* what an app said its frames are (the rules: epd-said.h). The policy gets it
 * with the burst (burst_in.content, .flash) and with the damage (no debounce hold) */
static void wl_hint(void *ctx, int kind, epd_wl_rect hr, const epd_wl_rect *r, int n)
{
    (void)ctx;
    box d[GLASSINE_EPD_MAXRECT];
    if (n > GLASSINE_EPD_MAXRECT) n = GLASSINE_EPD_MAXRECT;
    for (int k = 0; k < n; k++) d[k] = (box){ r[k].x, r[k].y, r[k].x + r[k].w, r[k].y + r[k].h };
    epd_said_frame(&said, kind, (box){ hr.x, hr.y, hr.x + hr.w, hr.y + hr.h }, d, n);
}
static int said_at(box b) { return epd_said_at(&said, b); }

/* the dead band's true frames : their rects, until the main
 * loop has compared them with the panel (true_frames). Not damage */
static boxlist wl_true;
static unsigned long true_n, true_changed;

static void wl_true_rects(void *ctx, const epd_wl_rect *r, int n)
{
    (void)ctx;
    for (int k = 0; k < n; k++) list_add(&wl_true, (box){ r[k].x, r[k].y, r[k].x + r[k].w, r[k].y + r[k].h });
    true_n++;
}

/* quiet: half the settle, so the true picture is there when the cleanup reads */
static void band_push(void)
{
    if (wl) epd_wl_set_band(wl, band_t, pol.idle_ms / 2, wl_true_rects, NULL);
}

static void wl_lazy_set(int on)
{
    if (wl) {
        epd_wl_flush(wl);               /* nothing held across the switch */
        epd_wl_set_damage(wl, on ? wl_damage : NULL, NULL);
    }
    wl_lazy = on;
}

/* sway: the frame is a view of wlsrc (the per-read memcpy, 1 B/px,
 * went). wlsrc changes only in epd_wl_dispatch at the top of the main loop, so
 * nothing writes it between a read and its commit; fbuf_put ignores the view */
static void snap_wl(frame *f)
{
    epd_wl_flush(wl);                   /* the newest frame's pixels, if not yet (lazy) */
    f->g = (uint8_t *)wl_base + (size_t)f->b.x0 * wl_st + f->bx0;     /* (read-only when read in place) */
    f->s = wl_st;
}

static frame snap(box b)
{
    frame f = { b, PW - b.y1, b.y1 - b.y0, b.x1 - b.x0, NULL, b.y1 - b.y0 };
    if (box_empty(b)) return f;
    snap_wl(&f);
    ptr_stamp(&f);                      /* (the pointer) */
    return f;
}

/* visibly changed (the panel's 16 levels, the high nibble): the first / last
 * i in [a, b] (inclusive) where sh and g differ, -1: none; 8 at a time, straight from the two rows
 * (changed_row's flag row + first_nz/last_nz read every byte of
 * every row; a scroll changes nearly every tile, and these stop at the first
 * changed word from each end) */
#define NIB 0xF0F0F0F0F0F0F0F0ull
static int first_chg(const uint8_t *sh, const uint8_t *g, int a, int b)
{
    for (; a + 8 <= b + 1; a += 8) {
        uint64_t x, y;
        memcpy(&x, sh + a, 8);
        memcpy(&y, g + a, 8);
        if ((x ^= y) & NIB) return a + __builtin_ctzll(x & NIB) / 8;
    }
    for (; a <= b; a++) if ((sh[a] ^ g[a]) >> 4) return a;
    return -1;
}
static int last_chg(const uint8_t *sh, const uint8_t *g, int a, int b)
{
    for (; b - 8 >= a - 1; b -= 8) {
        uint64_t x, y;
        memcpy(&x, sh + b - 7, 8);
        memcpy(&y, g + b - 7, 8);
        if ((x ^= y) & NIB) return b - __builtin_clzll(x & NIB) / 8;
    }
    for (; b >= a; b--) if ((sh[b] ^ g[b]) >> 4) return b;
    return -1;
}

#ifdef __aarch64__
#include <arm_neon.h>
/* 16 bytes' visible-change flags, 4 bits per byte (vshrn narrows the 0xFF lanes) */
static inline uint64_t nib_mask(uint8x16_t s, uint8x16_t g)
{
    uint8x16_t m = vtstq_u8(veorq_u8(s, g), vdupq_n_u8(0xF0));
    return vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8(m), 4)), 0);
}
#endif
/* first / last visibly changed i in [a, b], *i0 = -1: none. A whole 32-px tile
 * from two 16-byte NEON compares, else first_chg / last_chg (the
 * full-panel scan 7.96 -> 4.33 ms on a big core, 13.0 -> 7.9 on a little one,
 * box lists bit-exact, test/neon-bench) */
static inline void chg_pair(const uint8_t *sh, const uint8_t *g, int a, int b, int *i0, int *i1)
{
#ifdef __aarch64__
    if (b - a == 31) {
        uint64_t m0 = nib_mask(vld1q_u8(sh + a), vld1q_u8(g + a)), m1 = nib_mask(vld1q_u8(sh + a + 16), vld1q_u8(g + a + 16));
        if (!(m0 | m1)) { *i0 = -1; return; }
        *i0 = m0 ? a + __builtin_ctzll(m0) / 4 : a + 16 + __builtin_ctzll(m1) / 4;
        *i1 = m1 ? a + 16 + (63 - __builtin_clzll(m1)) / 4 : a + (63 - __builtin_clzll(m0)) / 4;
        return;
    }
#endif
    if ((*i0 = first_chg(sh, g, a, b)) >= 0) *i1 = last_chg(sh, g, *i0, b);
}

/* compare the frame with the shadow; add the pixels whose visible level (the
 * panel's 16 levels) differs to *out, as tight boxes per 32x32 tile merged with
 * their neighbours — NOT one bounding box: Xournal++ repaints stroke and
 * scrollbar in one damage rectangle, whose changed-pixel bbox spans from the
 * stroke to the screen edge. `all`: every pixel counts. Compared against `shadow`
 * in ordinary RAM. Row by row (a stream: the
 * A53's prefetcher; tile by tile, 32 strided rows per tile, was 5.2 vs 3.4 ms
 * per full window on the device), per tile only its first/last
 * changed pixel, straight from shadow + frame (~3.7 -> ~0.6 ms per
 * full-window update on the host). */
/* scan's three steps (the rows in parts, scan_job): the frame's tiles
 * cleared; rows [pa, pb) (whole tile rows, or the frame's: a tile is written
 * by one call only); the tiles into *out in (ty, tx) order */
static uint8_t tile_chg[TW * TH];       /* tiles a burst's scans flagged (commit_skip) */
static int commit_skip = 1;             /* (atomic) a burst's dithered commit leaves the others alone */
static void scan_reset(const frame *f)
{
    box b = f->b;
    int tx0 = b.x0 / TILE, tx1 = (b.x1 - 1) / TILE, ty0 = b.y0 / TILE, ty1 = (b.y1 - 1) / TILE;
    for (int ty = ty0; ty <= ty1; ty++)
        for (int tx = tx0; tx <= tx1; tx++) tilebox[ty * TW + tx] = (box){0};
}
static void scan_collect(const frame *f, boxlist *out)
{
    box b = f->b;
    int tx0 = b.x0 / TILE, tx1 = (b.x1 - 1) / TILE, ty0 = b.y0 / TILE, ty1 = (b.y1 - 1) / TILE;
    for (int ty = ty0; ty <= ty1; ty++)
        for (int tx = tx0; tx <= tx1; tx++)
            if (!box_empty(tilebox[ty * TW + tx])) {
                list_add(out, tilebox[ty * TW + tx]);
                tile_chg[ty * TW + tx] = 1;
            }
}
static void scan_rows(const frame *f, int all, int pa, int pb)
{
    box b = f->b;
    int ty0 = b.y0 / TILE, ty1 = (b.y1 - 1) / TILE;
    for (int px = pa; px < pb; px++) {
        const uint8_t *sh = shadow + (size_t)px * PW + f->bx0, *gr = f->g + (size_t)(px - b.x0) * f->s;
        box *trow = &tilebox[px / TILE];
        for (int ty = ty0; ty <= ty1; ty++) {
            /* this tile's rows: py in [lo, hi), i = b.y1 - 1 - py */
            int lo = ty * TILE > b.y0 ? ty * TILE : b.y0, hi = ty * TILE + TILE < b.y1 ? ty * TILE + TILE : b.y1;
            int ia = b.y1 - hi, ib = b.y1 - 1 - lo, i0 = ia, i1 = ib;
            if (!all) {
                chg_pair(sh, gr, ia, ib, &i0, &i1);
                if (i0 < 0) continue;
            }
            int y0 = b.y1 - 1 - i1, y1 = b.y1 - i0;
            box *t = trow + ty * TW;
            if (box_empty(*t)) *t = (box){ px, y0, px + 1, y1 };
            else {                              /* px only grows */
                t->x1 = px + 1;
                if (y0 < t->y0) t->y0 = y0;
                if (y1 > t->y1) t->y1 = y1;
            }
        }
    }
}
static void scan(const frame *f, int all, boxlist *out)
{
    scan_reset(f);
    scan_rows(f, all, f->b.x0, f->b.x1);
    scan_collect(f, out);
}

/* the ordered dither's thresholds, dith[row & 63][col & 63] (epd-dither.h:
 * 64 x 64 blue noise decorrelated from the stagger's groups, or the old 8 x 8
 * Bayer: dither_pattern=) */
static int dith_pat = -1;
static uint8_t dith[64][64];
/* dith's rows across the panel, dith_row[r][c] = dith[r][c & 63]: commit's
 * threshold row is a pointer into it (it was refilled with ~11
 * memcpys per frame row, every commit) */
static uint8_t dith_row[64][PW_MAX];
/* the commit's pattern: an app's own (its profile's dither=, set around its
 * burst's commits), else dither_pattern; the burst a motion run or not */
static int cm_pat = -1, cm_motion;
static int cur_pattern(void) { return cm_pat >= 0 ? cm_pat : dither_pattern; }
/* the ordered table: dizzy's ordered stand-in (C_Q4, the GPU) blue noise */
static int ord_pattern(void) { return cur_pattern() == EPD_DITHER_DIZZY ? EPD_DITHER_BLUE : cur_pattern(); }
static void dither_table(void)
{
    if (dith_pat == ord_pattern()) return;
    epd_dither_table(dith, dith_pat = ord_pattern());
    for (int r = 0; r < 64; r++)
        for (int c = 0; c < PW; c++) dith_row[r][c] = dith[r][c & 63];
}
static struct { unsigned long n, serial, gpu; double ms, max, lk; unsigned long long px; } dzs;  /* (stats; lk: the part under buf_mu; gpu: dots made there) */

#include "epd-commit-row.h"     /* commit's rows: greys as black and white, or four greys */

/* dizzy's bands: the rect cut at every DZ_BAND-th panel row, each band its
 * own rect (error stays in it: the seams are rect edges, invisible), run on
 * the main thread + DZ_WORKERS workers, a band at a time from a counter. The
 * cuts are fixed panel rows: the dots don't depend on the thread count */
#define DZ_BAND 64
#define DZ_WORKERS 7                            /* (at most: dizzy_threads= picks how many run) */
#define DZ_FAST 3                               /* (workers 0..2 anywhere, as before; the rest on the slow cores) */
static int dz_threads = 8;                      /* dizzy_threads=N: the main thread + N - 1 workers */
static uint8_t dz_lv[256];                      /* grey -> dizzy's level, | EPD_DZ_FIXED for black and white */
static struct {
    pthread_mutex_t mu;
    pthread_cond_t go, done;
    unsigned gen;
    int started, busy;
    /* the job: g's grey rows (gs apart) into t as levels, then dizzy; ru
     * (or NULL): the rect's 64 x 64 panel tiles whose dots are reused (in t
     * already, fixed), rntx a row of it */
    uint8_t *t;
    const uint8_t *g, *ru;
    int gs, w, h, x0, y0, serial, nb, next, left, fail, rntx;
} dzj = { .mu = PTHREAD_MUTEX_INITIALIZER, .go = PTHREAD_COND_INITIALIZER, .done = PTHREAD_COND_INITIALIZER };
static int dz_set_threads(int n)
{
    pthread_mutex_lock(&dzj.mu);                /* (between jobs: a job's bands all get done either way) */
    dz_threads = n < 1 ? 1 : n > DZ_WORKERS + 1 ? DZ_WORKERS + 1 : n;
    n = dz_threads;
    pthread_mutex_unlock(&dzj.mu);
    return n;
}
static void dz_run_bands(void)                  /* (dzj.mu held on entry and exit) */
{
    while (dzj.next < dzj.nb) {
        int b = dzj.next++;
        int r0 = b ? b * DZ_BAND - (dzj.y0 % DZ_BAND) : 0, r1 = (b + 1) * DZ_BAND - (dzj.y0 % DZ_BAND);
        if (r1 > dzj.h) r1 = dzj.h;
        pthread_mutex_unlock(&dzj.mu);
        for (int r = r0; r < r1; r++) {          /* (the levels, black and white fixed: in the band, on its core) */
            const uint8_t *gr = dzj.g + (size_t)r * dzj.gs;
            uint8_t *l = dzj.t + (size_t)r * dzj.w;
            if (!dzj.ru) {
                for (int i = 0; i < dzj.w; i++) l[i] = dz_lv[gr[i]];
                continue;
            }
            const uint8_t *rr = dzj.ru + (size_t)(((dzj.y0 + r) >> 6) - (dzj.y0 >> 6)) * dzj.rntx;
            for (int i = 0; i < dzj.w;) {        /* (a tile at a time: reused ones are in l already) */
                int c = dzj.x0 + i, e = ((c >> 6) + 1) * 64 - dzj.x0;
                if (e > dzj.w) e = dzj.w;
                if (!rr[(c >> 6) - (dzj.x0 >> 6)])
                    for (int j = i; j < e; j++) l[j] = dz_lv[gr[j]];
                i = e;
            }
        }
        int rc = (dzj.serial ? epd_dizzy_serial : epd_dizzy)(dzj.t + (size_t)r0 * dzj.w, dzj.w, r1 - r0, dzj.w, dzj.x0, dzj.y0 + r0);
        pthread_mutex_lock(&dzj.mu);
        if (rc < 0) dzj.fail = 1;
        if (!--dzj.left) pthread_cond_broadcast(&dzj.done);
    }
}
/* the slow cores (cpu_capacity below the highest), for the workers past DZ_FAST */
static int dz_slow_cpus(cpu_set_t *set)
{
    int cap[16], n = 0, hi = 0, k = 0;
    CPU_ZERO(set);
    for (; n < 16; n++) {
        char p[64];
        snprintf(p, sizeof p, "/sys/devices/system/cpu/cpu%d/cpu_capacity", n);
        FILE *fp = fopen(p, "r");
        if (!fp) break;
        if (fscanf(fp, "%d", &cap[n]) != 1) cap[n] = 0;
        fclose(fp);
        if (cap[n] > hi) hi = cap[n];
    }
    for (int i = 0; i < n; i++) if (cap[i] < hi) { CPU_SET(i, set); k++; }
    return k;
}
static void *dz_worker(void *arg)
{
    int idx = (int)(intptr_t)arg;
    cpu_set_t set;
    if (idx >= DZ_FAST && dz_slow_cpus(&set)) pthread_setaffinity_np(pthread_self(), sizeof set, &set);
    pthread_mutex_lock(&dzj.mu);
    for (unsigned seen = 0;;) {
        while (dzj.gen == seen) pthread_cond_wait(&dzj.go, &dzj.mu);
        seen = dzj.gen;
        if (idx < dz_threads - 1) dz_run_bands();   /* (dizzy_threads=: the others sit this one out) */
    }
    return NULL;
}
/* g's greys (w x h, gs apart, panel position x0, y0) as dizzy's dots into t
 * (w apart), in bands; -1: out of memory */
static int dz_bands(uint8_t *t, const uint8_t *g, int gs, int w, int h, int x0, int y0, int serial, const uint8_t *ru, int rntx)
{
    pthread_mutex_lock(&dzj.mu);
    if (!dzj.started) {
        dzj.started = 1;
        for (int v = 0; v < 256; v++) dz_lv[v] = (uint8_t)((v * 30 + 127) / 255 | (bw_level((uint8_t)v) ? EPD_DZ_FIXED : 0));
        epd_dizzy_init();                       /* (its tables, before a worker can build them too) */
        for (int i = 0; i < DZ_WORKERS; i++) {
            pthread_t th;
            if (!pthread_create(&th, NULL, dz_worker, (void *)(intptr_t)i)) pthread_detach(th);
        }
    }
    dzj.ru = ru; dzj.rntx = rntx;
    dzj.t = t; dzj.g = g; dzj.gs = gs; dzj.w = w; dzj.h = h; dzj.x0 = x0; dzj.y0 = y0; dzj.serial = serial; dzj.fail = 0;
    dzj.nb = (y0 % DZ_BAND + h + DZ_BAND - 1) / DZ_BAND;
    dzj.next = 0;
    dzj.left = dzj.nb;
    if (dzj.nb > 1) { dzj.gen++; pthread_cond_broadcast(&dzj.go); }
    dz_run_bands();
    while (dzj.left) pthread_cond_wait(&dzj.done, &dzj.mu);
    int fail = dzj.fail;
    pthread_mutex_unlock(&dzj.mu);
    return fail ? -1 : 0;
}

/* C_DITHER with dizzy: the rect's greys as levels 0..30 dithered as a whole
 * (epd-dizzy.h: layered in motion runs, dizzy_still= otherwise; its black and
 * white fixed: they keep their value and take no error), in row bands on
 * dizzy_threads= cores (dz_bands), then written as commit_bw2_row does (black/white targets
 * as they are, !all: a pixel already equal stays). Error stays inside a band.
 * Returns -1 (nothing done) when out of memory */
/* the dots of a frame, made before buf_mu (dz_prep: the pen thread waits on
 * buf_mu, and dizzy takes ~10-50 ms): DZ_PREP frames, by their pixels and
 * place; commit_dizzy takes them, or makes them itself */
#define DZ_PREP 8
static struct { const uint8_t *g; box b; int bx0, w, serial, gpu; uint8_t *lv; size_t cap; double ms; } dzp[DZ_PREP];

/* dizzy_reuse=on (default off, for a feel check): a
 * scroll's dots move with the content. dz_pg / dz_pd: the greys and the
 * shadow values dizzy's last commit at each panel pixel left (the main thread
 * only). A 64 x 64 panel tile of a new rect takes the dots from where its
 * content was (a shift along the panel row: a portrait scroll; 0: unmoved)
 * when its greys equal dz_pg there exactly and the shadow there still holds
 * dz_pd (no other commit, ink or flash since); those dots go in fixed, the
 * rest is dithered as before (the error stops at the reused dots). The shift:
 * exact matches of a few sample rows against dz_pg */
static uint8_t *dz_ru;
static size_t dz_rcap;
static struct { unsigned long tiles, reused, shifted; } dzr;   /* (stats) */
#define DZ_SHIFT_MAX 900
static int dz_shifts(const frame *f, int *cand, int max)
{
    int rows = f->b.x1 - f->b.x0, w = f->w, n = 0;
    if (w < 128 || rows < 4) return 0;
    int votes[8] = { 0 }, sv[8], ns = 0;
    for (int q = 1; q <= 8; q++) {                  /* (8 sample rows) */
        int r = rows * q / 9;
        const uint8_t *g = f->g + (size_t)r * f->s, *p = dz_pg + (size_t)(f->b.x0 + r) * PW;
        int flat = 1;
        for (int i = 1; i < w && flat; i++) flat = g[i] == g[0];
        if (flat) continue;                         /* (a flat row matches every shift) */
        for (int d = 1; d <= DZ_SHIFT_MAX; d++) {
            int hit = 0;
            for (int sg = -1; sg <= 1 && !hit; sg += 2) {
                int sh = d * sg, i0 = f->bx0 + sh < 0 ? -(f->bx0 + sh) : 0, i1 = f->bx0 + w + sh > PW ? PW - f->bx0 - sh : w;
                if (i1 - i0 < w / 2 || memcmp(g + i0, p + f->bx0 + sh + i0, (size_t)(i1 - i0))) continue;
                int j = 0;
                while (j < ns && sv[j] != sh) j++;
                if (j == ns && ns < 8) sv[ns++] = sh;
                if (j < ns) votes[j]++;
                hit = 1;                            /* (the smallest one a row) */
            }
            if (hit) break;
        }
    }
    for (int k = 0; k < max; k++) {                 /* (the most voted first) */
        int b = -1;
        for (int j = 0; j < ns; j++) if (votes[j] > 0 && (b < 0 || votes[j] > votes[b])) b = j;
        if (b < 0) break;
        cand[n++] = sv[b];
        votes[b] = 0;
    }
    return n;
}
/* the reused tiles' dots into lv (fixed), their map in dz_ru; returns the
 * map, NULL when nothing is reused. locked: buf_mu held already */
static const uint8_t *dz_take(const frame *f, uint8_t *lv, int locked, int *rntx)
{
    if (!dz_reuse) return NULL;
    if (!dz_pg) {
        dz_pg = calloc((size_t)PW * PH, 1);
        dz_pd = calloc((size_t)PW * PH, 1);
        if (!dz_pg || !dz_pd) { free(dz_pg); free(dz_pd); dz_pg = dz_pd = NULL; }
        return NULL;                                /* (nothing to reuse yet) */
    }
    int rows = f->b.x1 - f->b.x0, w = f->w;
    int tx0 = f->bx0 >> 6, tx1 = (f->bx0 + w + 63) >> 6, ty0 = f->b.x0 >> 6, ty1 = (f->b.x0 + rows + 63) >> 6;
    int ntx = tx1 - tx0;
    size_t nt = (size_t)ntx * (ty1 - ty0);
    if (nt > dz_rcap) {
        uint8_t *nr = realloc(dz_ru, nt);
        if (!nr) return NULL;
        dz_ru = nr;
        dz_rcap = nt;
    }
    memset(dz_ru, 0, nt);
    int cand[4] = { 0 }, nc = 1 + dz_shifts(f, cand + 1, 3);
    int *pick = malloc(nt * sizeof *pick);          /* (the tile's shift; INT_MIN: none) */
    if (!pick) return NULL;
    for (size_t t = 0; t < nt; t++) pick[t] = INT_MIN;
    for (int ty = ty0; ty < ty1; ty++)              /* (the greys: unlocked) */
        for (int tx = tx0; tx < tx1; tx++) {
            int r0 = (ty << 6) - f->b.x0, r1 = r0 + 64, c0 = (tx << 6) - f->bx0, c1 = c0 + 64;
            if (r0 < 0) r0 = 0;
            if (r1 > rows) r1 = rows;
            if (c0 < 0) c0 = 0;
            if (c1 > w) c1 = w;
            dzr.tiles++;
            for (int c = 0; c < nc; c++) {
                int sh = cand[c], a = f->bx0 + c0 + sh;
                if (a < 0 || f->bx0 + c1 + sh > PW) continue;
                int ok = 1;
                for (int r = r0; r < r1 && ok; r++)
                    ok = !memcmp(f->g + (size_t)r * f->s + c0, dz_pg + (size_t)(f->b.x0 + r) * PW + a, (size_t)(c1 - c0));
                if (ok) { pick[(size_t)(ty - ty0) * ntx + (tx - tx0)] = sh; break; }
            }
        }
    if (!locked) pthread_mutex_lock(&buf_mu);
    int any = 0;
    for (int ty = ty0; ty < ty1; ty++)              /* (the shadow: still our dots there?) */
        for (int tx = tx0; tx < tx1; tx++) {
            int sh = pick[(size_t)(ty - ty0) * ntx + (tx - tx0)];
            if (sh == INT_MIN) continue;
            int r0 = (ty << 6) - f->b.x0, r1 = r0 + 64, c0 = (tx << 6) - f->bx0, c1 = c0 + 64;
            if (r0 < 0) r0 = 0;
            if (r1 > rows) r1 = rows;
            if (c0 < 0) c0 = 0;
            if (c1 > w) c1 = w;
            size_t a = (size_t)(f->bx0 + c0 + sh);
            int ok = 1;
            for (int r = r0; r < r1 && ok; r++)
                ok = !memcmp(shadow + (size_t)(f->b.x0 + r) * PW + a, dz_pd + (size_t)(f->b.x0 + r) * PW + a, (size_t)(c1 - c0));
            if (!ok) continue;
            for (int r = r0; r < r1; r++) {
                const uint8_t *sr = shadow + (size_t)(f->b.x0 + r) * PW + a;
                uint8_t *l = lv + (size_t)r * w + c0;
                for (int i = 0; i < c1 - c0; i++) l[i] = (uint8_t)((sr[i] >= 128 ? 30 : 0) | EPD_DZ_FIXED);
            }
            dz_ru[(size_t)(ty - ty0) * ntx + (tx - tx0)] = 1;
            dzr.reused++;
            dzr.shifted += sh != 0;
            any = 1;
        }
    if (!locked) pthread_mutex_unlock(&buf_mu);
    free(pick);
    *rntx = ntx;
    return any ? dz_ru : NULL;
}
static int dz_make(const frame *f, int k, int locked)
{
    int rows = f->b.x1 - f->b.x0, w = f->w;
    size_t n = (size_t)rows * w;
    if (n > dzp[k].cap) {
        uint8_t *nl = realloc(dzp[k].lv, n);
        if (!nl) return -1;
        dzp[k].lv = nl;
        dzp[k].cap = n;
    }
    double t0 = tsec();
    int serial = !cm_motion && dizzy_still_serial, rntx = 0;
    dzp[k].g = NULL;
    const uint8_t *ru = dz_take(f, dzp[k].lv, locked, &rntx);
    dzp[k].gpu = 0;
#ifdef EPDD_ENGINE
    if (dizzy_gpu && !serial && !ru && ing && ing_main()) {     /* (the GPU's: the rect whole, no bands) */
        if (!dzj.started) dz_bands(dzp[k].lv, f->g, f->s, 0, 0, 0, 0, 0, NULL, 0);   /* (dz_lv, once) */
        epd_ingest_dizzy_form(ing, dizzy_form_layered ? EPD_GDZ_LAYERED : EPD_GDZ_BLOCK);
        dzp[k].gpu = epd_ingest_dizzy(ing, f->g, f->s, f->bx0, f->b.x0, w, rows, dz_lv, dzp[k].lv, w, 500) == 0;
    }
#endif
    if (!dzp[k].gpu && dz_bands(dzp[k].lv, f->g, f->s, w, rows, f->bx0, f->b.x0, serial, ru, rntx) < 0) return -1;
    dzp[k].g = f->g; dzp[k].b = f->b; dzp[k].bx0 = f->bx0; dzp[k].w = w; dzp[k].serial = serial;
    dzp[k].ms = (tsec() - t0) * 1e3;
    return 0;
}
/* frames fr[0..n) a C_DITHER commit will take: their dots now, unlocked */
static void dz_prep(const frame *fr, int n, int how)
{
    if (how != C_DITHER || cur_pattern() != EPD_DITHER_DIZZY) return;
    for (int i = 0, k = 0; i < n && k < DZ_PREP; i++)
        if (fr[i].g && fr[i].b.x1 > fr[i].b.x0 && fr[i].w > 0) dz_make(&fr[i], k++, 0);
}
static void dz_prep_drop(void) { for (int k = 0; k < DZ_PREP; k++) dzp[k].g = NULL; }

static int commit_dizzy(const frame *f, int all)
{
    int rows = f->b.x1 - f->b.x0, w = f->w;
    size_t n = (size_t)rows * w;
    if (rows <= 0 || w <= 0) return 0;
    int serial = !cm_motion && dizzy_still_serial, k = 0;
    while (k < DZ_PREP && !(dzp[k].g == f->g && dzp[k].b.x0 == f->b.x0 && dzp[k].b.x1 == f->b.x1 &&
                            dzp[k].bx0 == f->bx0 && dzp[k].w == w && dzp[k].serial == serial)) k++;
    if (k == DZ_PREP && dz_make(f, k = 0, 1) < 0) return -1;   /* (not made ahead: now, under buf_mu) */
    const uint8_t *lv = dzp[k].lv;
    double ms0 = dzp[k].ms, t0 = tsec();
    dzp[k].g = NULL;                            /* (taken: once) */
    for (int r = 0; r < rows; r++) {
        uint8_t *sh = shadow + (size_t)(f->b.x0 + r) * PW + f->bx0;
        const uint8_t *gr = f->g + (size_t)r * f->s;
        commit_dz_row(sh, gr, lv + (size_t)r * w, w, M8(all));
        if (dz_pg) {                            /* (dizzy_reuse: what this commit left) */
            memcpy(dz_pg + (size_t)(f->b.x0 + r) * PW + f->bx0, gr, (size_t)w);
            memcpy(dz_pd + (size_t)(f->b.x0 + r) * PW + f->bx0, sh, (size_t)w);
        }
    }
    double lk = (tsec() - t0) * 1e3, ms = ms0 + lk;
    dzs.n++; dzs.serial += serial; dzs.gpu += dzp[k].gpu; dzs.ms += ms; dzs.lk += lk; dzs.px += n;
    if (ms > dzs.max) dzs.max = ms;
    return 0;
}

/* commit: write the frame into shadow; C_BW leaves grey targets (visibly changed
 * ones) at their old value and returns how many were left. Row by row and
 * branch-free: per-pixel loops were ~3.5 ms per full-window update on the
 * host, ~0.3 now */
/* commit's rows [pa, pb) (dither_table and thr127 made by the caller) */
static uint8_t thr127[PW_MAX];                     /* C_THRESH's threshold row: 127 */
static long commit_rows(const frame *f, int all, int how, int pa, int pb)
{
    long left = 0;
    for (int px = pa; px < pb; px++) {
        const uint8_t *gr = f->g + (size_t)(px - f->b.x0) * f->s;
        uint8_t *sh = shadow + (size_t)px * PW + f->bx0;
        if (how == C_BW) { left += commit_bw_row(sh, gr, f->w); continue; }
        if (how != C_Q4 && how != C_DITHER && how != C_THRESH) { memcpy(sh, gr, (size_t)f->w); continue; }
        const uint8_t *thr = how == C_THRESH ? thr127 : dith_row[px & 63] + f->bx0;   /* the dither's row */
        if (how == C_Q4) commit_q4_row(sh, gr, thr, f->w, M8(all));
        else commit_bw2_row(sh, gr, thr, f->w, M8(all));
    }
    return left;
}
static void commit_prep(void)
{
    if (thr127[0] != 127) memset(thr127, 127, sizeof thr127);
    dither_table();
}

/* ---- : the update job, update_job=pool ---------------
 * scan and commit of one frame in parts of whole tile rows (TILE panel rows:
 * a part owns its tiles in tilebox and its shadow rows), run by upd_run
 * (epd_stream_upd_run on the stream's workers, or epd-upd.h's own pool; the
 * caller takes parts too); the clear, the collect, the "left" sum and the
 * frame order stay on the caller, so the boxes, the shadow and the counts are
 * the one-pass bytes. NULL upd_run (update_job=main) or a frame below
 * UPD_MIN_PX: one pass, as before. Frames one after the other (two of a
 * burst may share a tile) */
static void (*upd_run)(void *ctx, void (*fn)(void *, int), void *arg, int n);
static void *upd_ctx;
#define UPD_MIN_PX (128 * 1024)
#define UPD_PARTS ((PH_MAX + TILE - 1) / TILE + 1)
struct upd_job { const frame *f; int all, how, t0, skip; long left[UPD_PARTS]; };
static void upd_part_rows(const struct upd_job *j, int k, int *a, int *b)
{
    *a = (j->t0 + k) * TILE;
    *b = *a + TILE;
    if (*a < j->f->b.x0) *a = j->f->b.x0;
    if (*b > j->f->b.x1) *b = j->f->b.x1;
}
/* commit_rows' C_DITHER rows [pa, pb) of one tile row, only in the tiles a scan of this burst
 * flagged: nothing visible differs in the others (the shadow keeps its low bits there), 45 % of
 * a Nautilus scroll's tiles. Neighbours merge into one span: longer vector runs */
static void commit_rows_flagged(const frame *f, int pa, int pb)
{
    const box b = f->b;
    const int tx = pa / TILE, ty0 = b.y0 / TILE, ty1 = (b.y1 - 1) / TILE;
    int sa[TH], sb[TH], ns = 0;
    for (int ty = ty1; ty >= ty0; ty--) {       /* (i grows as py falls) */
        if (!tile_chg[ty * TW + tx]) continue;
        int lo = ty * TILE > b.y0 ? ty * TILE : b.y0, hi = ty * TILE + TILE < b.y1 ? ty * TILE + TILE : b.y1;
        int ia = b.y1 - hi, ib = b.y1 - lo;
        if (ns && sb[ns - 1] == ia) sb[ns - 1] = ib;
        else { sa[ns] = ia; sb[ns++] = ib; }
    }
    for (int px = pa; px < pb; px++) {
        const uint8_t *gr = f->g + (size_t)(px - b.x0) * f->s, *thr = dith_row[px & 63] + f->bx0;
        uint8_t *sh = shadow + (size_t)px * PW + f->bx0;
        for (int k = 0; k < ns; k++) commit_bw2_row(sh + sa[k], gr + sa[k], thr + sa[k], sb[k] - sa[k], 0);
    }
}
static void upd_scan_part(void *arg, int k)
{
    struct upd_job *j = arg;
    int a, b;
    upd_part_rows(j, k, &a, &b);
    scan_rows(j->f, j->all, a, b);
}
static void upd_commit_part(void *arg, int k)
{
    struct upd_job *j = arg;
    int a, b;
    upd_part_rows(j, k, &a, &b);
    if (j->skip) { commit_rows_flagged(j->f, a, b); j->left[k] = 0; return; }
    j->left[k] = commit_rows(j->f, j->all, j->how, a, b);
}
static int upd_parts(const frame *f, struct upd_job *j)
{
    if (!upd_run || !f->g || f->b.x1 <= f->b.x0 || (long)(f->b.x1 - f->b.x0) * f->w < UPD_MIN_PX) return 0;
    j->f = f;
    j->t0 = f->b.x0 / TILE;
    return (f->b.x1 - 1) / TILE - j->t0 + 1;
}
static void scan_job(const frame *f, int all, boxlist *out)
{
    struct upd_job j;
    int n = upd_parts(f, &j);
    if (!n) { scan(f, all, out); return; }
    j.all = all;
    scan_reset(f);
    upd_run(upd_ctx, upd_scan_part, &j, n);
    scan_collect(f, out);
}
/* commit's plain rows in parts (the caller rules out dizzy) */
static long commit_rows_job(const frame *f, int all, int how)
{
    struct upd_job j;
    int n = upd_parts(f, &j);
    commit_prep();
    if (!n) return commit_rows(f, all, how, f->b.x0, f->b.x1);
    j.all = all; j.how = how;
    j.skip = !all && how == C_DITHER && __atomic_load_n(&commit_skip, __ATOMIC_RELAXED);
    upd_run(upd_ctx, upd_commit_part, &j, n);
    long left = 0;
    for (int k = 0; k < n; k++) left += j.left[k];
    return left;
}

static long commit(const frame *f, int all, int how)
{
    if (how == C_DITHER && cur_pattern() == EPD_DITHER_DIZZY && commit_dizzy(f, all) == 0) return 0;
    commit_prep();
    return commit_rows(f, all, how, f->b.x0, f->b.x1);
}

/* the burst's commit in parts where commit is the plain CPU rows (no
 * dizzy), else commit as before */
static long commit_pool(const frame *f, int all, int how)
{
    if (!upd_run || (how == C_DITHER && cur_pattern() == EPD_DITHER_DIZZY)) return commit(f, all, how);
    return commit_rows_job(f, all, how);
}

/* the job's runners and the placement (update_job= ...): main = none; gold +
 * fifo = the stream's workers; else the own pool, pinned and scheduled as set */
static upd_pool upool;
#ifdef EPDD_ENGINE
static void upd_eng_run(void *c, void (*fn)(void *, int), void *arg, int n) { epd_stream_upd_run(c, fn, arg, n); }
#endif
static int cpu_class(cpu_set_t *set, int fast)
{
    int cap[64], n = 0, hi = 0, lo = 1 << 30, k = 0;
    CPU_ZERO(set);
    for (; n < 64; n++) {
        char p[64];
        snprintf(p, sizeof p, "/sys/devices/system/cpu/cpu%d/cpu_capacity", n);
        FILE *fp = fopen(p, "r");
        if (!fp) break;
        if (fscanf(fp, "%d", &cap[n]) != 1) cap[n] = 0;
        fclose(fp);
        if (cap[n] > hi) hi = cap[n];
        if (cap[n] < lo) lo = cap[n];
    }
    if (!n || hi == lo) return 0;           /* (one class: unpinned) */
    for (int i = 0; i < n; i++) if (fast ? cap[i] == hi : cap[i] < hi) { CPU_SET(i, set); k++; }
    return k;
}
static int cpu_list(const char *s, cpu_set_t *set)
{
    int k = 0;
    CPU_ZERO(set);
    while (s && *s) {
        char *e;
        long a = strtol(s, &e, 10), b = a;
        if (e == s) break;
        if (*e == '-') { s = e + 1; b = strtol(s, &e, 10); if (e == s) break; }
        for (long c = a; c <= b && c < CPU_SETSIZE; c++) if (c >= 0) { CPU_SET((int)c, set); k++; }
        if (*e != ',') break;
        s = e + 1;
    }
    return k;
}
static void upd_apply(void)
{
    const char *where = "-";
    if (!update_job) { upd_run = NULL; upd_ctx = NULL; where = "main thread"; }
#ifdef EPDD_ENGINE
    else if (eng && update_cpus == 0 && update_rt == 0) { upd_run = upd_eng_run; upd_ctx = eng; where = "the stream's workers"; }
#endif
    else {
        cpu_set_t c;
        int k = update_cpus == 2 ? cpu_list(update_list, &c) : cpu_class(&c, update_cpus == 0);
        upd_pool_config(&upool, k ? &c : NULL, k > 0, update_rt);
        upd_run = upd_pool_runner; upd_ctx = &upool;
        where = k ? "its own helpers, pinned" : "its own helpers, unpinned";
    }
#ifdef EPDD_ENGINE
    __atomic_store_n(&epd_stream_upd_fifo, update_job && update_rt == 0, __ATOMIC_RELAXED);
#endif
    fprintf(stderr, "glassine-epdd-desktop: update_job=%s update_cpus=%s%s update_rt=%s (%s)\n", update_job ? "pool" : "main",
            update_cpus == 0 ? "gold" : update_cpus == 1 ? "silver" : "", update_cpus == 2 ? update_list : "",
            update_rt ? "nice" : "fifo", where);
#ifdef EPDD_ENGINE
    fprintf(stderr, "glassine-epdd-desktop: worker_rt=%s\n", __atomic_load_n(&epd_stream_worker_rt, __ATOMIC_RELAXED) ? "nice" : "fifo");
#endif
}

/* scan + commit everything (a GC16 of the result must follow) */
static void frame_keep(frame *f, unsigned after);
static int frame_kept(const frame *f, unsigned after);
/* keep: the pen's ink drawn after dfr id `keep` stays as shadow has it (0: none; see dfr) */
static void grab_k(box b, int all, boxlist *out, unsigned keep)
{
    double t0 = tsec();
    frame f = snap(b);       /* the slow part: unlocked */
    double t1 = tsec();
    if (!f.g) return;
    pthread_mutex_lock(&buf_mu);
    if (keep && frame_kept(&f, keep)) {         /* (a copy of its own: snap may read in place, read-only) */
        uint8_t *g = fbuf_get((size_t)f.w * f.h);
        if (g) {
            for (int r = 0; r < f.h; r++) memcpy(g + (size_t)r * f.w, f.g + (size_t)r * f.s, (size_t)f.w);
            fbuf_put(f.g);
            f.g = g; f.s = f.w;
            frame_keep(&f, keep);
        }
    }
    if (out) scan(&f, all, out);
    commit(&f, all, C_ALL);
    pthread_mutex_unlock(&buf_mu);
    fbuf_put(f.g);
    tm.n++;
    tm.snap += t1 - t0;
    if (t1 - t0 > tm.snap_max) tm.snap_max = t1 - t0;
    tm.commit += tsec() - t1;
}

static void grab(box b, int all, boxlist *out) { grab_k(b, all, out, 0); }

/* the pen preview's brush: diameter in panel px
 * from wmin (no pressure) to wmax (full), pressure^exp in between; BR_ERASE
 * whitens (an eraser that removes ink), BR_NONE draws nothing (the app's
 * frame shows it: light colours, highlighters, a tool that doesn't draw) */
enum { BR_UNSET, BR_NONE, BR_PEN, BR_ERASE };
typedef struct { uint8_t kind; float wmin, wmax, exp; } brush;
typedef struct { brush tip, rub; } inkbrush;       /* the pen's tip and its eraser end */
#define BRUSH_DEFAULT ((inkbrush){ { BR_PEN, 3, 7, 1 }, { BR_NONE, 0, 0, 1 } })

#ifdef EPDD_ENGINE
/* Brushes v3 (epd-brush.h): a prepared brush per brush file, cached by id.
 * inkbh = epdd's handle on one: refs (atomic) = one per mask slot that names
 * it (main thread) + one per pen stroke drawing with it (pen thread). The
 * main thread alone loads and frees: an entry no longer cached and at refs 0
 * is freed by bh_sweep (at "ink end" and on the pen thread's news). The two
 * discs (v2 lines, presets, the default) are permanent. */
typedef struct {
    char id[17];
    epd_brush *b;                       /* NULL: a bad/missing file (logged once) */
    int refs;                           /* atomic: slots + strokes */
    uint8_t cached, perm;
    int64_t used;                       /* LRU (main) */
} inkbh;
#define INK_NBH 160                     /* handles: 2 masks x <= 64 ids + strokes + the cache */
#define INK_NCACHE 24                   /* cached ids (each <= 64 KiB of tips) */
static inkbh ink_bh[INK_NBH], ink_disc_h[2];   /* [0] pen, [1] eraser */
/* one pen end of a mask slot: the brush (NULL: no preview) + the line's
 * diameter range / pressure exponent. Immutable once in a slot. */
typedef struct { inkbh *h; float dmin, dmax, exp; int gate; inkbh *g; int gx, gy; } inkend;   /* gate: INK_START_* px (0 = INK_START_PX);
                                                                * g: the canvas's paper (NULL: none), gx, gy: where it lies (epd-brush.h) */
typedef struct { inkend tip, rub; } inkslot;
static int brush_id_ok(const char *s)
{
    for (int i = 0; i < 16; i++) if (!((s[i] >= '0' && s[i] <= '9') || (s[i] >= 'a' && s[i] <= 'f'))) return 0;
    return s[16] == 0;
}
static void bh_hold(inkbh *h) { if (h && !h->perm) __atomic_add_fetch(&h->refs, 1, __ATOMIC_ACQ_REL); }
static void bh_drop(inkbh *h) { if (h && !h->perm) __atomic_sub_fetch(&h->refs, 1, __ATOMIC_ACQ_REL); }
static void end_hold(const inkend *e) { bh_hold(e->h); bh_hold(e->g); }
static void end_drop(const inkend *e) { bh_drop(e->h); bh_drop(e->g); }
/* free what nobody holds any more (main thread) */
static void bh_sweep(void)
{
    for (int i = 0; i < INK_NBH; i++) {
        inkbh *h = &ink_bh[i];
        if (!h->id[0] || h->cached || __atomic_load_n(&h->refs, __ATOMIC_ACQUIRE)) continue;
        if (h->b) epdb_unref(h->b);
        memset(h, 0, sizeof *h);
    }
}
static void ink_init(void)
{
    if (ink_disc_h[0].b) return;
    for (int e = 0; e < 2; e++) {
        ink_disc_h[e].b = epdb_disc(e);
        ink_disc_h[e].perm = 1;
        snprintf(ink_disc_h[e].id, sizeof ink_disc_h[e].id, e ? "disc-eraser" : "disc");
    }
}
/* the cache entry of id: *hit = its handle if cached (NULL when that id is bad), else
 * *fr = a free handle to fill (an LRU one is let go first); returns 1 on a hit */
static int bh_find(const char *id, int64_t now, inkbh **hit, inkbh **fr)
{
    inkbh *lru = NULL;
    int ncached = 0;
    *hit = *fr = NULL;
    for (int i = 0; i < INK_NBH; i++) {
        inkbh *h = &ink_bh[i];
        if (h->cached && !strcmp(h->id, id)) { h->used = now; *hit = h->b ? h : NULL; return 1; }
        if (h->cached) { ncached++; if (!lru || h->used < lru->used) lru = h; }
        else if (!*fr && !h->id[0]) *fr = h;
    }
    /* (evicted: freed by the next bh_sweep once no slot/stroke holds it; no
     * sweep here: ink_rebuild may hold an unreffed handle from this call) */
    if (ncached >= INK_NCACHE && lru) lru->cached = 0;
    return 0;
}
static inkbh *bh_fill(inkbh *fr, const char *id, epd_brush *b, int64_t now)
{
    memset(fr, 0, sizeof *fr);
    snprintf(fr->id, sizeof fr->id, "%s", id);
    fr->b = b;
    fr->cached = 1;
    fr->used = now;
    return b ? fr : NULL;
}
/* a brush from bytes made here (the user's default pen), cached under its id like a file's.
 * Main thread only; NULL when it will not load (the caller's disc then). */
static inkbh *bh_put(const char *id, const uint8_t *buf, size_t len, float taper)
{
    int64_t now = now_ms();
    inkbh *h, *fr;
    if (bh_find(id, now, &h, &fr)) return h;
    if (!fr) { vlog("ink brush %s: no free handle, disc\n", id); return NULL; }
    char err[96] = "";
    epd_brush *b = epdb_load(buf, len, err, sizeof err);
    if (!b) vlog("ink brush %s: %s (the line's disc instead)\n", id, err[0] ? err : "rejected");
    else epdb_set_taper(b, taper);
    return bh_fill(fr, id, b, now);
}
/* the brush file of a valid id: cached, else read + prepared (main thread
 * only, at "ink end"); NULL when missing or bad (that id then falls back to
 * the line's disc, logged once while it stays cached) */
static void ink_acc_need(const epd_brush *b);
static inkbh *bh_get(const char *id, int grain)
{
    int64_t now = now_ms();
    inkbh *hit, *fr;
    if (bh_find(id, now, &hit, &fr)) return hit;
    if (!fr) { vlog("ink brush %s: no free handle, disc\n", id); return NULL; }
    char path[64], err[96] = "";
    snprintf(path, sizeof path, NB_DIR "/%s.%s", id, grain ? "grain" : "brush");
    static uint8_t buf[NB_GHDR + NB_MAXGRAIN * NB_MAXGRAIN];     /* (the larger of the two kinds) */
    _Static_assert(sizeof buf >= NB_MAXFILE, "a brush file fits");
    size_t len = 0;
    struct stat st;
    int fd = open(path, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) snprintf(err, sizeof err, "%s", strerror(errno));
    else if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_size < NB_HDR || st.st_size > (off_t)sizeof buf)
        snprintf(err, sizeof err, "not a brush file");
    else {
        while (len < (size_t)st.st_size) {
            ssize_t k = read(fd, buf + len, sizeof buf - len);
            if (k <= 0) break;
            len += (size_t)k;
        }
        if (len != (size_t)st.st_size) snprintf(err, sizeof err, "short read");
    }
    if (fd >= 0) close(fd);
    epd_brush *b = NULL;
    if (!err[0]) {
        char got[17];
        epdb_id(buf, len, got);
        if (strcmp(got, id)) snprintf(err, sizeof err, "content id %s", got);
        else b = grain ? epdb_load_grain(buf, len, err, sizeof err) : epdb_load(buf, len, err, sizeof err);
    }
    if (!b) vlog("ink %s %s: %s (%s)\n", grain ? "grain" : "brush", id, err[0] ? err : "rejected", grain ? "no paper" : "the line's disc instead");
    else vlog("ink brush %s: loaded (%zu bytes, kind %d)\n", id, len, epdb_kind(b));
    return bh_fill(fr, id, b, now);
}

/* ---- direct pen ink --------------------------------------------------------
 * Draw the stroke into the panel buffer straight from the
 * pen's evdev events and DU it at once, instead of waiting for the app to render
 * it and sway to report the damage. The app's real rendering replaces the preview
 * (GC16 of the inked area once drawing pauses). Only for windows whose app's
 * profile has ink=on: the daemon cannot tell drawing from tapping a menu, and does
 * not know the app's brush (preview = black, width from pressure). No preview
 * for the eraser tool or with a side button held.
 * Pen devices: every evdev whose name starts with "Glassine Pen" (glassine-penfix's),
 * or the adapter's digitizer (epd.conf pen=; on the Note Air the mainline
 * i2c-hid Wacom node), only its node with pressure. */
#define MAXPEN 4
static struct pen {
    int fd, minx, maxx, miny, maxy, maxp;
    int flip;                              /* the adapter's pen= ... invert: axes turned 180 degrees */
    int x, y, p, touch, tool_pen, rubber, btn;
    int tx, ty, has_tilt;                  /* ABS_TILT_X/Y (raw) */
    int tmin[2], tmax[2], tres[2];         /* their absinfo */
    int lx, ly, sx, sy, drawing;           /* last drawn point, the drawn piece's start */
    int own, drew;                         /* the contact: 0 undecided, 1 inks, -1 doesn't; drew: a piece was drawn */
    ia_owner ow;                           /* whose stroke it is (epd-inkarea.h) */
    inkend br;                             /* the stroke's brush (from its start; holds a ref) */
    epdb_stroke st;                        /* the renderer's stroke state */
    epdb_point sp;                         /* the stroke's first point */
    int64_t inked_ms;                      /* last preview drawn (hover hold) */
} pens[MAXPEN];
/* the pen must travel this far (|dx|+|dy|, panel px) before a stroke inks: a
 * tap on a button stays clean. Inside areas an app registered (protocol, GTK
 * module, discovery) there are no buttons: the stroke inks as soon as the
 * pen moved 1 px (a tap without movement still leaves nothing;
 * step 1) */
#define INK_START_PX 6
#define INK_START_SDK 1
/* handwriting lifts the tip between strokes: the app's repaints (updates over the
 * fresh ink) wait while the pen
 * that just inked still hovers, up to this long after its last ink */
#define INK_HOVER_MS 1500
static int npens;

static void pen_scan(void)
{
    for (int i = 0; i < npens; i++) { close(pens[i].fd); end_drop(&pens[i].br); pens[i].br = (inkend){ 0 }; }
    npens = 0;
    DIR *d = opendir("/dev/input");
    if (!d) return;
    struct dirent *e;
    while ((e = readdir(d)) && npens < MAXPEN) {
        if (strncmp(e->d_name, "event", 5)) continue;
        char path[300], name[128] = "";
        snprintf(path, sizeof path, "/dev/input/%s", e->d_name);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        ioctl(fd, EVIOCGNAME(sizeof name), name);
        /* "Glassine Pen" nodes, else the adapter's digitizer
         * (pen=), only its node with pressure */
        unsigned long absb[(ABS_MAX + 1 + 8 * sizeof(long) - 1) / (8 * sizeof(long))] = { 0 };
        ioctl(fd, EVIOCGBIT(EV_ABS, sizeof absb), absb);
        int has_p = (absb[ABS_PRESSURE / (8 * sizeof(long))] >> (ABS_PRESSURE % (8 * sizeof(long)))) & 1;
        int inv, ad_pen = epd_adapter_pen(&adapter, name, &inv);
        if (strncmp(name, "Glassine Pen", 12) && !(ad_pen && has_p)) { close(fd); continue; }
        struct pen *p = &pens[npens++];
        memset(p, 0, sizeof *p);
        struct input_absinfo a;
        p->fd = fd;
        p->sx = -1;
        /* pen=... invert: the node reports the panel's axes turned 180 degrees
         * (the Note Air's mainline Wacom node: top-left tap = raw X~560/Y~15170;
         * calibration matrix 0 -1 1 1 0 0) */
        p->flip = ad_pen && inv;
        ioctl(fd, EVIOCGABS(ABS_X), &a); p->minx = a.minimum; p->maxx = a.maximum;
        ioctl(fd, EVIOCGABS(ABS_Y), &a); p->miny = a.minimum; p->maxy = a.maximum;
        ioctl(fd, EVIOCGABS(ABS_PRESSURE), &a); p->maxp = a.maximum > 0 ? a.maximum : 1;
        /* tilt (both nodes forward it: glassine-penfix copies the digitizer's ranges) */
        int has_tx = (absb[ABS_TILT_X / (8 * sizeof(long))] >> (ABS_TILT_X % (8 * sizeof(long)))) & 1;
        int has_ty = (absb[ABS_TILT_Y / (8 * sizeof(long))] >> (ABS_TILT_Y % (8 * sizeof(long)))) & 1;
        if (has_tx && has_ty && !ioctl(fd, EVIOCGABS(ABS_TILT_X), &a) && a.maximum > a.minimum) {
            p->tmin[0] = a.minimum; p->tmax[0] = a.maximum; p->tres[0] = a.resolution;
            if (!ioctl(fd, EVIOCGABS(ABS_TILT_Y), &a) && a.maximum > a.minimum) {
                p->tmin[1] = a.minimum; p->tmax[1] = a.maximum; p->tres[1] = a.resolution;
                p->has_tilt = 1;
            }
        }
        int clk = CLOCK_MONOTONIC;          /* event times for the brush's velocity */
        ioctl(fd, EVIOCSCLOCKID, &clk);
        if (verbose > 1) fprintf(stderr, "glassine-epdd-desktop: pen %s \"%s\" tilt %s %d..%d res %d\n", path, name,
                                 p->has_tilt ? "yes" : "no", p->tmin[0], p->tmax[0], p->tres[0]);
    }
    closedir(d);
}

#endif
/* ---- per-app profiles (E-ink Center, /etc/glassine/eink.conf) ------------------
 * One line per app: MATCH mode=auto|quality|fast touch=auto|quality|fast ink=on|off
 * MATCH = substring of the lower-cased "WM_CLASS class + name"; "*" = every
 * other app (and the desktop/panel). First match wins. Lines starting with "@"
 * are control commands (e.g. "@cut=auto", "@dither=on").
 * mode: repaints the app makes on its own — auto: sized by area (DU small,
 * GC16 medium/large, motion runs fast); quality: always GC16 (no DU
 * ghosting, slower); fast: dithered DU with the frame cut ("X mode"),
 * one GC16 cleanup when it settles
 * touch: during a gesture (epd-motion: + MO_HOLD_MS after the lift): auto = as mode
 * ink: direct pen ink (see below)
 * brush=W | brush=WMIN-WMAX[^EXP] | brush=none the pen preview's stroke:
 * diameter in panel px (~9 px/mm), WMIN without pressure to WMAX at
 * full, pressure^EXP between (default 3-7^1); an app's own brush
 * (glassine_ink_v1 set_brush) wins over it
 * @pen=pen|brush|charcoal|calligraphy|default  (+ @pen_width=MM @pen_soft=PCT @pen_density=PCT @pen_nib=PCT @pen_angle=DEG)
 * the user's default pen ink, glassine-settings > Pen (epd-penstyle.h): the
 * brush where neither the app (glassine_ink_v1) nor its own eink.conf line
 * (brush=) names one. Applies to the next stroke, no restart. Without
 * @pen= (or @pen=default) the built-in 3-7 disc. The '*' line's brush= gives way to it.
 * @pen_width is in mm: the adapter's panel_width_mm gives the panel's pixels per mm (else the Note Air's, 9)
 * eraser=W | eraser=WMIN-WMAX[^EXP] | eraser=none the pen's eraser end:
 * whitens at that width (default none: the app's frame shows it)
 * paint=LO-HI | paint=STEP the app's own run range (mmin=/mmax= names, e.g.
 * paint=a2-a2_4; STEP alone = fixed): glassine-settings > Apps "Own
 * responsiveness"; without it the global @mmin/@mmax. The app's
 * stills paint at LO too (still=range), LO == HI = one mode for
 * everything (no cleanups; the engine's DC healing still runs)
 * curve=on|off with paint=: the app's Gradual speed-up (off: its stills at
 * LO, any motion at HI); without it the global @curve
 * busy=auto|on|off its own repaints as motion (video players): auto (default)
 * = detected by rate and area (@busy=F), on = every repaint keeps its run
 * going without input, off = never (an app whose steady output should
 * not hold back the cleanup)
 * dither=blue|bayer|dizzy the app's own dither pattern (dither_pattern=);
 * without it the global one
 * motion=always every repaint of the app is motion at its fluidity (its
 * paint= range's fast end, else the global one), with or without input;
 * the cleanup only once it is quiet (games: a slow scene stays A2, see
 * ALWAYS in epd-policy.h). glassine-settings > Apps > Content "Moving"
 * pages=on|off|N the app replaces its page instead of moving it (readers:
 * KOReader): the finger alone is no motion, only a measured content
 * shift; a page change is a black/white step with the melt behind it
 * (@page_turn=melt, the default) or a GC16 partial (gc16), every Nth (on = 6) a flash.
 * Default off. See PAGES in epd-policy.h. glassine-settings > Apps > Content "Pages"
 * An app line without mode= or touch= takes the '*' line's (glassine-settings
 * writes only what an app changes).
 * The profile of a burst = the app window under its largest changed area
 * (topmost of _NET_CLIENT_LIST_STACKING). Seen classes go to /run/glassine-epdd-desktop.classes
 * for the E-ink Center. Re-read when the file changes. */
#define PROF_CONF "/etc/glassine/eink.conf"
#define CLASSES "/run/glassine-epdd-desktop.classes"
#define DITHER_OFF (-2)                 /* a profile's dither=off */
typedef struct { char match[64]; int mode, touch, ink, lo, hi, curve, busy, dither; inkbrush br; int always, pages; } profile;   /* lo/hi: paint= (LV_*), -1 = the global range; always: motion=always; pages: pages= (0 off, else flash every Nth); curve= 0/1, -1 = global; busy: BUSY_*; dither: EPD_DITHER_*, -1 = dither_pattern, DITHER_OFF; br: brush=/eraser= (BR_UNSET, 0: the default) */
#define MAXPROF 48
static profile profs[MAXPROF], defprof = { "*", PM_AUTO, PM_FAST, 0, -1, -1, -1, BUSY_AUTO, -1 };
/* the shell's own surfaces (bar, popups; the "shell" hints of glassine-shell-wl):
 * calm (burst_in.calm), not an eink.conf profile */
static profile shellprof = { "glassine-shell", PM_AUTO, PM_AUTO, 0, -1, -1, -1, BUSY_OFF, -1 };
static int nprof;
/* eink.conf's last read: mtime (ns) + size, and a second read 300 ms after a
 * change. The writers (glassine-settings, glassine-shell) rewrite it in place, key by
 * key: a read may land between two writes in the same mtime tick, or in a
 * truncated file (mmax=a2_2 written right after a read stayed
 * a2_4 until a reload, so motion never reached A2/2) */
static struct timespec prof_mt = { -2, 0 };
#ifdef EPDD_ENGINE
static void ink_rebuild(void);
#endif
static off_t prof_size = -1;
static int64_t prof_recheck;

static int pm_parse(const char *v) { return !strncmp(v, "quality", 7) ? PM_QUALITY : !strncmp(v, "fast", 4) ? PM_FAST : PM_AUTO; }
static const char *pm_name(int m) { return m == PM_QUALITY ? "quality" : m == PM_FAST ? "fast" : m == PM_PRESS ? "press" : "auto"; }

/* paint=LO-HI or paint=STEP (fixed): the run steps as mmin=/mmax= name them */
static void paint_parse(const char *v, int *lo, int *hi)
{
    static const char *const nm[LV_N] = { "gc16", "du4", "a2", "a2_8", "a2_6", "a2_4", "a2_2" };
    int r[2] = { -1, -1 };
    for (int k = 0; k < 2 && *v; k++) {
        size_t n = strcspn(v, "-");
        for (int i = 0; i < LV_N; i++)
            if (strlen(nm[i]) == n && !strncmp(v, nm[i], n)) r[k] = i;
        v += n;
        if (*v == '-') v++;
        else break;
    }
    if (r[1] < 0) r[1] = r[0];
    if (r[0] < 0 || r[1] < r[0]) return;
    *lo = r[0]; *hi = r[1];
}

/* brush=W | WMIN-WMAX[^EXP] | none */
#ifdef EPDD_ENGINE
static void brush_parse(const char *v, int kind, brush *b)
{
    float lo, hi, e = 1;
    int n = 0;
    if (!strcmp(v, "none")) { *b = (brush){ BR_NONE, 0, 0, 1 }; return; }
    if (sscanf(v, "%f-%f%n", &lo, &hi, &n) == 2) ;
    else if (sscanf(v, "%f%n", &lo, &n) == 1) hi = lo;
    else return;
    if (v[n] == '^') e = strtof(v + n + 1, NULL);
    if (lo < 0.5f) lo = 0.5f;
    if (hi < lo) hi = lo;
    if (hi > 200) hi = 200;
    if (!(e > 0.05f && e < 20)) e = 1;
    *b = (brush){ kind, lo, hi, e };
}

#endif
/* eink.conf's "@claim_state=arrays|packed|check" : the
 * engine's per-pixel state is chosen when it opens, before load_profiles
 * runs, so the line is read here first; the last one wins and it overrides
 * GLASSINE_CLAIM_STATE (set again at every start, so a reexec takes the file's
 * current value). No line: the service's env, else packed (the engine's
 * default too). GLASSINE_STAGGER_STATE is gone (the lanes are the only
 * stagger state): set, it is said once and dropped; an "@stagger_state="
 * line is apply_cmd's (removed_knobs) */
#ifdef EPDD_ENGINE
static void claim_state_conf(void)
{
    FILE *f = fopen(PROF_CONF, "r");
    char line[256], v[16] = "";
    while (f && fgets(line, sizeof line, f))
        if (!strncmp(line, "@claim_state=", 13)) sscanf(line + 13, "%15[a-z]", v);
    if (f) fclose(f);
    /* (a reexec keeps the environment, so a removed line would keep the old
     * value: the service's own values are saved at the first start
     * (GLASSINE_*_STATE0, "" = none) and put back when the line is gone) */
    if (!getenv("GLASSINE_CLAIM_STATE0")) setenv("GLASSINE_CLAIM_STATE0", getenv("GLASSINE_CLAIM_STATE") ? getenv("GLASSINE_CLAIM_STATE") : "", 1);
    const char *o = getenv("GLASSINE_CLAIM_STATE0");
    if (!*v) setenv("GLASSINE_CLAIM_STATE", *o ? o : "packed", 1);   /* (the daemon's default: packed) */
    if (getenv("GLASSINE_STAGGER_STATE")) {
        fprintf(stderr, "glassine-epdd-desktop: GLASSINE_STAGGER_STATE=%s: removed (its code path is gone), ignored\n", getenv("GLASSINE_STAGGER_STATE"));
        unsetenv("GLASSINE_STAGGER_STATE");
    }
    if (!strcmp(v, "arrays") || !strcmp(v, "packed") || !strcmp(v, "check")) setenv("GLASSINE_CLAIM_STATE", v, 1);
    else if (*v) fprintf(stderr, "glassine-epdd-desktop: eink.conf: @claim_state=%s: not arrays|packed|check\n", v);
}

#endif
static int load_profiles(void)
{
    struct stat st;
    if (stat(PROF_CONF, &st) < 0) {
        /* first run: defaults, editable by the desktop user (the panel group, epd-group.h) */
        mkdir("/etc/glassine", 0755);
        FILE *f = fopen(PROF_CONF, "w");
        if (f) {
            fputs("# glassine-epdd-desktop app refresh profiles — edited by the E-ink Center (glassine-eink-center)\n"
                  "# MATCH mode=auto|quality|fast touch=auto|quality|fast ink=on|off\n"
                  "xournalpp mode=auto touch=auto ink=on\n"
                  "luajit mode=auto touch=auto ink=off\n"
                  "* mode=auto touch=fast ink=off\n", f);
            fchown(fileno(f), 0, epd_group(0));
            fchmod(fileno(f), 0664);
            fclose(f);
        }
        if (stat(PROF_CONF, &st) < 0) { st.st_mtim = (struct timespec){ -1, 0 }; st.st_size = 0; }
    }
    int64_t now = now_ms();
    int same = st.st_mtim.tv_sec == prof_mt.tv_sec && st.st_mtim.tv_nsec == prof_mt.tv_nsec && st.st_size == prof_size;
    if (same && !(prof_recheck && now >= prof_recheck)) return 0;
    prof_recheck = same ? 0 : now + 300;      /* a change: read it again once it has settled */
    prof_mt = st.st_mtim;
    prof_size = st.st_size;
    nprof = 0;
    defprof = (profile){ "*", PM_AUTO, PM_FAST, 0, -1, -1, -1, BUSY_AUTO, -1 };
    FILE *f = fopen(PROF_CONF, "r");
    if (!f) return 1;
    char line[256], globs[1024] = "";     /* the effective "@" lines, logged below (the file */
    int nglob = 0, star = 0;                /* lost every "@" line and the stagger went off unnoticed) */
    size_t gn = 0;
    while (fgets(line, sizeof line, f)) {
        char *l = line;
        while (isspace((unsigned char)*l)) l++;
        if (!*l || *l == '#') continue;
        if (*l == '@') {
            nglob++;
            if (gn < sizeof globs) gn += snprintf(globs + gn, sizeof globs - gn, " %.*s", (int)strcspn(l + 1, " \t\n"), l + 1);
        }
        /* one owner per setting (user): the touch boost belongs to
         * the power mode (glassine-ddr -> GLASSINE_EPDD / the ctl FIFO); an old "@boost="
         * line here would win over it at every reload, so it is ignored */
        if (*l == '@' && !strncmp(l + 1, "boost=", 6)) continue;
        if (*l == '@') { apply_cmd(l + 1); continue; }
        profile pr = { "", -1, -1, 0, -1, -1, -1, BUSY_AUTO, -1 };  /* mode/touch -1: the default's */
        char *tok = strtok(l, " \t\n");
        if (!tok) continue;
        snprintf(pr.match, sizeof pr.match, "%s", tok);
        for (char *c = pr.match; *c; c++) *c = tolower((unsigned char)*c);
        while ((tok = strtok(NULL, " \t\n"))) {
            if (!strncmp(tok, "mode=", 5)) pr.mode = pm_parse(tok + 5);
            else if (!strncmp(tok, "touch=", 6)) pr.touch = pm_parse(tok + 6);
            else if (!strncmp(tok, "ink=", 4)) pr.ink = !strcmp(tok + 4, "on");
            else if (!strncmp(tok, "paint=", 6)) paint_parse(tok + 6, &pr.lo, &pr.hi);
            else if (!strncmp(tok, "curve=", 6)) pr.curve = strcmp(tok + 6, "off") != 0;
#ifdef EPDD_ENGINE
            else if (!strncmp(tok, "brush=", 6)) brush_parse(tok + 6, BR_PEN, &pr.br.tip);
#endif
#ifdef EPDD_ENGINE
            else if (!strncmp(tok, "eraser=", 7)) brush_parse(tok + 7, BR_ERASE, &pr.br.rub);
#endif
            else if (!strcmp(tok, "motion=always")) pr.always = 1;
            else if (!strncmp(tok, "pages=", 6)) pr.pages = !strcmp(tok + 6, "on") ? PAGES_FLASH : atoi(tok + 6) > 0 ? atoi(tok + 6) : 0;
            else if (!strncmp(tok, "busy=", 5)) pr.busy = !strcmp(tok + 5, "on") ? BUSY_ON : !strcmp(tok + 5, "off") ? BUSY_OFF : BUSY_AUTO;
            else if (!strncmp(tok, "dither=", 7)) pr.dither = !strncmp(tok + 7, "off", 3) ? DITHER_OFF : epd_dither_parse(tok + 7);
        }
        if (!strcmp(pr.match, "*")) {
            star = 1;
            if (pr.mode < 0) pr.mode = PM_AUTO;
            if (pr.touch < 0) pr.touch = PM_FAST;
            pr.lo = pr.hi = pr.curve = -1;  /* the global range is @mmin/@mmax, @curve */
            defprof = pr;
        } else if (nprof < MAXPROF) profs[nprof++] = pr;
    }
    fclose(f);
    for (int i = 0; i < nprof; i++) {       /* the '*' line may come last */
        if (profs[i].mode < 0) profs[i].mode = defprof.mode;
        if (profs[i].touch < 0) profs[i].touch = defprof.touch;
    }
    fprintf(stderr, "glassine-epdd-desktop: %d app profiles, default mode=%s touch=%s\n", nprof,
            pm_name(defprof.mode), pm_name(defprof.touch));
    fprintf(stderr, "glassine-epdd-desktop: eink.conf: %d @ lines,%s; '*' %s\n", nglob, nglob ? globs : " NONE (code defaults)", star ? "present" : "ABSENT");
#ifdef EPDD_ENGINE
    ink_rebuild();                          /* an app's ink= may have changed */
#endif
    return 1;
}

static const profile *profile_for(const char *cls)
{
    for (int i = 0; i < nprof; i++)
        if (strstr(cls, profs[i].match)) return &profs[i];
    return &defprof;
}

/* publish a class for the E-ink Center (unique lines) */
static void class_publish(const char *cls)
{
    char line[160]; int seen = 0;
    size_t l = strlen(cls);
    FILE *f = fopen(CLASSES, "r");
    if (f) {
        while (!seen && fgets(line, sizeof line, f))
            seen = !strncmp(line, cls, l) && line[l] == '\n';
        fclose(f);
    }
    if (!seen && cls[0] && cls[0] != ' ' && (f = fopen(CLASSES, "a"))) {
        fprintf(f, "%s\n", cls);
        fclose(f);
    }
}

/* is the active window an ink app? (the "active" hint) */
static int ink_window;
/* Wayland source: the windows glassine-swayd reports (apps/app/active FIFO lines,
 * portrait px, bottom to top) */
static box wl_area;                     /* the workspace area: above it, the bar */
static char wl_active[128];

static void wl_check_active(void)
{
    ink_window = wl_active[0] ? profile_for(wl_active)->ink : 0;
    if (verbose) fprintf(stderr, "active window %s -> ink %d\n", wl_active[0] ? wl_active : "-", ink_window);
}

/* Ink areas (sway patch 0007,: sway sends each
 * window's visible region -- the window minus every surface above it (menus,
 * the shell, the keyboard, other windows) -- in portrait px:
 * ink begin / ink S X Y W H APP (one per rect; S 1 = the app registered it) / ink end
 * and with the app brushes (glassine_ink_v1 v2 set_brush, widths in panel px):
 * ink brush K TKIND TMIN TMAX TEXP RKIND RMIN RMAX REXP (KIND 0 unset 1 none 2 pen 3 erase)
 * ink r K S X Y W H APP (a rect with brush K, 0 = none)
 * and per owner (a window, a popup, a layer surface): ink win KEY before its lines,
 * ink vis X Y W H (its visible region, for owners with writing regions; S 2 = a
 * region's rect). The stroke rule and the format: epd-inkarea.h.
 * The rects of apps with ink=on (or S 1/2) become a mask of 4x4 px cells (a cell
 * counts when its centre is inside) and the owners a second one; the pen thread
 * tests a contact's first report against them (does it ink, whose stroke is it)
 * and each later one against its owner (two buffers, swapped at "ink end", no lock). */
#ifdef EPDD_ENGINE
#define INK_C IA_C
#define INK_CW (PH / INK_C)
#define INK_CH (PW / INK_C)
static ia_block ink_blk, ink_nblk;     /* the areas in force / being received */
#define INK_MAXB 32
/* sway's brushes, 1-based: the v2 numbers + the v3 brush file ids ("" none) */
typedef struct { inkbrush v; char tip[17], rub[17], grain[17]; int gx, gy; } swbrush;
static swbrush ink_b[INK_MAXB + 1], ink_nb[INK_MAXB + 1];
static int ink_nn = -1;                 /* receiving a block (-1: none) */
static uint8_t ink_mask[2][INK_CW * INK_CH];   /* a brush slot per cell, 0 = no ink */
static uint8_t ink_own[2][INK_CW * INK_CH];    /* the owner per cell (epd-inkarea.h), 0 = none */
static uint64_t ink_okey[2][IA_MAXO + 1];      /* each mask's owner keys */
/* the slots of each mask: each non-permanent brush in a slot holds one ref,
 * dropped when that mask buffer is rebuilt. The pen thread reads a slot only
 * inside ink_hz (a hazard: "I am reading mask c", c + 1), published before and
 * re-checked against ink_cur; the main thread rebuilds the other buffer only
 * once ink_hz does not name it, so a slot is never rewritten (nor its brush
 * freed) under the pen thread's feet. A stroke takes its own ref inside that
 * window and drops it at its end (bh_sweep frees on the main thread). */
static inkslot ink_slot[2][256];
static int ink_ns[2];                   /* slots used per buffer (slot 0 = none) */
static int ink_cur;                     /* the pen thread's mask (atomic) */
static int ink_hz;                      /* the pen thread's hazard: mask + 1 (0: none; atomic) */
static int ink_areas;                   /* sway sent areas: the mask decides (else ink_window) */

/* the output's turn (glassine-rotd's /run/glassine-rotation), read when ink areas are rebuilt */
static int panel_rot(void)
{
    int r = 0;
    FILE *f = fopen("/run/glassine-rotation", "r");
    if (f) {
        if (fscanf(f, "%d", &r) != 1) r = 0;
        fclose(f);
    }
    r %= 360;
    return r < 0 ? r + 360 : r / 90 * 90;
}
/* the user's default pen (epd-penstyle.h) as a tip: *id = its brush file's id ("" a plain disc) */
static brush user_pen_tip(char id[17])
{
    static char kept[17];
    ps_brush pb;
    ps_build(&user_pen, (float)epd_adapter_px_per_mm(&adapter), panel_rot(), &pb);
    id[0] = 0;
    if (pb.custom) {
        static uint8_t buf[NB_MAXFILE];
        size_t n = epdb_encode(&pb.desc, buf);
        if (n) {
            /* the id names the file; a taper is not in the file, so it goes into the hash (an app's
             * brush of the same bytes must not come out tapered) */
            uint8_t hb[sizeof buf + 4];
            memcpy(hb, buf, n);
            memcpy(hb + n, &pb.taper, 4);
            epdb_id(hb, n + (pb.taper > 0 ? 4 : 0), kept);
            if (bh_put(kept, buf, n, pb.taper)) memcpy(id, kept, 17);     /* (cached now: the loop's ink_end finds it) */
        }
    }
    return (brush){ BR_PEN, pb.dmin, pb.dmax, pb.exp };
}

/* a rect's brush, per end: sway's (the app set it), else its own app line's brush=/eraser=,
 * else the user's default pen (glassine-settings > Pen; the '*' line's brush= gives way to it),
 * else the built-in disc. *tid / *rid: the brush file of that end when it has one ("" none) */
static inkbrush ink_brush_for(int sbr, const char *app, const char **tid, const char **rid)
{
    static const swbrush none;
    static char uid[17];
    const swbrush *sw = sbr > 0 && sbr <= INK_MAXB ? &ink_b[sbr] : &none;
    const profile *pf = profile_for(app);
    inkbrush d = BRUSH_DEFAULT, p = pf->br, s = sw->v;
    *tid = *rid = "";
    if (user_pen.active) {
        d.tip = user_pen_tip(uid);
        *tid = uid;
        if (pf == &defprof) p.tip = (brush){ 0 };
    }
    if (p.tip.kind) { d.tip = p.tip; *tid = ""; }
    if (p.rub.kind) d.rub = p.rub;
    if (s.tip.kind) { d.tip = s.tip; *tid = sw->tip; }
    if (s.rub.kind) { d.rub = s.rub; *rid = sw->rub; }
    return d;
}

/* one end -> its slot entry (main thread): the brush file if any and good
 * (its ink kind none: no preview), else the disc of the line's kind */
static inkend ink_end(brush v, const char *id)
{
    if (id[0]) {
        inkbh *h = bh_get(id, 0);
        if (h && epdb_kind(h->b) != NB_GRAIN) return epdb_kind(h->b) == NB_NONE ? (inkend){ 0 } : (inkend){ h, v.wmin, v.wmax, v.exp };
    }
    if (v.kind == BR_PEN || v.kind == BR_ERASE) return (inkend){ &ink_disc_h[v.kind == BR_ERASE], v.wmin, v.wmax, v.exp };
    return (inkend){ 0 };
}
static int inkend_eq(inkend a, inkend b) { return a.h == b.h && a.dmin == b.dmin && a.dmax == b.dmax && a.exp == b.exp && a.gate == b.gate && a.g == b.g && a.gx == b.gx && a.gy == b.gy; }

/* does a rect ink: the app's own areas and regions (S 1/2), per-app ones with ink=on */
static int ink_rect_inks(const ia_rect *r, void *data)
{
    (void)data;
    return r->sdk || profile_for(r->app)->ink;
}

static void ink_rebuild(void)
{
    if (!ink_areas) return;
    ink_init();
    int nb = !__atomic_load_n(&ink_cur, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&ink_hz, __ATOMIC_SEQ_CST) == nb + 1) sched_yield();   /* (ns: one slot read) */
    uint8_t *m = ink_mask[nb];
    inkslot *sl = ink_slot[nb];
    for (int k = 1; k < ink_ns[nb]; k++) { end_drop(&sl[k].tip); end_drop(&sl[k].rub); }
    memset(m, 0, sizeof ink_mask[0]);
    int cells = 0, ns = 1;
    ia_owners(&ink_blk, ink_own[nb], INK_CW, INK_CH, ink_rect_inks, NULL);
    memcpy(ink_okey[nb], ink_blk.key, sizeof ink_okey[nb]);
    for (int i = 0; i < ink_blk.n; i++) {
        const ia_rect *ir = &ink_blk.r[i];
        if (ir->vis || !ink_rect_inks(ir, NULL)) continue;
        const char *tid, *rid;
        inkbrush br = ink_brush_for(ir->br, ir->app, &tid, &rid);
        inkslot e = { ink_end(br.tip, tid), ink_end(br.rub, rid) };
        if (ir->br > 0 && ir->br <= INK_MAXB && ink_b[ir->br].grain[0]) {
            const swbrush *sw = &ink_b[ir->br];
            inkbh *g = bh_get(sw->grain, 1);
            if (g && epdb_kind(g->b) == NB_GRAIN) {
                if (e.tip.h) e.tip.g = g, e.tip.gx = sw->gx, e.tip.gy = sw->gy, ink_acc_need(e.tip.h->b);
                if (e.rub.h) e.rub.g = g, e.rub.gx = sw->gx, e.rub.gy = sw->gy, ink_acc_need(e.rub.h->b);
            }
        }
        if (ir->sdk) e.tip.gate = e.rub.gate = INK_START_SDK;   /* (an app's canvas: no buttons) */
        int k = 1;
        while (k < ns && !(inkend_eq(sl[k].tip, e.tip) && inkend_eq(sl[k].rub, e.rub))) k++;
        if (k == ns) {
            if (ns == 256) k = 1;       /* (never: <= INK_MAXR rects, 255 slots) */
            else { sl[ns++] = e; end_hold(&e.tip); end_hold(&e.rub); }
        }
        box b = ir->b;
        vlog("  ink %s %d,%d %dx%d %s owner %d brush %d: %s %.1f-%.1f^%.2f eraser %s %.1f-%.1f^%.2f\n",
             ir->sdk == 2 ? "region" : ir->sdk ? "sdk" : "app", b.x0, b.y0, b.x1 - b.x0, b.y1 - b.y0, ir->app, ir->own, k, sl[k].tip.h ? sl[k].tip.h->id : "none",
             sl[k].tip.dmin, sl[k].tip.dmax, sl[k].tip.exp, sl[k].rub.h ? sl[k].rub.h->id : "none",
             sl[k].rub.dmin, sl[k].rub.dmax, sl[k].rub.exp);
        cells += ia_fill(m, INK_CW, INK_CH, b, (uint8_t)k);
    }
    ink_ns[nb] = ns;
    __atomic_store_n(&ink_cur, nb, __ATOMIC_SEQ_CST);
    bh_sweep();
    vlog("ink areas: %d rects, %d owners, %d cells, %d brushes\n", ink_blk.n, ink_blk.no, cells, ns - 1);
}

/* the pen thread's look at the current masks, inside the hazard (see ink_slot) */
static int ink_hold(void)
{
    int c;
    do {
        c = __atomic_load_n(&ink_cur, __ATOMIC_SEQ_CST);
        __atomic_store_n(&ink_hz, c + 1, __ATOMIC_SEQ_CST);
    } while (__atomic_load_n(&ink_cur, __ATOMIC_SEQ_CST) != c);
    return c;
}
static void ink_release(void) { __atomic_store_n(&ink_hz, 0, __ATOMIC_RELEASE); }

/* a contact's first report at portrait (px,py): does its stroke ink, and whose is it
 * (epd-inkarea.h: the start decides)? *e: the brush there for that end of the pen,
 * with refs the caller drops (end_drop) */
static int ink_start(int px, int py, int rubber, inkend *e, ia_owner *ow)
{
    *e = (inkend){ 0 };
    *ow = (ia_owner){ 0, 1 };
    if (ink_mode == 0) return 0;
    if (!ink_areas) {                   /* X: the active window's app, the default disc */
        if (!rubber) *e = (inkend){ &ink_disc_h[0], BRUSH_DEFAULT.tip.wmin, BRUSH_DEFAULT.tip.wmax, BRUSH_DEFAULT.tip.exp };
        return ink_window;
    }
    long o = ia_cell(px, py, INK_CW, INK_CH);
    if (o < 0) return 0;
    int c = ink_hold();
    int k = ink_mask[c][o], in = ia_start((uint8_t)k, ink_own[c][o], ink_okey[c], ow);
    if (in) {
        *e = rubber ? ink_slot[c][k].rub : ink_slot[c][k].tip;
        end_hold(e);
    }
    ink_release();
    return in;
}

/* a later report of a contact whose stroke inks: still on its owner's part of the panel? */
static int ink_cont(int px, int py, const ia_owner *ow)
{
    if (ink_mode == 0) return 0;
    if (!ink_areas) return ink_window;
    long o = ia_cell(px, py, INK_CW, INK_CH);
    if (o < 0) return 0;
    int c = ink_hold();
    int in = ia_cont(ink_mask[c][o], ink_own[c][o], ink_okey[c], ow);
    ink_release();
    return in;
}

/* an "ink ..." line from sway */
static void ink_line_cmd(const char *l)
{
    if (!strcmp(l, "ink begin")) { ink_nn = 0; ia_begin(&ink_nblk); memset(ink_nb, 0, sizeof ink_nb); return; }
    if (!strcmp(l, "ink end")) {
        if (ink_nn < 0) return;         /* its begin was lost: keep the areas in force */
        ink_blk = ink_nblk;
        memcpy(ink_b, ink_nb, sizeof ink_b);
        ink_nn = -1; ink_areas = 1;
        ink_rebuild();                  /* (brush files are read here, main thread) */
        return;
    }
    if (ink_nn < 0) return;
    if (!strncmp(l, "ink brush ", 10)) {
        int k, tk, rk, n = 0;
        float t0, t1, te, r0, r1, re;
        if (sscanf(l, "ink brush %d %d %f %f %f %d %f %f %f%n", &k, &tk, &t0, &t1, &te, &rk, &r0, &r1, &re, &n) == 9 &&
            k > 0 && k <= INK_MAXB) {
            swbrush *sb = &ink_nb[k];
            *sb = (swbrush){ { { (uint8_t)(tk & 3), t0, t1, te }, { (uint8_t)(rk & 3), r0, r1, re } }, .tip = "" };
            /* v3: [tip=<id>] [rub=<id>], v6: [grain=<id>,<ox>,<oy>] (anything else: ignored) */
            for (const char *t = l + n; *t; ) {
                while (*t == ' ') t++;
                size_t len = strcspn(t, " ");
                char gid[17];
                int gx, gy, ge = 0;
                if (sscanf(t, "grain=%16[0-9a-f],%d,%d%n", gid, &gx, &gy, &ge) == 3 && (size_t)ge == len && brush_id_ok(gid) &&
                    gx >= 0 && gy >= 0 && gx < NB_MAXGRAIN && gy < NB_MAXGRAIN) {
                    memcpy(sb->grain, gid, 17);
                    sb->gx = gx; sb->gy = gy;
                }
                char *dst = !strncmp(t, "tip=", 4) ? sb->tip : !strncmp(t, "rub=", 4) ? sb->rub : NULL;
                if (dst && len == 20) {
                    memcpy(dst, t + 4, 16);
                    dst[16] = 0;
                    if (!brush_id_ok(dst)) { vlog("ink brush %d: bad id %.20s\n", k, t); dst[0] = 0; }
                }
                t += len;
            }
        }
        return;
    }
    ia_line(&ink_nblk, l, (box){ 0, 0, PH, PW });
}

#endif
static const profile *wl_profile_at(box r, box *win)
{
    int x = (r.x0 + r.x1) / 2, y = (r.y0 + r.y1) / 2;
    *win = (box){ 0, 0, PH, PW };
    for (int i = nshell - 1; i >= 0; i--)    /* the shell is above every app (what it owns: shell_owns) */
        if (x >= shellr[i].x0 && x < shellr[i].x1 && y >= shellr[i].y0 && y < shellr[i].y1 && shell_owns(r, shellr[i])) {
            *win = shellr[i];
            return &shellprof;
        }
    for (int i = nwlapp - 1; i >= 0; i--)
        if (x >= wlapp[i].b.x0 && x < wlapp[i].b.x1 && y >= wlapp[i].b.y0 && y < wlapp[i].b.y1) {
            *win = wlapp[i].b;
            return profile_for(wlapp[i].cls);
        }
    /* the bar (glassine-shell-wl): its own window */
    if (!box_empty(wl_area) && y < wl_area.y0) { *win = (box){ 0, 0, PH, wl_area.y0 }; return &shellprof; }
    return &defprof;
}

/* the app under r replaces whole pages (pages=), and page_turn=melt shows them at once */
static int pages_at(box r)
{
    box win;
    return pol.page_melt && wl_profile_at(r, &win)->pages > 0;
}

/* finger on the touchscreen (the adapter's, epd.conf touch=): its reports go to the motion estimate
 * (epd-motion, one layer for "is the screen moving"; replaced the
 * TOUCH_MOVE gate, 37 px of travel before a burst counted as a gesture). The
 * "touch" profile applies to GESTURES only (epd-motion: the finger moved
 * MO_SLOP, a second finger, or the content shifted under a finger) while down
 * and MO_HOLD_MS after. A tap (button, KOReader page turn) is not a gesture:
 * its repaint follows the app's normal mode (touch=fast on taps made
 * every page turn a dithered DU). */
static int touch_fd = -1, touch_down;
static motion mo;
static int touch_xmax = 1, touch_ymax = 1;
/* the first finger's position for epd-motion, in screen heights: touch x is
 * taken as the short side (1404/1872 of a height) — a rotated panel misjudges
 * by <= 4/3 */
static int touch_slot, tv_nx = -1, tv_ny = -1;
/* the touchscreen: "Glassine Touch" (glassine-touchd's clone; the raw device is grabbed by
 * it and silent) if it exists, else the raw one the adapter names (touch=). touch_recheck opens
 * it again when it went away or the clone appeared later. */
static int touch_is_clone;
static int64_t touch_checked;
static void vlog(const char *fmt, ...);
static void touch_open(void)
{
    int best = -1, clone = 0;
    DIR *d = opendir("/dev/input");
    struct dirent *e;
    while (d && (e = readdir(d)) && !clone) {
        if (strncmp(e->d_name, "event", 5)) continue;
        char path[300], name[128] = "";
        snprintf(path, sizeof path, "/dev/input/%s", e->d_name);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        ioctl(fd, EVIOCGNAME(sizeof name), name);
        int is_clone = !strcmp(name, "Glassine Touch");
        if (is_clone || (best < 0 && epd_adapter_touch(&adapter, name))) {
            if (best >= 0) close(best);
            best = fd;
            clone = is_clone;
        } else {
            close(fd);
        }
    }
    if (d) closedir(d);
    if (best < 0) return;
    /* the same device again (the raw one under sway, where glassine-touchd is off and
     * this ran every 3 s): keep the open one — a reopen dropped touch_down
     * mid-gesture, the next press was never seen, so the speed froze at its
     * value then and a fling's lift was lost (the step never promoted, 10-02) */
    struct stat sa, sb;
    if (touch_fd >= 0 && !fstat(touch_fd, &sa) && !fstat(best, &sb) && sa.st_rdev == sb.st_rdev) {
        close(best);
        touch_is_clone = clone;
        return;
    }
    struct input_absinfo a;
    if (ioctl(best, EVIOCGABS(ABS_MT_POSITION_X), &a) == 0 && a.maximum > 0) touch_xmax = a.maximum;
    if (ioctl(best, EVIOCGABS(ABS_MT_POSITION_Y), &a) == 0 && a.maximum > 0) touch_ymax = a.maximum;
    if (touch_fd >= 0) close(touch_fd);
    touch_fd = best;
    touch_is_clone = clone;
    unsigned long keys[KEY_CNT / (8 * sizeof(long)) + 1] = { 0 };   /* a finger already down */
    touch_down = ioctl(best, EVIOCGKEY(sizeof keys), keys) >= 0 &&
                 (keys[BTN_TOUCH / (8 * sizeof(long))] >> (BTN_TOUCH % (8 * sizeof(long)))) & 1;
    /* slot 0's current position from the kernel (EVIOCGABS keeps no value for
     * MT axes: they live per slot). A coordinate is only sent when it changes,
     * so starting at -1 lost a constant axis for good: opened mid-stroke (the
     * 3 s recheck vs scroll-inject's straight strokes), motion stayed "still"
     * for the whole run */
    tv_nx = tv_ny = -1; touch_slot = 0;
    struct { __u32 code; __s32 v[16]; } ms;
    ms.code = ABS_MT_POSITION_X;
    if (ioctl(best, EVIOCGMTSLOTS(sizeof ms), &ms) >= 0) tv_nx = ms.v[0];
    ms.code = ABS_MT_POSITION_Y;
    if (ioctl(best, EVIOCGMTSLOTS(sizeof ms), &ms) >= 0) tv_ny = ms.v[0];
    if (mo.down) mo_up(&mo, now_ms());          /* a finger already down is seen at its next report */
}
static void touch_recheck(void)
{
    if ((touch_fd >= 0 && touch_is_clone) || now_ms() - touch_checked < 3000) return;
    touch_checked = now_ms();
    touch_open();
}
static int touch_read(void)
{
    struct input_event ev[64];
    ssize_t k;
    int any = 0;
    while (touch_fd >= 0 && (k = read(touch_fd, ev, sizeof ev)) > 0)
        for (int i = 0; i < (int)(k / sizeof *ev); i++) {
            struct input_event *e = &ev[i];
            any = 1;
            if (e->type == EV_SYN && e->code == SYN_REPORT && touch_down && tv_nx >= 0 && tv_ny >= 0) {
                double x = (double)tv_nx / touch_xmax * 0.75, y = (double)tv_ny / touch_ymax;
                if (!mo.down) mo_down(&mo, now_ms(), x, y); else mo_move(&mo, now_ms(), x, y);
            }
            if (e->type == EV_ABS && e->code == ABS_MT_SLOT) touch_slot = e->value;
            if (e->type == EV_ABS && touch_slot == 0 && e->code == ABS_MT_POSITION_X) tv_nx = e->value;
            if (e->type == EV_ABS && touch_slot == 0 && e->code == ABS_MT_POSITION_Y) tv_ny = e->value;
            if (e->type == EV_KEY && e->code == BTN_TOUCH) {
                vlog("touch %s\n", e->value ? "down" : "up");
                /* no position reset here: the frame's positions came BEFORE this
                 * key (kernel and scroll-inject order), and evdev never resends
                 * an unchanged coordinate (slot state persists across
                 * contacts), so tv_nx/tv_ny already mirror the new finger. The
                 * reset made mo_down wait until both axes had changed again:
                 * never for scroll-inject's straight strokes, motion stayed
                 * "still" in every run */
                if (e->value) touch_slot = 0;
                pol_tap(&pol, now_ms(), e->value, touch_xmax > 0 ? tv_nx * pol.W / touch_xmax : 0, touch_ymax > 0 ? tv_ny * pol.H / touch_ymax : 0);
                if (touch_down && !e->value) mo_up(&mo, now_ms());
                touch_down = e->value;
            } else if (e->type == EV_ABS && e->code == ABS_MT_SLOT && e->value > 0 && touch_down) {
                mo_pinch(&mo, now_ms());                        /* 2nd finger: pinch */
            }
        }
    if (touch_fd >= 0 && k < 0 && errno != EAGAIN) {   /* gone: poll would spin */
        close(touch_fd);
        touch_fd = -1;
        touch_down = 0;
    }
    return any;
}
/* keyboards and mice under sway: without these epdd saw only the touchscreen,
 * the pen and the pointer's moves. A touchpad's two-finger scroll (wheel events, the cursor
 * still) and typing fell to quiet pacing (one read per quiet_ms, 5 s after the
 * last input) and their runs ended at idle_ms: a jerky scroll that "struggled
 * into motion" (ProtoArc XK01). Read-only, no grab, sway still gets
 * every event: any event here is input. act_recheck looks for new devices
 * every ACT_SCAN_MS (Bluetooth ones come and go). Touchscreens and pens have
 * their own readers (absolute + direct). */
#define ACT_MAX 8
#define ACT_SCAN_MS 3000
static int act_fd[ACT_MAX], act_n;
static dev_t act_dev[ACT_MAX];
static struct { dev_t dev; ino_t ino; } act_skip[32];  /* looked at, not wanted: never opened again (the inode:
                                                          * a node reused for a new device is a new one) */
static int act_nskip;
static int64_t act_checked = -100000;
#define BITS(n) ((n) / (8 * (int)sizeof(long)) + 1)
static int bit_set(const unsigned long *b, int n) { return (b[n / (8 * sizeof(long))] >> (n % (8 * sizeof(long)))) & 1; }
static int act_wanted(int fd, const char *name)
{
    unsigned long ev[BITS(EV_MAX)] = { 0 }, key[BITS(KEY_MAX)] = { 0 }, rel[BITS(REL_MAX)] = { 0 }, prop[BITS(INPUT_PROP_MAX)] = { 0 };
    if (!strcmp(name, "Glassine Touch") || epd_adapter_touch(&adapter, name)) return 0;
    if (ioctl(fd, EVIOCGBIT(0, sizeof ev), ev) < 0) return 0;
    ioctl(fd, EVIOCGPROP(sizeof prop), prop);
    if (bit_set(prop, INPUT_PROP_DIRECT)) return 0;         /* touchscreens, pens */
    if (bit_set(ev, EV_KEY) && ioctl(fd, EVIOCGBIT(EV_KEY, sizeof key), key) >= 0 &&
        bit_set(key, KEY_A) && bit_set(key, KEY_Z)) return 1;  /* a keyboard (not gpio-keys' power key; the
                                                                 * XK01's has an ABS_VOLUME axis too) */
    if (bit_set(ev, EV_REL) && ioctl(fd, EVIOCGBIT(EV_REL, sizeof rel), rel) >= 0 &&
        (bit_set(rel, REL_X) || bit_set(rel, REL_WHEEL))) return 1;     /* a mouse (the XK01's pad is one) */
    return bit_set(ev, EV_ABS) && bit_set(prop, INPUT_PROP_POINTER);   /* a touchpad */
}
static void act_close(int i)
{
    close(act_fd[i]);
    act_fd[i] = act_fd[act_n - 1];
    act_dev[i] = act_dev[act_n - 1];
    act_n--;
}
static void act_recheck(void)
{
    if (now_ms() - act_checked < ACT_SCAN_MS) return;
    act_checked = now_ms();
    DIR *d = opendir("/dev/input");
    struct dirent *e;
    while (d && (e = readdir(d)) && act_n < ACT_MAX) {
        if (strncmp(e->d_name, "event", 5)) continue;
        char path[300], name[128] = "";
        snprintf(path, sizeof path, "/dev/input/%s", e->d_name);
        struct stat st;
        if (stat(path, &st)) continue;
        int known = 0;
        for (int i = 0; i < act_n; i++) known |= act_dev[i] == st.st_rdev;
        for (int i = 0; i < act_nskip; i++) known |= act_skip[i].dev == st.st_rdev && act_skip[i].ino == st.st_ino;
        if (known) continue;
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        ioctl(fd, EVIOCGNAME(sizeof name), name);
        if (!act_wanted(fd, name)) {
            close(fd);
            if (act_nskip < (int)(sizeof act_skip / sizeof *act_skip))
                act_skip[act_nskip].dev = st.st_rdev, act_skip[act_nskip++].ino = st.st_ino;
            continue;
        }
        act_fd[act_n] = fd;
        act_dev[act_n++] = st.st_rdev;
        vlog("input: %s (%s)\n", name, e->d_name);
    }
    if (d) closedir(d);
}
/* any event from the keyboards and mice (a scan: a stat per device, an open
 * only for one not seen before) */
static int act_read(void)
{
    int any = 0, wheel_seen = 0;
    for (int i = 0; i < act_n; i++) {
        struct input_event ev[64];
        ssize_t k;
        while ((k = read(act_fd[i], ev, sizeof ev)) > 0) {
            any = 1;
            /* a wheel (the touchpad's two-finger scroll is one): the scroll's finger down */
            for (size_t j = 0; j < (size_t)k / sizeof *ev; j++)
                if (ev[j].type == EV_REL && (ev[j].code == REL_WHEEL || ev[j].code == REL_HWHEEL ||
                                             ev[j].code == REL_WHEEL_HI_RES || ev[j].code == REL_HWHEEL_HI_RES)) {
                    if (!wheel_seen) vlog("wheel\n");
                    wheel_seen = 1;
                }
        }
        if (k < 0 && errno != EAGAIN) { vlog("input: device gone\n"); act_close(i--); }   /* (unplugged: poll would spin) */
    }
    if (wheel_seen) pol_wheel(&pol, now_ms());
    return any;
}
/* the finger's speed the policy sees (pol_finger: its lift starts the fling
 * decay): 0 unless the motion estimate says moving and the finger moved in the
 * last MO_FRESH_MS */
static double finger_speed(void)
{
    int64_t t = now_ms();
    return mo_state(&mo, t, NULL) == MO_MOVING && mo.down && t - mo.fmoved < MO_FRESH_MS ? mo.fv : 0;
}

/* epd-motion's content evidence for a burst: did its largest changed area shift
 * against what the panel shows (shadow)? A frame row is one portrait column
 * (index = portrait y reversed), so a vertical scroll is a shift along it.
 * 12 columns of the area; under buf_mu (shadow). Returns whether it measured. */
#define SHIFT_COLS 12
static unsigned long shift_n;           /* stats: measurements, their time */
static double shift_ms;
static int measure_shift(const frame *fr, int nfr, const boxlist *ch, int *shift, double *score)
{
    *shift = 0; *score = 0;
    if (!ch->n) return 0;
    box c = ch->b[0];
    for (int i = 1; i < ch->n; i++) if (box_area(ch->b[i]) > box_area(c)) c = ch->b[i];
    const frame *f = NULL;
    for (int i = 0; i < nfr && !f; i++) if (fr[i].g && box_inside(c, fr[i].b)) f = &fr[i];
    int n = c.y1 - c.y0, w = c.x1 - c.x0;
    if (!f || n < 64 || w < 1) return 0;
    /* 4 neighbouring columns averaged (mo_avg4): the panel buffer holds a run's
     * dithered black/white */
    static uint8_t ob[SHIFT_COLS][PW_MAX], nb[SHIFT_COLS][PW_MAX];
    const uint8_t *o[SHIFT_COLS], *nw[SHIFT_COLS];
    if (w < 4) return 0;
    int k = w / 4 < SHIFT_COLS ? w / 4 : SHIFT_COLS, i0 = f->b.y1 - c.y1;
    for (int r = 0; r < k; r++) {
        int px = c.x0 + (2 * r + 1) * (w - 3) / (2 * k);
        mo_avg4(nb[r], f->g + (size_t)(px - f->b.x0) * f->s + i0, f->s, n);
        mo_avg4(ob[r], shadow + (size_t)px * PW + f->bx0 + i0, PW, n);
        o[r] = ob[r]; nw[r] = nb[r];
    }
    double t0 = tsec();
    *shift = mo_find_shift(o, nw, k, n, n / 2, score);
    shift_ms += (tsec() - t0) * 1e3;
    shift_n++;
    return 1;
}

/* Pen preview drawing (epd-brush.c, brushes v3): dabs into shadow
 * (the controller now believes them there; the app's rendering is compared
 * to that), dithered by the engine's ordered table (C_DITHER: blue noise,
 * bayer; dizzy's ordered stand-in is blue) so every pixel is black or white
 * for the DU. The pen thread keeps its own copy of the table. */
#ifdef EPDD_ENGINE
static uint8_t pen_dith[64][64];
static int pen_dith_pat = -1;
static void pen_dither(void)
{
    int pat = dither_pattern == EPD_DITHER_DIZZY ? EPD_DITHER_BLUE : dither_pattern;
    if (pat != pen_dith_pat) epd_dither_table(pen_dith, pen_dith_pat = pat);
}
/* (the falloff,: ink_halo=on|off (ctl,
 * default off). On: a dab's soft edge (< 50 % coverage) goes to halo_plane
 * first and reaches the panel <= INK_HALO_MS later as its own DU (the core
 * goes out at once). Pen thread: halo_pend (panel px) since halo_t. */
#define INK_HALO_MS 12                  /* ~one 85 Hz frame */
static int ink_halo;                    /* atomic; halo_plane is set before it turns on */
/* ink_grey=tone|on|off (ctl): a brush that epdb_greys() takes draws live in real greys (epd-greyink.h),
 * its pieces sent as EPD_UPD_GREYINK: with tone (the default) only one whose app gave a tone table
 * for it. Needs the engine */
enum { GREY_OFF, GREY_ON, GREY_TONE };
static int ink_grey = GREY_TONE;        /* atomic */
static uint8_t gi_grey[256];            /* darkness -> the grey written (epdb_target.greys); filled at the start */
static void ink_grey_init(void)         /* (main, before the pen thread) */
{
    for (int d = 0; d < 256; d++) gi_grey[d] = epd_gi_grey(d);
}
static void ink_grey_set(int on)        /* (main) */
{
    __atomic_store_n(&ink_grey, on, __ATOMIC_RELEASE);
    fprintf(stderr, "glassine-epdd-desktop: ink_grey=%s\n", on == GREY_TONE ? "tone" : on ? "on" : "off");
}
static int greys_wanted(const epd_brush *b, int grain)  /* (pen thread) */
{
    const int m = __atomic_load_n(&ink_grey, __ATOMIC_ACQUIRE);
    return m && (m == GREY_ON || epdb_toned(b)) && epdb_greys(b, grain);
}
static box grey_new;                    /* (pen thread) the grey pieces drawn since they were sent */
static uint8_t *halo_plane;             /* PW x PH, allocated once (main) */
static epdb_box halo_pend;
static double halo_t;
static void ink_halo_set(int on)         /* (main) */
{
    if (on && !halo_plane && !(halo_plane = calloc((size_t)PW * PH, 1))) on = 0;
    __atomic_store_n(&ink_halo, on, __ATOMIC_RELEASE);
    fprintf(stderr, "glassine-epdd-desktop: ink_halo=%s\n", on ? "on" : "off");
}
/* What each pixel got in the running stroke, for brushes that build up (epdb_target.acc): PW x PH,
 * made by main when the first such brush is selected. The pen thread zeroes what the last stroke
 * wrote before the next */
static uint16_t *ink_acc;               /* atomic */
static epdb_box ink_acc_box;            /* (pen thread) */
static void ink_acc_need(const epd_brush *b)     /* (main) */
{
    if (!epdb_builds(b) || ink_acc) return;
    uint16_t *a = calloc((size_t)PW * PH, sizeof *a);
    if (a) memset(a, 0, (size_t)PW * PH * sizeof *a);      /* (its pages now, not under the pen) */
    __atomic_store_n(&ink_acc, a, __ATOMIC_RELEASE);
}
static void ink_acc_clear(void)
{
    uint16_t *a = __atomic_load_n(&ink_acc, __ATOMIC_ACQUIRE);
    epdb_box b = ink_acc_box;
    if (a && b.x0 < b.x1)
        for (int y = b.y0; y < b.y1; y++) memset(a + (size_t)y * PW + b.x0, 0, (size_t)(b.x1 - b.x0) * sizeof *a);
    ink_acc_box = (epdb_box){ 0, 0, 0, 0 };
}
/* pen-thread time in epdb_segment ("stats"; under buf_mu) */
static struct { unsigned long n, halo_n; double us, max_us; } pst;

static epdb_target pen_target(int halo)
{
    return (epdb_target){ shadow, NULL, PW, PH, PW, halo ? halo_plane : NULL, &pen_dith[0][0], 64, 64 };
}
/* panel box -> portrait: panel (bx,by) = portrait (px = by, py = PW-1-bx) */
static box pbox(epdb_box w)
{
    if (w.x0 >= w.x1 || w.y0 >= w.y1) return (box){0};
    return box_clip((box){ w.y0, PW - w.x1, w.y1, PW - w.x0 }, (box){ 0, 0, PH, PW });
}
/* one segment of a stroke (buf_mu held); returns the portrait box written */
static box ink_seg(const inkend *e, epdb_stroke *st, const epdb_point *pt, int halo)
{
    epdb_target t = pen_target(halo);
    if (e->g && (t.grain = epdb_grain(e->g->b, &t.gsize))) { t.gx = e->gx; t.gy = e->gy; }
    int builds = t.grain && epdb_builds(e->h->b);
    if (builds) t.acc = __atomic_load_n(&ink_acc, __ATOMIC_ACQUIRE);
    if (eng && greys_wanted(e->h->b, t.grain != NULL))
        t.greys = gi_grey, t.thresh = NULL, t.halo = NULL, halo = 0;
    epdb_box hb = { 0, 0, 0, 0 };
    float x0 = st->lx, y0 = st->ly;
    double t0 = tsec();
    epdb_box w = epdb_segment(e->h->b, e->dmin, e->dmax, e->exp, st, pt, &t, &hb);
    if (builds) {       /* what the dabs can have reached: more than w, which is what turned black */
        float r = e->dmax * 1.5f + 2;
        epdb_box a = { (int)(fminf(x0, pt->x) - r), (int)(fminf(y0, pt->y) - r), (int)(fmaxf(x0, pt->x) + r) + 1, (int)(fmaxf(y0, pt->y) + r) + 1 };
        a.x0 = a.x0 < 0 ? 0 : a.x0; a.y0 = a.y0 < 0 ? 0 : a.y0; a.x1 = a.x1 > PW ? PW : a.x1; a.y1 = a.y1 > PH ? PH : a.y1;
        if (a.x0 < a.x1 && a.y0 < a.y1) {
            if (ink_acc_box.x0 >= ink_acc_box.x1) ink_acc_box = a;
            else {
                if (a.x0 < ink_acc_box.x0) ink_acc_box.x0 = a.x0;
                if (a.y0 < ink_acc_box.y0) ink_acc_box.y0 = a.y0;
                if (a.x1 > ink_acc_box.x1) ink_acc_box.x1 = a.x1;
                if (a.y1 > ink_acc_box.y1) ink_acc_box.y1 = a.y1;
            }
        }
    }
    double us = (tsec() - t0) * 1e6;
    pst.n++; pst.us += us;
    if (us > pst.max_us) pst.max_us = us;
    if (t.greys) { grey_new = box_union(grey_new, pbox(w)); w = (epdb_box){ 0, 0, 0, 0 }; }
    if (halo && hb.x0 < hb.x1 && hb.y0 < hb.y1) {
        if (halo_pend.x0 >= halo_pend.x1) { halo_pend = hb; halo_t = tsec(); }
        else {
            if (hb.x0 < halo_pend.x0) halo_pend.x0 = hb.x0;
            if (hb.y0 < halo_pend.y0) halo_pend.y0 = hb.y0;
            if (hb.x1 > halo_pend.x1) halo_pend.x1 = hb.x1;
            if (hb.y1 > halo_pend.y1) halo_pend.y1 = hb.y1;
        }
    }
    return pbox(w);
}

/* tilt raw -> degrees, -90..90. resolution: units per radian (hid-input);
 * without one the range is taken as +-60 degrees (assumption, unmeasured) */
static float tilt_deg(int v, int mn, int mx, int res)
{
    double c = mn < 0 ? 0 : (mn + mx) / 2.0;
    double d = res > 0 ? (v - c) / res * (180 / M_PI) : (v - c) / ((mx - mn) / 2.0) * 60;
    return (float)(d < -90 ? -90 : d > 90 ? 90 : d);
}

/* the drawn piece pauses (off the owner's part, a button): the next report that
 * inks starts a new piece there, no line across the gap */
static void pen_pause(struct pen *p)
{
    p->drawing = 0;
    p->sx = -1;
}

/* the contact ends (lift): its stroke's brush ref goes */
static int pen_end(struct pen *p)
{
    int had = p->br.h != NULL;
    end_drop(&p->br);
    p->br = (inkend){ 0 };
    p->own = p->drew = 0;
    pen_pause(p);
    return had;
}

/* read all pen events; draw; returns the portrait box inked (empty: none);
 * *dropped: a stroke let go of its brush (the main loop sweeps) */
static box pen_read(struct pen *p, int *lost, int *dropped)
{
    box acc = {0};
    struct input_event ev[64];
    for (;;) {
        ssize_t k = read(p->fd, ev, sizeof ev);
        if (k < 0) { if (errno == ENODEV) *lost = 1; break; }
        if (k == 0) break;
        for (int i = 0; i < (int)(k / sizeof *ev); i++) {
            struct input_event *e = &ev[i];
            if (e->type == EV_ABS) {
                if (e->code == ABS_X) p->x = e->value;
                else if (e->code == ABS_Y) p->y = e->value;
                else if (e->code == ABS_PRESSURE) p->p = e->value;
                else if (e->code == ABS_TILT_X) p->tx = e->value;
                else if (e->code == ABS_TILT_Y) p->ty = e->value;
            } else if (e->type == EV_KEY) {
                if (e->code == BTN_TOUCH) p->touch = e->value;
                else if (e->code == BTN_TOOL_PEN) p->tool_pen = e->value;
                else if (e->code == BTN_TOOL_RUBBER) p->rubber = e->value;
                else if (e->code == BTN_STYLUS || e->code == BTN_STYLUS2)
                    p->btn = e->value ? p->btn | (1 << (e->code - BTN_STYLUS)) : p->btn & ~(1 << (e->code - BTN_STYLUS));
            } else if (e->type == EV_SYN && e->code == SYN_REPORT) {
                /* pen (x,y) normalized -> panel buffer: same as the calibration
                 * matrix (portrait px = y, py = 1 - x) composed with the panel's rotation */
                float fx = (float)(p->x - p->minx) * (PW - 1) / (p->maxx - p->minx ? p->maxx - p->minx : 1);
                float fy = (float)(p->y - p->miny) * (PH - 1) / (p->maxy - p->miny ? p->maxy - p->miny : 1);
                if (p->flip) { fx = PW - 1 - fx; fy = PH - 1 - fy; }
                int bx = (int)fx, by = (int)fy;
                /* panel (bx,by) = portrait (px = by, py = PW-1-bx) */
                /* the stroke is decided where the pen lands, as the compositor routes it
                 * (epd-inkarea.h): whether it inks, whose it is, its brush (that app's, for
                 * that end of the pen); later reports ink on its owner's part only */
                if (!p->touch) { *dropped |= pen_end(p); continue; }
                if (!p->own) p->own = ink_start(by, PW - 1 - bx, p->rubber, &p->br, &p->ow) ? 1 : -1;
                if (p->own < 0 || p->btn || !ink_cont(by, PW - 1 - bx, &p->ow)) { pen_pause(p); continue; }
                /* the report in panel buffer px; tilt in the same frame (the
                 * pen's x/y axes are the buffer's; flip turns both) */
                epdb_point pt = { fx, fy, 1, 0, 0, 0, e->input_event_sec + e->input_event_usec / 1e6 };
                if (p->maxp > 0) pt.pressure = (float)p->p / p->maxp;
                if (pt.pressure < 0) pt.pressure = 0;
                if (pt.pressure > 1) pt.pressure = 1;
                if (p->has_tilt) {
                    pt.tilt_x = tilt_deg(p->tx, p->tmin[0], p->tmax[0], p->tres[0]);
                    pt.tilt_y = tilt_deg(p->ty, p->tmin[1], p->tmax[1], p->tres[1]);
                    if (p->flip) { pt.tilt_x = -pt.tilt_x; pt.tilt_y = -pt.tilt_y; }
                    pt.has_tilt = 1;
                }
                if (p->sx < 0) { p->sx = bx; p->sy = by; p->lx = bx; p->ly = by; p->sp = pt; }
                if (!p->br.h) continue;                  /* a brush without preview */
                /* the gate holds the stroke's first piece only: a piece after a gap goes on at once */
                if (!p->drawing && !p->drew && abs(bx - p->sx) + abs(by - p->sy) < (p->br.gate ? p->br.gate : INK_START_PX)) continue;
                int halo = __atomic_load_n(&ink_halo, __ATOMIC_ACQUIRE) && halo_plane;
                if (!p->drawing) {
                    pen_dither();
                    ink_acc_clear();
                    memset(&p->st, 0, sizeof p->st);
                    epdb_stroke_begin(&p->st, &p->sp, (uint32_t)(tsec() * 1e6) | 1);
                }
                pthread_mutex_lock(&buf_mu);
                acc = box_union(acc, ink_seg(&p->br, &p->st, &pt, halo));
                pthread_mutex_unlock(&buf_mu);
                p->drawing = p->drew = 1; p->lx = bx; p->ly = by;
                p->inked_ms = now_ms();
            }
        }
    }
    return acc;
}

/* the pending halo out as its own DU (pen thread) */
static box halo_flush(void)
{
    box pb = {0};
    if (halo_pend.x0 >= halo_pend.x1 || !halo_plane) return pb;
    pthread_mutex_lock(&buf_mu);
    epdb_target t = pen_target(1);
    epdb_box w = epdb_halo_flush(&t, halo_pend);
    pst.halo_n++;
    pthread_mutex_unlock(&buf_mu);
    halo_pend = (epdb_box){ 0, 0, 0, 0 };
    return pbox(w);
}

#endif
/* ---- pen thread ---------------------------------------------------------------
 * Pen events are read, drawn and submitted here, never behind the main loop (a
 * snapshot, a burst's commit, profile lookups). The main loop learns what was
 * inked afterwards (ink_new + a byte on pen_pipe) for the policy's cleanup. */
static volatile int pen_ok = 1;            /* main: the policy is awake */
static volatile int pen_inking;            /* drawing, or the hover hold (INK_HOVER_MS) */
static volatile int64_t pen_input_ms;      /* last pen activity (touch / hover) */
static boxlist ink_new;                    /* inked since the main loop looked; buf_mu */
/* inked while an action waits for a claim (see dfr): a waiting grab keeps
 * the boxes inked after it was queued as the pen drew them (seq: when, in
 * dfr's ids; a full list joins the last box); buf_mu */
#define DFR_INK 32
static struct { box b[DFR_INK]; unsigned seq[DFR_INK]; int n; } dfr_ink;
static int dfr_live;                       /* (atomic) actions wait: the pen notes its boxes */
static unsigned dfr_seq;                   /* (atomic) the last id queued */
#ifdef EPDD_ENGINE
static void ink_note(box b)                /* (buf_mu held) */
{
    list_add(&ink_new, b);
    if (!__atomic_load_n(&dfr_live, __ATOMIC_ACQUIRE)) return;
    unsigned q = __atomic_load_n(&dfr_seq, __ATOMIC_ACQUIRE);
    if (dfr_ink.n == DFR_INK) { dfr_ink.b[DFR_INK - 1] = box_union(dfr_ink.b[DFR_INK - 1], b); dfr_ink.seq[DFR_INK - 1] = q; return; }
    dfr_ink.b[dfr_ink.n] = b; dfr_ink.seq[dfr_ink.n++] = q;
}
#endif
static int pen_pipe[2] = { -1, -1 };

#ifdef EPDD_ENGINE
static void pen_notify(void)
{
    char c = 1;
    if (write(pen_pipe[1], &c, 1) < 0) { /* full: the main loop is awake anyway */ }
}
#endif

#ifdef EPDD_ENGINE
/* "penbench": a synthetic thick diagonal stroke through the pen thread's path
 * (draw, submit, report), one piece every 2.8 ms (the Wacom's ~360 reports/s),
 * 4 px apart (a fast stroke) — repeatable load for the "stats" counters. The
 * preview is cleaned up like real ink. */
static void *pen_bench(void *arg)
{
    (void)arg;
    struct sched_param sp = { .sched_priority = 40 };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    int x0 = 200, y0 = 200, x1 = 1600, y1 = 1200;
    int n = (int)(hypot(x1 - x0, y1 - y0) / 4);
    /* the disc brush, 6 px (the old r 3), through the same renderer path */
    inkend disc = { &ink_disc_h[0], 6, 6, 1 };
    epdb_stroke st = {0};
    epdb_point pt = { x0, y0, 1, 0, 0, 0, tsec() };
    pen_dither();
    epdb_stroke_begin(&st, &pt, 0x9e3779b9u);
    pen_inking = 1;
    for (int i = 1; i <= n; i++) {
        pt.x = x0 + (float)(x1 - x0) * i / n; pt.y = y0 + (float)(y1 - y0) * i / n; pt.t = tsec();
        pthread_mutex_lock(&buf_mu);
        box b = ink_seg(&disc, &st, &pt, 0);
        ink_send(b, 0);
        ink_note(b);
        pthread_mutex_unlock(&buf_mu);
        pen_notify();
        usleep(2800);
    }
    pen_inking = 0;
    pen_notify();
    fprintf(stderr, "glassine-epdd-desktop: penbench: %d pieces\n", n);
    return NULL;
}

static void *pen_thread(void *arg)
{
    (void)arg;
    /* below the stream thread (50): ink must not delay a frame, but beats
     * everything else */
    struct sched_param sp = { .sched_priority = 40 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) && verbose)
        fprintf(stderr, "glassine-epdd-desktop: no SCHED_FIFO for the pen thread\n");
    pen_scan();
    int64_t last_scan = now_ms();
    int was = 0;
    for (;;) {
        struct pollfd pf[MAXPEN];
        for (int i = 0; i < npens; i++) pf[i] = (struct pollfd){ pens[i].fd, POLLIN, 0 };
        int timeout = 5000;
        for (int i = 0; i < npens; i++)         /* a still hovering pen: the hold ends on its own */
            if (!pens[i].drawing && (pens[i].tool_pen || pens[i].touch)) {
                int64_t dt = pens[i].inked_ms + INK_HOVER_MS - now_ms();
                if (dt >= 0 && dt < timeout) timeout = (int)dt + 1;
            }
        if (halo_pend.x0 < halo_pend.x1) {      /* the halo's deadline */
            int dt = (int)ceil((halo_t - tsec()) * 1e3) + INK_HALO_MS;
            if (dt < timeout) timeout = dt < 0 ? 0 : dt;
        }
        poll(pf, npens, timeout);
        int inking = 0, inked = 0, lost = 0, dropped = 0, drawing = 0;
        for (int i = 0; i < npens && !lost; i++) {
            struct pen *p = &pens[i];
            box b = pen_read(p, &lost, &dropped);
            if (lost) break;
            if (!box_empty(b) && pen_ok) {
                pthread_mutex_lock(&buf_mu);
                ink_note(b);
                ink_send(b, 0);
                pthread_mutex_unlock(&buf_mu);
                inked = 1;
            }
            box g = grey_new;
            grey_new = (box){0};
            if (!box_empty(g) && pen_ok) {
                pthread_mutex_lock(&buf_mu);
                ink_note(g);
                ink_send(g, 1);
                pthread_mutex_unlock(&buf_mu);
                inked = 1;
            }
            drawing |= p->drawing;
            inking |= p->drawing || ((p->tool_pen || p->touch) && now_ms() - p->inked_ms < INK_HOVER_MS);
            /* hovering too: the link (and rails) come up before the tip lands, so
             * the stroke's first ink doesn't wait the ~75 ms link wake-up */
            if ((p->touch || p->tool_pen) && now_ms() - pen_input_ms >= 100) {   /* ~360 reports/s: not each */
                pen_input_ms = now_ms();
                if (pbe && eng_keepalive_ms > 0) pbe->ops->keepalive(pbe, eng_keepalive_ms);
            }
        }
        /* the halo after the core, once a frame old, or at the lift */
        if (halo_pend.x0 < halo_pend.x1 && (lost || !drawing || tsec() - halo_t >= INK_HALO_MS / 1e3)) {
            box hb = halo_flush();
            if (!box_empty(hb) && pen_ok) {
                pthread_mutex_lock(&buf_mu);
                ink_note(hb);
                ink_send(hb, 0);
                pthread_mutex_unlock(&buf_mu);
                inked = 1;
            }
        }
        /* pick up (un)plugged pen devices; never mid-stroke (state is reset) */
        if (lost || (!inking && now_ms() - last_scan > 5000)) {
            pen_scan();
            last_scan = now_ms();
            inking = 0;
        }
        pen_inking = inking;
        if (inked || dropped || inking != was) pen_notify();
        was = inking;
    }
    return NULL;
}

#endif
/* ---- sleep banner (glassine-powerd: "sleep" before suspend, "wake" after) ------
 * The panel keeps its image without power, so a suspended device looks awake:
 * a black bar with "SLEEPING" at the bottom says it is not (epd-glyphs.h). */
static box sleep_banner(int W, int H)
{
    const char *text = "SLEEPING";
    box bar = { 0, H - BAR_H, W, H };
    /* into shadow too: it is what the panel shows now (and the engine reads
     * shadow); "wake" re-reads the bar with all=1, which puts the screen back */
    for (int py = bar.y0; py < bar.y1; py++)
        for (int px = 0; px < W; px++) {
            size_t o = (size_t)px * PW + (PW - 1 - py);
            uint8_t g = epd_bar_ink(text, (int)strlen(text), 6, W, BAR_H, px, py - bar.y0) ? 255 : 0;
            shadow[o] = g;
        }
    return bar;
}

/* ---- sleep pill (design round 8): glassine-powerd renders it with glassine-sleep-pill
 * (the shell's theme, turned with the screen) before it sends "sleep"; drawn
 * over the page instead of the bar. PAM GRAYSCALE_ALPHA, premultiplied, with
 * its place as "# at X Y" (logical px). Older than PILL_MAX_AGE s: stale (the
 * renderer failed this time), the bar instead. */
#define PILL_PATH "/run/glassine-sleep-pill.pam"
#define PILL_MAX_AGE 60
static uint8_t *pill_px;                /* grey, alpha pairs */
static box pill_box;

static void pill_load(int W, int H)
{
    free(pill_px); pill_px = NULL; pill_box = (box){0};
    struct stat st;
    if (stat(PILL_PATH, &st) || time(NULL) - st.st_mtime > PILL_MAX_AGE) return;
    FILE *f = fopen(PILL_PATH, "rb");
    if (!f) return;
    char l[128];
    int w = 0, h = 0, x = -1, y = -1, depth = 0, ok = 0;
    if (fgets(l, sizeof l, f) && !strncmp(l, "P7", 2))
        while (fgets(l, sizeof l, f)) {
            if (!strncmp(l, "ENDHDR", 6)) { ok = 1; break; }
            sscanf(l, "WIDTH %d", &w); sscanf(l, "HEIGHT %d", &h); sscanf(l, "DEPTH %d", &depth);
            sscanf(l, "# at %d %d", &x, &y);
        }
    if (ok && depth == 2 && w > 0 && h > 0 && x >= 0 && y >= 0 && x + w <= W && y + h <= H &&
        (pill_px = malloc((size_t)w * h * 2)) && fread(pill_px, 2, (size_t)w * h, f) == (size_t)w * h)
        pill_box = (box){ x, y, x + w, y + h };
    else { free(pill_px); pill_px = NULL; fprintf(stderr, "glassine-epdd-desktop: %s unreadable: the bar instead\n", PILL_PATH); }
    fclose(f);
}

/* over the page in shadow, like sleep_banner */
static void pill_draw(void)
{
    box b = pill_box;
    int w = b.x1 - b.x0;
    for (int py = b.y0; py < b.y1; py++)
        for (int px = b.x0; px < b.x1; px++) {
            const uint8_t *s = pill_px + ((size_t)(py - b.y0) * w + (px - b.x0)) * 2;
            size_t o = (size_t)px * PW + (PW - 1 - py);
            uint8_t g = (uint8_t)(s[0] + (255 - s[1]) * shadow[o] / 255);
            shadow[o] = g;
        }
}

static void on_quit(int sig) { (void)sig; quit_sig = 1; }

/* engine: wait for the running updates, rails down, keep the levels */
static void eng_close(void)
{
    if (!pbe) return;
    pbe->ops->close(pbe);
    pbe = NULL;
#ifdef EPDD_ENGINE
    eng = NULL;
#endif
}

static int settling;                    /* see settle_hold */
static int64_t settle_t0, settle_dmg;

static void vlog(const char *fmt, ...)
{
    if (!verbose) return;
    fprintf(stderr, "%6lld ", (long long)(now_ms() % 1000000));    /* ms, for latency reading */
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
}

/* the refresher (epd-refresh.h) and what it goes by, the ghost score (epd-ghost.h): the main thread's, the score under
 * buf_mu (the shadow). refresh=off|moments|all, refresh_gap=MS, ghost_limit=N */
static epd_ghost ghost;
static refresher rf;
static int rf_why;                      /* what the next full GC16 is for */
static int ghost_limit = GH_LIMIT;
static struct { int64_t look; unsigned long notes; double ms, max; gh_debt d; } gst;
static void refresh_note(const action *a)
{
    if (!pbe) return;
    double t0 = tsec();
    int64_t now = now_ms();
    gh_box b = { PW - a->b.y1, a->b.x0, PW - a->b.y0, a->b.x1 };
    if (a->mode == M_SCREEN) b = (gh_box){ 0, 0, PW, PH };
    int kind = a->wf != WF_GC16 ? GH_FAST : (a->n & SEND_MELT) && SETTLE_MELTS ? GH_MELT :
               a->mode == M_PART ? GH_GC16 : GH_ALL;
    epd_ghost_note(&ghost, shadow, PW, b, kind, a->wf == WF_GC16 ? 0 : a->n);
    if (a->mode == M_SCREEN && a->wf == WF_GC16) {
        static const char *const why[] = { "asked for", "a moment", "a large change hides it", "a pause" };
        fprintf(stderr, "glassine-epdd-desktop: full refresh: %s (%lld s after the last, %d tiles worn, %d very, worst %d of %d)\n", why[rf_why],
                rf.last < 0 ? -1LL : (long long)(now - rf.last) / 1000, gst.d.worn, gst.d.very, gst.d.worst, ghost_limit);
        rf_done(&rf, rf_why, now);
        rf_why = RF_NONE;
        gst.d = (gh_debt){ 0, 0, 0 };
    } else if (kind != GH_FAST && now - gst.look >= 1000) {    /* (added up after a settle, not between a scroll's steps) */
        gst.look = now;
        gst.d = epd_ghost_debt(&ghost, ghost_limit);
        rf_debt(&rf, gst.d.worn, gst.d.very);
    }
    gst.notes++;
    t0 = (tsec() - t0) * 1e3;
    gst.ms += t0;
    if (t0 > gst.max) gst.max = t0;
}

/* one of the policy's decisions */
static void act_one(const action *a)
{
    switch (a->kind) {
    case A_SEND:     pthread_mutex_lock(&buf_mu);
                     send_sleep = pol.state == S_ASLEEP && a->mode == M_SCREEN;   /* ("sleep": the banner's full refresh) */
                     send(a->b, a->wf, a->mode, a->n);
                     send_sleep = 0;
                     refresh_note(a);
                     pthread_mutex_unlock(&buf_mu); break;
    case A_GRAB:
    case A_GRAB_ALL:
        if (a->kind == A_GRAB) grab(a->b, 0, NULL);
        else { boxlist ignore = {0}; grab(a->b, 1, &ignore); }
        break;
    case A_CUT:      pthread_mutex_lock(&buf_mu); set_cut(a->n); pthread_mutex_unlock(&buf_mu); break;
    case A_BANNER:   boost_set(0);           /* suspend follows: no clocks held up */
                     pthread_mutex_lock(&buf_mu);
                     if (pill_px) pill_draw(); else sleep_banner(pol.W, pol.H);
                     pthread_mutex_unlock(&buf_mu); break;
    }
}

/* ---- one content per area in flight (I10) -----------------------------------
 * The engine reads the content (shadow, its content plane) when an update
 * claims, not when it is sent. A grab commits a second content (the exact
 * greys) over an area: the popup paint (a dithered DU, the grab, a GC16), the
 * cleanups. Done while an update over that area has not claimed, that update
 * would show the grab's content (the DU: the greys' black and white only, the
 * card's fast first paint gone). So a grab over an area with an unclaimed
 * update waits for the claim (epd_stream_unclaimed), and with it every later
 * action whose area overlaps it, of its own list or a later one (the order of
 * contents per area). Everything else goes on: an action over other pixels
 * runs at once, even of the same list, and the
 * main loop holds back only the damage over a waiting action's area (see
 * dfr_split: only the part over it); bursts elsewhere start as usual. A
 * full-panel send (M_SCREEN) and the banner count as over everything. Cuts
 * (A_CUT) never wait: the engine reads the cut when an update claims (any
 * DU then), not when it is submitted, so a waiting DU gets the cut in force
 * at its claim, as any update that claims later. The pen thread's ink drawn
 * after a grab was queued (dfr_ink) is kept by that grab: its commit leaves
 * those boxes as the pen drew them (commit with C_ALL copies the values, so
 * the kept pixels are the pen's), while a grab queued after the ink (the ink
 * cleanup) replaces it as always. Costs no panel time: the GC16 behind the
 * grab could not start before the update anyway. A full queue, sleep or
 * DFR_MAX_MS of waiting run them all. */
#define DFR_MAX_MS 2000
#define DFR_MAX 96
struct dent {
    action a;
    unsigned list, id;      /* the action list it came in; its own id */
    int64_t t;              /* queued */
};
static struct {
    int n;
    struct dent e[DFR_MAX];
    unsigned lists, ids;
    unsigned long waits, forced, ms_sum, ms_max;    /* "stats" */
} dfr;

static int is_grab(const action *a) { return a->kind == A_GRAB || a->kind == A_GRAB_ALL; }
static int grab_busy(box b)
{
    if (!pbe || box_empty(b)) return 0;
    epd_area r = { PW - b.y1, b.x0, b.y1 - b.y0, b.x1 - b.x0 };      /* portrait -> panel, as send */
    return pbe->ops->unclaimed(pbe, r);
}
static box dfr_box(const action *a)
{
    if (a->kind == A_BANNER || (a->kind == A_SEND && a->mode == M_SCREEN)) return (box){ 0, 0, PH, PW };
    return a->b;
}
static int dfr_meets(const struct dent *d, box b) { return !box_empty(box_clip(dfr_box(&d->a), b)); }
/* entry j (earlier, waiting) holds up entry i? Only over the same pixels
 * (the order per area); the list does not matter */
static int dfr_conflict(const struct dent *j, const struct dent *i)
{
    return dfr_meets(j, dfr_box(&i->a));
}
/* does a waiting action cover (part of) b? */
static int dfr_over(box b)
{
    for (int i = 0; i < dfr.n; i++) if (dfr_meets(&dfr.e[i], b)) return 1;
    return 0;
}
static int frame_kept(const frame *f, unsigned after)    /* (any to keep in f?) */
{
    for (int q = 0; q < dfr_ink.n; q++) if (dfr_ink.seq[q] >= after && !box_empty(box_clip(dfr_ink.b[q], f->b))) return 1;
    return 0;
}
/* the pen's ink inked after id `after` (dfr_ink): kept (f takes shadow's
 * pixels there, so the commit leaves them); buf_mu held */
static void frame_keep(frame *f, unsigned after)
{
    for (int q = 0; q < dfr_ink.n; q++) {
        if (dfr_ink.seq[q] < after) continue;
        box o = box_clip(dfr_ink.b[q], f->b);
        for (int px = o.x0; !box_empty(o) && px < o.x1; px++) {
            uint8_t *row = f->g + (size_t)(px - f->b.x0) * f->s;
            for (int py = o.y0; py < o.y1; py++) row[f->b.y1 - 1 - py] = shadow[(size_t)px * PW + (PW - 1 - py)];
        }
    }
}
static void act_waited(struct dent *d)
{
    const action *a = &d->a;
    if (is_grab(a)) {
        boxlist ignore = {0};
        grab_k(a->b, a->kind == A_GRAB_ALL, a->kind == A_GRAB_ALL ? &ignore : NULL, d->id);
        return;
    }
    act_one(a);
}

/* run what may run now, in order. force: ignore the claims of all, never the
 * order. Returns ms until it wants to look again, -1 = nothing waits */
static int dfr_step(int force)
{
    int64_t now = now_ms();
    for (int i = 0; i < dfr.n; i++) {
        struct dent *d = &dfr.e[i];
        int ok = 1;
        for (int j = 0; j < i && ok; j++) ok = !dfr_conflict(&dfr.e[j], d);
        if (!ok) continue;
        int64_t w = now - d->t;
        if (!force && is_grab(&d->a) && grab_busy(d->a.b)) {
            if (w < DFR_MAX_MS) continue;
            dfr.forced++;
            fprintf(stderr, "glassine-epdd-desktop: a grab waited %lld ms for the engine's claim: run now\n", (long long)w);
        }
        if (is_grab(&d->a) && w > 0) {
            dfr.ms_sum += (unsigned long)w;
            if ((unsigned long)w > dfr.ms_max) dfr.ms_max = (unsigned long)w;
            vlog("grab %d,%d-%d,%d after the claim: %lld ms\n", d->a.b.x0, d->a.b.y0, d->a.b.x1, d->a.b.y1, (long long)w);
        }
        struct dent c = *d;
        memmove(d, d + 1, (size_t)(dfr.n - i - 1) * sizeof *d);
        dfr.n--;
        i = -1;                 /* (from the start: what it held up may run now) */
        act_waited(&c);
    }
    if (!dfr.n) {
        pthread_mutex_lock(&buf_mu);
        __atomic_store_n(&dfr_live, 0, __ATOMIC_RELEASE);
        dfr_ink.n = 0;
        pthread_mutex_unlock(&buf_mu);
        return -1;
    }
    return 2;
}

/* one action of list L: a cut at once; anything else queued, then run if
 * nothing holds it up (the usual case: at once) */
static void dfr_do(const action *a, unsigned L)
{
    if (a->kind == A_CUT) { act_one(a); return; }
    if (!dfr.n && !(is_grab(a) && grab_busy(a->b))) { act_one(a); return; }   /* (nothing waits) */
    if (dfr.n == DFR_MAX) { dfr.forced++; dfr_step(1); }
    if (!dfr.n) {
        dfr.waits++;
        pthread_mutex_lock(&buf_mu);
        dfr_ink.n = 0;
        __atomic_store_n(&dfr_live, 1, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&buf_mu);
    }
    unsigned id = ++dfr.ids;
    __atomic_store_n(&dfr_seq, id, __ATOMIC_RELEASE);
    dfr.e[dfr.n++] = (struct dent){ .a = *a, .list = L, .id = id, .t = now_ms() };
    dfr_step(0);
}

/* carry out the policy's decisions, in order (a grab over an unclaimed update: see dfr) */
static void run_actions(const actions *o)
{
    unsigned L = ++dfr.lists;
    for (int i = 0; i < o->n; i++) dfr_do(&o->a[i], L);
}

/* the main loop's damage: the part over a waiting action's area is held
 * back (into hold), the rest goes on (a box cut around it, up to four
 * pieces each; not merged again here, which would cover the area again;
 * more pieces than a list holds: the rest held whole) */
static void dfr_split(boxlist *pend, boxlist *hold)
{
    if (!dfr.n || !pend->n) return;
    box w[64];
    int nw = 0;
    for (int i = 0; i < pend->n; i++) w[nw++] = pend->b[i];
    pend->n = 0;
    while (nw) {
        box b = w[--nw];
        int hit = -1;
        for (int i = 0; i < dfr.n && hit < 0; i++) if (dfr_meets(&dfr.e[i], b)) hit = i;
        if (hit < 0) {
            if (pend->n < MAXBOX) pend->b[pend->n++] = b;
            else list_add(hold, b);
            continue;
        }
        box o = box_clip(dfr_box(&dfr.e[hit].a), b);
        list_add(hold, o);
        box pc[4] = { { b.x0, b.y0, b.x1, o.y0 }, { b.x0, o.y1, b.x1, b.y1 },       /* above, below (full width) */
                      { b.x0, o.y0, o.x0, o.y1 }, { o.x1, o.y0, b.x1, o.y1 } };     /* left, right */
        for (int k = 0; k < 4; k++) {
            if (box_empty(pc[k])) continue;
            if (nw < 64) w[nw++] = pc[k];
            else list_add(hold, pc[k]);
        }
    }
}

/* the dead band's true frames, here (not in the dispatch: the pen, a settle
 * wait): what in them differs from the panel goes to the policy, which cleans
 * it at the cleanup's usual time. A run's own GC16 may cover it all: then
 * nothing extra is sent. Asleep or paused nothing is read: wake and
 * resume compare the whole frame */
static void true_frames(boxlist *pend, int64_t *first_dmg, int64_t t)
{
    boxlist ch = {0};
    if (pol.state != S_PAUSED && pol.state != S_ASLEEP) {
        frame fr[MAXBOX];
        for (int i = 0; i < wl_true.n; i++) fr[i] = snap(wl_true.b[i]);
        pthread_mutex_lock(&buf_mu);
        for (int i = 0; i < wl_true.n; i++) if (fr[i].g) scan_job(&fr[i], 0, &ch);
        pthread_mutex_unlock(&buf_mu);
        for (int i = 0; i < wl_true.n; i++) fbuf_put(fr[i].g);
        true_changed += ch.n > 0;
        if (verbose) fprintf(stderr, "%6lld true frame: %d rects -> %d changed\n", (long long)(t % 1000000), wl_true.n, ch.n);
        if (!pol_true(&pol, &ch))
            for (int i = 0; i < ch.n; i++) {
                if (!pend->n) *first_dmg = t;
                list_add(pend, ch.b[i]);
            }
    }
    wl_true.n = 0;
}

/* the mouse pointer's own paint (see ptr_cb): where it was and where it is
 * now, read (with the stamp), scanned and painted as pol_pointer says. Only the newest place: a 125 Hz mouse is folded to what the
 * engine takes (the area free, PTR_MIN_MS apart). Returns ms until it wants
 * to look again (-1: nothing waits; the pen's end wakes the loop itself) */
static int ptr_step(int64_t now)
{
    box scr = { 0, 0, pol.W, pol.H };
    box nb = ptr_vis ? box_clip(ptr.b, scr) : (box){0};
    int same_box = !memcmp(&nb, &ptr_drawn.b, sizeof nb);
    if (ptr_vis == ptr_drawn.on && (!ptr_vis || (same_box && ptr.gen == ptr_drawn.gen))) return -1;
    if (pol.state == S_PAUSED || pol.state == S_ASLEEP || pen_inking) return -1;
    if (ptr_vis && ptr_drawn.on && same_box && now - ptr_drawn.t_img < PTR_IMG_MS)
        return (int)(PTR_IMG_MS - (now - ptr_drawn.t_img));     /* (an animated cursor: rate-limited) */
    if (now - ptr_drawn.t < PTR_MIN_MS) return (int)(PTR_MIN_MS - (now - ptr_drawn.t));
    boxlist u = {0};
    if (!box_empty(ptr_drawn.b)) list_add(&u, ptr_drawn.b);
    if (!box_empty(nb)) list_add(&u, nb);           /* (merged with the old place if near) */
    for (int i = 0; i < u.n; i++) {
        int w = eng_wait_box(u.b[i]);
        if (w > 0) return w;                        /* the engine is still on it: later, at the newest place */
        if (dfr_over(u.b[i])) return 2;             /* (an action waits there for a claim: after it) */
    }
    frame fr[2];
    boxlist ch = {0};
    for (int i = 0; i < u.n; i++) fr[i] = snap(u.b[i]);
    pthread_mutex_lock(&buf_mu);
    for (int i = 0; i < u.n; i++) if (fr[i].g) scan(&fr[i], 0, &ch);
    pthread_mutex_unlock(&buf_mu);
    if (ch.n) {
        actions out = {0};
        int how = pol_pointer(&pol, &ch, now, &out);
        cm_motion = 1;                              /* (it moves) */
        dz_prep(fr, u.n, how);
        pthread_mutex_lock(&buf_mu);
        for (int i = 0; i < u.n; i++) if (fr[i].g) commit(&fr[i], 0, how);
        cm_motion = 0;
        pthread_mutex_unlock(&buf_mu);
        dz_prep_drop();
        run_actions(&out);
        ptr_paints++;
    }
    for (int i = 0; i < u.n; i++) fbuf_put(fr[i].g);
    vlog("pointer %s %d,%d-%d,%d: %d changed, %lld ms\n", ptr_vis ? "at" : "gone", nb.x0, nb.y0, nb.x1, nb.y1, ch.n,
         (long long)(now_ms() - now));
    if (ptr.gen != ptr_drawn.gen || ptr_vis != ptr_drawn.on) ptr_drawn.t_img = now;
    ptr_drawn.on = ptr_vis; ptr_drawn.b = nb; ptr_drawn.gen = ptr.gen; ptr_drawn.t = now;
    return -1;
}

/* The settle (a new app window, "moment", "rotate"): reads wait until the apps
 * are done, so no half state is painted: until no damage came for
 * SETTLE_QUIET_MS, at most SETTLE_MAX_MS after it began; then one read. */
#define SETTLE_QUIET_MS 200
#define SETTLE_MAX_MS 1500
#define SETTLE_MIN_AREA (64 * 64)       /* smaller damage does not count as a repaint */
/* "rotate" (glassine-rotd, right before sway turns the output): the same hold, longer
 * (an app's resize can come 300+ ms after sway's first turned frame), and its
 * end is ONE full GC16 of the finished screen instead of a read: the panel
 * keeps the old picture until then (user the turn painted sway's
 * unresized frame, then the apps, then the full flash, sometimes before the
 * last app repaint) */
#define ROT_QUIET_MS 400
#define ROT_MAX_MS 2500
static int settle_rot;                  /* this hold is a rotation's */
static int settle_full;                 /* it ends in a full refresh (the refresher's moment) */
static int settle_quiet(void) { return settle_rot ? ROT_QUIET_MS : SETTLE_QUIET_MS; }
static int settle_max(void) { return settle_rot ? ROT_MAX_MS : SETTLE_MAX_MS; }

static int awake_now(void) { return pol.state != S_PAUSED && pol.state != S_ASLEEP; }
/* 1 while reads still wait; ends the wait when due */
static int settle_hold(int64_t now)
{
    if (!settling) return 0;
    if (now - settle_dmg >= settle_quiet() || now - settle_t0 >= settle_max()) {
        vlog("settled after %lld ms\n", (long long)(now - settle_t0));
        settling = 0;
        pol_settled(&pol, now);
        if (settle_rot) {               /* the turned screen, whole, in one flash */
            settle_rot = 0;
            pol.want_full = 1;
            fprintf(stderr, "glassine-epdd-desktop: rotate: settled after %lld ms\n", (long long)(now - settle_t0));
        } else if (settle_full && awake_now()) {    /* the new screen, whole, as the refresh */
            pol.want_full = 1;
            rf_why = RF_MOMENT;
        }
        settle_full = 0;
        return 0;
    }
    return 1;
}

/* the desktop as the refresher sees it */
static rf_view refresh_view(const boxlist *pd, int inking, int64_t now)
{
    long a = 0;
    for (int i = 0; i < pd->n; i++) a += box_area(pd->b[i]);
    int64_t in = pol.c.input_t > pol.c.ink_t ? pol.c.input_t : pol.c.ink_t;
    int moving = pol.c.touch.down || pol.c.drag || inking || now - pol.c.wheel_t < 1000 || now - pol.last_busy < 2000;
    return (rf_view){ .still = !moving && (pol.state == S_IDLE || (pol.state == S_CLEANUP && pd->n)), .waiting = pd->n > 0,
                      .change = (double)a / ((double)PW * PH), .quiet = now - in };
}

/* ms until the wait may end (-1: none) */
static int settle_timeout(int64_t now)
{
    if (!settling) return -1;
    int64_t a = settle_dmg + settle_quiet(), b = settle_t0 + settle_max(), dt = (a < b ? a : b) - now;
    return dt < 0 ? 0 : (int)dt;
}

/* the FIFO's window hints, sent by glassine-swayd (sway IPC window
 * events) and glassine-shell-wl (its popups). Portrait px, one per line:
 * win X Y W H a window appeared / went / moved: its area (pol_window)
 * moment WHAT        the person started, closed or switched something: a full refresh of the new screen (epd-refresh.h)
 * win new X Y W H a new app window: that, and reads wait for it to settle
 * popup X Y W H a popup mapped (pol_popup: a fast first paint)
 * popup gone X Y W H a popup unmapped (pol_popup_gone)
 * shell ID X Y W H a shell surface (bar, popup) mapped or moved: calm there
 * shell gone ID unmapped; shell reset: the shell (re)started, none mapped */
static int is_hint(const char *l)
{
    return !strncmp(l, "win ", 4) || !strncmp(l, "popup ", 6) || !strncmp(l, "shell ", 6) || !strncmp(l, "app", 3) || !strncmp(l, "active", 6) ||
           !strncmp(l, "ink ", 4) || !strncmp(l, "moment ", 7);
}

/* the hint lines of a FIFO read are handled here; the other lines stay in cmd
 * (in order) for the usual handling: one read may hold several writers' lines */
static ssize_t hint_cmd(char *cmd)
{
    int64_t t = now_ms();
    static char rest[4096];                  /* = the FIFO read buffer */
    char *save = NULL;
    rest[0] = 0;
    size_t rl = 0;
    for (char *l = strtok_r(cmd, "\n", &save); l; l = strtok_r(NULL, "\n", &save)) {
        int x, y, w, h, kind;
        if (!is_hint(l)) {
            if (rl < sizeof rest) rl += snprintf(rest + rl, sizeof rest - rl, "%s\n", l);
            continue;
        }
        int nc = 0;
        if (sscanf(l, "apps %d %d %d %d", &x, &y, &w, &h) == 4) {
            nwlapp = 0;
            wl_area = box_clip((box){ x, y, x + w, y + h }, (box){ 0, 0, PH, PW });
            continue;
        }
        if (sscanf(l, "app %d %d %d %d %n", &x, &y, &w, &h, &nc) == 4 && nc && nwlapp < MAXWL) {
            wlapp[nwlapp].b = box_clip((box){ x, y, x + w, y + h }, (box){ 0, 0, PH, PW });
            snprintf(wlapp[nwlapp].cls, sizeof wlapp[0].cls, "%s", l + nc);
            class_publish(wlapp[nwlapp].cls);
            nwlapp++;
            continue;
        }
        if (!strncmp(l, "ink ", 4)) {
#ifdef EPDD_ENGINE
            ink_line_cmd(l);
#endif
            continue;
        }
        if (!strncmp(l, "shell ", 6)) {         /* by the shell's surface id: a lost or turned "gone" can't strand a box */
            unsigned id;
            if (!strcmp(l, "shell reset")) nshell = 0;
            else if (sscanf(l, "shell gone %x", &id) == 1 || sscanf(l, "shell %x %d %d %d %d", &id, &x, &y, &w, &h) == 5) {
                for (int i = 0; i < nshell; i++)
                    if (shellid[i] == id) {
                        memmove(&shellr[i], &shellr[i + 1], (nshell - i - 1) * sizeof shellr[0]);
                        memmove(&shellid[i], &shellid[i + 1], (nshell - i - 1) * sizeof shellid[0]);
                        nshell--; break;
                    }
                if (strncmp(l, "shell gone", 10)) {
                    box b = box_clip((box){ x, y, x + w, y + h }, (box){ 0, 0, PH, PW });
                    if (nshell == MAXSHELL) vlog("hint shell %x: %d boxes, dropped\n", id, MAXSHELL);
                    else if (!box_empty(b)) { shellr[nshell] = b; shellid[nshell++] = id; }
                }
            }
            vlog("hint %s (%d shell boxes)\n", l, nshell);
            continue;
        }
        if (!strncmp(l, "active", 6)) {
            snprintf(wl_active, sizeof wl_active, "%s", l[6] == ' ' ? l + 7 : "");
            wl_check_active();
            continue;
        }
        if (!strncmp(l, "moment ", 7)) {
            if (awake_now() && !pen_inking && rf_moment(&rf, t)) {
                if (!settling) settle_t0 = t;
                settling = settle_full = 1; settle_dmg = t;
                vlog("hint %s: a full refresh once it has settled\n", l);
            } else vlog("hint %s: no refresh (the last one %lld ms ago)\n", l, (long long)(t - rf.last));
            continue;
        }
        if (sscanf(l, "win new %d %d %d %d", &x, &y, &w, &h) == 4) kind = 1;
        else if (sscanf(l, "win %d %d %d %d", &x, &y, &w, &h) == 4) kind = 0;
        else if (sscanf(l, "popup gone %d %d %d %d", &x, &y, &w, &h) == 4) kind = 3;
        else if (sscanf(l, "popup %d %d %d %d", &x, &y, &w, &h) == 4) kind = 2;
        else continue;
        box b = box_clip((box){ x, y, x + w, y + h }, (box){ 0, 0, PH, PW });    /* portrait */
        if (box_empty(b)) continue;
        if (kind <= 1) pol_window(&pol, b, t);
        else if (kind == 2) pol_popup(&pol, b, t);
        else pol_popup_gone(&pol, b, t);
        if (kind == 1 && !pen_inking) {
            settling = 1; settle_t0 = settle_dmg = t;
            vlog("window mapped (hint): settling\n");
        }
        vlog("hint %s %dx%d+%d+%d\n", kind == 0 ? "win" : kind == 1 ? "win new" : kind == 2 ? "popup" : "popup gone", w, h, x, y);
    }
    if (rl >= sizeof rest) rl = sizeof rest - 1;
    memcpy(cmd, rest, rl + 1);
    return (ssize_t)rl;
}

/* our own path (glassine-epdd-desktop, or glassine-epdd-desktop-wl under sway), read again from disk:
 * a freshly deployed binary takes over */
static void self_path(char *self, size_t n)
{
    ssize_t sn = readlink("/proc/self/exe", self, n - 1);
    if (sn > 0) {
        self[sn] = 0;
        char *del = strstr(self, " (deleted)");
        if (del && !del[10]) *del = 0;
    } else
        snprintf(self, n, "/usr/sbin/glassine-epdd-desktop");
}

/* a reexec tears the engine, the compositor and the socket down before the
 * exec: one that then fails leaves no engine behind (the
 * GlassineOS deployment: execv EACCES, the session restarted). So a child
 * execs the path first (GLASSINE_EPDD_EXECPROBE: main returns at once): 0 = it
 * runs, else the errno */
static char xself[256];
static int xerr_;
static int exec_probe(const char *self, char **argv)
{
    extern char **environ;
    static char *env[512];              /* (built here: the child of a threaded fork only execs) */
    int n = 0;
    for (char **e = environ; *e && n < 510; e++) env[n++] = *e;
    env[n++] = "GLASSINE_EPDD_EXECPROBE=1";
    env[n] = NULL;
    pid_t p = fork();
    if (p < 0) return errno;
    if (!p) {
        execve(self, argv, env);
        _exit(errno & 0x7f ? errno & 0x7f : 126);
    }
    int st = 0;
    while (waitpid(p, &st, 0) < 0 && errno == EINTR) {}
    return WIFEXITED(st) ? WEXITSTATUS(st) : EIO;
}

/* a failed exec's evidence (self is readlink(/proc/self/exe),
 * not the fixed path; does it differ, e.g. an overlay backing or a detached
 * mount's path?): both paths' access and stat, and the raw link */
static void exec_diag(const char *what, const char *self, int err)
{
    char raw[512];
    ssize_t rn = readlink("/proc/self/exe", raw, sizeof raw - 1);
    raw[rn > 0 ? rn : 0] = 0;
    fprintf(stderr, "glassine-epdd-desktop: %s: errno %d (%s); /proc/self/exe \"%s\" (%zd)\n", what, err, strerror(err), raw, rn);
    const char *ps[2] = { self, "/usr/sbin/glassine-epdd-desktop" };
    for (int i = 0; i < 2; i++) {
        struct stat sb;
        int a = access(ps[i], X_OK), ae = a ? errno : 0, s = stat(ps[i], &sb), se = s ? errno : 0;
        fprintf(stderr, "glassine-epdd-desktop: %s:   \"%s\" (%zu): access X_OK %s, stat %s dev %llx ino %llu mode %o\n", what, ps[i], strlen(ps[i]),
                a ? strerror(ae) : "ok", s ? strerror(se) : "ok", s ? 0ull : (unsigned long long)sb.st_dev,
                s ? 0ull : (unsigned long long)sb.st_ino, s ? 0u : (unsigned)sb.st_mode);
    }
}

#ifndef EPDD_ENGINE
/* the back end the device's settings name (backend=; none named: the first this build holds) */
#ifdef EPDD_BE_MXC
static epd_mxc be_mxc;
#endif
#ifdef EPDD_BE_SIM
static epd_sim be_sim;
#endif
/* What eink.conf can do on this panel, for Settings to hide the rest: a value
 * list per per-app key (an empty one: not here), and "@key=VALUE" per global it
 * reads, VALUE being what holds while eink.conf has no such line. Written before
 * eink.conf is read. The engine's build writes none: everything is there.
 * A global that is added to panel_settings' list belongs here too. */
#define CAPS "/run/glassine-epdd-desktop.caps"
static void caps_write(const char *name)
{
    static const char *const ahead[] = { "off", "run", "predict" };
    FILE *f = fopen(CAPS, "w");
    if (!f) return;
    fprintf(f, "backend=%s\nmode=auto,quality,fast\ntouch=auto,quality,fast\npages=on,off,N\nmotion=always\n"
               "busy=auto,on,off\ndither=blue,bayer,dizzy\nink=\nbrush=\neraser=\npaint=\ncurve=\n", name);
    fprintf(f, "@dither=%s\n@dither_pattern=%s\n@dizzy_reuse=%s\n@idle_ms=%d\n@debounce_ms=%d\n@debounce_osk=%d\n"
               "@settle=%s\n@grey=%s\n@pointer=%s\n@ahead=%s\n",
            pol.dither_runs ? "on" : "off", epd_dither_name(dither_pattern), dz_reuse ? "on" : "off", pol.idle_ms,
            pol.debounce_ms, pol.debounce_osk, be_ctrl.settle == CTRL_SETTLE_GREY4 ? "melt" : "gc16",
            grey_lum ? "luminance" : "luma", ptr_mode ? "on" : "off", ahead[wl_ahead]);
    /* (it only lengthens a boost: nothing without boost=N, which eink.conf can't set) */
    if (boost_ms > 0) fprintf(f, "@boost_run=%s\n", boost_run ? "on" : "off");
    fchmod(fileno(f), 0644);
    fclose(f);
}

static epd_backend *panel_open(void)
{
    epd_ctrl *c = NULL;
    const char *want = adapter.backend;
#ifdef EPDD_BE_MXC
    if (!*want || !strcmp(want, "mxc-epdc")) c = epd_mxc_init(&be_mxc);
#endif
#ifdef EPDD_BE_SIM
    if (!c && (!*want || !strcmp(want, "sim"))) {
        c = epd_sim_init(&be_sim, PW, PH);
        be_sim.real = 1;
    }
#endif
    if (!c) {
        fprintf(stderr, "glassine-epdd-desktop: %s: backend=%s is not in this build\n", EPD_ADAPTER_CONF, want);
        return NULL;
    }
    return epd_be_ctrl_open(&be_ctrl, c, PW, PH, adapter.rot == EPD_ROT_CW);
}
#endif

int main(int argc, char **argv)
{
#ifdef EPDD_ENGINE
    ink_grey_init();
#endif
    if (getenv("GLASSINE_EPDD_EXECPROBE")) return 0;     /* (exec_probe's child: the exec worked) */
    main_th = pthread_self();
    verbose = argc > 1 && !strcmp(argv[1], "-v");
    if (argc > 1 && !strcmp(argv[1], "-vv")) verbose = 2;
    /* the device (no file: the defaults, the Note Air's) */
    if (epd_adapter_load(&adapter, EPD_ADAPTER_CONF) && verbose)
        fprintf(stderr, "glassine-epdd-desktop: no %s: the adapter's defaults\n", EPD_ADAPTER_CONF);
#ifdef EPDD_ENGINE
    /* the engine is built for one panel: refuse another, with both sizes */
    if (adapter.width != EPD_W || adapter.height != EPD_H) {
        fprintf(stderr, "glassine-epdd-desktop: %s says the panel is %dx%d; the engine drives %dx%d only\n",
                EPD_ADAPTER_CONF, adapter.width, adapter.height, EPD_W, EPD_H);
        return 1;
    }
#else
    if (adapter.width < 1 || adapter.height < 1 || adapter.width > PW_MAX || adapter.height > PH_MAX || adapter.rot == EPD_ROT_NONE) {
        fprintf(stderr, "glassine-epdd-desktop: %s: a panel of %dx%d%s: up to %dx%d, rotation ccw or cw\n", EPD_ADAPTER_CONF,
                adapter.width, adapter.height, adapter.rot == EPD_ROT_NONE ? ", rotation=none" : "", PW_MAX, PH_MAX);
        return 1;
    }
    PW = adapter.width;
    PH = adapter.height;
#endif
    set_gamma(1.8);
    pol_init(&pol, PH, PW);
    rf_init(&rf);
    pol.page_melt = 1;                  /* page_turn=melt (the policy alone starts at gc16) */
#ifndef EPDD_ENGINE
    /* a panel with its own controller: a change goes to it at once, and the fastest black and white
     * mode over greys too (FR-004c). Set before GLASSINE_EPDD, eink.conf and the FIFO: they override */
    pol.debounce_ms = 0;
    pol.page_quiet = PAGE_QUIET_MS;     /* (a calm page's greys wait too: it drives an update to its end) */
    pol.page_whole = 1;
    be_ctrl.a2_any = 1;
#endif
    mo_init(&mo, PW);
    pol.log = vlog;
    if (getenv("GLASSINE_EPDD")) apply_cmd(getenv("GLASSINE_EPDD"));
    /* the frame source: sway's glassine-epd backend (see wl) */
    const char *srcv = getenv("GLASSINE_EPDD_SRC");
    if (srcv && strcmp(srcv, "wl"))
        fprintf(stderr, "glassine-epdd-desktop: GLASSINE_EPDD_SRC=%s: removed (only sway's frames, \"wl\"), ignored\n", srcv);
    if (getenv("GLASSINE_EPDD_NOCOMP"))
        fprintf(stderr, "glassine-epdd-desktop: GLASSINE_EPDD_NOCOMP: removed (there is no X compositor), ignored\n");
    int W = PH, H = PW;
    wlsrc = malloc((size_t)PW * PH);
    if (!wlsrc || !(wl = epd_wl_open(NULL, W, H, wl_rect, NULL))) return 1;
#ifdef EPDD_ENGINE
    epd_wl_set_dmabuf(wl, &wl_dma_ops, NULL);
#endif
    epd_wl_set_grey(wl, wl_grey);
    epd_wl_set_cursor(wl, ptr_cb, NULL);
    epd_wl_set_hint(wl, wl_hint, NULL);
    epd_wl_set_luts(wl, lut, lut_lum);
    band_push();
    wl_lazy_set(wl_lazy);
    memset(wlsrc, lut[255], (size_t)PW * PH);  /* until the first frame: white */
    wl_base = wlsrc;
    wl_st = PW;
#ifdef EPDD_ENGINE
    int fb = open("/dev/fb0", O_RDWR | O_CLOEXEC);
    {
        /* the userspace engine. hv=1: the panel driver raises the
         * MAX17135 rails for each burst of frames (GLASSINE_EPDD_HV=0: dry run) */
        const char *hv = getenv("GLASSINE_EPDD_HV");
        char wbf[256];
        epd_adapter_waveform(&adapter, wbf, sizeof wbf);        /* (env, epd.conf, the default) */
        const char *gpu = getenv("GLASSINE_EPDD_GPU");
        epd_stream_gpu = !gpu ? 0 : !strcmp(gpu, "check") ? 2 : !strcmp(gpu, "pad") ? 3 : atoi(gpu);
        {                               /* (the update job's env, before the workers start) */
            static const char *const ek[][2] = { { "GLASSINE_UPDATE_JOB", "update_job" }, { "GLASSINE_UPDATE_CPUS", "update_cpus" },
                                                 { "GLASSINE_UPDATE_RT", "update_rt" }, { "GLASSINE_WORKER_RT", "worker_rt" } };
            for (int i = 0; i < 4; i++) {
                const char *e = getenv(ek[i][0]);
                char c[128];
                if (e && *e) { snprintf(c, sizeof c, "%s=%s", ek[i][1], e); upd_parse(c); epd_knobs_ctl(c, NULL, NULL); }
            }
        }
        claim_state_conf();             /* (eink.conf's @claim_state=: before the engine opens) */
        eng = epd_stream_open(wbf, epd_adapter_celsius(&adapter, NULL), hv ? atoi(hv) : 1);
        if (!eng) { fprintf(stderr, "glassine-epdd-desktop: the engine did not open\n"); return 1; }
        pbe = epd_be_engine_bind(&be_engine, eng);
        pbe->ops->set_content(pbe, shadow, PW);     /* (every update's content: the committed grey) */
        pol.has_engine = (pbe->caps.features & EPD_CAP_CUT) != 0;     /* motion=adaptive: WF_DU4, A2 cuts */
        /* the engine knobs set before it existed (GLASSINE_EPDD) */
        epd_stream_set_matched(eng, eng_matched);
        epd_stream_set_matched_rule(eng, eng_matched_from, eng_matched_cap);
        epd_stream_set_nonblock(eng, eng_nonblock);
        epd_stream_set_heal(eng, eng_heal, eng_heal_from);
        epd_stream_set_heal_len(eng, eng_heal_len);
        epd_stream_set_model(eng, eng_model, eng_track);
        epd_stream_set_snap(eng, eng_snap);
        eng_temp_ms = now_ms();
        boost_set(0);                   /* a boost left by a crash / reexec */
        boosts = 0;
        if (getenv("GLASSINE_EPDD_REEXEC") && !epd_stream_load_levels(eng, ENG_LEVELS))
            fprintf(stderr, "glassine-epdd-desktop: engine: panel levels restored\n");
        fprintf(stderr, "glassine-epdd-desktop: userspace engine over DRM\n");
        /* no quiet pacing: an engine submit costs microseconds (GLASSINE_EPDD /
         * the FIFO can set it) */
        if (!getenv("GLASSINE_EPDD") || !strstr(getenv("GLASSINE_EPDD"), "quiet_ms=")) apply_cmd("quiet_ms=0");
        /* scrolls: fixed A2/2 with payback (user, the default);
         * eink.conf's "@" lines (glassine-settings) and GLASSINE_EPDD override it */
        if (!getenv("GLASSINE_EPDD") || !strstr(getenv("GLASSINE_EPDD"), "motion=")) apply_cmd("motion=adaptive mmin=a2_2 mmax=a2_2");
        drive_prof_apply();             /* (drive_prof= from GLASSINE_EPDD / eink.conf before the stream was open) */
        upd_apply();                    /* (update_job= from GLASSINE_EPDD / eink.conf / GLASSINE_UPDATE_*) */
        /* SIGTERM/SIGINT: finish the running updates and take the rails
         * down (a killed stream would leave them up until the driver's
         * watchdog); poll returns EINTR, the main loop exits */
        struct sigaction sa = { .sa_handler = on_quit };
        sigaction(SIGTERM, &sa, NULL);
        sigaction(SIGINT, &sa, NULL);
    }
#else
    int fb = -1;
    /* the panel: a controller, through its back end. It takes every update at once, so no quiet pacing */
    pbe = panel_open();
    if (!pbe) return 1;
    pbe->ops->set_content(pbe, shadow, PW);
    be_ctrl.hold = 1;                   /* (until sway's first frame: the start picture stays) */
    caps_write(pbe->caps.name);
    /* (two-step page turns: a fast black and white, the greys behind it) */
    pol.has_engine = 1;
    if (!getenv("GLASSINE_EPDD") || !strstr(getenv("GLASSINE_EPDD"), "quiet_ms=")) apply_cmd("quiet_ms=0");
    boost_set(0);
    boosts = 0;
    {
        struct sigaction sa = { .sa_handler = on_quit };
        sigaction(SIGTERM, &sa, NULL);
        sigaction(SIGINT, &sa, NULL);
    }
#endif
    actions out = {0};
    pol_recut(&pol, now_ms(), &out);
    run_actions(&out);
    /* root:<panel group> 0660 (video: epd-group.h): the desktop user's "Refresh screen" launcher
     * and sway write it as members of that group (like eink.conf); any other user can't. Made 0600 first so it
     * is never open wider than that; an older image's 0666 FIFO is narrowed too. No such
     * group: root only */
    {
        gid_t vg = epd_group(0);           /* (GLASSINE_EPD_GROUP, default video: epd-group.h) */
        mkfifo(CTL, 0600);
        if (chown(CTL, (uid_t)-1, vg)) perror(CTL);
        chmod(CTL, 0660);
        epd_prof_dir_make(EPD_PROF_DIR, vg);        /* (the CSVs and shots go there) */
    }
    int ctl = open(CTL, O_RDWR | O_NONBLOCK | O_CLOEXEC);

    /* one fbdev blank cycle at the start, where there is a /dev/fb0 */
    if (fb >= 0 && !getenv("GLASSINE_EPDD_REEXEC")) {    /* not on reexec: the unblank also resets the touch controller */
        ioctl(fb, FBIOBLANK, FB_BLANK_POWERDOWN);
        ioctl(fb, FBIOBLANK, FB_BLANK_UNBLANK);
    }

    unlink(CLASSES);
    load_profiles();
    epd_wl_ask_swayd();
    touch_open();
    int64_t pen_input_seen = 0;
#ifdef EPDD_ENGINE
    ink_init();
    pthread_t pen_th;
    if (pipe(pen_pipe) || fcntl(pen_pipe[0], F_SETFL, O_NONBLOCK) || fcntl(pen_pipe[1], F_SETFL, O_NONBLOCK) ||
        pthread_create(&pen_th, NULL, pen_thread, NULL)) {
        perror("glassine-epdd-desktop: pen thread");
        return 1;
    }
#endif

    boxlist pend = {0};                    /* damage not yet sent */
    boxlist tapd = {0};                    /* a debounce hold's damage near the tap: goes on at once */
    pol.whole = 1;                         /* sway hands over whole frames: no coalesce wait in runs */
    int64_t first_dmg = 0;
    double first_dmg_t = 0;             /* (drive_prof's end-to-end stamp; sway frames only) */
    fprintf(stderr, "glassine-epdd-desktop: running on %dx%d, ctl %s, frames from sway (glassine-epd)\n", W, H, CTL);
    main_tid = syscall(SYS_gettid);     /* (the threads made so far keep the default) */
    main_thread = pthread_self();
    main_sched_apply();

    for (;;) {
        if (pbe && pbe->ops->dispatch) {   /* finished updates, what waited for them, a retry */
            pthread_mutex_lock(&buf_mu);
            pbe->ops->dispatch(pbe, now_ms());
            pthread_mutex_unlock(&buf_mu);
        }
        if (wl && epd_wl_dispatch(wl)) {       /* sway's frames: already in wlsrc */
#ifndef EPDD_ENGINE
            be_ctrl.hold = 0;           /* (its first update is all of the panel) */
#endif
            for (int i = 0; i < wl_dmg.n; i++) {
                if (!pend.n) { first_dmg = now_ms(); first_dmg_t = tsec(); }
                list_add(&pend, wl_dmg.b[i]);
            }
            /* damage the app said what it is starts no hold; during one, it goes on at once.
             * Nor does a pages= app's: it draws a page once, whole */
            int all_said = wl_dmg.n > 0;
            for (int i = 0; i < wl_dmg.n; i++) all_said &= said_at(wl_dmg.b[i]) != 0 || pages_at(wl_dmg.b[i]);
            if (all_said) pol_damage_said(&pol, now_ms()); else pol_damage(&pol, now_ms());
            for (int i = 0; i < wl_dmg.n; i++) {
                box c;
                if (pol_debounce_clip(&pol, wl_dmg.b[i], now_ms(), &c)) list_add(&tapd, c);
                if (said_at(wl_dmg.b[i]) && pol_debounce_left(&pol, now_ms()) > 0) list_add(&tapd, box_clip(wl_dmg.b[i], said.b));
                /* the shell's own surfaces never wait: they have no transitions */
                if (pol_debounce_left(&pol, now_ms()) > 0)
                    for (int k = 0; k < nshell; k++) {
                        c = box_clip(wl_dmg.b[i], shellr[k]);
                        if (!box_empty(c)) list_add(&tapd, c);
                    }
            }
            if (settling) {
                long a = 0;
                for (int i = 0; i < wl_dmg.n; i++) a += box_area(wl_dmg.b[i]);
                if (a >= SETTLE_MIN_AREA) settle_dmg = now_ms();
            }
        }
        wl_dmg.n = 0;
        /* up to PIPE_BUF, so the window hints (several writers, atomic writes)
         * aren't cut in the middle of a line */
        char cmd[4096];
        ssize_t k = ctl >= 0 ? read(ctl, cmd, sizeof cmd - 1) : -1;
        if (k > 0) cmd[k] = 0;
        /* window hints first: they may share a read with other lines */
        if (k > 0) k = hint_cmd(cmd);
        if (k > 0 && (!strncmp(cmd, "drag ", 5) || !strncmp(cmd, "impostor ", 9))) {
            fprintf(stderr, "glassine-epdd-desktop: %.*s: removed (the X11 path is gone), ignored\n", (int)strcspn(cmd, " \n"), cmd);
            k = 0;
        }
        if (k > 0) {
            if (strstr(cmd, "verbose")) verbose = !verbose;
            if (strstr(cmd, "reload")) prof_mt.tv_sec = -2;
#ifdef EPDD_ENGINE
            const char *gv = strstr(cmd, "gpu=");
            if (gv) setenv("GLASSINE_EPDD_GPU", !strncmp(gv + 4, "on", 2) ? "1" : !strncmp(gv + 4, "check", 5) ? "2" :
                                           !strncmp(gv + 4, "pad", 3) ? "3" : "0", 1);
            const char *dv = strstr(cmd, "dry=");
            if (dv) setenv("GLASSINE_EPDD_HV", !strncmp(dv + 4, "on", 2) ? "0" : "1", 1);
            if (dv && eng) epd_stream_set_hv(eng, strncmp(dv + 4, "on", 2) != 0);  /* live, no reexec */
            /* bench=start: glassine-epd-bench takes this process over (an exec as for
             * reexec), drives its test and execs us back (glassine-epd-bench.c) */
            const char *bench = NULL;
            if (strstr(cmd, "bench=start")) bench = eng ? "/usr/sbin/glassine-epd-bench" : NULL;
            if (strstr(cmd, "bench=start") && !bench) fprintf(stderr, "glassine-epdd-desktop: bench: the userspace engine only\n");
            /* epdlab=start: glassine-epdlab takes this process over, the same way */
            const char *epdlab = NULL;
            if (strstr(cmd, "epdlab=start")) epdlab = eng ? "/usr/sbin/glassine-epdlab" : NULL;
            if (strstr(cmd, "epdlab=start") && !epdlab) fprintf(stderr, "glassine-epdd-desktop: epdlab: the userspace engine only\n");
            if (epdlab && !bench) { bench = epdlab; }
            if ((strstr(cmd, "reexec") || gv || bench) && eng && epd_stream_gpu_dead(eng)) {
                fprintf(stderr, "glassine-epdd-desktop: no reexec: the GPU hung and is abandoned (until its frame finishes, else reboot)\n");
                gv = NULL; bench = NULL;
            } else if (bench && access(bench, X_OK)) {
                fprintf(stderr, "glassine-epdd-desktop: bench: %s: %s\n", bench, strerror(errno));
            } else if ((strstr(cmd, "reexec") || gv || bench) &&
                       (self_path(xself, sizeof xself), (xerr_ = exec_probe(xself, argv)) != 0)) {
                fprintf(stderr, "glassine-epdd-desktop: no reexec: %s does not exec (%s): this one keeps running\n", xself, strerror(xerr_));
                exec_diag("reexec probe (a forked child)", xself, xerr_);
            } else if (strstr(cmd, "reexec") || gv || bench) {
                /* replace the binary in place: same PID, so glassine-session (which
                 * ends the desktop when epdd exits) keeps running */
                fprintf(stderr, "glassine-epdd-desktop: reexec \"%s\" (the probe ran it)\n", xself);
                setenv("GLASSINE_EPDD_REEXEC", "1", 1);
                live_export();
                eng_close();
                epd_wl_close(wl);               /* the socket: sway's backend reconnects */
                wl = NULL;
                char *self = xself;             /* (self_path, probed above) */
                if (bench) {                      /* glassine-epd-bench / glassine-epdlab serve SELF ARGS...: it execs SELF ARGS... back */
                    static char *la[64];
                    int n = 0;
                    la[n++] = epdlab ? "glassine-epdlab" : "glassine-epd-bench"; la[n++] = "serve"; la[n++] = self;
                    for (int i = 1; argv[i] && n < 63; i++) la[n++] = argv[i];
                    la[n] = NULL;
                    fprintf(stderr, "glassine-epdd-desktop: bench: handing over to %s\n", bench);
                    execv(bench, la);
                    perror("glassine-epdd-desktop: bench");    /* (then back in as a plain reexec) */
                }
                execv(self, argv);
                exec_diag("reexec (the main process, after the probe passed)", self, errno);
                if (!(wl = epd_wl_open(NULL, W, H, wl_rect, NULL))) return 1;
            #ifdef EPDD_ENGINE
    epd_wl_set_dmabuf(wl, &wl_dma_ops, NULL);
#endif
                epd_wl_set_grey(wl, wl_grey);
                if (wl) epd_wl_set_hint(wl, wl_hint, NULL);
                if (wl) epd_wl_set_luts(wl, lut, lut_lum);
                band_push();
                if (wl) wl_lazy_set(wl_lazy);
            }
#endif
            const char *tv = strstr(cmd, "temp=");
            if (tv) {
                temp_override = !strncmp(tv + 5, "auto", 4) ? -100 : atoi(tv + 5);
                eng_temp_ms = 0;                /* the next update reads it */
                fprintf(stderr, "glassine-epdd-desktop: waveform temperature %s\n", temp_override > -100 ? tv + 5 : "from the adapter");
            }
            if (strstr(cmd, "state")) {
                const char *why = pbe && pbe->ops->failed ? pbe->ops->failed(pbe) : NULL;
                fprintf(stderr, "glassine-epdd-desktop: state %s%s%s\n", state_name(pol.state), why ? ", the panel failed: " : "", why ? why : "");
            }
#ifdef EPDD_ENGINE
            if (strstr(cmd, "sfnow") && eng) {  /* the model's shortfall right now, nothing reset (poll it during a scroll) */
                double sfm; long sfo;
                epd_stream_shortfall(eng, 3, &sfm, &sfo);
                fprintf(stderr, "%6lld sfnow %s %.2f screens/s mean %.3f frames, %ld px >= 3 short\n", (long long)(now_ms() % 1000000),
                        state_name(pol.state), exp(pol.m_mu), sfm, sfo);
            }
            if (strstr(cmd, "mark")) fprintf(stderr, "%6lld mark\n", (long long)(now_ms() % 1000000));   /* latency tests: a t0 in this log's clock */
            if (strstr(cmd, "penbench")) {
                pthread_t th;
                if (!pthread_create(&th, NULL, pen_bench, NULL)) pthread_detach(th);
            }
            if (strstr(cmd, "refresh=off")) rf.mode = RF_OFF;
            if (strstr(cmd, "refresh=moments")) rf.mode = RF_MOMENTS;
            if (strstr(cmd, "refresh=all")) rf.mode = RF_ALL;
            { const char *rg = strstr(cmd, "refresh_gap="); if (rg && atoi(rg + 12) >= 0) rf.gap = atoi(rg + 12); }
            { const char *gl = strstr(cmd, "ghost_limit="); if (gl && atoi(gl + 12) > 0) ghost_limit = atoi(gl + 12); }
            if (strstr(cmd, "stats")) {
                fprintf(stderr, "glassine-epdd-desktop: full refreshes: %lu at a moment, %lu hidden in a change, %lu in a pause, %lu asked for (refresh=%s refresh_gap=%d); "
                        "score: %lu updates, %.2f ms each (max %.2f), %d tiles worn, %d very, worst %d of %d\n", rf.n[RF_MOMENT], rf.n[RF_HIDDEN], rf.n[RF_PAUSE], rf.n[RF_NONE],
                        rf.mode == RF_ALL ? "all" : rf.mode == RF_MOMENTS ? "moments" : "off", rf.gap, gst.notes, gst.notes ? gst.ms / gst.notes : 0, gst.max,
                        gst.d.worn, gst.d.very, gst.d.worst, ghost_limit);
                fprintf(stderr, "glassine-epdd-desktop: grabs %lu: read avg %.1f max %.1f ms, scan+commit avg %.1f ms; "
                        "engine hand-offs %lu: avg %.2f ms; input boosts %lu (boost=%d); pace=%s lead %.1f ms\n", tm.n, tm.n ? tm.snap * 1e3 / tm.n : 0, tm.snap_max * 1e3,
                        tm.n ? tm.commit * 1e3 / tm.n : 0, tm.sub, tm.sub ? tm.submit * 1e3 / tm.sub : 0, boosts, boost_ms,
                        pol.pace ? "engine" : "fixed", lead_ms);
                fprintf(stderr, "glassine-epdd-desktop: motion=%s attack=%s mmin=%d mmax=%d steps gc16 %lu du4 %lu a2 %lu a2/8 %lu a2/6 %lu a2/4 %lu a2/2 %lu, estimate %.2f screens/s\n",
                        pol.adaptive ? "adaptive" : "binary", pol.m_attack ? "jump" : "fused", pol.m_min, pol.m_max, pol.lvl_n[LV_GC16], pol.lvl_n[LV_DU4], pol.lvl_n[LV_A2],
                        pol.lvl_n[LV_A2_8], pol.lvl_n[LV_A2_6], pol.lvl_n[LV_A2_4], pol.lvl_n[LV_A2_2], exp(pol.m_mu));
                fprintf(stderr, "glassine-epdd-desktop: motion estimate: %lu bursts, %lu measured (%.2f ms avg), %lu shifted; %lu gestures found by the shift before the finger's slop; %lu cleanups despite small motion (clean_motion=%g); %lu busy-content bursts (busy=%g)\n",
                        mo.bursts, shift_n, shift_n ? shift_ms / shift_n : 0, mo.shifts, mo.early, pol.early_cleans, pol.clean_motion,
                        pol.busy_bursts, pol.busy_min);
                pthread_mutex_lock(&buf_mu);
                fprintf(stderr, "glassine-epdd-desktop: pen brush segments %lu: avg %.1f max %.1f us, halo %s flushes %lu\n", pst.n,
                        pst.n ? pst.us / pst.n : 0, pst.max_us, __atomic_load_n(&ink_halo, __ATOMIC_RELAXED) ? "on" : "off", pst.halo_n);
                memset(&pst, 0, sizeof pst);
                pthread_mutex_unlock(&buf_mu);
                char kl[2048];                  /* the knobs (epd-knobs.h) as they are now */
                epd_knobs_line(epd_ctl_knobs, EPD_CTL_KNOBS_N, kl, sizeof kl);
                fprintf(stderr, "glassine-epdd-desktop: knobs: %s\n", kl);
                pol.early_cleans = 0; pol.busy_bursts = 0;
                mo.bursts = mo.shifts = mo.early = 0; shift_n = 0; shift_ms = 0;
                memset(pol.lvl_n, 0, sizeof pol.lvl_n);
                memset(&tm, 0, sizeof tm);
            }
#endif
            if (strstr(cmd, "stats") && dfr.waits) {
                fprintf(stderr, "glassine-epdd-desktop: grabs after the claim (I10): %lu waits, %lu ms total, max %lu, %lu run early\n",
                        dfr.waits, dfr.ms_sum, dfr.ms_max, dfr.forced);
                dfr.waits = dfr.ms_sum = dfr.ms_max = dfr.forced = 0;
            }
#ifdef EPDD_ENGINE
            if (strstr(cmd, "stats") && eng) {  /* since the last "stats"; then reset */
                if (drive_prof == 1) epd_stream_prof_dump(eng, NULL);     /* (the summary + the frames ring as CSV) */
                if (MP_ON) main_prof_print();
                if (update_job) {               /* totals since start */
                    unsigned long long j, w, c, se;
                    epd_stream_upd_stats(eng, &j, &w, &c, &se);
                    fprintf(stderr, "glassine-epdd-desktop: update_job=pool: workers' jobs %llu (parts: workers %llu, callers %llu; %llu serial), "
                            "own pool's jobs %llu (parts: helpers %llu, callers %llu; %llu serial)\n", j, w, c, se,
                            upool.jobs, upool.hparts, upool.cparts, upool.serial);
                    for (int i = 0; i < UPD_ACCT_N; i++) {  /* (update_acct=1: since the last stats) */
                        struct upd_acct *a = &upool.acct[i];
                        if (!a->jobs && !a->parts) continue;
                        const char *nm = a->fn == upd_scan_part ? "scan" : a->fn == upd_commit_part ? "commit"
                                       : i == UPD_ACCT_N - 1 ? "rest" : "levels";
                        fprintf(stderr, "glassine-epdd-desktop: update_acct %s: %llu jobs, %llu parts, CPU %.1f ms (%.3f a job), caller wall %.1f ms (%.3f a job)\n",
                                nm, a->jobs, a->parts, a->cpu_ms, a->jobs ? a->cpu_ms / a->jobs : 0, a->wall_ms, a->jobs ? a->wall_ms / a->jobs : 0);
                        a->jobs = a->parts = 0; a->cpu_ms = a->wall_ms = 0;
                    }
                }
                /* totals since start (silent at soa) */
                int ck = __atomic_load_n(&epd_claim_kernel, __ATOMIC_RELAXED);
                if (ck > 0)
                    fprintf(stderr, "glassine-epdd-desktop: claim_kernel=%s: %lu claims on the arrays' pass (lazy / npre > 4), %lu differ\n",
                            ck == 2 ? "check" : "packed", epd_claim_kernel_soa, epd_claim_kernel_diffs);
                /* the same, the engine's state (read at engine open) */
                const char *cst = getenv("GLASSINE_CLAIM_STATE");
                if (cst && (!strcmp(cst, "packed") || !strcmp(cst, "check")))
                    fprintf(stderr, "glassine-epdd-desktop: claim_state=%s: %lu claims on the arrays' pass (lazy / npre > 4), %lu checked, %lu differ\n",
                            cst, epd_claim_kernel_soa, epd_claim_state_checked, epd_claim_state_diffs);
                /* totals since start (silent with both switches off) */
                if (__atomic_load_n(&epd_claim_bands, __ATOMIC_RELAXED) > 1 || __atomic_load_n(&epd_stream_drive_overlap, __ATOMIC_RELAXED)) {
                    char s4[256];
                    epd_stream_s4(eng, s4, sizeof s4);
                    fprintf(stderr, "glassine-epdd-desktop: %s\n", s4);
                }
                epd_stats es;
                epd_stream_stats(eng, &es);
                fprintf(stderr, "glassine-epdd-desktop: stats flip lag max %.2f ms, event age avg %.2f ms, ", es.lag_ms_max,
                        es.evt_n ? es.evt_age_ms_sum / es.evt_n : 0);
                fprintf(stderr, "frames %llu late %llu render+copy avg %.2f max %.2f ms "
                        "(copy avg %.2f max %.2f ms, %llu KiB/frame), updates %llu "
                        "merged %llu superseded %llu, waits: order %llu pixel %llu slot %llu, peak run %d pend %d, "
                        "links %llu (warm %llu) dead %llu slow frames %llu (+%llu read late) rail drops %llu, gpu frames %llu checked %llu late %llu resets %llu revives %llu, "
                        "event age max %.1f ms, gpu avg %.2f max %.2f ms, check avg %.2f max %.2f ms, "
                        "gpu state %llu: %.1f Mpx, avg %.2f max %.2f ms\n",
                        (unsigned long long)es.frames, (unsigned long long)es.late,
                        es.frames ? es.render_ms_sum / es.frames : 0, es.render_ms_max,
                        es.frames ? es.copy_ms_sum / es.frames : 0, es.copy_ms_max,
                        (unsigned long long)(es.frames ? es.words_copied * 4 / 1024 / es.frames : 0),
                        (unsigned long long)es.updates,
                        (unsigned long long)es.merged, (unsigned long long)es.superseded,
                        (unsigned long long)es.wait_order, (unsigned long long)es.wait_pixel,
                        (unsigned long long)es.wait_slot, es.nrun_max, es.npend_max,
                        (unsigned long long)es.links, (unsigned long long)es.warm_wakes, (unsigned long long)es.dead_links, (unsigned long long)es.slow_frames, (unsigned long long)es.slow_reads,
                        (unsigned long long)es.rail_drops, (unsigned long long)es.gpu_frames,
                        (unsigned long long)es.gpu_checked, (unsigned long long)es.gpu_late, (unsigned long long)es.gpu_resets, (unsigned long long)es.gpu_revives, es.evt_age_ms_max,
                        es.gpu_frames ? es.gpu_ms_sum / es.gpu_frames : 0, es.gpu_ms_max,
                        es.gpu_checked ? es.check_ms_sum / es.gpu_checked : 0, es.check_ms_max,
                        (unsigned long long)es.state_n, es.state_px / 1e6,
                        es.state_n ? es.state_ms_sum / es.state_n : 0, es.state_ms_max);
#define AVG(f, n) (es.n ? es.f##_ms_sum / es.n : 0), es.f##_ms_max
#define JL(i) (unsigned long long)es.jit_n[i], es.jit_n[i] ? es.jit_lead_ms_sum[i] / es.jit_n[i] : 0
                if (es.jit_n[0] + es.jit_n[1] + es.jit_n[2] + es.jit_n[3])
                    fprintf(stderr, "glassine-epdd-desktop: jit_size=%s: frames (avg lead ms) small %llu (%.1f) mid %llu (%.1f) large %llu (%.1f) stagger %llu (%.1f)\n",
                            epd_stream_jit_size ? "on" : "off", JL(0), JL(1), JL(2), JL(3));
#undef JL
                if (dzs.n)
                    fprintf(stderr, "glassine-epdd-desktop: dizzy: %lu commits (%lu serial, %lu on the GPU) avg %.2f max %.2f ms (under buf_mu avg %.2f), %.1f Mpx/s; reuse %s: %lu of %lu tiles (%lu shifted)\n",
                            dzs.n, dzs.serial, dzs.gpu, dzs.ms / dzs.n, dzs.max, dzs.lk / dzs.n, dzs.ms > 0 ? dzs.px / dzs.ms / 1e3 : 0,
                            dz_reuse ? "on" : "off", dzr.reused, dzr.tiles, dzr.shifted);
                memset(&dzs, 0, sizeof dzs);
                memset(&dzr, 0, sizeof dzr);
                if (es.stag_entries || es.stag_frames)
                    fprintf(stderr, "glassine-epdd-desktop: stagger: %llu first arms, all parked %llu times, "
                            "%llu cut steps taken, %llu updates joined, %llu frames avg %.2f max %.2f ms (submit avg %.2f max %.2f)\n",
                            (unsigned long long)es.stag_entries, (unsigned long long)es.stag_exits, (unsigned long long)es.stag_subs,
                            (unsigned long long)es.stag_joined, (unsigned long long)es.stag_frames, AVG(stag, stag_frames), AVG(stag_sub, stag_frames));
                if (es.stag_mixed || es.stag_lut_claims || es.wait_lines)
                    fprintf(stderr, "glassine-epdd-desktop: stagger mixed: %llu mixed frames (%llu into a buffer after a direct frame), %llu LUT claims in stagger frames; "
                            "exact ones' waits for their lines: %llu (armed or evicting %llu, wanted %llu, changed lately %llu), cut at their edges %llu, owed boxes dropped %llu; "
                            "stagger=check: %llu frames compared whole, %llu differ, %llu pixels driven twice\n",
                            (unsigned long long)es.stag_mixed, (unsigned long long)es.stag_mixed_pdirect, (unsigned long long)es.stag_lut_claims,
                            (unsigned long long)es.wait_lines, (unsigned long long)es.stag_lw_lanes, (unsigned long long)es.stag_lw_want,
                            (unsigned long long)es.stag_lw_young, (unsigned long long)es.lines_cut, (unsigned long long)es.owed_dup,
                            (unsigned long long)es.stag_mixed_chk, (unsigned long long)es.stag_mixed_bad, (unsigned long long)es.stag_mixed_both);
                if (es.stag_warms)
                    fprintf(stderr, "glassine-epdd-desktop: stagger warm: %llu warms (avg %.2f max %.2f ms, %llu finished pixels resolved)\n",
                            (unsigned long long)es.stag_warms, AVG(stag_warm, stag_warms), (unsigned long long)es.stag_warm_px);
                if (es.stag_lane_arms)
                    fprintf(stderr, "glassine-epdd-desktop: stagger lanes: %llu arms (%llu without a D clean, %llu FIN words on armed rows, %llu on the pool), "
                            "lines: %llu left wanting at a place, %llu took WANT at a takeover, %llu WANT boxes to the engine (%llu refused: the queue full); syncs %.3f ms a frame (%s)\n",
                            (unsigned long long)es.stag_lane_arms, (unsigned long long)es.stag_lane_dskip, (unsigned long long)es.stag_lane_finarmed, (unsigned long long)es.stag_lane_par,
                            (unsigned long long)es.stag_lane_wait, (unsigned long long)es.stag_take_want, (unsigned long long)es.stag_want_boxes, (unsigned long long)es.stag_want_full,
                            es.stag_frames ? es.stag_lane_sync_ms_sum / es.stag_frames : 0,
                            epd_dmabuf_partial == 1 ? "range" : "whole buffer");
                if (es.stag_ph_n[0] + es.stag_ph_n[1])  /* (the target phase: one part vs the pool, per line) */
                    fprintf(stderr, "glassine-epdd-desktop: stagger phases: one part %llu (%llu lines, avg %.3f max %.2f ms, %.1f ns a line), "
                            "pool %llu (%llu lines, avg %.3f max %.2f ms, %.1f ns a line); "
                            "lane_par_lines=%d\n",
                            (unsigned long long)es.stag_ph_n[0], (unsigned long long)es.stag_ph_lines[0], es.stag_ph_n[0] ? es.stag_ph_ms[0] / es.stag_ph_n[0] : 0, es.stag_ph_ms_max[0],
                            es.stag_ph_lines[0] ? es.stag_ph_ms[0] * 1e6 / es.stag_ph_lines[0] : 0,
                            (unsigned long long)es.stag_ph_n[1], (unsigned long long)es.stag_ph_lines[1], es.stag_ph_n[1] ? es.stag_ph_ms[1] / es.stag_ph_n[1] : 0, es.stag_ph_ms_max[1],
                            es.stag_ph_lines[1] ? es.stag_ph_ms[1] * 1e6 / es.stag_ph_lines[1] : 0,
                            __atomic_load_n(&epd_stream_lane_par_lines, __ATOMIC_RELAXED));
                if (es.stag_rest_evicts)
                    fprintf(stderr, "glassine-epdd-desktop: stagger rests: %llu evicts (%llu lines), %llu lines taken over (%.1f frames after an evict on avg), "
                            "%llu takeovers forced, their row work %.1f ms in all, max %.2f ms, %llu row passes on the pool\n",
                            (unsigned long long)es.stag_rest_evicts, (unsigned long long)es.stag_rest_lines, (unsigned long long)es.stag_rest_taken,
                            (double)es.stag_lane_ack_frames / (double)es.stag_rest_evicts, (unsigned long long)es.stag_rest_late,
                            es.stag_rest_ms_sum, es.stag_rest_ms_max, (unsigned long long)es.stag_lane_xpar);
                if (es.stag_chk_runs)
                    fprintf(stderr, "glassine-epdd-desktop: stagger check: %llu runs, %llu frames compared, %llu differ (%llu pixels), %llu hand-backs differ; "
                            "self-check %llu frames: %llu differ from a CPU step of the GPU's own state, %llu with the state drifted\n",
                            (unsigned long long)es.stag_chk_runs, (unsigned long long)es.stag_chk_frames, (unsigned long long)es.stag_chk_frames_bad,
                            (unsigned long long)es.stag_chk_px_bad, (unsigned long long)es.stag_chk_state_bad,
                            (unsigned long long)es.stag_chk_self, (unsigned long long)es.stag_chk_self_bad, (unsigned long long)es.stag_chk_drift);
#ifdef EPD_GPU
                if (epd_gpu_stag_ms[2] > 0) {
                    fprintf(stderr, "glassine-epdd-desktop: stagger GPU: %.0f passes, avg %.2f ms (+ template %.2f ms)\n",
                            epd_gpu_stag_ms[2], epd_gpu_stag_ms[0] / epd_gpu_stag_ms[2], epd_gpu_stag_ms[1] / epd_gpu_stag_ms[2]);
                    epd_gpu_stag_ms[0] = epd_gpu_stag_ms[1] = epd_gpu_stag_ms[2] = 0;
                }
                if (epd_gpu_bp4_ms[3] > 0) {
                    fprintf(stderr, "glassine-epdd-desktop: stagger ctl 4: %.0f frames, avg pack %.2f visit %.2f drive %.2f ms\n", epd_gpu_bp4_ms[3],
                            epd_gpu_bp4_ms[0] / epd_gpu_bp4_ms[3], epd_gpu_bp4_ms[1] / epd_gpu_bp4_ms[3], epd_gpu_bp4_ms[2] / epd_gpu_bp4_ms[3]);
                    epd_gpu_bp4_ms[0] = epd_gpu_bp4_ms[1] = epd_gpu_bp4_ms[2] = epd_gpu_bp4_ms[3] = 0;
                }
#endif
                epd_dmabuf_sync_sites(stderr);
                fprintf(stderr, "glassine-epdd-desktop: step timeline: %llu hand-offs: lock wait avg %.2f max %.2f, "
                        "engine avg %.2f max %.2f ms; %llu frames: schedule avg %.2f max %.2f, advance avg %.2f max %.2f ms (under the lock)\n",
                        (unsigned long long)es.sub_n, AVG(sub_lock, sub_n), AVG(sub_tgt, sub_n),
                        (unsigned long long)es.sched_n, AVG(sched, sched_n), AVG(adv, sched_n));
#undef AVG
                epd_stream_stats_reset(eng);
                int dcm; long dco;
                epd_stream_dc(eng, DC_WARN, &dcm, &dco);
                fprintf(stderr, "glassine-epdd-desktop: dc: max %d net frames, %ld pixels beyond %d (matched %s from %d cap %d payback %s, %llu px, %llu split starts, %llu absorbed, %llu preempted so far; flashes left %llu px alone)\n",
                        dcm, dco, DC_WARN, eng_matched ? "on" : "off", eng_matched_from, eng_matched_cap,
                        eng_nonblock == 2 ? "preempt" : eng_nonblock ? "nonblock" : "wait", epd_stream_matched_px(eng), epd_stream_split_starts(eng), epd_stream_absorbed(eng), epd_stream_preempted(eng), epd_stream_flash_skipped(eng));
                {
                    double sfm; long sfo;
                    epd_stream_shortfall(eng, 3, &sfm, &sfo);
                    fprintf(stderr, "glassine-epdd-desktop: model: %s, heal %d from %d len %d, snap %s, %llu px healed, %llu levels snapped so far; now mean shortfall %.3f frames, %ld px >= 3 short\n",
                            eng_model == 2 ? "panel" : eng_model ? "optical" : eng_track || eng_heal ? "kept" : "off", eng_heal, eng_heal_from, eng_heal_len,
                            eng_snap ? "on" : "off", epd_stream_healed(eng), epd_stream_snapped(eng), sfm, sfo);
                }
                /* where the CPU goes, since the last "stats" (per update: the
                 * engine's updates; per drive frame: the stream's frames) */
                {
                    static double last[4];
                    double now_c[4], d[4];
                    struct timespec ts;
                    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts); now_c[0] = ts.tv_sec + ts.tv_nsec / 1e9;
                    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts); now_c[1] = ts.tv_sec + ts.tv_nsec / 1e9;
                    epd_stream_cpu(eng, &now_c[2], &now_c[3]);
                    for (int k = 0; k < 4; k++) { d[k] = now_c[k] - last[k]; last[k] = now_c[k]; }
                    double nu = es.updates ? (double)es.updates : 1, nf = es.frames ? (double)es.frames : 1;
                    fprintf(stderr, "glassine-epdd-desktop: cpu: %.2f s (main %.2f, drive %.2f, workers %.2f, other %.2f); "
                            "per update %.1f ms (main %.1f), per drive frame: drive %.2f ms, workers %.2f ms\n",
                            d[0], d[1], d[2], d[3], d[0] - d[1] - d[2] - d[3], d[0] * 1e3 / nu, d[1] * 1e3 / nu,
                            d[2] * 1e3 / nf, d[3] * 1e3 / nf);
                }
            }
            if (strstr(cmd, "dcmap") && eng) {  /* where the DC record piles up: |dc| as a PGM + a summary */
                static int16_t dcm[EPD_W * EPD_H];
                static uint8_t lvm[EPD_W * EPD_H], opm[EPD_W * EPD_H];
                int opr = 0;
                epd_stream_dc_map(eng, dcm, lvm, opm, &opr);
                FILE *o = prof_out("glassine-dc.pgm");
                long n = 0, pos = 0, grey = 0, hist[8] = { 0 };
                int x0 = EPD_W, y0 = EPD_H, x1 = -1, y1 = -1;
                if (o) fprintf(o, "P5 %d %d 255\n", EPD_W, EPD_H);
                for (int i = 0; i < EPD_W * EPD_H; i++) {
                    int a = dcm[i] < 0 ? -dcm[i] : dcm[i];
                    if (o) fputc(a > 255 ? 255 : a, o);
                    hist[a >= 256 ? 7 : a >> 5]++;
                    if (a <= DC_WARN) continue;
                    int x = i % EPD_W, y = i / EPD_W;
                    n++; pos += dcm[i] > 0; grey += lvm[i] != 0 && lvm[i] != 30;
                    if (x < x0) x0 = x;
                    if (x > x1) x1 = x;
                    if (y < y0) y0 = y;
                    if (y > y1) y1 = y;
                }
                if (o) fclose(o);
                /* the engine's idea of each pixel's level (0 black .. 30 white; x8 in
                 * the PGM): against the shot's panel buffer, where the model thinks
                 * a pixel is not at its target yet, or wrongly thinks it is */
                if ((o = prof_out("glassine-lv.pgm"))) {
                    fprintf(o, "P5 %d %d 255\n", EPD_W, EPD_H);
                    for (int i = 0; i < EPD_W * EPD_H; i++) fputc(lvm[i] > 31 ? 255 : lvm[i] * 8, o);
                    fclose(o);
                }
                /* the panel model: where the engine thinks each pixel really is
                 * (0 black .. op_r white, scaled to 0..255; 0 everywhere = no model) */
                long opoff = 0;
                if (opr > 0 && (o = prof_out("glassine-op.pgm"))) {
                    fprintf(o, "P5 %d %d 255\n", EPD_W, EPD_H);
                    for (int i = 0; i < EPD_W * EPD_H; i++) {
                        int v = opm[i] > opr ? opr : opm[i];
                        fputc(v * 255 / opr, o);
                        /* level at a rail, the model on the other half */
                        opoff += (lvm[i] == 30 && 2 * v < opr) || (lvm[i] == 0 && 2 * v > opr);
                    }
                    fclose(o);
                }
                fprintf(stderr, "glassine-epdd-desktop: dcmap: %s/glassine-op.pgm (panel model, op_r %d): %ld pixels at a rail level whose model is on the other half\n",
                        EPD_PROF_DIR, opr, opoff);
                fprintf(stderr, "glassine-epdd-desktop: dcmap: %s/glassine-dc.pgm (|dc|, panel order), glassine-lv.pgm (levels x8); |dc| by 32s: %ld %ld %ld %ld %ld %ld %ld %ld; "
                        "%ld beyond %d (%ld positive, %ld now grey) in x %d..%d y %d..%d\n",
                        EPD_PROF_DIR, hist[0], hist[1], hist[2], hist[3], hist[4], hist[5], hist[6], hist[7], n, DC_WARN, pos, grey, x0, x1, y0, y1);
            }
            if (strstr(cmd, "dcmap") && eng) {  /* the payback's side: what it paid, what had no black stretch to pay in */
                epd_pay_stats ps;
                epd_stream_pay_stats(eng, &ps);
                fprintf(stderr, "glassine-epdd-desktop: dcmap: payback %llu px %llu frames; a surplus left unpaid: %llu at black/white targets "
                        "and %llu at grey targets with no black stretch, %llu not taken by the GC16\n",
                        (unsigned long long)ps.px, (unsigned long long)ps.frames, (unsigned long long)ps.none_rail,
                        (unsigned long long)ps.none_grey, (unsigned long long)ps.other);
                const epd_pay_stat *t[2] = { &ps.run, &ps.full };
                for (int k = 0; k < 2; k++)
                    fprintf(stderr, "glassine-epdd-desktop: dcmap: %s GC16 has a black stretch in: black target %d/%d (same level %d/%d), "
                            "white %d/%d (%d/%d), grey %d/%d (%d/%d) transitions\n", k ? "full" : "partial",
                            t[k]->pay[0], t[k]->all[0], t[k]->same_pay[0], t[k]->same_all[0], t[k]->pay[1], t[k]->all[1],
                            t[k]->same_pay[1], t[k]->same_all[1], t[k]->pay[2], t[k]->all[2], t[k]->same_pay[2], t[k]->same_all[2]);
            }
#endif
            if (strstr(cmd, "shot")) {           /* panel-order PGMs: the panel buffer + a fresh full read */
                FILE *o = prof_out("glassine-shot-panel.pgm");
                if (o) {
                    pthread_mutex_lock(&buf_mu);
                    fprintf(o, "P5 %d %d 255\n", PW, PH);
                    fwrite(shadow, 1, sizeof shadow, o);
                    pthread_mutex_unlock(&buf_mu);
                    fclose(o);
                }
                frame f = snap((box){ 0, 0, W, H });
                if (f.g && (o = prof_out("glassine-shot-src.pgm"))) {
                    fprintf(o, "P5 %d %d 255\n", f.w, f.h);
                    for (int r = 0; r < f.h; r++) fwrite(f.g + (size_t)r * f.s, 1, (size_t)f.w, o);
                    fclose(o);
                }
                fbuf_put(f.g);
                fprintf(stderr, "glassine-epdd-desktop: shot: %s/glassine-shot-panel.pgm (panel buffer), glassine-shot-src.pgm (sway now)\n",
                        EPD_PROF_DIR);
            }
            if (strstr(cmd, "stats") && wl) {
                unsigned long nf, npre, nstale;
                unsigned long long npx;
                epd_wl_stats(wl, &nf, &npx);
                nstale = epd_wl_stale(wl, &npre);
                fprintf(stderr, "glassine-epdd-desktop: wl: %lu frames (lazy=%s: %lu answered unread, %lu with an old gamma tag dropped), %llu damaged px; "
                        "gamma on %s, %lu read through it; convert %lu rects %llu px "
                        "%.1f ms total, max %.2f ms, %.2f ns/px\n", nf, wl_lazy ? "on" : "off", epd_wl_skipped(wl), nstale, npx,
                        epd_wl_caps(wl) & GLASSINE_EPD_CAP_GAMMA ? "sway's GPU" : "our CPU", npre,
                        tmw.n, tmw.px, tmw.s * 1e3, tmw.max * 1e3, tmw.px ? tmw.s * 1e9 / tmw.px : 0);
                memset(&tmw, 0, sizeof tmw);
                if (band_t || true_n) fprintf(stderr, "glassine-epdd-desktop: deadband=%d: %lu true frames, %lu with something to clean\n", band_t, true_n, true_changed);
                if (said.n[CONTENT_PAGE] || said.n[CONTENT_MOTION] || said.n[CONTENT_FLASH] || said.n[CONTENT_UI] || said.n[CONTENT_FOLLOW] || said.off)
                    fprintf(stderr, "glassine-epdd-desktop: hints=%s: %lu frames said page, %lu motion, %lu flash, %lu ui, %lu follow\n", said.off ? "off" : "on",
                            said.n[CONTENT_PAGE], said.n[CONTENT_MOTION], said.n[CONTENT_FLASH], said.n[CONTENT_UI], said.n[CONTENT_FOLLOW]);
                true_n = true_changed = 0;
#ifdef EPDD_ENGINE
                fprintf(stderr, "glassine-epdd-desktop: ingest_view=%s: %lu frames read in place (whole-buffer sync avg %.2f ms), "
                        "%lu copies back (avg %.2f ms)%s\n", ingest_view ? "on" : "off", tmv.n, tmv.n ? tmv.sync * 1e3 / tmv.n : 0,
                        tmv.own, tmv.own ? tmv.own_s * 1e3 / tmv.own : 0, wl_vh >= 0 ? "; reading in place now" : "");
                memset(&tmv, 0, sizeof tmv);
#endif
                fprintf(stderr, "glassine-epdd-desktop: pointer=%s: %s, %lu paints\n", ptr_mode ? "on" : "off",
                        !ptr.img ? "no sprite" : ptr_vis ? "shown" : "hidden (pen)", ptr_paints);
                ptr_paints = 0;
#ifdef EPDD_ENGINE
                unsigned long dg, dc;
                epd_wl_dmabuf_stats(wl, &dg, &dc);
                if (dg || dc || ing || ing_failed)
                    fprintf(stderr, "glassine-epdd-desktop: ingest (%s): dma-buf frames %lu mapped (%.1f ms avg, max %.2f, %.2f ns/px), "
                            "%lu the CPU way\n",
                            ing ? (epd_ingest_dead(ing) ? "a dead GPU" : epd_ingest_renderer(ing)) : "no GPU",
                            dg, tmg.n ? tmg.s * 1e3 / tmg.n : 0, tmg.max * 1e3, tmg.px ? tmg.s * 1e9 / tmg.px : 0, dc);
                memset(&tmg, 0, sizeof tmg);
                if (ing) {                      /* totals since start (silent with all three off) */
                    int ik, ib, is;
                    epd_ingest_cpu_switches(&ik, &ib, &is);
                    if (ik || ib > 1 || is >= 0) {
                        char s3c[400];
                        epd_ingest_cpu_stats(ing, s3c, sizeof s3c);
                        fprintf(stderr, "glassine-epdd-desktop: %s\n", s3c);
                    }
                }
                ingapp_stats();
#endif
                unsigned long cn;
                double ca, cx;
                epd_wl_chain(wl, &cn, &ca, &cx);
                fprintf(stderr, "glassine-epdd-desktop: wl: done -> next frame %lu: avg %.1f max %.1f ms (ahead=%s ahead_ms=%d, p75 %.0f ms)\n",
                        cn, ca, cx, wl_ahead == 2 ? "predict" : wl_ahead ? "run" : "off", wl_ahead_ms, epd_wl_chain_pct(wl, 75, 0));
            }
            if (strstr(cmd, "rotate") && pol.state != S_ASLEEP && pol.state != S_PAUSED) {
                settling = 1; settle_rot = 1;
                settle_t0 = settle_dmg = now_ms();
            }
            out.n = 0;
            if (strstr(cmd, "sleep") && pol.state != S_ASLEEP) {
                pill_load(pol.W, pol.H);
                pol_banner(&pol, pill_box);
                fprintf(stderr, "glassine-epdd-desktop: sleep: %s\n", pill_px ? "pill" : "bar");
            }
#ifndef EPDD_ENGINE
            panel_settings(cmd);
#endif
            if (pol_cmd(&pol, cmd, now_ms(), &out)) {
                /* woke: the banner goes, and whatever changed meanwhile comes in */
                boxlist ch = {0}, ignore = {0};
                box chg = {0};
                grab(pol.banner, 1, &ignore);
                grab((box){ 0, 0, W, H }, 0, &ch);
                for (int i = 0; i < ch.n; i++) chg = box_union(chg, ch.b[i]);
                pol_wake(&pol, chg, now_ms(), &out);
            }
            run_actions(&out);
            /* (asleep / paused: a tail waiting for a claim runs now, the banner
             * and its GC16 in it; suspend does not wait for the engine's claim) */
            if (dfr.n && (pol.state == S_ASLEEP || pol.state == S_PAUSED)) { dfr.forced++; dfr_step(1); }
            /* asleep / paused: the link fully down once the banner is out, no warm
             * idle (a suspend or another panel owner follows) */
            if (pbe) pbe->ops->sleep(pbe, pol.state == S_ASLEEP || pol.state == S_PAUSED);
            /* gamma/ink (daemon side); the policy's settings are applied again: harmless */
            apply_cmd(cmd);
            live_note(cmd);
        }

        out.n = 0;
        int prof_new = load_profiles();
        static int live_done;
        if (!live_done) {                       /* (after the first eink.conf: the live settings win) */
            live_done = 1;
            const char *lv = getenv("GLASSINE_EPDD_LIVE");
            if (lv && *lv) {
                fprintf(stderr, "glassine-epdd-desktop: live settings kept across the reexec: %s\n", lv);
                apply_cmd(lv);
                live_note(lv);
            }
        }
        if (prof_new) {                         /* E-ink Center saved */
            wl_check_active();
            pol_recut(&pol, now_ms(), &out);
        }
        if (pbe && pbe->ops->lost(pbe)) {     /* (the engine: the GPU hung with its state on it) */
            fprintf(stderr, "glassine-epdd-desktop: the panel may not show the picture: full flash\n");
            pol.want_full = 1;
        }
        touch_recheck();
        if (touch_read()) on_input();
        if (wl) { act_recheck(); if (act_read()) on_input(); }
        pol_finger(&pol, now_ms(), touch_down, finger_speed());

        /* the pen thread's news: what it inked (already on its way to the panel)
         * goes to the policy for the cleanup once the pen is gone */
        {
            char tmp[64];
            while (read(pen_pipe[0], tmp, sizeof tmp) > 0) {}
            pthread_mutex_lock(&buf_mu);
            boxlist nb = ink_new;
            ink_new.n = 0;
            pthread_mutex_unlock(&buf_mu);
            for (int i = 0; i < nb.n; i++) pol_inked(&pol, nb.b[i], now_ms());
#ifdef EPDD_ENGINE
            bh_sweep();                         /* brushes the strokes let go of */
#endif
            if (pen_input_ms > pen_input_seen) { pen_input_seen = pen_input_ms; pol_input(&pol, pen_input_seen); boost(); }
        }
        int inking = pen_inking;
        pen_ok = pol.state != S_PAUSED && pol.state != S_ASLEEP;
        /* the pointer shows in this iteration's reads (ptr_stamp) */
        int64_t pen_ago = now_ms() - pen_input_ms;
        ptr_vis = wl && ptr_mode && ptr.img && !inking && pen_ago >= PTR_PEN_MS;

        int64_t t = now_ms();
        /* after a workspace snapshot: damage collects, no read yet */
        int held = settle_hold(t);
        /* actions waiting for a claim (dfr): what may run now; the damage over
         * their areas waits with them, the rest is read as usual */
        dfr_step(0);
        boxlist dfr_hold = {0}, dfr_holdt = {0};
        dfr_split(&pend, &dfr_hold);
        dfr_split(&tapd, &dfr_holdt);
        /* a debounce hold: only the damage near the tap is read now; pend comes back after */
        boxlist db_rest;
        int db_swap = 0;
        if (tapd.n && (held || pol_debounce_left(&pol, t) <= 0)) tapd.n = 0;
        if (tapd.n) { db_rest = pend; pend = tapd; pol.db_tap = 1; db_swap = 1; }
        int ew = eng_wait(&pend);
        static int ew0 = -2;            /* verbose: eng_wait when this damage was first seen */
        if (!pend.n) ew0 = -2;
        else if (ew0 == -2) ew0 = ew;
        pol_engine(&pol, ew);
        if (!held && !tapd.n && awake_now()) {      /* worn, and no moment came */
            rf_view rv = refresh_view(&pend, inking, t);
            int due = rf_due(&rf, &rv);
            if (due) { pol.want_full = 1; rf_why = due; }
        }
        if (wl_true.n && !inking && !held) true_frames(&pend, &first_dmg, t);
        double tps = MP_ON ? tsec() : 0;
        int st = pol_step(&pol, t, inking, held ? 0 : pend.n, first_dmg, &out);
        double tpe = MP_ON ? tsec() : 0;
        run_actions(&out);
        out.n = 0;
        if (st == STEP_BURST) {
            burst_in in = { .now = t, .pwin = { 0, 0, W, H }, .pm = PM_AUTO };
            int64_t tg = now_ms();
            double tl = tsec();
            int run_burst = pol.state == S_RUN;
            MADD(MF_POLICY, (tpe - tps) * 1e3);
            last_rd = (box){0};
            for (int i = 0; i < pend.n; i++) last_rd = box_union(last_rd, pend.b[i]);
            frame fr[MAXBOX];
            for (int i = 0; i < pend.n; i++) fr[i] = snap(pend.b[i]);   /* unlocked: slow */
            double tm1 = tsec();
            MADD(MF_SNAP, (tm1 - tl) * 1e3);
            int sh = 0, measured = 0;
            double sc = 0;
            pthread_mutex_lock(&buf_mu);
            memset(tile_chg, 0, sizeof tile_chg);
            for (int i = 0; i < pend.n; i++) if (fr[i].g) scan_job(&fr[i], 0, &in.ch);   /* (in parts with update_job=pool) */
            double tm2 = MP_ON || drive_prof == 1 ? tsec() : 0;
            if (mo_wants_shift(&mo, t)) measured = measure_shift(fr, pend.n, &in.ch, &sh, &sc);
            pthread_mutex_unlock(&buf_mu);
            double tm3 = MP_ON ? tsec() : 0;
            MADD(MF_SCAN, (tm2 - tm1) * 1e3);
            MADD(MF_SHIFT, (tm3 - tm2) * 1e3);
            if (in.ch.n) mo_burst(&mo, t, measured, sh, sc);
            if (verbose)
                fprintf(stderr, "%6lld grab %d rects -> %d changed, %lld ms (dmg age %lld, first dmg %lld; eng_wait %d at first %d, lead %.0f)\n",
                        (long long)(now_ms() % 1000000), pend.n, in.ch.n, (long long)(now_ms() - tg),
                        (long long)(tg - first_dmg), (long long)(first_dmg % 1000000), ew, ew0, lead_ms);
            /* app profile (E-ink Center): the window under the largest changed
             * rect; after a touch gesture its "touch" mode wins */
            int burst_dither = -1;          /* (the app's dither=) */
            /* a said flash in this read: painted even where nothing changed (the
             * app's full refresh). Part of it held back: that read flashes */
            box flash = epd_said_flash(&said, pend.b, pend.n);
            int flash_held = !box_empty(epd_said_flash(&said, dfr_hold.b, dfr_hold.n)) || !box_empty(epd_said_flash(&said, dfr_holdt.b, dfr_holdt.n));
            if (flash_held) flash = (box){0};
            if (in.ch.n || !box_empty(flash)) {
                box big = flash;
                if (box_empty(big))
                    for (int i = 0; i < in.ch.n; i++) if (box_area(in.ch.b[i]) > box_area(big)) big = in.ch.b[i];
                const profile *pr = &defprof;
                pr = wl_profile_at(big, &in.pwin);
                /* the motion estimate (epd-motion): moving = a run; the app's
                 * "touch" mode when the finger is part of it; a finger down
                 * with nothing moving = a press (a tap, or the moment before a
                 * scroll: shown at once, not a run) */
                double mv;
                int ms = mo_state(&mo, t, &mv);
                /* pages=: moving only on a content shift (a swipe that
                 * replaces the page is no motion) */
                if (pr->pages && ms == MO_MOVING && t - mo.shift_t > MO_HOLD_MS) ms = mo.down ? MO_PRESS : MO_STILL;
                int tch = ms == MO_MOVING && mo.by_touch;
                in.pm = tch && pr->touch != PM_AUTO ? pr->touch : pr->mode;
                if (ms == MO_PRESS && pr->touch == PM_FAST && in.pm != PM_QUALITY) in.pm = PM_PRESS;
                in.moving = ms == MO_MOVING;
                in.speed = mv;
                in.busy = pr->busy;
                in.always = pr->always;
                in.pages = pr->pages;
                in.content = said_at(big);
                /* an app that says a flash once says them all: pages=on counts none for it (a number of the person's own stays) */
                static char flasher[sizeof pr->match];
                if (in.content == CONTENT_FLASH && pr->pages) memcpy(flasher, pr->match, sizeof flasher);
                in.own_flash = pr->pages == PAGES_FLASH && *flasher && !strcmp(flasher, pr->match);
                if (flash_held && in.content == CONTENT_FLASH) in.content = CONTENT_PAGE;
                in.flash = flash;
                if (verbose && in.content) fprintf(stderr, "content: the app said %s (%d,%d-%d,%d)\n", epd_said_name(in.content),
                                                   said.b.x0, said.b.y0, said.b.x1, said.b.y1);
                if (pr == &shellprof) {         /* the bar, a shell popup: never motion */
                    in.calm = 1;
                    in.pm = PM_AUTO;
                    in.moving = 0;
                }
                burst_dither = pr->dither >= 0 ? pr->dither : -1;
                in.dither = pr->dither == DITHER_OFF ? -1 : pr->dither >= 0;   /* (its own pattern: dithered even with dither=off) */
                run_range(pr->lo, pr->hi, pr->curve);
                if (verbose) fprintf(stderr, "profile %s%s%s -> %s, window %d,%d-%d,%d; motion %s %.2f screens/s (shift %d score %.2f%s)\n",
                                     pr->match, tch ? " (touch)" : "", pr->always ? " (always in motion)" : pr->pages ? " (pages)" : "", pm_name(in.pm), in.pwin.x0, in.pwin.y0, in.pwin.x1, in.pwin.y1,
                                     ms == MO_MOVING ? "moving" : ms == MO_PRESS ? "press" : "still", mv, sh, sc, measured ? "" : ", not measured");
            }
            pol.melt = SETTLE_MELTS;
            int how = pol_burst(&pol, &in, &out);
            double tm4 = MP_ON ? tsec() : 0;
            MADD(MF_POLICY, (tm4 - tm3) * 1e3);
            /* the pixels enter the panel buffer right before the updates that
             * can take them there */
            long left = 0;
            cm_pat = in.ch.n ? burst_dither : -1;
            cm_motion = pol.state == S_RUN;
            /* a stroke that started during the snapshot: X's (older) pixels must
             * not overwrite its ink — this burst is dropped, its damage retried */
            double tm5 = MP_ON ? tsec() : 0;
            dz_prep(fr, pend.n, how);              /* (dizzy's dots: before the lock) */
            double tm6 = MP_ON ? tsec() : 0;
            MADD(MF_DIZZY, (tm6 - tm5) * 1e3);
            pthread_mutex_lock(&buf_mu);
            int stale_burst = pen_inking;
            for (int i = 0; i < pend.n; i++)
                if (fr[i].g && !stale_burst) left += commit_pool(&fr[i], 0, how);
            cm_pat = -1;
            cm_motion = 0;
            pthread_mutex_unlock(&buf_mu);
            double tm7 = MP_ON || drive_prof == 1 ? tsec() : 0;
            MADD(MF_COMMIT, (tm7 - tm6) * 1e3);
#ifdef EPDD_ENGINE
            if (drive_prof == 1) {              /* the sends below carry the end-to-end stamps */
                double org[EPD_ORG_N] = { first_dmg_t, mo_fence_t >= first_dmg_t ? mo_fence_t : 0,
                                          mo_ing_t >= first_dmg_t ? mo_ing_t : 0, tm2, tm7 };
                if (first_dmg_t <= 0) org[1] = org[2] = 0;
                epd_stream_set_origin(org);
            }
#endif
            dz_prep_drop();
            for (int i = 0; i < pend.n; i++) fbuf_put(fr[i].g);
            if (verbose && left) fprintf(stderr, "DU: %ld grey pixels deferred to the GC16 cleanup\n", left);
            double tm8 = MP_ON ? tsec() : 0;
            if (stale_burst) {
                if (verbose) fprintf(stderr, "burst dropped: pen started inking\n");
                st = STEP_NONE;             /* keeps pend */
            } else
                run_actions(&out);
            out.n = 0;
#ifdef EPDD_ENGINE
            if (drive_prof == 1) epd_stream_set_origin(NULL);
#endif
            if (MP_ON) {
                double te = tsec();
                mcur[MF_SEND] += (float)((te - tm8) * 1e3);
                mcur[MF_TOTAL] = (float)((te - tl) * 1e3);
                main_prof_close(run_burst ? MT_RUN : MT_STILL, tl);
            }
            /* how long a run's read takes to reach the engine (pace=engine) */
            if (run_burst && pol.state == S_RUN && !stale_burst) {
                double ms = (tsec() - tl) * 1e3;
                lead_ms = ms > lead_ms ? lead_ms * 0.5 + ms * 0.5 : lead_ms * 0.9 + ms * 0.1;   /* rises fast, decays slowly */
            }
        }
        if (db_swap) {
            pol.db_tap = 0;
            if (st != STEP_NONE) tapd.n = 0; else tapd = pend;
            pend = db_rest;
        } else if (st != STEP_NONE && !held) pend.n = 0;   /* held: the damage waits for the settled read */
        for (int i = 0; i < dfr_hold.n; i++) list_add(&pend, dfr_hold.b[i]);   /* (the damage held for dfr: read once its area is free) */
        for (int i = 0; i < dfr_holdt.n; i++) list_add(&tapd, dfr_holdt.b[i]);
        if (st != STEP_NONE && !held && box_empty(epd_said_flash(&said, dfr_hold.b, dfr_hold.n)))
            epd_said_painted(&said, dfr_holdt.b, dfr_holdt.n);
        /* the pointer where it is now (after the burst: its reads had the stamp) */
        int ptr_t = wl ? ptr_step(now_ms()) : -1;
        if (wl && ptr_mode && ptr.img && !ptr_vis && !inking && pen_ago < PTR_PEN_MS) ptr_t = (int)(PTR_PEN_MS - pen_ago);
        /* all of sway's damage read (or none came): it may draw the next frame */
        /* the frame is in wlsrc once it arrived. Outside runs (and ahead=off) it is
         * answered once its damage was read: the apps draw at the panel's pace.
         * In a run: ahead=run at once, ahead=predict when the next one will
         * likely land right before the next read — also after a read, so the
         * next frame is as fresh as it can be */
        int in_run = wl && wl_ahead && pol.state == S_RUN;
        if (wl && !pend.n && !in_run) { if (epd_wl_pending(wl)) wl_done_at = now_ms(); epd_wl_done(wl); }
        if (in_run && epd_wl_pending(wl) && now_ms() - wl_done_at >= wl_ahead_ms && ahead_due(&pend) <= 0) {
            wl_done_at = now_ms();
            epd_wl_next(wl);                /* lazy: the frame stays readable (else a DONE) */
        }
        /* quiet pacing holds the read: the app keeps drawing at its own rate
         * (the newest frame stays readable), its damage tells the policy
         * whether it is busy content (FreeTube one frame per 2 s) */
        /* (the debounce too: only more damage can say the frame has not settled) */
        if (wl && pend.n && epd_wl_pending(wl) && ((!in_run && pol_quiet_held(&pol, now_ms())) || pol_debounce_left(&pol, now_ms()) > 0)) {
            wl_done_at = now_ms();
            epd_wl_next(wl);
        }

        struct pollfd pf[6 + ACT_MAX] = { { ctl, POLLIN, 0 }, { pen_pipe[0], POLLIN, 0 } };
        int npf = 2;
        if (touch_fd >= 0) pf[npf++] = (struct pollfd){ touch_fd, POLLIN, 0 };
        for (int i = 0; i < act_n; i++) pf[npf++] = (struct pollfd){ act_fd[i], POLLIN, 0 };
        if (wl) {
            int wfd[2], nw = epd_wl_fds(wl, wfd);
            for (int i = 0; i < nw; i++) pf[npf++] = (struct pollfd){ wfd[i], POLLIN, 0 };
        }
        if (pbe && pbe->ops->fd && pbe->ops->fd(pbe) >= 0) pf[npf++] = (struct pollfd){ pbe->ops->fd(pbe), POLLIN, 0 };
        if (ctl < 0) pf[0].fd = -1;
        pol_engine(&pol, eng_wait(&pend));
#ifdef EPDD_ENGINE
        pol.steps_whole = eng && epd_stream_steps_whole(eng);
#endif
        /* (held damage waits for the settle: settle_timeout wakes it, not a 0 ms coalesce) */
        int timeout = pol_timeout(&pol, now_ms(), inking, settling ? 0 : pend.n);
        if (tapd.n && (timeout < 0 || timeout > COALESCE_MS)) timeout = COALESCE_MS;
        {
            rf_view rv = refresh_view(&pend, inking, now_ms());
            int rt = !settling && awake_now() ? rf_timeout(&rf, &rv) : -1;
            if (rt >= 0 && (timeout < 0 || rt < timeout)) timeout = rt > COALESCE_MS ? rt : COALESCE_MS;
        }
        if (timeout < 0 || timeout > 5000) timeout = 5000;
        int pt = pbe && pbe->ops->timeout ? pbe->ops->timeout(pbe, now_ms()) : -1;
        if (pt >= 0 && pt < timeout) timeout = pt;
        int bt = boost_tick();
        if (bt >= 0 && bt < timeout) timeout = bt;
#ifdef EPDD_ENGINE
        if (mixtick_r.w && eng) {           /* (mixtick=, a test) */
            int64_t t = now_ms();
            if (t >= mixtick_at) {
                epd_stream_submit(eng, mixtick_r, EPD_GC16, 1);
                mixtick_at = mixtick_at + mixtick_ms > t ? mixtick_at + mixtick_ms : t + mixtick_ms;
            }
            if (mixtick_at - t < timeout) timeout = (int)(mixtick_at - t);
        }
#endif
        int stt = settle_timeout(now_ms());
        if (stt >= 0 && stt < timeout) timeout = stt;
        if (ptr_t >= 0 && ptr_t < timeout) timeout = ptr_t;
        if (dfr.n && timeout > 2) timeout = 2;
        if (wl && wl_ahead && pol.state == S_RUN && epd_wl_pending(wl)) {
            int64_t dt = wl_done_at + wl_ahead_ms - now_ms(), due = ahead_due(&pend);
            if (due > dt) dt = due;
            if (dt < timeout) timeout = dt < 0 ? 0 : (int)dt;
        }
        poll(pf, npf, timeout);
        if (MP_ON && tsec() - mprof->t0 >= prof_every) main_prof_print();
        if (quit_sig) { fprintf(stderr, "glassine-epdd-desktop: signal: exit\n"); boost_set(0); epd_wl_close(wl); eng_close(); return 0; }
    }
}
