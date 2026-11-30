/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-drm — streams epd-engine drive frames to the Note Air 1 panel on the mainline
 * kernel (panel-onyx-na1-link: DSI command mode, one DRM page flip = one wire
 * frame, TC358762 + MAX17135 sequenced by the driver's enable/disable).
 *
 * A thread owns the engine and the DRM device:
 * idle -> an update is submitted -> link up (SETCRTC on a neutral all-zero
 * frame = an idle bus; the driver raises the rails, checked via hv_on)
 * -> one page flip per drive frame, frame k+1 rendered while k is on the
 * wire -> nothing left for `linger_ms` -> neutral frame, link down (rails
 * down). The driver's hv_max_ms backstop is raised to 30 s; a stream that
 * runs longer is cut into link cycles (rails down/up between two frames), and
 * if the rails ever drop mid-stream the link is brought up again.
 * Frames are rendered into cached memory; only changed wire lines are copied
 * into the (write-combined) scanout buffers.
 */
#ifndef EPD_DRM_H
#define EPD_DRM_H

#include <stdint.h>
#include "epd-engine.h"

typedef struct epd_stream epd_stream;

typedef struct {
    uint64_t frames, late, links, updates, rail_drops, dead_links, slow_frames, slow_reads;   /* slow_reads: slow but read late (we were busy) */
    uint64_t warm_wakes;                    /* links that came up from warm idle (rails only), of links */
    double render_ms_max, render_ms_sum;    /* render + copy, per frame */
    double copy_ms_max, copy_ms_sum;        /* the copy into the scanout buffer alone */
    uint64_t words_copied;
    uint64_t gpu_frames, gpu_checked;       /* drive frames the GPU rendered / of those, checked equal to the CPU's */
    uint64_t gpu_late;                      /* GPU frames that took > GPU_LATE_MS (and finished) */
    uint64_t gpu_resets;                    /* GPU recovers that dropped one of our jobs (a full flash each) */
    uint64_t gpu_revives;                   /* abandoned (hung) GPUs back after their frame finished (gpu_revive) */
    double lag_ms_max;                      /* flip call after the previous flip event, back-to-back frames */
    double evt_age_ms_sum;                  /* flip event: arrival - its timestamp */
    double evt_age_ms_max;
    double gpu_ms_sum, gpu_ms_max;          /* GPU frames: state upload + render + finish */
    double check_ms_sum, check_ms_max;      /* gpu=check: a sampled frame's readback + compare */
    uint64_t state_n, state_px;             /* GPU per-pixel state packs (run starts/ends) and their pixels */
    double state_ms_sum, state_ms_max;      /* their CPU time (pack + upload call) */
    uint64_t evt_n;
    /* jit: frames that came to the JIT wait, by size (epd-jit.h: small,
     * mid, large, stagger) and the lead they used */
    uint64_t jit_n[4];
    double jit_lead_ms_sum[4];
    /* the step timeline: the hand-off (epd_stream_submit) split
     * into the wait for the inbox (or the lock) and the engine's epd_submit
     * on the drive thread; the stream thread's epd_schedule
     * and epd_advance (+ GPU finishing) under the lock, per rendered frame */
    uint64_t sub_n, sched_n;
    double sub_lock_ms_sum, sub_lock_ms_max, sub_tgt_ms_sum, sub_tgt_ms_max;
    double sched_ms_sum, sched_ms_max, adv_ms_sum, adv_ms_max;
    /* staggered cut steps (epd_stream_stagger): starts and ends,
     * their time (enter: the held steps armed; exit: the takeover), the
     * cut steps taken, the frames (one GPU pass + finish each) */
    uint64_t stag_chk_runs, stag_chk_frames, stag_chk_frames_bad, stag_chk_px_bad, stag_chk_state_bad;   /* stagger=check */
    uint64_t stag_chk_self, stag_chk_self_bad, stag_chk_drift;    /* its self-consistency (STG_SELF_EVERY) */
    uint64_t stag_entries, stag_exits, stag_subs, stag_frames, stag_held, stag_flushed, stag_end_quiet, stag_end_other;
    /* the lanes: rects armed, frames from the
     * evicts to their acks (summed over the runs), evicts taken over without
     * all acks, the runs' dma-buf sync time (ms, summed) */
    uint64_t stag_warms, stag_warm_px, stag_first;
    uint64_t stag_lane_owed;                /* fit: lane pixels owed to a GC16 (a grey of the plane) */
    /* the line map: lines left with WANT at a place (busy, an evict not
     * acked, evicting), lines that took WANT at a takeover (a lane target not
     * reached), WANT boxes given to the engine at a run's end or a GPU loss,
     * boxes the full queue refused (WANT kept, handed on later) */
    uint64_t stag_lane_wait, stag_take_want, stag_want_boxes, stag_want_full;
    /* updates on the run's armed lines: black/white partials that joined the
     * run (a popup's DU, a pen piece), exact ones that waited for its end */
    uint64_t stag_joined, stag_exact_wait;
    uint64_t stag_claim_lanes;              /* (host builds) I5 at the claim: exact updates started over lines not PARKED or with WANT (stays 0) */
    /* coexist=on, the engine beside the lanes: updates the engine started in
     * a stagger frame, mixed frames (lanes and LUT updates in one frame),
     * runs a mixed frame ended (where none are made: the either/or path);
     * (host builds) busy W pixels on a line not PARKED after a stagger
     * frame's claims and place (I5, stays 0); pixels of a mixed frame driven
     * by both the lanes and a LUT update (stays 0; host builds, and
     * stagger=check at ctl 4) */
    uint64_t stag_lut_claims, stag_mixed, stag_end_mixed, stag_busy_np, stag_mixed_both;
    /* coexist=on: an exact update's waits for its lines (the engine's
     * wait_lines, per schedule pass) by the reason: a line ARMED or
     * EVICTING, a PARKED line with WANT, a line changed within the rest
     * time while lanes run (young) */
    uint64_t stag_lw_lanes, stag_lw_want, stag_lw_young;
    /* coexist=on, rest per line while a run goes on (mixed frames): rest
     * evicts (every 4 frames, the lines whose age reached the rest time),
     * the lines they evicted, the lines taken over after their acks, of them
     * those that took WANT (a lane target not reached), rests left to the
     * run's end (no acks after the limit), run ends with every line rested
     * already (nothing to evict); their time (ms) */
    uint64_t stag_rest_evicts, stag_rest_lines, stag_rest_taken, stag_rest_want, stag_rest_late, stag_rest_ends;
    double stag_rest_ms_sum, stag_rest_ms_max;
    /* stagger=check at ctl 4, mixed frames the GPU made: frames compared
     * whole against the CPU reference (the twin's words OR the engine's; each
     * mixed frame and the 3 stagger frames after one), of them differing;
     * the hashes of the GPU's and the reference's frames, chained (equal
     * while every frame is); mixed frames into a scanout buffer whose last
     * frame was a direct one */
    uint64_t stag_mixed_chk, stag_mixed_bad, stag_mixed_hgpu, stag_mixed_href, stag_mixed_pdirect;
    uint64_t stag_lane_arms, stag_lane_ack_frames, stag_lane_ack_late, stag_lane_dskip, stag_lane_finarmed, stag_lane_par;
    /* ... run ends' evicts / takeovers on the pool, the evicts' time (ms) */
    uint64_t stag_lane_xpar, stag_evicts;
    /* the target phase (lane_place): [0] one part on the drive thread, [1]
     * in parts on the pool: phases, lines placed (WANT lines PARKED or
     * ARMED), time (ms, summed, max); the run start's phase alone (stag_enter:
     * its held steps): phases, lines, parts, ms */
    uint64_t stag_ph_n[2], stag_ph_lines[2], stag_ph_ent, stag_ph_ent_lines, stag_ph_ent_parts;
    double stag_ph_ms[2], stag_ph_ms_max[2], stag_ph_ent_ms_sum, stag_ph_ent_ms_max;
    double stag_lane_sync_ms_sum, stag_evict_ms_sum, stag_evict_ms_max;
    double stag_warm_ms_sum, stag_warm_ms_max;
    double stag_enter_ms_sum, stag_enter_ms_max, stag_exit_ms_sum, stag_exit_ms_max, stag_ms_sum, stag_ms_max, stag_sub_ms_sum, stag_sub_ms_max,
           stag_enter_cpu_ms_sum;
    /* the engine's (epd-engine.h) */
    uint64_t merged, superseded, wait_order, wait_pixel, wait_slot, ink_around, wait_lines;
    uint64_t lines_cut, owed_dup;           /* exact updates claimed without edge columns (owed), owed boxes dropped (a pending GC16 holds them) */
    int nrun_max, npend_max, nowed_max;
    /* the hand-off inbox (epd_stream_inbox): messages the drive
     * thread applied, the most in one drain, appends that waited for a slot
     * (the ring full: the drive thread stuck in link work) */
    uint64_t inbox_n, inbox_max, inbox_full;
} epd_stats;

/* hv: require the rails (1; the driver's hv parameter is set) or run without
 * them (0; dry run, nothing on the panel changes). */
epd_stream *epd_stream_open(const char *wbf_path, int celsius, int hv);
/* the content plane: grey[y * stride + x] the 8-bit grey of panel pixel
 * (x, y), for the whole panel, set once before the first submit (the
 * engine's epd_set_content). The stream reads it when it decides (a claim,
 * an arm), without a lock: the caller writes it at any time and owes, for
 * every write, a submit whose rect contains the written pixels. An update
 * may show content newer than its submit, never older */
void epd_stream_set_content(epd_stream *s, const uint8_t *grey, int stride);
/* an update of rect r (clipped) to the content plane's greys: its id, 0 if
 * empty or no content plane is set */
uint32_t epd_stream_submit(epd_stream *s, epd_rect r, int mode, int full);
/* a pen piece (the pen thread's DU): epd_submit_ink's rules (ink first: it
 * waits behind no other update's rect, never folds with one); on a
 * stagger run's lines it joins the run as any black/white partial */
uint32_t epd_stream_submit_ink(epd_stream *s, epd_rect r, int mode, int full);
/* ms until an update submitted over r now could start (what runs and waits
 * over r finishes; 0 = at once): glassine-epdd-desktop reads a motion run's next frame
 * just in time for it instead of every run_ms */
/* the last epd_stream_submit's parts in ms: the inbox's (or the lock's) wait, the engine's epd_submit */
void epd_stream_last_submit(epd_stream *s, double *lock_ms, double *tgt_ms);
int epd_stream_free_ms(epd_stream *s, epd_rect r);
/* whether an update submitted over r has not claimed yet (its content, the
 * content plane there, not read: a second content written over r now would
 * be the one it shows). glassine-epdd-desktop's grab waits on it (I10) */
int epd_stream_unclaimed(epd_stream *s, epd_rect r);
/* whether the pixels of r are busy: an update over r has not claimed, a LUT
 * update runs over r, or a stagger run's lanes hold lines under r (not every
 * line PARKED: from the run's first arm to its takeover). A second content
 * committed over r now would wait (I10). The policy's popup paint asks it
 * per rect (policy.area_busy) */
int epd_stream_busy(epd_stream *s, epd_rect r);
/* quiet(box) (design 4.3): every 16-px line under r PARKED with no WANT, no
 * pixel of r busy in W (a LUT update running there, payback too), and no line
 * under r changed for the rest time (stagger_linger: an arm, new lane
 * targets, a pen piece); an update over r not claimed yet counts as busy.
 * 1 = quiet: an exact update over r would claim at once. From the drive
 * thread's view without the stream lock (handoff=inbox): per 64-row band, so
 * it errs only toward "not quiet". Not used by the policy: with coexist=on
 * it sends an exact paint at once and the engine waits for quiet lines (the
 * rest per line, the edge rule). epd_stream_quiet_exact (host builds): the same
 * per line and pixel, under the lock, without the unclaimed updates (tests) */
int epd_stream_quiet(epd_stream *s, epd_rect r);
int epd_stream_quiet_exact(epd_stream *s, epd_rect r);
/* (host builds) how many 16-px lines of r are in each state (L's
 * EPD_LN_PARKED...; want: only those with WANT); zeros without the lanes */
void epd_stream_line_counts(epd_stream *s, epd_rect r, int want, long n[4]);
/* the engine's DC record (epd_dc_stats): largest |net drive frames|, pixels beyond limit */
void epd_stream_dc(epd_stream *s, int limit, int *max_abs, long *over);
/* the DC record (panel order, EPD_W x EPD_H) and the levels, copied under the lock */
/* op (may be NULL): the panel model, drive frames from black 0..*r (op_r) */
void epd_stream_dc_map(epd_stream *s, int16_t *dc, uint8_t *level, uint8_t *op, int *r);
/* matched cuts (epd_set_matched) on/off; pixels given a matched length so far */
void epd_stream_set_matched(epd_stream *s, int on);
void epd_stream_set_matched_rule(epd_stream *s, int from, int cap);    /* epd_set_matched_rule */
void epd_stream_set_nonblock(epd_stream *s, int on);                   /* epd_set_nonblock */
unsigned long long epd_stream_split_starts(epd_stream *s);
unsigned long long epd_stream_preempted(epd_stream *s); /* payback pixels taken by a newer step (preempt) */
unsigned long long epd_stream_flash_skipped(epd_stream *s); /* pixels flashes left alone (not stale, unchanged) */
unsigned long long epd_stream_absorbed(epd_stream *s);  /* waiting rests taken into a newer step (nonblock) */
void epd_stream_set_model(epd_stream *s, int optical, int track);   /* epd_set_model */
void epd_stream_set_heal(epd_stream *s, int min, int from);         /* epd_set_heal */
void epd_stream_set_heal_len(epd_stream *s, int n);                 /* epd_set_heal_len */
unsigned long long epd_stream_healed(epd_stream *s);                /* pixels healed so far */
void epd_stream_set_snap(epd_stream *s, int on);                    /* epd_set_snap */
unsigned long long epd_stream_snapped(epd_stream *s);               /* levels snapped so far */
void epd_stream_shortfall(epd_stream *s, int limit, double *mean, long *over);  /* epd_op_stats */
unsigned long long epd_stream_matched_px(epd_stream *s);
void epd_stream_assume(epd_stream *s, int level5);    /* only while idle */
void epd_stream_set_temp(epd_stream *s, int celsius);
void epd_stream_set_cut(epd_stream *s, int cut);
/* keep the link and rails up for ms (<= 5000) from now, bringing them up at
 * once if down: the first frame of the next update then goes out without the
 * ~75 ms bridge wake + rail power-good (call it on pen/touch input) */
void epd_stream_park(epd_stream *s, int on);   /* 1: sleep/pause: link fully down now, no warm idle */
void epd_stream_keepalive(epd_stream *s, int ms);
void epd_stream_wait_idle(epd_stream *s);
int epd_stream_save_levels(epd_stream *s, const char *path);   /* waits for idle */
int epd_stream_load_levels(epd_stream *s, const char *path);
void epd_stream_stats(epd_stream *s, epd_stats *out);
void epd_stream_stats_reset(epd_stream *s);           /* all counters and peaks to 0 */
/* CPU seconds the stream's threads used since they started: the drive thread,
 * the render workers together (where epdd's CPU goes) */
void epd_stream_cpu(epd_stream *s, double *drive_s, double *workers_s);
void epd_stream_close(epd_stream *s);                 /* waits for idle, link down */
/* raw drive frames (glassine-epd-bench): once the engine is idle, every frame is fn's
 * instead of the engine's until fn returns 0. fn gets the frame with the
 * last raw frame's drive bits cleared (the template's control bits kept) and
 * ORs its 2-bit phases (1 toward black, 2 toward white) into the low 16 bits
 * of the words it drives, widening dirty (wire lines [0], [1]) to cover them;
 * it runs in the stream thread, the lock not held. Its last frame (the one it
 * returns 0 for) must drive nothing: the panel may see the last frame again.
 * The engine's updates wait meanwhile. CPU frames only: -1 with the GPU on
 * (epd_stream_gpu) or a raw run already set; 0 set. epd_stream_wait_idle
 * returns once it ended. */
int epd_stream_raw(epd_stream *s, int (*fn)(void *arg, uint32_t *words, int dirty[2]), void *arg);
/* 1: the GPU hung and was abandoned (epd-drm.c gpu_abandon): until it comes
 * back (gpu_revive: its timed-out frame finished) or a reboot, the process
 * must not exec or exit (freeing the GPU's buffers would hang) */
void epd_stream_set_hv(epd_stream *s, int hv);    /* 0: dry run; from the next link up */
int epd_stream_gpu_dead(epd_stream *s);
/* 1 (once): the GPU hung while the engine state was on it; the levels are
 * assumed white now: the caller should flash the whole screen */
int epd_stream_levels_lost(epd_stream *s);
/* epd_stream_gpu: before epd_stream_open: 1 drive frames on the GPU (-DEPD_GPU builds), 2 + checked against the CPU,
                                   3 only the GPU's scanout buffers, the CPU renders (diagnosis) */
/* staggered cut steps (see epd-drm.c; -DEPD_GPU, GPU drive frames):
 * 1 on (default 0); ctl 1 the controller, pay its payback threshold */
/* epd_stream_stag_check: stagger=check: see epd-drm.c */
/* epd_stream_stag_direct: stagger_direct=: see epd-drm.c */
/* epd_stream_stag_warm: stagger_warm=on|off: see epd-drm.c (stag_warm) */
/* epd_stream_stag_entry: stagger_entry=first|engine: see epd-drm.c (stag_take) */
/* epd_stream_stag_stripe: stagger_stripe= */
/* epd_stream_stag_blocks: stagger_stripe=blocks */
/* epd_stream_stag_cellw, epd_stream_stag_cellh: stagger_stripe=cells[W[xH]] */
/* epd_stream_stag_cellord: stagger_stripe=wbayer: EPD_STAG_CORD_WBAYER */
/* epd_stream_stag_htop: hammer_top= */
/* epd_stream_gpu_hang_test: gpu_hang_test=1 (a test of the GPU's revive) */
/* epd_stream_stag_a21: stagger_a21= */
/* epd_stream_jit: 1: render each frame just before it is due (default) */
/* epd_stream_jit_size: 1: its lead by the next frame's size (epd-jit.h, default) / 0: one decaying max */
/* 1 a submit and
 * the engine knobs (cut, temp, matched, nonblock, model, heal, snap) are
 * messages the drive thread applies in order at the top of its loop; the
 * submitter never waits for the stream lock (which the drive thread holds
 * through epd_schedule, 10-16 ms per hand-off before). Then epd_stream_submit
 * returns the stream's own id for the update (nonzero; the engine's ids stay
 * inside), and epd_stream_free_ms reads a published view instead of
 * the engine. 0: the old direct path (live: glassine-epdd-desktop handoff=inbox|lock) */
#ifdef EPD_HOST
/* the host harness (-DEPD_HOST, test/epd-stream-test.c): every flipped scanout
 * buffer, every submit message applied (kind: 1), and
 * a sleep inside epd_schedule's locked stretch (a long claim) */
extern void (*epd_stream_host_flip)(uint32_t fb, const uint32_t *words, int lines);
extern void (*epd_stream_host_applied)(uint32_t id, int kind, epd_rect r);
extern int epd_stream_host_slow_sched_us;
/* coexist=on, who makes a frame with lanes and LUT updates (a mixed frame):
 * 0 (default) the GPU, as on the device; 1 the CPU reference: the lanes'
 * words of the GPU's frame (the stagger check holds them equal to the
 * twin's) OR the engine's (epd_render_rows); -1 nobody: a mixed frame ends
 * the run (the path of a GPU that makes none) */
extern int epd_stream_host_mixed;
#endif
/* knobs; defaults = the old behaviour (see epd-drm.c) */
/* epd_stream_nwork: 1..4 threads per frame's render/copy (default 4) */
/* epd_stream_rt_umin: uclamp.min of those threads, -1 = kernel RT default */
/* epd_stream_link_log: 1: log every link transition with its time */
/* epd_stream_link_warm_ms: warm idle after the linger (rails down, link up), ms; 0 off */
/* epd_stream_qos: -1 global cpu_dma_latency 0; -2 none; N: stream CPUs only, N us */
void epd_stream_set_rt_umin(epd_stream *s, int v);     /* applies to the running threads */
/* drive_overlap 1 = the engine's
 * epd_set_overlap(1): big claims go out as a job on the workers, effective
 * two frames on, the stream thread never waits for one (default 0; read at
 * the stream thread's loop top). With it or the engine's epd_claim_bands > 1
 * the stream thread runs at FIFO 51. epd_stream_s4: the counters as a line */
void epd_stream_s4(epd_stream *s, char *b, size_t n);

/* the update job.
 * epd_stream_upd_run: fn(arg, k) for every k < n, the caller taking parts
 * too, back when all ran. Parts are taken one at a time from a counter by the
 * caller and by idle workers; a worker serves a band part or a render/copy
 * part first (checked between update parts), so a claim or a frame waits at
 * most one update part. The stream thread never waits for an update job. A
 * second caller while a job runs (or n <= 1): every part on the caller.
 * epd_stream_upd_fifo: 1 while the daemon runs
 * update jobs at SCHED_FIFO (the stream thread then at 51, above them) */
void epd_stream_upd_run(epd_stream *s, void (*fn)(void *, int), void *arg, int n);
/* jobs run, parts taken by workers / by the caller, jobs refused (busy: serial) */
void epd_stream_upd_stats(epd_stream *s, unsigned long long *jobs, unsigned long long *wparts,
                          unsigned long long *cparts, unsigned long long *serial);
/* worker_rt: the frame workers' policy, 0 = SCHED_FIFO 50 (today), 1 =
 * SCHED_OTHER nice EPD_WORKER_NICE (rt_umin then not applied: a CFS thread
 * keeps the CFS default clamp). Live: a worker re-applies it at its next job */
#define EPD_WORKER_NICE (-10)

/* the drive thread's per-frame timing, default off
 * (off: a branch on the drive thread's own flag per timed spot). on: 1 / 0 /
 * -1 unchanged; every_s: the stderr summary's period (0 unchanged; default
 * 5); csv: NULL unchanged, "" or "off" closed, else a file one CSV row per
 * loop iteration goes to (opened by the drive thread, truncated) plus
 * <csv>.freq (the CPU frequency sampler's rows). A message through the inbox:
 * applied at the drive thread's next drain. While on, a non-RT helper thread
 * samples every cpufreq policy's scaling_cur_freq at 20 Hz (no sysfs read on
 * the FIFO thread). Field list and record types: epd-drm.c, "drive_prof". */
void epd_stream_prof(epd_stream *s, int on, int every_s, const char *csv);
/* the summary now, and the newest records (up to 1024 loop iterations + 256
 * end-to-end update records) as CSV into path (NULL: /run/glassine-epdd-desktop-frames.csv);
 * glassine-epdd-desktop's "stats" */
void epd_stream_prof_dump(epd_stream *s, const char *path);
/* end-to-end stamps (CLOCK_MONOTONIC s, 0 = not known) the next submits from
 * this thread carry: [0] the damage arrived, [1] its producer's fence seen,
 * [2] ingested (in the main thread's frame), [3] scanned, [4] committed.
 * Thread-local; NULL clears. Used only while drive_prof is on */
#define EPD_ORG_N 5
void epd_stream_set_origin(const double *org);
/* env (harness): GLASSINE_DRIVE_PROF=1 or =<csv path> turns it on at open */

#endif
