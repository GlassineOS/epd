/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-gpu — the engine's drive frames rendered on the Adreno (step 5).
 *
 * epd_render_rows as a fragment shader: one fragment per wire word, 8 pixels
 * each; per pixel phase = LUT[run frame][target << 5 | level] & 3 of the run
 * that owns it (busy = slot + 1), OR'd into the control template. The CPU keeps
 * scheduling (epd_submit / epd_schedule / epd_advance); the GPU gets the
 * per-pixel state where it changed (epd_gpu_state after a claim or a finish)
 * and each running update's current LUT frame (epd_gpu_render).
 *
 * The output is an RGBA8 texture of EPD_LINE x EPD_LINES texels whose bytes are
 * the frame's words in memory order (R = bits 0..7): the layout of the DRM
 * XRGB8888 buffer the link sends, so it can later be scanned out directly. */
#ifndef EPD_GPU_H
#define EPD_GPU_H

#include <stddef.h>
#include <stdint.h>
#include "epd-engine.h"
#include "epd-stagger.h"

typedef struct epd_gpu epd_gpu;
#define EPD_GPU_TARGETS 8

/* surfaceless EGL (Mesa) + GLES 3; NULL (and a message on stderr) on failure */
epd_gpu *epd_gpu_open(const epd_engine *e);
void epd_gpu_close(epd_gpu *g);
const char *epd_gpu_renderer(epd_gpu *g);
/* upload level/target/busy of panel rect r (after epd_schedule claimed or
 * epd_advance finished pixels there) */
void epd_gpu_state(epd_gpu *g, const epd_engine *e, epd_rect r);
extern double epd_gpu_prof_pack;    /* (epd_sched_prof) s spent packing in epd_gpu_state; the reader zeroes it */
/* Packs around the runs: epd_gpu_finishing before epd_advance (what ends
 * this frame leaves stale codes, nothing is packed), epd_gpu_starts after
 * epd_schedule (was[] = each slot's run id before it, 0 = idle): the rects
 * to epd_gpu_state for the runs that started (and a reused slot's stale
 * codes), merged, at most 2 * EPD_MAX_UPD */
void epd_gpu_finishing(epd_gpu *g, const epd_engine *e);
int epd_gpu_starts(epd_gpu *g, const epd_engine *e, const uint32_t *was, epd_rect *out);
/* its CPU half: r's per-pixel state codes into s (panel pixel (x, y) at
 * s[y * stride + x]; r is clipped and widened to multiples of 8 in x).
 * 0 = nothing (empty rect). Separate so the host tests check it without a
 * GPU. The codes live in W, a dma-buf the CPU writes in place and the
 * shader samples (the system dma-heap, else a udmabuf: the host's
 * stand-in; claim_state packed: the engine's own W), no upload; without
 * one epd_gpu_open fails. GLASSINE_DRIVE_STATE_FIN=idle: epd_gpu_finishing
 * writes IDLE instead of leaving stale codes (a measurement; the arrays
 * only). GLASSINE_DRIVE_STATE_FMT=8888: W as ABGR8888 (4 fetches a word)
 * instead of ABGR16161616 (2) */
int epd_gpu_pack_state(uint16_t *s, int stride, const epd_engine *e, epd_rect *r);
const char *epd_gpu_drive_state_of(const epd_gpu *g);   /* W's format + source */
/* Frames go into targets: 0 = a texture of the GPU's own (epd_gpu_open), more
 * from dma-bufs of EPD_LINE x EPD_LINES 32-bit words, rows pitch bytes apart
 * (the DRM scanout buffers: the frame lands where the link reads it, row
 * padding untouched). The GPU sees such a buffer flat, 4096 bytes per row, so
 * size must reach the next multiple of 4096 past its last line (allocate
 * EPD_GPU_EXTRA_LINES more lines than the display shows). -1 on failure. */
#define EPD_GPU_EXTRA_LINES 4
int epd_gpu_target_dmabuf(epd_gpu *g, int fd, int pitch, size_t size);
/* the next drive frame of every running update (as epd_render) into target;
 * queued, not waited for. Each target is only redrawn where updates run now
 * or ran when it was drawn last, so a target must receive every frame it is
 * meant to show (as epd_render's buffer). */
void epd_gpu_render(epd_gpu *g, const epd_engine *e, int target);
/* waits for the queued frames, at most timeout_ms: 0 done, -1 the GPU did not
 * finish (hung: a CP fault left no fence ever signalling; after -1 the
 * context must be abandoned, never closed: freeing its buffers waits for the
 * dead fences in the kernel, uninterruptibly) */
int epd_gpu_finish(epd_gpu *g, int timeout_ms);
/* after a -1 (a hung frame or claim): 1 if the GPU since finished everything
 * of ours (the timed-out fence signalled: the context can be used again, its
 * targets are drawn whole next time, the per-pixel state must go up again);
 * 0: still in flight (look again later). Never blocks */
int epd_gpu_revive(epd_gpu *g);
int epd_gpu_error(epd_gpu *g);        /* GL error since the last call (0 = none) */
/* target's frame, EPD_WORDS words (waits; a dma-buf target is read through
 * the GPU, never through its write-combined CPU mapping) */
void epd_gpu_read(epd_gpu *g, int target, uint32_t *words);

/* per-pass profile (tests): with epd_gpu_prof_on the GPU is finished after
 * each stagger frame's pass and its seconds added to epd_gpu_prof[pass]
 * (CLAIM: the compute pass, FIN: the template pass) */
enum { EPD_GPU_PROF_CLAIM, EPD_GPU_PROF_FIN, EPD_GPU_PROF_N };
extern double epd_gpu_prof[EPD_GPU_PROF_N];
/* Staggered cut steps (epd-stagger.h) on the GPU, the lanes: one compute
 * pass per frame (one invocation per wire word) on the engine's D and T
 * (claim_state packed with D/T dma-bufs; any group layout, the blue noise
 * too) + the drive shader's template pass; bit-exact with epd_stag_rows.
 * open: GLES 3.1 and the lanes (0; -1 no GLES 3.1, -2 a setup failed: a
 * shader, -3 no lanes: not claim_state packed, or D/T not dma-bufs); target: the rect noted for the tile skip
 * (the CPU writes T and syncs it: epd_dmabuf_sync); frame: frame f's words
 * into target, the GPU's state stepped (queued, as epd_gpu_render:
 * epd_gpu_finish waits); read: the cold state over r from D's map into
 * s->cold, hot: also all of s->hot and the acks into s->ack (tests,
 * stagger=check; waits). All queued in order: no waits but read's */
int epd_gpu_stag_open(epd_gpu *g);
void epd_gpu_stag_target(epd_gpu *g, epd_rect r);
/* the last epd_gpu_stag_frame: -1 not a ctl 4 frame (ctl 3 reads T in its own
 * passes), 0 a ctl 4 frame that dispatched no pack (nothing of it reads T),
 * 1 one that did (it reads T over the noted rects' bounds). Early target jobs
 * (lane_early) write T while a frame of the second kind is in flight */
int epd_gpu_stag_packed(epd_gpu *g);
/* the tile skip: a workgroup tile with no work for G frames, no target or
 * state change and the same params skips the pass (its no-drive output
 * only); exact (the same state as without). 1 on, 0 off, -1: GLASSINE_STAG_TSKIP */
/* LEAD : each stagger compute pass one leading workgroup row
 * into scratch rows (the A509's lost wave lands there). 1 on, 0 off, -1:
 * GLASSINE_STAG_LEAD (default off); read at epd_gpu_stag_open (the scratch rows) */
/* cells (epd_stag_par.cellw) with SWY 64: a tile's cells run in
 * rank order (a wave one group). 1 on, 0 in place (timing), -1: GLASSINE_STAG_CREMAP
 * (default on); the same results either way */
/* frames straight into the target's image (1, GLASSINE_STAG_DIRECT default) or
 * through the words texture and the emit pass into its framebuffer (0): the
 * composed program (the template | the lanes' words | the LUT term over a
 * LUT box, empty but in mixed frames), over the emit box (this frame's boxes
 * and what the last frame wrote into that target) */
void epd_gpu_stag_set_direct(epd_gpu *g, int on);
/* Mixed frames (lanes and LUT updates in one frame): mixed_ok: 1
 * when this GPU makes them (the composed emit program and the ctl 4 planes;
 * a frame of another ctl makes none). mix: the next epd_gpu_stag_frame is a
 * mixed frame of e's running updates: their LUT rows uploaded now, before
 * any dispatch of that frame, and W cleaned; that frame (ctl 4 only) writes
 * the drive's words into WD (never into the target by image store), then
 * the composed pass over the emit box, its LUT term over their box; no
 * timer query in it. 0, or -1 (not mixed_ok: nothing done). frame returns 1
 * for a mixed frame into a target whose last frame was a direct one (the
 * emit box rule's case; tests count it), else 0 */
int epd_gpu_stag_mixed_ok(epd_gpu *g);
int epd_gpu_stag_mix(epd_gpu *g, const epd_engine *e);
int epd_gpu_stag_frame(epd_gpu *g, const epd_stag_par *p, uint32_t f, int target);
void epd_gpu_stag_read(epd_gpu *g, epd_stag *s, epd_rect r, int hot);
/* lanes_park: H all parked, every ack 1 (the open does it; after a loss).
 * acks: rows [y0, y1) of the acks (a byte a word, EPD_W / 8 a row, 1 | tog
 * << 1 = parked with that tog), after the frames' fence; 0 / -1 (not open) */
void epd_gpu_stag_lanes_park(epd_gpu *g);
int epd_gpu_stag_acks(epd_gpu *g, uint8_t *ack, int y0, int y1);
/* stagger_ctl 4 (epd-bp4.h; lanes only): the planes' textures and programs
 * (0; -1 not available: a ctl 4 frame runs ctl 3); the planes as RGBA32UI
 * texels, BP_NK x 8 EPD_H (u: BP_NK * 8 * EPD_H * 4 words; tests, check);
 * with epd_gpu_stag_timer the GPU ms of the pack, the visit, the drive, and
 * the frames ([3]) */
int epd_gpu_bp4_open(epd_gpu *g);
void epd_gpu_bp4_read(epd_gpu *g, uint32_t *u);
extern double epd_gpu_bp4_ms[4];
/* (tests) with epd_gpu_stag_timer, each frame waits for its GPU timer queries
 * (GL_EXT_disjoint_timer_query) and adds the pass's and the template pass's
 * GPU ms to epd_gpu_stag_ms[0], [1]; [2] counts the frames. A frame goes
 * straight into its target (image stores, GL_EXT_EGL_image_storage) once the
 * target was drawn whole; GLASSINE_STAG_DIRECT=0: through the emit pass. A
 * ctl 4 frame has no timer queries, in the emit pass either, unless
 * GLASSINE_BP4_TIMER=1 */
extern double epd_gpu_stag_ms[3];

#endif
