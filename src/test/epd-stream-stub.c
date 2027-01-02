/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-stream-stub — epd-drm.c's API without a panel, for host runs of the
 * whole glassine-epdd-desktop (the sway host test, ../../sway/host-test.sh EPDD=1): every
 * submitted update is logged ("SUBMIT id mode x,y wxh full") and copied into
 * a panel image; $STUB_OUT/panel.pgm is rewritten after each (1872x1404
 * panel order, as the "shot" FIFO command writes it). Updates finish at once. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../epd-drm.h"

#define PW 1872
#define PH 1404
struct epd_stream { uint32_t id; uint8_t *img; epd_stats st; const uint8_t *g; int gs; };
/* epd-drm.c's knobs, from the same list (epd-knobs.h): the daemon sets and
 * prints them; nothing here reads them */
EPD_KNOBS_DRM(EPD_KNOB_DEFINE)

static long long ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000LL + t.tv_nsec / 1000000;
}

epd_stream *epd_stream_open(const char *wbf_path, int celsius, int hv)
{
    epd_stream *s = calloc(1, sizeof *s);
    s->img = malloc((size_t)PW * PH);
    memset(s->img, 0xff, (size_t)PW * PH);
    fprintf(stderr, "stub: engine open (%s, %d C, hv %d)\n", wbf_path, celsius, hv);
    return s;
}

void epd_stream_set_content(epd_stream *s, const uint8_t *grey, int stride) { s->g = grey; s->gs = stride; }

/* (weak, like epd_stream_unclaimed: epdd-defer-test has its own) */
__attribute__((weak)) uint32_t epd_stream_submit(epd_stream *s, epd_rect r, int mode, int full)
{
    if (!s->g) return 0;
    for (int y = r.y; y < r.y + r.h; y++) memcpy(s->img + (size_t)y * PW + r.x, s->g + (size_t)y * s->gs + r.x, r.w);
    s->st.updates++;
    fprintf(stderr, "%6lld SUBMIT %u mode %d %d,%d %dx%d%s\n", ms() % 1000000, ++s->id, mode, r.x, r.y, r.w, r.h, full ? " full" : "");
    static FILE *dump;                  /* STUB_DUMP=FILE: the panel image after each update, raw (sway/band-dots.py) */
    if (!dump && getenv("STUB_DUMP")) dump = fopen(getenv("STUB_DUMP"), "w");
    if (dump) { fwrite(s->img, 1, (size_t)PW * PH, dump); fflush(dump); fprintf(stderr, "DUMP %u mode %d\n", s->id, mode); }
    const char *d = getenv("STUB_OUT");
    if (d) {
        char p[512], q[520];
        snprintf(p, sizeof p, "%s/panel.pgm.tmp", d);
        snprintf(q, sizeof q, "%s/panel.pgm", d);
        FILE *f = fopen(p, "w");
        if (f) {
            fprintf(f, "P5 %d %d 255\n", PW, PH);
            fwrite(s->img, 1, (size_t)PW * PH, f);
            fclose(f);
            rename(p, q);
        }
    }
    return s->id;
}
/* (a pen piece: the stub draws it as any update) */
__attribute__((weak)) uint32_t epd_stream_submit_runend(epd_stream *s, epd_rect r, int mode, int full) { return epd_stream_submit(s, r, mode, full); }
__attribute__((weak)) uint32_t epd_stream_submit_ink(epd_stream *s, epd_rect r, int mode, int full) { return epd_stream_submit(s, r, mode, full); }
__attribute__((weak)) int epd_stream_steps_whole(epd_stream *s) { (void)s; return 0; }

void epd_stream_cpu(epd_stream *s, double *drive_s, double *workers_s) { (void)s; *drive_s = *workers_s = 0; }
void epd_stream_dc(epd_stream *s, int limit, int *max_abs, long *over) { (void)s; (void)limit; *max_abs = 0; *over = 0; }
void epd_stream_dc_map(epd_stream *s, int16_t *dc, uint8_t *level, uint8_t *op, int *r) { (void)s; (void)dc; (void)level; (void)op; (void)r; }
void epd_stream_pay_stats(epd_stream *s, epd_pay_stats *o) { (void)s; memset(o, 0, sizeof *o); }
void epd_stream_set_matched(epd_stream *s, int on) { (void)s; (void)on; }
void epd_stream_set_matched_rule(epd_stream *s, int from, int cap) { (void)s; (void)from; (void)cap; }
void epd_stream_set_nonblock(epd_stream *s, int on) { (void)s; (void)on; }
unsigned long long epd_stream_split_starts(epd_stream *s) { (void)s; return 0; }
unsigned long long epd_stream_absorbed(epd_stream *s) { (void)s; return 0; }
unsigned long long epd_stream_preempted(epd_stream *s) { (void)s; return 0; }
unsigned long long epd_stream_flash_skipped(epd_stream *s) { (void)s; return 0; }
void epd_stream_set_model(epd_stream *s, int optical, int track) { (void)s; (void)optical; (void)track; }
void epd_stream_set_heal(epd_stream *s, int min, int from) { (void)s; (void)min; (void)from; }
void epd_stream_set_heal_len(epd_stream *s, int n) { (void)s; (void)n; }
unsigned long long epd_stream_healed(epd_stream *s) { (void)s; return 0; }
void epd_stream_set_snap(epd_stream *s, int on) { (void)s; (void)on; }
unsigned long long epd_stream_snapped(epd_stream *s) { (void)s; return 0; }
void epd_stream_shortfall(epd_stream *s, int limit, double *mean, long *over) { (void)s; (void)limit; *mean = 0; *over = 0; }
unsigned long long epd_stream_matched_px(epd_stream *s) { (void)s; return 0; }
int epd_stream_free_ms(epd_stream *s, epd_rect r) { (void)s; (void)r; return 0; }   /* updates finish at once */
__attribute__((weak)) int epd_stream_unclaimed(epd_stream *s, epd_rect r) { (void)s; (void)r; return 0; }
void epd_stream_last_submit(epd_stream *s, double *l, double *t) { (void)s; *l = *t = 0; }
void epd_stream_assume(epd_stream *s, int level5) { (void)s; (void)level5; }
void epd_stream_set_temp(epd_stream *s, int celsius) { (void)s; (void)celsius; }
void epd_stream_set_cut(epd_stream *s, int cut) { (void)s; (void)cut; }
void epd_stream_keepalive(epd_stream *s, int ms_) { (void)s; (void)ms_; }
void epd_stream_wait_idle(epd_stream *s) { (void)s; }
int epd_stream_save_levels(epd_stream *s, const char *path) { (void)s; (void)path; return -1; }
int epd_stream_load_levels(epd_stream *s, const char *path) { (void)s; (void)path; return -1; }
void epd_stream_stats(epd_stream *s, epd_stats *out) { *out = s->st; }
void epd_stream_stats_reset(epd_stream *s) { memset(&s->st, 0, sizeof s->st); }
void epd_stream_close(epd_stream *s) { if (s) { free(s->img); free(s); } }
void epd_stream_set_hv(epd_stream *s, int hv) { (void)s; (void)hv; }
int epd_stream_levels_lost(epd_stream *s) { (void)s; return 0; }
int epd_stream_gpu_dead(epd_stream *s) { (void)s; return 0; }
void epd_stream_set_rt_umin(epd_stream *s, int v) { (void)s; (void)v; }
void epd_stream_park(epd_stream *s, int on) { (void)s; (void)on; }
/* drive_prof and the stagger cells : nothing to profile or shape here */
void epd_stream_prof(epd_stream *s, int on, int every_s, const char *csv) { (void)s; (void)on; (void)every_s; (void)csv; }
void epd_stream_prof_dump(epd_stream *s, const char *path) { (void)s; (void)path; }
void epd_stream_set_origin(const double *org) { (void)org; }
int epd_stag_cells_parse(const char *s, int *w, int *h) { (void)s; (void)w; (void)h; return -1; }
/* (the update job, as no-ops) */
void epd_stream_s4(epd_stream *s, char *b, size_t n) { (void)s; if (n) b[0] = 0; }
void epd_stream_upd_run(epd_stream *s, void (*fn)(void *, int), void *arg, int n) { (void)s; for (int k = 0; k < n; k++) fn(arg, k); }
void epd_stream_upd_stats(epd_stream *s, unsigned long long *jobs, unsigned long long *wparts,
                          unsigned long long *cparts, unsigned long long *serial)
{
    (void)s;
    *jobs = *wparts = *cparts = *serial = 0;
}
