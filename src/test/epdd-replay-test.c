/* SPDX-License-Identifier: GPL-2.0-or-later
 * Copyright GlassineOS contributors
 * epdd-replay-test: a recorded session through the whole glassine-epdd-desktop,
 * and every call it makes to the panel written out, to compare one build of the
 * daemon with another.
 *
 * The daemon's own main() runs (linked with epd-stream-stub.c, compiled with
 * -Dmain=desktop_main). This file is everything around it, through the linker's
 * --wrap (run.sh has the list):
 *  - sway: the other end of the frame socket (grey and XRGB memfd buffers,
 *    damage, content hints, the pointer), the control lines as the FIFO reads
 *    them, and a touchscreen;
 *  - time: CLOCK_MONOTONIC is virtual and passes only in the main thread's
 *    poll(), so a run takes no real time and every run is the same;
 *  - the panel: the stream's calls are recorded, with a model of the engine
 *    behind them (an update claims at a frame boundary once nothing earlier
 *    over its pixels waits or runs, then runs for its waveform's time). The grey
 *    content of an update's area is hashed when it is submitted and again when
 *    it claims (that is when the engine reads it);
 *  - the host's /run, /dev, /sys and /etc/glassine: not touched.
 * Left out: the pen (its thread is not on the virtual clock), dma-buf frames
 * (they need a GPU) and dizzy dithering.
 *
 *   epdd-replay-test DIR OUT   DIR: an empty directory, OUT: the record */
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <linux/input.h>
#include <linux/ioctl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include "../epd-drm.h"
#include "../glassine-epd-output-proto.h"

int desktop_main(int argc, char **argv);

#define PW 1872                 /* panel (landscape): sway's R8 buffers */
#define PH 1404
#define SW PH                   /* the screen (portrait): damage, hints, content */
#define SH PW
#define CTL "/run/glassine-epdd-desktop.ctl"
#define EINK "/etc/glassine/eink.conf"

static FILE *rec;
static char eink[256];
static pthread_t main_th;
static int64_t vnow = 1000;
static const uint8_t *content;  /* the daemon's content plane (PW wide) */

static void die(const char *what) { perror(what); exit(2); }

static void out(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    fprintf(rec, "%7lld ", (long long)vnow);
    vfprintf(rec, fmt, ap);
    fputc('\n', rec);
    va_end(ap);
}

/* ---- the virtual clock ---- */
int __real_clock_gettime(clockid_t c, struct timespec *t);
int __wrap_clock_gettime(clockid_t c, struct timespec *t)
{
    if (c != CLOCK_MONOTONIC) return __real_clock_gettime(c, t);
    int64_t v = __atomic_load_n(&vnow, __ATOMIC_RELAXED);
    t->tv_sec = v / 1000;
    t->tv_nsec = (v % 1000) * 1000000;
    return 0;
}

/* ---- the panel ---- */
static uint64_t hash(const uint8_t *p, int stride, int w, int h)
{
    uint64_t v = 1469598103934665603ull;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) v = (v ^ p[(size_t)y * stride + x]) * 1099511628211ull;
    return v;
}
#define FRAME_MS 12
#define NUPD 4096
static struct { epd_rect r; int mode, full, claimed; int64_t end; } u[NUPD];
static int nu, first_live;
static int nfull;               /* submits that drive every pixel (epd_submit full 1) */

static int ov(epd_rect a, epd_rect b) { return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h; }
static int dur(int i)
{
    int b = EPD_MODE_BASE(u[i].mode);
    if (b == EPD_GC16 || b == EPD_MELT) return u[i].full == 1 || u[i].full == 3 ? 1000 : 600;
    return b == EPD_DU4 ? 250 : b == EPD_DU ? 150 : 110;
}
static uint64_t area_hash(epd_rect r) { return hash(content + (size_t)r.y * PW + r.x, PW, r.w, r.h); }
static void engine_tick(void)
{
    while (first_live < nu && u[first_live].claimed && u[first_live].end <= vnow) first_live++;
    if (vnow % FRAME_MS) return;
    for (int i = first_live; i < nu; i++) {
        if (u[i].claimed) continue;
        int ok = 1;
        for (int j = first_live; j < i && ok; j++) ok = !((!u[j].claimed || u[j].end > vnow) && ov(u[j].r, u[i].r));
        if (!ok) continue;
        u[i].claimed = 1;
        u[i].end = vnow + dur(i);
        out("claim  #%d grey %016llx", i + 1, (unsigned long long)area_hash(u[i].r));
    }
}
static uint32_t submit(const char *how, epd_rect r, int mode, int full)
{
    if (!content || nu == NUPD || r.x < 0 || r.y < 0 || r.w <= 0 || r.h <= 0 || r.x + r.w > PW || r.y + r.h > PH) {
        out("BAD submit%s %d,%d %dx%d", how, r.x, r.y, r.w, r.h);
        return 0;
    }
    u[nu].r = r;
    u[nu].mode = mode;
    u[nu].full = full;
    nfull += full == 1;
    out("submit%s #%d mode %#x full %d %d,%d %dx%d grey %016llx", how, nu + 1, (unsigned)mode, full, r.x, r.y, r.w, r.h,
        (unsigned long long)area_hash(r));
    return (uint32_t)++nu;
}
uint32_t __wrap_epd_stream_submit(epd_stream *s, epd_rect r, int mode, int full) { (void)s; return submit("", r, mode, full); }
uint32_t __wrap_epd_stream_submit_ink(epd_stream *s, epd_rect r, int mode, int full) { (void)s; return submit("-ink", r, mode, full); }
uint32_t __wrap_epd_stream_submit_runend(epd_stream *s, epd_rect r, int mode, int full) { (void)s; return submit("-runend", r, mode, full); }
int __wrap_epd_stream_free_ms(epd_stream *s, epd_rect r)
{
    (void)s;
    int64_t end = vnow;
    for (int i = first_live; i < nu; i++) {
        if (!ov(u[i].r, r)) continue;
        int64_t e = u[i].claimed ? u[i].end : (end > vnow ? end : vnow + FRAME_MS) + dur(i);
        if (e > end) end = e;
    }
    return (int)(end - vnow);
}
int __wrap_epd_stream_unclaimed(epd_stream *s, epd_rect r)
{
    (void)s;
    for (int i = first_live; i < nu; i++) if (!u[i].claimed && ov(u[i].r, r)) return 1;
    return 0;
}
epd_stream *__real_epd_stream_open(const char *wbf, int celsius, int hv);
epd_stream *__wrap_epd_stream_open(const char *wbf, int celsius, int hv)
{
    out("open %d C hv %d", celsius, hv);
    return __real_epd_stream_open(wbf, celsius, hv);
}
void __wrap_epd_stream_set_content(epd_stream *s, const uint8_t *grey, int stride)
{
    (void)s;
    content = grey;
    out("set_content stride %d", stride);
}
#define CALL1(name) void __wrap_epd_stream_##name(epd_stream *s, int a) { (void)s; out(#name " %d", a); }
#define CALL2(name) void __wrap_epd_stream_##name(epd_stream *s, int a, int b) { (void)s; out(#name " %d %d", a, b); }
CALL1(set_cut) CALL1(set_temp) CALL1(park) CALL1(keepalive) CALL1(set_matched) CALL1(set_nonblock)
CALL1(set_heal_len) CALL1(set_snap) CALL1(set_hv)
CALL2(set_matched_rule) CALL2(set_heal) CALL2(set_model)
void __wrap_epd_stream_close(epd_stream *s) { (void)s; out("close"); }

/* ---- the host's files ---- */
static int under(const char *p, const char *dir) { return !strncmp(p, dir, strlen(dir)); }
static int hidden(const char *p) { return under(p, "/run/") || under(p, "/dev/") || under(p, "/sys/") || under(p, "/etc/glassine"); }
static int ctl_pipe[2], touch_pipe[2];

int __real_open(const char *p, int flags, ...);
int __wrap_open(const char *p, int flags, ...)
{
    va_list ap;
    va_start(ap, flags);
    int mode = flags & O_CREAT ? va_arg(ap, int) : 0;
    va_end(ap);
    if (!strcmp(p, CTL)) return dup(ctl_pipe[0]);
    if (!strcmp(p, "/dev/input/event0")) return dup(touch_pipe[0]);
    if (hidden(p)) { errno = ENOENT; return -1; }
    return __real_open(p, flags, mode);
}
FILE *__real_fopen(const char *p, const char *mode);
FILE *__wrap_fopen(const char *p, const char *mode)
{
    if (!strcmp(p, EINK)) return __real_fopen(eink, mode);
    if (hidden(p)) { errno = ENOENT; return NULL; }
    return __real_fopen(p, mode);
}
int __real_stat(const char *p, struct stat *st);
int __wrap_stat(const char *p, struct stat *st)
{
    if (!strcmp(p, EINK)) {
        int r = __real_stat(eink, st);
        st->st_mtim = (struct timespec){ 1, 0 };
        return r;
    }
    if (hidden(p)) { errno = ENOENT; return -1; }
    return __real_stat(p, st);
}
int __real_mkdir(const char *p, mode_t m);
int __wrap_mkdir(const char *p, mode_t m) { return hidden(p) ? 0 : __real_mkdir(p, m); }
int __real_chown(const char *p, uid_t o, gid_t g);
int __wrap_chown(const char *p, uid_t o, gid_t g) { return hidden(p) ? 0 : __real_chown(p, o, g); }
int __real_chmod(const char *p, mode_t m);
int __wrap_chmod(const char *p, mode_t m) { return hidden(p) ? 0 : __real_chmod(p, m); }
int __real_unlink(const char *p);
int __wrap_unlink(const char *p) { return hidden(p) ? 0 : __real_unlink(p); }
int __wrap_mkfifo(const char *p, mode_t m) { (void)p; (void)m; return 0; }
int __wrap_glob(const char *p, int f, int (*e)(const char *, int), glob_t *g) { (void)p; (void)f; (void)e; (void)g; return GLOB_NOMATCH; }

/* ---- the touchscreen: one fake /dev/input/event0 (the pen's thread sees none) ---- */
static int input_dir, input_pos;
DIR *__real_opendir(const char *p);
DIR *__wrap_opendir(const char *p)
{
    if (strcmp(p, "/dev/input")) return __real_opendir(p);
    if (!pthread_equal(pthread_self(), main_th)) return NULL;
    input_pos = 0;
    return (DIR *)&input_dir;
}
struct dirent *__real_readdir(DIR *d);
struct dirent *__wrap_readdir(DIR *d)
{
    static struct dirent e;
    if (d != (DIR *)&input_dir) return __real_readdir(d);
    if (input_pos++) return NULL;
    strcpy(e.d_name, "event0");
    return &e;
}
int __real_closedir(DIR *d);
int __wrap_closedir(DIR *d) { return d == (DIR *)&input_dir ? 0 : __real_closedir(d); }
int __real_ioctl(int fd, unsigned long req, ...);
int __wrap_ioctl(int fd, unsigned long req, ...)
{
    va_list ap;
    va_start(ap, req);
    void *arg = va_arg(ap, void *);
    va_end(ap);
    if (_IOC_TYPE(req) != 'E') return __real_ioctl(fd, req, arg);
    if (_IOC_NR(req) == _IOC_NR(EVIOCGNAME(0))) { snprintf(arg, _IOC_SIZE(req), "Glassine Touch"); return 0; }
    if (req == EVIOCGABS(ABS_MT_POSITION_X) || req == EVIOCGABS(ABS_MT_POSITION_Y)) {
        struct input_absinfo *a = arg;
        memset(a, 0, sizeof *a);
        a->maximum = req == EVIOCGABS(ABS_MT_POSITION_X) ? SW - 1 : SH - 1;
        return 0;
    }
    memset(arg, 0, _IOC_SIZE(req));
    return 0;
}
static void ev(int type, int code, int value)
{
    struct input_event e = { .type = type, .code = code, .value = value };
    if (write(touch_pipe[1], &e, sizeof e) != sizeof e) die("touch");
}

/* ---- sway ---- */
#define NBUF 3
static int sway = -1, curb, seq;
static uint8_t *gbuf[NBUF];             /* R8, panel order */
static uint32_t *xbuf;                  /* XRGB, portrait */
static uint8_t pic[SH][SW];             /* what is on sway's output */
static uint8_t *curmem;

static void msg_send(const struct glassine_epd_msg *m, int fd)
{
    struct iovec iov = { (void *)m, sizeof *m };
    union { char b[CMSG_SPACE(sizeof(int))]; struct cmsghdr a; } c;
    struct msghdr mh = { .msg_iov = &iov, .msg_iovlen = 1 };
    if (fd >= 0) {
        mh.msg_control = c.b;
        mh.msg_controllen = sizeof c.b;
        struct cmsghdr *cm = CMSG_FIRSTHDR(&mh);
        cm->cmsg_level = SOL_SOCKET;
        cm->cmsg_type = SCM_RIGHTS;
        cm->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(cm), &fd, sizeof fd);
    }
    if (sendmsg(sway, &mh, MSG_DONTWAIT) < 0) die("sendmsg");
}
static void *memfd(size_t len, int *fd)
{
    *fd = memfd_create("epdd-replay", MFD_CLOEXEC | MFD_ALLOW_SEALING);
    if (*fd < 0 || ftruncate(*fd, len)) die("memfd");
    void *p = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, *fd, 0);
    if (p == MAP_FAILED) die("mmap");
    return p;
}
static void sway_connect(void)
{
    sway = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    snprintf(sa.sun_path, sizeof sa.sun_path, "%s", getenv("GLASSINE_EPD_SOCK"));
    if (sway < 0 || connect(sway, (struct sockaddr *)&sa, sizeof sa)) die("connect");
    msg_send(&(struct glassine_epd_msg){ .type = GLASSINE_EPD_HELLO,
             .seq = GLASSINE_EPD_CAP_NEXT | GLASSINE_EPD_CAP_LUM | GLASSINE_EPD_CAP_HINT }, -1);
    for (int i = 0; i < NBUF; i++) {
        int fd;
        gbuf[i] = memfd((size_t)PW * PH, &fd);
        msg_send(&(struct glassine_epd_msg){ .type = GLASSINE_EPD_BUF, .id = i + 1, .width = PW, .height = PH,
                 .stride = PW, .format = 0x20203852u /* R8 */ }, fd);
        close(fd);
    }
}
static void answers(void)
{
    struct glassine_epd_msg m;
    while (sway >= 0 && recv(sway, &m, sizeof m, MSG_DONTWAIT) > 0)
        out("to sway: %s %u", m.type == GLASSINE_EPD_DONE ? "DONE" : m.type == GLASSINE_EPD_NEXT ? "NEXT" : "other",
            m.type == GLASSINE_EPD_DONE || m.type == GLASSINE_EPD_NEXT ? m.seq : m.type);
}

/* ---- the pictures (made up) ---- */
typedef struct { int x, y, w, h; } rect;
static void fill(rect r, int v) { for (int y = r.y; y < r.y + r.h; y++) memset(pic[y] + r.x, v, r.w); }
static unsigned mix(unsigned a) { a ^= a >> 13; a *= 0x5bd1e995u; return a ^ (a >> 15); }
static void glyph(int x, int y, unsigned c)
{
    for (int j = 0; j < 24; j++)
        for (int i = 0; i < 14; i++)
            if (mix(c * 401 + (j / 3) * 17 + i / 3) % 5 < 2) pic[y + j][x + i] = 0;
}
/* a document's pixel: lines of text, a grey picture now and then */
static uint8_t doc(unsigned n, int x, int y)
{
    int block = y / 320;
    if (mix(n * 31 + block) % 4 == 0 && y % 320 < 220 && x > 200 && x < 1100) return (uint8_t)((x / 60 + y / 40) % 14 * 17 + 17);
    if (y % 40 < 24 && x > 80 && x < SW - 80 && x % 18 < 14)
        return mix(n * 977 + (y / 40) * 131 + (x / 18) * 7 + ((y % 40) / 3) * 3 + (x % 18) / 3) % 5 < 2 ? 0x00 : 0xff;
    return 0xff;
}
static void page(unsigned n, int off)
{
    for (int y = 64; y < SH; y++)
        for (int x = 0; x < SW; x++) pic[y][x] = doc(n, x, y - 64 + off);
}
static void bar(void)
{
    fill((rect){ 0, 0, SW, 64 }, 0xee);
    for (int i = 0; i < 6; i++) glyph(40 + 40 * i, 20, 100 + i);
}

/* ---- the frames ---- */
static void frame(int n, const rect *r, int kind, rect where)
{
    uint8_t *b = gbuf[curb];
    for (int y = 0; y < SH; y++)
        for (int x = 0; x < SW; x++) b[(size_t)x * PW + (PW - 1 - y)] = pic[y][x];
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_FRAME, .id = curb + 1, .seq = ++seq, .nrect = n, .stride = kind };
    for (int i = 0; i < n; i++) m.rect[i] = (struct glassine_epd_rect){ PW - r[i].y - r[i].h, r[i].x, r[i].h, r[i].w };
    if (kind) m.rect[n] = (struct glassine_epd_rect){ PW - where.y - where.h, where.x, where.h, where.w };
    out("frame %d, %d rects (first %d,%d %dx%d) said %d", seq, n, r[0].x, r[0].y, r[0].w, r[0].h, kind);
    msg_send(&m, -1);
    curb = (curb + 1) % NBUF;
}
static void damage(rect r) { frame(1, &r, 0, r); }
static const rect whole = { 0, 0, SW, SH }, body = { 0, 64, SW, SH - 64 };

static void ctl(const char *line)
{
    out("ctl %s", line);
    if (write(ctl_pipe[1], line, strlen(line)) < 0 || write(ctl_pipe[1], "\n", 1) < 0) die("ctl");
}

/* ---- the session ---- */
/* one step: at its time `fn(arg)` runs, between two of the daemon's polls */
#define NSTEP 1024
static struct { int64_t t; void (*fn)(int); int arg; } step[NSTEP];
static int nstep, next_step;
static int64_t t_at = 1000;
static void after(int ms, void (*fn)(int), int arg)
{
    if (nstep == NSTEP) die("steps");
    t_at += ms;
    step[nstep].t = t_at;
    step[nstep].fn = fn;
    step[nstep++].arg = arg;
}
static const char *const lines[] = {
    "apps 0 64 1404 1808\napp 0 64 1404 1808 term\nactive term",                  /* 0 */
    "popup 300 500 800 700", "popup gone 300 500 800 700",                         /* 1 2 */
    "apps 0 64 1404 1808\napp 0 64 1404 1808 reader\nactive reader",              /* 3 */
    "full", "sleep", "wake", "rotate", "gamma=1.4",                                /* 4..8 */
    "apps 0 64 1404 1808\napp 0 64 1404 1808 browser\nactive browser",            /* 9 */
    "win new 100 200 900 900", "win 100 200 900 900", "moment switch",             /* 10..12 */
    "state",                                                                       /* 13 */
    "hints=off", "hints=on",                                                       /* 14 15 */
};
static void do_ctl(int i) { ctl(lines[i]); }
static void do_start(int a) { (void)a; sway_connect(); }
static void do_first(int a) { (void)a; fill(whole, 0xff); bar(); frame(1, &whole, 0, whole); }
static void do_type(int i)
{
    rect r = { 100 + 18 * i, 300, 18, 28 };
    glyph(r.x, r.y, 500 + i);
    damage(r);
}
static void do_popup(int a)
{
    (void)a;
    rect card = { 300, 500, 800, 700 };
    fill(card, 0x00);
    fill((rect){ 304, 504, 792, 692 }, 0xff);
    for (int i = 0; i < 6; i++) fill((rect){ 340, 540 + 100 * i, 720, 70 }, 0x20 + 0x28 * i);
    for (int i = 0; i < 20; i++) glyph(360 + 20 * i, 1140, 900 + i);
    damage(card);
}
static void do_popup_gone(int a)
{
    (void)a;
    rect card = { 300, 500, 800, 700 };
    fill(card, 0xff);
    damage(card);
}
static void do_doc(int n) { page(n, 0); damage(body); }
static void do_scroll(int i) { page(7, 48 * i); damage(body); }
static void do_finger(int what)         /* 0..: down and moving; -1: up */
{
    if (what < 0) ev(EV_KEY, BTN_TOUCH, 0);
    else {
        ev(EV_ABS, ABS_MT_POSITION_X, 700);
        ev(EV_ABS, ABS_MT_POSITION_Y, 1600 - 48 * what);
        if (!what) ev(EV_KEY, BTN_TOUCH, 1);
    }
    ev(EV_SYN, SYN_REPORT, 0);
}
static void do_page_said(int n) { page(n, 0); frame(1, &body, GLASSINE_EPD_HINT_PAGE, body); }
static void do_motion_said(int i)
{
    rect v = { 200, 400, 960, 540 };
    for (int y = 0; y < v.h; y++)
        for (int x = 0; x < v.w; x++) pic[v.y + y][v.x + x] = (uint8_t)(((x + 40 * i) / 80 + y / 60) % 8 * 36);
    frame(1, &v, GLASSINE_EPD_HINT_MOTION, v);
}
static void do_flash_said(int n) { page(n, 0); frame(1, &body, GLASSINE_EPD_HINT_FLASH, body); }
static void do_page_then_ui(int n)     /* two said frames before a paint: the page's kind stays */
{
    do_page_said(n);
    rect foot = { 0, SH - 40, SW, 40 };
    fill(foot, 0xee);
    glyph(40, SH - 30, 300 + n);
    frame(1, &foot, GLASSINE_EPD_HINT_UI, body);
}
/* a said frame with the picture as it is (a reader's full refresh, or a needless one) */
static void do_again(int kind) { frame(1, &body, kind, body); }
/* what was submitted since the last mark */
static int mark_nu, mark_full, unmet;
static void do_mark(int a) { (void)a; mark_nu = nu; mark_full = nfull; }
static void expect(const char *what, int ok)
{
    if (!ok) { out("BAD: %s: %d submits, %d of every pixel", what, nu - mark_nu, nfull - mark_full); unmet++; }
}
static void do_nothing_sent(int a) { (void)a; expect("an unchanged frame", nu == mark_nu); do_mark(0); }
static void do_flashed(int a) { (void)a; expect("an unchanged flash", nfull == mark_full + 1); do_mark(0); }
/* two a second for a flash that takes longer: each waits for the last, none piles up */
static void do_flashed_some(int sent) { expect("repeated flashes", nfull > mark_full && nfull <= mark_full + sent); do_mark(0); }
static void do_ui_said(int i)
{
    rect r = { 100, 300 + 200 * i, 500, i ? 1200 : 80 };
    fill(r, i ? 0x55 : 0x00);
    frame(1, &r, GLASSINE_EPD_HINT_UI, body);
}
static void do_small_greys(int i)
{
    rect r[2] = { { 100 + 130 * i, 1500, 110, 90 }, { 100 + 130 * i, 1650, 110, 40 } };
    fill(r[0], 0x40 + 0x20 * i);
    fill(r[1], 0xc0 - 0x20 * i);
    frame(2, r, 0, r[0]);
}
/* either side of du_max (3 % of the screen): 2.6 % and 3.4 %, black and white */
static void do_medium(int i)
{
    rect r = { 100, i ? 900 : 500, i ? 300 : 260, i ? 300 : 260 };
    for (int k = 0; k < 8; k++) glyph(r.x + 20 + 30 * k, r.y + 40, 700 + 10 * i + k);
    fill((rect){ r.x, r.y + 100, r.w, r.h - 100 }, 0x00);
    damage(r);
}
static void do_xrgb(int a)              /* an XRGB buffer: the other convert */
{
    (void)a;
    int fd;
    xbuf = memfd((size_t)SW * SH * 4, &fd);
    fill((rect){ 200, 200, 600, 200 }, 0x90);
    for (int y = 0; y < SH; y++)
        for (int x = 0; x < SW; x++) xbuf[(size_t)y * SW + x] = 0xff000000u | pic[y][x] * 0x010101u;
    for (int y = 220; y < 300; y++)     /* colour: by luminance */
        for (int x = 220; x < 760; x++) xbuf[(size_t)y * SW + x] = x < 400 ? 0xffff0000u : x < 580 ? 0xff00ff00u : 0xff0000ffu;
    msg_send(&(struct glassine_epd_msg){ .type = GLASSINE_EPD_BUF, .id = 9, .width = SW, .height = SH, .stride = SW * 4,
             .format = 0x34325258u /* XR24 */ }, fd);
    close(fd);
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_FRAME, .id = 9, .seq = ++seq, .nrect = 1 };
    m.rect[0] = (struct glassine_epd_rect){ 200, 200, 600, 200 };
    out("frame %d, XRGB", seq);
    msg_send(&m, -1);
}
static void do_cursor_img(int a)        /* a 24 x 24 pointer, panel layout */
{
    (void)a;
    int fd;
    curmem = memfd((size_t)2 * GLASSINE_EPD_CUR_SLOT, &fd);
    uint32_t *p = (uint32_t *)curmem;
    for (int y = 0; y < 24; y++)
        for (int x = 0; x < 24; x++) p[y * 24 + x] = x <= y ? (x < 2 || x > y - 2 ? 0xffffffffu : 0xff000000u) : 0;
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_CURSOR_IMG, .width = 24, .height = 24, .stride = 96,
                                  .format = GLASSINE_EPD_CUR_PANEL };
    out("cursor image");
    msg_send(&m, fd);
    close(fd);
}
static void do_cursor_pos(int i)
{
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_CURSOR_POS, .nrect = 1 };
    m.rect[0].x = 900 - 40 * i;
    m.rect[0].y = 300 + 50 * i;
    out("cursor %d,%d", m.rect[0].x, m.rect[0].y);
    msg_send(&m, -1);
}
static void do_part(int n) { fprintf(rec, "== %s ==\n", (const char *[]){ "start", "typing", "popup", "scroll and run end",
                             "page turns", "hints", "full refresh", "idle clean-up", "pointer", "sleep and wake",
                             "window, rotate, gamma, XRGB", "end", "flash, ui, hints=off" }[n]); }
static void do_quit(int a) { (void)a; raise(SIGTERM); }

static void session(void)
{
    after(0, do_part, 0);
    after(50, do_start, 0);
    after(100, do_ctl, 0);
    after(100, do_first, 0);
    after(4000, do_part, 1);
    for (int i = 0; i < 16; i++) after(140, do_type, i);
    after(3000, do_part, 2);
    after(0, do_ctl, 1);
    after(10, do_popup, 0);
    after(1500, do_ctl, 2);
    after(10, do_popup_gone, 0);
    after(3000, do_part, 3);
    after(0, do_doc, 7);
    after(2500, do_finger, 0);
    for (int i = 1; i <= 24; i++) {
        after(20, do_finger, i);
        after(20, do_scroll, i);
    }
    after(20, do_finger, -1);
    after(5000, do_part, 4);
    after(0, do_ctl, 3);
    after(50, do_doc, 20);
    for (int i = 1; i <= 7; i++) after(1600, do_doc, 20 + i);
    after(3000, do_part, 5);
    after(0, do_page_said, 40);
    after(1500, do_page_said, 41);
    after(1500, do_ctl, 9);
    for (int i = 0; i < 20; i++) after(50, do_motion_said, i);
    after(3000, do_part, 6);
    after(0, do_ctl, 4);
    after(4000, do_part, 7);
    for (int i = 0; i < 6; i++) after(400, do_small_greys, i);
    after(2000, do_medium, 0);
    after(2000, do_medium, 1);
    after(12000, do_part, 8);
    after(0, do_cursor_img, 0);
    for (int i = 0; i < 8; i++) after(60, do_cursor_pos, i);
    after(3000, do_part, 9);
    after(0, do_ctl, 5);
    after(2000, do_small_greys, 7);
    after(1000, do_ctl, 13);
    after(100, do_ctl, 6);
    after(100, do_ctl, 13);
    after(4000, do_part, 10);
    after(0, do_ctl, 10);
    after(30, do_doc, 50);
    after(300, do_ctl, 11);
    after(2000, do_ctl, 12);
    after(100, do_doc, 51);
    after(3000, do_ctl, 7);
    after(200, do_doc, 52);
    after(4000, do_ctl, 8);
    after(100, do_doc, 53);
    after(4000, do_xrgb, 0);
    after(5000, do_part, 12);           /* (after the rest, so their record stays as it was) */
    after(0, do_ctl, 3);
    after(50, do_doc, 60);
    after(2000, do_flash_said, 61);
    after(2000, do_ui_said, 0);
    after(2000, do_ui_said, 1);
    after(2000, do_page_then_ui, 62);
    after(2000, do_ctl, 14);
    after(100, do_flash_said, 63);
    after(2000, do_ctl, 15);
    after(2000, do_mark, 0);
    after(0, do_again, 0);
    after(1000, do_again, GLASSINE_EPD_HINT_PAGE);
    after(1000, do_again, GLASSINE_EPD_HINT_UI);
    after(2000, do_nothing_sent, 0);
    after(0, do_again, GLASSINE_EPD_HINT_FLASH);
    after(3000, do_flashed, 0);
    for (int i = 0; i < 10; i++) after(20, do_again, GLASSINE_EPD_HINT_FLASH);
    after(5000, do_flashed_some, 4);
    after(5000, do_part, 11);
    after(0, do_quit, 0);
}

/* ---- the daemon's poll: the only place time passes ---- */
int __real_poll(struct pollfd *pf, nfds_t n, int timeout);
int __wrap_poll(struct pollfd *pf, nfds_t n, int timeout)
{
    if (!pthread_equal(pthread_self(), main_th)) return __real_poll(pf, n, timeout);
    static int spins;
    answers();
    int ready = __real_poll(pf, n, 0);
    if (ready && ++spins < 100) return ready;      /* (something to read for ever: time passes anyway) */
    spins = 0;
    int64_t end = vnow + (timeout < 0 ? 5000 : timeout > 0 ? timeout : 1);
    while (vnow < end) {
        __atomic_store_n(&vnow, vnow + 1, __ATOMIC_RELAXED);
        engine_tick();
        int ran = 0;
        while (next_step < nstep && step[next_step].t <= vnow) {
            step[next_step].fn(step[next_step].arg);
            next_step++;
            ran = 1;
        }
        if (ran) break;
    }
    if (vnow > t_at + 60000) { out("BAD: the daemon did not end"); exit(2); }
    return __real_poll(pf, n, 0);
}

int main(int argc, char **argv)
{
    if (argc != 3) { fprintf(stderr, "usage: %s DIR OUT\n", argv[0]); return 2; }
    main_th = pthread_self();
    rec = __real_fopen(argv[2], "w");
    if (!rec || pipe2(ctl_pipe, O_NONBLOCK) || pipe2(touch_pipe, O_NONBLOCK)) die("setup");
    char sock[108];
    snprintf(sock, sizeof sock, "%s/replay.sock", argv[1]);
    snprintf(eink, sizeof eink, "%s/eink.conf", argv[1]);
    FILE *f = __real_fopen(eink, "w");
    if (!f) die(eink);
    fputs("term mode=fast\nreader mode=auto pages=3\nbrowser mode=auto touch=fast\n* mode=auto touch=fast ink=off\n", f);
    fclose(f);
    clearenv();
    setenv("GLASSINE_EPD_SOCK", sock, 1);
    setenv("GLASSINE_EPDD_SRC", "wl", 1);
    setenv("GLASSINE_EPD_GROUP", "no-such-group-glassine", 1);
    session();
    char *av[] = { "glassine-epdd-desktop", NULL };
    int r = desktop_main(1, av);
    out("exit %d, %d updates", r, nu);
    if (content) out("content at the end %016llx", (unsigned long long)hash(content, PW, PW, PH));
    if (unmet) r = 1;
    if (next_step != nstep) { out("BAD: %d of %d steps ran", next_step, nstep); r = 1; }
    fclose(rec);
    return r;
}
