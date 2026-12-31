/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The engine-less daemon end to end (specs/001-panel-back-ends, scenarios 3 to
 * 6), its own main() on the simulated controller, a made-up sway as its client,
 * a panel of 1448x1072: whatever changes, fails or overlaps, the panel ends up
 * with the picture. Real time. Link with -Wl,--wrap of the file calls below;
 * the daemon's /run and /etc/glassine are files in DIR.
 *
 * usage: epdd-ctrl-test DIR [defaults|env|conf] (the last three: only the settings) */
#define _GNU_SOURCE
#include <sys/socket.h>
#define main desktop_main
#define send epdd_send                  /* (the daemon's own send(), not the socket's) */
#include "../glassine-epdd-desktop.c"
#undef send
#undef main
#include <assert.h>
#include <dirent.h>
#include <stdarg.h>
#include <sys/un.h>
#include "../glassine-epd-output-proto.h"

#define W 1448                  /* the panel: sway's R8 buffers */
#define H 1072

/* ---- the files ---- */
static const char *dir;
static int ctl_pipe[2];
static int ours(const char *p) { return !strncmp(p, "/run/", 5) || !strncmp(p, "/etc/glassine", 13); }
static const char *moved(const char *p, char *b, size_t n)
{
    if (!ours(p)) return p;
    snprintf(b, n, "%s/%s", dir, strrchr(p, '/') + 1);
    return b;
}
int __real_open(const char *p, int flags, ...);
int __wrap_open(const char *p, int flags, ...)
{
    va_list ap;
    va_start(ap, flags);
    int mode = va_arg(ap, int);
    va_end(ap);
    if (!strcmp(p, CTL)) return dup(ctl_pipe[0]);
    char b[512];
    return __real_open(moved(p, b, sizeof b), flags, mode);
}
FILE *__real_fopen(const char *p, const char *mode);
FILE *__wrap_fopen(const char *p, const char *mode) { char b[512]; return __real_fopen(moved(p, b, sizeof b), mode); }
int __real_stat(const char *p, struct stat *st);
int __wrap_stat(const char *p, struct stat *st) { char b[512]; return __real_stat(moved(p, b, sizeof b), st); }
#if !defined(__GLIBC__) && __SIZEOF_LONG__ == 4
/* (musl on 32 bit: stat() is this symbol, and eink.conf is found by it) */
int __real___stat_time64(const char *p, struct stat *st);
int __wrap___stat_time64(const char *p, struct stat *st) { char b[512]; return __real___stat_time64(moved(p, b, sizeof b), st); }
#endif
int __real_mkdir(const char *p, mode_t m);
int __wrap_mkdir(const char *p, mode_t m) { return ours(p) ? 0 : __real_mkdir(p, m); }
int __real_chown(const char *p, uid_t o, gid_t g);
int __wrap_chown(const char *p, uid_t o, gid_t g) { return ours(p) ? 0 : __real_chown(p, o, g); }
int __real_chmod(const char *p, mode_t m);
int __wrap_chmod(const char *p, mode_t m) { return ours(p) ? 0 : __real_chmod(p, m); }
int __real_unlink(const char *p);
int __wrap_unlink(const char *p) { return ours(p) ? 0 : __real_unlink(p); }
int __wrap_mkfifo(const char *p, mode_t m) { (void)p; (void)m; return 0; }
DIR *__real_opendir(const char *p);
DIR *__wrap_opendir(const char *p) { return strncmp(p, "/dev", 4) ? __real_opendir(p) : NULL; }

/* ---- sway ---- */
static pthread_t main_th;
static int sway = -1, seq;
static uint8_t *buf;                    /* R8, panel order: what is on sway's output */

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
    assert(sendmsg(sway, &mh, 0) > 0);
}
static void wait_ms(int ms) { usleep((useconds_t)ms * 1000); }
static void answers(void)
{
    struct glassine_epd_msg m;
    while (recv(sway, &m, sizeof m, MSG_DONTWAIT) > 0) { }
}
static void sway_frame(int x, int y, int w, int h)
{
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_FRAME, .id = 1, .seq = (uint32_t)++seq, .nrect = 1 };
    m.rect[0] = (struct glassine_epd_rect){ x, y, w, h };
    msg_send(&m, -1);
    answers();
}
static void fill(int x, int y, int w, int h, int v)
{
    for (int j = y; j < y + h; j++) memset(buf + (size_t)j * W + x, v, (size_t)w);
}
/* lines of "text" and a grey block, moved by off */
static void page(unsigned n, int off)
{
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int u = x + off, v = 0xff;
            if (u % 40 < 24 && y % 18 < 14 && ((unsigned)(u / 40) * 977 + (unsigned)(y / 18) * 7 + n) % 5 < 2) v = 0;
            if (x > 900 && y > 700) v = (x / 40 + y / 40 + (int)n) % 16 * 17;
            buf[(size_t)y * W + x] = (uint8_t)v;
        }
}
/* a said frame over the whole screen: the damage and, after it, where it holds */
static void sway_said(uint32_t kind)
{
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_FRAME, .id = 1, .seq = (uint32_t)++seq, .nrect = 1, .stride = kind };
    m.rect[0] = m.rect[1] = (struct glassine_epd_rect){ 0, 0, W, H };
    msg_send(&m, -1);
    answers();
}
/* a ghost the picture doesn't know of, in every pixel of a patch */
static void ghost_put(void) { for (int y = 100; y < 200; y++) memset(be_sim.panel + (size_t)y * W + 100, 0x80, 100); }
static long ghost_left(void)
{
    long n = 0;
    for (int y = 100; y < 200; y++)
        for (int x = 100; x < 200; x++) n += be_sim.panel[(size_t)y * W + x] != (shadow[(size_t)y * W + x] & 0xf0);
    return n;
}
static void ctl(const char *line)
{
    assert(write(ctl_pipe[1], line, strlen(line)) > 0 && write(ctl_pipe[1], "\n", 1) == 1);
}

/* ---- what is checked ---- */
/* the panel shows the daemon's picture. The threads are not stopped: this is
 * read once everything has been at rest for a while */
static void at_rest(const char *what)
{
    wait_ms(6000);
    long off = 0;
    for (size_t i = 0; i < (size_t)W * H; i++) off += be_sim.panel[i] >> 4 != shadow[i] >> 4;    /* (16 levels) */
    fprintf(stderr, "check: %s: %ld of %d px differ from the picture, %lu submits, %d at once at most\n",
            what, off, W * H, be_sim.submits, be_sim.peak);
    assert(!off && !be_sim.bad);
    /* black and white of sway's own picture: as sent (greys go through gamma) */
    for (size_t i = 0; i < (size_t)W * H; i++)
        if (buf[i] == 0 || buf[i] == 255) assert(be_sim.panel[i] == (buf[i] & 0xf0));
}
static double cpu_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}
static long rss_kb(void)
{
    FILE *f = __real_fopen("/proc/self/status", "r");
    char l[200];
    long kb = -1;
    while (f && fgets(l, sizeof l, f))
        if (sscanf(l, "VmRSS: %ld", &kb) == 1) break;
    if (f) fclose(f);
    return kb;
}

/* "defaults", "env", "conf": only the settings a panel with its own controller
 * starts with, and what overrides them */
static const char *settings;
static void expect(const char *what, int debounce, int a2_any)
{
    /* (waited for: a slow or emulated processor reads eink.conf and the FIFO late) */
    for (int i = 0; i < 300 && (pol.debounce_ms != debounce || be_ctrl.a2_any != a2_any); i++) wait_ms(100);
    fprintf(stderr, "check: %s: debounce_ms=%d a2=%s\n", what, pol.debounce_ms, be_ctrl.a2_any ? "any" : "bw");
    assert(pol.debounce_ms == debounce && be_ctrl.a2_any == a2_any);
}
static void settings_client(void)
{
    if (!strcmp(settings, "defaults")) {
        expect("defaults", 0, 1);
        ctl("a2=bw debounce_ms=150");
        expect("the FIFO over the defaults", 150, 0);
    } else if (!strcmp(settings, "env")) {
        expect(settings, 120, 0);
        ctl("a2=any debounce_ms=0");
        expect("the FIFO over it", 0, 1);
    } else {                            /* (no FIFO here: eink.conf is read again after its first read, and wins) */
        expect(settings, 120, 0);
    }
    pthread_kill(main_th, SIGTERM);
}

static void *client(void *arg)
{
    (void)arg;
    wait_ms(500);
    if (settings) { settings_client(); return NULL; }
    sway = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    snprintf(sa.sun_path, sizeof sa.sun_path, "%s", getenv("GLASSINE_EPD_SOCK"));
    assert(sway >= 0 && !connect(sway, (struct sockaddr *)&sa, sizeof sa));
    msg_send(&(struct glassine_epd_msg){ .type = GLASSINE_EPD_HELLO,
             .seq = GLASSINE_EPD_CAP_NEXT | GLASSINE_EPD_CAP_LUM | GLASSINE_EPD_CAP_HINT }, -1);
    int fd = memfd_create("epdd-ctrl", MFD_CLOEXEC | MFD_ALLOW_SEALING);
    assert(fd >= 0 && !ftruncate(fd, (off_t)W * H));
    buf = mmap(NULL, (size_t)W * H, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    assert(buf != MAP_FAILED);
    msg_send(&(struct glassine_epd_msg){ .type = GLASSINE_EPD_BUF, .id = 1, .width = W, .height = H, .stride = W,
             .format = 0x20203852u /* R8 */ }, fd);
    close(fd);

    /* what Settings reads to hide the per-app choices this panel has not */
    FILE *cf = fopen("/run/glassine-epdd-desktop.caps", "r");
    char all[1000] = "";
    assert(cf && fread(all, 1, sizeof all - 1, cf) > 0 && !fclose(cf));
    assert(strstr(all, "backend=sim\n") && strstr(all, "\nmode=auto,quality,fast\n") && strstr(all, "\nink=\n"));
    /* the globals it reads, each with what holds without an eink.conf line; none of the engine's */
    assert(strstr(all, "\n@dither=on\n") && strstr(all, "\n@debounce_ms=0\n") && strstr(all, "\n@settle=melt\n"));
    assert(!strstr(all, "@mmax") && !strstr(all, "@payback") && !strstr(all, "@hammer_top") && !strstr(all, "@gpu") &&
           !strstr(all, "@boost_run"));
    ctl("settle=gc16");                 /* (all 16 greys at rest: the panel can equal the picture) */
    /* settings this panel has not: answered, nothing else */
    ctl("cut=16 motion=adaptive stagger=on pen=fast matched=1");
    fill(0, 0, W, H, 0xff);
    page(1, 0);
    wait_ms(1500);
    assert(!be_sim.submits);            /* (what the boot loader drew stays until sway's first frame) */
    sway_frame(0, 0, W, H);
    at_rest("the first page");

    /* scrolling: updates over ones still running */
    for (int i = 1; i <= 60; i++) { page(1, 12 * i); sway_frame(0, 0, W, H); wait_ms(16); }
    at_rest("after scrolling");

    /* small areas over each other, faster than the panel */
    for (int i = 0; i < 200; i++) {
        int x = 100 + 37 * i % 900, y = 80 + 53 * i % 800;
        fill(x, y, 120, 90, i % 3 ? (i % 3 == 1 ? 0 : 255) : 68);
        sway_frame(x, y, 120, 90);
        wait_ms(5);
    }
    at_rest("after overlapping areas");

    /* a said flash with nothing changed (a reader's full refresh): sent, and it
     * drives every pixel. Anything else with nothing changed: nothing sent */
    page(1, 0);
    sway_frame(0, 0, W, H);
    at_rest("before the unchanged frames");
    unsigned long n0 = be_sim.submits;
    ghost_put();
    sway_frame(0, 0, W, H);
    sway_said(GLASSINE_EPD_HINT_PAGE);
    sway_said(GLASSINE_EPD_HINT_UI);
    wait_ms(3000);
    assert(be_sim.submits == n0 && ghost_left() == 100 * 100);
    sway_said(GLASSINE_EPD_HINT_FLASH);
    wait_ms(3000);
    fprintf(stderr, "check: unchanged flash: %lu submits, %ld ghost px left\n", be_sim.submits - n0, ghost_left());
    assert(be_sim.submits == n0 + 1 && !ghost_left());
    /* many of them, faster than the panel: they don't queue up */
    n0 = be_sim.submits;
    for (int i = 0; i < 50; i++) { sway_said(GLASSINE_EPD_HINT_FLASH); wait_ms(20); }
    wait_ms(4000);
    fprintf(stderr, "check: 50 unchanged flashes in 1 s: %lu submits\n", be_sim.submits - n0);
    assert(be_sim.submits > n0 && be_sim.submits - n0 <= 6);
    at_rest("after the flashes");
    /* hints=off: a flash is a frame like any other */
    ctl("hints=off");
    wait_ms(200);
    n0 = be_sim.submits;
    ghost_put();
    sway_said(GLASSINE_EPD_HINT_FLASH);
    wait_ms(3000);
    assert(be_sim.submits == n0 && ghost_left() == 100 * 100);
    ctl("hints=on");
    wait_ms(200);
    sway_said(GLASSINE_EPD_HINT_FLASH);
    wait_ms(3000);
    assert(!ghost_left());

    /* the controller fails in the middle: retried, then the whole picture */
    be_sim.fail_submit = EIO;
    page(2, 0);
    sway_frame(0, 0, W, H);
    wait_ms(1500);
    ctl("state");
    page(3, 0);
    sway_frame(0, 0, W, H);
    wait_ms(1500);
    be_sim.fail_submit = 0;
    wait_ms(8000);                      /* (the retries back off) */
    at_rest("after a failure");
    assert(be_sim.opens >= 2);

    /* idle: no work, little memory */
    double c0 = cpu_s();
    wait_ms(10000);
    double idle = cpu_s() - c0;
    long kb = rss_kb();
    fprintf(stderr, "check: idle: %.1f ms of CPU in 10 s; resident %ld KiB (with the simulated panel and this test)\n", idle * 1e3, kb);
    assert(idle < 0.05 && kb > 0 && kb < 30 * 1024);

    pthread_kill(main_th, SIGTERM);
    return NULL;
}

int main(int argc, char **argv)
{
    assert(argc == 2 || argc == 3);
    dir = argv[1];
    settings = argc == 3 ? argv[2] : NULL;
    main_th = pthread_self();
    assert(!pipe2(ctl_pipe, O_NONBLOCK));
    char p[600];
    snprintf(p, sizeof p, "%s/epd.conf", dir);
    FILE *f = __real_fopen(p, "w");
    assert(f);
    fprintf(f, "panel_width=%d\npanel_height=%d\nrotation=ccw\nbackend=sim\n", W, H);
    fclose(f);
    snprintf(p, sizeof p, "%s/ctrl.sock", dir);
    setenv("GLASSINE_EPD_SOCK", p, 1);
    setenv("GLASSINE_EPDD_SRC", "wl", 1);
    setenv("GLASSINE_EPD_GROUP", "no-such-group-glassine", 1);
    unsetenv("GLASSINE_EPDD");
    if (settings && !strcmp(settings, "env")) setenv("GLASSINE_EPDD", "a2=bw debounce_ms=120", 1);
    if (settings && !strcmp(settings, "conf")) {
        snprintf(p, sizeof p, "%s/eink.conf", dir);
        f = __real_fopen(p, "w");
        assert(f);
        fprintf(f, "@a2=bw\n@debounce_ms=120\n");
        fclose(f);
    }
    pthread_t th;
    assert(!pthread_create(&th, NULL, client, NULL));
    char *av[] = { "glassine-epdd-desktop", NULL };
    int r = desktop_main(1, av);
    pthread_join(th, NULL);
    if (settings) { assert(!r); fprintf(stderr, "epdd-ctrl: ok (%s)\n", settings); return 0; }
    assert(pol.has_engine && pol.page_quiet == PAGE_QUIET_MS && pol.page_whole);    /* (pages: black and white at once, the greys at rest) */
    assert(!r && !be_sim.powered);      /* (a normal end: the panel off) */
    fprintf(stderr, "epdd-ctrl: ok\n");
    return 0;
}
