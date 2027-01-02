/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-wl-test — the lazy frame path of epd-wl.c : with a damage
 * callback set, a frame's damage is reported at its arrival and its pixels are
 * converted only by epd_wl_flush / epd_wl_done; in runs glassine-epdd-desktop answers NEXT
 * (sway draws on, the buffer stays locked) and a frame replaced before a read
 * is answered DONE unread, its damage merged into the newer frame's convert.
 * A fake backend (this process, the other end of the socket) sends HELLO, shm
 * buffers and frames; checked: what the backend gets back (NEXT/DONE), the
 * damage and convert calls, and that the converted picture is the newest
 * buffer's. Also: a backend without HELLO (NEXT falls back to DONE), and no
 * damage callback (the old eager path). The pointer : CURSOR_IMG /
 * CURSOR_POS into one callback per dispatch, the box and sprite turned
 * portrait the way the frames' rects are (both layouts). Who may connect (the
 * socket's mode, SO_PEERCRED: a refused peer leaves the connected backend alone)
 * and which fds are mapped (an undersized memfd, one shrunk after BUF, an unsealable
 * one, a regular file, a short cursor memfd: refused, the daemon goes on). exit 0 = pass */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <sys/mman.h>
#include <grp.h>
#include <pwd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include "../epd-wl.h"
#include "../glassine-epd-output-proto.h"

#define W 64
#define H 48
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; fprintf(stderr, "FAIL: " __VA_ARGS__); fputc('\n', stderr); } } while (0)

static uint32_t img[W * H];             /* what the convert delivered */
static int converts, dmgs, dmg_px;
static void rect_fn(void *ctx, const uint32_t *px, int stride, int x, int y, int w, int h)
{
    (void)ctx;
    converts++;
    for (int r = 0; r < h; r++) memcpy(&img[(y + r) * W + x], px + (size_t)r * stride, w * 4);
}
static epd_wl_rect last_dmg;
static void dmg_fn(void *ctx, const epd_wl_rect *r, int n)
{
    (void)ctx;
    dmgs++;
    for (int k = 0; k < n; k++) dmg_px += r[k].w * r[k].h;
    if (n) last_dmg = r[n - 1];
}
/* grey (R8 panel-order) rects: the rect, and its pixels = the test pattern */
static int greys, gr_ok;
static epd_wl_rect gr;
static void grey_fn(void *ctx, const uint8_t *g, int stride, int x, int y, int w, int h)
{
    (void)ctx;
    greys++;
    gr = (epd_wl_rect){ x, y, w, h };
    gr_ok = 1;
    for (int r = 0; r < h; r++)
        for (int c = 0; c < w; c++)
            if (g[(size_t)r * stride + c] != (uint8_t)((x + c) * 7 + (y + r) * 3)) gr_ok = 0;
}

/* the pointer callback: how often, the last one (its sprite copied) */
static int curs;
static epd_wl_cursor cur;
static uint32_t cur_px[16 * 16];
static void cur_fn(void *ctx, const epd_wl_cursor *c)
{
    (void)ctx;
    curs++;
    cur = *c;
    if (c->on && c->r.w * c->r.h <= 16 * 16) memcpy(cur_px, c->px, (size_t)c->r.w * c->r.h * 4);
}

/* a getgrouplist that wants more room than the first try gives (its answer is -1 and the count it needs),
 * lists need groups: the user's primary one first, then 7001 ... 7000 + need - 1. fail2: its second call fails */
static int fake_calls, fake_need, fake_fail2;
static int fake_groups(const char *user, gid_t pgid, gid_t *g, int *n)
{
    (void)user;
    fake_calls++;
    if (*n < fake_need) { *n = fake_need; return -1; }
    if (fake_fail2 && fake_calls > 1) return -1;
    for (int i = 0; i < fake_need; i++) g[i] = i ? (gid_t)(7000 + i) : pgid;
    *n = fake_need;
    return fake_need;
}
static int fake_has(gid_t want, int need, int fail2, int *calls)
{
    fake_calls = 0; fake_need = need; fake_fail2 = fail2;
    int r = epd_wl_group_has(want, "nobody", 6999, fake_groups);
    *calls = fake_calls;
    return r;
}

static int be;                          /* the fake backend's socket */
static uint32_t *buf[3];
static void be_send(const struct glassine_epd_msg *m, int fd)
{
    struct iovec iov = { (void *)m, sizeof *m };
    union { char b[CMSG_SPACE(sizeof(int))]; struct cmsghdr a; } c;
    struct msghdr mh = { .msg_iov = &iov, .msg_iovlen = 1 };
    if (fd >= 0) {
        mh.msg_control = c.b; mh.msg_controllen = sizeof c.b;
        struct cmsghdr *cm = CMSG_FIRSTHDR(&mh);
        cm->cmsg_level = SOL_SOCKET; cm->cmsg_type = SCM_RIGHTS; cm->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(cm), &fd, sizeof fd);
    }
    if (sendmsg(be, &mh, 0) < 0) perror("sendmsg");
}
/* the answers that came back since the last call: "D3 N4 ..." */
static void answers(char *o, size_t len)
{
    o[0] = 0;
    struct glassine_epd_msg m;
    while (recv(be, &m, sizeof m, MSG_DONTWAIT) > 0) {
        size_t l = strlen(o);
        snprintf(o + l, len - l, "%s%c%u", l ? " " : "", m.type == GLASSINE_EPD_DONE ? 'D' : m.type == GLASSINE_EPD_NEXT ? 'N' : '?', m.seq);
    }
}
static void frame(epd_wl *s, uint32_t id, uint32_t seq, int n, const struct glassine_epd_rect *r)
{
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_FRAME, .id = id, .seq = seq, .nrect = n };
    memcpy(m.rect, r, n * sizeof *r);
    be_send(&m, -1);
    usleep(2000);
    epd_wl_dispatch(s);
}
/* buffer b holds the whole current picture: pattern p in r (the rest as before) */
static uint32_t pic[W * H];
static void paint(int b, struct glassine_epd_rect r, uint32_t p)
{
    for (int y = r.y; y < r.y + r.h; y++)
        for (int x = r.x; x < r.x + r.w; x++) pic[y * W + x] = p + (uint32_t)(y * W + x);
    memcpy(buf[b], pic, sizeof pic);
}

/* what the apps said (epd_wl_set_hint): the last call */
static struct { int calls, kind, n; epd_wl_rect hr, r0; } hint;
static void hint_fn(void *ctx, int kind, epd_wl_rect hr, const epd_wl_rect *r, int n)
{
    (void)ctx;
    hint.calls++; hint.kind = kind; hint.hr = hr; hint.n = n; hint.r0 = r[0];
}
/* a FRAME saying kind, where: one more rect after the n damage rects */
static void frame_said(epd_wl *s, uint32_t id, uint32_t seq, int n, const struct glassine_epd_rect *r, uint32_t kind, struct glassine_epd_rect where)
{
    struct glassine_epd_msg m = { .type = GLASSINE_EPD_FRAME, .id = id, .seq = seq, .nrect = n, .stride = kind };
    memcpy(m.rect, r, n * sizeof *r);
    m.rect[n] = where;
    be_send(&m, -1);
    usleep(2000);
    epd_wl_dispatch(s);
}

static epd_wl *setup(const char *path, int hello, int lazy)
{
    epd_wl *s = epd_wl_open(path, W, H, rect_fn, NULL);
    if (!s) { fprintf(stderr, "epd-wl-test: no socket\n"); exit(1); }
    if (lazy) epd_wl_set_damage(s, dmg_fn, NULL);
    be = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    snprintf(sa.sun_path, sizeof sa.sun_path, "%s", path);
    if (connect(be, (struct sockaddr *)&sa, sizeof sa)) { perror("connect"); exit(1); }
    usleep(2000);
    epd_wl_dispatch(s);                 /* accept */
    /* hello 2: also LUM (the grey output by luminance) */
    if (hello) { struct glassine_epd_msg m = { .type = GLASSINE_EPD_HELLO, .seq = GLASSINE_EPD_CAP_NEXT | (hello == 2 ? GLASSINE_EPD_CAP_LUM : 0) }; be_send(&m, -1); }
    for (int b = 0; b < 3; b++) {
        int fd = memfd_create("epd-wl-test", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if (fd < 0 || ftruncate(fd, W * H * 4)) { perror("memfd"); exit(1); }
        buf[b] = mmap(NULL, W * H * 4, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        struct glassine_epd_msg m = { .type = GLASSINE_EPD_BUF, .id = b + 1, .width = W, .height = H, .stride = W * 4,
                                 .format = 0x34325258u };
        be_send(&m, fd);
        close(fd);
    }
    usleep(2000);
    epd_wl_dispatch(s);
    memset(img, 0, sizeof img); memset(pic, 0, sizeof pic);
    converts = dmgs = dmg_px = 0;
    return s;
}
static void teardown(epd_wl *s)
{
    close(be);
    epd_wl_close(s);
    for (int b = 0; b < 3; b++) munmap(buf[b], W * H * 4);
}

int main(void)
{
    char path[64], a[128];
    snprintf(path, sizeof path, "/tmp/epd-wl-test.%d", (int)getpid());
    struct glassine_epd_rect all = { 0, 0, W, H }, r2 = { 4, 4, 10, 8 }, r3 = { 30, 20, 12, 6 }, r4 = { 50, 2, 6, 30 };

    /* lazy, a backend with NEXT */
    epd_wl *s = setup(path, 1, 1);
    CHECK(epd_wl_caps(s) == GLASSINE_EPD_CAP_NEXT, "caps after HELLO: %u", epd_wl_caps(s));
    paint(0, all, 0x100000);
    frame(s, 1, 1, 0, NULL);            /* the whole buffer */
    CHECK(dmgs == 1 && dmg_px == W * H && converts == 0, "frame 1: damage %d (%d px), converts %d (want 1, %d, 0)", dmgs, dmg_px, converts, W * H);
    epd_wl_next(s);                     /* a run's early answer */
    answers(a, sizeof a);
    CHECK(!strcmp(a, "N1"), "frame 1 answered '%s' (want N1)", a);
    paint(1, r2, 0x200000);
    frame(s, 2, 2, 1, &r2);             /* replaces frame 1 before a read */
    answers(a, sizeof a);
    CHECK(!strcmp(a, "D1"), "frame 2's arrival answered '%s' (want D1: frame 1 unread)", a);
    CHECK(dmgs == 2 && dmg_px == W * H + 10 * 8 && converts == 0, "frame 2: damage %d (%d px), converts %d (want 2, %d, 0)", dmgs, dmg_px, converts, W * H + 80);
    epd_wl_flush(s);                    /* a read */
    CHECK(converts > 0 && !memcmp(img, buf[1], sizeof img), "flush: %d converts, picture %s buffer 2's", converts, memcmp(img, buf[1], sizeof img) ? "!=" : "==");
    answers(a, sizeof a);
    CHECK(!a[0], "flush of an unanswered frame answered '%s' (want nothing)", a);
    int c = converts;
    epd_wl_done(s);
    answers(a, sizeof a);
    CHECK(!strcmp(a, "D2") && converts == c, "done after the read: '%s', %d more converts (want D2, 0)", a, converts - c);
    CHECK(epd_wl_skipped(s) == 1, "skipped count (want 1)");
    /* two NEXT'ed frames, the second replaces the first, then a read: one
     * convert of the newest buffer over both damages, its DONE from the flush */
    paint(2, r3, 0x300000);
    frame(s, 3, 3, 1, &r3);
    epd_wl_next(s);
    paint(0, r4, 0x400000);             /* buffer 1 again: the whole picture (as sway's swapchain) */
    frame(s, 1, 4, 1, &r4);
    epd_wl_next(s);
    answers(a, sizeof a);
    CHECK(!strcmp(a, "N3 D3 N4"), "frames 3, 4: '%s' (want N3 D3 N4)", a);
    c = converts;
    memset(img, 0, sizeof img);         /* so the check sees only this convert */
    memcpy(img, buf[1], sizeof img);    /* what the panel source had: frame 2 */
    epd_wl_flush(s);
    answers(a, sizeof a);
    CHECK(!strcmp(a, "D4"), "the flush of a NEXT'ed frame answered '%s' (want D4)", a);
    CHECK(converts > c && !memcmp(img, buf[0], sizeof img), "frames 3+4 converted %s buffer 1's picture (%d converts)",
          memcmp(img, buf[0], sizeof img) ? "!=" : "==", converts - c);
    epd_wl_flush(s);
    epd_wl_done(s);
    answers(a, sizeof a);
    CHECK(!a[0], "a second flush / done answered '%s' (want nothing)", a);
    teardown(s);

    /* lazy, an older backend (no HELLO): NEXT falls back to DONE, converted then */
    s = setup(path, 0, 1);
    CHECK(epd_wl_caps(s) == 0, "caps without HELLO: %u", epd_wl_caps(s));
    paint(0, all, 0x500000);
    frame(s, 1, 1, 0, NULL);
    CHECK(converts == 0, "old backend: converted at arrival (%d)", converts);
    epd_wl_next(s);
    answers(a, sizeof a);
    CHECK(!strcmp(a, "D1") && converts > 0 && !memcmp(img, buf[0], sizeof img), "old backend: next -> '%s', converts %d (want D1, > 0, the picture)", a, converts);
    teardown(s);

    /* no damage callback: the old eager path (converted at arrival) */
    s = setup(path, 2, 0);
    CHECK(epd_wl_caps(s) == (GLASSINE_EPD_CAP_NEXT | GLASSINE_EPD_CAP_LUM), "caps with LUM: %u", epd_wl_caps(s));
    paint(0, all, 0x600000);
    frame(s, 1, 1, 0, NULL);
    CHECK(converts > 0 && dmgs == 0 && !memcmp(img, buf[0], sizeof img), "eager: converts %d, damage calls %d (want > 0, 0)", converts, dmgs);
    epd_wl_next(s);
    answers(a, sizeof a);
    CHECK(!strcmp(a, "D1"), "eager: next -> '%s' (want D1)", a);
    teardown(s);

    /* who may connect, and what may be mapped */
    {
        struct stat sb;
        /* the panel group for this section: our own group, so the chown works whoever runs this */
        struct group *own = getgrgid(getegid());
        if (!own) { fprintf(stderr, "epd-wl-test: no group entry for gid %u\n", (unsigned)getegid()); return 1; }
        char own_name[128];
        snprintf(own_name, sizeof own_name, "%s", own->gr_name);
        setenv("GLASSINE_EPD_GROUP", own_name, 1);
        /* the socket's mode: 0660 in the panel group only if it got there; no group (empty, unknown) or a
         * chown that fails (a group we're not in, if we aren't root): 0600, and the group is not widened */
        {
            const char *names[] = { "", "no-such-group-glassine" };
            for (int k = 0; k < 2; k++) {
                setenv("GLASSINE_EPD_GROUP", names[k], 1);
                epd_wl *t = epd_wl_open(path, W, H, rect_fn, NULL);
                CHECK(t && !stat(path, &sb) && (sb.st_mode & 07777) == 0600, "socket mode %o with group '%s' (want 600)",
                      (unsigned)(sb.st_mode & 07777), names[k]);
                epd_wl_close(t);
            }
            char probe[128];
            snprintf(probe, sizeof probe, "%s.probe", path);
            int pf = open(probe, O_CREAT | O_WRONLY, 0600);
            int can = pf >= 0 && !fchown(pf, (uid_t)-1, 0);      /* root, or a member of group 0 */
            if (pf >= 0) close(pf);
            unlink(probe);
            if (!can) {
                setenv("GLASSINE_EPD_GROUP", "root", 1);
                epd_wl *t = epd_wl_open(path, W, H, rect_fn, NULL);
                CHECK(t && !stat(path, &sb) && (sb.st_mode & 07777) == 0600 && sb.st_gid != 0,
                      "failed chown: mode %o gid %u (want 600, not 0)", (unsigned)(sb.st_mode & 07777), (unsigned)sb.st_gid);
                epd_wl_close(t);
            } else
                printf("epd-wl-test: the failed-chown socket mode is not checked (this user may chown to group 0)\n");
            setenv("GLASSINE_EPD_GROUP", own_name, 1);
        }
        s = setup(path, 1, 1);
        CHECK(!stat(path, &sb) && (sb.st_mode & 07777) == 0660, "socket mode %o (want 660)", (unsigned)(sb.st_mode & 07777));
        /* the policy: root and the one user; the group's members; no one else */
        uid_t nobody = 4000000000u;
        epd_wl_set_peers(s, 1000, (gid_t)-1);
        CHECK(epd_wl_peer_ok(s, 0, 0) && epd_wl_peer_ok(s, 1000, 1000) && !epd_wl_peer_ok(s, nobody, nobody) &&
              !epd_wl_peer_ok(s, 1001, 1001), "peer policy without a group");
        epd_wl_set_peers(s, (uid_t)-1, 4000000001u);
        CHECK(epd_wl_peer_ok(s, 0, 0) && !epd_wl_peer_ok(s, 1000, 1000) && epd_wl_peer_ok(s, nobody, 4000000001u),
              "peer policy with a group (primary gid)");
        {                               /* a member by the group database, not by primary gid */
            struct group *gr = getgrnam("root");
            struct passwd *pw = getpwuid(getuid());
            int member = 0;
            if (gr && pw)
                for (char **m = gr->gr_mem; *m; m++) member |= !strcmp(*m, pw->pw_name);
            if (member) {
                epd_wl_set_peers(s, (uid_t)-1, gr->gr_gid);
                CHECK(epd_wl_peer_ok(s, getuid(), 4000000002u), "a supplementary member refused");
            }
        }
        {                               /* the group scan: room for the first try, more room needed, a second call that fails */
            int c1, c2, c3, c4;
            int in_small = fake_has(7002, 3, 0, &c1), pg = fake_has(6999, 3, 0, &c1);
            int in_big = fake_has(7039, 40, 0, &c2), no_big = fake_has(7040, 40, 0, &c2);
            int in_fail = fake_has(7039, 40, 1, &c3), pg_fail = fake_has(6999, 40, 1, &c4);
            CHECK(in_small && pg && c1 == 1, "group scan, a short list: found %d, primary %d, %d calls (want 1, 1, 1)", in_small, pg, c1);
            CHECK(in_big && !no_big && c2 == 2, "group scan, a list past 32: found the last %d, an absent one %d, %d calls (want 1, 0, 2)",
                  in_big, no_big, c2);
            CHECK(!in_fail && !pg_fail && c3 == 2 && c4 == 2, "group scan, the second call failing: found %d / %d, %d calls (want 0, 0, 2)",
                  in_fail, pg_fail, c3);
        }
        /* a second connection from a user not allowed: closed, the backend in place is not disturbed.
         * root is always allowed, so then the peer is a child that has dropped to an unprivileged uid and gid
         * (the socket's mode was checked above: opened up here, so that SO_PEERCRED alone decides) */
        {
            struct sockaddr_un sa = { .sun_family = AF_UNIX };
            snprintf(sa.sun_path, sizeof sa.sun_path, "%s", path);
            if (getuid() == 0) {
                epd_wl_set_peers(s, (uid_t)-1, getegid());          /* (a group set, so getpwuid is asked too) */
                CHECK(!chmod(path, 0666), "chmod");
                int sync[2];
                CHECK(!pipe(sync), "pipe");
                pid_t kid = fork();
                if (kid == 0) {
                    alarm(10);
                    if (setgroups(0, NULL) || setresgid(4000000001u, 4000000001u, 4000000001u) ||
                        setresuid(4000000000u, 4000000000u, 4000000000u)) _exit(2);
                    int c = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
                    if (c < 0 || connect(c, (struct sockaddr *)&sa, sizeof sa)) _exit(3);
                    if (write(sync[1], "c", 1) != 1) _exit(5);
                    char x;
                    _exit(recv(c, &x, 1, 0) == 0 ? 0 : 4);          /* 0 bytes: the daemon closed it */
                }
                close(sync[1]);
                char c;
                CHECK(kid > 0 && read(sync[0], &c, 1) == 1, "the unprivileged peer did not connect");
                close(sync[0]);
                epd_wl_dispatch(s);                                 /* accept: refused */
                int st = -1;
                CHECK(kid > 0 && waitpid(kid, &st, 0) == kid && WIFEXITED(st) && WEXITSTATUS(st) == 0,
                      "the refused unprivileged connection: child status 0x%x (want exit 0: closed by the daemon)", st);
                epd_wl_set_peers(s, 0, (gid_t)-1);
            } else {
                epd_wl_set_peers(s, getuid() + 1, (gid_t)-1);
                int be2 = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
                CHECK(!connect(be2, (struct sockaddr *)&sa, sizeof sa), "second connect");
                usleep(2000);
                epd_wl_dispatch(s);
                char x;
                CHECK(recv(be2, &x, 1, MSG_DONTWAIT) == 0, "the refused connection was not closed");
                close(be2);
                epd_wl_set_peers(s, getuid(), (gid_t)-1);
            }
            paint(0, all, 0x700000);
            frame(s, 1, 1, 0, NULL);
            epd_wl_next(s);
            answers(a, sizeof a);
            CHECK(!strcmp(a, "N1") && dmgs == 1, "the first backend after a refused peer: '%s', damage %d (want N1, 1)", a, dmgs);
        }
        teardown(s);

        /* an undersized memfd: the buffer is refused, a frame for it answered, nothing read (no SIGBUS) */
        s = setup(path, 1, 1);
        int sh = memfd_create("epd-wl-test-short", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(sh >= 0 && !ftruncate(sh, 4096), "memfd");
        struct glassine_epd_msg sm = { .type = GLASSINE_EPD_BUF, .id = 4, .width = W, .height = H, .stride = W * 4, .format = 0x34325258u };
        be_send(&sm, sh);
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 4, 1, 0, NULL);
        epd_wl_done(s);
        answers(a, sizeof a);
        CHECK(!strcmp(a, "D1") && converts == 0 && dmgs == 0, "short memfd: '%s', %d converts, %d damage (want D1, 0, 0)", a, converts, dmgs);
        /* the same through DMABUF, which maps lazily */
        sm.type = GLASSINE_EPD_DMABUF; sm.id = 5;
        be_send(&sm, sh);
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 5, 2, 0, NULL);
        epd_wl_done(s);
        answers(a, sizeof a);
        CHECK(!strcmp(a, "D2") && converts == 0, "short memfd as DMABUF: '%s', %d converts (want D2, 0)", a, converts);
        /* an offset that pushes a big enough file past its end */
        int ok = memfd_create("epd-wl-test-off", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(ok >= 0 && !ftruncate(ok, W * H * 4), "memfd");
        sm.type = GLASSINE_EPD_BUF; sm.id = 6; sm.offset = 64;
        be_send(&sm, ok);
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 6, 3, 0, NULL);
        epd_wl_done(s);
        answers(a, sizeof a);
        CHECK(!strcmp(a, "D3") && converts == 0, "offset past the end: '%s', %d converts (want D3, 0)", a, converts);
        close(ok);
        /* a memfd that allows no sealing, and a regular file: both could be truncated under the mapping */
        int ns = memfd_create("epd-wl-test-nos", MFD_CLOEXEC);
        CHECK(ns >= 0 && !ftruncate(ns, W * H * 4), "memfd");
        sm.id = 7; sm.offset = 0;
        be_send(&sm, ns);
        FILE *tf = tmpfile();
        CHECK(tf && !ftruncate(fileno(tf), W * H * 4), "tmpfile");
        sm.id = 8;
        be_send(&sm, fileno(tf));
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 7, 4, 0, NULL);
        epd_wl_done(s);
        frame(s, 8, 5, 0, NULL);
        epd_wl_done(s);
        answers(a, sizeof a);
        CHECK(!strcmp(a, "D4 D5") && converts == 0, "unsealable memfd / regular file: '%s', %d converts (want D4 D5, 0)", a, converts);
        close(ns); fclose(tf);
        /* a good buffer shrunk by its sender after BUF: it can't be (sealed), and the frame is read whole */
        int gd = memfd_create("epd-wl-test-good", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(gd >= 0 && !ftruncate(gd, W * H * 4), "memfd");
        uint32_t *gm = mmap(NULL, W * H * 4, PROT_READ | PROT_WRITE, MAP_SHARED, gd, 0);
        for (int k = 0; k < W * H; k++) gm[k] = 0x900000u + k;
        sm.id = 9;
        be_send(&sm, gd);
        usleep(2000);
        epd_wl_dispatch(s);
        errno = 0;
        CHECK(ftruncate(gd, 4096) < 0 && errno == EPERM, "a memfd handed over could be shrunk (errno %d)", errno);
        frame(s, 9, 6, 0, NULL);
        epd_wl_flush(s);
        CHECK(converts > 0 && !memcmp(img, gm, sizeof img), "the sealed buffer was not read whole");
        epd_wl_done(s);
        munmap(gm, W * H * 4); close(gd);
        /* a sender that sealed it already is as good */
        gd = memfd_create("epd-wl-test-sealed", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(gd >= 0 && !ftruncate(gd, W * H * 4) && !fcntl(gd, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_SEAL), "sealed memfd");
        converts = 0;
        sm.id = 10;
        be_send(&sm, gd);
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 10, 7, 0, NULL);
        epd_wl_flush(s);
        CHECK(converts > 0, "a buffer sealed by the sender was refused");
        epd_wl_done(s);
        close(gd);
        /* a refused re-send of a live id leaves no buffer for it: its frames are not read from the old one */
        gd = memfd_create("epd-wl-test-resend", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(gd >= 0 && !ftruncate(gd, W * H * 4), "memfd");
        sm.id = 11;
        be_send(&sm, gd);
        close(gd);
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 11, 8, 0, NULL);
        epd_wl_flush(s);
        epd_wl_done(s);
        answers(a, sizeof a);
        converts = 0;
        gd = memfd_create("epd-wl-test-resend-short", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(gd >= 0 && !ftruncate(gd, 4096), "memfd");
        be_send(&sm, gd);                   /* id 11 again, refused (too short) */
        close(gd);
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 11, 9, 0, NULL);
        epd_wl_flush(s);
        epd_wl_done(s);
        answers(a, sizeof a);
        CHECK(!strcmp(a, "D9") && converts == 0, "frame for an id whose re-send was refused: '%s', %d converts (want D9, 0)", a, converts);
        /* a stride of 2^31 or more: a sparse memfd of stride * height bytes passes the size check, but
         * cpu_rects' int stride would go negative and read below the mapping. Refused; 16 * width still read */
        gd = memfd_create("epd-wl-test-bigstride", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(gd >= 0 && !ftruncate(gd, (off_t)0x80000000u * H), "sparse memfd (%s)", strerror(errno));
        struct glassine_epd_msg bs = sm;
        bs.id = 12; bs.stride = 0x80000000u;
        be_send(&bs, gd);
        close(gd);
        usleep(2000);
        epd_wl_dispatch(s);
        converts = 0;
        frame(s, 12, 10, 0, NULL);
        epd_wl_flush(s);
        epd_wl_done(s);
        answers(a, sizeof a);
        CHECK(!strcmp(a, "D10") && converts == 0, "stride 2^31: '%s', %d converts (want D10, 0)", a, converts);
        gd = memfd_create("epd-wl-test-wide", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        CHECK(gd >= 0 && !ftruncate(gd, (off_t)16 * W * H), "memfd");
        uint32_t *wm = mmap(NULL, (size_t)16 * W * H, PROT_READ | PROT_WRITE, MAP_SHARED, gd, 0);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) wm[(size_t)y * 16 * W / 4 + x] = 0xa00000u + y * W + x;
        bs.id = 13; bs.stride = 16 * W;
        be_send(&bs, gd);
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 13, 11, 0, NULL);
        epd_wl_flush(s);
        int wide_ok = converts > 0;
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) wide_ok &= img[y * W + x] == 0xa00000u + y * W + x;
        CHECK(wide_ok, "stride 16 * width: not read as it is");
        epd_wl_done(s);
        munmap(wm, (size_t)16 * W * H); close(gd);
        /* the pointer's memfd too: a short one gives no pointer and no crash */
        {
            epd_wl_set_cursor(s, cur_fn, NULL);
            int cf = memfd_create("epd-wl-test-curshort", MFD_CLOEXEC | MFD_ALLOW_SEALING);
            CHECK(cf >= 0 && !ftruncate(cf, 4096), "memfd");
            struct glassine_epd_msg cmsg = { .type = GLASSINE_EPD_CURSOR_IMG, .width = 4, .height = 3, .stride = 16,
                                             .format = GLASSINE_EPD_CUR_PORTRAIT, .rect = { { 1, 2, 0, 0 } } };
            be_send(&cmsg, cf);
            struct glassine_epd_msg cpos = { .type = GLASSINE_EPD_CURSOR_POS, .rect = { { 10, 20, 0, 0 } } };
            be_send(&cpos, -1);
            usleep(2000);
            epd_wl_dispatch(s);
            CHECK(!cur.on, "a short cursor memfd gave a pointer");
            close(cf);
        }
        answers(a, sizeof a);
        teardown(s);
    }

    /* an R8 buffer in panel order (H x W, sway's grey output).
     * Its FRAME rects are panel rects; the damage callback gets them turned
     * back to portrait (panel col c, row r = portrait (r, H - 1 - c)), the
     * grey callback the panel rect and its pixels */
    {
        epd_wl *g = epd_wl_open(path, W, H, rect_fn, NULL);
        epd_wl_set_damage(g, dmg_fn, NULL);
        epd_wl_set_grey(g, grey_fn);
        be = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
        struct sockaddr_un sa = { .sun_family = AF_UNIX };
        snprintf(sa.sun_path, sizeof sa.sun_path, "%s", path);
        if (connect(be, (struct sockaddr *)&sa, sizeof sa)) { perror("connect"); exit(1); }
        usleep(2000);
        epd_wl_dispatch(g);
        int st = H + 8;                 /* a padded stride, as GBM's */
        int fd = memfd_create("epd-wl-test-r8", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if (fd < 0 || ftruncate(fd, st * W)) { perror("memfd"); exit(1); }
        uint8_t *gb = mmap(NULL, st * W, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        for (int y = 0; y < W; y++)
            for (int x = 0; x < H; x++) gb[y * st + x] = (uint8_t)(x * 7 + y * 3);
        struct glassine_epd_msg m = { .type = GLASSINE_EPD_BUF, .id = 9, .width = H, .height = W, .stride = st, .format = 0x20203852u };
        be_send(&m, fd);
        close(fd);
        struct glassine_epd_msg bad = { .type = GLASSINE_EPD_BUF, .id = 10, .width = W, .height = H, .stride = W, .format = 0x20203852u };
        int fd2 = memfd_create("epd-wl-test-bad", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if (fd2 < 0 || ftruncate(fd2, W * H)) { perror("memfd"); exit(1); }
        be_send(&bad, fd2);                 /* R8 in portrait size: refused */
        close(fd2);
        usleep(2000);
        epd_wl_dispatch(g);
        dmgs = dmg_px = 0; greys = 0;
        struct glassine_epd_rect pr = { 5, 7, 11, 13 };     /* panel cols 5..15, rows 7..19 */
        frame(g, 9, 1, 1, &pr);
        /* portrait: x = rows 7..19 -> x 7, w 13; y = H - 16 .. H - 5 -> y H - 16, h 11 */
        CHECK(dmgs == 1 && last_dmg.x == 7 && last_dmg.y == H - 16 && last_dmg.w == 13 && last_dmg.h == 11,
              "grey damage %d,%d %dx%d (want 7,%d 13x11)", last_dmg.x, last_dmg.y, last_dmg.w, last_dmg.h, H - 16);
        epd_wl_flush(g);
        CHECK(greys == 1 && gr.x == 5 && gr.y == 7 && gr.w == 11 && gr.h == 13 && gr_ok,
              "grey rect %d: %d,%d %dx%d, pixels %s (want 1: 5,7 11x13, ok)", greys, gr.x, gr.y, gr.w, gr.h, gr_ok ? "ok" : "wrong");
        frame(g, 10, 2, 0, NULL);       /* the refused buffer: answered, nothing converted */
        epd_wl_done(g);
        CHECK(greys == 1, "a refused R8 buffer was converted");
        close(be);
        epd_wl_close(g);
        munmap(gb, st * W);
    }
    /* the pointer: a sprite in the backend's memfd (two slots), its hotspot,
     * its place; one callback per dispatch with the newest state */
    {
        s = setup(path, 1, 1);
        epd_wl_set_cursor(s, cur_fn, NULL);
        int fd = memfd_create("epd-wl-test-cur", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if (fd < 0 || ftruncate(fd, 2 * GLASSINE_EPD_CUR_SLOT)) { perror("memfd"); exit(1); }
        uint8_t *cm = mmap(NULL, 2 * GLASSINE_EPD_CUR_SLOT, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        uint32_t *s1 = (uint32_t *)(cm + GLASSINE_EPD_CUR_SLOT), *s0 = (uint32_t *)cm;
        for (int v = 0; v < 3; v++)
            for (int u = 0; u < 4; u++) { s1[v * 6 + u] = 0xff000000u | v << 8 | u; s0[v * 4 + u] = 0x80000000u | v << 8 | u; }
        curs = 0;
        struct glassine_epd_msg m = { .type = GLASSINE_EPD_CURSOR_IMG, .width = 4, .height = 3, .stride = 24, .offset = GLASSINE_EPD_CUR_SLOT,
                                 .format = GLASSINE_EPD_CUR_PORTRAIT, .rect = { { 1, 2, 0, 0 } } };
        be_send(&m, fd);
        struct glassine_epd_msg pos = { .type = GLASSINE_EPD_CURSOR_POS, .rect = { { 10, 20, 0, 0 } } };
        be_send(&pos, -1);
        usleep(2000);
        epd_wl_dispatch(s);
        int px_ok = 1;
        for (int v = 0; v < 3; v++)
            for (int u = 0; u < 4; u++) px_ok &= cur_px[v * 4 + u] == (0xff000000u | v << 8 | u);
        CHECK(curs == 1 && cur.on && cur.img && cur.r.x == 9 && cur.r.y == 18 && cur.r.w == 4 && cur.r.h == 3 && px_ok,
              "pointer IMG+POS: %d calls, on %d img %d, %d,%d %dx%d, sprite %s (want 1, 1 1, 9,18 4x3, ok)",
              curs, cur.on, cur.img, cur.r.x, cur.r.y, cur.r.w, cur.r.h, px_ok ? "ok" : "wrong");
        pos.rect[0].x = 12; be_send(&pos, -1);
        pos.rect[0].x = 14; be_send(&pos, -1);  /* two moves, one dispatch: the newest */
        usleep(2000);
        epd_wl_dispatch(s);
        CHECK(curs == 2 && cur.on && !cur.img && cur.moved && cur.r.x == 13, "pointer POS x2: %d calls, img %d moved %d, x %d (want 2, 0 1, 13)", curs, cur.img, cur.moved, cur.r.x);
        epd_wl_dispatch(s);
        CHECK(curs == 2, "a dispatch without pointer news called back (%d)", curs);
        /* the grey output: sprite and place in panel order; the box must be the
         * one a FRAME rect over the same panel pixels gets */
        m.format = GLASSINE_EPD_CUR_PANEL; m.offset = 0; m.stride = 16; m.rect[0] = (struct glassine_epd_rect){ 0, 0, 0, 0 };
        be_send(&m, -1);
        pos.rect[0] = (struct glassine_epd_rect){ 5, 7, 0, 0 };
        be_send(&pos, -1);
        usleep(2000);
        epd_wl_dispatch(s);
        /* the R8 buffer for the comparison frame */
        int gfd = memfd_create("epd-wl-test-r8c", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if (gfd < 0 || ftruncate(gfd, H * W)) { perror("memfd"); exit(1); }
        struct glassine_epd_msg gm = { .type = GLASSINE_EPD_BUF, .id = 7, .width = H, .height = W, .stride = H, .format = 0x20203852u };
        be_send(&gm, gfd);
        close(gfd);
        epd_wl_cursor pc = cur;
        struct glassine_epd_rect pr = { 5, 7, 4, 3 };
        dmgs = 0;
        usleep(2000);
        epd_wl_dispatch(s);
        frame(s, 7, 9, 1, &pr);
        px_ok = 1;
        for (int v = 0; v < 3; v++)             /* panel (u, v) = portrait (v, w - 1 - u): rows of h = 3 */
            for (int u = 0; u < 4; u++) px_ok &= cur_px[(3 - u) * 3 + v] == (0x80000000u | v << 8 | u);
        CHECK(pc.on && pc.img && pc.panel && pc.r.x == last_dmg.x && pc.r.y == last_dmg.y && pc.r.w == last_dmg.w && pc.r.h == last_dmg.h &&
              pc.r.x == 7 && pc.r.y == H - 9 && px_ok,
              "pointer, panel order: %d,%d %dx%d (a FRAME of the same pixels: %d,%d %dx%d; want 7,%d 3x4), sprite %s",
              pc.r.x, pc.r.y, pc.r.w, pc.r.h, last_dmg.x, last_dmg.y, last_dmg.w, last_dmg.h, H - 9, px_ok ? "ok" : "wrong");
        epd_wl_done(s);
        m.width = 0; m.height = 0;              /* hidden */
        be_send(&m, -1);
        usleep(2000);
        epd_wl_dispatch(s);
        CHECK(!cur.on, "pointer width 0: still on");
        m.width = 4; m.height = 3; m.stride = 16;
        be_send(&m, -1);
        usleep(2000);
        epd_wl_dispatch(s);
        CHECK(cur.on, "pointer shown again: off");
        int n = curs;
        close(be);                              /* the backend goes: so does its pointer */
        usleep(2000);
        epd_wl_dispatch(s);
        CHECK(curs == n + 1 && !cur.on, "backend gone: %d calls, on %d (want 1, 0)", curs - n, cur.on);
        epd_wl_close(s);
        for (int b = 0; b < 3; b++) munmap(buf[b], W * H * 4);
        munmap(cm, 2 * GLASSINE_EPD_CUR_SLOT);
        close(fd);
    }
    /* content hints: FRAME's stride is what the app said, rect[nrect] where. The frame's
     * damage and its read are as without; a frame that says nothing, an unknown kind, a
     * place outside the buffer: nothing said */
    {
        epd_wl *h = setup(path, 1, 1);
        epd_wl_set_hint(h, hint_fn, NULL);
        struct glassine_epd_rect d = { 10, 20, 30, 20 }, where = { 8, 16, 40, 20 }, off = { W + 5, 0, 10, 10 };
        memset(&hint, 0, sizeof hint);
        paint(0, d, 0x101010);
        frame(h, 1, 1, 1, &d);
        CHECK(hint.calls == 1 && hint.kind == 0 && hint.n == 1 && hint.r0.x == 10 && hint.r0.w == 30, "nothing said: %d calls, kind %d, %d rects", hint.calls, hint.kind, hint.n);
        int px0 = dmg_px, d0 = dmgs;
        paint(1, d, 0x202020);
        frame_said(h, 2, 2, 1, &d, GLASSINE_EPD_HINT_PAGE, where);
        CHECK(hint.calls == 2 && hint.kind == GLASSINE_EPD_HINT_PAGE && hint.hr.x == 8 && hint.hr.y == 16 && hint.hr.w == 40 && hint.hr.h == 20 && hint.n == 1,
              "page: %d calls, kind %d at %d,%d %dx%d", hint.calls, hint.kind, hint.hr.x, hint.hr.y, hint.hr.w, hint.hr.h);
        CHECK(dmgs == d0 + 1 && dmg_px - px0 == 30 * 20, "page: the damage is %d px in %d calls (want %d, 1): the hint's rect is no damage", dmg_px - px0, dmgs - d0, 30 * 20);
        paint(2, (struct glassine_epd_rect){ 0, 0, W, H }, 0x303030);
        px0 = dmg_px;
        frame_said(h, 3, 3, 0, NULL, GLASSINE_EPD_HINT_MOTION, where);      /* the whole buffer, a step */
        CHECK(hint.calls == 3 && hint.kind == GLASSINE_EPD_HINT_MOTION && hint.hr.w == 40 && dmg_px - px0 == W * H, "motion, whole buffer: kind %d, %d px", hint.kind, dmg_px - px0);
        paint(0, d, 0x404040);
        frame_said(h, 1, 4, 1, &d, 7, where);
        CHECK(hint.calls == 4 && hint.kind == 0, "an unknown kind: %d", hint.kind);
        paint(1, d, 0x505050);
        frame_said(h, 2, 5, 1, &d, GLASSINE_EPD_HINT_PAGE, off);
        CHECK(hint.calls == 5 && hint.kind == 0, "a place outside the buffer: kind %d", hint.kind);
        static const uint32_t kinds[] = { GLASSINE_EPD_HINT_FLASH, GLASSINE_EPD_HINT_UI, GLASSINE_EPD_HINT_FOLLOW, GLASSINE_EPD_HINT_FOLLOW + 1 };
        for (int i = 0; i < 4; i++) {
            paint((1 + i) % 3, d, 0x606060 + 0x101010 * i);
            frame_said(h, (1 + i) % 3 + 1, 6 + i, 1, &d, kinds[i], where);
            CHECK(hint.calls == 6 + i && hint.kind == (i < 3 ? (int)kinds[i] : 0), "kind %u: %d", kinds[i], hint.kind);
        }
        epd_wl_done(h);
        CHECK(memcmp(img, pic, sizeof img) == 0, "said frames: the picture read differs");
        teardown(h);
    }
    unlink(path);

    if (fails) { fprintf(stderr, "epd-wl: %d failures\n", fails); return 1; }
    printf("epd-wl: ok\n");
    return 0;
}
