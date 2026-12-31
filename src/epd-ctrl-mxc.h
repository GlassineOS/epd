/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-ctrl-mxc: the i.MX EPDC (GlassineOS/linux, mxc-epdc) as a controller
 * (epd-ctrl.h), through the driver's own ioctls (epd-mxc-uapi.h). Plain kernel
 * interfaces, no libdrm: a dumb buffer, the panel's one mode, and the daemon
 * the DRM master (the compositor draws to the daemon, not to the card). The
 * driver sets the panel's voltages and picks the temperature itself.
 *
 * epd.conf has no key for the card: the first /dev/dri/card* whose driver is
 * mxc_epdc, or GLASSINE_EPDD_CARD. Header only. */
#ifndef EPD_CTRL_MXC_H
#define EPD_CTRL_MXC_H
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <drm.h>
#include <drm_fourcc.h>
#include <drm_mode.h>
#include "epd-ctrl.h"
#include "epd-mxc-uapi.h"

/* A2 in the waveform files of this panel generation; the query does not report it */
#define MXC_WAVE_A2 6

typedef struct {
    epd_ctrl c;
    int fd;
    uint32_t handle, fb_id, crtc, conn;
    struct drm_mode_modeinfo mode;
    int on;                             /* the pipe is enabled: from the first submit on */
    size_t size;
    struct drm_mxc_epdc_query q;
    int wave[EPD_CW_N];
} epd_mxc;

static int mxc_ioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do r = ioctl(fd, req, arg); while (r < 0 && (errno == EINTR || errno == EAGAIN));
    return r < 0 ? -errno : 0;
}

/* the card of the mxc_epdc driver: an fd, or -errno */
static int mxc_find(void)
{
    const char *env = getenv("GLASSINE_EPDD_CARD");
    for (int i = 0; i < 8; i++) {
        char p[64], name[32] = "";
        snprintf(p, sizeof p, "/dev/dri/card%d", i);
        int fd = open(env && *env ? env : p, O_RDWR | O_CLOEXEC | O_NONBLOCK);
        if (fd >= 0) {
            struct drm_version v = { .name = name, .name_len = sizeof name - 1 };
            if (!mxc_ioctl(fd, DRM_IOCTL_VERSION, &v) && !strcmp(name, "mxc_epdc")) return fd;
            close(fd);
        }
        if (env && *env) break;
    }
    return -ENODEV;
}

static void mxc_close(epd_ctrl *c)
{
    epd_mxc *m = (epd_mxc *)c;
    if (m->fd < 0) return;
    if (m->on) {                        /* the pipe off: the driver takes the panel's supplies down */
        struct drm_mode_crtc off = { .crtc_id = m->crtc };
        mxc_ioctl(m->fd, DRM_IOCTL_MODE_SETCRTC, &off);
    }
    if (c->fb) munmap(c->fb, m->size);
    if (m->fb_id) mxc_ioctl(m->fd, DRM_IOCTL_MODE_RMFB, &m->fb_id);
    if (m->handle) {
        struct drm_mode_destroy_dumb d = { .handle = m->handle };
        mxc_ioctl(m->fd, DRM_IOCTL_MODE_DESTROY_DUMB, &d);
    }
    close(m->fd);
    m->fd = -1;
    m->on = 0;
    m->crtc = m->fb_id = m->handle = 0;
    c->fb = NULL;
}

/* the connector's first mode on a crtc, with a buffer of its size */
static int mxc_modeset(epd_mxc *m)
{
    uint32_t crtcs[8], conns[8], encs[8], props[64];
    uint64_t vals[64];
    struct drm_mode_modeinfo modes[8];
    struct drm_mode_card_res res = { 0 };
    int r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_GETRESOURCES, &res);
    if (r) return r;
    if (!res.count_crtcs || !res.count_connectors || res.count_crtcs > 8 || res.count_connectors > 8 || res.count_encoders > 8) return -ENODEV;
    res.count_fbs = 0;
    res.crtc_id_ptr = (uintptr_t)crtcs;
    res.connector_id_ptr = (uintptr_t)conns;
    res.encoder_id_ptr = (uintptr_t)encs;
    if ((r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_GETRESOURCES, &res))) return r;
    /* (the first call counts and, with no modes asked, probes) */
    struct drm_mode_get_connector con = { .connector_id = conns[0] };
    if ((r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_GETCONNECTOR, &con))) return r;
    if (!con.count_modes || con.count_modes > 8 || con.count_props > 64 || con.count_encoders > 8) return -ENODEV;
    uint32_t cenc[8];
    con.modes_ptr = (uintptr_t)modes;
    con.props_ptr = (uintptr_t)props;
    con.prop_values_ptr = (uintptr_t)vals;
    con.encoders_ptr = (uintptr_t)cenc;
    if ((r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_GETCONNECTOR, &con))) return r;
    /* grey, a byte a pixel; a driver before that takes XRGB8888 only */
    struct drm_mode_create_dumb d;
    for (int cpp = 1;; cpp = 4) {
        d = (struct drm_mode_create_dumb){ .width = modes[0].hdisplay, .height = modes[0].vdisplay, .bpp = (uint32_t)cpp * 8 };
        if ((r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_CREATE_DUMB, &d))) return r;
        m->handle = d.handle;
        m->size = d.size;
        struct drm_mode_fb_cmd2 f = { .width = d.width, .height = d.height, .pixel_format = cpp == 1 ? DRM_FORMAT_R8 : DRM_FORMAT_XRGB8888,
                                      .handles = { d.handle }, .pitches = { d.pitch } };
        r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_ADDFB2, &f);
        m->c.fb_cpp = cpp;
        m->fb_id = f.fb_id;
        if (!r) break;
        if (cpp == 4) return r;
        struct drm_mode_destroy_dumb x = { .handle = m->handle };
        mxc_ioctl(m->fd, DRM_IOCTL_MODE_DESTROY_DUMB, &x);
        m->handle = m->fb_id = 0;
    }
    struct drm_mode_map_dumb map = { .handle = d.handle };
    if ((r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_MAP_DUMB, &map))) return r;
    void *p = mmap(NULL, m->size, PROT_READ | PROT_WRITE, MAP_SHARED, m->fd, (off_t)map.offset);
    if (p == MAP_FAILED) return -errno;
    m->c.fb = p;
    m->c.fb_stride = (int)d.pitch / m->c.fb_cpp;
    m->c.width = (int)d.width;
    m->c.height = (int)d.height;
    memset(p, 0xff, m->size);
    m->mode = modes[0];
    m->conn = conns[0];
    m->crtc = crtcs[0];
    return 0;
}

/* the panel on, with the first picture in the buffer: until then it keeps what the boot loader drew, and the
 * driver starts from that when it was handed over, else it clears the panel */
static int mxc_on(epd_mxc *m)
{
    struct drm_mode_crtc set = { .crtc_id = m->crtc, .fb_id = m->fb_id, .set_connectors_ptr = (uintptr_t)&m->conn,
                                 .count_connectors = 1, .mode = m->mode, .mode_valid = 1 };
    int r = mxc_ioctl(m->fd, DRM_IOCTL_MODE_SETCRTC, &set);
    if (r) return r == -EBUSY ? -EIO : r;       /* (no event would follow) */
    m->on = 1;
    return 0;
}

static int mxc_open(epd_ctrl *c)
{
    epd_mxc *m = (epd_mxc *)c;
    if ((m->fd = mxc_find()) < 0) return m->fd;
    int r = mxc_ioctl(m->fd, DRM_IOCTL_SET_MASTER, NULL);
    if (!r) r = mxc_ioctl(m->fd, DRM_IOCTL_MXC_EPDC_QUERY, &m->q);
    if (!r && m->q.version < 1) r = -EPROTO;
    if (!r) r = mxc_modeset(m);
    if (r) { mxc_close(c); return r; }
    const struct drm_mxc_epdc_query *q = &m->q;
    m->wave[EPD_CW_DU] = (int)q->waveform_du;
    m->wave[EPD_CW_GC16] = (int)q->waveform_gc16;
    m->wave[EPD_CW_GC4] = (int)q->waveform_gc4;
    m->wave[EPD_CW_A2] = MXC_WAVE_A2;
    c->waves = 1u << EPD_CW_DU | 1u << EPD_CW_GC16;
    if (q->waveform_gc4 != q->waveform_gc16 && q->waveform_gc4 != q->waveform_init && q->waveform_gc4 < q->num_waveform_modes)
        c->waves |= 1u << EPD_CW_GC4;
    if (MXC_WAVE_A2 < q->num_waveform_modes && MXC_WAVE_A2 != q->waveform_init && MXC_WAVE_A2 != q->waveform_du &&
        MXC_WAVE_A2 != q->waveform_gc4 && MXC_WAVE_A2 != q->waveform_gc16)
        c->waves |= 1u << EPD_CW_A2;
    c->max_running = q->max_running ? (int)q->max_running : 1;
    c->push = q->version >= 2;          /* (an older kernel: fast motion leaves its shadow until a full refresh) */
    fprintf(stderr, "glassine-epdd-desktop: mxc-epdc: %dx%d, %u waveform modes (du %u gc4 %u gc16 %u%s), %d at once\n",
            c->width, c->height, q->num_waveform_modes, q->waveform_du, q->waveform_gc4, q->waveform_gc16,
            c->waves >> EPD_CW_A2 & 1 ? ", a2 6" : ", no a2", c->max_running);
    return 0;
}

static_assert(EPD_CTRL_PUSH == DRM_MXC_EPDC_SUBMIT_PUSH && EPD_CTRL_BALANCE == DRM_MXC_EPDC_SUBMIT_BALANCE, "the driver's flags");

static int mxc_submit(epd_ctrl *c, epd_area a, int wave, int full, uint64_t cookie, unsigned flags)
{
    epd_mxc *m = (epd_mxc *)c;
    if (m->fd < 0) return -ENODEV;
    if (!m->on) {
        int r = mxc_on(m);
        if (r) return r;
        full = 0;                       /* (switching it on drew the buffer: not once more) */
    }
    struct drm_mxc_epdc_submit s = { .cookie = cookie, .fb_id = m->fb_id, .x = (uint32_t)a.x, .y = (uint32_t)a.y,
        .width = (uint32_t)a.w, .height = (uint32_t)a.h, .waveform_mode = (uint32_t)m->wave[wave],
        .update_mode = full ? DRM_MXC_EPDC_UPDATE_FULL : DRM_MXC_EPDC_UPDATE_PARTIAL, .flags = flags };
    int r;                              /* (EAGAIN is not retried here: it would spin) */
    do r = ioctl(m->fd, DRM_IOCTL_MXC_EPDC_SUBMIT, &s); while (r < 0 && errno == EINTR);
    if (r >= 0) return 0;
    return errno == EAGAIN ? -EBUSY : -errno;
}

static int mxc_events(epd_ctrl *c, epd_ctrl_done *out, int n)
{
    epd_mxc *m = (epd_mxc *)c;
    if (m->fd < 0) return -ENODEV;
    /* (a read returns whole events only) */
    union { char b[16 * sizeof(struct drm_mxc_epdc_event_done)]; struct drm_event e; } u;
    size_t want = (size_t)(n < 16 ? n : 16) * sizeof(struct drm_mxc_epdc_event_done);
    ssize_t got = read(m->fd, u.b, want);
    if (got < 0) return errno == EAGAIN || errno == EINTR ? 0 : -errno;
    int k = 0;
    for (ssize_t o = 0; o + (ssize_t)sizeof(struct drm_event) <= got && k < n;) {
        struct drm_event e;
        memcpy(&e, u.b + o, sizeof e);
        if (e.length < sizeof e || o + (ssize_t)e.length > got) break;
        if (e.type == DRM_MXC_EPDC_EVENT_UPDATE_DONE && e.length >= sizeof(struct drm_mxc_epdc_event_done)) {
            struct drm_mxc_epdc_event_done d;
            memcpy(&d, u.b + o, sizeof d);
            out[k++] = (epd_ctrl_done){ d.cookie, d.status };
        }
        o += e.length;
    }
    return k;
}

static void mxc_wait(epd_ctrl *c, int ms)
{
    struct pollfd p = { ((epd_mxc *)c)->fd, POLLIN, 0 };
    poll(&p, 1, ms);
}
static int mxc_fd(epd_ctrl *c) { return ((epd_mxc *)c)->fd; }
static int64_t mxc_now(epd_ctrl *c)
{
    (void)c;
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static inline epd_ctrl *epd_mxc_init(epd_mxc *m)
{
    memset(m, 0, sizeof *m);
    m->fd = -1;
    /* about what the panel takes (its own waveforms decide; only pacing goes by these) */
    m->c = (epd_ctrl){ .name = "mxc-epdc", .max_running = 1, .ms = { 280, 130, 300, 540 }, .open = mxc_open,
                       .close = mxc_close, .submit = mxc_submit, .events = mxc_events, .wait = mxc_wait, .fd = mxc_fd, .now = mxc_now };
    return &m->c;
}
#endif
