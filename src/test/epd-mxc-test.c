/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd-ctrl-mxc.h on a made-up kernel: the panel is switched on with the first
 * picture, not before, and that picture is asked for once. */
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static int fake_ioctl(int fd, unsigned long req, void *arg);
#define ioctl fake_ioctl
#include "../epd-ctrl-mxc.h"
#undef ioctl

#define W 64
#define H 48
static int ons, offs, submits, last_full, last_x, on_error;
static uint8_t first_px;                /* what the buffer held when the panel was switched on */
static epd_mxc m;

static int fake_ioctl(int fd, unsigned long req, void *arg)
{
    (void)fd;
    if (req == DRM_IOCTL_VERSION) {
        struct drm_version *v = arg;
        memcpy(v->name, "mxc_epdc", 8);
    } else if (req == DRM_IOCTL_MXC_EPDC_QUERY) {
        struct drm_mxc_epdc_query *q = arg;
        *q = (struct drm_mxc_epdc_query){ .version = 2, .width = W, .height = H, .max_running = 16, .num_waveform_modes = 7,
                                          .waveform_du = 1, .waveform_gc16 = 2, .waveform_gc4 = 3 };
    } else if (req == DRM_IOCTL_MODE_GETRESOURCES) {
        struct drm_mode_card_res *r = arg;
        if (r->crtc_id_ptr) { *(uint32_t *)(uintptr_t)r->crtc_id_ptr = 31; *(uint32_t *)(uintptr_t)r->connector_id_ptr = 41; }
        r->count_crtcs = r->count_connectors = 1;
    } else if (req == DRM_IOCTL_MODE_GETCONNECTOR) {
        struct drm_mode_get_connector *c = arg;
        if (c->modes_ptr) *(struct drm_mode_modeinfo *)(uintptr_t)c->modes_ptr = (struct drm_mode_modeinfo){ .hdisplay = W, .vdisplay = H };
        c->count_modes = 1;
    } else if (req == DRM_IOCTL_MODE_CREATE_DUMB) {
        struct drm_mode_create_dumb *d = arg;
        d->handle = 5; d->pitch = d->width; d->size = (uint64_t)W * H;
    } else if (req == DRM_IOCTL_MODE_ADDFB2) {
        ((struct drm_mode_fb_cmd2 *)arg)->fb_id = 9;
    } else if (req == DRM_IOCTL_MODE_SETCRTC) {
        struct drm_mode_crtc *s = arg;
        assert(s->crtc_id == 31);
        if (!s->mode_valid) { offs++; return 0; }
        if (on_error) { errno = on_error; return -1; }
        assert(s->fb_id == 9 && s->count_connectors == 1 && *(uint32_t *)(uintptr_t)s->set_connectors_ptr == 41 &&
               s->mode.hdisplay == W && s->mode.vdisplay == H);
        first_px = m.c.fb[0];
        ons++;
    } else if (req == DRM_IOCTL_MXC_EPDC_SUBMIT) {
        struct drm_mxc_epdc_submit *s = arg;
        assert(ons > offs);             /* (the driver refuses it while the pipe is off) */
        submits++;
        last_full = s->update_mode == DRM_MXC_EPDC_UPDATE_FULL;
        last_x = (int)s->x;
    }
    return 0;
}

int main(void)
{
    char p[] = "/tmp/epd-mxc-test.XXXXXX";
    int t = mkstemp(p);
    assert(t >= 0 && !ftruncate(t, W * H));
    setenv("GLASSINE_EPDD_CARD", p, 1);
    epd_ctrl *c = epd_mxc_init(&m);
    epd_area all = { 0, 0, W, H }, part = { 8, 8, 8, 8 };

    assert(!c->open(c) && c->width == W && c->height == H && c->push);
    assert(!ons && !submits);           /* (opened only: the panel keeps its picture) */
    c->fb[0] = 0x30;
    assert(!c->submit(c, all, EPD_CW_GC16, 1, 1, 0));
    assert(ons == 1 && first_px == 0x30 && submits == 1 && !last_full);
    assert(!c->submit(c, part, EPD_CW_GC16, 1, 2, 0));
    assert(ons == 1 && submits == 2 && last_full && last_x == 8);
    c->close(c);
    assert(offs == 1);

    /* never drawn: nothing to switch off */
    assert(!c->open(c));
    c->close(c);
    assert(ons == 1 && offs == 1);

    /* a driver that can't: an error, never "try again after events" */
    assert(!c->open(c));
    on_error = EBUSY;
    assert(c->submit(c, all, EPD_CW_GC16, 1, 3, 0) == -EIO && submits == 2);
    on_error = 0;
    assert(!c->submit(c, all, EPD_CW_GC16, 1, 4, 0) && ons == 2 && !last_full);
    c->close(c);
    assert(offs == 2);
    close(t);
    unlink(p);
    puts("epd-mxc: ok");
    return 0;
}
