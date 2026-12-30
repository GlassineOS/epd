# glassine-epdd: the recovery's panel daemon (CPU engine, static)
# glassine-epd-show: shows a PGM on the panel (boot splash, static)
# glassine-epdd-desktop-ctrl: the same daemon without the engine, for a panel with a controller of
#   its own (specs/001-panel-back-ends); installed by install-ctrl as glassine-epdd-desktop
# glassine-epdlab: blind synthetic panel tests (raw drive frames; the desktop daemon hands its process over)
# glassine-epdd-desktop: the desktop session's panel daemon (GPU engine; its frames come from sway)
CC ?= cc
CFLAGS ?= -O2
WARN = -Wall -Wno-format-truncation
DRM_CFLAGS = $(shell pkg-config --cflags libdrm 2>/dev/null || echo -I/usr/include/libdrm)
PREFIX ?= /usr
S = src

all: glassine-epdd glassine-epd-show glassine-epdlab glassine-epdd-desktop

glassine-epdd: $(S)/glassine-epdd.c $(S)/epd-engine.c $(S)/epd-drm.c $(S)/epd-adapter.h
	$(CC) -static $(CFLAGS) $(WARN) $(DRM_CFLAGS) -o $@ $(filter %.c,$^) -lm -lpthread

glassine-epd-show: $(S)/glassine-epd-show.c $(S)/epd-engine.c $(S)/epd-drm.c $(S)/epd-adapter.h
	$(CC) -static $(CFLAGS) $(WARN) $(DRM_CFLAGS) -o $@ $(filter %.c,$^) -lm -lpthread

glassine-epdlab: $(S)/glassine-epdlab.c $(S)/epd-engine.c $(S)/epd-drm.c $(S)/epd-adapter.h $(S)/epd-dither.h $(S)/epd-bluenoise.h $(S)/epd-melt.h
	$(CC) -static $(CFLAGS) $(WARN) $(DRM_CFLAGS) -o $@ $(filter %.c,$^) -lm -lpthread

DESKTOP_SRC = $(S)/glassine-epdd-desktop.c $(S)/epd-wl.c $(S)/epd-ingest.c $(S)/epd-policy.c \
	$(S)/epd-motion.c $(S)/epd-engine.c $(S)/epd-drm.c $(S)/epd-gpu.c $(S)/epd-stagger.c \
	$(S)/epd-brush.c $(S)/epd-penstyle.c
glassine-epdd-desktop: $(DESKTOP_SRC) $(S)/epd-adapter.h $(S)/epd-said.h $(S)/epd-commit-row.h $(S)/epd-ctrl-row.h
	$(CC) $(CFLAGS) -fvect-cost-model=cheap -Wall -DEPD_GPU -DEGL_NO_X11 $(DRM_CFLAGS) -o $@ $(DESKTOP_SRC) \
		-lEGL -lm -lpthread -ldrm

CTRL_SRC = $(S)/glassine-epdd-desktop.c $(S)/epd-wl.c $(S)/epd-policy.c $(S)/epd-motion.c
glassine-epdd-desktop-ctrl: $(CTRL_SRC) $(S)/epd-adapter.h $(S)/epd-backend.h $(S)/epd-ctrl.h $(S)/epd-ctrl-row.h $(S)/epd-be-ctrl.h \
		$(S)/epd-ctrl-mxc.h $(S)/epd-mxc-uapi.h $(S)/epd-ctrl-sim.h $(S)/epd-said.h $(S)/epd-commit-row.h
	$(CC) $(CFLAGS) $(WARN) $(DRM_CFLAGS) -DEPDD_NO_ENGINE -DEPDD_BE_MXC -o $@ $(CTRL_SRC) -lm -lpthread

install-ctrl: glassine-epdd-desktop-ctrl
	install -Dm755 glassine-epdd-desktop-ctrl $(DESTDIR)$(PREFIX)/sbin/glassine-epdd-desktop

check:
	sh $(S)/test/run.sh

# the refresh policy and the controller build alone: what its package can run
check-ctrl:
	sh $(S)/test/run.sh ctrl

install: all
	install -Dm755 glassine-epdd $(DESTDIR)$(PREFIX)/sbin/glassine-epdd
	install -Dm755 glassine-epd-show $(DESTDIR)$(PREFIX)/sbin/glassine-epd-show
	install -Dm755 glassine-epdlab $(DESTDIR)$(PREFIX)/sbin/glassine-epdlab
	install -Dm755 $(S)/glassine-epdlab-photo.py $(DESTDIR)$(PREFIX)/bin/glassine-epdlab-photo
	install -Dm755 glassine-epdd-desktop $(DESTDIR)$(PREFIX)/sbin/glassine-epdd-desktop
	install -Dm644 $(S)/glassine-epd-proto.h $(DESTDIR)$(PREFIX)/include/glassine/glassine-epd-proto.h
	install -Dm644 $(S)/glassine-epd-output-proto.h $(DESTDIR)$(PREFIX)/include/glassine/glassine-epd-output-proto.h

clean:
	rm -f glassine-epdd glassine-epd-show glassine-epdlab glassine-epdd-desktop glassine-epdd-desktop-ctrl

.PHONY: all check check-ctrl install install-ctrl clean
