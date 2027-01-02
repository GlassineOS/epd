#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright GlassineOS contributors
# Host tests of the engine, the refresh policy and the daemons' helpers.
# Most compare two code paths bit for bit (CPU vs GPU, banded vs serial, the
# hand-off inbox vs a direct submit); GPU tests exit 77 without a render node
# and count as skipped. WBF: a waveform file; by default a synthetic one
# (gen-test-wbf.py), which is enough for comparisons, not for a panel.
# Tests marked "real" check the engine's model against a real panel's
# waveform (settling, DC balance, cut lengths); they run only with WBF set.
#   run.sh            exit 0 = every test passed or was skipped
#   run.sh ctrl       only the policy and the controller build's tests (make check-ctrl:
#                     no engine, no waveform, no python3, no EGL)
#   WBF=FILE run.sh   also the "real" tests, on that waveform
set -e
cd "$(dirname "$0")"
REAL=${WBF:+1}
B=${TMPDIR:-/tmp}/glassine-epd-test; mkdir -p "$B"
V=$(mktemp -d); trap 'rm -rf "$V"' EXIT
if [ -z "${WBF:-}" ] && [ "${1:-}" != ctrl ]; then WBF=$B/test.wbf; ${PYTHON:-python3} gen-test-wbf.py "$WBF"; fi
CC="${CC:-cc} -DEGL_NO_X11"   # (EGL headers without X11's)
c() { $CC -O2 -Wall -Wextra "$@"; }
skip77() { r=$?; tail -20 "$1"; [ $r = 77 ]; }
# real NAME: skip the next test unless a real waveform was given
real() { [ -n "$REAL" ] && return 0; echo "$1: skipped (needs a real waveform: WBF=FILE)"; return 1; }
have_gl=0; printf '#include <EGL/egl.h>\n#include <gbm.h>\nint main(void){return 0;}\n' > "$V/t.c" &&
    $CC -o "$V/t" "$V/t.c" -lEGL -lgbm 2>/dev/null && have_gl=1

# the controller build's tests (run.sh ctrl runs these and the policy's alone)
ctrl_tests() {
# the back end for a panel with its own controller, on the simulated one (specs/001-panel-back-ends):
# overlap, newest content, fallback modes, failure and recovery
# a commit's rows, vectorized and a pixel at a time (on armv7 the NEON form it chooses at run time)
c -o $B/epd-commit-row-test epd-commit-row-test.c
$B/epd-commit-row-test
c -o $B/epd-ctrl-test epd-ctrl-test.c
$B/epd-ctrl-test 2>"$V/ct" || { cat "$V/ct"; false; }
# the i.MX driver's side of it, on a made-up kernel: when the panel is switched on
c -I/usr/include/libdrm -o $B/epd-mxc-test epd-mxc-test.c
$B/epd-mxc-test
# the daemon built without engine, GPU and pen: with the driver's back end it links without them,
# and end to end on the simulated controller (real time, about 40 s)
$CC -O2 -w -DEPDD_NO_ENGINE -DEPDD_BE_MXC -I/usr/include/libdrm -o $B/glassine-epdd-desktop-ctrl ../glassine-epdd-desktop.c ../epd-wl.c \
    ../epd-policy.c ../epd-motion.c -lm -lpthread
$CC -O2 -Wall -Wno-unused -DEPDD_NO_ENGINE -DEPDD_BE_SIM -o $B/epdd-ctrl-test epdd-ctrl-test.c ../epd-wl.c \
    ../epd-policy.c ../epd-motion.c -lm -lpthread \
    -Wl,--wrap=open,--wrap=fopen,--wrap=stat,--wrap=__stat_time64,--wrap=mkdir,--wrap=chown,--wrap=chmod,--wrap=unlink,--wrap=mkfifo,--wrap=opendir
mkdir "$V/ctrl"
timeout 120 $B/epdd-ctrl-test "$V/ctrl" 2>"$V/ec" || { tail -20 "$V/ec"; false; }
grep -E '^(check:|epdd-ctrl)' "$V/ec"
# the settings it starts with (debounce_ms=0, a2=any), and GLASSINE_EPDD, eink.conf and the FIFO over them
for m in defaults env conf; do
    mkdir "$V/ctrl-$m"
    timeout 60 $B/epdd-ctrl-test "$V/ctrl-$m" $m 2>"$V/ec" || { tail -20 "$V/ec"; false; }
    grep -E '^(check:|epdd-ctrl)' "$V/ec"
done
}

# the refresh policy: scenarios, and parity with the frozen copy in ref/ over the whole API
c -o $B/epd-policy-test ../epd-policy.c epd-policy-test.c -lm
$B/epd-policy-test
c -o $B/epd-ghost-test epd-ghost-test.c -lm
$B/epd-ghost-test
c -o $B/epd-refresh-test epd-refresh-test.c
$B/epd-refresh-test
c -o $B/epd-said-test ../epd-policy.c epd-said-test.c -lm
$B/epd-said-test
c -o $B/epd-policy-parity2 ../epd-policy.c ref/wrap.c epd-policy-parity2.c -lm
$B/epd-policy-parity2 100 5000
PARITY2_SELFTEST=1 $B/epd-policy-parity2 1 3000 | tail -1
PARITY2_SELFTEST=2 $B/epd-policy-parity2 1 3000 | tail -1
c -o $B/epd-motion-test ../epd-motion.c epd-motion-test.c -lm
$B/epd-motion-test

[ "${1:-}" != ctrl ] || { ctrl_tests; exit 0; }

# the pen's ink areas: whose stroke a contact is (the start decides), parity with the per-point rule
c -o $B/epd-inkarea-test ../epd-policy.c epd-inkarea-test.c -lm
$B/epd-inkarea-test > "$V/inkarea.log" || { cat "$V/inkarea.log"; false; }
tail -2 "$V/inkarea.log"

# the files a control line may name: only a file name in the daemon's directory, 0640, no symlinks
c -o $B/epd-profpath-test epd-profpath-test.c
$B/epd-profpath-test

# the knob list (epd-knobs.h): the control lines' parser == the one it replaced (every name and
# value, random lines), no name the tail of another, the engine's env once at epd_init
grep -oh '"[a-z0-9_]*=' ../glassine-epdd-desktop.c ../epd-policy.c | tr -d '"' | sort -u > "$V/names"
c -o $B/epd-knobs-test ../epd-engine.c ../epd-stagger.c epd-knobs-test.c -lpthread
$B/epd-knobs-test "$WBF" "$V/names"
# the desktop daemon on the stub (sway's host test links it so, ../../sway/test/host-test.sh EPDD=1):
# the stub's knobs come from the same list, so it links whatever the daemon sets
printf '#include <EGL/egl.h>\nint main(void){return 0;}\n' > "$V/x.c"
if $CC -DEGL_NO_X11 -o "$V/x" "$V/x.c" -lEGL 2>/dev/null; then
    $CC -O2 -w -o $B/glassine-epdd-desktop-stub ../glassine-epdd-desktop.c ../epd-wl.c ../epd-ingest.c ../epd-policy.c \
        ../epd-motion.c ../epd-engine.c ../epd-brush.c ../epd-penstyle.c epd-stream-stub.c -lEGL -lm -lpthread ||
        { echo "epd-stream-stub: FAIL: the desktop daemon does not link on the stub"; false; }
    echo "epd-stream-stub: the desktop daemon links on it"
    # its grab waits for the claim of the update under it (I10), alone: bursts elsewhere,
    # the pen's ink kept, the order of the submits (the stub, this test's submits)
    $CC -O2 -Wall -o $B/epdd-defer-test epdd-defer-test.c ../epd-wl.c ../epd-ingest.c ../epd-policy.c \
        ../epd-motion.c ../epd-engine.c ../epd-brush.c ../epd-penstyle.c epd-stream-stub.c -lEGL -lm -lpthread 2>"$V/dw" ||
        { cat "$V/dw"; false; }
    $B/epdd-defer-test
    # a popup right behind a run's end (its flash still running): DU, grab and GC16 at its paint,
    # only its own grab waiting behind the flash, nothing lost (virtual clock)
    $CC -O2 -Wall -o $B/epdd-popbusy-test epdd-popbusy-test.c ../epd-wl.c ../epd-ingest.c ../epd-policy.c \
        ../epd-motion.c ../epd-engine.c ../epd-brush.c ../epd-penstyle.c epd-stream-stub.c -lEGL -lm -lpthread \
        -Wl,--wrap=epd_wl_flush 2>"$V/pw" || { cat "$V/pw"; false; }
    $B/epdd-popbusy-test 2>"$V/pb" || { cat "$V/pb"; false; }
    grep '^epdd-popbusy' "$V/pb"
    # a recorded session through the daemon's own main(): every call to the panel as in
    # ref/epdd-replay.txt. A change that means to change them writes the file anew
    # (cp $B/epdd-replay.txt ref/) and says so; the others must not differ in one line
    W=""
    for f in clock_gettime poll open fopen stat mkdir chown chmod unlink mkfifo glob opendir readdir closedir ioctl \
        epd_stream_open epd_stream_set_content epd_stream_submit epd_stream_submit_ink epd_stream_submit_runend \
        epd_stream_free_ms epd_stream_unclaimed epd_stream_set_cut epd_stream_set_temp epd_stream_park \
        epd_stream_keepalive epd_stream_set_matched epd_stream_set_matched_rule epd_stream_set_nonblock \
        epd_stream_set_heal epd_stream_set_heal_len epd_stream_set_model epd_stream_set_snap epd_stream_set_hv \
        epd_stream_close; do W="$W,--wrap=$f"; done
    $CC -O2 -w -ffp-contract=off -U_FORTIFY_SOURCE -Dmain=desktop_main -c ../glassine-epdd-desktop.c -o $B/replay-daemon.o
    c -ffp-contract=off -U_FORTIFY_SOURCE -c epdd-replay-test.c -o $B/epdd-replay-test.o
    $CC -O2 -w -ffp-contract=off -U_FORTIFY_SOURCE -o $B/epdd-replay-test $B/epdd-replay-test.o $B/replay-daemon.o \
        ../epd-wl.c ../epd-ingest.c ../epd-policy.c ../epd-motion.c ../epd-engine.c ../epd-brush.c \
        ../epd-penstyle.c epd-stream-stub.c -lEGL -lm -lpthread -Wl$W
    mkdir "$V/replay"
    $B/epdd-replay-test "$V/replay" $B/epdd-replay.txt 2>"$V/rp" || { tail -20 "$V/rp"; false; }
    diff -u ref/epdd-replay.txt $B/epdd-replay.txt > "$V/rpd" ||
        { head -40 "$V/rpd"; echo "epdd-replay: FAIL: the calls to the panel differ from ref/epdd-replay.txt"; false; }
    echo "epdd-replay: ok ($(grep -c ' submit' ref/epdd-replay.txt) updates as recorded)"
else echo "epd-stream-stub, epdd-defer-test, epdd-popbusy-test, epdd-replay-test: skipped (no EGL to link the daemon)"; fi

# the device adapter (epd.conf) all the programs read: the waveform path, glassine-epdd's old
# parser, the old battery reader, pen and touch names, the sample conf
c -o $B/epd-adapter-test epd-adapter-test.c -lm
$B/epd-adapter-test ../../conf/epd.conf.onyx-noteair
# glassine-epdd (the recovery's daemon): its content plane is its grey, in panel coordinates
c -D_GNU_SOURCE -o $B/epdd-submit-test epdd-submit-test.c
$B/epdd-submit-test

ctrl_tests

# the group of the FIFO, the profile directory, eink.conf and the socket: named once
c -o $B/epd-group-test epd-group-test.c
$B/epd-group-test

# the engine on the CPU
if real epd-matched; then  # the matched-cut model's settling and DC figures
    c -o $B/epd-matched-test ../epd-engine.c epd-matched-test.c
    GLASSINE_CLAIM_STATE=arrays $B/epd-matched-test "$WBF" 40   # (reads the arrays)
fi
c -I.. -o $B/epd-flash-test ../epd-engine.c epd-flash-test.c
GLASSINE_CLAIM_STATE=arrays $B/epd-flash-test "$WBF" >/dev/null && echo "epd-flash: ok"   # (reads the arrays)
# the flash's owed boxes: a held box costs about one row a frame (the row hint), then it is flashed
c -I.. -o $B/epd-flash-owed-test epd-flash-owed-test.c -lpthread -lm
for m in arrays packed; do
    GLASSINE_CLAIM_STATE=$m $B/epd-flash-owed-test "$WBF" > "$V/fowed.log" 2>&1 || { cat "$V/fowed.log"; echo "epd-flash-owed ($m): FAIL"; false; }
done
grep 'flash_o' "$V/fowed.log" | cut -c1-150
echo "epd-flash-owed: ok"
# DC payback in a GC16's black phase: convergence, per pixel structure, caps, off == the engine before it
c -I.. -o $B/epd-pay-test ../epd-engine.c epd-pay-test.c -lpthread -lm
TMPDIR=$V $B/epd-pay-test "$WBF" > "$V/pay.log" && grep -c '^ok' "$V/pay.log" | sed 's/$/ epd-pay checks ok/' || { grep FAIL "$V/pay.log"; false; }
# (incl. the DC record's file: save, load into a fresh engine, equal bit for bit; the packed state's cold words and the bp4 planes too)
GLASSINE_CLAIM_STATE=packed TMPDIR=$V $B/epd-pay-test "$WBF" > "$V/pay-packed.log" && grep -c '^ok' "$V/pay-packed.log" | sed 's/$/ epd-pay checks ok (packed state)/' || { grep FAIL "$V/pay-packed.log"; false; }
# grey targets: paid where the GC16 has the black stretch, counted and left where it has none (the same level, no drive)
${PYTHON:-python3} gen-test-wbf.py "$V/shake.wbf" shake
${PYTHON:-python3} gen-test-wbf.py "$V/nosame.wbf" shake-nosame
$B/epd-pay-test "$WBF" grey "$V/shake.wbf" "$V/nosame.wbf" > "$V/pay-grey.log" && grep -c '^ok' "$V/pay-grey.log" | sed 's/$/ epd-pay grey checks ok/' || { grep FAIL "$V/pay-grey.log"; false; }
$B/epd-pay-test "$WBF" off | tail -1      # (exit 1 if the frames differ from the frozen hash of the engine without payback)
# the arrays' state, the packed one and the checking one drive the same frames with payback on
ph=""
for st in arrays packed check; do
    h=$(GLASSINE_CLAIM_STATE=$st $B/epd-pay-test "$WBF" hash) || { echo "epd-pay hash: FAIL ($st)"; false; }
    [ -z "$ph" ] && ph=$h
    [ "$h" = "$ph" ] || { echo "epd-pay hash: FAIL: $st differs: $h vs $ph"; false; }
done
echo "epd-pay: arrays, packed and check states drive identical frames ($ph)"
# EPD_MELT, the run end's DBK melt: the table (== meltdark's DBK, GC16's elsewhere), the dithered picture ends on its greys,
# the DC record counts the A2 to black and the melt, a motion step during it, on both states
c -I.. -o $B/epd-melt-test ../epd-engine.c epd-melt-test.c -lpthread -lm
for m in arrays packed; do
    GLASSINE_CLAIM_STATE=$m $B/epd-melt-test "$WBF" > "$V/melt.log" 2>&1 || { grep FAIL "$V/melt.log"; echo "epd-melt ($m): FAIL"; false; }
done
echo "epd-melt: $(grep -c '^ok' "$V/melt.log") checks ok (arrays, packed state)"
# the direct variants (EPD_MODE_DIRECT, the calm paints under settle=melt): grey -> dots -> grey, nothing driven away from where it goes
c -I.. -o $B/epd-direct-test ../epd-engine.c epd-direct-test.c -lpthread -lm
for m in arrays packed check; do
    GLASSINE_CLAIM_STATE=$m $B/epd-direct-test "$WBF" > "$V/direct.log" 2>&1 || { grep FAIL "$V/direct.log"; echo "epd-direct ($m): FAIL"; false; }
done
tail -1 "$V/direct.log"
# melt_rail (N frames into the own rail for black/white targets) and dc_pay_melt (the melt's DC payback): the table, the
# frames, the DC record, the owed flash; the frames with both knobs off are those of the engine before them (frozen hash)
c -I.. -o $B/epd-meltrail-test ../epd-engine.c epd-meltrail-test.c -lpthread -lm
for m in arrays packed check; do
    GLASSINE_CLAIM_STATE=$m $B/epd-meltrail-test "$WBF" > "$V/mrail.log" 2>&1 || { grep FAIL "$V/mrail.log"; echo "epd-meltrail ($m): FAIL"; false; }
    GLASSINE_CLAIM_STATE=$m $B/epd-meltrail-test "$WBF" hash > "$V/mhash.log" 2>&1 || { cat "$V/mhash.log"; echo "epd-meltrail hash ($m): FAIL"; false; }
done
echo "epd-meltrail: $(grep -c '^ok' "$V/mrail.log") checks ok (arrays, packed, check state); knobs off = the frames of settle=melt before them ($(grep -o '[0-9a-f]\{16\}' "$V/mhash.log" | head -1))"
# melt_seq (the melt's frames per level and rail as explicit sequences): the text, the table (the defaults == the build
# before it, hash), the engine's melt by sequences, a change under a running melt, the three claim states
c -I.. -o $B/epd-meltseq-test ../epd-engine.c epd-meltseq-test.c -lpthread -lm
for m in arrays packed check; do
    GLASSINE_CLAIM_STATE=$m $B/epd-meltseq-test "$WBF" > "$V/mseq.log" 2>&1 || { grep FAIL "$V/mseq.log"; echo "epd-meltseq ($m): FAIL"; false; }
done
echo "epd-meltseq: $(grep -c '^ok' "$V/mseq.log") checks ok (arrays, packed, check state); the pure counts = the tables of the build before melt_seq, the shipped melt_seq frozen"
# ink_grey (the pen's live ink in greys): greys land on their levels, only darker, the DC record, the exact repaint from
# the grey reached, the brush's greys and, with greys off, the bytes of the build before it
c -I.. -o $B/epd-greyink-test ../epd-engine.c ../epd-brush.c epd-greyink-test.c -lpthread -lm
for m in arrays packed check; do
    GLASSINE_CLAIM_STATE=$m $B/epd-greyink-test "$WBF" > "$V/gi.log" 2>&1 || { grep FAIL "$V/gi.log"; echo "epd-greyink ($m): FAIL"; false; }
done
echo "epd-greyink: $(grep -c '^ok' "$V/gi.log") checks ok (arrays, packed, check state)"
# run_end_preempt: a motion step takes the pixels of a run end's runs (melt, GC16 run end) and of the idle payback at the next
# frame boundary: no wait, the content reached, the DC record = the frames driven, the model = the saturating walk, three claim states
c -I.. -o $B/epd-runend-test ../epd-engine.c epd-runend-test.c -lpthread -lm
rh=
for m in arrays packed check; do
    GLASSINE_CLAIM_STATE=$m $B/epd-runend-test "$WBF" > "$V/runend.log" 2>&1 || { grep FAIL "$V/runend.log"; echo "epd-runend ($m): FAIL"; false; }
    h=$(GLASSINE_CLAIM_STATE=$m $B/epd-runend-test "$WBF" hash | grep -o 'runend-hash [0-9a-f]*')
    [ -z "$rh" ] && rh=$h
    [ "$h" = "$rh" ] || { echo "epd-runend: the claim states differ ($m: $h, first: $rh)"; false; }
done
echo "epd-runend: $(grep -c '^ok' "$V/runend.log") checks ok; arrays, packed and check states end in identical state ($rh)"
# the DC record's leak (dc_leak) and the idle payback (dc_pay_idle): exact numbers, invisible, the three claim states
c -I.. -o $B/epd-dcleak-test ../epd-engine.c epd-dcleak-test.c -lpthread
for m in arrays packed check; do
    GLASSINE_CLAIM_STATE=$m $B/epd-dcleak-test "$WBF" > "$V/dcleak.log" 2>&1 || { grep FAIL "$V/dcleak.log"; echo "epd-dcleak ($m): FAIL"; false; }
done
echo "epd-dcleak: $(grep -c '^ok' "$V/dcleak.log") checks ok (arrays, packed, check state)"
# the fold (submit): overlapping not started updates collapse into one; drained, the panel = the content plane
c -I.. -o $B/epd-fold-test ../epd-engine.c epd-fold-test.c
for pb in - payback; do
    $B/epd-fold-test "$WBF" $pb > "$V/fold.log" && tail -1 "$V/fold.log" || { grep -v '^ok' "$V/fold.log"; false; }
done
c -I.. -o $B/epd-greystart-test ../epd-engine.c epd-greystart-test.c
GLASSINE_CLAIM_STATE=arrays $B/epd-greystart-test "$WBF"   # (reads the arrays)
# the content plane: an update shows the plane's content at its claim, never older than its submit
c -o $B/epd-content-test ../epd-engine.c epd-content-test.c -lpthread
for st in packed arrays; do
    GLASSINE_CLAIM_STATE=$st $B/epd-content-test "$WBF" > "$V/content.log" && tail -1 "$V/content.log" || { grep FAIL "$V/content.log"; false; }
done
# (the same under ThreadSanitizer with a writer thread tearing the plane during banded claims; skipped without tsan)
if ${CC:-cc} -O1 -g -fsanitize=thread -o $B/epd-content-tsan ../epd-engine.c epd-content-test.c -lpthread 2>/dev/null; then
    for st in packed arrays; do
        GLASSINE_CLAIM_STATE=$st TSAN_OPTIONS="suppressions=$PWD/tsan-suppressions.txt halt_on_error=1" \
            $B/epd-content-tsan "$WBF" 150 tear > "$V/content-tsan.log" 2>&1 && tail -1 "$V/content-tsan.log" || { tail -30 "$V/content-tsan.log"; false; }
    done
else
    echo "epd-content tear: skipped (no -fsanitize=thread)"
fi
c -o $B/epd-stagger-test ../epd-engine.c ../epd-stagger.c epd-stagger-test.c -lpthread
$B/epd-stagger-test "$WBF" > "$V/stagger-cpu.log" && tail -1 "$V/stagger-cpu.log" || { tail -20 "$V/stagger-cpu.log"; false; }
c -o $B/epd-line-test ../epd-engine.c ../epd-stagger.c epd-line-test.c
$B/epd-line-test "$WBF" > "$V/line.log" && tail -1 "$V/line.log" || { tail -20 "$V/line.log"; false; }
LT_KEEP=1 $B/epd-line-test "$WBF" > "$V/line.log" && tail -1 "$V/line.log" || { tail -20 "$V/line.log"; false; }   # (stagger_keep)
# the blind panel test (glassine-epdlab): raw frames == the engine's own frames, the programs (the dc suite's
# included), the plans, judging, and a dry run on the fake DRM device; needs a GC16 with a black stretch (shake)
c -DEPD_HOST -I/usr/include/libdrm -o $B/epdlab-test epdlab-test.c ../epd-engine.c ../epd-drm.c -lm -lpthread
$B/epdlab-test "$V/shake.wbf" > "$V/epdlab.log" 2>&1 && tail -1 "$V/epdlab.log" || { tail -30 "$V/epdlab.log"; false; }
# the opportunistic hammer (hammer_idle): rule off == the frozen frames (hash from the tree before it), rule on == the
# shadow frame plus the model's pulses, the accumulator +-1 on them only, the final levels unchanged (the twin)
c -o $B/epd-hammer-idle-test ../epd-engine.c ../epd-stagger.c epd-hammer-idle-test.c -lpthread
$B/epd-hammer-idle-test > "$V/hammer-idle.log" && tail -5 "$V/hammer-idle.log" || { tail -20 "$V/hammer-idle.log"; false; }
c -o $B/epd-jit-test epd-jit-test.c
$B/epd-jit-test

# the drive loop against epd-drm.c's fake DRM device (-DEPD_HOST)
c -DEPD_HOST -I/usr/include/libdrm -o $B/epd-stream-test ../epd-drm.c ../epd-engine.c epd-stream-test.c -lpthread
$B/epd-stream-test "$WBF" 1 host > "$V/stream.log" 2>&1 && grep "epd-stream host" "$V/stream.log" || { tail -30 "$V/stream.log"; false; }

# the claim pass: banded, packed and in-place forms == the serial pass, bit for bit
# the target phase in one part vs on a pool (lane_par_lines' crossover; a smoke run here, the numbers
# that count come from the device: epd-phase-bench WBF -c 4-7 -n 31)
c -o $B/epd-phase-bench ../epd-engine.c ../epd-stagger.c epd-phase-bench.c -lpthread
$B/epd-phase-bench "$WBF" -n 3 > "$V/phase.log" 2>&1 && grep -E 'crossover|ok$' "$V/phase.log" || { tail -20 "$V/phase.log"; false; }
# the target phase's body against its frozen form (ref/ln-place-ref.c), byte for byte over random maps, parts 1..8, both
# the vector form and the scalar one (-DEPD_LN_SCALAR); the bench's numbers come from the device: epd-place-bench WBF -c 4-7
c -o $B/epd-place-test ../epd-engine.c ../epd-stagger.c ref/ln-place-ref.c epd-place-test.c -lpthread
$B/epd-place-test "$WBF" 8 > "$V/place.log" && tail -1 "$V/place.log" || { tail -20 "$V/place.log"; false; }
c -DEPD_LN_SCALAR -o $B/epd-place-test-scalar ../epd-engine.c ../epd-stagger.c ref/ln-place-ref.c epd-place-test.c -lpthread
$B/epd-place-test-scalar "$WBF" 4 > "$V/place-s.log" && tail -1 "$V/place-s.log" || { tail -20 "$V/place-s.log"; false; }
c -o $B/epd-place-bench ../epd-engine.c ../epd-stagger.c ref/ln-place-ref.c epd-place-bench.c -lpthread
$B/epd-place-bench "$WBF" -n 3 > "$V/place-b.log" 2>&1 && tail -1 "$V/place-b.log" || { tail -20 "$V/place-b.log"; false; }
c -o $B/epd-claim-bench epd-claim-bench.c -lpthread -lm
$B/epd-claim-bench "$WBF" -t 3 -n 300 > "$V/claim.log" 2>&1 && tail -1 "$V/claim.log" || { tail -20 "$V/claim.log"; false; }
KERNEL=packed $B/epd-claim-bench "$WBF" -t 3 -n 300 > "$V/claim-packed.log" 2>&1 && tail -1 "$V/claim-packed.log" || { tail -20 "$V/claim-packed.log"; false; }
PROD=1 GLASSINE_CLAIM_KERNEL=soa $B/epd-claim-bench "$WBF" -t 4 -n 300 > "$V/claim-prod.log" 2>&1 && tail -1 "$V/claim-prod.log" || { tail -20 "$V/claim-prod.log"; false; }
PROD=1 GLASSINE_CLAIM_KERNEL=packed $B/epd-claim-bench "$WBF" -t 4 -n 300 > "$V/claim-prod-packed.log" 2>&1 && tail -1 "$V/claim-prod-packed.log" || { tail -20 "$V/claim-prod-packed.log"; false; }
S8=1 $B/epd-claim-bench "$WBF" -t 3 -n 300 > "$V/claim-s8.log" 2>&1 && tail -1 "$V/claim-s8.log" || { tail -20 "$V/claim-s8.log"; false; }
GLASSINE_CLAIM_SKIP=1 GLASSINE_CLAIM_PREFETCH=1 S8=1 $B/epd-claim-bench "$WBF" -t 3 -n 300 > "$V/claim-s8-skip.log" 2>&1 && tail -1 "$V/claim-s8-skip.log" || { tail -20 "$V/claim-s8-skip.log"; false; }

# the DC payback pass (pay_pass, claim_start) in rows and bands == the one-pixel-at-a-time pass it replaced, in every claim state; and the
# drive thread's cost of starting a full-window run-end cleanup (the bench's numbers: ser = plan + start)
c -o $B/epd-claim-setup-bench epd-claim-setup-bench.c -lpthread -lm
$B/epd-claim-setup-bench "$WBF" -r 3 > "$V/claim-setup.log" 2>&1 && tail -4 "$V/claim-setup.log" || { tail -20 "$V/claim-setup.log"; false; }

# the scheduler: every variant hashes the same as the serial run
c -o $B/epd-sched-bench ../epd-engine.c epd-sched-bench.c -lpthread
sb() { env "$@" HASH=1 $B/epd-sched-bench "$WBF" paced payback - | grep '^hash'; }
# (the serial run on the arrays: the reference the packed state is compared with; packed is the default)
h0=$(sb GLASSINE_CLAIM_STATE=arrays)
h1=$(sb GLASSINE_CLAIM_STATE=arrays GLASSINE_CLAIM_BANDS=4 THREADS=4)
h2=$(GLASSINE_CLAIM_STATE=arrays HASH=1 $B/epd-sched-bench "$WBF" paced payback - --effective 2 | grep '^hash')
h3=$(GLASSINE_CLAIM_STATE=arrays GLASSINE_CLAIM_BANDS=4 THREADS=4 HASH=1 $B/epd-sched-bench "$WBF" paced payback - --effective 2 | grep '^hash')
h4=$(sb GLASSINE_CLAIM_STATE=packed)
h7=$(sb GLASSINE_CLAIM_SKIP=1 GLASSINE_CLAIM_PREFETCH=1 GLASSINE_CLAIM_STATE=packed)
d6=$(GLASSINE_CLAIM_STATE=check HASH=1 $B/epd-sched-bench "$WBF" flood payback mix | grep '^claim_state' | grep -o '[0-9]* differ$')
[ -n "$h0" ] && [ "$h1" = "$h0" ] && [ -n "$h2" ] && [ "$h3" = "$h2" ] && [ "$h4" = "$h0" ] && [ "$h7" = "$h0" ] && [ "$d6" = "0 differ" ] &&
    echo "epd-sched-bench: ok (bands, packed, skip+prefetch == serial; check 0 differ)" ||
    { echo "epd-sched-bench: FAIL ($h0 / $h1 / $h2 / $h3 / $h4 / $h7 / $d6)"; false; }

# ingest, dithering, grey values, brushes, the Wayland frame path
c -fvect-cost-model=cheap -o $B/epd-ingest-bench epd-ingest-bench.c -lpthread -lm
QUICK=1 $B/epd-ingest-bench > "$V/ingest-bench.log" 2>&1 && grep "bytes:" "$V/ingest-bench.log" || { tail -20 "$V/ingest-bench.log"; false; }
c -o $B/epd-dizzy-test epd-dizzy-test.c
$B/epd-dizzy-test - - 3
c -Wno-missing-field-initializers -o $B/epd-dzblock-test epd-dzblock-test.c -lm
$B/epd-dzblock-test
c -o $B/epd-grey-test epd-grey-test.c -lm
$B/epd-grey-test | tail -1
c -fvect-cost-model=cheap -o $B/epd-brush-test ../epd-brush.c epd-brush-test.c -lm
$B/epd-brush-test | tail -1

# the user's default pen ink (glassine-settings > Pen): keys, the brush per kind, strokes in every direction
c -o $B/epd-penstyle-test ../epd-brush.c ../epd-penstyle.c epd-penstyle-test.c -lm
$B/epd-penstyle-test
# the two protocol headers: both include orders compile, the wire is unchanged
c -o $B/proto-headers-test proto-headers-test.c && $B/proto-headers-test
c -DORDER -o $B/proto-headers-test2 proto-headers-test.c && $B/proto-headers-test2
c -o $B/epd-wl-test ../epd-wl.c epd-wl-test.c
$B/epd-wl-test 2>/dev/null

# the desktop daemon's vectorized scan + commit vs the per-pixel reference
sh extract-scan-commit.sh ../glassine-epdd-desktop.c > "$V/scan-commit.inc"
c -I.. -DLIVE='"'"$V/scan-commit.inc"'"' -o $B/scan-commit-test scan-commit-test.c ../epd-policy.c -lm -lpthread
$B/scan-commit-test
c -DEPD_HOST -I.. -I/usr/include/libdrm -DLIVE='"'"$V/scan-commit.inc"'"' -o $B/epd-stream-test-scan ../epd-drm.c ../epd-engine.c ../epd-policy.c epd-stream-test.c -lm -lpthread
GLASSINE_UPD_STEPS=12 $B/epd-stream-test-scan "$WBF" 1 host > "$V/stream-scan.log" 2>&1 && grep "epd-stream host: update: .*: \|epd-stream host: ok" "$V/stream-scan.log" || { tail -30 "$V/stream-scan.log"; false; }

# the device configuration: fixed reference values (ref/unified-ref.txt). Recorded from one commit
# with claim_state=packed, the lanes (now the stagger's only state), stagger_ctl 4, claim_bands 4 on a 4-thread pool,
# the blue noise, pay=panel; later changes that delete code paths these tests compare against
# must still produce the same values. Always on the synthetic waveform (also with WBF=FILE).
# The runs in parallel (deterministic: no timing in them), then compared line by line; the
# ctl 4 lines need the device configuration on a GPU (dma-buf D/T/W, lanes, ctl 4; else skipped, with why). UNIFIED_REF_WRITE=1 run.sh: writes the file.
RW=$B/ref.wbf; ${PYTHON:-python3} gen-test-wbf.py "$RW"
# (recorded with the DC payback off: these frames are the stagger's and the scheduler's; the payback's own are epd-pay-test's)
export GLASSINE_DC_PAY_RUN=0 GLASSINE_DC_PAY_FULL=0
RF=ref/unified-ref.txt; RD=$V/ref; mkdir -p "$RD"; rt0=$(date +%s)
echo "ref wbf/cksum $(cksum < "$RW" | tr ' ' '-')" > "$RD/00-wbf"
CLAIM_HASH=1 S8=1 $B/epd-claim-bench "$RW" -t 3 -n 300 > "$RD/01-claim" 2>&1 &
rp="$!:01-claim"; n=2
for pace in paced flood; do for pb in payback -; do for pg in - mix bw; do
    nm="sched/$pace-$( [ $pb = - ] && echo nopay || echo payback )-$( [ $pg = - ] && echo page || echo $pg )"
    ( GLASSINE_CLAIM_STATE=packed GLASSINE_CLAIM_BANDS=4 THREADS=4 HASH=1 $B/epd-sched-bench "$RW" $pace $pb $pg > "$RD/$(printf %02d $n)-s.log" 2>&1 &&
        sed -n "s|^hash |ref $nm |p" "$RD/$(printf %02d $n)-s.log" ) > "$RD/$(printf %02d $n)-s" &
    rp="$rp $!:$(printf %02d $n)-s"; n=$((n + 1))
done; done; done
( GLASSINE_CLAIM_STATE=packed GLASSINE_CLAIM_BANDS=4 THREADS=4 HASH=1 $B/epd-sched-bench "$RW" paced payback - --effective 2 > "$RD/14-s.log" 2>&1 &&
    sed -n "s|^hash |ref sched/paced-payback-page-effective2 |p" "$RD/14-s.log" ) > "$RD/14-s" &
rp="$rp $!:14-s"
if [ $have_gl = 1 ]; then
    c -DEPD_GPU -I/usr/include/libdrm -o $B/epd-stagger-gpu ../epd-gpu.c ../epd-engine.c ../epd-stagger.c epd-stagger-test.c -lEGL -lpthread
    STAG_HASH=1 STAG_GPU_ONLY=1 STAG_CTL4=1 GLASSINE_CLAIM_STATE=packed \
        $B/epd-stagger-gpu "$RW" 120 > "$RD/15-stag" 2>&1 &
    rp="$rp $!:15-stag"
    # the same with stagger_direct=0: every stagger frame through the emit program (the composed
    # pass, unified step 5) instead of image stores; its values == the direct run's, line for line
    STAG_HASH=1 STAG_GPU_ONLY=1 STAG_CTL4=1 GLASSINE_CLAIM_STATE=packed GLASSINE_STAG_DIRECT=0 \
        $B/epd-stagger-gpu "$RW" 120 > "$V/stag-nd" 2>&1 &
    rp="$rp $!:stag-nd"
fi
rbad=0; rgpu=0; rwhy="no EGL/gbm"
for j in $rp; do
    if wait "${j%%:*}"; then continue; else r=$?; fi
    if [ "${j#*:}" = 15-stag ] && [ $r = 77 ]; then   # (the device configuration not available here: the test says why)
        rwhy=$(sed -n -e 's/^skip: //p' -e 's/^\(no GPU\): part 2 skipped$/\1/p' -e 's/^\(no GLES 3.1\): part 2 skipped$/\1/p' "$RD/15-stag" | head -1)
        rm -f "$RD/15-stag"; continue
    fi
    if [ "${j#*:}" = stag-nd ]; then [ $r = 77 ] && { rm -f "$V/stag-nd"; continue; }
        echo "unified-ref: FAIL: stagger_direct=0 exited $r"; tail -20 "$V/stag-nd"; rbad=1; continue; fi
    echo "unified-ref: FAIL: ${j#*:} exited $r"; tail -20 "$RD/${j#*:}"*; rbad=1
done
[ -f "$RD/15-stag" ] && rgpu=1
[ $rgpu = 1 ] || echo "unified-ref: stag lines skipped (${rwhy:-the test exited 77 without a reason})"
[ $rbad = 0 ] || false
if [ -f "$V/stag-nd" ]; then
    grep '^ref stag/' "$RD/15-stag" | sort > "$V/stag-d.ref"; grep '^ref stag/' "$V/stag-nd" | sort > "$V/stag-nd.ref"
    if [ -s "$V/stag-d.ref" ] && cmp -s "$V/stag-d.ref" "$V/stag-nd.ref"; then
        echo "unified-ref: stagger_direct=0: $(wc -l < "$V/stag-nd.ref") stag values equal to the direct run's"
    else echo "unified-ref: FAIL: stagger_direct=0 differs from the direct run"; diff "$V/stag-d.ref" "$V/stag-nd.ref" | head; false; fi
fi
cat "$RD"/[0-9][0-9]-* | grep '^ref ' > "$V/ref-now"
if [ -n "${UNIFIED_REF_WRITE:-}" ]; then
    [ $rgpu = 1 ] || { echo "unified-ref: FAIL: UNIFIED_REF_WRITE needs a GPU (the ctl 4 lines)"; false; }
    { sed -n '/^#/p' "$RF" 2>/dev/null; cat "$V/ref-now"; } > "$RF.new" && mv "$RF.new" "$RF"
    echo "unified-ref: $(grep -c '^ref ' "$RF") values written to $RF"
fi
# (every recorded line: the same now; lines new now are differences too)
awk -v gpu=$rgpu '
    FNR == NR { if ($1 == "ref") { want[$2] = $3; ord[++nw] = $2 } next }
    $1 == "ref" { got[$2] = $3; if (!($2 in want)) { printf "unified-ref: DIFFERS: %s: not recorded (now %s)\n", $2, $3; bad++ } }
    END {
        for (i = 1; i <= nw; i++) { k = ord[i]
            if (!(k in got)) { if (!gpu && k ~ /^stag\//) { skip++; continue }
                               printf "unified-ref: DIFFERS: %s: recorded %s, not computed\n", k, want[k]; bad++; continue }
            if (got[k] != want[k]) { printf "unified-ref: DIFFERS: %s: recorded %s, now %s\n", k, want[k], got[k]; bad++ } else ok++ }
        printf "unified-ref: %s (%d equal, %d differ%s)\n", bad ? "FAIL" : "ok", ok, bad, skip ? ", " skip " skipped: no device configuration" : ""
        exit bad != 0 }' "$RF" "$V/ref-now"
echo "unified-ref: $(( $(date +%s) - rt0 )) s"
unset GLASSINE_DC_PAY_RUN GLASSINE_DC_PAY_FULL

# on the GPU (77 = no render node: skipped)
if [ $have_gl = 0 ]; then echo "GPU tests: skipped (no EGL/gbm)"; exit 0; fi
c -DEPD_GPU -I/usr/include/libdrm -o $B/epd-pack-test ../epd-gpu.c ../epd-engine.c ../epd-stagger.c epd-pack-test.c -lEGL -lpthread
GLASSINE_CLAIM_STATE=arrays $B/epd-pack-test || [ $? = 77 ]   # (packs from the arrays)
# the GPU drive frames against the CPU engine, word for word (epd-gpu.c needs epd-stagger.c)
c -DEPD_GPU -I/usr/include/libdrm -o $B/epd-gpu-test ../epd-gpu.c ../epd-engine.c ../epd-stagger.c epd-gpu-test.c -lEGL -lpthread
$B/epd-gpu-test "$WBF" > "$V/gpu.log" && tail -1 "$V/gpu.log" || skip77 "$V/gpu.log"
c -DEPD_GPU -I/usr/include/libdrm -o $B/epd-stagger-gpu ../epd-gpu.c ../epd-engine.c ../epd-stagger.c epd-stagger-test.c -lEGL -lpthread
$B/epd-stagger-gpu "$WBF" 120 > "$V/stagger.log" && tail -2 "$V/stagger.log" || skip77 "$V/stagger.log"
# the opportunistic hammer (hammer_idle=8, stagger_ctl 4): the GPU's frames and planes == the twin's, every scenario of the daily layouts
STAG_GPU_ONLY=1 STAG_CTL4=1 STAG_HIDLE=8 STAG_ONLY=daily GLASSINE_CLAIM_STATE=packed $B/epd-stagger-gpu "$WBF" 120 > "$V/stagger-hidle.log" &&
    { echo "hammer_idle=8: the GPU against the twin: $(grep '^GPU vs CPU' "$V/stagger-hidle.log" | tail -1)"; } || skip77 "$V/stagger-hidle.log"
# the payback knobs (dc_wide, dc_pay_rest, dc_pay_sep, hammer_sat), each alone and all together with hammer_idle=8: the GPU's frames and planes
# (the 16-bit record, the owed counter, the pulse count) == the twin's, every scenario of the daily layouts
for kn in "STAG_DCWIDE=1" "STAG_PAYREST=3 STAG_DCWIDE=1 STAG_DCSEED=30" "STAG_PAYSEP=1 STAG_DCSEED=30" "STAG_HSAT=3" "STAG_DCWIDE=1 STAG_PAYREST=2 STAG_PAYSEP=1 STAG_HSAT=2 STAG_DCSEED=30"; do
    env $kn STAG_GPU_ONLY=1 STAG_CTL4=1 STAG_HIDLE=8 STAG_ONLY=daily GLASSINE_CLAIM_STATE=packed $B/epd-stagger-gpu "$WBF" 120 > "$V/stagger-kn.log" &&
        { echo "$kn: the GPU against the twin: $(grep '^GPU vs CPU' "$V/stagger-kn.log" | tail -1); $(grep '^knobs:' "$V/stagger-kn.log" | tail -1)"; } || skip77 "$V/stagger-kn.log"
done
# the knob set changing from one run to the next (each scenario another one: the programs switch, the lanes' state carries over)
STAG_ROTATE=1 STAG_GPU_ONLY=1 STAG_CTL4=1 STAG_HIDLE=8 STAG_DCSEED=30 STAG_ONLY=daily GLASSINE_CLAIM_STATE=packed $B/epd-stagger-gpu "$WBF" 120 > "$V/stagger-rot.log" &&
    { echo "knob sets rotating per run: the GPU against the twin: $(grep '^GPU vs CPU' "$V/stagger-rot.log" | tail -1)"; } || skip77 "$V/stagger-rot.log"
# the ctl 4 programs per knob set (b4_key): every one of the 32 sets builds, and the all-off programs are the text of a build
# without the payback knobs (the preprocessed visit, lane and drive sources, 4 KIDLE / DIRECT forms: frozen hash)
c -DEPD_GPU -I/usr/include/libdrm -o $B/epd-gpu-variants ../epd-engine.c ../epd-stagger.c epd-gpu-variants-test.c -lEGL -lpthread
r=0; GLASSINE_CLAIM_STATE=packed $B/epd-gpu-variants "$WBF" "$V/b4-src.txt" > "$V/variants.log" 2>&1 || r=$?
[ -s "$V/b4-src.txt" ] || { tail -20 "$V/variants.log"; false; }
oh=$(for k in 0 1; do for d in 0 1; do ${PYTHON:-python3} glsl-pp.py "$V/b4-src.txt" $k $d XDCW=0 XPREST=0 XPSEP=0 XHSAT=0 XPW=0 XPX=0; done; done | sha256sum | cut -c1-16)
[ "$oh" = f33145480ce87ec1 ] || { echo "epd-gpu-variants: FAIL: the all-off programs' text changed ($oh, frozen f33145480ce87ec1: the programs of a build without the payback knobs)"; false; }
echo "epd-gpu-variants: the all-off programs are the frozen text ($oh)"
if [ $r = 0 ] || [ $r = 77 ]; then tail -1 "$V/variants.log"; else tail -20 "$V/variants.log"; false; fi
# the stream's stagger in the device configuration (lanes, ctl 4, the blue noise, pay=panel) on the
# fake DRM device: its own checks (check frames 0 bad, lanes armed, no evict waited out); timed, so a
# behaviour check, not a reference value
c -DEPD_HOST -DEPD_GPU -I/usr/include/libdrm -o $B/epd-stream-stagger ../epd-drm.c ../epd-engine.c ../epd-gpu.c ../epd-stagger.c epd-stream-test.c -lEGL -lpthread
r=0; GLASSINE_CLAIM_STATE=packed STAG_CTL4=1 STAG_STRIPE=0 $B/epd-stream-stagger "$WBF" 1 stagger > "$V/stream-stagger.log" 2>&1 || r=$?
sl=$V/stream-stagger.log
if [ $r = 77 ] || grep -q 'stagger: no GPU drive frames (skipped)' "$sl"; then echo "epd-stream stagger: skipped (no GPU drive frames)"
elif ! grep -q 'stagger_ctl 4: bit planes' "$sl" && grep -q -e 'staggered steps not available (no lanes' -e 'no dma-buf for D/T' "$sl"; then
    echo "epd-stream stagger: skipped (no device configuration: $(grep -m1 -e 'staggered steps not available (no lanes' -e 'no dma-buf for D/T' "$sl"))"
elif [ $r = 0 ] && grep -q 'stagger_ctl 4: bit planes' "$sl" && grep -q 'epd-stream host: stagger (lanes): ' "$sl" &&
    grep -q 'epd-stream host: ok' "$sl"; then grep -e 'epd-stream host: stagger (' -e 'epd-stream host: beside' "$sl"
    # the direct path (handoff=lock): the submitter marks WANT, the upload places
    GLASSINE_CLAIM_STATE=packed STAG_CTL4=1 STAG_STRIPE=0 STAG_DIRECT=1 $B/epd-stream-stagger "$WBF" 1 stagger > "$V/stream-stagger-direct.log" 2>&1 &&
        grep -q 'epd-stream host: ok' "$V/stream-stagger-direct.log" && grep -e 'epd-stream host: stagger (lanes' -e 'epd-stream host: beside' "$V/stream-stagger-direct.log" | sed 's/^/direct: /' ||
        { tail -30 "$V/stream-stagger-direct.log"; echo "epd-stream stagger (direct): FAIL"; false; }
    # drive_overlap on: refused while the stagger is on (its claim job would write D/T outside the window)
    GLASSINE_DRIVE_OVERLAP=on GLASSINE_CLAIM_STATE=packed STAG_CTL4=1 STAG_STRIPE=0 $B/epd-stream-stagger "$WBF" 1 stagger > "$V/stream-stagger-ov.log" 2>&1 &&
        grep -q 'epd-stream host: ok' "$V/stream-stagger-ov.log" && grep 'epd-stream host: stagger (lanes' "$V/stream-stagger-ov.log" | sed 's/^/drive_overlap: /' ||
        { tail -30 "$V/stream-stagger-ov.log"; echo "epd-stream stagger (drive_overlap): FAIL"; false; }
else tail -30 "$sl"; echo "epd-stream stagger: FAIL"; false; fi
# the LUT engine beside the lanes (the same device configuration on the fake
# device; mixed frames on the GPU, each compared whole with the CPU reference): a GC16 beside a scroll
# (past its end), a clock tick every 85 frames, a GC16 whose lines arm before its claim, the
# inversion case, no mixed frames, the tick on the CPU reference
c -DEPD_HOST -DEPD_GPU -I/usr/include/libdrm -o $B/epd-coexist-test ../epd-drm.c ../epd-engine.c ../epd-gpu.c ../epd-stagger.c epd-coexist-test.c -lEGL -lpthread
r=0; $B/epd-coexist-test "$WBF" > "$V/coexist.log" 2>&1 || r=$?
if [ $r = 77 ]; then echo "epd-coexist: skipped ($(sed -n 's/^skip: //p' "$V/coexist.log" | head -1))"
elif [ $r = 0 ] && grep -q 'stagger_ctl 4: bit planes' "$V/coexist.log"; then grep '^epd-coexist' "$V/coexist.log"
elif [ $r = 0 ]; then echo "epd-coexist: skipped (no device configuration: stagger_ctl 4 did not run)"
else grep -e '^epd-coexist' -e 'FAIL' "$V/coexist.log" | tail -30; echo "epd-coexist: FAIL"; false; fi
# lines come to rest: on demand under a moving game (a card's GC16 claimed in time, no row work while
# nothing waits), at idle (I7 after random motion), ink, a clock beside a still window, the crude panel
c -DEPD_HOST -DEPD_GPU -I/usr/include/libdrm -o $B/epd-rest-test ../epd-drm.c ../epd-engine.c ../epd-gpu.c ../epd-stagger.c epd-rest-test.c -lEGL -lpthread
r=0; $B/epd-rest-test "$WBF" > "$V/rest.log" 2>&1 || r=$?
if [ $r = 77 ]; then echo "epd-rest: skipped ($(sed -n 's/^skip: //p' "$V/rest.log" | head -1))"
elif [ $r = 0 ]; then grep '^epd-rest' "$V/rest.log"
else grep '^epd-rest' "$V/rest.log" | tail -30; echo "epd-rest: FAIL"; false; fi
# a GPU reset that drops one of our jobs (the fault count rose: gpu_reset, "a full flash follows"): in motion, quiet, behind a
# running GC16, twice, with a clock ticking: one full flash each, the panel the plane's after it, every line parked, a normal update lands
c -DEPD_HOST -DEPD_GPU -I/usr/include/libdrm -o $B/epd-gpureset-test ../epd-drm.c ../epd-engine.c ../epd-gpu.c ../epd-stagger.c epd-gpureset-test.c -lEGL -lpthread
r=0; $B/epd-gpureset-test "$WBF" > "$V/gpureset.log" 2>&1 || r=$?
if [ $r = 77 ]; then echo "epd-gpureset: skipped ($(sed -n 's/^skip: //p' "$V/gpureset.log" | head -1))"
elif [ $r = 0 ]; then grep '^epd-gpureset' "$V/gpureset.log" | cut -c1-150
else grep -e '^epd-gpureset' -e 'FAIL' "$V/gpureset.log" | tail -30; echo "epd-gpureset: FAIL"; false; fi
# after motion every stale pixel gets an exact refresh (the policy driving the stream, per pattern, 5 s idle):
# residue = a pixel no GC16 reached since a partial moved it (the lanes drive 16 px past a box)
c -DEPD_HOST -DEPD_GPU -I/usr/include/libdrm -o $B/epd-resid-test ../epd-drm.c ../epd-engine.c ../epd-gpu.c ../epd-stagger.c ../epd-policy.c epd-resid-test.c -lEGL -lpthread -lm
r=0; RESID_STRICT=1 $B/epd-resid-test "$WBF" > "$V/resid.log" 2>&1 || r=$?
if [ $r = 77 ]; then echo "epd-resid: skipped ($(sed -n 's/^skip: //p' "$V/resid.log" | head -1))"
elif [ $r = 0 ]; then grep '^epd-resid' "$V/resid.log" | cut -c1-110
else grep '^epd-resid' "$V/resid.log" | tail -30; echo "epd-resid: FAIL"; false; fi
# the same on the plain CPU engine (no lanes; needs no GPU): the policy's cleanup flash over windows
# whose last steps still drive must not leave their pixels stale (the flash's leftovers stay owed)
RESID_NOGPU=1 RESID_FORCE=1 RESID_STRICT=1 $B/epd-resid-test "$WBF" > "$V/resid-cpu.log" 2>&1 ||
    { grep '^epd-resid' "$V/resid-cpu.log" | tail -30; echo "epd-resid (CPU engine): FAIL"; false; }
grep '^epd-resid' "$V/resid-cpu.log" | tail -1 | cut -c1-110
c -o $B/epd-ingest-test ../epd-ingest.c epd-ingest-test.c -lEGL -lgbm -lm
$B/epd-ingest-test || [ $? = 77 ]
