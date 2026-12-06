#!/usr/bin/env python3
"""glassine-epdlab-photo — measure an glassine-epdlab run from a phone photo (host side).

    glassine-epdlab-photo.py PLAN PHOTO [PHOTO2]      per condition: the cells' grey as a GC16 level
    glassine-epdlab-photo.py --synth OUT.png PLAN     a synthetic photo of PLAN (the self-test)
    glassine-epdlab-photo.py --selftest PLAN          synth + measure + check (within 1 level)

PLAN is the run's /run/glassine-epdlab.plan (copied off the device). The photo:
the whole screen in it, roughly upright (portrait, the grid's labels A1 at the
top left), no glare on the cells, the four black corner squares visible.
Every cell is measured against the white right around it (lighting
gradients cancel) and mapped onto the GC16 strip below the grid (16
calibrated levels, 30 = white at its left .. 0 = black at its right), so
"B3 = level 22" means: three black frames from white look like GC16 level 22.
A second photo (later) gives the drift per condition.

The melt and melthist suites' plan also lists the cells' four horizontal bands ("bands" and
"bandpx" lines): each band is then measured on its own (its mean grey, so a
dithered band reads as the grey it averages to) and compared with its target level,
with its texture (the spread of the band's pixels in the photo, relative to its
mean: the dither's residue shows as a larger number than a smooth GC16 band's).

Needs numpy + Pillow. The geometry is glassine-epdlab.c's (view = portrait)."""
import sys
import numpy as np
from PIL import Image, ImageFilter

VW, VH = 1404, 1872
NCOL, NROW, CELL, COL0, COLP, ROW0, ROWP = 5, 7, 160, 60, 280, 16, 264
FID = 32
FIDS = [(4, 4), (VW - 4 - FID, 4), (4, 1780), (VW - 4 - FID, 1780)]   # TL TR BL BR
STRIP_X, STRIP_Y, STRIP_W, STRIP_H = 120, 1824, 72, 40


def label(i):
    return chr(ord('A') + i // NROW) + chr(ord('1') + i % NROW)


def cell_xy(i):
    return COL0 + i // NROW * COLP, ROW0 + i % NROW * ROWP


def read_bands(path):
    """the melt suite's band levels (top of the view first) and their height in px, or (None, 0)"""
    bands, px = None, 0
    for line in open(path):
        w = line.split()
        if w and w[0] == 'bands':
            bands = [int(v) for v in w[1:]]
        if len(w) == 2 and w[0] == 'bandpx':
            px = int(w[1])
    return (bands, px) if bands and px else (None, 0)


def read_plan(path):
    cond, suite = {}, '?'
    for line in open(path):
        w = line.split()
        if len(w) == 2 and w[0] == 'suite':
            suite = w[1]
        if len(w) == 3 and w[0] == 'cell':
            cond[w[1]] = w[2]
    if len(cond) != NCOL * NROW:
        sys.exit('plan: %d cells, want %d' % (len(cond), NCOL * NROW))
    return suite, cond


# ---- the homography (view -> photo) ----

def homography(src, dst):
    a = []
    for (x, y), (u, v) in zip(src, dst):
        a.append([x, y, 1, 0, 0, 0, -u * x, -u * y, -u])
        a.append([0, 0, 0, x, y, 1, -v * x, -v * y, -v])
    _, _, vt = np.linalg.svd(np.array(a, float))
    h = vt[-1].reshape(3, 3)
    return h / h[2, 2]


def apply(h, x, y):
    w = h[2, 0] * x + h[2, 1] * y + h[2, 2]
    return (h[0, 0] * x + h[0, 1] * y + h[0, 2]) / w, (h[1, 0] * x + h[1, 1] * y + h[1, 2]) / w


# ---- finding the corner squares ----

def erode(m, r):
    """binary erosion with a (2r+1) square (separable box count)"""
    for ax in (0, 1):
        c = np.cumsum(np.pad(m.astype(np.int32), [(r + 1, r) if a == ax else (0, 0) for a in (0, 1)]), axis=ax)
        n = (np.take(c, range(2 * r + 1, c.shape[ax]), axis=ax) - np.take(c, range(0, c.shape[ax] - 2 * r - 1), axis=ax))
        m = n == 2 * r + 1
    return m


def blobs(m):
    """connected components (4-neighbour) of a small boolean mask: [(ys, xs)]"""
    seen = np.zeros_like(m)
    out = []
    ys, xs = np.nonzero(m)
    for y0, x0 in zip(ys, xs):
        if seen[y0, x0]:
            continue
        st, py, px = [(y0, x0)], [], []
        seen[y0, x0] = True
        while st:
            y, x = st.pop()
            py.append(y); px.append(x)
            for yy, xx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if 0 <= yy < m.shape[0] and 0 <= xx < m.shape[1] and m[yy, xx] and not seen[yy, xx]:
                    seen[yy, xx] = True
                    st.append((yy, xx))
        out.append((np.array(py), np.array(px)))
    return out


def find_fids(g):
    """the 4 corner squares' centres in photo coords (TL TR BL BR), or exit"""
    s = 1000.0 / max(g.shape)
    small = np.asarray(Image.fromarray((g * 255).astype(np.uint8)).resize(
        (max(1, int(g.shape[1] * s)), max(1, int(g.shape[0] * s))), Image.BILINEAR), float) / 255
    # the local white: a block maximum, smoothed
    b = 24
    hh, ww = small.shape[0] // b + 1, small.shape[1] // b + 1
    pad = np.pad(small, ((0, hh * b - small.shape[0]), (0, ww * b - small.shape[1])), mode='edge')
    bm = pad.reshape(hh, b, ww, b).max(axis=(1, 3))
    bg = np.asarray(Image.fromarray((bm * 255).astype(np.uint8)).resize((ww * b, hh * b), Image.BILINEAR), float)[:small.shape[0], :small.shape[1]] / 255
    dark = small < 0.45 * np.maximum(bg, 1e-3)
    # the screen spans most of the photo: a square is ~32 / 1404 of its width
    est = FID / VW * small.shape[1] * 0.75
    r = max(1, int(est * 0.25))
    core = erode(dark, r)
    cands = []
    for ys, xs in blobs(core):
        h_, w_ = ys.max() - ys.min() + 1, xs.max() - xs.min() + 1
        if ys.min() == 0 or xs.min() == 0 or ys.max() == core.shape[0] - 1 or xs.max() == core.shape[1] - 1:
            continue                                    # (the bezel, the table)
        if not 0.6 < h_ / w_ < 1.6 or len(ys) < 0.6 * h_ * w_:
            continue                                    # (not a filled square)
        cands.append((xs.mean() / s, ys.mean() / s, (h_ + w_) / 2 / s))
    if len(cands) < 4:
        sys.exit('photo: found %d square marks, need the 4 corner squares (use --corners)' % len(cands))
    H, W = g.shape
    corners = [(0, 0), (W, 0), (0, H), (W, H)]
    pick = []
    for cx, cy in corners:
        pick.append(min(cands, key=lambda c: (c[0] - cx) ** 2 + (c[1] - cy) ** 2))
    sizes = [p[2] for p in pick]
    if max(sizes) > 1.6 * min(sizes) or len(set(pick)) < 4:
        sys.exit('photo: the corner marks found do not match (sizes %s); use --corners' % ['%.0f' % z for z in sizes])
    return [(p[0], p[1]) for p in pick]


# ---- measuring ----

def sample(g, h, x0, y0, w, hgt, step=4):
    xs, ys = np.meshgrid(np.arange(x0, x0 + w, step) + step / 2, np.arange(y0, y0 + hgt, step) + step / 2)
    u, v = apply(h, xs.ravel(), ys.ravel())
    u = np.clip(np.round(u).astype(int), 0, g.shape[1] - 1)
    v = np.clip(np.round(v).astype(int), 0, g.shape[0] - 1)
    return g[v, u]


def ring(g, h, x, y, w, hgt, a, b):
    """the white band a..b px around a rect (view coords)"""
    parts = [sample(g, h, x - b, y - b, w + 2 * b, b - a), sample(g, h, x - b, y + hgt + a, w + 2 * b, b - a),
             sample(g, h, x - b, y - a, b - a, hgt + 2 * a), sample(g, h, x + w + a, y - a, b - a, hgt + 2 * a)]
    return np.median(np.concatenate(parts))


def measure(path, plan_cond, corners=None, bands=None):
    g = np.asarray(Image.open(path).convert('L'), float) / 255
    fc = corners or find_fids(g)
    h = homography([(x + FID / 2, y + FID / 2) for x, y in FIDS], fc)
    # the strip: relative reflectance per level
    lv, rel = [], []
    for k in range(16):
        x = STRIP_X + k * STRIP_W
        v = np.median(sample(g, h, x + 12, STRIP_Y + 8, STRIP_W - 24, STRIP_H - 16))
        wt = np.median(sample(g, h, x, STRIP_Y - 12, STRIP_W, 8))
        lv.append(30 - 2 * k); rel.append(v / max(wt, 1e-3))
    lv, rel = np.array(lv, float), np.array(rel)
    order = np.argsort(rel)
    def level_of(r):
        return float(np.interp(r, rel[order], lv[order]))
    cells, bandv = {}, {}
    for i in range(NCOL * NROW):
        x, y = cell_xy(i)
        v = np.median(sample(g, h, x + 24, y + 24, CELL - 48, CELL - 48))
        wt = ring(g, h, x, y, CELL, CELL, 6, 18)
        r = v / max(wt, 1e-3)
        cells[label(i)] = (r, level_of(r))
        if bands:
            bl = []
            for b in range(len(bands[0])):
                s = sample(g, h, x + 24, y + b * bands[1] + 8, CELL - 48, bands[1] - 16, step=1)
                bl.append((level_of(float(np.mean(s)) / max(wt, 1e-3)), float(np.std(s)) / max(float(np.mean(s)), 1e-3)))
            bandv[label(i)] = bl
    mono = np.all(np.diff(rel) <= 0.02)
    cells['bands'] = bandv
    return cells, (lv, rel, mono)


def report_bands(plan_cond, cells, bands, cells2=None):
    """per condition: each band's mean level (cells' mean), the error to its target, the texture"""
    bv, bv2 = cells['bands'], (cells2 or {}).get('bands')
    by = {}
    for l, c in plan_cond.items():
        if c != '-':
            by.setdefault(c, []).append(l)
    tg = bands[0]
    print()
    print('bands (GC16 levels 0..30, top of the view first); targets: ' + ' '.join(str(t) for t in tg))
    print('%-5s %-5s %-34s %-22s %-18s %s' % ('cond', 'cells', 'level per band', 'error to target', 'texture (spread)', 'drift to photo 2' if bv2 else ''))
    for c in sorted(by):
        ls = by[c]
        lev = [np.mean([bv[l][b][0] for l in ls]) for b in range(len(tg))]
        err = [lev[b] - tg[b] for b in range(len(tg))]
        tex = [np.mean([bv[l][b][1] for l in ls]) for b in range(len(tg))]
        line = '%-5s %-5d %-34s %-22s %-18s' % (c, len(ls), ' '.join('%5.1f' % v for v in lev), ' '.join('%+5.1f' % v for v in err),
                                                ' '.join('%.3f' % v for v in tex))
        if bv2:
            line += ' ' + ' '.join('%+5.1f' % np.mean([bv2[l][b][0] - bv[l][b][0] for l in ls]) for b in range(len(tg)))
        print(line)
        print('      mean abs error %.2f levels; worst cell band error %.1f' %
              (np.mean(np.abs(err)), max(abs(bv[l][b][0] - tg[b]) for l in ls for b in range(len(tg)))))


def report(plan_cond, cells, strip, cells2=None):
    lv, rel, mono = strip
    print('GC16 strip (relative to its white): ' + ' '.join('%d:%.2f' % (l, r) for l, r in zip(lv, rel)) +
          ('' if mono else '   ! not monotone: glare or a bad photo'))
    by = {}
    for l, c in plan_cond.items():
        by.setdefault(c, []).append(l)
    print('%-5s %-18s %-22s %s' % ('cond', 'level (GC16 0..30)', 'cells', 'drift to photo 2' if cells2 else ''))
    for c in sorted(by, key=lambda c: -np.mean([cells[l][1] for l in by[c]])):
        ls = by[c]
        v = [cells[l][1] for l in ls]
        line = '%-5s %5.1f  (%4.1f..%4.1f)  %-22s' % (c, np.mean(v), min(v), max(v), ' '.join('%s=%.1f' % (l, cells[l][1]) for l in ls))
        if cells2:
            d = [cells2[l][1] - cells[l][1] for l in ls]
            line += ' %+5.1f' % np.mean(d)
        print(line)


# ---- the synthetic photo (self-test) ----

TRUE = {'C': 30, 'BL': 0, 'B1': 27, 'B2': 24, 'B3': 21, 'B4': 18, 'B6': 12, 'B8': 6, 'K1': 3, 'K2': 6, 'K4': 12,
        'K6': 18, 'H2': 24, 'H4': 18}


def refl(level):
    return 0.08 + (0.82 - 0.08) * (level / 30.0) ** 1.4      # (a made-up panel curve)


def synth(plan_cond, out, bands=None):
    view = np.full((VH, VW), refl(30))
    for x, y in FIDS:
        view[y:y + FID, x:x + FID] = refl(0)
    for k in range(16):
        view[STRIP_Y:STRIP_Y + STRIP_H, STRIP_X + k * STRIP_W:STRIP_X + (k + 1) * STRIP_W] = refl(30 - 2 * k)
    for i in range(NCOL * NROW):
        x, y = cell_xy(i)
        view[y:y + CELL, x:x + CELL] = refl(TRUE.get(plan_cond[label(i)], 30))
        if bands and plan_cond[label(i)] != '-':
            for b, lvl in enumerate(bands[0]):                              # (the melt suite: a smooth band per target level)
                view[y + b * bands[1]:y + (b + 1) * bands[1], x:x + CELL] = refl(lvl)
        view[y + CELL + 24:y + CELL + 45, x + 62:x + 98:3] = refl(0)        # (a label's strokes)
    W, H = 1500, 2000
    dst = [(170, 140), (1370, 190), (120, 1830), (1390, 1790)]            # perspective + a tilt
    src = [(0, 0), (VW, 0), (0, VH), (VW, VH)]
    hinv = homography(dst, src)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    x, y = apply(hinv, u.ravel().astype(float), v.ravel().astype(float))
    inside = (x >= 0) & (x < VW) & (y >= 0) & (y < VH)
    img = np.full(W * H, 0.18)                                            # (a dark bezel / table)
    xi, yi = np.clip(x.astype(int), 0, VW - 1), np.clip(y.astype(int), 0, VH - 1)
    img[inside] = view[yi[inside], xi[inside]]
    img = img.reshape(H, W)
    img *= 0.75 + 0.35 * (u / W) * (1 - 0.3 * v / H)                      # lighting gradient
    img += np.random.default_rng(1).normal(0, 0.015, img.shape)
    im = Image.fromarray(np.clip(img * 255, 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(1.2))
    im.save(out)


def main(a):
    def opt_corners(name):
        if name not in a:
            return None
        k = a.index(name)
        v = [float(t) for t in a[k + 1].split(',')]
        del a[k:k + 2]
        return [(v[0], v[1]), (v[2], v[3]), (v[4], v[5]), (v[6], v[7])]
    # the corner squares' centres (photo px, TL TR BL BR) when the search fails;
    # --corners2 for the second photo (a second shot is never taken from the same spot)
    corners2 = opt_corners('--corners2')
    corners = opt_corners('--corners')
    if len(a) == 3 and a[0] == '--synth':
        _, cond = read_plan(a[2])
        bands = read_bands(a[2])
        synth(cond, a[1], bands if bands[0] else None)
        return 0
    if len(a) == 2 and a[0] == '--selftest':
        _, cond = read_plan(a[1])
        bands = read_bands(a[1])
        bands = bands if bands[0] else None
        out = 'epdlab-synth.png'
        synth(cond, out, bands)
        cells, strip = measure(out, cond, None, bands)
        report(cond, cells, strip)
        if bands:
            report_bands(cond, cells, bands)
            bad = [(l, b, v[0]) for l, c in cond.items() if c != '-' for b, v in enumerate(cells['bands'][l])
                   if abs(v[0] - bands[0][b]) > 1.0]
        else:
            bad = [(l, c, cells[l][1]) for l, c in cond.items() if abs(cells[l][1] - TRUE.get(c, 30)) > 1.0]
        print('selftest: %s' % ('ok' if not bad else 'FAILED %s' % bad))
        return 1 if bad else 0
    if len(a) not in (2, 3):
        print(__doc__)
        return 2
    suite, cond = read_plan(a[0])
    bands = read_bands(a[0])
    bands = bands if bands[0] else None
    cells, strip = measure(a[1], cond, corners, bands)
    cells2 = measure(a[2], cond, corners2, bands)[0] if len(a) == 3 else None
    print('suite %s, %s%s' % (suite, a[1], ' -> ' + a[2] if cells2 else ''))
    report(cond, cells, strip, cells2)
    if bands:
        report_bands(cond, cells, bands, cells2)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
