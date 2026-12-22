"""Derived data from the downloaded scans: leaf outlines (so that leaves are cut meshes, no transparency), relief of the setts.

    python3 prep.py             -> everything below
    python3 prep.py setts ...   -> only these:
      leaves   assets/derived/leaves.json, outlines of leaves
      setts    setts.npz (relief and stones of the setts, for picture and physics)
      street   street.png, paint, sealed cracks and stains of the carriageway
      far      far_*.png, photographed trees and houses behind the last modelled row
      marks    marks_pave.png, marks_square.png: dirt, damp, trodden lanes and sand where wind and water leave them
      books    books.png, spines with invented titles
"""
import json
import os
import sys

import numpy as np
from matplotlib import contour as _c  # noqa: F401
from matplotlib.figure import Figure
from PIL import Image
from scipy import ndimage as nd
from shapely.geometry import Polygon

A = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
OUT = os.path.join(A, "derived")


def leaves(name, tol=0.008, thr=0.5):
    im = Image.open(f"{A}/acg/{name}_2K/{name}_2K-JPG_Opacity.jpg").convert("L")
    w, h = im.size
    a = np.asarray(im.resize((512, int(512 * h / w)))).astype(float) / 255
    H, W = a.shape
    a[[0, -1]] = 0
    a[:, [0, -1]] = 0
    lab, n = nd.label(a > thr)
    size = nd.sum(a > thr, lab, range(1, n + 1))
    out = []
    for i in np.flatnonzero(size > 0.25 * size.max()) + 1:
        b = np.where(lab == i, a, 0)
        cs = Figure().subplots().contour(b, levels=[thr])
        p = max((s for s in cs.allsegs[0]), key=len)
        g = Polygon(p).buffer(0)
        g = g if g.geom_type == "Polygon" else max(g.geoms, key=lambda q: q.area)
        L = max(g.bounds[2] - g.bounds[0], g.bounds[3] - g.bounds[1])
        q = np.array(g.simplify(tol * L).exterior.coords)[:-1]
        out.append([[round(float(x) / W, 5), round(1 - float(y) / H, 5)] for x, y in q])
    print(name, "leaves", len(out), "corners", [len(q) for q in out][:9])
    return dict(aspect=H / W, polys=out)


def setts():
    d = np.asarray(Image.open(f"{A}/acg/PavingStones070_2K/PavingStones070_2K-JPG_Displacement.jpg").convert("F"))
    lo, hi = np.percentile(d, [4, 97])
    z = np.clip((d - hi) / (hi - lo), -1.2, 0.0)
    z = nd.uniform_filter(z, 8, mode="wrap")[4::8, 4::8]            # 256 x 256 over 1.15 m = 4.5 mm
    # row borders: the darkest line near every twelfth of the height
    row = nd.gaussian_filter1d(d.mean(1), 6, mode="wrap")
    e = []
    for k in range(12):
        c = int((k + 0.02) * 2048 / 12)
        idx = np.arange(c - 45, c + 45) % 2048
        e.append(int(idx[np.argmin(row[idx])]))
    print("sett rows", [round(x / 2048, 3) for x in e])
    e = [x / 2048 for x in e]                                       # layout.py (picture and physics) reads this file; it is kept in the repository
    np.savez_compressed(os.path.join(os.path.dirname(os.path.abspath(__file__)), "setts.npz"), relief=np.round(z / -1.2 * 255).astype(np.uint8), rows=np.array(e), stones=stones(z, e))
    return e


def stones(S, rows, tile=1.15, depth=7.5):
    """Every stone of the scan as a flat top for the physics: row, left, right, top, bottom (shares of the picture), height at its middle
    (mm, 0 = highest crowns), slopes along u and v. Cuts between the stones of a row: cheapest path through the joints."""
    n, out, res = len(S), [], []
    mm = tile * 1e3 / n
    for row in range(12):
        a, b = rows[row] * n, (rows[(row + 1) % 12] + (row == 11)) * n
        c = np.percentile(S[np.arange(int(np.ceil(a - .5)) + 3, int(b - .5) - 2) % n], 60, axis=0)                # low over most of the depth: a joint
        c = np.minimum(c, nd.uniform_filter1d(c, 3, mode="wrap"))
        c = c - nd.percentile_filter(c, 70, size=21, mode="wrap")
        best = (1e9, None)
        for s0 in np.argsort(c)[:4]:
            q, F, P = np.roll(c, -s0), np.full(n + 1, 1e9), np.zeros(n + 1, int)
            F[0] = 0
            for e in range(1, n + 1):
                for w in range(13, min(35, e + 1)):
                    v = F[e - w] + q[e % n] + 0.30 + 0.0006 * (w - 21.5) ** 2
                    if v < F[e]:
                        F[e], P[e] = v, e - w
            if F[n] < best[0]:
                cut, e = [], n
                while e > 0:
                    cut.append(int(e + s0) % n)
                    e = P[e]
                best = (F[n], sorted(cut))
        cut = best[1]
        for x0, x1 in zip(cut, cut[1:] + [cut[0] + n]):
            yy, xx = np.arange(int(np.ceil(a - .5)), int(b - .5) + 1), np.arange(x0, x1 + 1)
            Z = S[np.ix_(yy % n, xx % n)] * depth
            X, Y = np.meshgrid(xx + 0.5, yy + 0.5)
            top = Z > np.percentile(Z, 75) - 2.6
            ix, iy = np.flatnonzero(top.mean(0) > 0.5), np.flatnonzero(top.mean(1) > 0.5)                          # extent of the top
            u0, u1, v0, v1 = xx[ix[0]], xx[ix[-1]] + 1, yy[iy[0]], yy[iy[-1]] + 1
            k = top & (X > u0) & (X < u1) & (Y > v0) & (Y < v1)
            uc, vc = (u0 + u1) / 2, (v0 + v1) / 2
            A, w = np.stack([X - uc, Y - vc, np.ones_like(X)], -1), k
            for _ in range(4):
                p = np.linalg.lstsq(A[w], Z[w], rcond=None)[0]
                w = k & (np.abs(Z - A @ p) < 1.8)
            res.append((Z - A @ p)[k])
            out.append((row, u0 / n, u1 / n, v0 / n, v1 / n, p[2], p[0] / mm, p[1] / mm))
    res = np.concatenate(res)
    print("setts:", len(out), "stones, scan against flat tops, mm: 1 / 50 / 99 %", np.percentile(res, [1, 50, 99]).round(2), "widths", np.percentile([(q[2] - q[1]) * tile for q in out], [0, 50, 100]).round(3))
    return np.array(out)



# ------------------------------------------------------------------ street: paint, sealed cracks, stains (mirrored beyond +-16 m)
def street(d=0.008, seed=7):
    import layout as T
    x0, x1, y0, y1 = T.X_OPP, T.GUT_X, -16.0, 16.0
    W, H = int(round((x1 - x0) / d)), int(round((y1 - y0) / d))
    X = x0 + (np.arange(W) + 0.5) * d
    Y = y0 + (np.arange(H) + 0.5) * d
    r = np.random.default_rng(seed)
    paint = np.zeros((H, W), np.float32)

    def rect(xa, xb, ya, yb):
        s = 0.012                                           # soft border; the shader cuts it with fine noise
        a = np.clip((np.minimum(X - xa, xb - X)) / s + 0.5, 0, 1)
        b = np.clip((np.minimum(Y - ya, yb - Y)) / s + 0.5, 0, 1)
        paint[:] = np.maximum(paint, b[:, None] * a[None])
    for k in range(-3, 4):                                   # centre line, 3 m dashes
        rect(-0.81, -0.69, 6.0 * k - 0.9, 6.0 * k + 2.1)
    for y in np.arange(-15.0, 16, 5.7):                      # parking bays on the far side
        if y > 4.0:
            rect(-4.2, -2.05, y - 0.05, y + 0.05)
    rect(-2.10, -2.00, 5.10 - 0.05, 16.1)
    seal, crack = np.zeros((H, W), np.float32), np.zeros((H, W), np.float32)

    def walk(p, a, n, w, tgt, kink=0.35, step=0.02):
        p = np.array(p, float)
        b = a
        for i in range(n):
            b += r.normal(0, kink * 0.35) - 0.10 * (b - a)
            p = p + step * np.array([np.cos(b), np.sin(b)])
            i0, j0 = int((p[1] - y0) / d), int((p[0] - x0) / d)
            q = w * (0.7 + 0.6 * abs(np.sin(i * 0.11 + p[0] * 9))) / d
            m = int(q) + 2
            if m < i0 < H - m and m < j0 < W - m:
                yy, xx = np.mgrid[-m:m + 1, -m:m + 1]
                k = np.clip(q - np.hypot(yy, xx) + 0.5, 0, 1)
                s = tgt[i0 - m:i0 + m + 1, j0 - m:j0 + m + 1]
                np.maximum(s, k, out=s)
            if tgt is crack and r.random() < 0.006 and n > 60:
                walk(p, b + r.choice([-1, 1]) * r.uniform(0.5, 1.1), n // 3, w * 0.7, tgt, kink, step)
    for x in (0.98, -2.35):                                  # the seam between the paving lanes, sealed with bitumen
        walk((x, y0), np.pi / 2, int(32 / 0.02), 0.022, seal, 0.10)
    for y in (-9.3, -3.1, 5.6, 12.4):
        walk((x0, y), 0.0 + r.normal(0, 0.1), int(6.9 / 0.02), 0.018, seal, 0.22)
    for i in range(13):
        walk((r.uniform(x0, x1), r.uniform(y0, y1)), r.uniform(0, 6.3), int(r.uniform(40, 170)), 0.0026, crack, 0.55, 0.012)
    walk((0.55, -1.9), 1.2, 210, 0.003, crack, 0.6, 0.012)
    walk((2.05, 0.3), 1.9, 150, 0.003, crack, 0.6, 0.012)
    stain = np.zeros((H, W), np.float32)
    for i in range(150):                                     # drips of oil, chewing gum
        c = (r.uniform(x0, x1), r.uniform(y0, y1))
        R = r.choice([0.02, 0.03, 0.05, 0.16, 0.3], p=[.34, .28, .2, .12, .06])
        g = np.exp(-(((X[None] - c[0]) ** 2 + (Y[:, None] - c[1]) ** 2) / R ** 2) ** (1.0 if R > 0.1 else 3.0))
        stain = np.maximum(stain, g * r.uniform(0.25, 0.7))
    for x in (-3.0, -1.55, 0.05, 1.75):                        # polished wheel tracks are lighter, the middle of the lane collects oil
        stain -= 0.20 * np.exp(-((X[None] - x) / 0.24) ** 2)
    stain += 0.16 * np.exp(-((X[None] - 0.9) / 0.22) ** 2)
    g = np.clip(0.9 * seal, 0, 1)
    im = np.stack([paint, np.where(crack > 0.05, 0.5 + 0.5 * crack, 0.45 * g), np.clip(0.4 + 0.6 * stain, 0, 1)], 2)
    Image.fromarray((im[::-1] * 255).astype(np.uint8)).save(f"{OUT}/street.png")
    print("street mask", im.shape)


# ------------------------------------------------------------------ distance: photographs behind the last modelled row
def hdr(name):
    """Radiance picture (h, w, 3), float32."""
    b = open(os.path.join(A, "hdri", name + ".hdr"), "rb").read()
    i = b.index(b"\n\n") + 2
    j = b.index(b"\n", i)
    q = b[i:j].split()
    h, w = int(q[1]), int(q[3])
    d, p, out = np.frombuffer(b, np.uint8, offset=j + 1), 0, np.empty((h, w, 4), np.uint8)
    for y in range(h):
        p += 4
        for c in range(4):
            x, row = 0, out[y, :, c]
            while x < w:
                n = int(d[p])
                p += 1
                if n > 128:
                    row[x:x + n - 128] = d[p]
                    p, x = p + 1, x + n - 128
                else:
                    row[x:x + n] = d[p:p + n]
                    p, x = p + n, x + n
    e = out[..., 3].astype(np.int32)
    return out[..., :3] * np.where(e > 0, np.ldexp(1.0, e - 136), 0).astype(np.float32)[..., None]


LUM = np.array([0.2126, 0.7152, 0.0722], np.float32)
FAR = dict(ulm=("ulmer_muenster_8k", 0.662, 0.895, 21.0), trees_a=("rotes_rathaus_8k", 0.995, 1.195, 21.0), trees_b=("rotes_rathaus_8k", 0.375, 0.628, 21.0))       # scan, columns, top (degrees)


def far():
    """Strips of the scans from 1 deg below the horizon up; the sky (everything smooth and bright that hangs together with the upper
    edge) becomes transparent. Stored as the square root of brightness, 1.0 = the sky just above the roofs."""
    for n, (key, u0, u1, top) in FAR.items():
        p = hdr(key)
        h, w = p.shape[:2]
        r0, r1 = int((0.5 - top / 180) * h), int((0.5 + 1.0 / 180) * h)
        q = p[r0:r1][:, np.arange(int(u0 * w), int(u1 * w)) % w]
        lum = q @ LUM
        smooth = nd.gaussian_gradient_magnitude(np.log(lum + 1e-3), 1.2)
        blue = q[..., 2] / (q[..., 0] + 1e-4)
        ref = np.median(lum[:40], 0)
        ref = nd.gaussian_filter1d(ref, 60)
        cand = (lum > 0.42 * ref[None]) & (blue > 0.86) & ((smooth < 0.16) | (lum > 0.75 * ref[None]))
        lab, _ = nd.label(cand)
        ids = np.unique(lab[0])
        sky = np.isin(lab, ids[ids > 0])
        size = nd.sum(cand, lab, np.arange(lab.max() + 1))
        sky |= cand & (size[lab] < 4000) & (size[lab] > 6) & (lum > 0.6 * ref[None]) & (np.arange(len(lum))[:, None] < 0.80 * len(lum))     # holes between leaves
        a = nd.gaussian_filter((~sky).astype(np.float32), 0.8)
        s = float(np.median(lum[sky]))
        c = np.sqrt(np.clip(q / s / 1.6, 0, 1))
        solid = nd.minimum_filter(a, 3)[..., None] > 0.98         # colour of the edge pixels comes from inside
        k = nd.gaussian_filter(solid.astype(np.float32), (2, 2, 0)) + 1e-4
        c = np.where(solid, c, nd.gaussian_filter(c * solid, (2, 2, 0)) / k)
        im = Image.fromarray((np.concatenate([np.clip(c, 0, 1), a[..., None]], 2) * 255 + 0.5).astype(np.uint8), "RGBA")
        im = im.resize((im.size[0] // 2, im.size[1] // 2), Image.LANCZOS)
        im.save(f"{OUT}/far_{n}.png")
        print("far", n, im.size, "sky %.2f" % s)


# ------------------------------------------------------------------ main
def leafset():
    L = {n: leaves(n) for n in ("LeafSet027", "LeafSet028", "LeafSet030", "LeafSet024", "LeafSet014")}
    json.dump(L, open(f"{OUT}/leaves.json", "w"), separators=(",", ":"))


STEPS = dict(leaves=leafset, setts=setts, street=street, far=far)
if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for n in sys.argv[1:] or STEPS:
        STEPS[n]()
