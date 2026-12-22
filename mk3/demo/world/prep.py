"""Derived data from the downloaded scans: leaf outlines (so that leaves are cut meshes, no transparency), relief of the setts.

    python3 prep.py        -> assets/derived/leaves.json, setts.npy
"""
import json
import os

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
    np.savez_compressed(os.path.join(os.path.dirname(os.path.abspath(__file__)), "setts.npz"), relief=np.round(z / -1.2 * 255).astype(np.uint8), rows=np.array(e))
    return e


os.makedirs(OUT, exist_ok=True)
L = {n: leaves(n) for n in ("LeafSet027", "LeafSet028", "LeafSet030", "LeafSet024", "LeafSet014")}
L["sett_rows"] = setts()
json.dump(L, open(f"{OUT}/leaves.json", "w"), separators=(",", ":"))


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


street()
