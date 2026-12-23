"""Derived data from the downloaded scans: leaf outlines (so that leaves are cut meshes, no transparency), relief of the setts.

    python3 prep.py             -> everything below
    python3 prep.py setts ...   -> only these:
      leaves   assets/derived/leaves.json, outlines of leaves
      setts    setts.npz (relief and stones of the setts, for picture and physics)
      street   street.png, paint, sealed cracks and stains of the carriageway
      far      far_*.png, photographed trees and houses behind the last modelled row
      marks    marks_pave.png, marks_square.png: dirt, damp, trodden lanes and sand where wind and water leave them
      books    books.png, spines with invented titles
      park     park.png, paths, trodden earth and damp shade in the park of the quarter
      walls    walls.png, ramp.png, relief.npz: crust, earth and moss on the old walls, the history of the ramp, heights of the scanned stones (oldwall.py)
      shop     shop.png, marks on the workshop floor
      art      print.png, everything printed (props_art.py)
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


def keep(name, new, near):
    """A file kept in the repository that physics and recordings stand on is never written again on the way: another machine gives other last digits (JPEG
    decoder). What comes out here is compared with it and the program stops if it is another result. Made anew on purpose: python prep.py setts!"""
    f = os.path.join(os.path.dirname(os.path.abspath(__file__)), name)
    if not os.path.exists(f) or any(q.endswith("!") for q in sys.argv[1:]):
        np.savez_compressed(f, **new)
        return
    with np.load(f) as old:
        d = {k: float(np.abs(old[k].astype(float) - v).max()) if old[k].shape == np.shape(v) else 9e9 for k, v in new.items()}
    far = {k: v for k, v in d.items() if v > near[k]}
    if far:
        sys.exit(f"{name}: made here it differs from the one in the repository by {far}, more than {near}. Nothing written.")
    print(f"{name}: as in the repository, largest difference {d}")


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
    new = dict(relief=np.round(z / -1.2 * 255).astype(np.uint8), rows=np.array(e), stones=stones(z, e))
    keep("setts.npz", new, dict(relief=2, rows=1e-6, stones=1e-6))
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
def street(d=0.005, seed=7):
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
    rough = np.random.default_rng(seed + 1)

    def walk(p, a, n, w, tgt, kink=0.35, step=0.02):
        p = np.array(p, float)
        b = a
        for i in range(n):
            b += r.normal(0, kink * 0.35) - 0.10 * (b - a)
            q = w * (0.7 + 0.6 * abs(np.sin(i * 0.11 + p[0] * 9))) / d
            m, sub = int(1.4 * q) + 2, int(np.ceil(step / (0.5 * d)))
            for _k in range(sub):
                p = p + step / sub * np.array([np.cos(b), np.sin(b)])
                u, v = (p[1] - y0) / d, (p[0] - x0) / d
                if tgt is crack:                              # broken edges: grains of 5 to 10 mm left and right of it have gone
                    u, v, q = u + rough.normal(0, 0.45), v + rough.normal(0, 0.45), w / d * rough.uniform(0.35, 1.4)
                i0, j0 = int(u), int(v)
                if m < i0 < H - m and m < j0 < W - m:
                    yy, xx = np.mgrid[-m:m + 1, -m:m + 1]
                    k = np.clip(q - np.hypot(yy + 0.5 + i0 - u, xx + 0.5 + j0 - v) + 0.5, 0, 1)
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
    for y in (7.05, 7.83):                                   # a trench across the road, filled and sealed along both edges
        walk((x0, y), 0.0, int(6.9 / 0.02), 0.030, seal, 0.05)
    from scipy.spatial import cKDTree
    for cx, cy, ax, ay, cell in ((-1.62, 9.6, 0.30, 0.9, 0.12),):          # there it breaks up into a net of plates the size of a hand
        q = r.uniform((cx - 1.4, cy - 2.4), (cx + 1.4, cy + 2.4), (int(2.8 * 4.8 / cell ** 2), 2))
        i0, i1, j0, j1 = int((cy - 2 - y0) / d), int((cy + 2 - y0) / d), int((cx - 0.9 - x0) / d), int((cx + 0.9 - x0) / d)
        xx, yy = np.meshgrid(X[j0:j1], Y[i0:i1])
        bend = [nd.gaussian_filter(r.normal(0, 1, xx.shape), 4) * 0.055 for _ in range(2)]
        e, k = cKDTree(q).query(np.stack([xx + bend[0], yy + bend[1]], -1).reshape(-1, 2), 2, workers=2)
        e = ((e[:, 1] ** 2 - e[:, 0] ** 2) / 2 / np.linalg.norm(q[k[:, 0]] - q[k[:, 1]], axis=1)).reshape(xx.shape)
        far_ = np.hypot((xx - cx) / ax, (yy - cy) / ay) + nd.gaussian_filter(r.normal(0, 1, xx.shape), 12) * 9
        g_ = [nd.gaussian_filter(rough.normal(0, 1, xx.shape), k_) for k_ in (0.8, 3.0, 11.0)]
        g_ = [g / g.std() for g in g_]
        e = e + 0.0009 * g_[0] + 0.0016 * g_[1]                # broken edges
        w_ = 0.0032 * np.clip(1.25 - far_, 0, 1) ** 0.6 * np.clip(0.80 + 0.35 * g_[2], 0.45, 1.5)
        crack[i0:i1, j0:j1] = np.maximum(crack[i0:i1, j0:j1], np.clip((w_ - e) / d + 0.5, 0, 1) * (far_ < 1.2))
    C = T.CRACKED
    crack[(Y > C["y0"]) & (Y < C["y1"]), :] *= ~((X > C["x0"]) & (X < C["x1"]))        # there cracks() makes real ones
    stain = np.zeros((H, W), np.float32)
    for i in range(150):                                     # drips of oil, chewing gum
        c = (r.uniform(x0, x1), r.uniform(y0, y1))
        R = r.choice([0.02, 0.03, 0.05, 0.16, 0.3], p=[.34, .28, .2, .12, .06])
        g = np.exp(-(((X[None] - c[0]) ** 2 + (Y[:, None] - c[1]) ** 2) / R ** 2) ** (1.0 if R > 0.1 else 3.0))
        stain = np.maximum(stain, g * r.uniform(0.25, 0.7))
    for x in (-3.0, -1.55, 0.05, 1.75):                        # polished wheel tracks are lighter, the middle of the lane collects oil
        stain -= 0.20 * np.exp(-((X[None] - x) / 0.24) ** 2)
    stain += 0.16 * np.exp(-((X[None] - 0.9) / 0.22) ** 2)
    m = nd.gaussian_filter(r.normal(0, 1, stain.shape), 0.048 / d) * 15
    stain += 0.30 * ((Y > 7.05) & (Y < 7.83))[:, None]        # the filling is younger and darker
    for cx, cy, R, a0, a1, s in ((14.0, -5.5, 15.35, 2.75, 3.55, 0.42), (14.0, -5.5, 13.85, 2.80, 3.50, 0.36), (-14.0, 3.0, 15.2, -0.42, 0.05, 0.30), (-14.0, 3.0, 13.7, -0.38, 0.02, 0.26)):          # tyre marks: someone braked, someone pulled out of the bay
        q, h = np.hypot(X[None] - cx, Y[:, None] - cy) - R, np.arctan2(Y[:, None] - cy, X[None] - cx)
        h = np.where((h < 0) & (a0 > 1), h + 2 * np.pi, h)
        stain += s * np.exp(-np.abs(q / 0.085) ** 6) * np.clip(np.minimum(h - a0, a1 - h) / 0.12, 0, 1) * np.clip(0.85 + 0.35 * m, 0.2, 1.2)
    g = np.clip(0.9 * seal, 0, 1)
    im = np.stack([paint, np.where(crack > 0.05, 0.5 + 0.5 * crack, 0.45 * g), np.clip(0.4 + 0.6 * stain, 0, 1)], 2)
    Image.fromarray((im[::-1] * 255).astype(np.uint8)).save(f"{OUT}/street.png")
    print("street mask", im.shape)
    cracks()


def cracks(seed=31):
    """The broken road beside the kerb, where the camera comes close: cracks as lines that all begin and end at something (the manhole, the
    gutter, the patch, another crack), hairline to 6 mm wide. cracks.png (1 mm): R how much of the pixel is open, G sand in it, B chipped rim;
    cracks.npz: the cells of the road with a crack in them as height fields of 2.5 mm, for ground.street()."""
    import layout as T
    from scipy.spatial import Voronoi, cKDTree
    C, M, r = T.CRACKED, T.MANHOLE, np.random.default_rng(seed)
    x0, x1, y0, y1, ms = C["x0"], C["x1"], C["y0"], C["y1"], M["s"] / 2
    d = 0.001
    W, H = int(round((x1 - x0) / d)), int(round((y1 - y0) / d))

    def field(s, k):                                         # smooth random values, 0 mean, 1 deviation, of size s (m)
        g = nd.gaussian_filter(np.random.default_rng(seed + k).normal(0, 1, (H // 4 + 1, W // 4 + 1)), s / 0.004)
        return g / g.std()
    at = lambda g, p: nd.map_coordinates(g, [(p[..., 1] - y0) / 0.004, (p[..., 0] - x0) / 0.004], order=1, mode="nearest")                     # noqa: E731
    bend, wide, sandy = (field(0.035, 1), field(0.035, 2)), field(0.09, 3), field(0.05, 4)
    lines = []                                               # (points 1 mm apart, width in m)

    def line(a, b, w0, w1, rough=0.10, taper=False):
        """Broken line from a to b (midpoints pushed aside again and again); w0 .. w1 its width."""
        P = np.array([a, b], float)
        while np.linalg.norm(P[1] - P[0]) > 0.012:
            t = P[1:] - P[:-1]
            m = (P[1:] + P[:-1]) / 2 + np.stack([-t[:, 1], t[:, 0]], 1) * r.normal(0, rough, len(t))[:, None]
            Q = np.empty((2 * len(P) - 1, 2)); Q[::2] = P; Q[1::2] = m; P = Q
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
        u = np.linspace(0, s[-1], int(s[-1] / d) + 2)
        P = np.stack([np.interp(u, s, P[:, k]) for k in (0, 1)], 1)
        w = w0 + (w1 - w0) * np.clip(0.5 + 0.42 * at(wide, P), 0, 1)
        if taper:
            w = w * np.clip(1.05 - u / u[-1], 0, 1) ** 0.7
        lines.append((P, w))
        return P
    mx0, mx1, my0, my1 = M["x"] - ms, M["x"] + ms, M["y"] - ms, M["y"] + ms
    net = (2.10, -1.12, 0.33, 0.95)                            # middle and half axes of the part that has broken into plates
    q = np.array([(net[0] + (i + 0.5 * (j % 2)) * 0.125, net[1] + j * 0.108) for i in range(-6, 7) for j in range(-14, 15)]) + r.normal(0, 0.026, (13 * 29, 2))
    V = Voronoi(q)
    inside = ((V.vertices[:, 0] - net[0]) / net[2]) ** 2 + ((V.vertices[:, 1] - net[1]) / net[3]) ** 2 + 0.20 * at(sandy, np.clip(V.vertices, (x0, y0), (x1, y1))) < 1
    inside &= (V.vertices[:, 0] < x1 - 0.02) & ~((V.vertices[:, 0] < mx1 + 0.02) & (V.vertices[:, 1] > my0 - 0.02))
    E = [tuple(e) for e in V.ridge_vertices if min(e) >= 0 and inside[e[0]] and inside[e[1]] and np.linalg.norm(V.vertices[e[0]] - V.vertices[e[1]]) > 0.004 and r.random() > 0.10]
    while True:                                              # no loose ends
        n = np.bincount(np.array(E).ravel(), minlength=len(V.vertices))
        K = [e for e in E if n[e[0]] > 1 and n[e[1]] > 1]
        if len(K) == len(E):
            break
        E = K
    for a, b in E:
        line(V.vertices[a], V.vertices[b], 0.0006, 0.0048, 0.09)
    N = V.vertices[np.unique(np.array(E))]
    node = lambda x, y: N[np.argmin(np.hypot(N[:, 0] - x, N[:, 1] - y))]                                     # noqa: E731
    big = [line((1.60, y0), node(1.95, -2.2), 0.0012, 0.0055), line(node(1.95, -0.5), (mx1, my0 + 0.02), 0.0010, 0.0045), line((x1, -1.62), node(2.5, -1.5), 0.0016, 0.0060),
           line((x1, -0.35), node(2.4, -0.5), 0.0010, 0.0040), line((mx1, my1), (x1, 0.72), 0.0010, 0.0055, 0.08), line((M["x"] + 0.05, my1), (T.HATCH["x"] + T.HATCH["sx"] / 2, y1), 0.0008, 0.0035, 0.08),
           line((mx0, my0), (0.98, -1.75), 0.0010, 0.0040, 0.07), line((0.98, -1.75), (x0, -2.35), 0.0008, 0.0035)]
    for k, f, end, w in ((0, 0.35, (1.02, -3.05), 0.0018), (4, 0.45, (2.45, 1.25), 0.0016), (5, 0.5, (1.02, 1.05), 0.0014), (0, 0.6, (2.45, -2.95), 0.0020), (6, 0.5, (1.45, -1.45), 0.0015), (7, 0.4, (0.80, -3.0), 0.0014)):
        line(big[k][int(f * len(big[k]))], end, 0.0006, w, 0.10, True)                                       # fine ones branch off and run out over half a metre
    P, w = np.concatenate([a for a, _ in lines]), np.concatenate([b for _, b in lines])
    P = P + np.stack([at(g, P) for g in bend], 1) * 0.0045 * np.clip(np.minimum.reduce([P[:, 0] - x0, x1 - P[:, 0], P[:, 1] - y0, y1 - P[:, 1]]) / 0.03, 0, 1)[:, None]
    tree = cKDTree(P)
    ragged = nd.gaussian_filter(np.random.default_rng(seed + 9).normal(0, 1, (H, W)), 1.6)
    ragged /= ragged.std()

    def opened(Q):
        """Distance inside the rim of a crack (m, negative outside) at points Q."""
        e, k = tree.query(Q, 12, distance_upper_bound=0.03, workers=2)
        ok = np.isfinite(e)
        e = np.where(ok, w[np.where(ok, k, 0)] / 2 - np.where(ok, e, 1.0), -1.0).max(1)
        i, j = np.clip(((Q[:, 1] - y0) / d).astype(int), 0, H - 1), np.clip(((Q[:, 0] - x0) / d).astype(int), 0, W - 1)
        return e, ragged[i, j]
    im = np.zeros((H, W, 3), np.uint8)
    near = nd.binary_dilation(np.histogram2d(P[:, 1], P[:, 0], (H // 8 + 1, W // 8 + 1), ((y0, y0 + (H // 8 + 1) * 8 * d), (x0, x0 + (W // 8 + 1) * 8 * d)))[0] > 0, iterations=2)
    i, j = np.nonzero(np.kron(near, np.ones((8, 8), bool))[:H, :W])
    Q = np.stack([x0 + (j + 0.5) * d, y0 + (i + 0.5) * d], 1)
    e, g = opened(Q)
    big_ = np.clip((e + 0.0015) / 0.002, 0, 1)                 # hairlines have clean edges, open cracks lose grains
    im[i, j, 0] = 255 * np.clip((e + 0.0006 * g * big_) / d + 0.5, 0, 1)
    im[i, j, 1] = 255 * np.clip(0.45 + 0.35 * at(sandy, Q) + 0.12 * g, 0, 1)
    im[i, j, 2] = 255 * np.clip(1.0 + e / 0.005, 0, 1) * (g > 0.55)
    Image.fromarray(im[::-1]).save(f"{OUT}/cracks.png")
    # cells of the road, 64 mm: those with a crack wider than 2 mm as height fields
    cut = lambda a, b: np.linspace(a, b, max(1, int(round((b - a) / 0.064))) + 1)[:-1]                       # noqa: E731
    gx, gy = np.r_[cut(x0, mx0), cut(mx0, mx1), cut(mx1, x1), x1], np.r_[cut(y0, my0), cut(my0, my1), cut(my1, y1), y1]
    n, cells, Z = 26, [], []
    F = P[w > 0.0018]
    for a in range(len(gx) - 1):
        for b in range(len(gy) - 1):
            c = ((gx[a] + gx[a + 1]) / 2, (gy[b] + gy[b + 1]) / 2)
            if mx0 < c[0] < mx1 and my0 < c[1] < my1:
                continue
            if not ((F[:, 0] > gx[a] - 0.004) & (F[:, 0] < gx[a + 1] + 0.004) & (F[:, 1] > gy[b] - 0.004) & (F[:, 1] < gy[b + 1] + 0.004)).any():
                continue
            u, v = np.meshgrid(np.linspace(gx[a], gx[a + 1], n), np.linspace(gy[b], gy[b + 1], n), indexing="ij")
            q = np.stack([u, v], -1).reshape(-1, 2)
            e, g = opened(q)
            floor = 0.0065 - 0.0022 * at(sandy, q) + 0.0004 * g                                     # sand and dirt lie in it, high here, low there
            z = np.clip((e + 0.0009 + 0.0007 * g) * 3.2, 0, np.clip(floor, 0.0028, 0.0105)) + 0.0009 * np.clip(1 + e / 0.005, 0, 1) * np.clip(g - 0.4, 0, 1)
            cells.append((a, b)); Z.append(-z.reshape(n, n))
    np.savez_compressed(f"{OUT}/cracks.npz", gx=gx, gy=gy, cells=np.array(cells, np.int16), Z=np.array(Z, np.float32))
    print("cracks", im.shape, len(cells), "cells of", (len(gx) - 1) * (len(gy) - 1), "deepest %.1f mm" % (-1e3 * np.min(Z)))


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
FAR = dict(ulm=("ulmer_muenster_8k", 0.662, 0.815, 27.0), trees_a=("rotes_rathaus_8k", 0.995, 1.195, 30.0), trees_b=("rotes_rathaus_8k", 0.375, 0.628, 30.0))       # scan, columns, top (degrees)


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
        m = (blue > 0.86) & (smooth < 0.05)                       # certainly sky: smooth, not green or red; its brightness, column by column
        m[len(m) // 2:] = False
        g = np.where(m, lum, 0.0)
        ref = nd.gaussian_filter1d((g ** 4).sum(0), 90) / (nd.gaussian_filter1d((g ** 3).sum(0), 90) + 1e-9)
        cand = (lum > 0.55 * ref[None]) & (blue > 0.86) & ((smooth < 0.10) | (lum > 0.75 * ref[None]))
        lab, _ = nd.label(cand)
        ids = np.unique(lab[0])
        sky = np.isin(lab, ids[ids > 0])
        size = nd.sum(cand, lab, np.arange(lab.max() + 1))
        sky |= cand & (size[lab] < 4000) & (size[lab] > 6) & (lum > 0.7 * ref[None]) & (np.arange(len(lum))[:, None] < 0.80 * len(lum))     # holes between leaves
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


# ------------------------------------------------------------------ history of the paving


def marks():
    """R dirt (0.5 = none, more = dark, less = trodden or washed clean), G depth of water in mm / 8 + 0.5 (true height of the stones against
    the water level in the lowest places), B density of chewing gum, A rust running off the steel planters."""
    import layout as T
    for name, (x0, x1, y0, y1) in T.MARKS.items():
        d = 0.01
        X, Y = np.meshgrid(np.arange(x0 + d / 2, x1, d), np.arange(y0 + d / 2, y1, d), indexing="ij")
        r = np.random.default_rng(len(name))
        cloud = lambda s: (lambda g: (g - g.mean()) / g.std())(nd.gaussian_filter(r.normal(0, 1, X.shape), s / d))         # noqa: E731
        big, mid, small = cloud(0.45), cloud(0.12), cloud(0.03)
        dirt, gum, rust = 0.10 * big + 0.07 * mid, np.full(X.shape, 0.10), np.zeros(X.shape)

        def seg(a, b, c, e):                                  # distance from a segment
            t = np.clip(((X - a) * (c - a) + (Y - b) * (e - b)) / ((c - a) ** 2 + (e - b) ** 2 + 1e-9), 0, 1)
            return np.hypot(X - a - t * (c - a), Y - b - t * (e - b))
        rag = np.clip(1 + 0.30 * mid + 0.18 * small, 0.45, 2.2)   # ragged edges
        line = lambda q, w, s: s * np.exp(-np.abs(q * rag / w) ** 1.6)                                    # noqa: E731
        S = T.STAIR_Y
        for a, b, c, e, w, s in ((9.46, -13, 9.46, S[0] - 0.2, 0.16, 0.55), (9.46, S[1] + 0.2, 9.46, 2.5, 0.16, 0.55), (9.46, 4.9, 9.46, 13, 0.16, 0.55), (T.X_STAIR - 0.03, S[0], T.X_STAIR - 0.03, S[1], 0.09, 0.50), (T.X_RAMP - 0.03, 2.6, T.X_RAMP - 0.03, 4.8, 0.10, 0.45), (4.0, -13, 4.0, 13, 0.10, 0.22),
                                 (9.80, -12.4, 9.80, -3.4, 0.14, 0.50), (9.80, 4.9, 9.80, 13, 0.14, 0.50), (9.9, 2.44, 14.4, 2.44, 0.12, 0.5), (9.9, 4.96, 14.4, 4.96, 0.12, 0.5), (19.4, -12.5, 19.4, 13, 0.14, 0.40), (9.6, 12.95, 20, 12.95, 0.2, 0.5), (9.6, -12.45, 20, -12.45, 0.2, 0.5)):
            dirt += line(seg(a, b, c, e), w, s)
        for W, w, s in (([(4.0, -0.6), (7.0, -1.0), (8.0, -1.2)], 0.42, -0.15), ([(4.55, -13), (4.5, 13)], 0.40, -0.12), ([(6.9, -13), (6.9, 13)], 0.45, -0.10), ([(9.6, -1.3), (12.0, -1.0), (15.0, -1.6), (19.6, -1.2)], 0.55, -0.18),
                        ([(18.3, -12), (18.4, 12)], 0.40, -0.10), ([(14.6, 3.7), (16.8, 1.0), (18.8, -1.0)], 0.40, -0.14)):
            for p, q in zip(W[:-1], W[1:]):                   # where people walk the stone is bright
                dirt += line(seg(*p, *q), w, s)
        for x, y in T.PLANTERS:
            q = np.maximum(np.abs(X - x), np.abs(Y - y)) - T.PLANTER["half"]
            run = np.clip(1 + 0.9 * mid, 0, 2.2)
            rust += np.where(q > -0.03, np.exp(-np.maximum(q, 0) / (0.035 * run + 0.006)), 0) * np.clip(0.85 + 0.35 * small, 0, 1)
            # tongues of 10 to 25 cm, further down the fall of the ground: single runs along each edge, thinning out
            i, j = np.clip([int((x - x0) / d), int((y - y0) / d)], 1, [X.shape[0] - 2, X.shape[1] - 2])
            m = max(1, int(1.5 / d))
            G = nd.gaussian_filter(T.ground(X, Y), 0.35 / d)
            g = np.array([G[min(i + m, X.shape[0] - 1), j] - G[max(i - m, 0), j], G[i, min(j + m, X.shape[1] - 1)] - G[i, max(j - m, 0)]])
            g = -g / (np.hypot(*g) + 1e-9)                      # downhill
            u, v = X - x, Y - y
            east = np.abs(u) > np.abs(v)
            at = np.where(east, v, u) / T.PLANTER["half"]        # place along the edge; the runs wander a little
            at = at + (0.05 * mid + 0.012 * small) * np.clip(q / 0.08, 0, 1.6)
            low = np.where(east, np.sign(u) * g[0], np.sign(v) * g[1])
            k = np.arange(-2.0, 2.0, 0.01)
            tongue = np.zeros(X.shape)
            for f, (e, sg) in enumerate(((True, 1), (True, -1), (False, 1), (False, -1))):
                w = nd.gaussian_filter1d(r.normal(0, 1, len(k)), 3.0)
                w = np.clip(w / w.std() * 0.55 + 0.35, 0.05, 1.6)
                side = (east == e) & (np.sign(u if e else v) == sg)
                tongue = np.where(side, np.interp(at, k, w), tongue)
            ln = 0.075 * tongue * (1.25 + 0.95 * low) * np.clip((1.12 - np.abs(at)) / 0.2, 0, 1)
            rust += np.where(q > -0.02, 0.62 * np.exp(-(np.maximum(q, 0) / np.maximum(ln, 0.004)) ** 1.5), 0) * np.clip(0.8 + 0.3 * small + 0.2 * mid, 0, 1.2)
            dirt += 0.22 * np.exp(-np.maximum(q, 0) / 0.5) * np.clip(0.6 + 0.5 * big, 0, 1.5)
        for x, y in T.LAMPS + T.BOLLARDS:
            dirt += 0.5 * np.exp(-np.hypot(X - x, Y - y) * rag / 0.15)
        for n, k, x, y, *_ in T.THINGS:
            if not (x0 < x < x1 and y0 < y < y1):
                continue
            q = np.hypot(X - x, Y - y)
            if k == "bin":                                    # what drips when it is emptied
                dirt += 0.75 * np.exp(-(q * rag / 0.42) ** 2) + 0.35 * np.exp(-seg(x, y, x - 0.9, y + 0.3) * rag / 0.07)
                gum += 0.35 * np.exp(-(q / 1.2) ** 2)
            elif k == "bench":
                gum += 0.75 * np.exp(-(q / 1.1) ** 2)
                dirt += 0.20 * np.exp(-(q * rag / 0.8) ** 2)
            elif k in ("table", "chair"):
                for _ in range(3 if k == "table" else 1):       # coffee, fat, a dropped scoop of ice
                    a, w = r.normal(0, 0.45, 2), r.uniform(0.02, 0.07)
                    dirt += r.uniform(0.2, 0.7) * np.exp(-(np.hypot(X - x - a[0], Y - y - a[1]) * rag / w) ** 4)
        gum += 0.55 * np.exp(-(np.hypot(X - 19.2, (Y + 1.2) * 0.6) / 1.3) ** 2) + 0.30 * np.exp(-(np.hypot(X - T.X_STAIR + 0.4, Y + 1.3) / 1.2) ** 2)
        for _ in range(int((x1 - x0) * (y1 - y0) * 0.9)):       # old spots without a history
            a, b, w = r.uniform(x0, x1), r.uniform(y0, y1), r.choice([0.012, 0.025, 0.05, 0.14, 0.25], p=[0.42, 0.28, 0.18, 0.08, 0.04])
            i, j, m = int((a - x0) / d), int((b - y0) / d), int(w * 2.6 / d) + 2
            q = (slice(max(0, i - m), i + m), slice(max(0, j - m), j + m))
            dirt[q] += r.uniform(-0.12, 0.55) * np.exp(-(np.hypot(X[q] - a, Y[q] - b) * rag[q] / w) ** (4 if w < 0.1 else 2))
        for k, s in enumerate(q for q in T.slabs() if q["region"] == ("pave" if name == "pave" else "square")):               # broken corners, filled with mortar long ago
            if r.random() > 0.11:
                continue
            u, v = (1 if r.random() < 0.5 else -1), (1 if r.random() < 0.5 else -1)
            a, b, w, sk = s["x"] + u * s["lx"] / 2, s["y"] + v * s["ly"] / 2, r.uniform(0.03, 0.10), r.uniform(0.6, 1.6)
            i, j, m = int((a - x0) / d), int((b - y0) / d), 14
            if not (m < i < X.shape[0] - m and m < j < X.shape[1] - m):
                continue
            q = (slice(i - m, i + m), slice(j - m, j + m))
            e, f = -(X[q] - a) * u, -(Y[q] - b) * v
            c = (e > -0.002) & (f > -0.002) & (e * sk + f / sk + 0.010 * small[q] < w)
            dirt[q] = np.where(c, r.uniform(0.35, 0.80) + 0.06 * small[q], dirt[q])
        for _ in range(4):                                    # trails of drops
            a, b, h = r.uniform(x0 + 1, x1 - 1), r.uniform(y0 + 2, y1 - 2), r.uniform(0, 6.28)
            for _k in range(int(r.integers(12, 40))):
                h += r.normal(0, 0.12)
                a, b = a + 0.17 * np.cos(h) * r.uniform(0.6, 1.6), b + 0.17 * np.sin(h) * r.uniform(0.6, 1.6)
                i, j = int((a - x0) / d), int((b - y0) / d)
                if 6 < i < X.shape[0] - 6 and 6 < j < X.shape[1] - 6:
                    q = (slice(i - 5, i + 6), slice(j - 5, j + 6))
                    dirt[q] += 0.5 * np.exp(-(np.hypot(X[q] - a, Y[q] - b) / r.uniform(0.008, 0.02)) ** 4)
        for cx, cy, R, h0, h1, s in (((6.4, 14.0, 9.2, 4.05, 4.75, 0.24), (6.4, 14.0, 10.75, 4.05, 4.75, 0.24)) if name == "pave" else ((15.5, 9.0, 3.4, 2.2, 4.4, 0.22), (15.5, 9.0, 4.9, 2.2, 4.4, 0.22), (13.0, -11.5, 2.3, 0.6, 2.4, 0.20))):
            q, h = np.hypot(X - cx, Y - cy) - R, np.arctan2(Y - cy, X - cx) % (2 * np.pi)                     # a van has turned here
            dirt += s * np.exp(-np.abs(q / 0.075) ** 6) * np.clip(0.8 + 0.5 * mid, 0, 1.3) * np.clip(np.minimum(h - h0, h1 - h) / 0.25, 0, 1)
        if name == "street":                                  # its dirt, cracks and paint are in street.png
            dirt, gum, rust = 0 * X, 0 * X, 0 * X
        z = (T.ground(X, Y) - dict(pave=T.Z1, square=T.Z2, street=0.0)[name]) * 1e3 + (0.16 * small + 0.22 * mid if name == "street" else 0)
        wet = np.full(X.shape, -9.0)
        pave = [s for s in T.slabs() if s["region"] == "pave"] if name == "pave" else []
        for px, py, R, lev in T.POOLS:
            if not x0 < px < x1:
                continue
            q = np.hypot(X - px, (Y - py) * 1.25) / R
            for s in pave:                                    # a slab holds water as a whole or not at all, so that the outline follows the joints for a stretch
                if np.hypot(s["x"] - px, s["y"] - py) < 1.6 * R + 0.6:
                    k = (np.abs(X - s["x"]) <= s["lx"] / 2 + 0.004) & (np.abs(Y - s["y"]) <= s["ly"] / 2 + 0.004)
                    q[k] = 0.68 * q[k] + 0.32 * float(np.hypot(s["x"] - px, (s["y"] - py) * 1.25) / R) - 0.01
            if lev is None:
                lev = float(np.percentile(z[q < 0.6], 33)) + 0.8
            wet = np.where(q < 1.4, np.maximum(wet, lev - z - 9.0 * np.clip(q - 0.62 + 0.20 * big + 0.030 * mid + 0.004 * small, 0, 1)), wet)
        wet = np.where(X > 2.64, -9.0, wet) if name == "street" else wet
        if (wet > 0).any():
            print("  water: %.2f m2, deepest %.1f mm" % ((wet > 0).sum() * d * d, wet.max()))
            assert wet.max() < 3.2
        dirt += 0.30 * np.exp(-((wet + 0.8) / 0.5) ** 2)          # a tide mark where it dries
        im = np.stack([0.5 + 0.5 * dirt, wet / 8 + 0.5, gum, 1 - 0.95 * np.clip(rust, 0, 1)], -1)
        Image.fromarray((np.clip(im, 0, 1).transpose(1, 0, 2)[::-1] * 255 + 0.5).astype(np.uint8), "RGBA").save(f"{OUT}/marks_{name}.png")
        print("marks", name, im.shape)


# ------------------------------------------------------------------ spines of the books in the lobby
TITLES = """Der lange Weg zum Meer|Stadt am Fluss|Garten im Winter|Das stille Haus|Wolkenkunde|Kleine Geschichte des Brotes|Unter alten Linden|Die Brückenbauer|Holz und Handwerk|Sommer ohne Regen|Alpenpflanzen|Der Uhrmacher|
Licht und Schatten|Vögel im Auwald|Das zweite Ufer|Nachtzug|Grundlagen der Statik|Steine lesen|Die Kartenzeichnerin|Im Schilf|Bergwerke im Harz|Leise Töne|Zwölf Briefe|Pilze sicher bestimmen|Der blaue Koffer|Wege durch das Moor|
Mathematik für alle|Eis und Feuer der Erde|Das Salz der Küste|Kochen mit Kräutern|Am Rand der Karte|Werkzeuge|Die Ruhe danach|Sternbilder|Eine Kindheit im Dorf|Papier|Der Garten meiner Tante|Landschaft lesen|Fahrräder reparieren|Hinter dem Deich|
Kleine Tiere, große Reisen|Architektur der Bahnhöfe|Glas|Der letzte Fährmann|Rosen und Hecken|Wind|Die Glockengießer|Kaffee: ein Weltgetränk|Atlas der Flüsse|Die Schreibmaschine|Ein Jahr im Wald|Maschinenkunde II|Theorie der Farben|Die Insel im Nebel|
Alte Apfelsorten|Der Mann am Fenster|Tausend Treppen|Physik des Alltags|Tonstudio|Das Haus der Schwestern|Gedichte|Reise nach Osten|Wörter und Wege|Moose und Flechten|Seekarten|Die Stille der Berge""".replace("\n", "").split("|")


def books(n=230, seed=5):
    """A strip chart of spines, 2 px per mm: cloth, card and foil jackets, invented titles, shelf marks of the library. books.json: places."""
    from PIL import ImageDraw, ImageFont
    import matplotlib.colors as mc
    r, e = np.random.default_rng(seed), np.random.default_rng(seed + 700)
    K, H, W = 2, 620, 4096
    fonts = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "render", "fonts")      # not by way of assets/, which may be a link
    F = lambda f, z: ImageFont.truetype(os.path.join(fonts, f"Poppins-{f}.ttf"), int(z))                  # noqa: E731
    sheet, x, y, meta = Image.new("RGB", (W, 4 * H), (90, 85, 78)), 2, 0, []
    base = [(0.02, 0.62, 0.42), (0.0, 0.70, 0.30), (0.60, 0.55, 0.30), (0.58, 0.35, 0.45), (0.10, 0.30, 0.82), (0.11, 0.15, 0.90), (0.12, 0.05, 0.93), (0.33, 0.45, 0.28), (0.40, 0.30, 0.38), (0.07, 0.65, 0.62), (0.13, 0.70, 0.80), (0.0, 0.0, 0.10), (0.0, 0.0, 0.16), (0.50, 0.40, 0.42), (0.95, 0.45, 0.48), (0.08, 0.50, 0.32)]
    for i in range(n):
        t, h = int(np.clip(r.lognormal(3.18, 0.36), 9, 58)), int(np.clip(r.normal(226, 26), 172, 288))          # mm
        w, ht = t * K, h * K
        if x + w + 4 > W:
            x, y = 2, y + H
            if y + H > sheet.size[1]:
                break
        c = np.array(base[int(r.integers(len(base)))]) + r.normal(0, (0.012, 0.07, 0.05))
        c = np.array(mc.hsv_to_rgb(np.clip(c, 0, 1)))
        dark = c @ (0.3, 0.6, 0.1) < 0.5
        ink = np.array([0.93, 0.90, 0.80]) if dark else np.array([0.10, 0.09, 0.09])
        if r.random() < 0.18:
            ink = np.array(mc.hsv_to_rgb((r.choice([0.12, 0.0, 0.6]), 0.65, 0.80 if dark else 0.45)))
        col = lambda q: tuple(int(255 * v) for v in np.clip(q, 0, 1))                                     # noqa: E731
        im = Image.new("RGB", (ht, w), col(c))                  # drawn lying, title from top to bottom
        d = ImageDraw.Draw(im)
        kind = int(r.integers(6))
        if kind == 1:                                         # another colour at the head or as a band
            q = np.array(mc.hsv_to_rgb((r.random(), 0.30, 0.72)))
            d.rectangle((0, 0, int(ht * r.uniform(0.10, 0.28)), w), fill=col(q))
        elif kind == 2:
            for q in (0.05, 0.065, 0.90, 0.915):
                d.line((ht * q, 0, ht * q, w), fill=col(ink), width=2)
        elif kind == 3:
            a0 = int(ht * r.uniform(0.18, 0.3))
            d.rectangle((a0, 0, a0 + int(ht * r.uniform(0.25, 0.42)), w), fill=col(c * 0.55 if not dark else c * 1.5 + 0.08))
        s = TITLES[int(r.integers(len(TITLES)))]
        z = min(w * r.uniform(0.50, 0.70), 46)
        f = F(str(r.choice(["Bold", "SemiBold", "Medium", "Regular", "Light"])), z)
        while d.textlength(s, font=f) > ht * 0.64 and z > 7:
            z *= 0.92
            f = F("Medium", z)
        a0 = ht * r.choice([0.09, 0.14, 0.24])
        if r.random() < 0.25:
            s = s.upper()
            while d.textlength(s, font=f) > ht * 0.64 and z > 7:
                z *= 0.92
                f = F("Medium", z)
        d.text((a0, w * 0.5), s, font=f, fill=col(ink), anchor="lm")
        if w > 34 and r.random() < 0.6:                       # mark of a publisher that does not exist
            u = ht * 0.80
            m = w * 0.16
            (d.ellipse if r.random() < 0.5 else d.rectangle)((u - m, w / 2 - m, u + m, w / 2 + m), outline=col(ink), width=2)
        if r.random() < 0.72:                                 # shelf mark on a white label near the foot
            r.uniform(44, 58)
            m = str(r.choice(["Kb", "Gn", "Ro", "Te", "Na", "Ge", "Ku", "Ma"])), str(int(r.integers(10, 990)))
            k, long = e.random(), int(e.uniform(38, 60))       # stuck on over the years by many hands: at any height, crooked, along the back, yellowed; some have come off
            u = int(ht * e.uniform(0.10, 0.2)) if k < 0.07 else ht - int(np.clip(e.normal(33, 15), 14, 88)) * K
            paper = tuple(int(q) for q in np.array([228, 225, 213]) * e.uniform(0.82, 1.02) * (1.0, e.uniform(0.95, 1.0), e.uniform(0.80, 1.0)))
            if k < 0.80:
                along = w < 26 or e.random() < 0.22
                g = Image.new("RGBA", (long + 22, w - 3) if along else (w - 3, long), (*paper, 255))
                q = ImageDraw.Draw(g)
                if along:
                    q.text((g.size[0] / 2, g.size[1] / 2), " ".join(m), font=F("Medium", min(17, max(8, w * 0.5))), fill=(45, 42, 40), anchor="mm")
                else:
                    for j, v in enumerate(m):
                        q.text((g.size[0] / 2, long / 2 - 10 + 20 * j), v, font=F("SemiBold", min(17, max(8, w * 0.42))), fill=(45, 42, 40), anchor="mm")
                    if e.random() < 0.18:
                        q.rectangle((0, 0, w, 6), fill=[(150, 52, 42), (52, 92, 140), (196, 160, 52), (62, 118, 74)][int(e.integers(4))])
                    g = g.rotate(90, expand=True)
                g = g.rotate(float(np.clip(e.normal(0, 1.6), -4, 4)), expand=True, resample=Image.BICUBIC)
                im.paste(g, (int(np.clip(u - g.size[0] / 2, 2, ht - g.size[0] - 2)), (w - g.size[1]) // 2), g)
            elif k < 0.90:                                    # torn off: glue and a rest of paper
                q = [(u + e.uniform(-0.5, 0.5) * long, w * f_ + e.normal(0, 2)) for f_ in np.linspace(0.05, 0.95, 7)]
                d.polygon(q + [(u + long * 0.5 + e.normal(0, 3), w * 0.95), (u + long * 0.5 + e.normal(0, 3), w * 0.05)], fill=tuple(int(0.7 * p_ + 0.3 * 255 * c_) for p_, c_ in zip(paper, np.clip(c, 0, 1))))
        a = np.asarray(im).astype(np.float32) / 255
        v = np.linspace(-1, 1, w)[:, None, None]
        edge = np.minimum(np.arange(ht), ht - 1 - np.arange(ht))[None, :, None]
        wear = nd.gaussian_filter(r.normal(0, 1, (w, ht)), 1.6)[..., None] * 3.2
        rub = np.clip(np.exp(-edge / 5.0) * (0.9 + 0.5 * wear) + 0.6 * np.clip(np.abs(v) - 0.90, 0, 1) * 10 * np.clip(wear + 0.2, 0, 1), 0, 0.8) * r.uniform(0.2, 1.0)
        a = a * (1 - rub) + rub * (0.55 * a + 0.45 * np.array([0.80, 0.76, 0.68]))
        fade = r.uniform(0, 0.30)
        a = a * (1 - fade) + fade * (a.mean(-1, keepdims=True) * 0.6 + 0.32)       # bleached by the light
        a = a * (1 + 0.05 * wear * 0.6)
        if r.random() < 0.35:                                 # creases of a paperback that was read
            for q in r.uniform(-0.6, 0.6, int(r.integers(1, 5))):
                a += 0.16 * np.exp(-((v - q) / 0.05) ** 2) * np.clip(nd.gaussian_filter1d(r.normal(0, 1, ht), 9)[None, :, None] * 6 + 0.4, 0, 1)
        im = Image.fromarray((np.clip(a, 0, 1) * 255).astype(np.uint8)).rotate(-90, expand=True)          # head up
        sheet.paste(im, (x, y + H - ht))
        k = np.clip(c * (1 - fade) + fade * 0.55, 0, 1)
        meta.append([x / W, (x + w) / W, 1 - (y + H) / sheet.size[1], 1 - (y + H - ht) / sheet.size[1], t / 1000, h / 1000, bool(r.random() < 0.55)])
        del k
        x += w + 4
    sheet.save(f"{OUT}/books.png")
    json.dump(meta, open(f"{OUT}/books.json", "w"))
    print("books", len(meta), sheet.size)


# ------------------------------------------------------------------ main
def leafset():
    L = {n: leaves(n) for n in ("LeafSet027", "LeafSet028", "LeafSet030", "LeafSet024", "LeafSet014", "LeafSet020", "LeafSet021", "LeafSet023", "LeafSet029", "Foliage001", "Foliage005")}
    json.dump(L, open(f"{OUT}/leaves.json", "w"), separators=(",", ":"))


def art():
    import props_art
    props_art.atlas()
    props_art.floor_map()


def park(d=0.02, seed=61):
    """Ground of the park seen from above: R gravel path, G bare trodden earth, B damp shade, moss."""
    import quarter as Q
    r = np.random.default_rng(seed)
    P = Q.PARK
    W, H = int(round((P["x1"] - P["x0"]) / d)), int(round((P["y1"] - P["y0"]) / d))
    X, Y = np.meshgrid(P["x0"] + (np.arange(W) + 0.5) * d, P["y0"] + (np.arange(H) + 0.5) * d)
    f = lambda s: (lambda a: a / a.std())(nd.zoom(nd.gaussian_filter(r.normal(0, 1, (H // 4 + 2, W // 4 + 2)), s / d / 4), 4, order=1)[:H, :W])      # noqa: E731
    big, mid, small = f(1.4), f(0.35), f(0.09)
    path, side = np.zeros((H, W)), np.full((H, W), 9.0)
    for line, half in Q.PATHS:
        q = np.array(line, float)
        for _ in range(3):                                   # rounded corners
            q = np.concatenate([q[:1], np.stack([0.75 * q[:-1] + 0.25 * q[1:], 0.25 * q[:-1] + 0.75 * q[1:]], 1).reshape(-1, 2), q[-1:]])
        for a, b in zip(q[:-1], q[1:]):
            e = b - a
            w = np.clip(((X - a[0]) * e[0] + (Y - a[1]) * e[1]) / (e @ e), 0, 1)
            side = np.minimum(side, np.hypot(X - a[0] - w * e[0], Y - a[1] - w * e[1]) - half)
    path = np.clip(0.5 - (side + 0.05 * mid + 0.025 * small) / 0.10, 0, 1)
    bare = 0.75 * np.exp(-np.clip(side + 0.10 * big, 0, 9) / 0.22)
    for t in Q.solids():
        x, y, *_ = t["pos"]
        if t["name"].startswith("park_tree"):
            bare = np.maximum(bare, 0.9 * np.exp(-(np.hypot(X - x, Y - y) / (1.0 + 0.12 * mid)) ** 4))
        if t["name"].startswith("bench"):
            bare = np.maximum(bare, np.exp(-(np.hypot((X - x) / 1.2, (Y - y + (0.55 if "1" in t["name"] else -0.55)) / 0.65) + 0.1 * mid) ** 4))
    bare = np.clip(bare + 0.30 * np.clip(big - 1.1, 0, 1), 0, 1)
    brook = np.abs(X - Q.brook_x(Y))
    damp = np.clip(1.25 - (brook - 0.6) / 1.4 + 0.25 * mid, 0, 1) + 0.35 * np.clip(big, 0, 1.5)
    im = np.stack([path, bare, np.clip(damp, 0, 1)], -1)
    Image.fromarray((im[::-1] * 255 + 0.5).astype(np.uint8)).save(f"{OUT}/park.png")
    print("park", im.shape)


def shop(d=0.0035, seed=71):
    """History of the workshop floor round the stage (studio.py), seen from above: R dark (rubber, oil, dirt), G scratches down to the bright concrete,
    B drops and splashes of paint."""
    r = np.random.default_rng(seed)
    x0, y0, W, H = 55.0, -5.0, int(9.6 / d), int(10 / d)
    X, Y = np.meshgrid(x0 + (np.arange(W) + 0.5) * d, y0 + (np.arange(H) + 0.5) * d)
    q = lambda s: (lambda g: g / g.std())(nd.gaussian_filter(r.normal(0, 1, X.shape).astype(np.float32), s / d))                         # noqa: E731
    big, mid, fine = q(0.45), q(0.06), q(0.006)
    dark, light, paint = 0.16 * np.clip(big, -1, 2) + 0.05 * mid, np.zeros(X.shape), np.zeros(X.shape)

    def stroke(P, w, a, into, edge=0.0):                      # a track along points P, w half width, a strength along it
        n = int(max(2, np.linalg.norm(np.diff(P, axis=0), axis=1).sum() / (0.6 * d)))
        t = np.linspace(0, len(P) - 1, n)
        c = np.stack([np.interp(t, np.arange(len(P)), P[:, i]) for i in (0, 1)], 1)
        a = np.interp(t, np.linspace(0, len(P) - 1, len(a)), a)
        i, j = ((c[:, 0] - x0) / d).astype(int), ((c[:, 1] - y0) / d).astype(int)
        ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
        if not ok.any():
            return
        g = int(w / d) + 8                                    # only the part of the floor round the stroke
        J, I = slice(max(0, j[ok].min() - g), j[ok].max() + g + 1), slice(max(0, i[ok].min() - g), i[ok].max() + g + 1)
        m = np.zeros(X[J, I].shape, np.float32)
        np.maximum.at(m, (j[ok] - J.start, i[ok] - I.start), a[ok].astype(np.float32))
        k = max(1, int(round(w / d)))
        m = nd.maximum_filter(m, footprint=np.hypot(*np.mgrid[-k:k + 1, -k:k + 1]) <= k + 0.2)
        m = nd.gaussian_filter(m, 0.7)
        if edge:                                              # tyres print darker at their shoulders
            m = m * (1 - edge * nd.gaussian_filter((nd.minimum_filter(m, size=max(1, k)) > 0.02).astype(np.float32), 1.0))
        into[J, I] += m * np.clip(0.75 + 0.35 * mid[J, I] + 0.25 * fine[J, I], 0, 1.3)
    for _ in range(11):                                       # turns of robots and trolleys: pairs of arcs
        c, R0, a0, da = np.array([60.0, 0.0]) + r.normal(0, 1.5, 2), r.uniform(0.3, 1.9), r.uniform(0, 6.28), r.uniform(0.5, 2.6)
        t = a0 + np.linspace(0, da, 60)
        for q_ in (0.0, r.choice([0.30, 0.36])):
            w = r.uniform(0.30, 0.75)
            stroke(c + (R0 + q_) * np.stack([np.cos(t), np.sin(t)], 1), r.uniform(0.010, 0.017), w * np.clip(np.interp(np.linspace(0, 1, 9), [0, 0.2, 0.7, 1], [0, 1, 0.7, 0]) + r.normal(0, 0.22, 9), 0, 1), dark, 0.45)
    for _ in range(150):                                      # scuffs of shoes and boxes
        c, a, ln = r.uniform((56, -4), (64, 4.6)), r.uniform(0, 6.28), r.gamma(2, 0.05)
        t = np.linspace(-1, 1, 7)[:, None]
        P = c + t * ln * np.array([np.cos(a), np.sin(a)]) + t ** 2 * r.normal(0, 0.25) * ln * np.array([-np.sin(a), np.cos(a)])
        if r.random() < 0.45:
            stroke(P, r.uniform(0.002, 0.006), r.uniform(0.2, 0.7) * np.array([0, 1, 0.8, 0]), dark)
        else:
            stroke(P * 1.0, 0.0012, r.uniform(0.25, 0.9) * np.array([0, 1, 1, 0]), light)
    for _ in range(9):                                        # drops of oil, dark with a soft rim
        c, R0 = r.uniform((56.5, -3.5), (63.5, 4.3)), r.uniform(0.02, 0.10)
        dark += 0.6 * np.exp(-(np.hypot(X - c[0], Y - c[1]) * (1 + 0.14 * mid) / R0) ** 4)
    for _ in range(4):                                        # splashes of paint
        c = r.uniform((56.5, -2.5), (62.5, 4.4))
        for _ in range(int(r.integers(8, 40))):
            p_, R0 = c + r.normal(0, 0.22, 2), r.gamma(1.5, 0.0035)
            I, J = (slice(max(0, int((a - o) / d) - 12), int((a - o) / d) + 13) for a, o in zip(p_, (x0, y0)))
            paint[J, I] = np.maximum(paint[J, I], np.hypot(X[J, I] - p_[0], Y[J, I] - p_[1]) < R0)
    dark += 0.35 * np.exp(-np.maximum(5.0 - Y, 0) / 0.10) + 0.35 * np.exp(-np.maximum(X - 55.0, 0) / 0.10)      # dirt along the walls
    im = np.stack([0.25 + 0.6 * dark, np.clip(light, 0, 1), nd.gaussian_filter(paint, 0.6)], -1)
    im = np.clip(im + r.uniform(-0.5, 0.5, im.shape) / 255, 0, 1)
    Image.fromarray((im[::-1] * 255 + 0.5).astype(np.uint8)).save(os.path.join(OUT, "shop.png"))
    print("shop", im.shape)


def walls():
    import oldwall
    oldwall.prep()


STEPS = dict(shop=shop, leaves=leafset, setts=setts, street=street, far=far, marks=marks, books=books, park=park, walls=walls, art=art)
if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for n in sys.argv[1:] or STEPS:
        STEPS[n.rstrip("!")]()
