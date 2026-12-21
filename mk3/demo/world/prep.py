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
    np.save(f"{OUT}/setts.npy", z.astype(np.float32))
    return [x / 2048 for x in e]


os.makedirs(OUT, exist_ok=True)
L = {n: leaves(n) for n in ("LeafSet027", "LeafSet028", "LeafSet030", "LeafSet024", "LeafSet014")}
L["sett_rows"] = setts()
json.dump(L, open(f"{OUT}/leaves.json", "w"), separators=(",", ":"))
