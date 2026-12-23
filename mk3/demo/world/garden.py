"""The park behind the library: what grows on terrain.py's ground. Positions of trees, paths, brook come from quarter.py, what is path, bare
earth or damp shade from assets/derived/park.png (prep.py), so lawn, ground picture and collision shapes always agree.

Lawn: near the way of the film (NEAR) sods of single blades, farther off cheaper clumps; mown short, long where no mower gets: round stems, along
walls and fence, on the banks. It is not one green: dry on the hill, lush at the brook, clover in patches, thin beside the paths. Leaves lie under
the crowns and, blown together, in rows and against edges. Only the long grass and the crowns move (wind.py)."""
import math
import os

import bpy
import numpy as np

import bl
import green
import quarter as Q
import wind
from bl import MATS, MB, plain, unit
from green import _living, blade, frames, outlines, scatter

NEAR = ((52.0, 6.5), (54.3, 9.4), (56.0, 13.0))             # way of the camera in the shot "wide"
R_NEAR, R_MID = 5.0, 12.0
# kind of leaves, seed, height, half width, free stem, thickness; one line per park_tree of quarter.py: old ones, their children beside them
TREES = (("c", 31, 11.5, 3.9, 2.9, 0.185), ("b", 32, 6.8, 2.1, 2.0, 0.120), ("d", 33, 9.2, 3.1, 2.4, 0.170), ("c", 34, 12.5, 4.2, 3.1, 0.190), ("b", 35, 7.4, 2.4, 2.1, 0.135), ("d", 36, 6.2, 2.0, 1.9, 0.110),
         ("c", 37, 10.8, 3.7, 2.7, 0.180), ("b", 38, 8.8, 2.9, 2.3, 0.150), ("c", 39, 12.0, 4.0, 3.0, 0.190), ("b", 40, 7.0, 2.3, 2.0, 0.125), ("d", 41, 10.0, 3.4, 2.5, 0.175))
SEASON = {"b": 0.10, "c": 0.02, "d": 0.42}
# bushes: x, y, height, half width; in front of the garden walls and the fence, out of every way
BUSHES = ((31.2, 4.6, 2.3, 0.85), (31.1, 6.4, 1.7, 0.75), (31.3, 11.9, 2.6, 0.95), (31.2, 13.7, 2.0, 0.80), (31.3, 15.6, 2.9, 1.00), (31.2, 18.4, 1.8, 0.80), (31.2, 20.6, 2.4, 0.85), (31.2, 28.3, 2.2, 0.80), (33.6, 28.8, 2.7, 0.90),
          (36.2, 28.7, 1.9, 0.85), (39.8, 28.8, 2.5, 0.95), (31.2, -4.6, 2.2, 0.80), (31.2, -8.2, 2.6, 0.90))

MATS["lawn_blade"] = _living("acg/Foliage001_2K", 0.470, 0.86, 0.80, trans=0.42, rough=0.48, spec=0.32, under=(0.9, 1.05), turn=(0.40, 0.31, 0.12), start=0.85, normal=0.0, spread=1.6)
MATS["lawn_clover"] = _living("acg/LeafSet024_2K", 0.486, 0.90, 0.42, trans=0.40, rough=0.60, spec=0.25, normal=0.0, start=1.6, spread=1.4)
plain("daisy", (0.72, 0.72, 0.69), 0.6, noise=0.08, scale=200, tintk=0.1)
plain("daisy_eye", (0.60, 0.38, 0.03), 0.7, noise=0.2, scale=300)


# ------------------------------------------------------------------ where what grows
class Field:
    """Picture of the park ground read at places: path, bare earth, damp shade (0 .. 1), and slow random fields."""

    def __init__(self):
        im = bpy.data.images.load(os.path.join(bl.ASSETS, "derived", "park.png"), check_existing=True)
        w, h = im.size
        a = np.empty(w * h * im.channels, np.float32)
        im.pixels.foreach_get(a)
        self.a = a.reshape(h, w, im.channels)[..., :3]                                   # first line = lowest y
        self.waves = {}

    def __call__(self, P):
        h, w, _ = self.a.shape
        q = Q.PARK
        i = np.clip(((P[:, 1] - q["y0"]) / (q["y1"] - q["y0"]) * h).astype(int), 0, h - 1)
        j = np.clip(((P[:, 0] - q["x0"]) / (q["x1"] - q["x0"]) * w).astype(int), 0, w - 1)
        return self.a[i, j].T.astype(float)

    def slow(self, P, length, seed):
        """Smooth random field, mean 0, spread 1; length: size of its patches."""
        if (length, seed) not in self.waves:
            r = np.random.default_rng(seed)
            a = r.uniform(0, 2 * math.pi, 14)
            k = 2 * math.pi / (length * np.exp(r.uniform(-0.5, 0.7, 14)))
            self.waves[length, seed] = np.stack([k * np.cos(a), k * np.sin(a)]), r.uniform(0, 6.28, 14)
        K, p = self.waves[length, seed]
        return np.sin(P[:, :2] @ K + p).sum(1) / math.sqrt(7)


TRUNKS = [(s["pos"][0], s["pos"][1]) for s in Q.solids() if s["name"].startswith("park_tree")]
BOXES = [s for s in Q.solids() if s["name"] in ("bench1", "bench2", "bridge", "culvert", "garden_wall1", "garden_wall2", "garden_wall3", "gate_wall_w", "gate_wall_e")]
SEATS = [s for s in BOXES if s["name"].startswith("bench")]


def free(P, m=0.03):
    """Places that no stem, wall, bench, bridge or slab occupies."""
    q = Q.PARK
    ok = (P[:, 0] > q["x0"] + 0.26 + m) & (P[:, 0] < q["x1"] - 0.14 - m) & (P[:, 1] > q["y0"] + 0.02 + m) & (P[:, 1] < q["y1"] - 0.14 - m)
    for (x, y), t in zip(TRUNKS, TREES):
        ok &= np.hypot(P[:, 0] - x, P[:, 1] - y) > t[5] * 1.25 + m
    for s in BOXES:
        (x, y, _), h = s["pos"], s["size"]
        ok &= (np.abs(P[:, 0] - x) > h[0] + m) | (np.abs(P[:, 1] - y) > h[1] + m)
    return ok


def way(P):
    """Distance from the middle of the nearest gravel path."""
    d = np.full(len(P), 99.0)
    for line, _ in Q.PATHS:
        q = np.array(line, float)
        for a, b in zip(q[:-1], q[1:]):
            w = np.clip((P[:, :2] - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
            d = np.minimum(d, np.linalg.norm(P[:, :2] - a - w[:, None] * (b - a), axis=1))
    return d


def grid(r, step, box=None):
    """One place in every cell of a grid, anywhere in it: even without rows."""
    q = box or (Q.PARK["x0"], Q.PARK["x1"], Q.PARK["y0"], Q.PARK["y1"])
    X, Y = np.meshgrid(np.arange(q[0], q[1], step), np.arange(q[2], q[3], step), indexing="ij")
    P = np.stack([X.ravel(), Y.ravel()], 1)
    return P + r.uniform(0, step, P.shape)


def near(P):
    """Distance from the way of the camera."""
    A = np.array(NEAR)
    d = np.full(len(P), 99.0)
    for a, b in zip(A[:-1], A[1:]):
        w = np.clip((P - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
        d = np.minimum(d, np.linalg.norm(P - a - w[:, None] * (b - a), axis=1))
    return d


def rim_of(P):
    """Distance from walls and fence round the park."""
    q = Q.PARK
    return np.minimum.reduce([P[:, 0] - q["x0"] - 0.24, q["x1"] - 0.12 - P[:, 0], P[:, 1] - q["y0"], q["y1"] - 0.12 - P[:, 1]])


def height(x, y, d=0.10):
    """Height of the drawn ground: terrain.park's sheet of squares of d, between its corners, not the smooth function behind it (up to 20 mm apart
    at the banks)."""
    q = Q.PARK
    u, v = (np.asarray(x, float) - q["x0"]) / d, (np.asarray(y, float) - q["y0"]) / d
    i, j = np.floor(u), np.floor(v)
    z = lambda a, b: Q.park_z(q["x0"] + (i + a) * d, q["y0"] + (j + b) * d)                # noqa: E731
    u, v = u - i, v - j
    return (1 - u) * (1 - v) * z(0, 0) + u * (1 - v) * z(1, 0) + (1 - u) * v * z(0, 1) + u * v * z(1, 1)


def stand(r, P, tilt=0.05, sink=0.006):
    """Places on the ground and upright axes that lean a little with the slope: rotations with any turn about the axis."""
    e = 0.05
    z = height(P[:, 0], P[:, 1])
    n = np.stack([-(height(P[:, 0] + e, P[:, 1]) - z) / e * 0.5, -(height(P[:, 0], P[:, 1] + e) - z) / e * 0.5, np.ones(len(P))], 1)
    n[:, :2] += r.normal(0, tilt, (len(P), 2))
    n = unit(n)
    a = r.uniform(0, 2 * math.pi, len(P))
    x = np.stack([np.cos(a), np.sin(a), np.zeros(len(P))], 1)
    return np.column_stack([P, z - sink]), frames(unit(x - (x * n).sum(1)[:, None] * n), n)


# ------------------------------------------------------------------ libraries
def _library(name, meshes):
    c = bpy.data.collections.new(name)
    c.use_fake_user = True
    for m in meshes:
        c.objects.link(bpy.data.objects.new(m.name, m))
    c["shapes"], c["poses"] = len(meshes), 1
    return c


def sods(name, n, half, count, h, width, seg=3, seed=0):
    """Pieces of mown lawn: blades that rise singly from the ground, lean, bow; cut tips; a few dry ones between them."""
    B = outlines("Foliage001")
    r = np.random.default_rng(800 + seed)
    out = []
    s = np.linspace(0, 1, seg + 1)
    f = np.array([[a, a + seg + 1, a + seg + 2, a + 1] for a in range(seg)])
    for v in range(n):
        k = count
        P = r.normal(0, 0.55, (k, 2)).clip(-1.25, 1.25) * half
        az, H = r.uniform(0, 2 * math.pi, k), np.clip(r.normal((h[0] + h[1]) / 2, (h[1] - h[0]) / 3, k), 0.5 * h[0], 1.35 * h[1])
        lean, bow = np.abs(r.normal(0.10, 0.28, k)), np.abs(r.normal(0.35, 0.40, k))
        an = lean[:, None] + bow[:, None] * s ** 1.4
        d = (H / seg)[:, None]
        rad = np.concatenate([np.zeros((k, 1)), np.cumsum(np.sin((an[:, 1:] + an[:, :-1]) / 2) * d, 1)], 1)
        z = np.concatenate([np.zeros((k, 1)), np.cumsum(np.cos((an[:, 1:] + an[:, :-1]) / 2) * d, 1)], 1)
        C = np.stack([P[:, :1] + rad * np.cos(az)[:, None], P[:, 1:] + rad * np.sin(az)[:, None], z], -1)
        tw = az + r.normal(0, 0.5, k)
        w = (width * r.uniform(0.6, 1.3, k))[:, None] * np.interp(s, [0, 0.5, 1], [0.8, 1.0, 0.0 if v % 3 == 0 else 0.45])
        side = np.stack([-np.sin(tw), np.cos(tw), np.zeros(k)], 1)[:, None] * w[..., None] / 2
        V = np.concatenate([C - side, C + side], 1)                                     # k, 2 (seg + 1), 3
        src = [B[i] for i in r.integers(0, len(B) - 1, k)]
        lo, hi = np.array([q.min(0) for q in src]), np.array([q.max(0) for q in src])
        c, y = (lo + hi)[:, 0] / 2, lo[:, 1:] + (hi - lo)[:, 1:] * (0.15 + 0.7 * s)
        hw = 0.18 * (hi - lo)[:, 0]
        U = np.concatenate([np.stack([np.repeat(q[:, None], seg + 1, 1), y], -1) for q in (c - hw, c + hw)], 1)
        F = (f[None] + (2 * (seg + 1) * np.arange(k))[:, None, None]).reshape(-1, 4)
        t = np.where(r.random(k) < 0.07, r.uniform(1.2, 2.2, k), r.normal(0, 0.45, k).clip(-1, 1))
        b = MB(seed)
        b.raw(V.reshape(-1, 3), F, "lawn_blade", U.reshape(-1, 2), None, np.repeat(t, 2 * (seg + 1)), uvoff=False)
        out.append(b.mesh(f"{name}_{v:02d}"))
    return _library(name, out)


def clover(n=5, half=0.14, count=60, seed=0):
    """White clover: three round leaflets on a thin stalk, all at one height, facing the sky."""
    B = blade("LeafSet024", "down", 0.0, False)
    r = np.random.default_rng(830 + seed)
    out = []
    for v in range(n):
        b = MB(seed)
        for _ in range(count):
            p = np.append(r.normal(0, 0.5, 2).clip(-1.1, 1.1) * half, 0.0)
            q = p + np.array([*r.normal(0, 0.010, 2), r.uniform(0.028, 0.062)])
            b.tube(np.array([p, q]), 0.0006, "heath_green", 3, caps=False)
            up, s, a0, t = unit(np.array([*r.normal(0, 0.25, 2), 1.0])), r.uniform(0.008, 0.014), r.uniform(0, 6.28), float(r.normal(0, 0.6))
            for j in range(3):
                X, Y, rim, uv, T = B[int(r.integers(0, len(B)))]
                a = a0 + 2 * math.pi * j / 3
                d = np.array([math.cos(a), math.sin(a), 0.12])
                d = unit(d - (d @ up) * up)
                sd = np.cross(d, up)
                b.raw(q + s * (1.25 * X[:, None] * sd + Y[:, None] * d + (0.25 * np.abs(X))[:, None] * up), T, "lawn_clover", uv, None, t, uvoff=False)
        out.append(b.mesh(f"clover_{v:02d}"))
    return _library("clover", out)


def daisies(n=3, seed=0):
    r = np.random.default_rng(840 + seed)
    out = []
    for v in range(n):
        b = MB(seed)
        h = r.uniform(0.055, 0.085)
        top = np.array([*r.normal(0, 0.012, 2), h])
        b.tube(np.array([[0, 0, 0], [top[0] * 0.3, top[1] * 0.3, h * 0.6], top]), 0.0007, "heath_green", 3, caps=False)
        up = unit(np.array([*r.normal(0, 0.25, 2), 1.0]))
        e1 = unit(np.cross(up, [1.0, 0, 0]))
        e2 = np.cross(up, e1)
        m = 26
        for i in range(m):
            a = 2 * math.pi * (i + r.uniform(-0.2, 0.2)) / m
            d, s = math.cos(a) * e1 + math.sin(a) * e2, -math.sin(a) * e1 + math.cos(a) * e2
            ln, z = r.uniform(0.0085, 0.0100), r.uniform(0.0, 0.0012) + 0.0006 * (i % 2)
            V = np.array([top + d * 0.0025 - s * 0.0005, top + d * 0.0025 + s * 0.0005, top + d * ln * 0.8 + s * 0.0010 + up * (z + 0.0010), top + d * ln + up * z, top + d * ln * 0.8 - s * 0.0010 + up * (z + 0.0010)])
            b.raw(V, np.array([(0, 1, 2), (0, 2, 4), (2, 3, 4)]), "daisy", None, None, 0.0)
        q = np.array([[math.cos(t) * c, math.sin(t) * c, z] for c, z in ((0.0034, 0.0), (0.0024, 0.0016)) for t in np.linspace(0, 2 * math.pi, 9)[:-1]] + [[0, 0, 0.0021]])
        F = [(i, (i + 1) % 8, 8 + (i + 1) % 8) for i in range(8)] + [(i, 8 + (i + 1) % 8, 8 + i) for i in range(8)] + [(8 + i, 8 + (i + 1) % 8, 16) for i in range(8)]
        b.raw(top + q @ np.stack([e1, e2, up]), np.array(F), "daisy_eye", None, None, 0.0)
        out.append(b.mesh(f"daisy_{v:02d}"))
    return _library("daisies", out)


# ------------------------------------------------------------------ lawn
def _put(coll, name, lib, r, P, shade, size, tilt=0.05, sink=0.006, moving=None):
    if len(P) == 0:
        return 0
    X, R = stand(r, P, tilt, sink)
    Fo = green._still(X, R, r.integers(0, lib["shapes"], len(P)) * lib["poses"], shade, size)
    o = scatter(name, lib, Fo, coll)
    if moving is not None:
        wind.store(o, wind.small(Fo, moving, 900 + len(P) % 97))
    return len(P)


def lawn(coll, F):
    r = np.random.default_rng(810)
    fine, middle, coarse = sods("lawn_sod", 12, 0.105, 130, (0.032, 0.062), 0.0030), sods("lawn_mid", 8, 0.17, 150, (0.033, 0.064), 0.0046, 2, 1), sods("lawn_far", 8, 0.27, 190, (0.034, 0.066), 0.0080, 1, 2)
    n = {}

    def shade(P):                                             # dry on the hill and beside the ways, dark and full in damp shade
        path, bare, damp = F(P)
        hill = np.exp(-((P[:, 0] - Q.HILL["x"]) ** 2 + (P[:, 1] - Q.HILL["y"]) ** 2) / (2 * 3.2 ** 2))
        straw = np.clip(F.slow(P, 1.7, 11) - 0.9, 0, 1.2)     # patches the summer burnt
        return 0.08 + 0.36 * F.slow(P, 2.4, 1) + 0.20 * F.slow(P, 0.5, 2) + 0.34 * hill + 0.60 * bare + 0.55 * straw - 0.55 * damp + r.normal(0, 0.14, len(P))

    def grows(P, full=1.0):
        path, bare, damp = F(P)
        w = np.abs(P[:, 0] - Q.brook_x(P[:, 1]))
        d = np.clip(1 - 1.6 * path, 0, 1) * np.clip(1.08 - 0.95 * bare, 0, 1) * (0.86 + 0.14 * F.slow(P, 0.35, 3).clip(-1, 1)) * (w > 1.02) * (way(P) > 0.55)
        return free(P, 0.05) & (r.random(len(P)) < full * d)

    soft = lambda P: near(P) + r.normal(0, 0.5, len(P))                                    # noqa: E731  no line where one kind ends
    for name, lib, step, d0, d1, s in (("near", fine, 0.105, -9, R_NEAR, (0.85, 1.2)), ("middle", middle, 0.155, R_NEAR, R_MID, (0.85, 1.2)), ("far", coarse, 0.235, R_MID, 99, (0.85, 1.25))):
        P = grid(r, step)
        d = soft(P)
        P = P[(d >= d0) & (d < d1)]
        P = P[grows(P)]
        n[name] = _put(coll, "lawn_" + name, lib, r, P, shade(P), r.uniform(*s, len(P)), 0.06)
    P = grid(r, 0.20)
    P = P[near(P) < 9]
    P = P[grows(P) & (F.slow(P, 0.9, 7) > 1.05)]
    n["clover"] = _put(coll, "lawn_clover", clover(), r, P, r.normal(0, 0.2, len(P)), r.uniform(0.8, 1.2, len(P)))
    P = grid(r, 0.16)
    P = P[near(P) < 9]
    P = P[grows(P, 0.45) & (F.slow(P, 1.3, 8) > 1.0)]
    n["daisies"] = _put(coll, "lawn_daisies", daisies(), r, P, np.zeros(len(P)), r.uniform(0.85, 1.2, len(P)), 0.12)
    # long grass: where no mower gets
    P = grid(r, 0.15)
    w = np.abs(P[:, 0] - Q.brook_x(P[:, 1]))
    stem = np.min([np.hypot(P[:, 0] - x, P[:, 1] - y) - t[5] for (x, y), t in zip(TRUNKS, TREES)], 0)
    seat = np.min([np.maximum(np.abs(P[:, 0] - s["pos"][0]) - s["size"][0], np.abs(P[:, 1] - s["pos"][1]) - s["size"][1]) for s in SEATS], 0)
    want = np.maximum.reduce([0.95 * np.exp(-((w - 1.25) / 0.28) ** 2), 0.8 * np.exp(-(rim_of(P) / 0.35) ** 2), 0.75 * np.exp(-((stem - 0.08) / 0.14) ** 2), 0.7 * (seat < 0.16) * (seat > 0.04)])
    path, bare, damp = F(P)
    P = P[free(P, 0.07) & (w > 0.93) & (path < 0.15) & (way(P) > 1.0) & (r.random(len(P)) < want * (0.75 + 0.35 * F.slow(P, 0.8, 9)))]
    long_ = green.tufts("meadow", 6, (70, 110), (0.15, 0.36), 0.0034, 0.05, 0.30, 11, 0.42)
    n["long"] = _put(coll, "lawn_long", long_, r, P, 0.10 + 0.25 * F.slow(P, 1.5, 4) + r.normal(0, 0.15, len(P)), r.uniform(0.7, 1.2, len(P)), 0.08, 0.008, 0.0)
    P = grid(r, 0.17)
    w = np.abs(P[:, 0] - Q.brook_x(P[:, 1]))
    P = P[(w > 0.62) & (w < 1.05) & free(P, 0.35) & (way(P) > 1.5) & (F.slow(P, 2.6, 10) > 0.55) & (r.random(len(P)) < 0.62)]
    reed = green.tufts("reed", 5, (26, 40), (0.65, 1.25), 0.0105, 0.075, 0.30, 12, 0.16)
    n["reed"] = _put(coll, "lawn_reed", reed, r, P, 0.15 + 0.25 * F.slow(P, 1.1, 5) + r.normal(0, 0.2, len(P)), r.uniform(0.75, 1.15, len(P)), 0.05, 0.03, 0.2)
    print("  garden:", ", ".join(f"{v} {k}" for k, v in n.items()))


# ------------------------------------------------------------------ trees and bushes
def _plant(coll, name, i, x, y, k, seed, top, crown, stem, r0, lib, limbs, steps, turn, wood):
    W, SH, r = green.grow(seed, stem, top, crown, r0, limbs, *steps, big=True, vary=50 + i)
    Fo = green.foliage(W, SH, r, lib, big=True, turn=turn)
    t = bpy.data.objects.new(f"{name}{i}", W.mesh(f"{name}{i}", wood))
    c = scatter(f"{name}{i}_leaves", lib, Fo, coll)
    coll.objects.link(t)
    a = np.linspace(0, 2 * math.pi, 13)[:-1]                  # the foot goes down to the lowest ground round the stem
    loc, yaw = np.array([x, y, float(height(x + 1.3 * r0 * np.cos(a), y + 1.3 * r0 * np.sin(a)).min()) - 0.05]), float(r.uniform(0, 6.28))
    for e in (t, c):
        e.location, e.rotation_euler = loc, (0, 0, yaw)
    wind.store(c, wind.rig(W, Fo, lib["poses"], loc, yaw, 1.0, 19 * green.SPECIES[k]["size"] ** 2 * 0.62, 300 + i, move_wood=False))
    c["wood"] = t.name


def trees(coll):
    lib = {k: green.shoots(k, n=10, leaves=(5, 9), span=(0.20, 0.42), fine=False, side=2, seed=5) for k in "bcd"}
    for i, ((x, y), (k, seed, top, crown, stem, r0)) in enumerate(zip(TRUNKS, TREES)):
        _plant(coll, "garden_tree", i, x, y, k, seed, top, crown, stem, r0, lib[k], 19, (0.24, 0.17), SEASON[k] + (0.10 if i % 3 == 1 else 0.0), (14, 9, 5, 4, 3))
    r = np.random.default_rng(870)
    for i, (x, y, h, w) in enumerate(BUSHES):                 # several stems from one root, bare foot hidden by long grass
        k, a = "bcb"[i % 3], r.uniform(0, 6.28)
        for j in range(3):
            e = a + 2.1 * j + r.normal(0, 0.2)
            _plant(coll, "garden_bush", 3 * i + j, x + 0.42 * w * math.cos(e) * (0.55 if x < 32 else 1.0), y + 0.42 * w * math.sin(e), k, 60 + (3 * i + j) % 7, h * (1.0, 0.82, 0.66)[j], w * (0.72, 0.66, 0.60)[j], 0.05, 0.022,
                   lib[k], 17, (0.17, 0.14), SEASON[k] + 0.12 * (i % 4 == 1), (6, 4, 3, 3, 3))


# ------------------------------------------------------------------ fallen leaves
def leaves(coll, F):
    """Fallen leaves: under the crowns, more on the lee side; blown into rows across the wind and against walls, stems and the edges of the paths."""
    r = np.random.default_rng(850)
    lib = _library("lying_leaves", green.loose_leaves())
    P = grid(r, 0.075)
    wd = np.array(wind.D[:2])
    under = np.zeros(len(P))
    for (x, y), t in zip(TRUNKS, TREES):
        d = np.hypot(P[:, 0] - x - 0.9 * wd[0], P[:, 1] - y - 0.9 * wd[1]) / t[3]
        under += (1.0 if t[0] == "d" else 0.55) * np.exp(-d ** 2 / 0.9) * t[3] / 3.4
    s = P @ wd + 0.35 * F.slow(P, 2.2, 21) + 0.10 * F.slow(P, 0.5, 22)
    row = np.exp(-(((s / 1.15) % 1.0 - 0.5) / 0.13) ** 2) * (F.slow(P, 3.0, 23) > -0.2)
    path, bare, _ = F(P)
    edge = np.exp(-((path - 0.45) / 0.25) ** 2)
    want = (0.05 + 0.42 * under) * (0.45 + 2.2 * row + 1.6 * edge) + 0.45 * np.exp(-rim_of(P) / 0.25) * (0.4 + under)
    want *= np.where(path > 0.6, 0.45, 1.0)
    ok = free(P, 0.05) & (np.abs(P[:, 0] - Q.brook_x(P[:, 1])) > 1.0) & (way(P) > 0.45) & (r.random(len(P)) < want)
    P, path, bare = P[ok], path[ok], bare[ok]
    X, R = stand(r, P, 0.22, 0.0)
    X[:, 2] += np.where((path > 0.4) | (bare > 0.7), 0.006, r.uniform(0.020, 0.045, len(P)))                       # on gravel and earth, or on the blades
    Fo = green._still(X, R, r.integers(0, lib["shapes"], len(P)), np.zeros(len(P)), np.clip(r.lognormal(math.log(0.062), 0.25, len(P)), 0.03, 0.11))
    scatter("garden_leaves", lib, Fo, coll)
    print("  garden:", len(P), "fallen leaves")


def build(coll):
    """Does nothing unless the switch is on (environment GARDEN=1): the park is unfinished and not in the film, see handoff/nature.md."""
    if os.environ.get("GARDEN") != "1":
        print("  garden: switched off (GARDEN=1 puts it in)")
        return
    F = Field()
    trees(coll)
    lawn(coll, F)
    leaves(coll, F)
