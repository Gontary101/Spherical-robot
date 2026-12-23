"""Things with a history: printed matter, cloth, parcels with labels, cabinets, bins, the football, and the materials that show their use.

Meshes for units.py (outside dimensions as in shapes.json, +-1 mm): UNITS. Single things: build(coll). Printed matter comes from
props_art.py, made once and read here."""
import json
import math
import os

import bpy
import mathutils
import numpy as np
from mathutils.bvhtree import BVHTree

import bl
import layout as L
import units  # noqa: F401  (materials with the same name below replace those of units.py)
from bl import MATS, MB, Nodes, plain, rx, ry, rz, unit

UP = np.array([0, 0, 1.0])
DER = os.path.join(bl.ASSETS, "derived")
_ART = {}


# ------------------------------------------------------------------ printed matter
def art(name):
    """u0, u1, v0, v1, width / height of a piece of print.png"""
    if not _ART:
        _ART.update(json.load(open(os.path.join(DER, "print.json"))))
    return _ART[name]


def _print(rough, coat=0.0, cut=False, wear=0.0, porous=None):
    def build(m):
        n = Nodes(m)
        t = n.new("ShaderNodeTexImage", {"Vector": n.uv(1.0)}, image=bl.image(os.path.join(DER, "print.png")), extension="EXTEND")
        t.image.alpha_mode = "CHANNEL_PACKED"
        c, r, nn, sp = t.outputs[0], n.ramp(n.noise(14, detail=4), 0.3, 0.7, rough - 0.06, rough + 0.08), None, 0.4
        if wear:
            q = n.ramp(n.noise(60, detail=6, rough=0.7), 0.52, 0.70, 0.0, wear)
            c = n.mix(c, (0.42, 0.38, 0.31), q)
        if porous is not None:
            c, r, nn, sp = n.rain(c, r, nn, porous=porous, k=0.7)
        b = n.bsdf(c, r, 0.0, nn, link=not cut, Coat_Weight=coat, Coat_Roughness=0.12, Specular_IOR_Level=sp)
        if cut:
            n.surface(n.new("ShaderNodeMixShader", {0: n.math("GREATER_THAN", t.outputs[1], 0.45), 1: n.new("ShaderNodeBsdfTransparent"), 2: b}))
    return build


MATS["print"] = _print(0.62)
MATS["print_gloss"] = _print(0.30, 0.35)
MATS["print_cut"] = _print(0.55, cut=True)
MATS["print_worn"] = _print(0.45, cut=True, wear=0.35)
MATS["print_out"] = _print(0.50, cut=True, wear=0.75, porous=0.6)


def sheet(b, o, ax, up, w, name, mat="print", curl=0.0, foot=0.0, wave=0.0, n=(5, 6), phase=0.0):
    """Paper of width w with print `name`; o = lower left corner, ax to the right, up. curl: how far (m) the lower edge stands off, foot: the
    lower corners, wave: unevenness. Returns the height."""
    u0, u1, v0, v1, q = art(name)
    h = w / q
    ax, up = unit(ax), unit(up)
    nn = np.cross(ax, up)
    i, j = np.meshgrid(np.linspace(0, 1, n[0]), np.linspace(0, 1, n[1]), indexing="ij")
    z = curl * (1 - j) ** 2.2 + foot * (1 - j) ** 2 * (2 * i - 1) ** 2 + wave * np.sin(5 * i + phase) * np.cos(4 * j + 2 * phase)
    P = np.asarray(o, float) + (i * w)[..., None] * ax + (j * h)[..., None] * up + z[..., None] * nn
    b.sheet(P, mat, np.stack([u0 + i * (u1 - u0), v0 + j * (v1 - v0)], -1), uvoff=False)
    return h


# ------------------------------------------------------------------ cloth
def coat(b, c, mat, length=1.02, seed=9):
    """Coat hung by its loop on a peg (c: middle of the peg at the wall, wall: plane through c, the room in -x). It falls together: steep shoulders,
    folds that start at the collar and open downwards, one front edge over the other, sleeves before the sides."""
    r = np.random.default_rng(seed)
    c = np.asarray(c, float)
    b.tube([c + (-0.017, -0.016, -0.050), c + (-0.017, -0.0106, -0.012)] + [c + (-0.017, 0.0104 * math.cos(t), 0.0104 * math.sin(t)) for t in np.linspace(math.pi, 0, 9)] + [c + (-0.017, 0.0106, -0.012), c + (-0.017, 0.016, -0.050)], 0.0013, mat, 6)
    c = c - (0, 0, 0.0085 + 0.041)
    n, m = 84, 97
    a = np.linspace(0, 2 * math.pi, m)                        # 0: right side, pi/2: front (room), 3/2 pi: wall
    f = r.uniform(0, 6.28, 12)
    ph = [f[i] + (0.6 + 0.2 * i) * np.sin(a + f[6 + i]) for i in range(4)]
    G = np.zeros((n, m, 3))
    for i, t in enumerate(np.linspace(0, 1, n)):
        z = 0.030 - length * t
        w = np.interp(t, (0, 0.045, 0.10, 0.22, 0.6, 1.0), (0.048, 0.054, 0.082, 0.128, 0.158, 0.190))
        d = np.interp(t, (0, 0.045, 0.10, 0.22, 0.6, 1.0), (0.032, 0.034, 0.044, 0.060, 0.066, 0.074))
        k = np.interp(t, (0, 0.08, 0.3, 1.0), (0.0, 0.08, 0.24, 0.36))
        fold = 1 + k * (0.55 * np.cos(5 * a + ph[0]) + 0.40 * np.cos(9 * a + ph[1] + 0.8 * t) + 0.22 * np.cos(14 * a + ph[2] - 1.1 * t))
        x = d * np.sin(a) * fold + 0.020 * np.cos(3 * a + 5 * t) * k
        y = w * np.sign(np.cos(a)) * np.abs(np.cos(a)) ** 0.85 * (1 + 0.10 * k * np.cos(7 * a + ph[3]))
        lap = np.exp(-((a - 1.42) / 0.05) ** 2) * (t > 0.10) - 0.8 * np.exp(-((a - 1.56) / 0.05) ** 2) * (t > 0.10)            # front edge
        x = x + 0.007 * lap
        sag = 0.05 * (np.abs(np.cos(a)) ** 2) * math.exp(-((t - 0.13) / 0.08) ** 2)
        G[i] = np.stack([x, y + 0.010 * math.sin(3 * t + f[4]), np.full(m, z) - sag + 0.006 * np.sin(4 * a + f[5]) * t], 1)
    G[:, -1] = G[:, 0]
    G[..., 0] = np.maximum(G[..., 0], -0.046 + 0.0) + 0.052   # against the wall
    put = lambda P: P * (-1, -1, 1) + c                       # noqa: E731
    u = np.stack(np.broadcast_arrays((a * 0.19)[None], (np.linspace(0, length, n))[:, None]), -1)
    b.sheet(put(G), mat, u, flip=True, uvoff=False)
    b.sheet(put(np.stack([G[-1], G[-1] * (0.86, 0.94, 1) + (0.004, 0, 0.012), G[-1] * (0.6, 0.8, 1) + (0.01, 0, 0.10)], 0)), mat, flip=True)
    b.sheet(put(np.stack([G[0] * (0.7, 0.75, 1) + (0.015, 0, -0.022), G[0] * (0.92, 0.93, 1) + (0.003, 0, 0.002), G[0]], 0)), mat, flip=True)
    e = np.linspace(-0.42, math.pi + 0.42, 41)                # collar, turned down
    C = np.array([[(0.052 + (0.037 + q[0]) * np.sin(t), (0.056 + q[0]) * np.cos(t), q[1] + 0.010 * np.cos(2 * t) - 0.012 * abs(np.cos(t)) ** 3) for t in e] for q in ((0.000, 0.026), (0.004, 0.036), (0.010, 0.030), (0.019, 0.002), (0.026, -0.036), (0.028, -0.052))])
    b.sheet(put(C), mat, flip=True)
    j = np.linspace(0, 2 * math.pi, 33)
    for s in (-1, 1):                                         # sleeves
        q = np.linspace(0, 1, 60)
        S = np.zeros((60, 33, 3))
        for i, t in enumerate(q):
            w = 0.074 - 0.020 * t
            d = 0.036 - 0.004 * t
            br = 0.12 * (0.5 + 0.5 * math.sin(26 * t + 1.7 * math.sin(6 * t + f[7]) + s)) * math.exp(-((t - 0.48) / 0.22) ** 2)
            fold = 1 + 0.10 * np.cos(3 * j + 6 * t + f[8]) + br * np.cos(2 * j + 9 * t)
            if t > 0.955:
                fold = np.full(33, 1.06)
            g = min(1.0, 0.35 + 6 * t)
            S[i] = np.stack([0.098 + 0.022 * math.sin(math.pi * min(1, 1.3 * t)) + d * np.sin(j) * fold * g, s * (0.088 + 0.052 * min(1, 2.2 * t) + 0.012 * math.sin(4 * t + f[9])) + s * w * np.cos(j) * fold * (0.6 + 0.4 * g), np.full(33, -0.105 - 0.60 * t) - 0.05 * np.cos(j) * (1 - t) ** 2], 1)
        S[:, -1] = S[:, 0]
        b.sheet(put(S), mat, np.stack(np.broadcast_arrays((j * 0.05)[None], (0.6 * q)[:, None]), -1), flip=s > 0)
        b.sheet(put(np.stack([S[-1], S[-1] * 0.7 + S[-1].mean(0) * 0.3 + (0, 0, 0.05)], 0)), mat, flip=s > 0)
        b.sheet(put(np.stack([np.tile(S[0].mean(0) + (0, 0, 0.012), (33, 1)), S[0]], 0)), mat, flip=s > 0)
    for t in (0.20, 0.33, 0.46, 0.59):                        # buttons
        i, k = int(t * (n - 1)), int(np.argmin(np.abs(a - 1.33)))
        p = put(G[i, k])
        b.rev([(0.0115, 0.0), (0.0118, 0.0020), (0.0100, 0.0032), (0.0085, 0.0024), (0.0001, 0.0022)], "horn", 18, c=p - (0.0006, 0, 0), R=ry(-math.pi / 2))


plain("horn", (0.050, 0.032, 0.020), 0.32, noise=0.15, scale=90)


def scarf(b, c, mat, seed=5):
    """Scarf over a peg that sticks 77 mm out of the wall (wall: plane x = 0 behind it, out = -x; c: middle of the peg on the wall). Both ends hang
    beside each other, gathered on the peg, opening downwards."""
    r = np.random.default_rng(seed)
    n, m = 90, 41
    s = np.linspace(-0.62, 0.54, n)                           # along the cloth, 0 on top of the peg
    j = np.linspace(-1, 1, m)
    f = r.uniform(0, 6.28, 8)
    R = 0.0135
    P = np.zeros((n, m, 3))
    for i, t in enumerate(s):
        a = np.clip(t / (R * 1.35), -math.pi / 2, math.pi / 2)
        d = max(0.0, abs(t) - R * 1.35 * math.pi / 2)         # how far below the peg
        g = 1 if t > 0 else -1
        o = d / (d + 0.16)
        th = math.radians(88 - 74 * o ** 1.2)                 # gathered along the peg, then turning flat to the wall
        w = 0.018 + 0.070 * o ** 1.5
        k = 2.5 if g > 0 else 3.0
        fold = (0.010 + 0.007 * o) * np.sin(math.pi * k * j + f[0 if g > 0 else 1] + 0.9 * o) + 0.004 * np.sin(math.pi * 5.3 * j + f[2] + 4 * d)
        fold = fold * min(1.0, d / 0.05) + (0.0025 * np.sin(math.pi * 6 * j + f[3])) * (1 - min(1.0, d / 0.05))
        y0 = g * (R * abs(math.sin(a)) + 0.020 * o + 0.030 * o ** 2) + 0.010 * math.sin(7 * d + f[4]) * o
        z = R * math.cos(a) - 0.0012 - d
        x = 0.033 - 0.002 * o + w * j * math.sin(th) - fold * math.cos(th) * 0.9
        y = y0 + g * fold * math.sin(th) + w * j * math.cos(th) * g
        if abs(t) < R * 2.2:
            z = z + 0.002 * np.cos(math.pi * 3 * j)
        P[i] = np.stack([x, y, z + 0.006 * np.sin(2.5 * j + f[5]) * o], 1)
    P[..., 0] += np.maximum(0.0, 0.006 - P[..., 0].min(1))[:, None]                                       # against the wall, row by row
    Q = P * (-1, -1, 1) + np.asarray(c, float)
    u, v = np.meshgrid(j * 0.13, s, indexing="xy")
    b.sheet(Q, mat, np.stack([u, v], -1), uvoff=False)
    e = np.cross(np.gradient(Q, axis=0), np.gradient(Q, axis=1))
    b.sheet(Q - unit(e) * 0.0022, mat, np.stack([u, v], -1), flip=True, uvoff=False)
    for i, g in ((0, 1), (n - 1, -1)):                        # fringe
        for q in range(0, m - 1):
            p = Q[i, q] * 0.5 + Q[i, q + 1] * 0.5
            b.tube([p, p + (float(r.normal(0, 0.002)), float(r.normal(0, 0.003)), -0.022), p + (float(r.normal(0, 0.003)), float(r.normal(0, 0.006)), -0.052)], [0.0011, 0.0011, 0.0006], mat, 4)


def folded(b, path, width, mat, t=0.011, seed=3, wave=0.008, free=0.30):
    """A blanket folded lengthwise, laid along `path` [(x, z)] with y across, its outer side to the left; the first `free` metres hang. Closed skin."""
    r = np.random.default_rng(seed)
    P = np.asarray(path, float)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    q = np.linspace(0, s[-1], 70)
    C = np.stack([np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])], 1)
    T = unit(np.gradient(C, axis=0))
    N = np.stack([-T[:, 1], T[:, 0]], 1)
    k = np.exp(-0.5 * (np.arange(-6, 7) / 2.6) ** 2)
    N = unit(np.stack([np.convolve(np.pad(N[:, i], 6, "edge"), k / k.sum(), "valid") for i in (0, 1)], 1))
    f = r.uniform(0, 6.28, 6)
    a = np.linspace(0, 2 * math.pi, 45)
    ca, sa = np.cos(a), np.sin(a)
    G = np.zeros((len(q), len(a), 3))
    for i in range(len(q)):
        hang = np.clip(1 - q[i] / free, 0, 1)
        end = min(1.0, min(q[i], s[-1] - q[i]) / (0.6 * t)) ** 0.5
        y = width / 2 * np.sign(ca) * np.abs(ca) ** 0.35 * (1 - 0.05 * hang * (1 + math.sin(4 * hang)))
        th = t / 2 * np.sign(sa) * np.abs(sa) ** 0.7 * max(0.12, end)
        o = wave * hang * (np.sin(17 * y + f[0]) + 0.6 * np.sin(31 * y + f[1] + 2 * hang)) + 0.0014 * (1 + np.sin(23 * y + 9 * q[i] + f[2])) + 0.0010 * (1 + np.sin(41 * q[i] + f[3] + 5 * y))
        o = o + th + t / 2 + 0.001
        G[i, :, 0], G[i, :, 1], G[i, :, 2] = C[i, 0] + o * N[i, 0], y + 0.004 * np.sin(6 * q[i] + f[4]), C[i, 1] + o * N[i, 1]
    b.sheet(G, mat, np.stack(np.broadcast_arrays(q[:, None], (ca * width / 2 + (sa > 0) * width)[None]), -1))
    for i in (0, -1):
        c = G[i].mean(0)
        b.sheet(np.stack([np.tile(c, (len(a), 1)), G[i]], 1), mat, flip=i == 0)


def cushion(b, w, mat, t=0.030, seed=4):
    """Flat seat cushion that has been sat on: 4 tufts, a welt round the edge, underside at z = 0."""
    r = np.random.default_rng(seed)
    q = np.linspace(-1, 1, 41)
    x, y = np.meshgrid(np.sign(q) * np.abs(q) ** 0.8, np.sign(q) * np.abs(q) ** 0.8, indexing="ij")
    e = (np.clip(1 - np.abs(x) ** 5, 0, 1) * np.clip(1 - np.abs(y) ** 5, 0, 1)) ** 0.45
    h = t * e * (0.88 + 0.06 * np.sin(2.3 * x + 1) * np.cos(1.9 * y) - 0.16 * np.exp(-((x + 0.1) ** 2 + y ** 2) / 0.28))
    tufts = ((-0.42, -0.42), (0.42, -0.42), (-0.42, 0.42), (0.42, 0.42))
    for a, c in tufts:
        d = np.hypot(x - a, y - c)
        h -= t * (0.42 * np.exp(-(d / 0.09) ** 2) + 0.12 * np.exp(-(d / 0.28) ** 2))
    k = 1 - 0.035 * np.abs(x * y) ** 6
    X, Y = x * w / 2 * k, y * w / 2 * k * 0.98
    b.sheet(np.stack([X, Y, 0.0055 + np.maximum(h - 0.004, 0.0) + r.normal(0, 0.0001, h.shape)], -1), mat)
    b.sheet(np.stack([X, Y, 0.0006 + 0.004 * (1 - e)], -1), mat, flip=True)
    ring = [(X[i, 0], Y[i, 0]) for i in range(41)] + [(X[-1, i], Y[-1, i]) for i in range(1, 41)] + [(X[i, -1], Y[i, -1]) for i in range(39, -1, -1)] + [(X[0, i], Y[0, i]) for i in range(39, 0, -1)]
    b.tube([(a, c, 0.0050) for a, c in ring], 0.0032, mat, 8, closed=True)
    for a, c in tufts:
        b.rev([(0.0065, 0.0), (0.0060, 0.0016), (0.0030, 0.0028), (0.0001, 0.0030)], "sign_white", 12, c=(a * w / 2, c * w / 2 * 0.98, 0.0050 + max(0.0, t * 0.42 - 0.004)))


def _wool(col, fuzz=0.35, scale=900, stripe=None):
    def build(m):
        n = Nodes(m)
        p = n.objpos()
        q = n.noise(scale, p, 3, 0.7)
        c = n.hsv((*col, 1.0), v=n.math("ADD", n.ramp(q, 0.25, 0.75, 0.72, 1.22), n.ramp(n.noise(9, p, 5), 0.3, 0.7, -0.07, 0.07)))
        if stripe:
            s = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
            k = n.math("GREATER_THAN", n.math("SINE", n.math("MULTIPLY", s.outputs[1], 2 * math.pi / 0.11)), 0.55)
            c = n.mix(c, stripe, n.math("MULTIPLY", k, 0.85))
        n.bsdf(c, 0.95, 0.0, n.bump(q, 0.0009, 0.7), Specular_IOR_Level=0.15, Sheen_Weight=fuzz, Sheen_Roughness=0.45)
    return build


def _clear(tint, refl=0.6):
    """Closed thin walls of glass or acrylic without refraction. bl.pane is for single sheets: seen from inside, its Fresnel node reflects totally above
    42 degrees and a closed wall goes black."""
    def build(m):
        n = Nodes(m)
        back = n.new("ShaderNodeNewGeometry").outputs["Backfacing"]
        f = n.new("ShaderNodeFresnel", {"IOR": n.math("ADD", 1.5, n.math("MULTIPLY", back, 1 / 1.5 - 1.5))})
        f = n.math("MULTIPLY", n.math("MULTIPLY", f, refl), n.math("SUBTRACT", 1.0, n.new("ShaderNodeLightPath").outputs["Is Shadow Ray"]), clamp=True)
        n.surface(n.new("ShaderNodeMixShader", {0: f, 1: n.new("ShaderNodeBsdfTransparent", {0: (*tint, 1.0)}), 2: n.new("ShaderNodeBsdfGlossy", {"Color": (1, 1, 1, 1), "Roughness": 0.03})}))
    return build


MATS["tumbler"] = _clear((0.955, 0.975, 0.97), 0.8)
MATS["acrylic"] = _clear((0.97, 0.98, 0.98))
MATS["wool_coat"] = _wool((0.046, 0.050, 0.040))
MATS["wool_scarf"] = _wool((0.42, 0.20, 0.045), 0.5, 700, (0.10, 0.045, 0.030))
MATS["fleece"] = _wool((0.24, 0.045, 0.035), 0.6, 1100)
MATS["cushion"] = _wool((0.36, 0.33, 0.27), 0.2, 1300)


# ------------------------------------------------------------------ parcels
def _board(n, k, vec):
    """Cardboard that has travelled: soft grey edges, rubbed strokes, a corner that stood in the wet."""
    p = n.objpos()
    rub = n.math("MULTIPLY", n.ramp(n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Rotation": (0.4, 0.2, 0.6), "Scale": (9, 90, 30)}).outputs[0], 3), 0.60, 0.72), n.ramp(n.noise(5, p, 3), 0.42, 0.62))
    c = n.mix(k["color"], (0.50, 0.41, 0.29), n.math("MULTIPLY", rub, 0.5))
    edge = n.ramp(n.attr("tint"), 0.4, 1.0)
    c = n.mix(c, (0.52, 0.43, 0.32), n.math("MULTIPLY", edge, 0.55))
    soil = n.ramp(n.noise(11, p, 7, 0.7), 0.52, 0.78)
    k["color"] = n.mix(c, n.mix(c, (0.55, 0.47, 0.38), 1.0, "MULTIPLY"), n.math("MULTIPLY", soil, 0.65))
    k["normal"] = n.bump(n.math("ADD", n.noise(26, p, 4), n.math("MULTIPLY", rub, 0.15)), 0.0012, 0.5, k["normal"])


bl.pbr("cardboard", "acg/Cardboard002_1K", 0.42, val=0.70, sat=0.80, macro=0.05, nstr=0.45, spec=0.3, extra=_board, tintk=0.0)


def _tape(m):
    n = Nodes(m)
    p = n.objpos()
    a = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Scale": (260, 22, 60)}).outputs[0], 3)
    c = n.mix((0.40, 0.255, 0.115, 1.0), (0.52, 0.36, 0.19), n.ramp(a, 0.45, 0.65, 0.0, 0.7))              # air under it
    n.bsdf(c, n.ramp(a, 0.4, 0.7, 0.16, 0.34), 0.0, n.bump(a, 0.0006, 0.4), Coat_Weight=0.4)


MATS["tape"] = _tape


def carton(w=0.34, d=0.47, h=0.34, name="carton", seed=1, ship=0, marks=True):
    """Parcel: soft edges, dented corners, faces that bulge by a few millimetres inwards, flaps with a slit, tape with torn ends, label."""
    r = np.random.default_rng(seed)
    b = MB(seed)
    H = np.array([w / 2, d / 2, h / 2])
    dents = [(np.array([r.choice([-1, 1]) * H[0], r.choice([-1, 1]) * H[1], r.choice([-1, 1]) * H[2]]), r.uniform(0.012, 0.030), r.uniform(0.003, 0.010)) for _ in range(4)]
    dents += [(np.array([r.choice([-1, 1]) * H[0], r.uniform(-0.8, 0.8) * H[1], r.uniform(-0.7, 0.8) * H[2]]), r.uniform(0.015, 0.035), r.uniform(0.0015, 0.004)) for _ in range(3)]
    ph = r.uniform(0, 6.28, 6)

    def shape(q):
        """points on the ideal box -> on the used one"""
        q = np.array(q, float)
        s = q.shape
        q = q.reshape(-1, 3)
        rr = 0.0032                                            # corners of bent board
        c = np.clip(q, -(H - rr), H - rr)
        e = q - c
        ln = np.linalg.norm(e, axis=1, keepdims=True)
        q = c + e / np.maximum(ln, 1e-9) * np.minimum(ln, rr)
        for ax in range(2):                                   # walls give way between the edges
            a = 1 - ax
            f = np.cos(q[:, a] / H[a] * math.pi / 2).clip(0) * np.cos((q[:, 2] / H[2]) * math.pi / 2).clip(0)
            q[:, ax] -= np.sign(q[:, ax]) * (np.abs(q[:, ax]) > H[ax] - 0.006) * f * (0.0035 + 0.0015 * np.sin(9 * q[:, a] + ph[ax]))
        for p, R, k in dents:
            g = np.exp(-(np.linalg.norm(q - p, axis=1) / R) ** 2)
            q -= g[:, None] * k * np.sign(p) * (np.abs(p) > H - 1e-6) * (1, 1, 0.25)
        return np.concatenate([q[:, :2], np.maximum(q[:, 2:] + H[2], 0.0)], 1).reshape(s)

    def face(ax, sg, a0=-1.0, a1=1.0, n=(26, 26), lift=0.0, m="cardboard"):
        a, c = [(1, 2), (0, 2), (0, 1)][ax]
        g = lambda k: np.concatenate([[-1, -1 + 0.004 / H[k]], np.linspace(-1 + 0.012 / H[k], 1 - 0.012 / H[k], n[0]), [1 - 0.004 / H[k], 1]])                 # noqa: E731
        u, v = g(a), g(c)
        u = np.unique(np.clip(u, a0, a1))
        U, V = np.meshgrid(u, v, indexing="ij")
        P = np.zeros(U.shape + (3,))
        P[..., ax], P[..., a], P[..., c] = sg * (H[ax] + lift), U * H[a], V * H[c]
        P = shape(P)
        flip = (np.cross(*(np.eye(3)[[a, c]])) * sg)[ax] < 0
        e = np.maximum(np.abs(U), np.abs(V))
        near = np.minimum((1 - np.abs(U)) * H[a], (1 - np.abs(V)) * H[c])
        del e
        b.sheet(P, m, np.stack([V * H[c], U * H[a]], -1) if ax < 2 else np.stack([U * H[0], V * H[1]], -1), flip=flip, tint=np.exp(-near / 0.004).ravel(), uvoff=(float(r.uniform(0, 3)), float(r.uniform(0, 3))))
    for ax in (0, 1):
        for sg in (-1, 1):
            face(ax, sg)
    face(2, -1)
    for a0, a1 in ((-1.0, -0.006), (0.006, 1.0)):             # flaps
        face(2, 1, a0, a1)
    b.quad(shape(np.array([(-0.002, -H[1], H[2] - 0.004), (0.002, -H[1], H[2] - 0.004), (0.002, H[1], H[2] - 0.004), (-0.002, H[1], H[2] - 0.004)])), "ink")

    def strip(P0, side, half, m, k=1.0):                       # tape along a line on the surface
        P0, side = np.asarray(P0, float), np.asarray(side, float)
        G = np.stack([shape(P0 + s * half * side) for s in np.linspace(-1, 1, 5)], 1)
        N = np.gradient(G, axis=0)
        W = np.gradient(G, axis=1)
        nn = unit(np.cross(W, N))
        o = nn * np.sign(np.einsum("ijk,ijk->ij", nn, G - np.array([0, 0, H[2]])))[..., None]
        b.sheet(G + 0.0004 * k * o, m, flip=bool(np.einsum("ijk,ijk->", unit(np.cross(N, W)), o) < 0))
    e = np.array([0.0, 0.0008, 0.0016, 0.0024, 0.0032, 0.0045])                                         # round the edge in small steps
    y = np.concatenate([-H[1] + e, np.linspace(-H[1] + 0.012, H[1] - 0.012, 38), H[1] - e[::-1]])
    low = r.uniform(0.045, 0.085, 2)
    line = [(0.004, -H[1], z) for z in np.concatenate([np.linspace(H[2] - low[0], H[2] - 0.008, 7), H[2] - e[:0:-1]])] + [(0.004, q, H[2]) for q in y] + [(0.004, H[1], z) for z in np.concatenate([H[2] - e[1:], np.linspace(H[2] - 0.008, H[2] - low[1], 7)])]
    strip(line, (1, 0, 0), 0.025, "tape")
    if h > 0.25:                                               # second strip, set on again at an angle
        q = np.linspace(-0.55, 0.62, 24)
        strip([(q0 * H[0] * 1.6 * 0.6, H[1] * (0.55 + 0.12 * q0), H[2]) for q0 in q], unit(np.array([-0.2, 1, 0])), 0.025, "tape", 2.2)

    def stick(name, ax, sg, a, z, wid, m="print"):             # a printed piece on a side wall
        u0, u1, v0, v1, q = art(name)
        hh = wid / q
        i, j = np.meshgrid(np.linspace(0, 1, 9), np.linspace(0, 1, 7), indexing="ij")
        t = (1 if ax == 0 else -1) * sg
        P = np.zeros(i.shape + (3,))
        P[..., ax], P[..., 1 - ax], P[..., 2] = sg * H[ax], t * (a + (i - 0.5) * wid), z + (j - 0.5) * hh - H[2]
        P = shape(P)
        P[..., ax] += sg * 0.0006
        b.sheet(P, m, np.stack([u0 + i * (u1 - u0), v0 + j * (v1 - v0)], -1), uvoff=False)
    lw = min(0.150, 1.2 * h * 0.62)
    stick(f"ship_{ship}", 0, 1, 0.03, h * 0.55, lw)
    stick(f"ship_{(ship + 1) % 3}", 1, -1, -0.02, h * 0.52, lw * 0.9)
    if not marks:                                             # the small one: label of another firm on the long side
        stick(f"ship_{(ship + 2) % 3}", 1, 1, 0.03, h * 0.52, lw * 0.9)
    if marks:
        stick("carton_marks", 1, 1, 0.02, h * 0.60, 0.15, "print_cut")
        stick("carton_marks", 0, -1, -0.06, h * 0.60, 0.15, "print_cut")
        stick(f"ship_{ship}", 0, -1, 0.10, h * 0.45, lw)
    o = b.obj(name, bpy.context.scene.collection)
    return o


def parcel():
    return carton(0.30, 0.40, 0.18, "parcel", 5, 1, False)


# ------------------------------------------------------------------ paint that has been outside for years
class Refit(Nodes):
    """Works on the node tree of an imported model: colour, roughness and normal of its shader are taken up and handed back."""

    def __init__(self, m):
        self.t, self.c = m.node_tree, {}
        self.p = next(q for q in self.t.nodes if q.type == "BSDF_PRINCIPLED")

    def take(self, name):
        s = self.p.inputs[name]
        if s.is_linked:
            return s.links[0].from_socket
        return tuple(s.default_value) if s.type == "RGBA" else (None if s.type == "VECTOR" else s.default_value)

    def give(self, **k):
        for a, v in k.items():
            s = self.p.inputs[a.replace("_", " ")]
            for q in list(s.links):
                self.t.links.remove(q)
            self.put(s, v)


def scratches(n, p, seed=0.0, share=0.0, long=(60.0, 4.0), turns=((0.2, 0.1, 0.5), (1.1, 0.5, 2.0), (2.1, 1.0, 1.2))):
    """0..1: thin strokes in three directions, in groups; share moves the threshold (0.02 = more of them)."""
    out = None
    for i, t in enumerate(turns):
        q = n.new("ShaderNodeMapping", {"Vector": p, "Rotation": t, "Location": (seed + 3.1 * i, seed, 0), "Scale": (long[1], long[0] * 3, long[0] * 3)}).outputs[0]
        s = n.ramp(n.noise(1.0, q, 2, 0.6), 0.690 - share, 0.715 - share)
        out = s if out is None else n.math("MAXIMUM", out, s)
    return n.math("MULTIPLY", out, n.ramp(n.noise(6.5, p, 3), 0.44, 0.58))


def _paint(col, rough, chip, rust=0.5, scr=0.0, foot=None, chips=0.0, dust=0.3, extra=None, ash=False):
    """Powder coat on steel: bleached, scratched to the zinc, chipped with rust running from the chips, dusty where nothing rubs it, soiled at the foot."""
    def build(m):
        n = Nodes(m)
        p = n.objpos()
        c = n.hsv((*col, 1.0), v=n.math("ADD", n.ramp(n.noise(3.0, p, 6, 0.65), 0.3, 0.7, 0.85, 1.22), 0.0))
        r = n.ramp(n.noise(18, p, 5), 0.3, 0.7, rough - 0.08, rough + 0.14)
        s = scratches(n, p, 1.7, scr)
        c = n.mix(c, chip, n.math("MULTIPLY", s, 0.72))
        k = n.ramp(n.noise(34, p, 9, 0.72), 0.655 - chips, 0.675 - chips)
        halo = n.ramp(n.noise(34, p, 9, 0.72), 0.60 - chips, 0.67 - chips)
        c = n.mix(c, (0.17, 0.068, 0.026), n.math("MULTIPLY", halo, 0.55 * rust))
        c = n.mix(c, n.mix((0.110, 0.045, 0.020), (0.20, 0.085, 0.032), n.noise(160, p, 4)), n.math("MULTIPLY", k, 0.4 + 0.6 * rust))
        if dust:
            up = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["Normal"]}).outputs[2]
            f = n.math("MULTIPLY", n.ramp(n.noise(7, p, 7, 0.7), 0.35, 0.75, 0.25, 1.0), n.ramp(up, -0.2, 0.9, 0.35 * dust, dust))
            c = n.mix(c, (0.24, 0.21, 0.17), f)
            r = n.math("ADD", r, n.math("MULTIPLY", f, 0.5), clamp=True)
        if ash:                                               # cigarettes put out on the hood
            z = n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[2]
            v = n.new("ShaderNodeTexVoronoi", {"Vector": p, "Scale": 46.0})
            g = n.math("MULTIPLY", n.math("GREATER_THAN", n.new("ShaderNodeSeparateColor", {0: v.outputs["Color"]}).outputs[0], 0.72), n.ramp(v.outputs["Distance"], 0.42, 0.10))
            g = n.math("MULTIPLY", g, n.math("GREATER_THAN", z, 0.835))
            c = n.mix(c, (0.015, 0.014, 0.013), n.math("MULTIPLY", g, 0.8))
        if extra:
            c, r = extra(n, c, r, p)
        if foot is not None:
            c = n.dirt(c, foot, 1.0)
        nn = n.bump(n.math("ADD", n.math("MULTIPLY", n.noise(420, p, 2), 0.10), n.math("MULTIPLY", n.math("ADD", k, s), -0.5)), 0.0006, 0.7)
        c, r, nn, sp = n.rain(c, r, nn, porous=0.0, foot=foot)
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    return build


MATS["green_paint"] = _paint((0.026, 0.047, 0.040), 0.42, (0.30, 0.31, 0.30), 0.6, 0.012, None, 0.0, 0.30, ash=True)


def oattr(n, name):
    """Custom property of the object (o[name] = value) as a number."""
    a = n.new("ShaderNodeAttribute")
    a.attribute_type, a.attribute_name = "OBJECT", name
    return a.outputs["Fac"]


def _post(film):
    """Bollard, powder coated. o["wear"] 0..1 and o["seed"] make each one different. Cars touch it from the street (-x) at 0.35 to 0.60 m above the
    carriageway: short scrapes, a little slanting, down to grey primer and rust, with a flat dent; rust and dirt run from the band and the cap."""
    def build(m):
        n = Nodes(m)
        wear, seed = oattr(n, "wear"), oattr(n, "seed")
        q = n.new("ShaderNodeVectorMath", {0: n.pos(), 1: n.new("ShaderNodeObjectInfo").outputs["Location"]}, operation="SUBTRACT").outputs[0]
        s = n.new("ShaderNodeSeparateXYZ", {0: q})
        z = s.outputs[2]
        ang = n.math("ARCTAN2", s.outputs[1], n.math("MULTIPLY", s.outputs[0], -1.0))                    # 0 = towards the street
        u = n.math("MULTIPLY", ang, L.BOLLARD["r"])
        at = lambda x, y, k: n.new("ShaderNodeCombineXYZ", {0: x, 1: y, 2: n.math("ADD", n.math("MULTIPLY", seed, 3.7), k)}).outputs[0]      # noqa: E731
        p = at(u, z, 0.0)
        body = (0.026, 0.030, 0.031, 1.0) if not film else (0.60, 0.60, 0.57, 1.0)
        c = n.hsv(body, v=n.math("ADD", n.ramp(n.noise(3.0, p, 6, 0.65), 0.3, 0.7, 0.85, 1.20), 0.0))
        r = n.ramp(n.noise(18, p, 5), 0.3, 0.7, 0.36, 0.56)
        # scrapes: two places per post, strokes 2 to 8 cm long
        hit, dent = None, None
        for i, (zz, ln) in enumerate(((0.33, 0.052), (0.24, 0.034))):
            f = n.math("FRACT", n.math("MULTIPLY", n.math("ADD", seed, i * 0.37), 7.13))
            g = n.math("FRACT", n.math("MULTIPLY", n.math("ADD", seed, i * 0.61), 3.71))
            du = n.math("SUBTRACT", u, n.ramp(f, 0, 1, -0.040, 0.040))
            dz = n.math("SUBTRACT", n.math("SUBTRACT", z, n.ramp(g, 0, 1, zz - 0.06, zz + 0.09)), n.math("MULTIPLY", du, n.ramp(f, 0, 1, -0.30, 0.22)))
            d = n.math("SQRT", n.math("ADD", n.math("POWER", n.math("DIVIDE", du, ln), 2.0), n.math("POWER", n.math("DIVIDE", dz, 0.030), 2.0)))
            st = n.noise(1.0, at(n.math("MULTIPLY", du, 16.0), n.math("MULTIPLY", dz, 150.0), 5.0 * i), 4, 0.62)
            h = n.ramp(n.math("SUBTRACT", st, n.math("MULTIPLY", d, 0.15)), 0.475, 0.500)
            on = n.math("GREATER_THAN", wear, 0.25 + 0.35 * i)
            h, e = n.math("MULTIPLY", h, on), n.math("MULTIPLY", n.ramp(d, 1.3, 0.0), on)
            hit = h if hit is None else n.math("MAXIMUM", hit, h)
            dent = e if dent is None else n.math("MAXIMUM", dent, e)
        fine = n.noise(1.0, at(n.math("MULTIPLY", u, 60.0), n.math("MULTIPLY", z, 420.0), 9.0), 3, 0.6)
        core = n.math("MULTIPLY", hit, n.ramp(n.math("ADD", fine, n.math("MULTIPLY", dent, 0.10)), 0.48, 0.58))
        c = n.mix(c, n.hsv((0.165, 0.160, 0.150, 1.0), v=n.ramp(fine, 0.3, 0.7, 0.70, 1.25)), n.math("MULTIPLY", hit, 0.85))
        c = n.mix(c, n.mix((0.085, 0.036, 0.017), (0.150, 0.064, 0.027), n.noise(190, p, 4)), n.math("MULTIPLY", core, 0.92))
        # single chips with a rusty rim, more of them low down
        q = n.noise(36, p, 9, 0.72)
        lim = n.math("ADD", n.math("SUBTRACT", 0.745, n.math("MULTIPLY", wear, 0.060)), n.ramp(z, 0.05, 0.5, 0.0, 0.03))
        chip, halo = n.math("GREATER_THAN", q, lim), n.ramp(n.math("SUBTRACT", q, lim), -0.035, 0.0)
        c = n.mix(c, (0.120, 0.050, 0.022), n.math("MULTIPLY", n.math("MAXIMUM", chip, n.math("MULTIPLY", halo, 0.40)), 0.85))
        # what the rain takes down: from the lower edge of the band, from the cap, from the scrapes
        t = n.noise(1.0, at(n.math("MULTIPLY", u, 70.0), n.math("MULTIPLY", z, 2.4), 20.0), 4, 0.6)
        for z0, ln, k, tone in ((0.703, 0.34, 0.75, (0.105, 0.052, 0.028)), (0.872, 0.10, 0.8, (0.090, 0.050, 0.030)), (0.30, 0.22, 0.45, (0.095, 0.046, 0.024))):
            low = n.math("MULTIPLY", n.ramp(z, z0 - ln, z0 - 0.004), n.math("LESS_THAN", z, z0))
            run = n.ramp(n.math("ADD", t, n.math("MULTIPLY", low, 0.13)), 0.655, 0.740)
            c = n.mix(c, tone, n.math("MULTIPLY", n.math("MULTIPLY", run, low), n.math("MULTIPLY", n.math("ADD", wear, 0.25), k), clamp=True))
        # dust everywhere it is not touched, splash and dogs at the foot, hands at the cap
        dust = n.ramp(n.noise(6, p, 7, 0.7), 0.35, 0.75, 0.02, 0.15)
        c = n.mix(c, (0.200, 0.178, 0.148), dust)
        foot = n.ramp(n.math("ADD", z, n.ramp(n.noise(7.0, p, 8, 0.7), 0.3, 0.7, -0.09, 0.09)), 0.15, -0.02, 0.0, 0.62)
        spots = n.math("MULTIPLY", n.ramp(n.noise(150, p, 2), 0.600, 0.650), n.ramp(z, 0.42, 0.0, 0.0, 0.9))
        c = n.mix(c, (0.205, 0.170, 0.125), n.math("MAXIMUM", n.math("MULTIPLY", foot, 0.75), n.math("MULTIPLY", spots, 0.6)))
        if film:                                              # grey film, streaks, a scratched edge
            g = n.math("ADD", n.math("MULTIPLY", n.ramp(t, 0.42, 0.66), 0.40), n.ramp(n.noise(22, p, 8, 0.72), 0.42, 0.72, 0.06, 0.42), clamp=True)
            c = n.mix(c, (0.185, 0.160, 0.125), g)
            c = n.mix(c, (0.040, 0.040, 0.040), n.math("MULTIPLY", n.ramp(n.noise(48, p, 8, 0.74), 0.60, 0.63), n.math("MULTIPLY", wear, 0.9)))
        hand = n.math("MULTIPLY", n.ramp(z, 0.875, 0.91), n.ramp(n.noise(12, p, 4), 0.35, 0.6))
        c = n.mix(c, n.hsv(c, s=0.8, v=0.6), hand)
        r = n.math("ADD", n.math("ADD", r, n.math("MULTIPLY", dust, 0.6)), n.math("SUBTRACT", n.math("MULTIPLY", hit, 0.15), n.math("MULTIPLY", hand, 0.15)), clamp=True)
        nn = n.bump(n.math("ADD", n.math("MULTIPLY", dent, -4.0), n.math("SUBTRACT", n.math("MULTIPLY", n.noise(420, p, 2), 0.10), n.math("MULTIPLY", n.math("MAXIMUM", hit, chip), 0.5))), 0.0006, 1.0)
        c, r, nn, sp = n.rain(c, r, nn, porous=0.0, foot=L.Z1)
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    return build


MATS["bollard"], MATS["post_film"] = _post(False), _post(True)


def _cone(col, sheet_=False):
    def build(m):
        n = Nodes(m)
        z = n.new("ShaderNodeSeparateXYZ", {0: n.objpos()}).outputs[2]
        own = n.new("ShaderNodeObjectInfo").outputs["Random"]     # every cone has met other wheels
        p = n.new("ShaderNodeVectorMath", {0: n.objpos(), 1: n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", own, 31.0), 1: n.math("MULTIPLY", own, 17.0)}).outputs[0]}).outputs[0]
        c = n.hsv((*col, 1.0), s=n.ramp(n.noise(5, p, 4), 0.3, 0.7, 0.80, 1.0), v=n.ramp(n.noise(4, p, 5), 0.3, 0.7, 0.82, 1.06))
        if sheet_:                                            # honeycomb of the reflecting film
            v = n.new("ShaderNodeTexVoronoi", {"Vector": n.new("ShaderNodeMapping", {"Vector": p, "Scale": (1, 1, 1)}).outputs[0], "Scale": 260.0}, feature="DISTANCE_TO_EDGE").outputs["Distance"]
            c = n.mix(c, (0.42, 0.43, 0.43), n.ramp(v, 0.09, 0.03, 0.0, 0.5))
        s = scratches(n, p, 0.4, 0.020, (45.0, 7.0))
        c = n.mix(c, (0.055, 0.048, 0.042), n.math("MULTIPLY", s, 0.62))
        tyre = n.math("MULTIPLY", n.ramp(n.noise(6.0, p, 6, 0.65), 0.52, 0.66), n.ramp(z, 0.22, 0.02, 0.25, 1.0))
        c = n.mix(c, (0.045, 0.038, 0.033), n.math("MULTIPLY", tyre, 0.60))
        grey = n.ramp(n.noise(15, p, 8, 0.72), 0.38, 0.80)
        c = n.mix(c, (0.25, 0.20, 0.155), n.math("MULTIPLY", grey, n.ramp(z, 0.45, 0.0, 0.28, 0.72)))
        r = n.ramp(n.math("ADD", grey, tyre), 0.0, 1.0, 0.36 if sheet_ else 0.46, 0.78)
        nn = n.bump(n.math("ADD", n.math("MULTIPLY", n.noise(260, p, 3), 0.25), n.math("MULTIPLY", s, -0.6)), 0.0007, 0.6)
        c, r, nn, sp = n.rain(c, r, nn, porous=0.1, k=0.8)
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    return build


MATS["cone_orange"], MATS["cone_white"] = _cone((0.72, 0.105, 0.018)), _cone((0.70, 0.69, 0.66), True)


# ------------------------------------------------------------------ cabinets of the telephone and power company
def _grp(tone):
    """Glass fibre resin, twenty years old: chalky, fibres at the edges, black tears from the roof, algae at the foot, grey hands round the lock."""
    def build(m):
        n = Nodes(m)
        p = n.objpos()
        s = n.new("ShaderNodeSeparateXYZ", {0: p})
        z = s.outputs[2]
        c = n.hsv((*tone, 1.0), v=n.math("ADD", n.ramp(n.noise(2.2, p, 7, 0.65), 0.3, 0.7, 0.84, 1.10), 0.0))
        c = n.mix(c, (0.36, 0.33, 0.255), n.ramp(n.noise(4.5, p, 7, 0.7), 0.50, 0.78, 0.0, 0.50))
        t = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Scale": (55.0, 55.0, 2.0)}).outputs[0], 5, 0.62)
        tear = n.math("MULTIPLY", n.ramp(t, 0.52, 0.70), n.ramp(z, 0.30, 1.0, 0.15, 0.85))
        c = n.mix(c, (0.085, 0.080, 0.070), n.math("MULTIPLY", tear, 0.62))
        x = n.math("MULTIPLY", scratches(n, p, 2.2, 0.014), 0.7)
        c = n.mix(c, (0.62, 0.61, 0.57), x)
        alg = n.math("MULTIPLY", n.ramp(z, 0.42, 0.12), n.ramp(n.noise(8, p, 8, 0.7), 0.36, 0.66))
        c = n.mix(c, (0.085, 0.100, 0.045), n.math("MULTIPLY", alg, 0.62))
        c = n.dirt(c, L.Z1, 1.0, 0.30)
        r = n.ramp(n.noise(40, p, 5), 0.3, 0.7, 0.52, 0.72)
        nn = n.bump(n.math("ADD", n.math("MULTIPLY", n.noise(330, p, 3), 0.2), n.math("MULTIPLY", x, -0.5)), 0.0007, 0.6)
        c, r, nn, sp = n.rain(c, r, nn, porous=0.15, foot=L.Z1, run=n.math("MULTIPLY", tear, 0.4))
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    return build


MATS["grp_a"], MATS["grp_b"] = _grp((0.42, 0.44, 0.40)), _grp((0.50, 0.50, 0.46))


def cabinet(w, name, seed, m):
    """Street cabinet w metres wide; every outer dimension as the collision boxes in shapes.json."""
    r = np.random.default_rng(seed)
    b = MB(seed)
    hw = w / 2
    b.box((-0.006, 0, 0.060), (0.1655, hw - 0.0370, 0.0600), "concrete_cast", r=0.006)
    b.box((-0.0038, 0, 0.1402), (0.1918, hw - 0.0085, 0.0198), m, r=0.004)
    xb, xf = -0.1982, 0.196                                   # body
    b.abox(xb, xf, -hw + 0.0045, hw - 0.0045, 0.1602, 1.0196, m, r=0.007)
    b.box((-0.0172, 0, 1.0348), (0.1808, hw - 0.0062, 0.0150), "ink", r=0.002)
    for i in range(int(w / 0.022) - 2):                       # air slot under the roof, seen as a comb
        y = -hw + 0.026 + i * 0.022
        b.box((0.1655, y, 1.0348), (0.0010, 0.0055, 0.0148), m, r=0.0008)
    pr = [(0.0, 1.0502), (0.209, 1.0502), (0.210, 1.0512), (0.210, 1.0775), (0.206, 1.0835), (0.150, 1.1015), (0.075, 1.1160), (0.0, 1.1204)]           # roof, arched and hipped
    G = []
    for q, z in pr:
        k = q / 0.210
        ly = (hw * k if k > 0.98 else (hw - 0.004 - 0.09 * (1 - k)))
        ring = []
        for t in np.linspace(0, 1, 41):
            a = 2 * math.pi * t + math.pi / 4
            c, s = math.cos(a), math.sin(a)
            e = max(abs(c), abs(s)) * 0.965 + 0.035
            ring.append((-0.006 + q * c / e if q > 0 else -0.006, min(1.0, abs(s) / e) * np.sign(s) * (ly if q > 0 else 0.10 * abs(s)), z))
        G.append(ring)
    G = np.array(G)
    G[:, :, 1] = np.clip(G[:, :, 1], -hw, hw)
    G[:, :, 0] = np.clip(G[:, :, 0], -0.216, 0.204)
    b.sheet(G, m, flip=True)
    b.sheet(G[:2] - (0, 0, 0.0001), m)
    n = 2 if w > 0.7 else 1
    dw = (w - 0.030) / n
    for i in range(n):                                        # doors: smooth rim, ribs that keep posters off, a turn lock
        y0, y1 = -hw + 0.015 + i * dw + 0.0015, -hw + 0.015 + (i + 1) * dw - 0.0015
        lean = float(r.normal(0, 0.0008))
        b.abox(xf + 0.0004, 0.2065 + lean, y0, y1, 0.175, 1.005, m, r=0.004)
        for y in np.arange(y0 + 0.032, y1 - 0.030, 0.0145):
            z0, z1 = 0.215, 0.742
            b.box((0.2075 + lean, y, (z0 + z1) / 2), (0.0050, 0.0036, (z1 - z0) / 2), m, r=0.0030)
        y = y1 - 0.045 if i == 0 else y0 + 0.045
        b.rev([(0.017, 0.0), (0.017, 0.0048), (0.015, 0.0060), (0.0001, 0.0060)], "steel", 24, c=(0.2066 + lean, y, 0.815), R=ry(math.pi / 2))
        b.box((0.2130 + lean, y, 0.815), (0.0008, 0.0032, 0.0032), "ink", r=0.0)
        for z in (0.26, 0.60, 0.93):
            b.tube([(0.2015, y0 + 0.0002 if i == 0 else y1 - 0.0002, z - 0.03), (0.2015, y0 + 0.0002 if i == 0 else y1 - 0.0002, z + 0.03)], 0.0058, "steel_paint", 10)
    f = lambda y, z, wd, nm, a=0.0, d=0.2068 + 0.0012: sheet(b, (d, y, z), (0, math.cos(a), math.sin(a)), (0, -math.sin(a), math.cos(a)), wd, nm, "print_out", n=(2, 2))          # noqa: E731
    g = lambda x, z, wd, nm, a=0.0, s=-1: sheet(b, (x, s * (hw - 0.0045 + 0.0007), z), (-s * math.cos(a), 0, math.sin(a)), (s * math.sin(a), 0, math.cos(a)), wd, nm, "print_out", n=(2, 2))         # noqa: E731
    if n == 1:
        f(-0.205, 0.905, 0.120, "plate")
        f(0.060, 0.862, 0.090, "st_band", 0.12)
        f(-0.120, 0.775, 0.080, "st_rad", -0.08)
        g(-0.120, 0.700, 0.070, "st_hof", 0.07)
        g(0.020, 0.520, 0.148, "st_move", -0.04)
        g(0.060, 0.800, 0.105, "st_blue", 0.10, 1)
    else:
        f(-0.400, 0.880, 0.080, "volt")
        f(0.075, 0.915, 0.120, "plate")
        f(-0.270, 0.790, 0.105, "st_blue", 0.05)
        f(0.250, 0.800, 0.148, "st_move", -0.03)
        f(-0.120, 0.880, 0.070, "st_hof", -0.10)
        g(-0.080, 0.640, 0.090, "st_band", 0.06)
        g(0.040, 0.820, 0.080, "st_rad", 0.2)
        g(0.120, 0.560, 0.148, "st_move", 0.03, 1)
    return b.obj(name, bpy.context.scene.collection)


def _cabinet(m):
    """The scanned steel cabinet twenty years on: chalky paint, black tears below the roof, scratches down to the primer, rust at chips and foot."""
    n = Refit(m)
    c, r, nn, p = n.take("Base Color"), n.take("Roughness"), n.take("Normal"), n.objpos()
    z = n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[2]
    chalk = n.ramp(n.noise(3.0, p, 7, 0.66), 0.32, 0.72, 0.15, 0.62)
    c = n.mix(n.hsv(c, s=0.62, v=0.86), n.hsv(c, s=0.22, v=1.02), chalk)
    t = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Scale": (48.0, 48.0, 1.7)}).outputs[0], 6, 0.64)
    tear = n.math("MULTIPLY", n.ramp(t, 0.50, 0.70), n.ramp(z, 0.25, 1.0, 0.18, 0.95))
    c = n.mix(c, (0.070, 0.064, 0.055), n.math("MULTIPLY", tear, 0.60))
    s = scratches(n, p, 2.2, 0.010, (55.0, 6.0))
    c = n.mix(c, (0.46, 0.45, 0.42), n.math("MULTIPLY", s, 0.62))
    q = n.noise(30, p, 9, 0.73)
    low = n.ramp(z, 0.40, 0.14, 0.0, 0.075)
    q = n.math("ADD", q, low)
    c = n.mix(c, (0.21, 0.092, 0.036), n.math("MULTIPLY", n.ramp(q, 0.635, 0.690), 0.62))
    chip = n.ramp(q, 0.690, 0.705)
    c = n.mix(c, n.mix((0.075, 0.032, 0.017), (0.19, 0.080, 0.030), n.noise(170, p, 4)), n.math("MULTIPLY", chip, 0.95))
    alg = n.math("MULTIPLY", n.ramp(z, 0.36, 0.10), n.ramp(n.noise(8, p, 8, 0.7), 0.38, 0.66))
    c = n.mix(c, (0.075, 0.088, 0.040), n.math("MULTIPLY", alg, 0.55))
    c = n.dirt(c, L.Z1, 1.0, 0.32)
    r = n.math("ADD", n.math("MULTIPLY", n.grey(r), 0.8), n.math("ADD", n.math("MULTIPLY", chalk, 0.25), n.math("MULTIPLY", chip, 0.3)), clamp=True)
    nn = n.bump(n.math("MULTIPLY", n.math("ADD", chip, n.math("MULTIPLY", s, 0.5)), -1.0), 0.0006, 0.7, nn)
    c, r, nn, sp = n.rain(c, r, nn, porous=0.0, foot=L.Z1)
    n.give(Base_Color=c, Roughness=r, Normal=nn, Specular_IOR_Level=sp)


def stick(o, items, mat="print_out"):
    """Stickers on the real surface of a mesh. items: (print, width, side 'x' / 'y' / '-y', along, z, turn in rad)"""
    v, t = bl.arrays(o.data)
    T = BVHTree.FromPolygons(v.tolist(), t.tolist(), all_triangles=True)
    b = MB(47)
    for nm, w, side, a, z, th in items:
        n = dict(x=np.array([1.0, 0, 0]), y=np.array([0, 1.0, 0]))[side[-1]] * (-1 if side[0] == "-" else 1)
        ax = np.cross(UP, n)
        h = w / art(nm)[4]
        u0, u1, v0, v1, _ = art(nm)
        i, j = np.meshgrid(np.linspace(0, 1, 5), np.linspace(0, 1, 5), indexing="ij")
        u, k = ax * math.cos(th) + UP * math.sin(th), UP * math.cos(th) - ax * math.sin(th)
        P = ax * a + UP * z + ((i - 0.5) * w)[..., None] * u + ((j - 0.5) * h)[..., None] * k + n * 1.0
        d = [T.ray_cast(mathutils.Vector(q), mathutils.Vector(-n), 2.0)[3] for q in P.reshape(-1, 3)]
        d = np.array([q if q is not None else 9.0 for q in d])
        k_ = d < 9                                            # plane through what lies below, without its rivets and slots
        A = np.c_[i.ravel(), j.ravel(), np.ones(d.size)]
        for _ in range(4):
            q = A @ np.linalg.lstsq(A[k_], d[k_], rcond=None)[0]
            k_ = (d < 9) & (np.abs(d - q) < max(0.0015, 1.2 * np.median(np.abs(d - q)[k_])))
        P = P - n * (np.minimum(q, np.where(np.abs(d - q) < 0.004, d, 9)) - 0.0009).reshape(5, 5)[..., None]
        b.sheet(P, mat, np.stack([u0 + i * (u1 - u0), v0 + j * (v1 - v0)], -1), uvoff=False)
    c = b.obj("stickers", bpy.context.scene.collection)
    for l_ in list(c.users_collection):
        l_.objects.unlink(c)
    return bl.join([o, c], o.name)


def cabinet1():
    return stick(_once(units.cabinet1(), _cabinet), [("volt_sign", 0.142, "x", -0.055, 0.909, 0.0), ("fault", 0.104, "x", 0.164, 0.235, 0.0), ("plate", 0.12, "x", 0.155, 0.93, 0.0), ("st_move", 0.148, "x", -0.055, 0.62, 0.05), ("st_band", 0.085, "x", 0.10, 0.80, -0.12), ("st_hof", 0.07, "-y", 0.05, 0.72, 0.07),
                                                     ("st_rad", 0.08, "-y", -0.08, 0.60, -0.1), ("st_blue", 0.105, "y", 0.02, 0.78, 0.1)])


def cabinet2():
    return stick(_once(units.cabinet2(), _cabinet), [("volt_sign", 0.148, "x", 0.238, 0.911, 0.0), ("fault", 0.108, "x", 0.384, 0.222, 0.0), ("plate2", 0.12, "x", -0.16, 0.945, 0.0), ("st_blue", 0.105, "x", -0.30, 0.78, 0.06), ("st_move", 0.148, "x", 0.19, 0.66, -0.04), ("st_hof", 0.07, "x", -0.08, 0.80, -0.1),
                                                     ("st_rad", 0.08, "x", -0.225, 0.595, 0.17), ("st_band", 0.09, "-y", 0.02, 0.66, 0.06), ("st_move", 0.148, "y", 0.02, 0.6, 0.03)])


def cabinet1_made():
    return cabinet(0.52, "cabinet1", 41, "grp_a")


def cabinet2_made():
    return cabinet(0.92, "cabinet2", 42, "grp_b")


# ------------------------------------------------------------------ litter bin with its bag
def _bag(m):
    n = Nodes(m)
    p = n.objpos()
    q = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Scale": (42.0, 42.0, 7.0)}).outputs[0], 5, 0.62)          # drawn over the rim: folds run down
    k = n.math("ABSOLUTE", n.math("SUBTRACT", q, 0.5))
    c = n.hsv((0.20, 0.235, 0.26, 1.0), v=n.ramp(k, 0.0, 0.16, 1.55, 0.75))
    a = n.bsdf(c, 0.24, 0.0, n.bump(n.math("ADD", n.math("MULTIPLY", n.ramp(k, 0.0, 0.10), -1.0), n.math("MULTIPLY", n.noise(90, p, 5, 0.65), 0.35)), 0.0042, 0.9), link=False, Specular_IOR_Level=0.6)
    n.surface(n.new("ShaderNodeMixShader", {0: 0.35, 1: a, 2: n.new("ShaderNodeBsdfTranslucent", {0: c})}))


MATS["bin_bag"] = _bag
plain("cup_paper", (0.60, 0.58, 0.53), 0.6, noise=0.08, scale=60)
plain("cup_lid", (0.030, 0.028, 0.027), 0.35)
_bin = units.bin_


def bin_():
    o = _bin()
    b = MB(44)
    r = np.random.default_rng(8)
    a = np.linspace(0, 2 * math.pi, 181)
    f = r.uniform(0, 6.28, 6)
    ruf = 0.5 * np.sin(23 * a + f[0]) + 0.3 * np.sin(37 * a + f[1]) + 0.35 * np.sin(11 * a + f[2])
    ruf[-1] = ruf[0]
    low = 0.612 + 0.016 * np.sin(2 * a + f[3]) + 0.007 * np.sin(7 * a + f[4]) + 0.004 * np.sin(17 * a + f[5]) + 0.005 * ruf
    low[-1] = low[0]
    P = []
    for t, (q, z) in ((0.2, (0.150, 0.36)), (0.6, (0.176, 0.50)), (1.0, (0.1845, 0.62)), (0.7, (0.1865, 0.668)), (0.25, (0.196, 0.6785)), (0.2, (0.208, 0.6780)), (0.25, (0.2134, 0.670)), (0.25, (0.2136, 0.645)), (0.4, (0.2136, None))):
        zz = low if z is None else z + 0 * a
        e = np.minimum(q + 0.004 * t * ruf, 0.2144)
        if q > 0.2125:
            e = 0.2134 + 0.0008 * np.abs(ruf)
        P.append(np.stack([e * np.cos(a), e * np.sin(a), zz + (0.0015 * t * ruf if z else 0)], 1))
    b.sheet(np.array(P).transpose(1, 0, 2), "bin_bag")
    heap = []
    for i, (x, y, z, k) in enumerate(((0.05, 0.03, 0.44, 0.075), (-0.07, 0.04, 0.43, 0.06), (0.0, -0.08, 0.44, 0.07), (-0.03, -0.01, 0.50, 0.05), (0.08, -0.05, 0.48, 0.045))):          # crumpled paper
        u, v = np.meshgrid(np.linspace(0, 2 * math.pi, 25), np.linspace(0.02, math.pi - 0.02, 13), indexing="ij")
        d = np.stack([np.cos(u) * np.sin(v), np.sin(u) * np.sin(v), np.cos(v)], -1)
        w = sum(np.abs((d @ r.normal(0, 1, 3)) * 2.0 % 1.0 - 0.5) for _ in range(5)) / 5
        w[-1] = w[0]
        S = d * k * (0.65 + 0.9 * w)[..., None]
        f = np.array([(p * 13 + q, (p + 1) * 13 + q, (p + 1) * 13 + q + 1, p * 13 + q + 1) for p in range(24) for q in range(12)])
        while any(BVHTree.FromPolygons(((x, y, z) + S).reshape(-1, 3).tolist(), f.tolist()).overlap(T) for T in heap):          # as large as the others leave room for
            S = S * 0.96
        heap.append(BVHTree.FromPolygons(((x, y, z) + S).reshape(-1, 3).tolist(), f.tolist()))
        b.sheet((x, y, z) + S, ("paper", "newsprint2", "cup_paper")[i % 3])
    R = rx(0.9) @ ry(0.5)
    th = np.linspace(0, 2 * math.pi, 29)
    C = np.array([[(q * math.cos(k), q * math.sin(k), h) for q, h in ((0.0, 0.0), (0.0285, 0.0), (0.0428, 0.103), (0.0428, 0.112), (0.0, 0.1185))] for k in th]) @ R.T
    f = [(p * 5 + q, (p + 1) * 5 + q, (p + 1) * 5 + q + 1, p * 5 + q + 1) for p in range(28) for q in range(4)]
    z = 0.47                                                  # let down on what lies there
    while any(BVHTree.FromPolygons((C.reshape(-1, 3) + (0.02, 0.045, z)).tolist(), f).overlap(T) for T in heap):
        z += 0.0005
    b.rev([(0.0001, 0.0), (0.028, 0.0), (0.040, 0.105), (0.0415, 0.106)], "cup_paper", 28, c=(0.02, 0.045, z), R=R)
    b.rev([(0.0425, 0.103), (0.0425, 0.110), (0.038, 0.112), (0.037, 0.118), (0.0001, 0.118)], "cup_lid", 28, c=(0.02, 0.045, z), R=R)
    b.rev([(0.1495, 0.3602), (0.115, 0.3680), (0.0001, 0.3682)], "bin_bag", 40)                      # the full bag they lie on
    q = b.obj("binbag", bpy.context.scene.collection)
    for x in (o, q):
        for c in list(x.users_collection):
            c.objects.unlink(x)
    return bl.join([o, q], "bin")


plain("newsprint2", (0.50, 0.48, 0.42), 0.9, noise=0.10, scale=40)


# ------------------------------------------------------------------ the football
PRINT = 24                                                    # face of units._faces32 that carries the maker's name (a white hexagon)


def _leather(m):
    """Hand sewn ball that lives outside: coated panels, the coat cracked and rubbed through to the cloth where the ball rolls on stone, thread in
    every seam, mud that dried in the grooves, asphalt grey, a grass stain, half a name."""
    n = Nodes(m)
    p = n.objpos()
    seam, along, black, tone = (n.attr(k) for k in ("seam", "along", "black", "panel"))
    N = lambda sc, d=4, r=0.6, v=None: n.noise(sc, p if v is None else v, d, r)                          # noqa: E731
    M_ = lambda *a: n.math("MULTIPLY", *a)                                                              # noqa: E731
    warp = n.new("ShaderNodeVectorMath", {0: p, 1: n.new("ShaderNodeVectorMath", {0: n.new("ShaderNodeTexNoise", {"Vector": p, "Scale": 60.0}).outputs[1], "Scale": 0.004}, operation="SCALE").outputs[0]}, operation="ADD").outputs[0]
    cell = n.new("ShaderNodeTexVoronoi", {"Vector": warp, "Scale": 520.0}, feature="DISTANCE_TO_EDGE").outputs["Distance"]
    grain = n.ramp(cell, 0.02, 0.22)
    dark = n.math("GREATER_THAN", black, 0.5)
    c = n.mix((0.565, 0.535, 0.465), (0.030, 0.029, 0.030), dark)
    c = n.hsv(c, v=n.math("ADD", n.math("MULTIPLY_ADD", tone, 0.055, 1.0), n.ramp(N(13, 5), 0.3, 0.7, -0.06, 0.06)))
    c = n.mix(c, n.mix(c, (0.93, 0.80, 0.55), 1.0, "MULTIPLY"), n.ramp(N(8, 4), 0.42, 0.72, 0.0, 0.8))          # yellowed
    # name on one panel
    F, h = units._faces32()
    f = F[PRINT]
    ax = unit(np.cross((0.2, 0.1, 1.0), f))
    up = np.cross(f, ax)
    q = n.new("ShaderNodeVectorMath", {0: p, 1: (0, 0, -units.BALL_R)}, operation="ADD").outputs[0]
    dot = lambda v: n.new("ShaderNodeVectorMath", {0: q, 1: tuple(float(t) for t in v)}, operation="DOT_PRODUCT").outputs["Value"]                  # noqa: E731
    u0, u1, v0, v1, asp = art("ball")
    W = 0.064
    px, py = n.math("MULTIPLY_ADD", dot(ax), 1 / W, 0.5), n.math("MULTIPLY_ADD", dot(up), asp / W, 0.5)
    on = M_(M_(n.math("GREATER_THAN", px, 0.01), n.math("LESS_THAN", px, 0.99)), M_(M_(n.math("GREATER_THAN", py, 0.01), n.math("LESS_THAN", py, 0.99)), n.math("GREATER_THAN", dot(f), 0.05)))
    t = n.new("ShaderNodeTexImage", {"Vector": n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY_ADD", px, u1 - u0, u0), 1: n.math("MULTIPLY_ADD", py, v1 - v0, v0)})}, image=bl.image(os.path.join(DER, "print.png")))
    t.image.alpha_mode = "CHANNEL_PACKED"
    c = n.mix(c, (0.016, 0.030, 0.085), M_(M_(t.outputs[1], on), n.ramp(N(75, 8, 0.7), 0.60, 0.44, 0.10, 0.92)))
    # wear: the coat cracks first, then flakes off; the cloth below is grey-brown and rough
    patch = n.ramp(N(9.5, 4, 0.55), 0.47, 0.66)
    crack = M_(n.ramp(n.new("ShaderNodeTexVoronoi", {"Vector": warp, "Scale": 230.0}, feature="DISTANCE_TO_EDGE").outputs["Distance"], 0.045, 0.012), n.ramp(patch, 0.10, 0.60))
    flake = n.ramp(n.math("ADD", N(85, 8, 0.72), M_(patch, 0.20)), 0.655, 0.690)
    lip = n.ramp(n.math("ADD", N(85, 8, 0.72), M_(patch, 0.20)), 0.60, 0.67)
    c = n.mix(c, n.mix((0.20, 0.175, 0.14), (0.16, 0.15, 0.14), dark), M_(crack, 0.80))
    cloth_ = n.mix((0.285, 0.235, 0.170), (0.175, 0.150, 0.120), N(700, 2))
    c = n.mix(c, cloth_, M_(flake, 0.92))
    scr = scratches(n, p, 0.9, 0.012, (75.0, 16.0))
    c = n.mix(c, n.mix((0.115, 0.105, 0.095), (0.27, 0.26, 0.24), dark), M_(scr, 0.70))
    grey = M_(n.ramp(N(26, 9, 0.74), 0.44, 0.70), n.ramp(N(5.0, 3), 0.36, 0.62, 0.25, 1.0))            # rolled on asphalt
    c = n.mix(c, n.mix((0.21, 0.195, 0.17), (0.085, 0.080, 0.075), dark), M_(grey, 0.62))
    mud = M_(n.ramp(N(17, 9, 0.72), 0.54, 0.66), n.ramp(N(5.5, 2), 0.50, 0.62))
    c = n.mix(c, n.mix((0.165, 0.118, 0.070), (0.26, 0.20, 0.135), N(60, 4)), M_(mud, 0.88))
    c = n.mix(c, (0.085, 0.105, 0.028), M_(n.ramp(N(1.0, 5, 0.6, n.new("ShaderNodeMapping", {"Vector": p, "Rotation": (0.7, 0.3, 0.2), "Scale": (6.0, 34.0, 26.0)}).outputs[0]), 0.58, 0.72), M_(n.ramp(N(4.1, 1), 0.52, 0.64), 0.55)))
    # seams: dirt beside them, thread in them
    rim = M_(n.ramp(seam, 0.0062, 0.0012), n.ramp(N(24, 6, 0.65), 0.3, 0.7, 0.30, 0.95))
    c = n.mix(c, n.mix((0.115, 0.085, 0.055), (0.20, 0.155, 0.105), N(90, 5)), M_(rim, 0.85))
    c = n.mix(c, (0.014, 0.011, 0.008), n.ramp(seam, 0.0011, 0.0003))
    s = n.math("PINGPONG", n.math("ADD", along, 0.5), 0.00215)                                          # a stitch every 4.3 mm, drawn in at its holes
    hole = M_(n.ramp(s, 0.00052, 0.00022), M_(n.ramp(seam, 0.0010, 0.0015), n.ramp(seam, 0.0027, 0.0021)))
    pull = M_(n.ramp(s, 0.0018, 0.0002), n.ramp(seam, 0.0052, 0.0012))
    c = n.mix(c, (0.020, 0.016, 0.012), M_(hole, 0.9))
    thr = M_(n.math("LESS_THAN", seam, 0.0011), n.ramp(s, 0.0011, 0.0007))
    c = n.mix(c, (0.23, 0.205, 0.165), M_(thr, 0.65))
    vd = n.new("ShaderNodeVectorMath", {0: p, 1: tuple(float(k) for k in np.array([0, 0, units.BALL_R]) + F[25] * units.BALL_R)}, operation="DISTANCE").outputs["Value"]
    c = n.mix(c, (0.040, 0.037, 0.033), M_(n.ramp(vd, 0.0047, 0.0043), 0.92))
    c = n.mix(c, (0.120, 0.095, 0.065), M_(n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", vd, 0.0050)), 0.0009, 0.0002), 0.8))
    c = n.mix(c, (0.002, 0.002, 0.002), n.ramp(vd, 0.0012, 0.0008))
    h_ = n.math("ADD", M_(grain, 0.13), M_(n.math("ADD", M_(crack, -0.35), M_(flake, -0.55)), 1.0))
    h_ = n.math("ADD", h_, n.math("ADD", M_(lip, 0.16), M_(scr, -0.25)))
    h_ = n.math("ADD", h_, n.math("ADD", M_(hole, -0.9), M_(pull, -0.55)))
    h_ = n.math("ADD", h_, n.math("ADD", M_(mud, n.ramp(N(140, 5, 0.7), 0.3, 0.7, 0.2, 0.9)), M_(thr, 0.8)))
    h_ = n.math("ADD", h_, n.math("ADD", M_(n.ramp(vd, 0.0050, 0.0044), -0.5), M_(n.ramp(vd, 0.0012, 0.0008), -1.2)))
    r = n.math("MAXIMUM", n.math("MAXIMUM", M_(flake, 0.92), M_(mud, 0.95)), n.math("MAXIMUM", M_(grey, 0.70), n.ramp(N(30, 5), 0.3, 0.7, 0.34, 0.50)))
    n.bsdf(c, r, 0.0, n.bump(h_, 0.0010, 0.85), Specular_IOR_Level=0.42)


MATS["football_used"] = _leather


def _scanned_ball(m):
    """Photoscan of an old hand sewn ball (Poly Haven `dirty_football`, CC0): its leather, stitches and scratches stay; black and white paint, as good
    as gone on the seams and where it rolls, goes over them."""
    n = Refit(m)
    c, r, nn, p = n.take("Base Color"), n.take("Roughness"), n.take("Normal"), n.objpos()
    lum = n.new("ShaderNodeRGBToBW", {0: c}).outputs[0]
    t = n.ramp(lum, 0.05, 0.42, 0.30, 1.18)
    dark = n.ramp(n.attr("black"), -0.0006, 0.0006)
    white = n.hsv(n.mix((0.52, 0.49, 0.42), n.hsv(c, s=0.55, v=1.6), 0.25), v=n.math("ADD", t, n.ramp(n.noise(11, p, 5, 0.65), 0.3, 0.7, -0.30, -0.06)))
    ink = n.hsv((0.036, 0.034, 0.034, 1.0), v=n.math("ADD", t, n.ramp(n.noise(7, p, 4), 0.3, 0.7, -0.1, 0.5)))
    paint = n.mix(white, ink, dark)
    q = n.math("ADD", n.noise(75, p, 9, 0.74), n.math("ADD", n.ramp(n.noise(13, p, 4), 0.34, 0.68, -0.07, 0.11), n.ramp(n.attr("seam"), 0.007, 0.0, 0.0, 0.10)))
    gone = n.ramp(q, 0.60, 0.64)
    s = scratches(n, p, 0.9, 0.012, (75.0, 16.0))
    gone = n.math("MAXIMUM", gone, n.math("MULTIPLY", s, 0.7))
    c = n.mix(paint, n.mix(n.hsv(c, s=0.40, v=0.50), (0.150, 0.130, 0.105), 0.45), n.math("MULTIPLY", gone, 0.92))
    grey = n.math("MULTIPLY", n.ramp(n.noise(26, p, 9, 0.74), 0.46, 0.72), n.ramp(n.noise(5, p, 3), 0.36, 0.62, 0.2, 1.0))
    c = n.mix(c, n.mix((0.19, 0.170, 0.140), (0.095, 0.085, 0.075), dark), n.math("MULTIPLY", grey, 0.55))
    c = n.mix(c, (0.085, 0.105, 0.028), n.math("MULTIPLY", n.ramp(n.noise(6.0, p, 6, 0.65), 0.60, 0.74), 0.45))
    rim = n.math("MULTIPLY", n.ramp(n.attr("seam"), 0.0050, 0.0008), n.ramp(n.noise(24, p, 6, 0.65), 0.3, 0.7, 0.35, 0.90))
    c = n.mix(c, (0.085, 0.064, 0.043), rim)
    rr = n.math("ADD", n.math("MULTIPLY", n.grey(r), 0.85), n.math("MULTIPLY", n.math("SUBTRACT", 1.0, gone), -0.22))
    n.give(Base_Color=c, Roughness=rr, Normal=n.bump(gone, -0.0003, 0.6, nn), Specular_IOR_Level=0.42)


SCAN_Q = ((-0.51213, 0.61122, 0.60343), (0.39522, -0.45607, 0.79737), (0.76258, 0.64685, -0.00801))           # turns the scan so that its panels are those of units._faces32


def ball():
    """The scanned ball, made round to the radius of the physics; origin on the ground below it like every mesh of units.py."""
    o = bl.gltf("dirty_football", "2k")["dirty_football"]
    me = o.data
    v = bl.arrays(me)[0].astype(float)
    c = (v.min(0) + v.max(0)) / 2
    for _ in range(12):
        r = np.linalg.norm(v - c, axis=1)
        e = (v - c) / r[:, None]
        k = r > np.median(r) - 0.002
        c = c + np.linalg.lstsq(np.c_[e[k], np.ones(k.sum())], r[k], rcond=None)[0][:3]
    r = np.linalg.norm(v - c, axis=1)
    e = (v - c) / r[:, None] @ np.array(SCAN_Q)
    dev = r - np.median(r)
    r = units.BALL_R - 0.0003 + np.clip(np.where(dev < 0, 0.6, 0.35) * dev, -0.0024, 0.0010)
    F, h = units._faces32()
    q = e @ F.T / h * h.mean() * units.BALL_R
    s = np.sort(q, 1)
    for nm, a in (("seam", s[:, -1] - s[:, -2]), ("black", q[:, :12].max(1) - q[:, 12:].max(1))):
        me.attributes.new(nm, "FLOAT", "POINT").data.foreach_set("value", a.astype(np.float32))
    v = e * r[:, None] + (0, 0, units.BALL_R)
    v[:, 2] -= v[:, 2].min()
    me.vertices.foreach_set("co", v.astype(np.float32).ravel())
    me.update()
    return _once(o, _scanned_ball)


def ball_made():
    """The ball of units.py (same radius, same origin) with softer, uneven panels: air low by a tenth of a bar, one panel puffed where the lining gave."""
    o = units.ball()
    me = o.data
    v, _ = bl.arrays(me)
    k = len(v)
    get = lambda nm: (lambda a: (me.attributes[nm].data.foreach_get("value", a), a)[1])(np.empty(k, np.float32))                # noqa: E731
    seam, tone = get("seam").astype(float), get("panel").astype(float)
    c = (v.min(0) + v.max(0)) / 2
    d = v - c
    r = np.linalg.norm(d, axis=1)
    e = d / r[:, None]
    puff = 0.00045 * tone.clip(-1.5, 2.0) * (1 - np.exp(-(seam / 0.010) ** 2))                          # +-0.7 mm
    crease = np.zeros(k)
    q = np.random.default_rng(12)
    for _ in range(26):                                       # short creases in the coat running from the seams
        a = unit(q.normal(0, 1, 3))
        t = unit(np.cross(a, q.normal(0, 1, 3)))
        s = np.cross(a, t)
        x, y = (e @ t) * r, (e @ s) * r + 0.10 * (e @ t) ** 2 * r
        crease += (e @ a > 0.9) * np.exp(-(y / 0.0011) ** 2) * np.exp(-(x / q.uniform(0.006, 0.016)) ** 2) * q.uniform(0.0002, 0.0006)
    r = r + puff - crease
    r = np.minimum(r, units.BALL_R + 0.0009)
    v = c + e * r[:, None]
    v[:, 2] -= v[:, 2].min()
    me.vertices.foreach_set("co", v.astype(np.float32).ravel())
    me.materials[0] = bl.mat("football_used")
    me.update()
    return o


# ------------------------------------------------------------------ the cafe: scans that have to stand in the weather
def _patio(m, ax=0, end=0.35, slats=None):
    """Oiled hardwood and galvanised steel of the cafe set: the scan is new and orange; three summers have bleached and greyed it, glasses left
    rings, hands darkened the arms, the last shower stands in drops on it. Every piece has its own age (o["age"], see AGES): some oiled in spring,
    some silver. ax, end: direction of the slats and where they end (m from the middle). slats: pitch and thinnest height of a table top whose
    boards differ: one darker, one new, one split at its screw, dirt along the gaps, nicks in the edges."""
    n = Refit(m)
    c, r, me, nn = n.take("Base Color"), n.take("Roughness"), n.take("Metallic"), n.take("Normal")
    p, o = n.pos(), n.objpos()
    k = n.new("ShaderNodeSeparateColor", {0: c}, mode="HSV")
    wood = n.ramp(k.outputs[1], 0.25, 0.50)
    up = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["Normal"]}).outputs[2]
    w = n.hsv(c, s=0.58, v=0.60)
    line = n.ramp(k.outputs[2], 0.45, 0.80, 0.55, 1.12)                                                 # its own grain, stronger
    w = n.hsv(w, v=line)
    age = oattr(n, "age")                                                                                # 0 oiled this spring, 1 silver
    w = n.hsv(w, h=n.ramp(age, 0, 1, 0.503, 0.492), s=n.ramp(age, 0, 1, 1.35, 0.80), v=n.math("MULTIPLY", n.ramp(age, 0, 1, 1.15, 0.95), n.ramp(n.math("FRACT", n.math("MULTIPLY", age, 7.3)), 0, 1, 0.88, 1.12)))
    grey = n.math("MULTIPLY", n.ramp(n.math("ADD", n.noise(4.2, o, 7, 0.68), n.ramp(age, 0, 1, -0.34, 0.30)), 0.36, 0.62), n.ramp(up, 0.0, 0.8, 0.72, 0.96))
    w = n.mix(w, n.hsv(n.mix((0.255, 0.205, 0.155), (0.375, 0.350, 0.315), age), v=line), grey)
    dark = n.ramp(n.noise(11, o, 7, 0.7), 0.56, 0.72)
    w = n.mix(w, n.mix(w, (0.45, 0.38, 0.32), 1.0, "MULTIPLY"), n.math("MULTIPLY", dark, 0.75))
    tip = n.math("ABSOLUTE", n.new("ShaderNodeSeparateXYZ", {0: o}).outputs[ax])                        # end grain drinks: dark, split
    tip = n.math("MULTIPLY", n.ramp(n.math("ADD", tip, n.ramp(n.noise(38, o, 5, 0.7), 0.3, 0.7, -0.018, 0.018)), end - 0.045, end), n.ramp(n.noise(9, o, 2), 0.35, 0.6, 0.45, 1.0))
    w = n.mix(w, n.mix(w, (0.36, 0.31, 0.27), 1.0, "MULTIPLY"), n.math("MULTIPLY", tip, 0.85))
    if slats:
        s = n.new("ShaderNodeSeparateXYZ", {0: o})
        x, y = s.outputs[0], s.outputs[1]
        top = n.math("GREATER_THAN", s.outputs[2], slats[1])
        i = n.math("FLOOR", n.math("ADD", n.math("DIVIDE", y, slats[0]), 0.5))
        mid = n.math("LESS_THAN", n.math("ABSOLUTE", x), 0.258)
        i = n.math("ADD", n.math("MULTIPLY", i, mid), n.math("MULTIPLY", n.math("SIGN", x), n.math("MULTIPLY", 20.0, n.math("SUBTRACT", 1.0, mid))))                # the two end boards count as well
        w1 = n.new("ShaderNodeTexWhiteNoise", {"Vector": n.new("ShaderNodeCombineXYZ", {0: i, 1: n.math("MULTIPLY", age, 57.0), 2: 0.0}).outputs[0]})
        f1 = n.new("ShaderNodeSeparateColor", {0: w1.outputs["Color"]})
        w = n.hsv(w, h=n.ramp(f1.outputs[1], 0, 1, 0.494, 0.506), s=n.ramp(f1.outputs[2], 0, 1, 0.75, 1.2), v=n.math("MULTIPLY", n.ramp(f1.outputs[0], 0, 1, 0.80, 1.16), n.ramp(f1.outputs[0], 0.10, 0.20, 0.62, 1.0)))
        d = n.math("MULTIPLY", n.math("SUBTRACT", 0.5, n.math("ABSOLUTE", n.math("SUBTRACT", n.math("FRACT", n.math("ADD", n.math("DIVIDE", y, slats[0]), 0.5)), 0.5))), slats[0])            # to the middle of the gap
        dirt = n.math("MULTIPLY", n.ramp(n.math("ADD", d, n.ramp(n.noise(30, o, 6, 0.7), 0.3, 0.7, -0.004, 0.005)), 0.0125, 0.0040), n.math("MULTIPLY", mid, 0.60))
        w = n.mix(w, n.mix(w, (0.30, 0.25, 0.21), 1.0, "MULTIPLY"), dirt)
        nick = n.math("MULTIPLY", n.math("GREATER_THAN", n.noise(75, o, 5, 0.7), 0.60), n.math("MULTIPLY", mid, n.math("LESS_THAN", d, 0.0058)))
        w = n.mix(w, (0.40, 0.315, 0.215), n.math("MULTIPLY", nick, 0.7))
        for k_, (row, side) in enumerate(((2, 1.0), (-3, -1.0))):                                         # a screw head set a little deep, and the split that starts there
            cy = row * slats[0] + 0.006
            dy = n.math("ADD", n.math("SUBTRACT", y, cy), n.ramp(n.noise(22, o, 4), 0.3, 0.7, -0.0040, 0.0040))
            run = n.math("SUBTRACT", 0.238, n.math("MULTIPLY", x, side))                                  # from the screw towards the middle
            long = 0.150 - 0.05 * k_
            wide = n.math("MULTIPLY", n.ramp(run, 0.0, long, 0.0011, 0.0), n.math("GREATER_THAN", run, -0.019))
            w = n.mix(w, (0.030, 0.021, 0.015), n.math("MULTIPLY", n.math("LESS_THAN", n.math("ABSOLUTE", dy), wide), n.math("MULTIPLY", top, 0.95)))
        dx = n.math("SUBTRACT", n.math("ABSOLUTE", x), 0.238)
        dc = n.math("MULTIPLY", n.math("SUBTRACT", n.math("FRACT", n.math("ADD", n.math("DIVIDE", y, slats[0]), 0.5)), 0.5), slats[0])
        rs = n.math("SQRT", n.math("ADD", n.math("MULTIPLY", dx, dx), n.math("MULTIPLY", dc, dc)))
        w = n.mix(w, n.mix(w, (0.42, 0.36, 0.31), 1.0, "MULTIPLY"), n.math("MULTIPLY", top, n.ramp(rs, 0.0095, 0.0042)))
        w = n.mix(w, (0.115, 0.105, 0.095), n.math("MULTIPLY", top, n.math("LESS_THAN", rs, 0.0038)))
        w = n.mix(w, (0.020, 0.018, 0.016), n.math("MULTIPLY", top, n.math("MULTIPLY", n.math("LESS_THAN", rs, 0.0030), n.math("LESS_THAN", n.math("ABSOLUTE", n.math("ADD", dx, n.math("MULTIPLY", dc, 0.7))), 0.0006))))
    v = n.new("ShaderNodeTexVoronoi", {"Vector": n.new("ShaderNodeMapping", {"Vector": p, "Scale": (1, 1, 0.02)}).outputs[0], "Scale": 5.5, "Randomness": 0.9})
    z = n.new("ShaderNodeSeparateColor", {0: v.outputs["Color"]})
    ring = n.math("MULTIPLY", n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", n.math("ADD", v.outputs["Distance"], n.ramp(n.noise(30, p, 3), 0.3, 0.7, -0.012, 0.012)), 0.185)), 0.016, 0.006), n.math("GREATER_THAN", z.outputs[0], 0.45))
    w = n.mix(w, (0.060, 0.040, 0.027), n.math("MULTIPLY", n.math("MULTIPLY", ring, n.ramp(n.noise(17, p, 3), 0.36, 0.52)), n.math("MULTIPLY", n.math("GREATER_THAN", up, 0.9), 0.75)))
    g = n.hsv(c, v=n.ramp(n.noise(9, o, 6, 0.7), 0.3, 0.7, 0.62, 1.05))                                  # steel: dull zinc, dirt towards the feet
    g = n.mix(g, (0.13, 0.105, 0.075), n.ramp(n.noise(26, o, 8, 0.72), 0.55, 0.75, 0.0, 0.55))
    c = n.mix(g, w, wood)
    rw = n.math("ADD", n.math("MULTIPLY", grey, 0.22), n.ramp(n.noise(40, o, 4), 0.3, 0.7, 0.42, 0.62))
    r = n.math("ADD", n.math("MULTIPLY", wood, rw), n.math("MULTIPLY", n.math("SUBTRACT", 1.0, wood), n.math("ADD", n.grey(r), 0.06)))
    c, r, nn, sp = n.rain(c, r, nn, porous=0.24, k=1.0)
    n.give(Base_Color=c, Roughness=r, Metallic=n.math("MULTIPLY", n.math("SUBTRACT", 1.0, wood), n.grey(me) if me is not None else 0.8), Normal=nn, Specular_IOR_Level=sp)


def _worn_board(m):
    """Chalk board that is wiped with a wet cloth every evening: grey veils, ghosts of older menus."""
    n = Refit(m)
    c, r, nn, o = n.take("Base Color"), n.take("Roughness"), n.take("Normal"), n.objpos()
    q = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": o, "Rotation": (0.5, 0, 0), "Scale": (1.0, 2.5, 9.0)}).outputs[0], 6, 0.62)
    c = n.mix(c, (0.20, 0.20, 0.19), n.ramp(q, 0.36, 0.76, 0.0, 0.30))
    c, r, nn, sp = n.rain(c, n.grey(r), nn, porous=0.0)
    n.give(Base_Color=c, Roughness=r, Normal=nn, Specular_IOR_Level=sp)


def _worn_frame(m):
    """Frame of the pavement sign after some years outside: varnish bleached and flaked to grey wood, edges rubbed bare, feet knocked and dark from
    puddles, chalk on the lower rail and where the hand holds it while wiping. d, u: depth and height in the leaning leaf (11.9 deg)."""
    n = Refit(m)
    c, r, me, nn, o = n.take("Base Color"), n.take("Roughness"), n.take("Metallic"), n.take("Normal"), n.objpos()
    M = lambda op, *a: n.math(op, *a)                         # noqa: E731
    q = n.new("ShaderNodeSeparateXYZ", {0: o})
    ax, y, z = M("SUBTRACT", M("ABSOLUTE", q.outputs[0]), 0.3794), M("ABSOLUTE", q.outputs[1]), q.outputs[2]
    d, u = M("ADD", M("MULTIPLY", ax, 0.9785), M("MULTIPLY", z, 0.2062)), M("SUBTRACT", M("MULTIPLY", z, 0.9785), M("MULTIPLY", ax, 0.2062))
    rail = M("LESS_THAN", y, 0.3846)
    far = lambda a, b: M("ABSOLUTE", M("SUBTRACT", a, b))     # noqa: E731
    A = M("MINIMUM", M("ADD", d, 0.0622), M("SUBTRACT", 0.0027, d))                                      # distances to the faces of the timber
    meet = M("ADD", M("COMPARE", u, 0.2995, 0.037), M("GREATER_THAN", u, 1.4695))                        # a rail joins the post here: no edge
    B = M("MINIMUM", M("SUBTRACT", 0.4565, y), M("ADD", far(y, 0.3846), meet))
    C = M("MINIMUM", M("SUBTRACT", 1.5422, u), M("ADD", M("MINIMUM", far(u, 1.4702), M("MINIMUM", far(u, 0.3355), far(u, 0.2634))), M("SUBTRACT", 1.0, rail)))
    e = M("MAXIMUM", M("MINIMUM", A, B), M("MINIMUM", M("MAXIMUM", A, B), C))                             # the second smallest: distance to the next edge
    wood = M("SUBTRACT", 1.0, me) if me is not None and not isinstance(me, float) else 1.0
    g = n.new("ShaderNodeCombineXYZ", {0: M("MULTIPLY", d, 60.0), 1: M("MULTIPLY", q.outputs[1], n.ramp(rail, 0, 1, 60.0, 2.5)), 2: M("MULTIPLY", u, n.ramp(rail, 0, 1, 2.5, 60.0))}).outputs[0]
    grain = n.noise(1.6, g, 6, 0.65)                          # stretched along each timber
    foot = n.ramp(u, 0.34, 0.03)
    w = n.hsv(c, h=0.512, s=0.90, v=n.ramp(n.noise(3.1, o, 5, 0.6), 0.3, 0.7, 0.36, 0.58))
    w = n.hsv(w, v=n.ramp(grain, 0.3, 0.7, 0.72, 1.18))
    bare = n.mix((0.140, 0.108, 0.078), (0.265, 0.218, 0.165), grain)
    lost = M("ADD", M("ADD", M("MULTIPLY", grain, 0.45), M("MULTIPLY", n.noise(5.5, o, 7, 0.68), 0.75)), M("MULTIPLY", foot, 0.10))
    w = n.mix(w, bare, n.ramp(lost, 0.705, 0.765, 0.0, 0.80))                                           # varnish gone in flakes along the grain
    rub = M("ADD", M("SUBTRACT", M("MULTIPLY", n.noise(14, o, 6, 0.7), 0.030), 0.0125), M("MULTIPLY", foot, 0.0045))
    edge = n.ramp(M("SUBTRACT", e, rub), 0.0012, -0.0006)
    knock = M("MULTIPLY", M("GREATER_THAN", M("ADD", n.noise(27, o, 5, 0.66), M("ADD", M("MULTIPLY", foot, 0.085), n.ramp(e, 0.0, 0.016, 0.045, -0.03))), 0.665), 1.0)
    w = n.mix(w, n.mix(bare, (0.37, 0.275, 0.175), n.noise(9, o, 3)), M("MULTIPLY", M("MAXIMUM", edge, knock), 0.90))
    s = scratches(n, o, 4.4, 0.012)
    w = n.mix(w, (0.36, 0.28, 0.19), M("MULTIPLY", s, 0.6))
    wet = n.ramp(M("ADD", u, n.ramp(n.noise(21, g, 5, 0.6), 0.25, 0.75, -0.045, 0.045)), 0.125, 0.045)      # water drawn up from the paving
    w = n.mix(w, n.mix(w, (0.36, 0.32, 0.28), 1.0, "MULTIPLY"), M("MULTIPLY", wet, 0.85))
    dirt = M("MULTIPLY", n.ramp(M("ADD", far(y, 0.3846), M("MULTIPLY", M("SUBTRACT", 1.0, meet), 1.0)), 0.0022, 0.0007), 0.8)            # seam between post and rail
    w = n.mix(w, (0.035, 0.026, 0.019), dirt)
    k = n.new("ShaderNodeMapping", {"Vector": o, "Rotation": (0.7, 0, 0), "Scale": (1.0, 5.0, 26.0)}).outputs[0]
    hand = M("MULTIPLY", n.ramp(n.noise(1.5, k, 5, 0.6), 0.54, 0.72), n.ramp(n.noise(2.3, o, 2), 0.56, 0.66))
    up = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["Normal"]}).outputs[2]
    low = M("MULTIPLY", M("MULTIPLY", rail, M("COMPARE", u, 0.300, 0.045)), M("MAXIMUM", n.ramp(up, 0.75, 0.95), n.ramp(n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": o, "Scale": (1, 34.0, 3.0)}).outputs[0], 4, 0.6), 0.54, 0.74, 0.0, 0.40)))
    chalk = M("MULTIPLY", M("MAXIMUM", M("MULTIPLY", hand, 0.24), M("MULTIPLY", low, 0.42)), n.ramp(n.noise(120, o, 3), 0.25, 0.6, 0.55, 1.0))
    w = n.mix(w, (0.56, 0.555, 0.53), chalk)
    c = n.mix(c, w, wood)
    rw = M("MAXIMUM", n.ramp(lost, 0.66, 0.75, 0.40, 0.74), M("MULTIPLY", M("MAXIMUM", M("MAXIMUM", edge, knock), chalk), 0.78))
    r = M("ADD", M("MULTIPLY", wood, rw), M("MULTIPLY", M("SUBTRACT", 1.0, wood), n.grey(r)))
    h = M("SUBTRACT", M("MULTIPLY", grain, 0.35), M("ADD", M("MULTIPLY", knock, 1.0), M("MULTIPLY", edge, 0.6)))
    nn = n.bump(h, 0.0007, 1.0, nn)
    c, r, nn, sp = n.rain(c, r, nn, porous=0.18)
    n.give(Base_Color=c, Roughness=r, Normal=nn, Specular_IOR_Level=sp)


def _once(o, fix, pick=None):
    for m in o.data.materials:
        if (pick is None or pick in m.name) and not m.get("used"):
            fix(m)
            m["used"] = True
    return o


_u = dict(table=units.table, chair=units.chair, board=units.board, crate=units.crate, wetsign=units.wetsign)


def table():
    return _once(_u["table"](), lambda m: _patio(m, slats=(0.0776, 0.715)))


def chair():
    return _once(_u["chair"](), lambda m: _patio(m, 1, 0.205))


def board():
    """Pavement sign with today's dishes in chalk on both sides, one a little more wiped than the other."""
    o = _once(_once(_u["board"](), _worn_board, "01_board"), _worn_frame, "_frame")
    me = o.data
    v, _t = bl.arrays(me)
    k = next(i for i, m in enumerate(me.materials) if m.name.split(".")[0].endswith("_board"))
    ids = np.unique([i for q in me.polygons if q.material_index == k for i in q.vertices])
    w = v[ids].astype(float)
    b = MB(46)
    for s in (1, -1):
        q = w[w[:, 0] * s > 0]
        lo, hi = q[q[:, 2] < q[:, 2].min() + 0.01], q[q[:, 2] > q[:, 2].max() - 0.01]
        y0, y1 = q[:, 1].min(), q[:, 1].max()
        a = np.array([(lo[:, 0] * s).max() * s, 0, lo[:, 2].mean()])
        t = unit(np.array([(hi[:, 0] * s).max() * s, 0, hi[:, 2].mean()]) - a)
        ax = np.array([0, float(s), 0])
        nn = np.cross(ax, t)
        W = 0.60
        mid = (y0 + y1) / 2
        o0 = a + t * 0.075 + np.array([0, mid - s * W / 2, 0]) + nn * 0.0008
        sheet(b, o0, ax, t, W, "chalk", "chalk", n=(2, 2))
    c = b.obj("chalk_text", bpy.context.scene.collection)
    for x in (c,):
        for l in list(x.users_collection):
            l.objects.unlink(x)
    return bl.join([o, c], "board")


def _chalk(m):
    n = Nodes(m)
    t = n.new("ShaderNodeTexImage", {"Vector": n.uv(1.0)}, image=bl.image(os.path.join(DER, "print.png")), extension="EXTEND")
    t.image.alpha_mode = "CHANNEL_PACKED"
    dry = n.ramp(n.noise(330, n.objpos(), 4, 0.7), 0.42, 0.56, 0.30, 1.0)                                # skips over the grain of the board
    wipe = n.ramp(n.noise(5, n.objpos(), 3), 0.34, 0.60, 0.45, 1.0)
    a = n.math("MULTIPLY", t.outputs[1], n.math("MULTIPLY", dry, wipe))
    b = n.bsdf(t.outputs[0], 0.95, link=False, Specular_IOR_Level=0.1)
    n.surface(n.new("ShaderNodeMixShader", {0: a, 1: n.new("ShaderNodeBsdfTransparent"), 2: b}))


MATS["chalk"] = _chalk


def _handled(m):
    """Plastic things that are carried and dropped (crate, floor sign): scratches, grey corners, dust."""
    n = Refit(m)
    c, r, nn, o = n.take("Base Color"), n.take("Roughness"), n.take("Normal"), n.objpos()
    s = scratches(n, o, 0.7, 0.016, (45.0, 9.0))
    c = n.mix(c, n.hsv(c, s=0.35, v=1.25), n.math("MULTIPLY", s, 0.6))
    c = n.mix(c, (0.075, 0.066, 0.055), n.math("MULTIPLY", n.ramp(n.noise(13, o, 8, 0.72), 0.52, 0.72), 0.55))
    c = n.mix(c, (0.30, 0.265, 0.21), n.ramp(n.noise(6, o, 7, 0.7), 0.40, 0.80, 0.0, 0.34))
    n.give(Base_Color=c, Roughness=n.math("ADD", n.grey(r), n.math("MULTIPLY", s, 0.2)), Normal=n.bump(s, -0.0004, 0.6, nn))


def crate():
    return _once(_u["crate"](), _handled)


def wetsign():
    """The scanned floor sign with our own print: its yellow is one even colour, what is written on it goes."""
    def fix(m):
        n = Refit(m)
        n.give(Base_Color=(0.62, 0.47, 0.022, 1.0))
        _handled(m)
    return stick(_once(_u["wetsign"](), fix), [("wet", 0.165, "x", 0.0, 0.30, 0.0), ("wet", 0.165, "-x", 0.0, 0.30, 0.0)], "print_worn")


# ------------------------------------------------------------------ shop window of the bookshop (called by town.shopfront)
def book_window(F, a0, a1, z, r, back=-0.86, front=-0.16):
    """Display behind the pane of a shop front: a covered table, new books with their covers out on steps, piles beside them, a card with prices.
    z: height of the window sill. Everything stands on the table; the table on the floor is hidden by the sill."""
    b = F.b
    F.box(a0 + 0.04, a1 - 0.04, z - 0.42, z - 0.02, back, front, "window_cloth", r=0.01)
    F.box(a0 + 0.07, a1 - 0.07, z - 0.5165, z - 0.4203, back + 0.03, front - 0.03, "window_cloth", r=0.004)                  # what it stands on
    for i in range(1, 3):
        F.box(a0 + 0.10, a1 - 0.10, z - 0.0199, z - 0.02 + 0.14 * i, back, front - 0.24 * i, "window_cloth", r=0.006)
    k = int(r.integers(0, 12))
    for i in range(3):
        y, d = z - 0.0198 + 0.14 * i, front - 0.24 * i - 0.10
        a = a0 + 0.14 + 0.06 * i
        while a < a1 - 0.26:
            w = float(r.uniform(0.125, 0.165))
            nm = f"cover_{k % 12}"
            k += 5
            h = w / art(nm)[4]
            t = float(r.uniform(0.012, 0.035))
            if r.random() < 0.24:                             # a pile of the same title
                for j in range(int(r.integers(2, 6))):
                    F.box(a, a + w, y + j * (t + 0.0004), y + (j + 1) * t + j * 0.0004, d - 0.10, d + 0.09, "paper", r=0.001, tint=float(r.normal(0, 1)))
            else:
                th = 0.26
                u, v = F.u, UP * math.cos(th) - F.n * math.sin(th)
                n = np.cross(u, v)
                o = F.P(a, y + 0.0002, d)
                b.box(o + u * w / 2 + v * (h / 2) - n * t / 2 + UP * t * math.sin(th), (w / 2, h / 2, t / 2), "paper", r=0.001, R=np.stack([u, v, n], 1))
                sheet(b, o + UP * t * math.sin(th) + n * 0.0006, u, v, w, nm, "print_gloss", n=(2, 2))
            a += w + float(r.uniform(0.03, 0.10))


plain("window_cloth", (0.085, 0.020, 0.024), 0.95, noise=0.06, scale=30)

def _teak(m):
    """Furniture of the reading corner: oiled teak that has browned, rubbed pale where arms and trousers go, darker in the corners."""
    n = Refit(m)
    c, r, nn, p = n.take("Base Color"), n.take("Roughness"), n.take("Normal"), n.objpos()
    k = n.new("ShaderNodeSeparateColor", {0: c}, mode="HSV")
    wood = n.ramp(k.outputs[1], 0.35, 0.60)
    w = n.mix(n.hsv(c, h=0.497, s=0.80, v=0.62), (0.085, 0.048, 0.024), n.math("MULTIPLY", n.ramp(n.noise(9, p, 6, 0.65), 0.45, 0.75), 0.45))
    q = n.hsv(c, s=0.9, v=n.ramp(n.noise(14, p, 6, 0.7), 0.3, 0.7, 0.72, 1.02))
    n.give(Base_Color=n.mix(q, w, wood), Roughness=n.math("ADD", n.grey(r), n.ramp(n.noise(22, p, 6, 0.7), 0.35, 0.70, -0.08, 0.14)), Normal=nn)


def _pot(m):
    """Terracotta that is watered: pale lime and salt from below, dark damp foot, chipped rim."""
    n = Refit(m)
    c, r, nn, p = n.take("Base Color"), n.take("Roughness"), n.take("Normal"), n.objpos()
    z = n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[2]
    k = n.new("ShaderNodeSeparateColor", {0: c}, mode="HSV")
    clay = n.ramp(k.outputs[1], 0.45, 0.62)
    b = n.hsv(c, s=0.72, v=n.ramp(n.noise(6, p, 6, 0.65), 0.3, 0.7, 0.62, 0.88))
    lime = n.math("MULTIPLY", n.ramp(n.math("ADD", n.noise(7, p, 9, 0.70), n.ramp(z, 0.10, 0.36, 0.10, -0.06)), 0.50, 0.66), n.ramp(n.noise(70, p, 6, 0.7), 0.30, 0.62, 0.25, 0.85))
    b = n.mix(b, (0.46, 0.40, 0.33), n.math("MULTIPLY", lime, 0.72))
    b = n.mix(b, (0.095, 0.070, 0.048), n.math("MULTIPLY", n.ramp(n.math("ADD", z, n.ramp(n.noise(14, p, 5), 0.3, 0.7, -0.03, 0.03)), 0.075, 0.01), 0.55))
    n.give(Base_Color=n.mix(c, b, clay), Roughness=n.math("ADD", n.grey(r), n.math("MULTIPLY", lime, 0.12)), Normal=n.bump(lime, 0.0004, 0.4, nn))


_u |= dict(coffeetable=units.coffeetable, armchair=units.armchair, tubplant=units.tubplant, tubplant_b=units.tubplant_b)
SOFT = dict(coffeetable=lambda: _once(_u["coffeetable"](), _teak), armchair=lambda: _once(_u["armchair"](), _teak, "legs"),
            tubplant=lambda: _once(_u["tubplant"](), _pot, "_pot"), tubplant_b=lambda: _once(_u["tubplant_b"](), _pot, "_pot"))
def _awning(m):
    """Market umbrella after six summers: tide marks of the rain inside the edge, dust and soot in the folds along the ribs, a hem darkened by hands,
    green towards the top where it stays damp, one patch sewn on."""
    n = Nodes(m)
    f = bl.tex_files("acg/Fabric030_1K")
    p = n.objpos()
    s = n.new("ShaderNodeSeparateXYZ", {0: p})
    x, y, z = s.outputs
    ax, ay = n.math("ABSOLUTE", x), n.math("ABSOLUTE", y)
    rim = n.math("DIVIDE", n.math("MAXIMUM", ax, ay), 1.35)
    lo, hi = n.math("MINIMUM", ax, ay), n.math("MAXIMUM", ax, ay)
    rib = n.math("MINIMUM", lo, n.math("MULTIPLY", n.math("SUBTRACT", hi, lo), 0.7071))                  # distance to the next rib
    q = n.noise(3.2, p, 8, 0.68)
    c = n.hsv((0.60, 0.525, 0.405, 1.0), v=n.ramp(n.noise(1.7, p, 6, 0.6), 0.3, 0.7, 0.84, 1.05))
    t = None
    for lev, wd, k in ((0.93, 0.055, 0.60), (0.80, 0.040, 0.40), (0.62, 0.035, 0.28)):                    # tide marks: sharp outside, soft inside
        d = n.math("SUBTRACT", n.math("ADD", rim, n.ramp(q, 0.25, 0.75, -0.13, 0.13)), lev)
        a = n.math("MULTIPLY", n.math("MULTIPLY", n.ramp(d, -wd, 0.0), n.math("LESS_THAN", d, 0.0)), n.math("MULTIPLY", k, n.ramp(n.noise(2.1, p, 2), 0.38, 0.58)))
        t = a if t is None else n.math("MAXIMUM", t, a)
    c = n.mix(c, (0.255, 0.185, 0.105), t)
    fold = n.math("MULTIPLY", n.ramp(n.math("ADD", rib, n.ramp(n.noise(9, p, 7, 0.7), 0.3, 0.7, -0.05, 0.05)), 0.11, 0.0), n.ramp(n.noise(2.6, p, 5), 0.3, 0.7, 0.35, 1.0))
    c = n.mix(c, (0.215, 0.180, 0.135), n.math("MULTIPLY", fold, 0.55))
    run = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.new("ShaderNodeCombineXYZ", {0: n.math("ARCTAN2", y, x), 1: rim, 2: 0.0}).outputs[0], "Scale": (22.0, 1.6, 1.0)}).outputs[0], 5, 0.62)
    c = n.mix(c, (0.270, 0.225, 0.160), n.math("MULTIPLY", n.ramp(run, 0.54, 0.74), n.ramp(rim, 0.15, 1.0, 0.15, 0.55)))
    c = n.mix(c, (0.150, 0.165, 0.085), n.math("MULTIPLY", n.ramp(n.noise(5.0, p, 9, 0.72), 0.50, 0.72), n.ramp(rim, 0.55, 0.05, 0.0, 0.42)))
    hem = n.math("MULTIPLY", n.ramp(z, 2.125, 2.03), n.ramp(n.noise(4.0, p, 6, 0.65), 0.32, 0.62, 0.25, 1.0))                                                   # valance
    c = n.mix(c, (0.205, 0.160, 0.110), n.math("MULTIPLY", hem, 0.62))
    ex, ey = n.math("ABSOLUTE", n.math("SUBTRACT", x, -0.92)), n.math("ABSOLUTE", n.math("SUBTRACT", y, 0.42))      # patch and its stitches
    e = n.math("MAXIMUM", n.math("DIVIDE", ex, 0.085), n.math("DIVIDE", ey, 0.120))
    patch = n.math("LESS_THAN", e, 1.0)
    c = n.mix(c, n.hsv(c, h=0.51, s=0.70, v=1.22), patch)
    seam = n.math("MULTIPLY", n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", e, 0.93)), 0.022, 0.008), n.math("GREATER_THAN", n.math("SINE", n.math("MULTIPLY", n.math("ADD", x, y), 2 * math.pi / 0.006)), -0.2))
    c = n.mix(c, (0.20, 0.15, 0.10), n.math("MULTIPLY", seam, 0.8))
    c = n.mix(c, (0.24, 0.20, 0.15), n.math("MULTIPLY", n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", e, 1.0)), 0.05, 0.0), 0.5))
    nn = n.bump(n.math("ADD", patch, n.math("MULTIPLY", n.noise(2.4, n.new("ShaderNodeMapping", {"Vector": p, "Scale": (1, 1, 0.3)}).outputs[0], 4), 12.0)), 0.0016, 0.6, n.normal(f["normal"], n.uv(0.35), 0.5))
    a = n.new("ShaderNodeBsdfDiffuse", {"Color": c, "Roughness": 0.4, "Normal": nn})
    b = n.new("ShaderNodeBsdfTranslucent", {"Color": n.hsv(c, s=1.15), "Normal": nn})
    n.surface(n.new("ShaderNodeMixShader", {0: 0.30, 1: a, 2: b}))


MATS["canvas"] = _awning
UNITS = dict(carton=carton, parcel=parcel, cabinet1=cabinet1, cabinet2=cabinet2, bin=bin_, ball=ball, table=table, chair=chair, board=board, crate=crate, wetsign=wetsign)
units.BUILD.update(UNITS | SOFT)


def back_path(v, rear, front):
    """Path over the back rest of the cafe chair (v: its vertices): rear, hanging, from `rear` m below the top; over it; down the front to z = front."""
    z = np.linspace(0.62, 0.845, 8)
    f = np.array([v[np.abs(v[:, 2] - q) < 0.022][:, 0].max() for q in z])
    k = np.polyfit(z, f, 1)
    k[1] += float((f - np.polyval(k, z)).max()) + 0.001
    top, back = float(v[:, 2].max()), float(v[:, 0].min())
    d = np.array([q for q in (0.02, 0.06, 0.12, 0.2, 0.28, 0.36, 0.44, 0.5) if q < rear - 0.02] + [rear])[::-1]
    return [(back - 0.003, top - q) for q in d] + [(back - 0.003, top - 0.002), ((np.polyval(k, top) + back) / 2, top + 0.004)] + [(np.polyval(k, q), q) for q in np.linspace(top - 0.002, front, 10)]


def _drill(m):
    """Jacket of cotton drill, washed often: pale at the seams and edges, a twill one feels more than sees."""
    n = Nodes(m)
    p, u = n.objpos(), n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
    tw = n.math("SINE", n.math("MULTIPLY", n.math("ADD", u.outputs[0], u.outputs[1]), 2 * math.pi / 0.0016))
    c = n.hsv((0.060, 0.066, 0.048, 1.0), v=n.math("ADD", n.ramp(n.noise(10, p, 6, 0.65), 0.3, 0.7, 0.78, 1.22), n.math("MULTIPLY", tw, 0.05)))
    e = n.ramp(n.attr("tint"), 0.3, 1.0)
    c = n.mix(c, (0.155, 0.155, 0.120), n.math("MULTIPLY", e, n.ramp(n.noise(60, p, 5, 0.7), 0.35, 0.65, 0.2, 0.75)))
    y = n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[1]
    seam = n.ramp(n.math("ABSOLUTE", n.math("ADD", y, n.ramp(n.noise(7, p, 2), 0.3, 0.7, -0.004, 0.004))), 0.0022, 0.0006)
    c = n.mix(c, (0.030, 0.032, 0.024), n.math("MULTIPLY", seam, 0.7))
    h = n.math("ADD", n.math("MULTIPLY", tw, 0.12), n.math("ADD", n.math("MULTIPLY", seam, -0.8), n.math("MULTIPLY", n.noise(45, p, 5, 0.6), 1.4)))
    n.bsdf(c, 0.92, 0.0, n.bump(h, 0.0012, 0.7), Specular_IOR_Level=0.2, Sheen_Weight=0.12)


MATS["drill"] = _drill


def drop(b, me, gap=0.0003):
    """Lets everything in the builder b sink straight down onto the mesh `me` until it rests."""
    v, t = bl.arrays(me)
    q = b.mesh("falling")
    w, f = bl.arrays(q)
    A, B = (BVHTree.FromPolygons(x.tolist(), y.tolist(), all_triangles=True) for x, y in ((v, t), (w, f)))
    d = [A.ray_cast(mathutils.Vector(p), mathutils.Vector((0, 0, -1)), 0.05)[3] for p in w.tolist()] + [B.ray_cast(mathutils.Vector(p), mathutils.Vector((0, 0, 1)), 0.05)[3] for p in v.tolist()]
    dz = min(x for x in d if x is not None) - gap
    while A.overlap(BVHTree.FromPolygons((w - (0, 0, dz)).tolist(), f.tolist(), all_triangles=True)):    # an edge on an edge
        dz -= 0.0002
    b.V = [np.asarray(x) - (0, 0, dz) for x in b.V]
    bpy.data.meshes.remove(q)
    return dz


def jacket(b, v):
    """A jacket laid over the back of the cafe chair, its sleeves hanging behind. Returns the boxes (centre, half sizes, turn about y) for the physics."""
    r = np.random.default_rng(31)
    folded(b, back_path(v, 0.47, 0.50), 0.395, "drill", t=0.024, seed=31, wave=0.011, free=0.40)
    top, back = float(v[:, 2].max()), float(v[:, 0].min())
    n = 48
    a = np.linspace(0, 2 * math.pi, 37)
    for s in (-1, 1):
        q = np.linspace(0, 1, n)
        ln = 0.50 + 0.03 * s
        z = top - 0.035 - ln * q
        x = back - 0.036 - 0.020 * np.sin(math.pi * np.clip(q * 1.2, 0, 1)) - 0.010 * q
        y = s * (0.150 + 0.030 * q + 0.012 * np.sin(5 * q + s))
        G = np.zeros((n, len(a), 3))
        f = r.uniform(0, 6.28, 5)
        for i in range(n):
            w = 0.062 - 0.016 * q[i] + 0.003 * math.sin(9 * q[i] + f[0])
            d = 0.020 + 0.006 * math.sin(math.pi * q[i])
            fold = 1 + 0.10 * np.sin(3 * a + 11 * q[i] + f[1]) + 0.16 * (0.5 + 0.5 * math.sin(38 * q[i] + 2.2 * math.sin(9 * q[i] + f[2]))) * np.sin(2 * a + 4 * q[i])
            if q[i] > 0.93:                                   # cuff
                fold = fold * 0 + 1.08
            g = min(1.0, 0.25 + q[i] * 9)
            G[i] = np.stack([x[i] - np.maximum(-0.6, np.sin(a)) * d * fold * g, y[i] + s * np.cos(a) * w * fold, np.full(len(a), z[i]) + 0.004 * np.sin(a + f[3])], 1)
        t = np.zeros((n, len(a)))
        t[-3:] = 1.0
        b.sheet(G, "drill", np.stack(np.broadcast_arrays((a * 0.045)[None], (ln * q)[:, None]), -1), flip=s > 0, tint=t.ravel())
        b.sheet(np.stack([G[-1], G[-1] * 0.8 + G[-1].mean(0) * 0.2 + (0, 0, 0.02)], 0), "drill", flip=s > 0)
        b.sheet(np.stack([G[0], np.tile(G[0].mean(0), (len(a), 1))], 0), "drill", flip=s < 0)
    P = np.concatenate(b.V)
    out = []
    k = np.polyfit([0.62, 0.845], [v[np.abs(v[:, 2] - q) < 0.022][:, 0].max() for q in (0.62, 0.845)], 1)
    rear, over = P[:, 0] < (np.polyval(k, P[:, 2]) + back) / 2, P[:, 2] >= top - 0.012
    for sel, th in ((rear & ~over, 0.0), (~rear & ~over, math.atan(k[0])), (over, 0.0)):
        q = P[sel] @ ry(th)
        lo, hi = q.min(0), q.max(0)
        out.append([(ry(th) @ ((lo + hi) / 2)).round(4).tolist(), ((hi - lo) / 2).round(4).tolist(), round(th, 4)])
    return out


AGES = (0.62, 0.95, 0.50, 0.78, 0.58, 0.10, 1.0, 0.52, 0.86, 0.45, 0.72, 0.60)


def build(coll):
    """Single things that belong to no other file. Every table and chair gets its age. chair21 wears a jacket: same object, its own mesh (campus.py knows the boxes)."""
    for i, t in enumerate([t for t in L.THINGS if t[1] in ("chair", "table") and t[0] in bpy.data.objects]):
        bpy.data.objects[t[0]]["age"] = AGES[(5 * i + 1) % len(AGES)]
    o = bpy.data.objects.get("chair21")
    if o:
        b = MB(48)
        q = jacket(b, bl.arrays(o.data)[0].astype(float))
        q = [[[c[0], c[1], round(c[2] - dz, 4)], h, a] for dz in (drop(b, o.data),) for c, h, a in q]
        print("jacket on chair21, boxes [centre, half sizes, turn about y]:", q)
        me = o.data.copy()
        a, c = bpy.data.objects.new("a", me), bpy.data.objects.new("c", b.mesh("jacket"))
        o.data = bl.join([a, c], "unit_chair_jacket").data
