"""Trees grown branch by branch with leaves cut from scans (meshes, no transparency), planters, the small park across the street."""
import json
import math
import os

import bpy
import numpy as np

import bl
import layout as L
from bl import MATS, MB, Nodes, pbr, plain, unit
from ground import masonry

_L = None


def outlines(name):
    global _L
    if _L is None:
        _L = json.load(open(os.path.join(bl.ASSETS, "derived", "leaves.json")))
    return [np.array(p) for p in _L[name]["polys"]]


def _leafmat(key, hue, sat, val, trans=0.50, rough=0.62, spec=0.25, vary=0.05, turn=None):
    """Leaf: matt, a little shiny on the upper side only, paler below; about as much light goes through as comes back, yellower.
    `tint` is the shade of the single leaf; beyond 1.0 it has begun to turn (turn = its colour then)."""
    def build(m):
        n = Nodes(m)
        f = bl.tex_files(key)
        t = n.attr("tint")
        tex = n.img(f["color"], n.uv(1.0))
        c = n.hsv(tex, h=n.math("MULTIPLY_ADD", t, vary, hue), s=n.math("MULTIPLY_ADD", t, 0.06, sat), v=n.math("MULTIPLY_ADD", t, 0.20, val))
        if turn:
            c = n.mix(c, n.mix(n.hsv(tex, s=0.0, v=1.9), turn, 1.0, "MULTIPLY"), n.ramp(t, 0.95, 1.35, 0.0, 0.85))
        back = n.new("ShaderNodeNewGeometry").outputs["Backfacing"]
        top = n.mix(c, n.hsv(c, s=0.72, v=1.22), back)
        a = n.bsdf(top, n.ramp(back, 0.0, 1.0, rough, 0.85), 0.0, None, False, Specular_IOR_Level=spec)
        b = n.new("ShaderNodeBsdfTranslucent", {"Color": n.hsv(c, h=0.488, s=1.12, v=1.65)})
        n.surface(n.new("ShaderNodeMixShader", {0: trans, 1: a, 2: b}))
    return build


MATS["leaf_tree"] = _leafmat("acg/LeafSet024_2K", 0.490, 0.86, 0.58, turn=(0.62, 0.42, 0.07))
MATS["leaf_tree2"] = _leafmat("acg/LeafSet014_2K", 0.492, 0.80, 0.44, turn=(0.60, 0.40, 0.08))
pbr("bark", "acg/Bark012_2K", 0.7, val=0.85, sat=0.7, macro=0.08, nstr=1.2)
pbr("corten", "acg/Rust007_2K", 1.3, val=0.62, sat=0.85, macro=0.12, nstr=0.4, rough=(0.45, 1.0), metal=0.0, spec=0.3)
pbr("soil", "acg/Ground037_2K", 0.8, val=0.30, sat=0.6, macro=0.10, nstr=1.4)
pbr("lawn", "acg/Ground037_2K", 1.9, val=0.80, sat=1.05, macro=0.15, nstr=1.2)


def blades(name, ns=5):
    """Low mesh of every leaf of a scan: stations along the midrib with the width left and right; petiole at the lower end."""
    out = []
    for p in outlines(name):
        v0, v1 = p[:, 1].min(), p[:, 1].max()
        q = np.vstack([p, p[:1]])
        S = []
        for s in np.linspace(0.16, 0.97, ns):
            y = v0 + (v1 - v0) * s
            xs = [a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) for a, b in zip(q[:-1], q[1:]) if (a[1] - y) * (b[1] - y) < 0]
            S.append((y, min(xs), max(xs)) if len(xs) > 1 else (y, p[:, 0].mean(), p[:, 0].mean()))
        S = np.array(S)
        mid = np.linspace((S[0, 1] + S[0, 2]) / 2, (S[-1, 1] + S[-1, 2]) / 2, ns)
        uv = np.concatenate([np.stack([S[:, 1], S[:, 0]], 1), np.stack([mid, S[:, 0]], 1), np.stack([S[:, 2], S[:, 0]], 1)])
        ln = v1 - v0
        x = (uv[:, 0] - np.tile(mid, 3)) / ln
        y = (uv[:, 1] - v0) / ln
        out.append((x, y, uv))
    F = [[i + k * ns, i + 1 + k * ns, i + 1 + (k + 1) * ns, i + (k + 1) * ns] for k in range(2) for i in range(ns - 1)]
    return out, np.array(F)[:, ::-1]


def leaves(b, P, D, size, mat, name, r, droop=0.35, shade=0.0):
    """Leaves at the points P growing in direction D: blades turn to the light, folded along the midrib, curved."""
    B, F = blades(name)
    n = len(P)
    kind = r.integers(0, len(B), n)
    up = unit(np.array([0, 0, 1.0]) + r.normal(0, 0.45, (n, 3)))
    d = unit(D + r.normal(0, 0.35, (n, 3)) + np.array([0, 0, -droop]))
    s = unit(np.cross(d, up))
    nn = np.cross(s, d)
    sz = size * np.clip(r.lognormal(-0.10, 0.28, n), 0.42, 1.45)
    fold = r.uniform(0.15, 0.55, n)
    curl = r.uniform(-0.05, 0.35, n)
    tint = np.clip(r.normal(0, 0.42, n) + shade, -1.3, 1.5)
    for k, (x, y, uv) in enumerate(B):
        m = np.flatnonzero(kind == k)
        X, Y = x[None], y[None]
        Z = np.abs(X) * fold[m, None] - curl[m, None] * Y ** 2
        V = P[m, None] + sz[m, None, None] * (X[..., None] * s[m, None] + (Y[..., None]) * d[m, None] + Z[..., None] * nn[m, None])
        N = unit(nn[m, None] - np.sign(X)[..., None] * 0.35 * s[m, None])
        f = (F[None] + (np.arange(len(m)) * len(x))[:, None, None]).reshape(-1, 4)
        b.raw(V.reshape(-1, 3), f, mat, np.tile(uv, (len(m), 1)), N.reshape(-1, 3), np.repeat(tint[m], len(x)), uvoff=False)


def tree(name, seed, stem=2.15, top=4.3, crown=1.25, r0=0.052, limbs=13, subs=8, twigs=9, per=19, leaf=0.062, mat="leaf_tree", src="LeafSet024", seg=10):
    """Stem, limbs, branches, twigs. Every branch starts on its parent and bends to the light; the crown is an egg."""
    r = np.random.default_rng(seed)
    b = MB(seed)
    k = 9
    zs = np.linspace(-0.02, top * 0.93, k)
    w = np.cumsum(r.normal(0, 0.022 * top / 4, (k, 2)), 0) * np.linspace(0, 1, k)[:, None]
    S = np.column_stack([w, zs])
    rad = r0 * (1 - 0.80 * (zs / zs[-1]).clip(0, 1) ** 1.2) * (1 + 0.45 * np.exp(-zs / (0.06 * top)))
    b.tube(S, rad, "bark", seg + 4, caps=False)
    at = lambda t: np.array([np.interp(t, zs, S[:, i]) for i in range(3)])                                 # noqa: E731
    mid, hz = (stem + top) / 2 + 0.05 * top, (top - stem) / 2 * 1.05

    def reach(z):                                             # crown radius at a height
        q = (z - mid) / hz
        return crown * math.sqrt(max(0.05, 1 - min(1.0, q * q)))

    def branch(p, d, ln, ra, wig, lift):
        n = 5
        Q, q, e = [p], p, unit(d)
        for i in range(n):
            e = unit(e + r.normal(0, wig, 3) + np.array([0, 0, lift]))
            q = q + e * ln / n
            Q.append(q)
        return np.array(Q), e
    TP, TD, TS = [], [], []
    g = 2.39996
    lump = [(r.normal(0, 1.0, 3) * (1.7 / crown), float(r.uniform(0, 6.28))) for _ in range(5)]            # thin and dense parts of the crown
    for i in range(limbs):
        t = stem * 0.96 + (top * 0.90 - stem * 0.96) * (i + 0.3) / limbs
        p = at(t)
        a = i * g + r.uniform(-0.3, 0.3)
        el = 0.25 + 0.75 * (i / limbs)
        z_end = t + 0.35 * reach(t)
        ln = max(0.25, reach(min(z_end, top * 0.97)) * (r.uniform(0.80, 1.12) if r.random() < 0.75 else r.uniform(0.50, 0.75))) / math.cos(min(el, 1.0)) ** 0.5
        ra = np.interp(t, zs, rad) * 0.55
        Q, _ = branch(p, np.array([math.cos(a) * math.cos(el), math.sin(a) * math.cos(el), math.sin(el)]), ln, ra, 0.10, 0.04)
        b.tube(Q, np.linspace(ra, ra * 0.30, len(Q)), "bark", 8, caps=False)
        for j in range(subs):
            s = 0.22 + 0.78 * (j + r.uniform(0.2, 0.9)) / subs
            p2 = np.array([np.interp(s * (len(Q) - 1), np.arange(len(Q)), Q[:, c]) for c in range(3)])
            ax = unit(Q[-1] - Q[0])
            o = unit(np.cross(ax, r.normal(0, 1, 3)))
            d2 = unit(ax * 0.55 + o * 0.9 + np.array([0, 0, 0.18]))
            l2 = ln * r.uniform(0.28, 0.48) * (1.15 - 0.5 * s)
            r2 = max(0.0022, ra * 0.42 * (1 - 0.55 * s))
            Q2, _ = branch(p2, d2, l2, r2, 0.16, 0.05)
            b.tube(Q2, np.linspace(r2, r2 * 0.4, len(Q2)), "bark", 5, caps=False)
            thin = sum(math.sin(float(w @ Q2[-1]) + c) for w, c in lump) / 2.2
            some = twigs if thin > -0.35 else max(1, int(twigs * (1.0 + 0.9 * (thin + 0.35))))
            tone = float(r.normal(0, 0.30))
            for h in range(some):
                s2 = (h + r.uniform(0.3, 1.0)) / some
                p3 = np.array([np.interp(s2 * (len(Q2) - 1), np.arange(len(Q2)), Q2[:, c]) for c in range(3)])
                d3 = unit(unit(Q2[-1] - Q2[0]) * 0.6 + r.normal(0, 0.7, 3) + np.array([0, 0, 0.12]))
                l3 = l2 * r.uniform(0.38, 0.80)
                r3 = max(0.0012, r2 * 0.4)
                e3 = p3 + d3 * l3 + np.array([0, 0, -0.10 * l3])
                b.tube([p3, (p3 + e3) / 2 + np.array([0, 0, 0.03 * l3]), e3], [r3, r3 * 0.8, r3 * 0.5], "bark", 3, caps=False)
                u = np.linspace(0.12, 1.0, per)
                q = p3 + (e3 - p3) * u[:, None]
                sd = unit(np.cross(d3, (0, 0, 1.0)))
                TP.append(q)
                TS.append(np.full(per, tone + float(r.normal(0, 0.15))))
                TD.append(d3 * 0.5 + sd * np.where(np.arange(per) % 2, 1, -1)[:, None] * 0.8)
    P, D = np.concatenate(TP), np.concatenate(TD)
    keep = (P[:, 2] > stem * 0.93) & (r.random(len(P)) > 0.10)
    leaves(b, P[keep], D[keep], leaf, mat, src, r, shade=np.concatenate(TS)[keep])
    return b.mesh(name)


def planters(coll):
    P = L.PLANTER
    h, H, t = P["half"], P["h"], P["t"]
    b = MB(300)                                              # sheet steel box with a folded rim, soil inside
    for s in (-1, 1):
        b.abox(s * h - (t if s > 0 else 0), s * h + (t if s < 0 else 0), -h, h, 0, H, "corten", r=0.0015)
        b.abox(-h + t + 0.0002, h - t - 0.0002, s * h - (t if s > 0 else 0), s * h + (t if s < 0 else 0), 0, H, "corten", r=0.0015)
    rim = 0.045
    for s in (-1, 1):
        b.abox(s * (h - t) - (rim if s > 0 else 0), s * (h - t) + (rim if s < 0 else 0), -h + t, h - t, H - t, H - 0.0002, "corten", r=0.0015)
        b.abox(-h + t + rim + 0.0005, h - t - rim - 0.0005, s * (h - t) - (rim if s > 0 else 0), s * (h - t) + (rim if s < 0 else 0), H - t, H - 0.0002, "corten", r=0.0015)
    g = np.linspace(-h + t + 0.001, h - t - 0.001, 26)
    X, Y = np.meshgrid(g, g, indexing="ij")
    r = np.random.default_rng(31)
    Z = H - 0.075 + 0.05 * np.exp(-(X ** 2 + Y ** 2) / 0.05) + r.normal(0, 0.005, X.shape)
    b.sheet(np.stack([X, Y, Z], -1), "soil")
    me = b.mesh("planter_box")
    T = [tree("tree_a", 5), tree("tree_b", 6, crown=1.18, top=4.15), tree("tree_c", 9, crown=1.22, top=4.45)]
    f, v = bl.gltf("fern_02"), bl.gltf("periwinkle_plant")
    under = [f["fern_02_b"], f["fern_02_a"], f["fern_02_d"]] + [v[f"periwinkle_plant_0{i}_LOD0"] for i in (1, 2, 3, 4)]
    U = []
    for o in under:                                          # origin at the root
        w, _ = bl.arrays(o.data)
        lo = w[w[:, 2] < w[:, 2].min() + 0.05]
        c = lo.mean(0)
        bl.move(o.data, bl.EYE, (-c[0], -c[1], 0))
        w, _ = bl.arrays(o.data)
        U.append((o.data, float(np.hypot(w[:, 0], w[:, 1]).max())))
    for i, (x, y) in enumerate(L.PLANTERS):
        z = L.planter_z(i)
        for n, m, dz in ((f"planter{i}", me, 0.0), (f"tree{i}", T[i % 3], H - 0.03)):
            o = bpy.data.objects.new(n, m)
            o.location = (x, y, z + dz)
            if n.startswith("tree"):
                o.rotation_euler = (0, 0, 1.3 * i)
            coll.objects.link(o)
        r = np.random.default_rng(60 + i)
        spots = [(-0.24, -0.22), (0.23, -0.24), (0.25, 0.22), (-0.22, 0.25), (0.0, 0.29), (-0.30, 0.0), (0.02, -0.30), (0.30, 0.0)]
        for j, (dx, dy) in enumerate(spots):
            k = int(r.integers(0, 3)) if j < 3 else int(r.integers(3, 7))
            m, R = U[k]
            lim = h - max(abs(dx), abs(dy)) + (0.06 if k < 3 else 0.0)
            s = min(1.0, lim / R) if k < 3 else min(1.0, max(0.55, lim / R))
            o = bpy.data.objects.new(f"plant{i}_{j}", m)
            o.location = (x + dx, y + dy, z + H - 0.075 + 0.05 * math.exp(-(dx * dx + dy * dy) / 0.05) - 0.004)
            o.scale = (s, s, s)
            o.rotation_euler = (0, 0, float(r.uniform(0, 6.28)))
            coll.objects.link(o)


def park(coll):
    b = MB(320)
    x1, y1 = L.X_WEST, -3.60
    b.quad([(-34, -48, L.Z1 - 0.02), (x1 - 0.3, -48, L.Z1 - 0.02), (x1 - 0.3, y1, L.Z1 - 0.02), (-34, y1, L.Z1 - 0.02)], "lawn")
    y = -47.0
    i = 0
    y1 -= 0.03
    while y < y1 - 0.01:                                     # low wall with a coping
        e = min(y1 - 0.002, y + 1.2)
        b.abox(x1 - 0.30, x1, y + 0.002, e - 0.002, 0.89, 0.95, "coping", r=0.006, tint=float(b.r.uniform(-1, 1)))
        y, i = e, i + 1
    masonry(b, x1 - 0.285, x1 - 0.015, -47, y1 - 0.002, 0.0, 0.8895, "wall_old")
    b.obj("park_wall", coll)
    big = [tree("tree_big_a", 21, stem=2.6, top=8.6, crown=3.0, r0=0.16, limbs=17, subs=13, twigs=12, per=22, leaf=0.105, mat="leaf_tree2", src="LeafSet014", seg=12),
           tree("tree_big_b", 22, stem=2.3, top=7.4, crown=2.7, r0=0.14, limbs=16, subs=13, twigs=12, per=22, leaf=0.100, mat="leaf_tree", src="LeafSet024", seg=12)]
    r = np.random.default_rng(33)
    spots = [(-10.6, -9.0), (-11.5, -16.5), (-9.9, -24.0), (-11.0, -32.0), (-10.2, -40.5), (-17.5, -8.0), (-18.5, -15.0), (-17.0, -23.0), (-18.0, -31.0), (-17.5, -39.0), (-25.0, -11.0), (-25.5, -19.0), (-24.5, -27.5), (-25.0, -36.0)]
    for i, (x, y) in enumerate(spots):
        o = bpy.data.objects.new(f"park_tree{i}", big[i % 2])
        s = float(r.uniform(0.92, 1.18))
        o.location, o.scale, o.rotation_euler = (x, y, L.Z1 - 0.05), (s, s, s), (0, 0, float(r.uniform(0, 6.28)))
        coll.objects.link(o)


def build(coll):
    planters(coll)
    park(coll)
