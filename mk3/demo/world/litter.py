"""Fallen leaves, cigarette ends, scraps, weeds in the joints: everything laid on the finished ground and turned to its slope."""
import json
import math
import os

import bpy
import mathutils
import mathutils.bvhtree
import numpy as np
from mathutils.geometry import delaunay_2d_cdt

import bl
import layout as L
from bl import MATS, MB, Nodes, plain, unit
from green import _leafmat, outlines
from street_things import tree_of

GROUND = ("street", "street_patch", "manhole", "gutter", "gully", "kerb", "setts", "pavement_slabs", "square_slabs", "stairs", "ramp", "pavement_far", "drain", "square_bed", "pavement_bed", "kerb_opposite", "lobby_floor", "lobby_mat")
for _n, _k in (("fallen_maple", "LeafSet027"), ("fallen_field", "LeafSet028"), ("fallen_oak", "LeafSet030")):
    MATS[_n] = _leafmat(f"acg/{_k}_2K", 0.485, 0.80, 0.55, trans=0.22, rough=0.65, spec=0.25, vary=0.02)
for _n, _k, _h, _s, _v in (("fallen_beech", "LeafSet024", 0.372, 0.85, 0.80), ("fallen_brown", "LeafSet024", 0.342, 0.58, 0.44), ("fallen_green", "LeafSet024", 0.460, 0.62, 0.55)):
    MATS[_n] = _leafmat(f"acg/{_k}_2K", _h, _s, _v, trans=0.22, rough=0.7, spec=0.2, vary=0.02)
plain("leaf_stalk", (0.16, 0.085, 0.040), 0.7, noise=0.1, scale=60)
plain("cig_paper", (0.50, 0.44, 0.35), 0.9, noise=0.35, scale=260, wear=(0.24, 0.17, 0.10), tintk=0.35)
plain("cig_filter", (0.42, 0.22, 0.085), 0.9, noise=0.35, scale=320, wear=(0.55, 0.40, 0.24), tintk=0.35)
plain("cig_core", (0.40, 0.31, 0.19), 0.95, noise=0.3, scale=500, tintk=0.3)
plain("ash", (0.045, 0.043, 0.042), 0.95, noise=0.2, scale=300)
plain("cap", (0.45, 0.33, 0.10), 0.30, 0.9, noise=0.10, scale=100)


def _keepout():
    """Things that stand on the ground: (x, y, radius) circles and boxes to keep litter from under feet and out of walls."""
    return L.footprint(0.25)


def blocked(F, x, y, m):
    for k, a, b, hx, hy, yaw in F:
        dx, dy = x - a, y - b
        if k == "disc":
            if dx * dx + dy * dy < (hx + m) ** 2:
                return True
        else:
            c, s = math.cos(yaw), math.sin(yaw)
            if abs(c * dx + s * dy) < hx + m and abs(-s * dx + c * dy) < hy + m:
                return True
    return False


def _lying(key, gain, own=False):
    """Leaf on the ground in autumn. tint = stage of the leaf (0 still green, 0.35 yellow, 0.6 ochre, 1 brown) + 0.3 at its rim, where it dries
    first; brown spots eat inwards. own: the scan is an autumn leaf already, only the brown is added."""
    def build(m):
        n = Nodes(m)
        f = bl.tex_files(f"acg/{key}_2K")
        v = n.uv(1.0)
        tex = n.img(f["color"], v)
        g = n.math("MULTIPLY", n.new("ShaderNodeRGBToBW", {0: tex}), gain)
        k = n.math("ADD", n.attr("tint"), n.ramp(n.noise(24, v, 5, 0.68), 0.30, 0.70, -0.24, 0.24))
        q = lambda c: n.mix(c, n.new("ShaderNodeCombineColor", {0: g, 1: g, 2: g}).outputs[0], 1.0, "MULTIPLY")                     # noqa: E731
        c = n.hsv(tex, s=0.86, v=0.80)
        if not own:
            c = n.mix(c, q((0.40, 0.265, 0.045, 1.0)), n.ramp(k, 0.12, 0.40))
            c = n.mix(c, q((0.27, 0.135, 0.038, 1.0)), n.ramp(k, 0.38, 0.68))
        c = n.mix(c, q((0.125, 0.066, 0.031, 1.0)), n.ramp(k, 0.70, 1.0, 0.0, 0.92))
        c = n.mix(c, q((0.040, 0.025, 0.017, 1.0)), n.ramp(k, 1.10, 1.32, 0.0, 0.9))
        back = n.new("ShaderNodeNewGeometry").outputs["Backfacing"]
        c = n.mix(c, n.hsv(c, s=0.72, v=1.30), back)
        nn = n.normal(f["normal"], v, 0.7) if "normal" in f else None
        c, r, nn, sp = n.rain(c, 0.62, nn, porous=0.45, spec=0.32)
        a = n.bsdf(c, r, 0.0, nn, False, Specular_IOR_Level=sp)
        n.surface(n.new("ShaderNodeMixShader", {0: 0.16, 1: a, 2: n.new("ShaderNodeBsdfTranslucent", {"Color": n.hsv(c, s=1.1, v=1.4)})}))
    return build


# scan: how often, length (m) with its spread, direction of the tip in the picture, stalk to add (share of the length), brightness of the scan, own colours
LEAVES = dict(LeafSet024=(0.46, 0.066, 0.012, (0, 1), 0.16, 3.8, False), LeafSet014=(0.27, 0.078, 0.014, (0, 1), 0.13, 2.7, False), LeafSet021=(0.12, 0.105, 0.018, (0, 1), 0.0, 2.6, True),
              LeafSet028=(0.10, 0.095, 0.020, (1, 0), 0.0, 3.5, True), LeafSet027=(0.05, 0.110, 0.015, (0, 1), 0.0, 3.3, True))
for _k, _v in LEAVES.items():
    MATS["lying_" + _k] = _lying(_k, _v[5], _v[6])


def leaf_bank():
    """Leaves as nets of triangles inside their true outline, length 1: {scan: [(along, across, rim, uv, triangles)]}, foot at -0.5."""
    out = {}
    for k, (_, _, _, tip, _, _, _) in LEAVES.items():
        asp = json.load(open(os.path.join(bl.ASSETS, "derived", "leaves.json")))[k]["aspect"]
        out[k] = []
        for p in outlines(k):
            q = p * (1, asp)
            a, w = q @ np.array(tip, float), q @ np.array((tip[1], -tip[0]), float)
            ln = max(np.ptp(a), np.ptp(w))
            P = np.column_stack([(a - (a.min() + a.max()) / 2) / ln, (w - (w.min() + w.max()) / 2) / ln])
            G = np.array([(x, y) for x in np.arange(-0.5, 0.5, 0.11) for y in np.arange(-0.5, 0.5, 0.11)])
            G = G[np.linalg.norm(G[:, None] - P[None], axis=2).min(1) > 0.045]
            M = np.linalg.lstsq(np.column_stack([P, np.ones(len(P))]), p, rcond=None)[0]
            n = len(P)
            r = delaunay_2d_cdt([mathutils.Vector(map(float, v)) for v in np.vstack([P, G])], [(i, (i + 1) % n) for i in range(n)], [], 1, 1e-6)
            W = np.array([v[:] for v in r[0]])
            T = np.array([t for t in r[2] if len(t) == 3])
            e, f = W[T[:, 1]] - W[T[:, 0]], W[T[:, 2]] - W[T[:, 0]]
            s = e[:, 0] * f[:, 1] - e[:, 1] * f[:, 0]
            T[s < 0] = T[s < 0][:, ::-1]
            T = T[np.abs(s) > 1e-9]
            rim = np.array([1.0 if any(i < n for i in o) else 0.0 for o in r[3]])
            use, inv = np.unique(T, return_inverse=True)
            W, rim = W[use], rim[use]
            out[k].append((W[:, 0], W[:, 1], rim, np.column_stack([W, np.ones(len(W))]) @ M, inv.reshape(-1, 3)))
    return out


def leaf_form(r, X, Y, size, kind):
    """A leaf in space, metres, face up: stuck (wet, flat on the stone), limp (edges up a little) or curled (dry: rolled along the midrib)."""
    u, w = X * size, Y * size
    ph = r.uniform(0, 6.28, 4)
    wave = np.sin(X * r.uniform(5, 9) + ph[0]) * np.sin(Y * r.uniform(6, 11) + ph[1])
    if kind == "stuck":
        return np.column_stack([u, w, 0.0006 * (1 + wave) + 0.045 * np.abs(w)])
    if kind == "limp":
        z = np.abs(w) * r.uniform(0.10, 0.34) + size * (0.028 * wave + r.uniform(-0.18, 0.30) * X ** 2)
        return np.column_stack([u, w, z])
    R = size * r.uniform(0.16, 0.42)                          # radius of the roll; the width stays as long as it was
    f = np.clip(w / R, -2.6, 2.6) * (1 + 0.35 * np.sin(2.2 * X + ph[2]))
    y, z = R * np.sin(f), R * (1 - np.cos(f))
    k = r.uniform(-1.6, 2.2)                                  # and the midrib is bent
    z = z + size * k * 0.5 * X ** 2 + 0.02 * size * wave
    t = r.uniform(-0.8, 0.8) * X                              # and twisted
    return np.column_stack([u, y * np.cos(t) - z * np.sin(t), y * np.sin(t) + z * np.cos(t)])


class Down:
    def __init__(self, T):
        self.T = T

    def hit(self, x, y, z=3.0):
        h = self.T.ray_cast(mathutils.Vector((x, y, z)), mathutils.Vector((0, 0, -1)), 5.0)
        return (None, None) if h[0] is None else (h[0][2], np.array(h[1]) * (1 if h[1][2] > 0 else -1))


def route_distance(x, y):
    best = 9.0
    for W in L.WAYS:
        for (a, b), (c, d) in zip(W[:-1], W[1:]):
            t = max(0.0, min(1.0, ((x - a) * (c - a) + (y - b) * (d - b)) / ((c - a) ** 2 + (d - b) ** 2)))
            best = min(best, math.hypot(x - a - t * (c - a), y - b - t * (d - b)))
    return best


def fallen(coll, D, F, X, used):
    S, kinds = leaf_bank(), list(LEAVES)
    r = np.random.default_rng(81)
    b = MB(600)
    spots = []
    for x, y in L.PLANTERS:                                   # round the trees
        for _ in range(70):
            a, q = r.uniform(0, 2 * math.pi), abs(r.normal(0.55, 0.75))
            spots.append((x + (0.5 + q) * math.cos(a) + 0.25 * q, y + (0.5 + q) * math.sin(a) + 0.3 * q))
    lines = [((2.94, -20), (2.94, 22), 170, 0.045), ((9.42, -12.3), (9.42, -3.5), 60, 0.05), ((9.42, 0.9), (9.42, 2.4), 16, 0.05), ((9.42, 5.0), (9.42, 12.8), 45, 0.05), ((19.36, -12), (19.36, 12.8), 60, 0.05),
             ((9.83, -12), (9.83, -3.5), 45, 0.05), ((9.83, 5.0), (9.83, 12.8), 45, 0.05), ((10.0, 12.9), (19.4, 12.9), 45, 0.05), ((10.0, -12.4), (19.4, -12.4), 45, 0.05), ((8.27, -3.1), (9.4, -3.1), 6, 0.03), ((8.05, 4.72), (14.0, 4.72), 26, 0.04)]
    for i in range(1, L.NSTEP):                              # inner corners of the stairs
        lines.append(((L.X_STAIR + i * L.RUN - 0.045, L.STAIR_Y[0] + 0.05), (L.X_STAIR + i * L.RUN - 0.045, L.STAIR_Y[1] - 0.05), 5, 0.02))
    for (x0, y0), (x1, y1), n, w in lines:
        for _ in range(n):
            t = r.random()
            spots.append((x0 + (x1 - x0) * t - abs(r.normal(0, w)) * (abs(x1 - x0) < 1e-6), y0 + (y1 - y0) * t - abs(r.normal(0, w)) * (abs(y1 - y0) < 1e-6)))
    for x0, x1, y0, y1, single, groups in ((3.2, 9.4, -14, 14, 70, 14), (9.9, 19.4, -12.3, 12.9, 90, 19), (-4.1, 2.7, -15, 18, 60, 7)):      # blown together in loose groups
        spots += [(r.uniform(x0, x1), r.uniform(y0, y1)) for _ in range(single)]
        for _ in range(groups):
            a, c, w, d = r.uniform(x0, x1), r.uniform(y0, y1), r.uniform(0.15, 0.55), r.uniform(0, 3.14)
            for _ in range(1 + r.poisson(7)):
                e, f = r.normal(0, w), r.normal(0, w * 0.45)
                spots.append((float(np.clip(a + e * math.cos(d) - f * math.sin(d), x0, x1)), float(np.clip(c + e * math.sin(d) + f * math.cos(d), y0, y1))))
    spots += [(r.uniform(19.9, 21.0), r.uniform(-1.6, -0.9)) for _ in range(4)]
    n = 0
    for x, y in spots:
        k = kinds[int(r.choice(len(kinds), p=[v[0] for v in LEAVES.values()]))]
        size = float(np.clip(r.normal(LEAVES[k][1], LEAVES[k][2]), 0.030, 0.140))
        if blocked(F, x, y, size * 0.55):
            continue
        c = (int(x * 8), int(y * 8))
        if any(math.hypot(x - a, y - e) < 0.45 * (size + s) for i in (-1, 0, 1) for j in (-1, 0, 1) for a, e, s in used.get((c[0] + i, c[1] + j), ())):
            continue                                         # leaves lie beside one another
        z, nn = D.hit(x, y)
        if z is None or nn[2] < 0.97:
            continue
        near = X.find_nearest(mathutils.Vector((x, y, z + 0.01)), size * 0.62 + 0.004)
        if near[0] is not None:
            continue
        X_, Y_, rim, uv, t = S[k][int(r.integers(0, len(S[k])))]
        flat = route_distance(x, y) < 0.95
        P = leaf_form(r, X_, Y_, size, "stuck" if flat or r.random() < 0.24 else "limp" if r.random() < 0.72 else "curled")
        if r.random() < 0.38:                                # the paler side up
            P = P * (1, -1, -1)
        a = float(r.uniform(0, 2 * math.pi))
        R = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        foot = P[int(np.argmin(X_))]
        stalk = LEAVES[k][4] * size * float(r.uniform(0.6, 1.8))
        if stalk > 0:                                        # stalk: a thin bent rod from the foot of the blade
            e = np.linspace(0, 1, 5)
            rod = np.column_stack([foot[0] + 0.006 * size / 0.07 - stalk * e, foot[1] + stalk * r.uniform(-0.5, 0.5) * e ** 2, foot[2] + 0.0008 + (0.0 if flat else stalk * r.uniform(-0.1, 0.5)) * e ** 1.5])
        else:
            rod = np.zeros((0, 3))
        A = np.vstack([P, rod])
        A[:, :2] = A[:, :2] @ R
        V = np.column_stack([x + A[:, 0], y + A[:, 1], A[:, 2] - (nn[0] * A[:, 0] + nn[1] * A[:, 1]) / nn[2]])
        Q = np.concatenate([V, V[t].mean(1), (V[t] + V[np.roll(t, 1, 1)]).reshape(-1, 3) / 2])
        g = [D.hit(float(v[0]), float(v[1]))[0] for v in Q]
        if any(w is None or abs(w - z) > 0.03 for w in g):
            continue                                         # would hang over an edge
        lift = max(w - v + (0.0007 if i >= len(P) and i < len(V) else 0.0) for i, (w, v) in enumerate(zip(g, Q[:, 2])))
        V[:, 2] += lift + 0.0003
        for _ in range(8):                                       # an edge of a stone between the points looked at
            if not mathutils.bvhtree.BVHTree.FromPolygons(V[:len(P)].tolist(), t.tolist()).overlap(D.T):
                break
            V[:, 2] += 0.0004
        else:
            continue
        if flat and (V[:, 2] - np.array(g[:len(V)])).max() > 0.004:
            continue
        stage = float(np.clip(r.normal(0.62, 0.27), 0.05, 1.08))
        b.raw(V[:len(P)], t, "lying_" + k, uv, None, stage + 0.30 * rim, uvoff=False)
        if stalk > 0:
            b.tube(V[len(P):], np.linspace(0.00065, 0.0010, 5), "leaf_stalk", 5)
        used.setdefault(c, []).append((x, y, size))
        n += 1
    x, y = 10.435, -0.443                                     # two of a kind lay side by side in the view down the stairs: one of them turned and smaller
    near = [i for i, v in enumerate(b.V) if math.hypot(v[:, 0].mean() - x, v[:, 1].mean() - y) < 0.07]
    if near:
        c = b.V[near[0]].mean(0) * (1, 1, 0)
        for i in near:
            b.V[i] = (b.V[i] - c) * (0.78, 0.78, 1.0) @ bl.rz(2.1).T + c
            b.N[i] = b.N[i] @ bl.rz(2.1).T
        print("  turned:", len(near), "pieces of a leaf at", c.round(3))
    b.obj("fallen_leaves", coll)
    print("  leaves", n)


def ends(coll, D, F, X, used):
    """Cigarette ends, bottle caps, torn paper: never where the robot drives."""
    r = np.random.default_rng(83)
    b = MB(610)
    spots = [(2.90 - abs(r.normal(0, 0.05)), r.uniform(-8, 9)) for _ in range(34)] + [(7.45 + r.normal(0, 0.6), -7.6 + r.normal(0, 0.7)) for _ in range(12)] + [(7.6 + r.normal(0, 0.45), -5.4 + r.normal(0, 0.45)) for _ in range(9)] + [(r.uniform(3.2, 9.3), r.uniform(-9, 9)) for _ in range(20)] + [(19.1 + r.normal(0, 0.35), 4.1 + r.normal(0, 0.3)) for _ in range(9)] + [(r.uniform(10, 19), r.uniform(-10, 9)) for _ in range(28)]
    n = 0
    for i, (x, y) in enumerate(spots):
        if route_distance(x, y) < 0.62 or blocked(F, x, y, 0.05):
            continue
        z, nn = D.hit(x, y)
        if z is None or nn[2] < 0.97:
            continue
        c = (int(x * 8), int(y * 8))
        if X.find_nearest(mathutils.Vector((x, y, z + 0.004)), 0.032)[0] is not None or any(math.hypot(x - a, y - e) < 0.6 * s + 0.028 for i_ in (-1, 0, 1) for j_ in (-1, 0, 1) for a, e, s in used.get((c[0] + i_, c[1] + j_), ())):
            continue
        used.setdefault(c, []).append((x, y, 0.04))
        a = r.uniform(0, 6.28)
        d = np.array([math.cos(a), math.sin(a), 0])
        d = d - nn * (d @ nn)
        d /= np.linalg.norm(d)
        if i % 9 == 8:                                       # bottle cap
            R = np.stack([d, np.cross(nn, d), nn], 1)
            P = np.array([x, y, z])
            g = max(D.hit(x + 0.015 * math.cos(t), y + 0.015 * math.sin(t))[0] or z for t in np.linspace(0, 6.28, 9))
            P[2] += max(0.0, g - z) + 0.0004 + 0.015 * (1 - nn[2]) + 0.0002
            b.rev([(0.0155, 0.0), (0.0145, 0.0045), (0.0125, 0.0060), (0.0001, 0.0062)], "cap", 24, c=P, R=R)
            n += 1
            continue
        # stubbed out and trodden on: squashed, bent, creased; the tint tells how long it has lain in the rain
        rad, ln, fl = 0.0038, float(r.uniform(0.002, 0.016)), 0.0195
        sq = float(np.clip(r.normal(0.62, 0.25), 0.30, 1.0))                                   # height left after a shoe
        side = np.cross(nn, d)
        bend, kink, age = float(r.normal(0, 0.10)), float(r.normal(0, 0.25)), float(r.uniform(-1, 1))
        S = np.unique(np.concatenate([np.linspace(-fl, 0, 8), np.linspace(0, ln, 6), [ln + 0.0006, ln + 0.0022]]))
        off = np.where(S < 0, bend * S, kink * S)
        C = q0 = np.array([x, y, z]) + d * S[:, None] + side * off[:, None]
        g = max((D.hit(float(p[0]), float(p[1]))[0] or z) - p[2] for e in (-1, -0.5, 0, 0.5, 1) for p in C + side * (e * 0.0052))
        jig = 1 + 0.10 * r.normal(0, 1, len(S)) * (1.2 - sq)
        h_ = rad * sq * jig * np.where(S > ln, 0.55, 1.0)
        w_ = rad * (1 + 0.42 * (1 - sq)) * (2 - jig) * np.where(S > ln, 0.72, 1.0)
        C = C + np.array([0, 0, max(g, 0) + float(h_.max()) + 0.0002])
        t = np.linspace(0, 2 * math.pi, 15)
        crown = np.stack([np.cos(t), np.sin(t)], 1)
        N = crown[None, :, :1] * side + crown[None, :, 1:] * nn
        V = C[:, None] + crown[None, :, :1] * side * w_[:, None, None] + crown[None, :, 1:] * nn * h_[:, None, None]
        N = unit(crown[None, :, :1] * side / w_[:, None, None] + crown[None, :, 1:] * nn / h_[:, None, None])
        uv = np.stack([np.broadcast_to(t * rad, V.shape[:2]), np.broadcast_to(S[:, None], V.shape[:2])], -1)
        i_, j_ = np.meshgrid(np.arange(len(S) - 1), np.arange(14), indexing="ij")
        f = np.stack([i_ * 15 + j_, i_ * 15 + j_ + 1, (i_ + 1) * 15 + j_ + 1, (i_ + 1) * 15 + j_], -1)
        mid = (S[:-1] + S[1:]) / 2
        white = r.random() < 0.25                            # white filter
        for m, k in (("cig_paper" if white else "cig_filter", mid < 0), ("cig_paper", (mid > 0) & (mid < ln)), ("ash", mid > ln)):
            b.raw(V, f[k].reshape(-1, 4), m, uv, N, age)
        for e, m in ((0, "cig_core"), (-1, "ash")):
            c0 = C[e] - d * (1 if e == 0 else -1) * 0.0003
            W = np.concatenate([[c0], V[e, :-1]])
            q = np.array([(0, 1 + k, 1 + (k + 1) % 14) if e else (0, 1 + (k + 1) % 14, 1 + k) for k in range(14)])
            b.raw(W, q, m, W[:, :2], np.broadcast_to(d * (1 if e else -1), W.shape), age)
        n += 1
    b.obj("cigarette_ends", coll)
    print("  ends", n)


OCT = np.array([(1, 0, 0), (0, 1, 0), (-1, 0, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)], float)
OCTF = np.array([(0, 1, 4), (1, 2, 4), (2, 3, 4), (3, 0, 4), (1, 0, 5), (2, 1, 5), (3, 2, 5), (0, 3, 5)])
plain("grit", (0.27, 0.24, 0.20), 0.9, tintk=0.45)
plain("twig", (0.085, 0.060, 0.040), 0.9, noise=0.15, scale=60, tintk=0.25)


def grit(coll, D, F, X, laid):
    """Sand and small stones where rain and tyres leave them: against the kerb, in the inner corners of the steps, at the foot of walls.
    None stands higher than 3 mm."""
    r = np.random.default_rng(91)
    H = L.X_KERB
    lines = [((H - 0.008, -7.0), (H - 0.008, 7.5), 5200, 0.045), ((H - 0.008, -16.0), (H - 0.008, -7.0), 900, 0.05), ((2.62, -6.0), (2.62, 6.0), 1500, 0.10), ((L.X_SQ - 0.045, -11), (L.X_SQ - 0.045, -3.5), 700, 0.04), ((L.X_SQ - 0.045, 0.9), (L.X_SQ - 0.045, 2.4), 260, 0.04),
             ((L.X_STAIR - 0.015, L.STAIR_Y[0] + 0.1), (L.X_STAIR - 0.015, L.STAIR_Y[1] - 0.1), 420, 0.035)]
    for i in range(1, L.NSTEP):
        x = L.X_STAIR + i * L.RUN - 0.010
        lines += [((x, L.STAIR_Y[0] + 0.02), (x, L.STAIR_Y[1] - 0.02), 170, 0.020)]
    P, S = [], []
    for (x0, y0), (x1, y1), n, w in lines:
        heap = np.cumsum(np.maximum(0.05, 1 + 1.3 * np.interp(np.linspace(0, 1, 200), np.linspace(0, 1, 26), r.normal(0, 0.8, 26))))             # lies in drifts
        t = np.interp(r.random(n) * heap[-1], heap, np.linspace(0, 1, 200))
        x, y = x0 + (x1 - x0) * t - np.abs(r.normal(0, w, n)), y0 + (y1 - y0) * t
        for a, c in zip(x, y):
            s = float(np.clip(r.lognormal(-7.05, 0.42), 0.0004, 0.0015))
            z, nn = D.hit(a, c)
            if z is None or z < -0.05 or nn[2] < 0.9 or blocked(F, a, c, -0.02):                    # -0.05: not down in the gully
                continue
            q = max([z] + [D.hit(a + dx, c + dy)[0] or z for dx, dy in ((s, 0), (-s, 0), (0, s), (0, -s))])
            if q - z > 0.004 or any(t_.find_nearest(mathutils.Vector((a, c, q + s)), s * 2.4)[0] is not None for t_ in (X, laid)):
                continue
            P.append((a, c, q + s * 0.62))
            S.append(s)
    P, S = np.array(P), np.array(S)
    k = len(P)
    A = r.uniform(0, 6.28, k)
    c, s_ = np.cos(A), np.sin(A)
    V = OCT[None] * r.uniform(0.6, 1.15, (k, 6, 1))
    V = np.stack([V[..., 0] * c[:, None] - V[..., 1] * s_[:, None], V[..., 0] * s_[:, None] + V[..., 1] * c[:, None], np.clip(V[..., 2], -0.6, 0.75)], -1) * S[:, None, None] + P[:, None]
    b = MB(620)
    b.raw(V.reshape(-1, 3), (OCTF[None] + np.arange(k)[:, None, None] * 6).reshape(-1, 3), "grit", None, None, np.repeat(r.normal(0, 1, k), 6))
    b.obj("lit_grit", coll)
    print("  grit", k)


def twigs(coll, D, F, X, used):
    r = np.random.default_rng(92)
    b = MB(630)
    spots = [(p[0] + r.normal(0, 0.9), p[1] + r.normal(0, 0.9)) for p in L.PLANTERS for _ in range(16)] + [(2.94 - abs(r.normal(0, 0.05)), r.uniform(-9, 9)) for _ in range(24)] + [(9.40, r.uniform(-11, -4)) for _ in range(6)]
    n = 0
    for x, y in spots:
        ln, a = float(r.uniform(0.04, 0.13)), float(r.uniform(0, 6.28) if x > 3 else r.normal(math.pi / 2, 0.35))
        if route_distance(x, y) < 0.8:
            continue
        m = np.linspace(-0.5, 0.5, 9) * ln
        bend = float(r.normal(0, 0.10)) * ln
        q = np.stack([x + m * math.cos(a) - bend * (m / ln * 2) ** 2 * math.sin(a), y + m * math.sin(a) + bend * (m / ln * 2) ** 2 * math.cos(a)], 1)
        if any(blocked(F, *p, 0.01) for p in q) or any(math.hypot(x - u, y - v) < 0.6 * s + ln / 2 for L_ in used.values() for u, v, s in L_ if abs(u - x) < 0.3):
            continue
        h = [D.hit(*p) for p in q]
        if any(g[0] is None or g[1][2] < 0.95 for g in h) or np.ptp([g[0] for g in h]) > 0.006 or any(X.find_nearest(mathutils.Vector((*p, g[0] + 0.002)), 0.006)[0] is not None for p, g in zip(q, h)):
            continue
        z = np.array([g[0] for g in h])
        t = np.arange(9.0)
        fit = np.polyfit(t, z, 1)
        zz = np.polyval(fit, t)
        zz += (z - zz).max()                                  # stiff: lies on the highest stones
        rad = np.linspace(1.0, 0.5, 9) * float(r.uniform(0.0008, 0.0014))
        b.tube(np.column_stack([q, zz + rad + 0.0001]), rad, "twig", 5, tint=float(r.normal(0, 1)))
        used.setdefault((int(x * 8), int(y * 8)), []).append((x, y, ln))
        n += 1
    b.obj("lit_twigs", coll)
    print("  twigs", n)


def papers(coll, D, F, X, used):
    """A till receipt, a paper napkin, a sweet wrapper, pressed flat by feet and rain (under 3 mm)."""
    r = np.random.default_rng(93)
    b = MB(640)
    n = 0
    for x, y, w, h, m in ((4.35, -2.75, 0.057, 0.14, "receipt"), (2.70, -1.72, 0.057, 0.10, "receipt"), (7.05, -5.75, 0.10, 0.10, "paper_wet"), (13.2, -1.95, 0.057, 0.12, "receipt"), (15.95, -2.35, 0.11, 0.11, "paper_wet"), (18.35, 4.35, 0.07, 0.045, "awning_red"), (5.05, 2.95, 0.057, 0.09, "receipt"), (11.3, 3.0, 0.11, 0.09, "paper_wet")):
        a = float(r.uniform(0, 6.28))
        if route_distance(x, y) < 0.62:
            continue
        U, V = np.meshgrid(np.linspace(-0.5, 0.5, 10) * w, np.linspace(-0.5, 0.5, 14) * h, indexing="ij")
        px, py = x + U * math.cos(a) - V * math.sin(a), y + U * math.sin(a) + V * math.cos(a)
        near = lambda p, q: max((D.hit(float(p) + dx, float(q) + dy)[0] or -9) for dx, dy in ((0, 0), (0.004, 0.004), (-0.004, 0.004), (0.004, -0.004), (-0.004, -0.004)))           # noqa: E731
        g = np.array([[near(p, q) for p, q in zip(A, B)] for A, B in zip(px, py)])
        if g.min() < -1 or np.ptp(g) > 0.02 or blocked(F, x, y, 0.08) or X.find_nearest(mathutils.Vector((x, y, float(g.max()))), 0.6 * max(w, h))[0] is not None:
            continue
        A = np.stack([U.ravel(), V.ravel(), np.ones(U.size)], 1)  # plane of the ground there (the ramp and the square slope)
        fall = (A[:, :2] @ np.linalg.lstsq(A, g.ravel(), rcond=None)[0][:2]).reshape(g.shape)
        top = np.maximum(g, fall + np.median(g - fall) - 0.0015)  # bridges the joints
        f = r.uniform(0, 6.28, 4)
        crease = 0.0007 + 0.0006 * np.sin(U / w * 9 + f[0] + 3 * np.sin(V / h * 4 + f[1])) + 0.0005 * np.abs(np.sin(V / h * 11 + f[2] + U / w * 3))
        b.sheet(np.stack([px, py, top + crease + 0.0002], -1), m, np.stack([U, V], -1), uvoff=False)
        used.setdefault((int(x * 8), int(y * 8)), []).append((x, y, 0.21))
        n += 1
    b.obj("lit_papers", coll)
    print("  papers", n)


def weeds(coll, D, F):
    """Small plants where no one walks: foot of walls, back of the kerb."""
    p = bl.gltf("weed_plant_02")
    g = bl.gltf("grass_medium_02")
    M = []
    for o in [p[k] for k in sorted(p)] + [g["grass_medium_02_a"], g["grass_medium_02_b"]]:
        v, _ = bl.arrays(o.data)
        c = v[v[:, 2] < v[:, 2].min() + 0.012].mean(0)
        bl.move(o.data, bl.EYE, (-c[0], -c[1], -0.0))
        M.append(o.data)
    r = np.random.default_rng(84)
    lines = [((9.44, -12), (9.44, -3.6), 26), ((9.44, 5.2), (9.44, 12.6), 24), ((9.80, -12), (9.80, -4.0), 16), ((9.80, 5.4), (9.80, 12.6), 14), ((2.985, -14), (2.985, -4.2), 15), ((2.985, 5.0), (2.985, 16), 14), ((8.62, 13.5), (8.62, 24), 0)]
    i = 0
    for (x0, y0), (x1, y1), n in lines:
        for _ in range(n):
            t = r.random()
            x, y = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
            if route_distance(x, y) < 1.3 or blocked(F, x, y, -0.02):
                continue
            z, _nn = D.hit(x, y)
            if z is None:
                continue
            k = int(r.integers(0, len(M)))
            o = bpy.data.objects.new(f"weed{i}", M[k])
            s = float(r.uniform(0.35, 0.75)) * (0.55 if k >= 5 else 1.0)
            o.location, o.scale, o.rotation_euler = (x, y, z + 0.0004), (s, s, s), (0, 0, float(r.uniform(0, 6.28)))
            coll.objects.link(o)
            i += 1
    print("  weeds", i)


def corners(coll, D):
    """What the wind has packed into the corner between ground and old walls (oldwall.rim): rotten pieces of leaves, twigs, crumbs of mortar."""
    import oldwall
    r = np.random.default_rng(655)
    P = oldwall.rim(coll)
    bank = leaf_bank()
    keep = tree_of([bpy.data.objects[n] for n in ("lit_papers", "fallen_leaves", "cigarette_ends", "lit_twigs") if n in bpy.data.objects])
    away = lambda V: all(keep.find_nearest(mathutils.Vector(p), 0.012)[0] is None for p in V)                # noqa: E731
    b, kinds, laid = MB(656), list(LEAVES), {}
    size_of = np.array([LEAVES[k][0] for k in kinds]) / sum(LEAVES[k][0] for k in kinds)
    drift = [q for q in P if q[3] > 0.018 and route_distance(q[0][0], q[0][1]) > 0.75]
    n = [0, 0, 0]

    def free(x, y, R):
        c = [(u, v, s) for i in (-1, 0, 1) for j in (-1, 0, 1) for u, v, s in laid.get((int(x * 8) + i, int(y * 8) + j), [])]
        if any(math.hypot(x - u, y - v) < R + s for u, v, s in c):
            return False
        laid.setdefault((int(x * 8), int(y * 8)), []).append((x, y, R))
        return True

    for i in r.permutation(len(drift))[:int(len(drift) * 0.10)]:
        q, t, o, w = drift[i]
        k = str(r.choice(kinds, p=size_of))
        X, Y, edge, uv, T = bank[k][int(r.integers(0, len(bank[k])))]
        size = float(r.uniform(0.018, 0.046))
        at = q[:2] + o * (size * 0.5 + 0.011 + abs(r.normal(0, 0.012)))
        if not free(*at, size * 0.52):
            continue
        V = leaf_form(r, X, Y, size, str(r.choice(["stuck", "limp"], p=(0.35, 0.65)))) @ bl.rz(r.uniform(0, 6.28)).T
        u = np.clip(((V[:, :2] + at - q[:2]) @ o) / w, 0, 1)          # it lies on the slope of the earth
        z0, _n = D.hit(*at)
        if z0 is None:
            continue
        ground = q[2] + 0.42 * w * (1 - u) ** 1.6
        k_ = (t @ np.array([1.0, 0.0])) * (math.tan(math.radians(L.RAMP["deg"])) if L.RAMP["y0"] < at[1] < L.RAMP["y1"] else 0.0)
        ground = ground + ((V[:, :2] + at - q[:2]) @ t) * k_
        V = np.column_stack([V[:, :2] + at, ground + V[:, 2] - V[:, 2].min() * 0 + 0.0016])
        if not away(V):
            continue
        b.raw(V, T, "lying_" + k, uv, None, float(np.clip(r.normal(0.95, 0.15), 0.5, 1.2)) + 0.3 * edge, uvoff=False)
        n[0] += 1
    for i in r.permutation(len(drift))[:int(len(drift) * 0.05)]:
        q, t, o, w = drift[i]
        ln, a = float(r.uniform(0.02, 0.07)), float(r.normal(0, 0.30))
        d = t * math.cos(a) + o * math.sin(a)
        at = q[:2] + o * (0.016 + abs(ln / 2 * math.sin(a)) + abs(r.normal(0, 0.010)))
        if not free(*at, ln * 0.35):
            continue
        m = np.linspace(-0.5, 0.5, 6) * ln
        k_ = (t[0] * (math.tan(math.radians(L.RAMP["deg"])) if L.RAMP["y0"] < at[1] < L.RAMP["y1"] else 0.0))
        c = at + m[:, None] * d
        u = np.clip(((c - q[:2]) @ o) / w, 0, 1)
        rad = np.linspace(1.0, 0.55, 6) * float(r.uniform(0.0006, 0.0013))
        V = np.column_stack([c + (o * float(r.normal(0, 0.05)) * ln) * ((m / ln * 2) ** 2)[:, None], q[2] + m * math.cos(a) * k_ + 0.42 * w * (1 - u) ** 1.6 + rad + 0.001])
        if away(V):
            b.tube(V, rad, "twig", 5, tint=float(r.normal(0, 1)))
            n[1] += 1
    k = r.integers(0, len(P), 5200)
    w = np.array([P[i][3] for i in k])
    u = r.random(len(k)) ** 0.8 * 1.35
    C = np.array([P[i][0] for i in k]) + np.column_stack([np.array([P[i][2] for i in k]) * (u * w + 0.002)[:, None], 0.42 * w * np.clip(1 - u, 0, 1) ** 1.6])
    S = np.clip(r.lognormal(-6.75, 0.50, len(k)), 0.0005, 0.0032)
    stones = tree_of([o for o in coll.objects if o.name.startswith(("terrace_wall", "rampwall", "south_wall", "stair_cheek", "wall_joints"))])

    def clear(p, m):                                          # not in a stone, neither with a corner nor wholly
        if any(x0 < p[0] < x1 and y0 < p[1] < y1 and p[2] < z1 for _, x0, x1, y0, y1, _, z1 in L.WALLS):               # in the crack between two walls
            return False
        q, n_, _, d = stones.find_nearest(mathutils.Vector(p))
        return d > 1.25 * m and (mathutils.Vector(p) - q).dot(n_) > 0
    ok = np.array([away([p]) and clear(p, m) for p, m in zip(C, S)])
    C, S = C[ok], S[ok]
    V = OCT[None] * r.uniform(0.6, 1.2, (len(C), 6, 1)) * S[:, None, None] + C[:, None] + np.array([0, 0, 1.0]) * (S * 0.35)[:, None, None]
    b.raw(V.reshape(-1, 3), (OCTF[None] + np.arange(len(C))[:, None, None] * 6).reshape(-1, 3), "grit", None, None, np.repeat(r.normal(-0.5, 1, len(C)), 6))
    n[2] = len(C)
    b.obj("weed_packed", coll)
    print("  packed in the corners: leaves %d, twigs %d, crumbs %d" % tuple(n))


def _before():
    """What the leaves are laid against where the picture has changed since they were laid: walls with plain faces, the cars under the cover of the scan.
    So every leaf, stone and cigarette end lies where the recordings have it."""
    import ground
    import units
    c = bpy.data.collections.new("before")
    ground.walls(c, old=True)
    out = {o.name.split(".")[0]: o for o in c.objects}
    me = None
    for n in ("car0", "car1"):
        q = bpy.data.objects.get(n)
        if q is not None:
            if me is None:
                o = units.car_scan()
                me = o.data
                bpy.data.objects.remove(o)
            o = bpy.data.objects.new(n + "_before", me)
            o.location, o.rotation_mode, o.rotation_quaternion = q.location, "QUATERNION", q.rotation_quaternion
            out[n] = o
    bpy.data.collections.remove(c)
    return out


def build(coll):
    bpy.context.view_layer.update()
    D = Down(tree_of([bpy.data.objects[n] for n in GROUND if n in bpy.data.objects]))
    F = _keepout()
    stand = ("table", "chair", "parasol", "board", "bench", "bin", "carton", "crate", "tubplant", "ball", "cabinet", "sign", "stand", "bike", "cone", "car", "planter", "bollard", "lamp", "terrace", "south_wall", "rampwall", "stair_cheek", "rail", "house", "main_building", "door_leaf", "lobby_shell", "stairs")
    old = _before()
    X = tree_of([o for o in coll.objects if o.type == "MESH" and o.name.startswith(stand) and o.name not in old] + list(old.values()))
    for o in old.values():
        bpy.data.objects.remove(o)
    used = {}
    papers(coll, D, F, X, used)
    fallen(coll, D, F, X, used)
    ends(coll, D, F, X, used)
    twigs(coll, D, F, X, used)
    grit(coll, D, F, X, tree_of([bpy.data.objects[n] for n in ("lit_papers", "fallen_leaves", "cigarette_ends", "lit_twigs")]))
    weeds(coll, D, F)
    corners(coll, D)
