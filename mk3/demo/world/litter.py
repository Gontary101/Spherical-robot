"""Fallen leaves, cigarette ends, scraps, weeds in the joints: everything laid on the finished ground and turned to its slope."""
import json
import math
import os

import bpy
import mathutils
import numpy as np
from mathutils.geometry import tessellate_polygon

import bl
import layout as L
from bl import MATS, MB, plain
from green import _leafmat, outlines
from street_things import tree_of

GROUND = ("street", "street_patch", "manhole", "gutter", "gully", "kerb", "setts", "pavement_slabs", "square_slabs", "stairs", "ramp", "pavement_far", "drain", "square_bed", "pavement_bed", "kerb_opposite", "lobby_floor", "lobby_mat")
for _n, _k in (("fallen_maple", "LeafSet027"), ("fallen_field", "LeafSet028"), ("fallen_oak", "LeafSet030")):
    MATS[_n] = _leafmat(f"acg/{_k}_2K", 0.485, 0.80, 0.55, trans=0.22, rough=0.65, spec=0.25, vary=0.02)
for _n, _k, _h, _s, _v in (("fallen_beech", "LeafSet024", 0.372, 0.85, 0.80), ("fallen_brown", "LeafSet024", 0.342, 0.58, 0.44), ("fallen_green", "LeafSet024", 0.460, 0.62, 0.55)):
    MATS[_n] = _leafmat(f"acg/{_k}_2K", _h, _s, _v, trans=0.22, rough=0.7, spec=0.2, vary=0.02)
plain("cig_paper", (0.70, 0.67, 0.60), 0.85, noise=0.10, scale=120)
plain("cig_filter", (0.62, 0.33, 0.12), 0.85, noise=0.12, scale=200)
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


def leaf_shapes():
    """Flat outlines with triangles: list of (material, uv, xy unit length, triangles)."""
    out = []
    for m, k in (*[("fallen_beech", "LeafSet024")] * 3, *[("fallen_brown", "LeafSet024")] * 5, ("fallen_green", "LeafSet024"), ("fallen_maple", "LeafSet027")):
        asp = json.load(open(os.path.join(bl.ASSETS, "derived", "leaves.json")))[k]["aspect"]
        for p in outlines(k):
            q = p * (1, asp)
            c = (q.min(0) + q.max(0)) / 2
            xy = (q - c) / (q.max(0) - q.min(0)).max()
            t = np.array(tessellate_polygon([[mathutils.Vector((float(a), float(b), 0)) for a, b in xy]]))
            v = xy[t]
            s = (v[:, 1, 0] - v[:, 0, 0]) * (v[:, 2, 1] - v[:, 0, 1]) - (v[:, 1, 1] - v[:, 0, 1]) * (v[:, 2, 0] - v[:, 0, 0])
            t[s < 0] = t[s < 0][:, ::-1]
            out.append((m, p, xy, t))
    return out


class Down:
    def __init__(self, T):
        self.T = T

    def hit(self, x, y, z=3.0):
        h = self.T.ray_cast(mathutils.Vector((x, y, z)), mathutils.Vector((0, 0, -1)), 5.0)
        return (None, None) if h[0] is None else (h[0][2], np.array(h[1]) * (1 if h[1][2] > 0 else -1))


def route_distance(x, y):
    R = [(-3.0, -0.6), (3.0, -0.6), (7.0, -1.0), (9.9, -1.3), (12.0, -1.0), (15.0, -1.6), (19.0, -1.2), (24.0, -1.2)]
    Q = [(5.0, -0.8), (6.8, 3.6), (14.6, 3.7), (16.8, 1.0), (18.8, -1.0)]
    best = 9.0
    for W in (R, Q):
        for (a, b), (c, d) in zip(W[:-1], W[1:]):
            t = max(0.0, min(1.0, ((x - a) * (c - a) + (y - b) * (d - b)) / ((c - a) ** 2 + (d - b) ** 2)))
            best = min(best, math.hypot(x - a - t * (c - a), y - b - t * (d - b)))
    return best


INNER = np.array([(a / 6, b / 6, 1 - (a + b) / 6) for a in range(7) for b in range(7 - a)])                 # points inside a triangle


def fallen(coll, D, F, X):
    S = leaf_shapes()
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
    spots += [(r.uniform(3.2, 9.4), r.uniform(-14, 14)) for _ in range(170)] + [(r.uniform(9.9, 19.4), r.uniform(-12.3, 12.9)) for _ in range(230)] + [(r.uniform(-4.1, 2.7), r.uniform(-15, 18)) for _ in range(120)]
    spots += [(r.uniform(19.9, 21.0), r.uniform(-1.6, -0.9)) for _ in range(4)]
    used = {}
    n = 0
    for x, y in spots:
        size = float(np.clip(r.normal(0.078, 0.018), 0.045, 0.125))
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
        m, uv, xy, t = S[int(r.integers(0, len(S)))]
        a = float(r.uniform(0, 2 * math.pi))
        q = (xy * size) @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        flat = route_distance(x, y) < 0.95
        k = np.hypot(xy[:, 0], xy[:, 1]) * 2
        h = 0.0009 * k ** 2 if flat else (0.004 + 0.016 * r.random() ** 2) * k ** 2 * (0.6 + 0.4 * np.sin(2 * np.arctan2(xy[:, 1], xy[:, 0]) + a))
        V = np.column_stack([x + q[:, 0], y + q[:, 1], -(nn[0] * q[:, 0] + nn[1] * q[:, 1]) / nn[2] + h])
        Q = np.concatenate([V, np.einsum("kj,njc->nkc", INNER, V[t]).reshape(-1, 3)])
        g = [D.hit(float(v[0]), float(v[1]))[0] for v in Q]
        if any(w is None or abs(w - z) > 0.03 for w in g):
            continue                                         # would hang over an edge
        lift = max(w - v for w, v in zip(g, Q[:, 2]))
        V[:, 2] += max(lift, z) + 0.0003
        if flat and (V[:, 2] - np.array(g[:len(V)])).max() > 0.004:
            continue
        b.raw(V, t, m, uv, None, float(np.clip(r.normal(0, 0.6), -1.3, 1.3)), uvoff=False)
        used.setdefault(c, []).append((x, y, size))
        n += 1
    b.obj("fallen_leaves", coll)
    print("  leaves", n)
    return used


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
        rad, ln, fl = 0.0038, float(r.uniform(0.004, 0.018)), 0.019
        q0 = np.array([x, y, z])
        pts = [q0 + d * s for s in np.linspace(-fl, ln, 7)]
        g = max((D.hit(float(p[0]), float(p[1]))[0] or z) - p[2] for p in pts)
        up = np.array([0, 0, max(g, 0) + rad * 1.02 + 0.0002])
        b.tube([q0 - d * fl + up, q0 + up], rad, "cig_filter", 12)
        b.tube([q0 + up + d * 0.0001, q0 + d * ln + up], [rad, rad * 0.93], "cig_paper", 12)
        b.tube([q0 + d * (ln + 0.0001) + up, q0 + d * (ln + 0.0035) + up], [rad * 0.85, rad * 0.45], "ash", 10)
        n += 1
    b.obj("cigarette_ends", coll)
    print("  ends", n)


OCT = np.array([(1, 0, 0), (0, 1, 0), (-1, 0, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)], float)
OCTF = np.array([(0, 1, 4), (1, 2, 4), (2, 3, 4), (3, 0, 4), (1, 0, 5), (2, 1, 5), (3, 2, 5), (0, 3, 5)])
plain("grit", (0.27, 0.24, 0.20), 0.9, tintk=0.45)
plain("twig", (0.085, 0.060, 0.040), 0.9, noise=0.15, scale=60, tintk=0.25)


def grit(coll, D, F, X):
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
            if z is None or nn[2] < 0.9 or blocked(F, a, c, -0.02):
                continue
            q = max([z] + [D.hit(a + dx, c + dy)[0] or z for dx, dy in ((s, 0), (-s, 0), (0, s), (0, -s))])
            if q - z > 0.004 or X.find_nearest(mathutils.Vector((a, c, q + s)), s * 1.2)[0] is not None:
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
    for x, y, w, h, m in ((4.35, -2.75, 0.057, 0.14, "receipt"), (2.70, -1.72, 0.057, 0.10, "receipt"), (7.05, -5.75, 0.10, 0.10, "paper"), (13.2, -1.95, 0.057, 0.12, "receipt"), (15.95, -2.35, 0.11, 0.11, "paper"), (18.35, 4.35, 0.07, 0.045, "awning_red"), (5.05, 2.95, 0.057, 0.09, "receipt"), (11.3, 3.0, 0.11, 0.09, "paper")):
        a = float(r.uniform(0, 6.28))
        if route_distance(x, y) < 0.62:
            continue
        U, V = np.meshgrid(np.linspace(-0.5, 0.5, 10) * w, np.linspace(-0.5, 0.5, 14) * h, indexing="ij")
        px, py = x + U * math.cos(a) - V * math.sin(a), y + U * math.sin(a) + V * math.cos(a)
        g = np.array([[D.hit(float(p), float(q))[0] or -9 for p, q in zip(A, B)] for A, B in zip(px, py)])
        if g.min() < -1 or np.ptp(g) > 0.02 or blocked(F, x, y, 0.08) or X.find_nearest(mathutils.Vector((x, y, float(g.max()))), 0.6 * max(w, h))[0] is not None:
            continue
        top = np.maximum(g, np.median(g) - 0.0015)               # bridges the joints
        f = r.uniform(0, 6.28, 4)
        crease = 0.0007 + 0.0006 * np.sin(U / w * 9 + f[0] + 3 * np.sin(V / h * 4 + f[1])) + 0.0005 * np.abs(np.sin(V / h * 11 + f[2] + U / w * 3))
        b.sheet(np.stack([px, py, top + crease + 0.0002], -1), m, np.stack([U, V], -1), uvoff=False)
        used.setdefault((int(x * 8), int(y * 8)), []).append((x, y, 0.16))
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


def build(coll):
    bpy.context.view_layer.update()
    D = Down(tree_of([bpy.data.objects[n] for n in GROUND if n in bpy.data.objects]))
    F = _keepout()
    stand = ("table", "chair", "parasol", "board", "bench", "bin", "carton", "crate", "tubplant", "ball", "cabinet", "sign", "stand", "bike", "cone", "car", "planter", "bollard", "lamp", "terrace", "south_wall", "rampwall", "stair_cheek", "rail", "house", "main_building", "door_leaf", "lobby_shell", "stairs")
    X = tree_of([o for o in coll.objects if o.type == "MESH" and o.name.startswith(stand)])
    used = fallen(coll, D, F, X)
    papers(coll, D, F, X, used)
    ends(coll, D, F, X, used)
    twigs(coll, D, F, X, used)
    grit(coll, D, F, X)
    weeds(coll, D, F)
