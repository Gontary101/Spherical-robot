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
    for m, k in (("fallen_maple", "LeafSet027"), ("fallen_field", "LeafSet028"), ("fallen_oak", "LeafSet030")):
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
    spots = [(2.90 - abs(r.normal(0, 0.05)), r.uniform(-8, 9)) for _ in range(26)] + [(r.uniform(3.2, 9.3), r.uniform(-9, 9)) for _ in range(26)] + [(19.1 + r.normal(0, 0.35), 4.1 + r.normal(0, 0.3)) for _ in range(9)] + [(r.uniform(10, 19), r.uniform(-10, 9)) for _ in range(28)]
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
    lines = [((9.44, -12), (9.44, -3.6), 16), ((9.44, 5.2), (9.44, 12.6), 14), ((9.80, -12), (9.80, -4.0), 9), ((9.80, 5.4), (9.80, 12.6), 9), ((2.985, -14), (2.985, -4.2), 9), ((2.985, 5.0), (2.985, 16), 9), ((8.62, 13.5), (8.62, 24), 0)]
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
    ends(coll, D, F, X, used)
    weeds(coll, D, F)
