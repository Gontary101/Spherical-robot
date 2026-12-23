"""What people leave behind without meaning to: stickers and marker scrawls on posts and pipes, cable ties whose placard is gone, tape with torn corners of
paper, a bicycle put against the wall. Pictures only: nothing here is in the collision shapes, so it is either thinner than a millimetre on a thing that is,
or stands where the robot does not get to."""
import math

import bpy
import mathutils
from mathutils.bvhtree import BVHTree
import numpy as np

import bl
import layout as L
import oldwall
import props
from bl import MB, plain
from street_things import tree_of

UP = np.array([0, 0, 1.0])
plain("tie_black", (0.012, 0.012, 0.013), 0.42)
plain("tie_white", (0.42, 0.41, 0.37), 0.50, noise=0.15, scale=60)
plain("tape_brown", (0.20, 0.125, 0.060), 0.30, noise=0.2, scale=30)
plain("tape_clear", (0.56, 0.53, 0.45), 0.22, noise=0.1, scale=40)
plain("board_grey", (0.36, 0.37, 0.36), 0.62, noise=0.2, scale=25)


class Post:
    """An upright thing: its surface round the axis at (x, y), found by rays from outside."""
    def __init__(self, o, x, y):
        self.T, self.x, self.y, self.on = tree_of([o]), x, y, []

    def at(self, a, z, far=0.6):
        d = np.array([math.cos(a), math.sin(a), 0.0])
        h = self.T.ray_cast(mathutils.Vector((self.x, self.y, z) + d * far), mathutils.Vector(-d), far)
        return None if h[0] is None else far - h[3]

    def r(self, a, z):
        q = [self.at(a + e, z) for e in (-0.05, 0.0, 0.05)]
        q = [v for v in q if v]
        return float(np.median(q)) if q else None


def patch(b, P, a, z, w, name, turn=0.0, mat="print_out", lift=0.0006):
    """A print of width w stuck round the post at angle a, height z (its middle), turned a little"""
    u0, u1, v0, v1, k = props.art(name)
    h, r = w / k, P.r(a, z)
    if r is None:
        return False
    big = math.hypot(w, h) / 2                                # where one sticks over another it lies on it
    lift += 0.0003 * sum(math.hypot(((a - q + math.pi) % (2 * math.pi) - math.pi) * r, z - e) < big + g for q, e, g in P.on)
    P.on.append((a, z, big))
    n, m = max(6, int(w / 0.008)), max(4, int(h / 0.012))
    G, U, R = np.zeros((n, m, 3)), np.zeros((n, m, 2)), np.zeros((n, m))
    for i, s in enumerate(np.linspace(-0.5, 0.5, n)):
        for j, t in enumerate(np.linspace(-0.5, 0.5, m)):
            q, e = s * w * math.cos(turn) - t * h * math.sin(turn), s * w * math.sin(turn) + t * h * math.cos(turn)
            f = a + q / r
            rr = P.at(f, z + e)
            R[i, j] = rr if rr and abs(rr - r) < 0.004 else r
            G[i, j] = f, 0, z + e
            U[i, j] = u0 + (s + 0.5) * (u1 - u0), v0 + (t + 0.5) * (v1 - v0)
    R = np.maximum(R, np.median(R, 0, keepdims=True)) + lift
    f = G[..., 0].copy()
    G[..., 0], G[..., 1] = P.x + R * np.cos(f), P.y + R * np.sin(f)
    b.sheet(G, mat, U, uvoff=False)
    return True


def tie(b, P, z, a, mat="tie_black", tail=0.03, tilt=0.0):
    """Cable tie: band of 4.8 x 1.2 mm drawn tight, its head, the end cut off"""
    n = 48
    f = np.linspace(0, 2 * math.pi, n + 1)
    r = [P.at(q, z) for q in f]
    if any(q is None for q in r):
        return
    r = np.maximum.reduce([np.array(r), np.full(n + 1, np.percentile(r, 60))])
    r[-1] = r[0]
    zz = z + tilt * np.cos(f - a)
    prof = [(0.0001, -0.0024), (0.0013, -0.0022), (0.0013, 0.0022), (0.0001, 0.0024)]
    G = np.array([[((q + d) * math.cos(t) + P.x, (q + d) * math.sin(t) + P.y, h + e) for d, e in prof] for q, t, h in zip(r, f, zz)])
    b.sheet(G, mat)
    o, d, s = np.array([P.x, P.y, z + tilt]), np.array([math.cos(a), math.sin(a), 0]), np.array([-math.sin(a), math.cos(a), 0])
    q = float(np.interp(a % (2 * math.pi), f, r))
    b.box(o + d * (q + 0.0032), (0.0028, 0.0036, 0.0040), mat, r=0.0006, R=np.stack([d, s, UP], 1))
    C = np.array([o + d * (q + 0.0030 + 0.0002) + s * (0.003 + t) + d * (0.10 * t) + UP * (-2.0 * t * t) for t in np.linspace(0, tail, 6)])
    b.sheet(np.stack([C - UP * 0.0022, C + UP * 0.0022], 1), mat)


def rag(b, P, z, a, w, h, seed, mat="board_grey"):
    """The torn corner of a placard that still hangs in its tie: hollow-core board, bent"""
    r = np.random.default_rng(seed)
    back = lambda x_, e: 0.9 * x_ ** 2 / max(w, 0.05) + 0.10 * max(0.0, -e - 0.02) ** 1.3           # noqa: E731  how far it bends away from the post
    q = max(v * math.cos(f) - back(v * math.sin(f), e) for f in np.linspace(-0.9, 0.9, 41) for e in np.linspace(-h, 0.018, 40)
            for v in [P.at(a + f, z + e)] if v and v < P.r(a, z) + 0.08 and abs(v * math.sin(f)) < w / 2 + 0.004)               # clear of every ring of the post
    d, s = np.array([math.cos(a), math.sin(a), 0]), np.array([-math.sin(a), math.cos(a), 0])
    n = 12
    x = np.linspace(-w / 2, w / 2, n)
    low = -h * (0.45 + 0.55 * np.clip(np.linspace(1, 0, n) + r.normal(0, 0.10, n), 0, 1))
    top = 0.018 + 0 * x
    G = np.zeros((n, 7, 3))
    for i in range(n):
        for j, t in enumerate(np.linspace(0, 1, 7)):
            e = top[i] + (low[i] - top[i]) * t
            out = q + 0.0015 + back(x[i], e)                   # the band of the tie is between them
            G[i, j] = np.array([P.x, P.y, z + e]) + d * out + s * x[i]
    b.sheet(G, mat)
    b.sheet(G + d * 0.0028, mat, flip=True)
    for j in (0, -1):
        b.sheet(np.stack([G[:, j], G[:, j] + d * 0.0028], 1), mat)


def posts(coll):
    get = bpy.data.objects.get
    b = MB(610)
    n = 0
    # bollard, angle, height above its foot, width, print, turn. -x is the street, +x the square
    for i, a, z, w, nm, t in ((6, 1.95, 0.60, 0.066, "st_rad", 0.10), (6, 3.55, 0.42, 0.080, "st_eye", -0.06), (7, 3.0, 0.55, 0.095, "tag_a", 0.05), (4, 3.35, 0.48, 0.078, "st_bank", 0.04),
                              (5, 2.75, 0.61, 0.060, "st_hof", -0.12), (5, 3.9, 0.33, 0.10, "tag_b", 0.0), (3, 2.6, 0.57, 0.070, "st_eye", 0.16), (9, 2.9, 0.50, 0.085, "st_band", 0.03), (2, 4.0, 0.52, 0.066, "st_rad", -0.2),
                              (7, 0.4, 0.58, 0.075, "st_bank", 0.08), (6, 0.2, 0.52, 0.10, "tag_b", 0.0), (4, 0.6, 0.60, 0.060, "st_hof", 0.05), (8, 3.3, 0.60, 0.050, "st_left", 0.3), (3, 3.7, 0.30, 0.055, "st_left", -0.4)):
        o = get(f"bollard{i}")
        if o:
            n += patch(b, Post(o, *L.BOLLARDS[i]), a, o.location.z + z, w, nm, t)
    for i, (x, y) in enumerate(L.LAMPS):
        o = get(f"lamp{i}")
        if not o:
            continue
        P, z0 = Post(o, x, y), o.location.z
        r = np.random.default_rng(620 + i)
        for a, z, w, nm, t in ((3.5, 1.52, 0.10, "torn", 0.03), (2.9, 1.24, 0.066, "st_rad", 0.2), (4.0, 1.78, 0.075, "st_eye", -0.1), (3.2, 1.40, 0.05, "st_left", 0.5), (5.0, 1.60, 0.085, "st_band", 0.02), (1.5, 1.45, 0.06, "st_hof", 0.1)):
            n += patch(b, P, a + float(r.normal(0, 0.25)), z0 + z + float(r.normal(0, 0.05)), w, nm, t)
        for z, m in ((2.18, "tie_black"), (2.41 if i in (0, 2) else 2.62, "tie_black"), (2.21, "tie_white"))[:2 + i % 2]:
            tie(b, P, z0 + z, 3.3 + float(r.normal(0, 0.6)), m, float(r.uniform(0.008, 0.07)), 0.004)
        if i in (0, 2):
            rag(b, P, z0 + 2.41 + 0.004, 3.6, 0.13, 0.12, 5 + i)
    for i, (n_, k, x, y, *_) in enumerate([t for t in L.THINGS if t[1] == "sign"]):
        o = get(n_)
        if not o:
            continue
        P = Post(o, x, y)
        for a, z, w, nm, t in ((3.0, 1.35, 0.055, "st_left", 0.1), (3.4, 1.50, 0.060, "st_eye", -0.05), (2.6, 1.18, 0.066, "st_rad", 0.1)):
            if P.r(a, o.location.z + z):
                n += patch(b, P, a, o.location.z + z, w, nm, t)
        tie(b, P, o.location.z + 1.92, 2.9, "tie_black", 0.05)
    b.obj("trace_posts", coll)
    print(f"  traces: {n} stickers and scrawls on posts")


def bicycle(coll):
    """Put against the house wall behind the bench, handlebar and saddle at the wall: nobody and nothing drives there."""
    o0 = next((o for o in bpy.data.objects if o.name.startswith("bike1")), None)
    wall, floor = bpy.data.objects.get("main_building"), bpy.data.objects.get("square_slabs")
    if o0 is None or wall is None or floor is None:
        print("  traces: no bicycle", o0, wall, floor)
        return
    v, tri = bl.arrays(o0.data)
    y, z0 = 10.22, L.Z2                                       # the end of its handlebar against the stone beside the window, clear of the sill
    T, G = tree_of([wall]), tree_of([floor])
    lean, yaw = math.radians(9.0), math.radians(91.5)
    best = None
    for sg in (1, -1):                                        # its upper part towards the wall (+x)
        R = np.array(mathutils.Matrix.Rotation(yaw, 3, "Z")) @ np.array(mathutils.Matrix.Rotation(sg * lean, 3, "X"))
        w = v @ R.T
        if best is None or w[v[:, 2] > 0.8][:, 0].mean() - w[v[:, 2] < 0.1][:, 0].mean() > best[1]:
            best = (R, w[v[:, 2] > 0.8][:, 0].mean() - w[v[:, 2] < 0.1][:, 0].mean(), w)
    R, _, w = best
    tyre = w[w[:, 2] < w[:, 2].min() + 0.02]
    loc = np.array([18.0, y, 0.0])

    def cuts(x):
        return hits(x, loc[2], T)

    def hits(x, z, tree):
        return bool(BVHTree.FromPolygons((w + (x, loc[1], z)).tolist(), tri.tolist()).overlap(tree))
    for _ in range(3):
        d = min((loc[2] + p[2] - h[0].z) for p in tyre[::3] for h in [G.ray_cast(mathutils.Vector((loc[0] + p[0], loc[1] + p[1], z0 + 0.5)), mathutils.Vector((0, 0, -1)), 1.0)] if h[0])
        loc[2] -= d - 2e-4
        lo, hi = loc[2] - 0.002, loc[2] + 0.02                # the whole tyre against the whole of the slabs: 0.2 mm above the first touch
        while hi - lo > 1e-4:
            m = (lo + hi) / 2
            lo, hi = (m, hi) if hits(loc[0], m, G) else (lo, m)
        loc[2] = hi + 1e-4
        c = next(x for x in np.arange(18.0, 20.8, 0.01) if cuts(x))       # comes from the terrace until it meets the wall
        a = c - 0.01
        assert c > 18.2, (c, loc)
        while c - a > 2e-4:
            m = (a + c) / 2
            a, c = (a, m) if cuts(m) else (m, c)
        loc[0] = a - 1e-4
    q = w + loc
    near = [(T.find_nearest(mathutils.Vector(p))[3], *p) for p in q[q[:, 0] > q[:, 0].max() - 0.35][::4]]
    o = bpy.data.objects.new("trace_bicycle", o0.data)
    o.rotation_mode = "QUATERNION"
    o.rotation_quaternion = mathutils.Matrix(R.tolist()).to_quaternion()
    o.location = loc
    coll.objects.link(o)
    print("  traces: bicycle at", loc.round(3), "touches the wall (gap, place):", np.round(min(near), 4), "cuts it:", cuts(loc[0]))


def papers(coll):
    """On the slats behind the desk: a child's drawing, the week's rota and a postcard, held by strips of tape, none of them straight"""
    b = MB(611)
    r = np.random.default_rng(611)
    x, z = L.LOBBY["x1"] - 0.042 - 0.0006, L.Z2
    for nm, y, h, w, t in (("drawing", -2.10, 1.42, 0.297, 0.022), ("rota", -2.50, 1.38, 0.210, -0.013), ("postcard", -2.13, 1.71, 0.148, -0.045)):
        k = props.art(nm)[4]
        u, up = np.array([0, -math.cos(t), math.sin(t)]), np.array([0, math.sin(t), math.cos(t)])
        o, ht = np.array([x, y, z + h]), w / k
        u0, u1, v0, v1, _ = props.art(nm)
        i, j = np.meshgrid(np.linspace(0, 1, 16), np.linspace(0, 1, 16), indexing="ij")
        off = lambda i, j: 0.016 * np.clip(0.55 - j, 0, 1) ** 2 * (0.5 + i) + 0.0012 * (1 + np.sin(7 * i + 3 * j + t * 90)) * np.sin(math.pi * j)           # noqa: E731, B023
        curl = off(i, j)
        G = o + (i * w)[..., None] * u + (j * ht)[..., None] * up - np.array([1.0, 0, 0]) * curl[..., None]
        b.sheet(G, "print", np.stack([u0 + i * (u1 - u0), v0 + j * (v1 - v0)], -1), uvoff=False)
        for a in (0.10, 0.88) if w > 0.16 else (0.5,):        # tape over the upper edge
            c = o + u * (w * (a + float(r.normal(0, 0.02)))) + up * (ht - 0.004 + float(r.normal(0, 0.004)))
            q = float(r.normal(0, 0.12)) + (0.5 if a > 0.8 else -0.35 if a < 0.2 else 0.0)
            e, f = u * math.cos(q) + up * math.sin(q), up * math.cos(q) - u * math.sin(q)
            T = np.array([[c + e * m * 0.022 + f * n_ * 0.0095 for n_ in np.linspace(-1, 1, 5)] for m in np.linspace(-1, 1, 9)])
            i, j = np.clip((T - o) @ u / w, 0, 1), np.clip((T - o) @ up / ht, 0, 1)
            T[..., 0] -= off(i, j) + 0.0004                   # it follows the paper that it holds
            b.sheet(T, "tape_clear")
    b.obj("trace_papers", coll)


def _mortar(m):
    """Old lime mortar in the deep joints: grey, crumbled, dark with washed-in dirt."""
    n = bl.Nodes(m)
    q = bl.tex_files("acg/Concrete034_2K")
    v = n.uv(0.7)
    c = n.hsv(n.mix(n.img(q["color"], v), (1.0, 0.93, 0.80), 1.0, "MULTIPLY"), s=0.75, v=n.ramp(n.noise(9.0, detail=5), 0.3, 0.7, 0.24, 0.52))
    d = n.ramp(n.noise(46, detail=6, rough=0.72), 0.42, 0.66)
    c = n.mix(c, n.mix(c, (0.30, 0.265, 0.21), 1.0, "MULTIPLY"), n.math("MULTIPLY", d, 0.85))
    nn = n.bump(n.noise(420, detail=4, rough=0.7), 0.0012, 0.9, n.normal(q["normal"], v, 1.4))
    c, r, nn, sp = n.rain(c, 0.92, nn, porous=0.85, cavity=n.math("MULTIPLY", d, 0.5), spec=0.2)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


def joints(coll):
    """Mortar in the wide joints beside the old stones, which stand back a few centimetres: between the ends of the steps and the cheeks, under the front edge of
    the cheeks' coping, and in the corner between terrace wall and south wall. Always 2.5 mm and more behind what a wheel touches, and set into the stones."""
    bl.MATS["mortar_old"] = _mortar
    b, g, C = MB(633), L.WALL_IN, L.CHEEKS
    r = np.random.default_rng(633)

    def rough(P, d, k):                                       # moves the points along d, never outwards by more than 0.8 mm
        q = P @ np.array([[91.0, 17.0], [23.0, 83.0], [67.0, 59.0]])
        return P - (0.0011 * (0.3 + np.sin(q[..., 0] + k) * np.sin(q[..., 1] + 2 * k)) + 0.0007 * np.sin(2.7 * q[..., 0] - 1.9 * q[..., 1]))[..., None] * np.asarray(d, float)
    for i in range(L.NSTEP):
        x, z = L.X_STAIR + i * L.RUN, L.Z1 + i * L.RISE
        far = x + L.RUN + (0.006 if i < L.NSTEP - 1 else -0.012)
        for y, sg in ((L.STAIR_Y[0], -1), (L.STAIR_Y[1], 1)):
            v = np.linspace(0, 1, 9)
            front = x + 0.0025 + (0.012 * v + 0.030 * np.clip((v - 0.45) / 0.55, 0, 1) if i == 0 else 0 * v)       # at the first step it runs back to the corner of the head stone
            top, R = z + L.RISE - 0.0045, 0.011
            low = z - (0.05 if i == 0 else 0.0045)
            rows = [[(f, y + sg * (-0.0024 + 0.0374 * a), low + (top - R - low) * t) for a, f in zip(v, front)] for t in np.linspace(0, 1, 16)]
            rows += [[(f + R - R * math.cos(q), y + sg * (-0.0024 + 0.0374 * a), top - R + R * math.sin(q)) for a, f in zip(v, front)] for q in (0.4, 0.8, 1.2, math.pi / 2)]
            rows += [[(f + R + (far - f - R) * t, y + sg * (-0.0024 + 0.0374 * a), top) for a, f in zip(v, front)] for t in np.linspace(0, 1, 28)[1:]]
            P = rough(np.array(rows), (-0.7, 0, 0.7), float(r.uniform(0, 9)))
            b.sheet(P, "mortar_old", np.stack([P[..., 1], P[..., 0] + P[..., 2]], -1), uvoff=False, flip=sg < 0)
    a = math.atan((C["z1"] - C["z0"]) / (L.X_SQ - C["x0"]))
    e, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])          # along the sloping coping, up from it
    under = np.array([C["x0"], C["z0"]]) - n * L.COPING + e * 0.002                             # its lower front edge
    for j, (y0, y1) in enumerate(C["y"]):                     # the bed of mortar between head stone and coping, struck back behind the stone and round its corners
        o = bpy.data.objects[f"stair_cheek{j}"]
        v, t = bl.arrays(o.data)
        k = np.empty(len(o.data.polygons), np.int32)
        o.data.polygons.foreach_get("material_index", k)
        q = np.empty(len(t), np.int32)
        o.data.loop_triangles.foreach_get("polygon_index", q)
        old, lime, cope = [[i for i, m in enumerate(o.data.materials) if m.name.split(".")[0] in names] for names in (("wall_old_s", "wall_old_l"), ("wall_old_j",), ("coping",))]
        lid = BVHTree.FromPolygons(v.tolist(), t[np.isin(k[q], cope)].tolist(), all_triangles=True)
        joint, t = t[np.isin(k[q], lime)], t[np.isin(k[q], old) & (v[t][..., 0].min(1) < C["x0"] + 0.4)]
        T = BVHTree.FromPolygons(v.tolist(), t.tolist(), all_triangles=True)
        ym, zu = (y0 + y1) / 2, float(under[1])
        zt = min(T.ray_cast((C["x0"] + g + 0.020, ym + d, zu - 0.004), (0, 0, -1))[0].z for d in (-0.05, 0.0, 0.05))        # top of the stone, its front, its sides
        xs = min(T.ray_cast((C["x0"] - 0.05, ym + d, zt - 0.03), (1, 0, 0))[0].x for d in np.linspace(-0.06, 0.06, 7))
        ya, yb = (T.ray_cast((xs + 0.03, ym + s * 0.2, zt - 0.02), (0, -s, 0))[0].y - s * 0.0092 for s in (-1, 1))
        u = np.array([(i, m, 24 - i - m) for i in range(25) for m in range(25 - i)]) / 24
        w = np.einsum("uk,tkc->tuc", u, v[joint[v[joint][..., 0].min(1) < xs + 0.04]]).reshape(-1, 3)                # the pointing of the stones ends in this bed: its front lies a hair before it
        w = w[(w[:, 0] < xs + 0.04) & (w[:, 2] > zt) & (w[:, 2] < zu + 0.012) & (np.abs(w[:, 1] - ym) < 0.12)]
        R, ya, yb = 0.005, min(ya, w[:, 1].min() - 0.0009), max(yb, w[:, 1].max() + 0.0009)
        hollow = lambda y: max(0.0, min(1.0, (min(y - ya, yb - y) - 0.012) / 0.02))                                  # noqa: E731,B023  not at its corners
        ys, F = np.linspace(ya + R, yb - R, 40), []
        for y in ys:                                          # as far behind the stone's face, which is hollow or full, as the pointing lets it
            h = T.ray_cast((C["x0"] - 0.05, y, zt - 0.02), (1, 0, 0))[0]
            p = w[np.abs(w[:, 1] - y) < 0.012, 0]
            F.append(min(h.x + 0.0115, (p.min() if len(p) else 9.0) - 0.0009 - 0.0036 * hollow(y)))
        F = np.pad(F, 4, mode="edge")
        F = np.array([F[i:i + 5].min() for i in range(len(F) - 4)])
        F = np.array([F[i:i + 5].mean() for i in range(len(F) - 4)])                # nowhere farther out than before the smoothing
        c = np.linspace(0, math.pi / 2, 7)

        def path(s, f0=F[0], f1=F[-1]):                       # along one side, round the corner, the front, round the corner, the other side; s farther in: x, y, normal
            q = max(R - s, 0.0004)
            r = [(x, ya + s, 0, -1) for x in np.linspace(f0 + R + 0.060, f0 + s + q + 0.002, 12)] + [(f0 + s + q - q * math.sin(a_), ya + s + q - q * math.cos(a_), -math.sin(a_), -math.cos(a_)) for a_ in c]
            r += [(x + s, y, -1, 0) for x, y in zip(F[1:-1], np.linspace(ya + s + q, yb - s - q, len(ys))[1:-1])]
            return r + [(f1 + s + q - q * math.cos(a_), yb - s - q + q * math.sin(a_), -math.cos(a_), math.sin(a_)) for a_ in c] + [(x, yb - s, 0, 1) for x in np.linspace(f1 + s + q + 0.002, f1 + R + 0.060, 12)]

        def top(x, y):                                        # the coping above: its lower edge is rounded, the mortar is pressed up to 5 mm into that corner
            z, hit = zu + (x - under[0]) * e[1] / e[0], lid.ray_cast((x, y, zu - 0.05), (0, 0, 1))[0]
            return (z + 0.005 if hit is None else min(hit.z, z + 0.005)) + 0.0005
        rows, wob = [], float(r.uniform(0, 9))
        for h in np.linspace(0, 1, 9):
            row = []
            for x, y, nx, ny in path(0.0):
                z = zt - 0.004 + (top(x, y) - zt + 0.004) * h
                k = hollow(y) * math.sin(math.pi * h) ** 0.8
                d = 0.0030 * k + 0.0010 * k * math.sin(41 * (x + y) + wob)
                row.append((x - nx * d, y - ny * d, z))
            rows.append(row)
        rows += [[(x, y, top(x, y)) for x, y, _, _ in path(s)] for s in (0.0035, 0.009, 0.016)]                       # over its upper edge and in to where the coping is flat
        P = np.array(rows)
        P[1:8] = P[1:8] + 0.5 * (rough(P[1:8], (-1, 0, 0), wob) - P[1:8])
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P[4], axis=0), axis=1))])
        b.sheet(P, "mortar_old", np.stack([np.broadcast_to(s, P.shape[:2]), P[..., 2] + 0.9 * (P[..., 0] - P[4:5, :, 0])], -1), uvoff=False)
    W = {w[0]: w for w in L.WALLS}
    x, y = W["south_wall"][1], W["south_wall"][4]             # the corner of the two walls
    line = np.array([(x - 0.028, y + 0.013), (x - 0.010, y + 0.0105), (x + 0.008, y + 0.009), (x + 0.018, y + 0.001), (x + 0.028, y - 0.010), (x + 0.038, y - 0.030)])
    P = np.array([[(*p, h) for p in line] for h in np.linspace(L.Z1 - 0.03, W["south_wall"][6] - L.COPING - 0.0008, 110)])
    P = rough(P, (-0.7, -0.7, 0), 3.1)
    b.sheet(P, "mortar_old", np.stack([P[..., 0] - P[..., 1], P[..., 2]], -1), uvoff=False)
    b.obj("trace_joints", coll)


def build(coll):
    bpy.context.view_layer.update()
    posts(coll)
    papers(coll)
    joints(coll)
    bicycle(coll)
