"""Soft things, hung up and dropped once in Blender's cloth solver and then kept: drape.npz (in the repository) holds the shapes at rest, build_scene.py only
reads them.

    <bpy python> drape.py [jacket scarf bag cover0 cover1 ...]      makes these again (a few minutes each) and writes drape.npz

Every thing is simulated in its own frame (metres, z up, floor or peg at the origin) against simple solid bodies: peg and wall, floor and the front of the desk,
books in the bag, the car under its cover. After the last frame the speed and the stretch are printed: below 3 mm/s and 4 % it counts as hanging still."""
import math
import os
import sys

import bpy  # noqa: I001
import numpy as np
from mathutils import Vector
from mathutils.geometry import delaunay_2d_cdt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
OUT = os.path.join(HERE, "drape.npz")
FPS = 60


def grid(nu, nv, off=0):
    i, j = np.meshgrid(np.arange(nu - 1), np.arange(nv - 1), indexing="ij")
    return np.stack([i * nv + j, (i + 1) * nv + j, (i + 1) * nv + j + 1, i * nv + j + 1], -1).reshape(-1, 4) + off


def new(name, V, F, E=()):
    me = bpy.data.meshes.new(name)
    me.from_pydata(np.asarray(V, float).tolist(), [tuple(map(int, e)) for e in E], [tuple(map(int, f)) for f in F])
    me.update(calc_edges=True)
    o = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(o)
    return o


def solid(name, V, F, gap=0.0025, rub=8.0):
    o = new(name, V, F)
    o.modifiers.new("c", "COLLISION")
    s = o.collision
    s.thickness_outer, s.thickness_inner, s.cloth_friction, s.damping = gap, 0.02, rub, 0.6
    return o


def box(name, lo, hi, **k):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    V = [(x, y, z) for z in (z0, z1) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    return solid(name, V, [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)], **k)


def lathe(name, prof, axis=0, c=(0, 0, 0), seg=24, **k):
    """prof: [(place along the axis, radius)]"""
    a = np.linspace(0, 2 * math.pi, seg, endpoint=False)
    V = np.array([[(p, r * math.cos(t), r * math.sin(t)) for t in a] for p, r in prof]).reshape(-1, 3)
    V = np.roll(V, axis, 1) + np.asarray(c, float)
    n = len(prof)
    F = [(i * seg + j, i * seg + (j + 1) % seg, (i + 1) * seg + (j + 1) % seg, (i + 1) * seg + j) for i in range(n - 1) for j in range(seg)]
    F += [tuple(range(seg))[::-1], tuple((n - 1) * seg + j for j in range(seg))]
    return solid(name, V, F, **k)


def run(o, seconds=3.0, mass=0.06, tension=40.0, shear=15.0, bend=0.5, damp=8.0, air=1.0, quality=12, own=0.004, gap=0.003, pin=None, sew=0.0, shrink=(0.0, 0.0), rim=None, cq=2):
    """Lets the cloth fall and come to rest; returns its corners."""
    s = bpy.context.scene
    s.render.fps = FPS
    n = int(seconds * FPS)
    s.frame_start, s.frame_end = 1, n
    m = o.modifiers.new("cloth", "CLOTH")
    c, q = m.settings, m.collision_settings
    m.point_cache.frame_start, m.point_cache.frame_end = 1, n
    c.quality, c.mass, c.air_damping, c.time_scale = quality, mass, air, 1.0
    c.tension_stiffness, c.compression_stiffness, c.shear_stiffness, c.bending_stiffness = tension, tension, shear, bend
    c.tension_damping = c.compression_damping = c.shear_damping = damp
    c.bending_damping, c.bending_model = 0.5, "ANGULAR"
    q.use_collision, q.collision_quality, q.distance_min = True, cq, gap
    q.use_self_collision, q.self_distance_min, q.self_friction = own > 0, max(own, 0.001), 5.0
    if pin is not None:
        g = o.vertex_groups.new(name="pin")
        for i, w in pin:
            g.add([int(i)], float(w), "REPLACE")
        c.vertex_group_mass, c.pin_stiffness = "pin", 5.0
    if sew:
        c.use_sewing_springs, c.sewing_force_max = True, sew
    if rim is not None:
        g = o.vertex_groups.new(name="rim")
        for i, w in rim:
            g.add([int(i)], float(w), "REPLACE")
        c.vertex_group_shrink = "rim"
    c.shrink_min, c.shrink_max = shrink
    e0 = np.array([e.vertices[:] for e in o.data.edges if not e.is_loose])
    v = np.empty(len(o.data.vertices) * 3)
    o.data.vertices.foreach_get("co", v)
    l0 = np.linalg.norm(v.reshape(-1, 3)[e0[:, 0]] - v.reshape(-1, 3)[e0[:, 1]], axis=1)
    last, speed = None, 9.0
    for f in range(1, n + 1):
        s.frame_set(f)
        if f == int(0.7 * n):
            c.air_damping = 4 * air + 2                       # brings it to rest
        if f >= n - 1:
            me = o.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
            v = np.empty(len(me.vertices) * 3)
            me.vertices.foreach_get("co", v)
            v = v.reshape(-1, 3).copy()
            if last is not None:
                speed = np.linalg.norm(v - last, axis=1) * FPS
            last = v
        if f % 60 == 0:
            print("   ", o.name, f, "of", n, flush=True)
    ln = np.linalg.norm(last[e0[:, 0]] - last[e0[:, 1]], axis=1) / l0
    print("  %s: %d corners, speed at the end %.1f mm/s (95 %%: %.1f), length of the threads %.3f (5 %%) %.3f %.3f (95 %%), box %s %s" % (o.name, len(last), 1e3 * speed.mean(), 1e3 * np.percentile(speed, 95), *np.percentile(ln, (5, 50, 95)), last.min(0).round(3), last.max(0).round(3)))
    return last


# ------------------------------------------------------------------ things
def scarf():
    """Over a turned peg that sticks out of the wall along -x (wall x = 0, peg along x at z = 0), one end longer than the other."""
    r = np.random.default_rng(5)
    lathe("peg", [(0.01, 0.0085), (-0.056, 0.0085), (-0.060, 0.014), (-0.068, 0.0155), (-0.075, 0.012), (-0.077, 0.001)], gap=0.0015)
    box("wall", (0.0, -0.8, -1.4), (0.05, 0.8, 0.5))
    nu, nv, wide, ln = 45, 241, 0.29, 1.62                    # across, along
    u, s = np.linspace(-0.5, 0.5, nu) * wide, np.linspace(0, ln, nv) - 0.70
    V = np.zeros((nu, nv, 3))
    f = r.uniform(0, 6.28, 6)
    # gathered in pleats: the way across the cloth is wound up in a wave whose length fits on the peg
    for j, t in enumerate(s):
        d = max(0.0, abs(t) - 0.03)
        o = d / (d + 0.10)
        w = 0.026 + 0.062 * o                                 # half width it takes here
        x = np.linspace(-1, 1, nu)
        need = math.sqrt(max((wide / (2 * w)) ** 2 - 1, 0.01))
        k = 3.0
        a = 2 * w / (2 * math.pi * k) * need * 1.25
        fold = a * np.sin(math.pi * k * x + f[0] + 0.6 * o) * (1 + 0.15 * np.sin(5 * x + f[1]))
        th = np.clip(t / 0.030, -1, 1) * math.pi / 2
        R = 0.024 + a
        V[:, j, 0] = -0.036 - 0.02 * o + w * x * (1 - 0.35 * o)
        V[:, j, 1] = math.sin(th) * (R + 0.03 * o) + fold * math.sin(th) + w * x * 0.5 * o
        V[:, j, 2] = math.cos(th) * R - d + fold * math.cos(th) + 0.01
    V[..., 0] = np.minimum(V[..., 0], -0.008)
    o = new("scarf", V.reshape(-1, 3), grid(nu, nv))
    P = run(o, 4.0, mass=0.05, tension=35, shear=12, bend=0.25, own=0.0015, gap=0.002, air=1.0, quality=6)
    U, S = np.meshgrid(u, s, indexing="ij")
    return P, grid(nu, nv), np.stack([U.ravel(), S.ravel()], 1), dict(nu=nu, nv=nv)


def flat(outline, step, holes=()):
    """Triangulated plane figure: corners, triangles."""
    P = []
    for a, b in zip(outline, np.roll(outline, -1, 0)):
        n = max(1, int(round(np.linalg.norm(b - a) / step)))
        P += [a + (b - a) * i / n for i in range(n)]
    P = np.array(P)
    n = len(P)
    lo, hi = P.min(0), P.max(0)
    G = np.array([(x + (step / 2 if k % 2 else 0), y) for k, y in enumerate(np.arange(lo[1], hi[1], step * 0.87)) for x in np.arange(lo[0], hi[0], step)])
    a, c = P[None], np.roll(P, -1, 0)[None]                   # inside: a ray to the right cuts the outline an odd number of times
    x, y = G[:, :1], G[:, 1:]
    cut = ((a[..., 1] > y) != (c[..., 1] > y)) & (x < (c[..., 0] - a[..., 0]) * (y - a[..., 1]) / np.where(c[..., 1] == a[..., 1], 1.0, c[..., 1] - a[..., 1]) + a[..., 0])
    G = G[cut.sum(1) % 2 == 1]
    G = G[np.linalg.norm(G[:, None] - P[None], axis=2).min(1) > 0.55 * step]
    v, _, f, *_ = delaunay_2d_cdt([Vector(map(float, p)) for p in np.vstack([P, G])], [(i, (i + 1) % n) for i in range(n)], [], 1, 1e-7)
    return np.array([p[:] for p in v]), np.array([t for t in f if len(t) == 3]), n


def jacket():
    """A lined jacket hung up by the loop in its collar: front open, one sleeve in front of the other, all its weight on one point."""
    lathe("peg", [(0.01, 0.0085), (-0.056, 0.0085), (-0.060, 0.014), (-0.068, 0.0155), (-0.075, 0.012), (-0.077, 0.001)], gap=0.0015)
    box("wall", (0.0, -0.8, -1.6), (0.05, 0.8, 0.5))
    h = 0.0125
    cut = lambda neck: [(0.0, -neck), (0.045, -neck * 0.80), (0.080, 0.0), (0.160, -0.022), (0.235, -0.062), (0.262, -0.095), (0.585, -0.575), (0.475, -0.640), (0.262, -0.300), (0.262, -0.500), (0.275, -0.760), (0.0, -0.775)]      # noqa: E731
    V, F, n = [], [], 0
    parts = {}
    for name, neck, sides in (("back", 0.018, (1, -1)), ("left", 0.085, (1,)), ("right", 0.085, (-1,))):
        q = np.array(cut(neck), float)
        if len(sides) == 2:
            q = np.vstack([q, (q[1:-1] * (-1, 1))[::-1]])
        elif sides[0] < 0:
            q = (q * (-1, 1))[::-1]
        if name != "back":                                    # the fronts lap over in the middle
            q[np.abs(q[:, 0]) < 1e-9, 0] = -0.018 * sides[0]
        P, T, m = flat(q, h)
        x = -0.014 if name == "back" else -0.030
        d = 0.008 if name == "left" else 0.0
        out = np.abs(P[:, 0]) / 0.3
        V.append(np.column_stack([np.full(len(P), x - d) + (0.006 * np.clip(out, 0, 1.5) if name != "back" else 0), P[:, 0], P[:, 1]]))
        T = T if name == "back" else T[:, ::-1]
        F.append(T + n)
        parts[name] = (n, n + len(P), P, m)
        n += len(P)
    V, F = np.vstack(V), np.vstack(F)
    # seams: shoulders, sleeves, sides. Corners of the outlines that lie on each other become one
    a0, a1, PA, ma = parts["back"]
    lut = np.arange(n)
    for name in ("left", "right"):
        b0, b1, PB, mb = parts[name]
        for i in range(mb):
            p = PB[i]
            e = np.array([0.475 - 0.585, -0.640 + 0.575])     # along the cuff
            c = np.array([abs(p[0]) - 0.585, p[1] + 0.575])
            t = float(c @ e / (e @ e))
            cuff = 0.03 < t < 0.97 and np.linalg.norm(c - t * e) < 1e-3
            if p[1] < -0.755 or abs(p[0]) < 0.0785 or cuff:     # hem, neck, front edge and cuffs stay open
                continue
            k = int(np.argmin(np.linalg.norm(PA[:ma] - p, axis=1)))
            if np.linalg.norm(PA[k] - p) < 0.006:
                lut[b0 + i] = a0 + k
    F = lut[F]
    use, inv = np.unique(F, return_inverse=True)
    UV = np.vstack([np.column_stack([parts[k][2][:, 0] + s, parts[k][2][:, 1]]) for k, s in (("back", 0.0), ("left", 2.0), ("right", 4.0))])[use]
    V, F = V[use], inv.reshape(F.shape)
    back = use < a1
    top = int(np.argmin(np.linalg.norm(V[:, 1:] - (0.0, -0.018), axis=1) + 9 * ~back))
    o = new("jacket", V, F)
    pin = [(i, 1.0) for i in np.flatnonzero(back & (np.linalg.norm(V[:, 1:] - V[top, 1:], axis=1) < 0.014))]
    # it hangs from the peg: loop of 25 mm below the head
    dz = -0.010 - V[top, 2]
    for v in o.data.vertices:
        v.co.z += dz
        v.co.x -= 0.006
    print("  jacket: pinned", len(pin))
    P = run(o, 5.0, mass=0.09, tension=45, shear=18, bend=2.2, own=0.003, gap=0.003, air=1.2, pin=pin, quality=7)
    return P, F, UV, dict(back=back.astype(np.int8))


def bag():
    """Cotton bag with three books and a jumper in it, on the floor (z = 0), leaning against the desk (plane x = 0.085), handles fallen over."""
    box("floor", (-1, -1, -0.05), (1, 1, 0.0))
    box("desk", (0.085, -1, -0.01), (0.20, 1, 1.0))
    r = np.random.default_rng(12)

    def book(name, c, half, tilt, turn, z):
        V = np.array([(x, y, w) for w in (-1, 1) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]) * half
        a, t = tilt, turn
        Ry = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
        Rz = np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
        V = V @ Ry.T @ Rz.T
        V[:, 2] -= V[:, 2].min()
        return solid(name, V + np.array([*c, z]), [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)], gap=0.003, rub=4.0)
    book("b0", (0.026, 0.012), (0.016, 0.120, 0.080), 0.16, 0.03, 0.006)
    book("b1", (-0.012, -0.010), (0.013, 0.100, 0.070), 0.20, -0.05, 0.006)
    book("b2", (-0.046, 0.020), (0.012, 0.082, 0.058), 0.30, 0.10, 0.006)
    nu, nv, W, H = 122, 66, 0.360, 0.390                      # round it (closed), up
    a = np.linspace(0, 2 * math.pi, nu, endpoint=False)
    V = np.zeros((nu, nv, 3))
    for j, t in enumerate(np.linspace(0, 1, nv)):
        d = 0.074 * min(1.0, (t / 0.10 + 0.02)) ** 0.5       # half depth: a seam at the bottom, open at the top
        # an oval whose way round stays 2 W
        w = W / 2 * (1 - 0.30 * (d / 0.074) ** 2)
        c, s = np.cos(a), np.sin(a)
        V[:, j] = np.stack([d * np.sign(s) * np.abs(s) ** 0.8, w * np.sign(c) * np.abs(c) ** 0.55, np.full(nu, 0.0035 + H * t * (0.98 if t > 0.1 else 1))], 1)
    V[..., 0] += -0.006 + 0.05 * (V[..., 2] / H) ** 1.5
    V[..., 0] = np.minimum(V[..., 0], 0.081)
    V += r.normal(0, 0.0004, V.shape)
    F = np.array([(i * nv + j, ((i + 1) % nu) * nv + j, ((i + 1) % nu) * nv + j + 1, i * nv + j + 1) for i in range(nu) for j in range(nv - 1)])
    # the seam at the bottom: front and back corners pairwise, closed by springs
    E = [(i * nv, ((nu - i) % nu) * nv) for i in range(1, nu // 2)]
    V = V.reshape(-1, 3)
    parts, UV = [len(V)], [np.stack(np.meshgrid(np.arange(nu) * 2 * W / nu, np.linspace(0, H, nv), indexing="ij"), -1).reshape(-1, 2)]
    for sg in (-1, 1):                                        # handles: bands of 26 mm, 0.52 m long, sewn on 0.05 m deep
        n, m = 105, 5
        s = np.linspace(0, 1, n)
        y0, y1 = 0.080, -0.080
        up = np.sin(math.pi * s) ** 0.75
        C = np.stack([np.full(n, sg * 0.060), y0 + (y1 - y0) * s, H + 0.012 + 0.170 * up], 1)
        C[:, 0] += 0.05 + (0.004 * sg if sg > 0 else -0.004)
        T = np.gradient(C, axis=0)
        T /= np.linalg.norm(T, axis=1, keepdims=True)
        side = np.cross(T, (1, 0, 0))
        B = C[:, None] + side[:, None] * (np.linspace(-0.013, 0.013, m))[None, :, None]
        B[..., 0] = np.minimum(B[..., 0], 0.081)
        o0 = len(V)
        V = np.vstack([V, B.reshape(-1, 3)])
        F = np.vstack([F, grid(n, m, o0)])
        UV.append(np.stack(np.meshgrid(s * 0.52, np.linspace(0, 0.026, m), indexing="ij"), -1).reshape(-1, 2) + (3 + sg, 0))
        parts.append(len(V))
        for e, y in ((0, y0), (n - 1, y1)):
            for k in range(m):
                p = V[o0 + e * m + k]
                q = np.linalg.norm((V[:nu * nv] - p) * (1, 1, 0.6), axis=1) + 9 * (np.sign(V[:nu * nv, 0] - 0.05 - 0.0) != sg) * (np.abs(V[:nu * nv, 2] - H) < 0.06)
                E.append((o0 + e * m + k, int(np.argmin(q))))
    o = new("bag", V, F, E)
    P = run(o, 4.5, mass=0.05, tension=40, shear=20, bend=0.45, own=0.0018, gap=0.0025, sew=6.0, air=1.0, quality=7)
    P[:, 2] = np.maximum(P[:, 2], 0.0004)
    return P, F, np.vstack(UV), dict(parts=np.array(parts), nu=nu, nv=nv)


def cover(k):
    """Cover of woven polyester over the car: cut 4 % too large, a rubber band in its hem. Under it the closed shape of the model."""
    import units
    o = units.car_scan()
    # the largest connected part is the cover, the others are wheels
    V = np.empty(len(o.data.vertices) * 3)
    o.data.vertices.foreach_get("co", V)
    V = V.reshape(-1, 3)
    F = [p.vertices[:] for p in o.data.polygons]
    lut = {}
    key = [tuple(np.round(p, 5)) for p in V]
    w = np.array([lut.setdefault(q, len(lut)) for q in key])
    Q = np.zeros((len(lut), 3))
    Q[w] = V
    F = [tuple(dict.fromkeys(w[list(f)])) for f in F]
    F = [f for f in F if len(f) >= 3]
    root = np.arange(len(Q))

    def find(i):
        while root[i] != i:
            root[i] = root[root[i]]
            i = root[i]
        return i
    for f in F:
        for a in f[1:]:
            root[find(a)] = find(f[0])
    g = np.array([find(i) for i in range(len(Q))])
    big = np.bincount(g).argmax()
    f_ = [f for f in F if g[f[0]] == big]
    use, inv = np.unique(np.concatenate([np.array(f) for f in f_]), return_inverse=True)
    C, n = Q[use], 0
    G = []
    for f in f_:
        G.append(tuple(inv[n:n + len(f)]))
        n += len(f)
    bpy.data.objects.remove(o)
    bpy.context.view_layer.update()
    src = new("shape", C, G)
    print("  cover: corners of the model", len(C), "box", C.min(0).round(3), C.max(0).round(3))
    N = np.array([v.normal[:] for v in src.data.vertices])
    mid = C.mean(0)
    if ((C - mid) * N).sum(1).mean() < 0:
        N = -N
    for v, p, q in zip(src.data.vertices, C, N):              # the body: 22 mm inside the cover of the model
        v.co = p - q * 0.022
    src.modifiers.new("c", "COLLISION")
    s = src.collision
    s.thickness_outer, s.thickness_inner, s.cloth_friction, s.damping = 0.004, 0.03, 12.0, 0.6
    box("floor", (-4, -3, -0.05), (4, 3, 0.0))
    # the cloth: the same skin, finer
    fine = new("fine", C, G)
    m = fine.modifiers.new("s", "SUBSURF")
    m.subdivision_type, m.levels, m.render_levels = "SIMPLE", 2, 2
    me = bpy.data.meshes.new_from_object(fine.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(fine)
    P = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", P)
    P = P.reshape(-1, 3)
    T = [p.vertices[:] for p in me.polygons]
    cnt = {}
    for t in T:
        for a, b in zip(t, t[1:] + t[:1]):
            cnt[min(a, b), max(a, b)] = cnt.get((min(a, b), max(a, b)), 0) + 1
    hem = sorted({i for e, c in cnt.items() if c == 1 for i in e})
    r = np.random.default_rng(40 + k)
    ph = r.uniform(0, 6.28, 6)
    P = P + np.stack([0 * P[:, 0], 0.004 * np.sin(P[:, 0] * 9 + ph[0]) * np.sin(P[:, 2] * 8 + ph[1]), 0.004 * np.sin(P[:, 0] * 7 + ph[2] + 2 * np.sin(P[:, 1] * 5 + ph[3]))], 1)
    o = new("cover%d" % k, P, T)
    print("  cover: cloth", len(P), "hem", len(hem))
    out = run(o, 3.0, mass=0.12, tension=30, shear=10, bend=0.35, own=0.0, gap=0.004, air=1.5, quality=6, shrink=(-0.045 - 0.012 * k, 0.16), rim=[(i, 1.0) for i in hem])
    return out, T, P[:, :2].copy(), dict(hem=np.array(hem))


TABLES = dict(table1=(1.150, 0.612, 0.9, 0.018), table2=(1.050, 0.597, -1.3, -0.030), table3=(1.050, 0.556, 0.5, 0.026))       # stalls.py: depth of the stand, length in front, laid askew (deg, m)


def cloth(name):
    """Cloth over the boards of a stall, 2.2 m wide: u along the front, v from the front face of the stand (0) to its rear, z = 0 the top. It lies flat where goods stand on it
    and hangs over three edges; then the posts and the way through (plates that come in slowly) press the folds of the corners back into the stand."""
    D, front, skew, shift = TABLES[name]
    W, U0, V0, side, step = 2.2, 0.047, 0.028, 0.225, 0.0125
    seed = int(name[-1])
    r = np.random.default_rng(60 + seed)
    box("boards", (U0 + 0.002, V0 + 0.002, -0.070), (W - U0 - 0.002, D - 0.038, -0.0022), gap=0.0018, rub=10.0)
    for nm, lo, hi, d in (("front", (-0.6, -0.034, -1.0), (W + 0.6, 0.0035, 0.06), (0, -1.15, 0)), ("left", (-0.034, -0.9, -1.0), (0.0335, D + 0.4, 0.06), (-0.75, 0, 0)),
                          ("right", (W - 0.0335, -0.9, -1.0), (W + 0.034, D + 0.4, 0.06), (0.75, 0, 0))):
        o = box(nm, lo, hi, gap=0.0015, rub=2.0)
        for t, k in ((1, 1.0), (50, 1.0), (75, 0.22), (150, 0.0)):
            o.location = [q * k for q in d]
            o.keyframe_insert("location", frame=t)
    nu, nv = int(round((W - 2 * U0 + 2 * side) / step)) + 1, int(round((D - 0.036 - V0 + front) / step)) + 1
    u, v = np.meshgrid(np.linspace(U0 - side, W - U0 + side, nu), np.linspace(V0 - front, D - 0.036, nv), indexing="ij")
    a = math.radians(skew)
    x = W / 2 + (u - W / 2) * math.cos(a) - (v - D / 2) * math.sin(a) + shift
    y = D / 2 + (u - W / 2) * math.sin(a) + (v - D / 2) * math.cos(a)
    y = np.where(y > D - 0.036, D - 0.036, y)                 # the rear edge is tucked straight along the wall
    V = np.stack([x, y, np.zeros_like(x)], -1).reshape(-1, 3)
    lies = (V[:, 0] > U0 + 0.018) & (V[:, 0] < W - U0 - 0.018) & (V[:, 1] > V0 + 0.018)
    f = r.uniform(0, 6.28, 4)
    V[:, 2] = np.where(lies, 0.0, 0.002 * np.sin(V[:, 0] * 11 + f[0]) * np.sin(V[:, 1] * 9 + f[1]) + 0.0015 * np.sin(V[:, 0] * 23 + f[2]))
    o = new(name, V, grid(nu, nv))
    P = run(o, 5.0, mass=0.09, tension=35, shear=9, bend=0.55, own=0.0016, gap=0.0018, air=1.4, quality=7, pin=[(i, 1.0) for i in np.flatnonzero(lies)])
    P[lies, 2] = 0.0
    P[:, 2] = np.minimum(P[:, 2], 0.0)
    print("  %s: u %.4f .. %.4f, v from %.4f, longest %.3f" % (name, P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 2].min()))
    return P, grid(nu, nv), np.stack([u, v], -1).reshape(-1, 2), {}


THINGS = dict(table1=lambda: cloth("table1"), table2=lambda: cloth("table2"), table3=lambda: cloth("table3"), scarf=scarf, jacket=jacket, bag=bag, cover0=lambda: cover(0), cover1=lambda: cover(1))


def pack(F):
    """triangles and quads in one array of four, triangles with the last corner twice"""
    return np.array([tuple(f) if len(f) == 4 else (*f, f[2]) for f in F], np.int32)


def has(name):
    """A thing that did not come out well is not in the file, and then not in the scene either."""
    if not os.path.exists(OUT):
        return False
    with np.load(OUT) as d:
        return name + "|v" in d.files


def load(name):
    with np.load(OUT) as d:
        q = {k.split("|")[1]: d[k] for k in d.files if k.startswith(name + "|")}
    F = q["f"]
    t = F[:, 2] == F[:, 3]
    return q["v"].astype(float), [a for a in (F[~t], F[t][:, :3]) if len(a)], q["uv"].astype(float), q


def soft(b, name, mat, thick, levels=1, move=(0, 0, 0), smooth=0, half=None):
    """The thing of this name as a closed cloth in the mesh builder b, rounded once more than it was simulated. Returns its surface (corners, triangles, uv).
    half: widest it may be to either side of x = 0 and y = 0 (its shape in the physics); what bulges further is pressed flat, in its order."""
    import bl
    import stalls
    V, F, uv, _ = load(name)
    V = V + np.asarray(move, float)
    o = new("tmp_" + name, V, [tuple(f) for a in F for f in a])
    lay = o.data.uv_layers.new(name="UVMap")
    k = np.empty(len(o.data.loops), np.int32)
    o.data.loops.foreach_get("vertex_index", k)
    lay.data.foreach_set("uv", uv[k].astype(np.float32).ravel())
    if smooth:
        m = o.modifiers.new("l", "SMOOTH")
        m.factor, m.iterations = 0.5, smooth
    if levels:
        m = o.modifiers.new("s", "SUBSURF")
        m.levels = m.render_levels = levels
    me = bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    V, T = bl.arrays(me)
    li = np.empty(len(me.loops), np.int32)
    me.loops.foreach_get("vertex_index", li)
    q = np.empty(len(me.loops) * 2, np.float32)
    me.uv_layers[0].data.foreach_get("uv", q)
    U = np.zeros((len(V), 2))
    U[li] = q.reshape(-1, 2)
    V = V.astype(float).copy()
    bpy.data.objects.remove(o)
    for k, h in enumerate(half or ()):
        c = h - 0.075
        a_ = np.abs(V[:, k])
        V[:, k] = np.sign(V[:, k]) * np.where(a_ > c, c + (h - c) * np.tanh((a_ - c) / (h - c)), a_)
    if b is not None:
        stalls.skin(b, V, T.copy(), U, mat, thick)
    return V, T.copy(), U


def main(names):
    global OUT
    if names[:1] == ["join"]:                                # drape.py join a.npz b.npz: one file of several
        old = dict(np.load(OUT)) if os.path.exists(OUT) else {}
        for p in names[1:]:
            new_ = dict(np.load(p))
            old = {k: v for k, v in old.items() if k.split("|")[0] not in {q.split("|")[0] for q in new_}} | new_
        np.savez_compressed(OUT, **old)
        return
    OUT = os.environ.get("DRAPE", OUT)                       # several at once: each its own file
    old = dict(np.load(OUT)) if os.path.exists(OUT) else {}
    for n in names:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        V, F, UV, more = THINGS[n]()
        old = {k: v for k, v in old.items() if not k.startswith(n + "|")}
        old.update({f"{n}|v": np.round(V, 5).astype(np.float32), f"{n}|f": pack(F), f"{n}|uv": np.round(UV, 5).astype(np.float32), **{f"{n}|{k}": np.asarray(v) for k, v in more.items()}})
        np.savez_compressed(OUT, **old)
    print("drape.npz", {k: v.shape for k, v in old.items() if k.endswith("|v")}, "%.0f KB" % (os.path.getsize(OUT) / 1024))


if __name__ == "__main__":
    main(sys.argv[1:] or list(THINGS))
