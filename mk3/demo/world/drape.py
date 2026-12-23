"""Soft things, hung up and dropped once in Blender's cloth solver and then kept: drape.npz (in the repository) holds the shapes at rest, build_scene.py only
reads them.

    <bpy python> drape.py [jacket cover0 cover1 table1 ...]      makes these again (a few minutes each) and writes drape.npz

Every thing is simulated in its own frame (metres, z up, floor or peg at the origin) against simple solid bodies: peg and wall, the car under
its cover, the boards of a stall. A scarf and a bag with books were tried too and did not come out well: they are not
in the scene. After the last frame the speed and the stretch are printed: jacket and
table cloths hang still (below 5 mm/s), the covers' hems still tremble on their rubber band (0.1 m/s) when their shape is taken."""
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


def tailor(b, V, T, U, mat, thick):
    """What makes a jacket of the hanging cloth: button band, collar, pockets with flaps, cuffs, felled seams, buttons. Each is a second layer of cloth that is laid on the
    pattern (U: metres; back + 0, left front + 2, right front + 4) and follows every fold of what is below it."""
    from scipy.interpolate import LinearNDInterpolator, NearestNDInterpolator
    import bl
    import stalls
    n = np.zeros_like(V)
    f = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])
    for i in range(3):
        np.add.at(n, T[:, i], f)
    n = bl.unit(n)
    e = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])                              # at the seams the pattern jumps from one part to the other: not from there
    jump = np.linalg.norm(U[e[:, 0]] - U[e[:, 1]], axis=1) > 2.0 * np.linalg.norm(V[e[:, 0]] - V[e[:, 1]], axis=1) + 0.004
    good = np.ones(len(V), bool)
    good[e[jump].ravel()] = False
    W, ok = U - np.column_stack([2.0 * np.round(U[:, 0] / 2.0), 0 * U[:, 0]]), good.copy()       # one run of the weave across the seams
    while not ok.all():
        s, k = np.zeros((len(V), 2)), np.zeros(len(V))
        for i, j in ((0, 1), (1, 0)):
            m = ok[e[:, j]] & ~ok[e[:, i]]
            np.add.at(s, e[m, i], W[e[m, j]])
            np.add.at(k, e[m, i], 1)
        if not k.any():
            break
        W[k > 0] = s[k > 0] / k[k > 0][:, None]
        ok |= k > 0
    stalls.skin(b, V, T, W, mat, thick)
    P = {}
    for k, (lo, hi) in dict(back=(-1.0, 1.0), left=(1.2, 2.8), right=(3.2, 4.8)).items():
        m = np.flatnonzero((U[:, 0] > lo) & (U[:, 0] < hi) & good)
        q, x = U[m] - (dict(back=0, left=2, right=4)[k], 0), np.hstack([V[m], n[m]])
        a, c = LinearNDInterpolator(q, x), NearestNDInterpolator(q, x)
        P[k] = lambda p, a=a, c=c: np.where(np.isfinite(r := a(p)), r, c(p))

    def patch(part, Q, off, puff=0.0, soft=0.004, crease=0.0):
        """Q: points of the pattern, n x m x 2. off: how far the layer lies above the cloth below, puff: more in its middle"""
        a, m = Q.shape[:2]
        x = P[part](Q.reshape(-1, 2))
        p, nn = x[:, :3].reshape(a, m, 3), bl.unit(x[:, 3:]).reshape(a, m, 3)
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(Q[:, m // 2], axis=0), axis=1))])
        w = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(Q[a // 2], axis=0), axis=1))])
        e = np.minimum(np.minimum(s, s[-1] - s)[:, None], np.minimum(w, w[-1] - w)[None])
        d = off * np.sqrt(np.clip(e / soft, 0, 1)) + puff * np.clip(e / 0.02, 0, 1) - crease * np.exp(-((e - 0.0065) / 0.0011) ** 2) - 0.0004 * (e < 1e-9)          # rounded edge, a seam 6 mm inside it
        X = p + nn * d[..., None]
        flip = np.sum(np.cross(X[a // 2 + 1, m // 2] - X[a // 2, m // 2], X[a // 2, m // 2 + 1] - X[a // 2, m // 2]) * nn[a // 2, m // 2]) < 0
        b.sheet(X, mat, Q, flip=bool(flip), uvoff=False)

    def field(x0, x1, y0, y1, h=0.0035):
        x, y = np.meshgrid(np.linspace(x0, x1, int(abs(x1 - x0) / h) + 2), np.linspace(y0, y1, int(abs(y1 - y0) / h) + 2), indexing="ij")
        return np.stack([x, y], -1)

    def quad(c, na, nb):
        """bilinear between four corners"""
        c = np.array(c, float)
        s, t = np.linspace(0, 1, na)[:, None, None], np.linspace(0, 1, nb)[None, :, None]
        return (1 - s) * ((1 - t) * c[0] + t * c[1]) + s * ((1 - t) * c[3] + t * c[2])
    for k, sg in (("left", 1.0), ("right", -1.0)):
        q = np.array((sg, 1.0))
        patch(k, field(0.075, 0.212, -0.690, -0.525) * q, 0.0016, 0.0012, crease=0.0007)                            # pocket, then its flap
        patch(k, quad([(0.071, -0.505), (0.071, -0.566), (0.216, -0.566), (0.216, -0.505)], 42, 19) * q, 0.0036, 0.0010, crease=0.0008)
        patch(k, quad([(0.085, -0.205), (0.085, -0.243), (0.178, -0.243), (0.178, -0.205)], 28, 12) * q, 0.0024, 0.0008, crease=0.0008)             # breast pocket: only the flap
        s, t = np.linspace(0, 1, 34), np.linspace(0, 1, 20)   # collar: from the neck outwards, longest at its tip in front
        neck = np.stack([np.interp(s, (0, 0.52, 1), (0.004, 0.048, 0.077)), np.interp(s, (0, 0.52, 1), (-0.088, -0.067, -0.006))], 1)
        wide = np.stack([np.interp(s, (0, 0.52, 1), (0.026, 0.050, 0.044)), np.interp(s, (0, 0.52, 1), (-0.082, -0.050, -0.026))], 1)
        patch(k, (neck[:, None] + wide[:, None] * t[None, :, None]) * q, 0.0034, 0.0022, crease=0.0008)
        c0, c1, back = np.array([0.572, -0.574]), np.array([0.480, -0.629]), np.array([-0.036, 0.052]) * 0.62
        for part in (k, "back"):
            patch(part, quad([c0, c0 + back, c1 + back, c1], 30, 12) * q, 0.0015, 0.0003, crease=0.0006)             # cuff
            a = np.stack([np.interp(np.linspace(0, 1, 70), (0, 0.4, 1), (0.206, 0.226, 0.252)), np.linspace(-0.058, -0.285, 70)], 1)
            patch(part, (a[:, None] + np.linspace(-0.0045, 0.0045, 6)[None, :, None] * (1, 0)) * q, 0.0008, soft=0.002)            # seam of the sleeve
    patch("left", field(-0.0115, 0.030, -0.752, -0.128), 0.0014, 0.0003, crease=0.0006)
    for y in np.linspace(-0.150, -0.665, 6):
        x = P["left"](np.array([[0.008, y]]))[0]
        z = bl.unit(x[3:])
        u = bl.unit(np.cross(z, (0.0, 0.3, 1.0)))
        b.rev([(0.0092, 0.0), (0.0092, 0.0020), (0.0080, 0.0029), (0.0062, 0.0022), (0.0001, 0.0020)], "black_wood", 24, c=x[:3] + z * 0.0016, R=np.stack([u, np.cross(z, u), z], 1))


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


THINGS = dict(table1=lambda: cloth("table1"), table2=lambda: cloth("table2"), table3=lambda: cloth("table3"), jacket=jacket, cover0=lambda: cover(0), cover1=lambda: cover(1))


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


def soft(b, name, mat, thick, levels=1, move=(0, 0, 0), smooth=0, half=None, form=None):
    """The thing of this name as a closed cloth in the mesh builder b, rounded once more than it was simulated. Returns its surface (corners, triangles, uv).
    half: widest it may be to either side of x = 0 and y = 0 (its shape in the physics); what bulges further is pressed flat, in its order.
    form: moves the simulated corners before the rounding, V -> V."""
    import bl
    import stalls
    V, F, uv, _ = load(name)
    V = form(V) if form else V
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
