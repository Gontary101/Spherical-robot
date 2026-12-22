"""Cloth that hangs and lies: garments and blankets are cut flat, sewn, dropped with Blender's cloth solver and saved as rest shapes in
cloth.npz (the repository keeps the result; props.py only reads it).

    <bpy python> cloth.py [coat scarf blanket throw cushion ...]      writes cloth.npz
"""
import math
import os
import sys

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
FILE = os.path.join(HERE, "cloth.npz")


def grid(nx, ny, f):
    """Vertices f(i/nx, j/ny) and quads of a grid."""
    P = np.array([[f(i / nx, j / ny) for j in range(ny + 1)] for i in range(nx + 1)], float)
    i, j = np.meshgrid(np.arange(nx), np.arange(ny), indexing="ij")
    k = ny + 1
    return P.reshape(-1, 3), np.stack([i * k + j, (i + 1) * k + j, (i + 1) * k + j + 1, i * k + j + 1], -1).reshape(-1, 4)


def tube(n, m, f, close=True):
    """Tube: ring index i of n around, j of m along; f(a, t)."""
    P = np.array([[f(2 * math.pi * i / n, j / m) for j in range(m + 1)] for i in range(n)], float)
    k = m + 1
    F = [(i * k + j, ((i + 1) % n) * k + j, ((i + 1) % n) * k + j + 1, i * k + j + 1) for i in range(n) for j in range(m)]
    return P.reshape(-1, 3), np.array(F)


def weld(parts, d=0.004):
    """One mesh from pieces, seams closed where vertices meet."""
    V, F, n = [], [], 0
    for v, f in parts:
        V.append(v)
        F += [tuple(int(q) + n for q in g) for g in f]
        n += len(v)
    import bmesh
    me = bpy.data.meshes.new("c")
    me.from_pydata(np.concatenate(V).tolist(), [], F)
    b = bmesh.new()
    b.from_mesh(me)
    bmesh.ops.remove_doubles(b, verts=b.verts, dist=d)
    b.to_mesh(me)
    b.free()
    return me


def solid(name, v, f, thick=0.004):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(p) for p in v], [], [tuple(int(i) for i in g) for g in f])
    o = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(o)
    o.modifiers.new("c", "COLLISION")
    o.collision.thickness_outer = thick
    o.collision.cloth_friction = 18
    return o


def box(name, lo, hi, **k):
    lo, hi = np.array(lo, float), np.array(hi, float)
    v = np.array([[(lo, hi)[(i >> a) & 1][a] for a in range(3)] for i in range(8)])
    return solid(name, v, [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)], **k)


def drop(me, pin=None, frames=110, mass=0.35, stiff=12.0, bend=0.6, self_col=True, wind=None, damp=1.0, dist=0.004, press=None):
    s = bpy.context.scene
    o = bpy.data.objects.new("cloth", me)
    s.collection.objects.link(o)
    if pin is not None:
        g = o.vertex_groups.new(name="pin")
        g.add([int(i) for i in pin], 1.0, "REPLACE")
    m = o.modifiers.new("cloth", "CLOTH")
    q = m.settings
    q.quality, q.mass, q.time_scale = 9, mass, 1.0
    q.tension_stiffness = q.compression_stiffness = stiff
    q.shear_stiffness, q.bending_stiffness = stiff * 0.4, bend
    q.air_damping = damp
    if pin is not None:
        q.vertex_group_mass = "pin"
    if press:
        q.use_pressure, q.uniform_pressure_force = True, press
    c = m.collision_settings
    c.use_self_collision, c.self_distance_min, c.distance_min, c.collision_quality = self_col, dist, dist, 4
    m.point_cache.frame_end = frames
    s.frame_end = frames
    for f in range(1, frames + 1):
        s.frame_set(f)
    e = o.evaluated_get(bpy.context.evaluated_depsgraph_get())
    v = np.empty(len(e.data.vertices) * 3, np.float32)
    e.data.vertices.foreach_get("co", v)
    F = np.array([list(p.vertices) + [p.vertices[-1]] * (4 - len(p.vertices)) for p in me.polygons], np.int32)
    return v.reshape(-1, 3), F


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)


# ------------------------------------------------------------------ the pieces (each in its own axes, see the doc strings)
def coat():
    """Wool coat on a peg: wall is the plane x = 0, the peg at the origin, 0.95 m long, unbuttoned."""
    h = 0.016

    def body(a, t):                                           # flattened tube, shoulders at t = 0; a = 0 the left side seam
        w = (0.215 + 0.075 * t) * (1.0 if t > 0.04 else 0.96)
        c, s = math.cos(a), math.sin(a)
        slope = 0.055 * abs(c) ** 1.5 * (1 - t)                # shoulders fall away
        return (0.055 + 0.038 * s * (1 + 0.6 * t), w * np.sign(c) * abs(c) ** 0.75, -0.05 - slope - 0.93 * t)
    n, m = 56, 62
    v, f = tube(n, m, body)
    k = m + 1
    open_ = int(n / 4)                                        # front edge, away from the wall
    f = np.array([g for g in f if not (g[0] // k == open_ and (g[0] % k) > 1)])
    parts = [(v, f)]
    top = v.reshape(n, k, 3)[:, 0]

    def yoke(i, j):                                           # closes the shoulders to the collar
        p = top[int(round(i * n)) % n]
        q = np.array([0.055 + 0.030 * math.sin(2 * math.pi * i), 0.055 * math.cos(2 * math.pi * i), -0.012])
        return p * (1 - j) + q * j
    parts.append(grid(n, 6, yoke))
    neck = np.array([yoke(i / n, 1.0) for i in range(n)])

    def collar(i, j):
        p = neck[int(round(i * n)) % n]
        return p + np.array([0.014 * math.sin(2 * math.pi * i), 0.014 * math.cos(2 * math.pi * i), 0.045]) * j
    parts.append(grid(n, 3, collar))
    me = weld(parts, 0.0015)
    slv = []
    for s in (-1, 1):                                         # sleeves, sewn on at the shoulder
        def sl(a, t, s=s):
            r = 0.072 - 0.022 * t
            return (0.055 + 0.62 * r * math.sin(a), s * (0.243 + 0.02 * t + 0.80 * r * math.cos(a)), -0.12 - 0.62 * t)
        slv.append(tube(22, 38, sl))
    V = [np.array([q.co for q in me.vertices])] + [q[0] for q in slv]
    F = [np.array([list(p.vertices) + [p.vertices[-1]] * (4 - len(p.vertices)) for p in me.polygons])]
    n0 = len(V[0])
    E, pins = [], []
    from mathutils.kdtree import KDTree
    kd = KDTree(n0)
    for i, p in enumerate(V[0]):
        kd.insert(p, i)
    kd.balance()
    base = n0
    for v2, f2 in slv:
        F.append(f2 + base)
        for i in range(22):                                   # sewing threads from the sleeve's head to the body
            q = v2[i * 39]
            E.append((base + i * 39, kd.find(q)[1]))
        base += len(v2)
    V = np.concatenate(V)
    me = bpy.data.meshes.new("coat")
    faces = [tuple(dict.fromkeys(int(i) for i in g)) for g in np.concatenate(F)]
    me.from_pydata(V.tolist(), E, faces)
    pins = [i for i, p in enumerate(V[:n0]) if p[2] > -0.006 and p[0] < 0.045 and abs(p[1]) < 0.035]
    box("wall", (-0.05, -1, -2), (0.0, 1, 0.5))
    box("peg", (0.0, -0.008, -0.03), (0.075, 0.008, -0.012))
    s = bpy.context.scene
    o = bpy.data.objects.new("cloth", me)
    s.collection.objects.link(o)
    g = o.vertex_groups.new(name="pin")
    g.add(pins, 1.0, "REPLACE")
    m = o.modifiers.new("cloth", "CLOTH")
    q = m.settings
    q.quality, q.mass, q.tension_stiffness, q.compression_stiffness, q.shear_stiffness, q.bending_stiffness, q.vertex_group_mass = 10, 0.30, 14, 14, 5, 1.6, "pin"
    q.use_sewing_springs, q.sewing_force_max, q.air_damping = True, 6.0, 2.5
    c = m.collision_settings
    c.use_self_collision, c.self_distance_min, c.distance_min, c.collision_quality = True, 0.004, 0.005, 4
    m.point_cache.frame_end = s.frame_end = 130
    for f in range(1, 131):
        s.frame_set(f)
    e = o.evaluated_get(bpy.context.evaluated_depsgraph_get())
    v = np.empty(len(e.data.vertices) * 3, np.float32)
    e.data.vertices.foreach_get("co", v)
    print("coat", len(v) // 3, "pins", len(pins), "lo", v.reshape(-1, 3).min(0), "hi", v.reshape(-1, 3).max(0))
    return v.reshape(-1, 3), np.array([list(p.vertices) + [p.vertices[-1]] * (4 - len(p.vertices)) for p in me.polygons], np.int32), h


def _unit(kind):
    d = np.load(os.path.join(HERE, "out", "units.npz"))
    return d[kind + "|v"].astype(float), d[kind + "|f"]


def blanket():
    """Fleece blanket over the back of a cafe chair (chair's own axes)."""
    v, f = _unit("chair")
    solid("chair", v, f, 0.003)
    top = v[v[:, 2] > v[:, 2].max() - 0.02].mean(0)
    P, F = grid(74, 40, lambda i, j: (top[0] + (i - 0.42) * 1.0 + 0.03 * math.sin(5 * j), (j - 0.5) * 0.46 + 0.02 * math.sin(4 * i), top[2] + 0.030 + 0.05 * abs(i - 0.42)))
    me = weld([(P, F)], 1e-5)
    a, b = drop(me, frames=120, mass=0.25, stiff=8, bend=0.35, damp=1.5)
    return a, b, 0.006


def throw():
    """Coat thrown over the armchair's back and arm (armchair's own axes): a cut of body and two sleeves."""
    v, f = _unit("armchair")
    solid("arm", v, f, 0.004)
    top = v[v[:, 2] > v[:, 2].max() - 0.03].mean(0)

    def shape(i, j):
        w = 0.27 if i > 0.18 else 0.27
        return (top[0] - 0.42 + 1.0 * i, top[1] + (j - 0.5) * 2 * w + 0.03 * math.sin(6 * i), top[2] + 0.05 + 0.06 * abs(i - 0.45) + 0.01 * math.sin(9 * j))
    P, F = grid(80, 44, shape)
    parts = [(P, F)]
    for s in (0, 1):                                          # sleeves: flat strips from the shoulder
        def sl(i, j, s=s):
            y = top[1] + (0.27 if s else -0.27) + (1 if s else -1) * 0.58 * j
            return (top[0] - 0.42 + 0.02 + 0.17 * i + 0.10 * j, y, top[2] + 0.05 + 0.06 * abs(0.02 + 0.17 * i - 0.45))
        parts.append(grid(14, 46, sl))
    me = weld(parts, 0.007)
    a, b = drop(me, frames=130, mass=0.32, stiff=10, bend=0.8, damp=1.5)
    return a, b, 0.006


def scarf():
    """Scarf over a peg beside the coat: wall x = 0, peg at the origin."""
    box("wall", (-0.05, -1, -2), (0.0, 1, 0.5))
    n = 24
    a = np.linspace(0, 2 * math.pi, n)
    solid("peg", np.array([(x, 0.012 * math.cos(t), 0.012 * math.sin(t)) for x in (0.0, 0.085) for t in a]), [(i, (i + 1), n + i + 1, n + i) for i in range(n - 1)], 0.003)
    P, F = grid(110, 16, lambda i, j: (0.018 + 0.050 * j + 0.004 * math.sin(20 * i), (0.016 + 0.02 * j) * math.cos(math.pi * min(1, max(0, (i - 0.47) / 0.06))) * 1.2, 0.02 - 1.35 * abs(i - 0.5) + 0.03 * math.sin(9 * j)))
    me = weld([(P, F)], 1e-6)
    a, b = drop(me, frames=110, mass=0.2, stiff=8, bend=0.25, damp=2.0)
    return a, b, 0.005


def cushion():
    """Seat cushion of a cafe chair: two sheets sewn together, filled, sat on. 0.36 x 0.36 m, underside at z = 0."""
    n = 30
    f = lambda s: grid(n, n, lambda i, j: ((i - 0.5) * 0.38, (j - 0.5) * 0.38, 0.006 + s * 0.004 * min(1, 8 * min(i, 1 - i, j, 1 - j))))         # noqa: E731
    a, b = f(1), f(0)
    me = weld([a, (b[0], b[1][:, ::-1])], 0.0005)
    box("seat", (-0.5, -0.5, -0.05), (0.5, 0.5, 0.0))
    v, q = drop(me, frames=70, mass=0.3, stiff=15, bend=0.5, press=1.6, self_col=False, dist=0.002)
    return v, q, 0.0


PIECES = dict(coat=coat, scarf=scarf, blanket=blanket, throw=throw, cushion=cushion)


def main():
    old = dict(np.load(FILE)) if os.path.exists(FILE) else {}
    import time
    for k in sys.argv[1:] or PIECES:
        reset()
        t = time.time()
        v, f, h = PIECES[k]()
        old[k + "|v"], old[k + "|f"], old[k + "|h"] = np.round(v, 5).astype(np.float32), f.astype(np.int32), np.float32(h)
        print(k, len(v), "lo", v.min(0).round(3), "hi", v.max(0).round(3), round(time.time() - t), "s", flush=True)
        np.savez_compressed(FILE, **old)


if __name__ == "__main__":
    main()
