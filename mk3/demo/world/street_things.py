"""Bollards, what stands and lies on the cafe tables (used, two hours after the rain), small signs."""
import math

import bpy
import mathutils
import numpy as np
from mathutils.bvhtree import BVHTree

import bl
import layout as L
import props
from bl import MATS, MB, Nodes, plain

UP = np.array([0, 0, 1.0])                                   # the paint of the bollards is in props.py


def tree_of(objs):
    """BVH of objects in world space."""
    V, F, n = [], [], 0
    for o in objs:
        v, t = bl.arrays(o.data)
        M = np.array(o.matrix_world if o.parent else mathutils.Matrix.LocRotScale(o.location, o.rotation_quaternion if o.rotation_mode == "QUATERNION" else o.rotation_euler, o.scale))
        V.append(v @ M[:3, :3].T + M[:3, 3])
        F.append(t + n)
        n += len(v)
    return BVHTree.FromPolygons(np.concatenate(V).tolist(), np.concatenate(F).tolist(), all_triangles=True)


def clearance(w, T, far=0.5):
    """Smallest height of the points w above the surface T."""
    best = 1e9
    for p in w:
        h = T.ray_cast(mathutils.Vector((float(p[0]), float(p[1]), float(p[2]) + 0.02)), mathutils.Vector((0, 0, -1)), far)
        if h[0] is not None:
            best = min(best, float(p[2]) - h[0][2])
    return best


def put(coll, name, me, x, y, z, yaw, T, gap=1e-4, normal=None):
    """Object at x, y lowered until it touches T."""
    v, t = bl.arrays(me)
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    q = mathutils.Quaternion((0, 0, 1), yaw)
    if normal is not None:
        a = mathutils.Vector((0, 0, 1)).rotation_difference(mathutils.Vector(normal))
        q = a @ q
        R = np.array(q.to_matrix())
    w = v @ R.T + (x, y, z)
    dz = clearance(w[w[:, 2] < w[:, 2].min() + 0.02], T)
    if dz > 1e8:
        return None
    for _ in range(20):                                       # an edge of T may still stand between the points that were measured
        if len(v) > 80000 or not T.overlap(BVHTree.FromPolygons((w - (0, 0, dz - gap)).tolist(), t.tolist(), all_triangles=True)):
            break
        gap += 2e-4
    o = bpy.data.objects.new(name, me)
    o.rotation_mode = "QUATERNION"
    o.rotation_quaternion = q
    o.location = (x, y, z - dz + gap)
    coll.objects.link(o)
    return o


def bollards(coll):
    b = MB(200)
    h, R = L.BOLLARD["h"], L.BOLLARD["r"]
    b.rev([(0.0001, 0.0), (R - 0.002, 0.0), (R, 0.002), (R, 0.010), (R - 0.002, 0.014), (R - 0.0035, 0.10), (R - 0.0035, 0.70), (R - 0.0015, 0.703), (R - 0.0015, 0.715), (R - 0.0038, 0.718, "post_film"), (R - 0.0038, 0.768), (R - 0.0015, 0.771),
           (R - 0.0015, 0.783), (R - 0.0035, 0.786), (R - 0.0035, 0.868), (R - 0.0001, 0.872), (R - 0.0001, 0.888), (R - 0.004, 0.900), (R - 0.016, 0.925), (R - 0.036, 0.943), (0.0001, h)], "bollard", 32)
    me = b.mesh("bollard")
    T = tree_of([bpy.data.objects["setts"]])
    for i, (x, y) in enumerate(L.BOLLARDS):
        o = bpy.data.objects.new(f"bollard{i}", me)
        o.rotation_mode = "QUATERNION"
        a = np.linspace(0, 2 * math.pi, 40)
        top = max((T.ray_cast(mathutils.Vector((x + q * math.cos(t), y + q * math.sin(t), 1.0)), mathutils.Vector((0, 0, -1)), 2.0)[0] or mathutils.Vector((0, 0, 0))).z for q in (0.0, 0.03, 0.05, R) for t in a)
        o.location = (x, y, top + 4e-4)
        o.rotation_quaternion = (math.cos(i * 0.55), 0, 0, math.sin(i * 0.55))
        o["wear"], o["seed"] = (0.45, 0.08, 0.72, 0.30, 0.62, 1.0, 0.85, 0.05, 0.70, 0.38, 0.12, 0.80)[i % 12], 1.7 * i + 0.4
        coll.objects.link(o)


def _china(inside):
    """Thick white cafe china: grey strokes of spoons, a brown edge where the coffee stood, runs of foam below it, a drip outside."""
    def build(m):
        n = Nodes(m)
        p = n.objpos()
        z = n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[2]
        k = n.new("ShaderNodeObjectInfo").outputs["Random"]
        q = n.new("ShaderNodeVectorMath", {0: p, 1: n.new("ShaderNodeCombineXYZ", {0: k, 1: k, 2: 0.0}).outputs[0]}, operation="ADD").outputs[0]
        c = n.hsv((0.70, 0.68, 0.635, 1.0), v=n.ramp(n.noise(30, q, 4), 0.3, 0.7, 0.96, 1.02))
        c = n.mix(c, (0.30, 0.30, 0.30), n.math("MULTIPLY", props.scratches(n, q, 2.2, 0.012, (420.0, 40.0)), 0.35))
        if inside:
            e = n.math("ADD", z, n.ramp(n.noise(38, q, 3), 0.3, 0.7, -0.0022, 0.0022))
            run = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": q, "Scale": (190.0, 190.0, 26.0)}).outputs[0], 5, 0.65)
            film = n.math("MULTIPLY", n.ramp(run, 0.47, 0.60), n.math("MULTIPLY", n.ramp(e, 0.0505, 0.0490), n.ramp(e, 0.012, 0.045, 1.0, 0.45)))
            ring = n.math("MULTIPLY", n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", e, 0.0490)), 0.0015, 0.0003), n.ramp(n.noise(60, q, 4), 0.36, 0.55))
            c = n.mix(c, (0.30, 0.165, 0.070), n.math("MULTIPLY", film, 0.72))
            c = n.mix(c, (0.135, 0.062, 0.022), n.math("MULTIPLY", ring, 0.85))
        else:
            run = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": q, "Scale": (120.0, 120.0, 9.0)}).outputs[0], 3, 0.5)
            c = n.mix(c, (0.22, 0.110, 0.042), n.math("MULTIPLY", n.ramp(run, 0.700, 0.715), 0.75))
            c = n.mix(c, (0.22, 0.110, 0.042), n.math("MULTIPLY", n.ramp(n.noise(110, q, 3), 0.700, 0.715), 0.8))
        n.bsdf(c, n.ramp(n.noise(55, q, 5), 0.3, 0.7, 0.13, 0.26), 0.0, None, Coat_Weight=0.3, Coat_Roughness=0.08)
    return build


MATS["china"], MATS["china_in"] = _china(False), _china(True)
CUP_IN = np.array([(0.0001, 0.0098), (0.0170, 0.0100), (0.0260, 0.0128), (0.0335, 0.0200), (0.0385, 0.0300), (0.0412, 0.0420), (0.0423, 0.0560), (0.0427, 0.0622)])


def cup(level, name):
    """Cappuccino cup of thick china, 95 mm wide, 66 mm high, with a rest of coffee up to `level`."""
    b = MB(221)
    b.rev([(0.0001, 0.0030), (0.0205, 0.0030), (0.0215, 0.0004), (0.0235, 0.0), (0.0252, 0.0006), (0.0260, 0.0040), (0.0300, 0.0072), (0.0372, 0.0160), (0.0425, 0.0290), (0.0455, 0.0430), (0.0469, 0.0600), (0.0468, 0.0632), (0.0459, 0.0650), (0.0447, 0.0655),
           (0.0435, 0.0648), (0.0427, 0.0622)], "china", 56, crease=50)
    b.rev([tuple(q) for q in CUP_IN[::-1]], "china_in", 56, crease=60)
    K = np.array([(0.0440, 0.0520), (0.0560, 0.0560), (0.0670, 0.0510), (0.0705, 0.0400), (0.0640, 0.0285), (0.0520, 0.0220), (0.0385, 0.0190)])
    s = np.linspace(0, 1, len(K))
    t = np.linspace(0, 1, 30)
    C = np.stack([np.polyval(np.polyfit(s, K[:, i], 6), t) for i in (0, 1)], 1)
    d = bl.unit(np.gradient(C, axis=0))
    a = np.linspace(0, 2 * math.pi, 19)
    w = 1 + 0.45 * np.exp(-(t / 0.10) ** 2) + 0.45 * np.exp(-((1 - t) / 0.10) ** 2)                      # wider where it joins
    G = np.array([[(x + 0.0031 * k * math.sin(q) * -n[1], 0.0060 * k * math.cos(q), z + 0.0031 * k * math.sin(q) * n[0]) for q in a] for (x, z), n, k in zip(C, d, w)])
    b.sheet(G, "china")
    r = float(np.interp(level, CUP_IN[1:, 1], CUP_IN[1:, 0])) - 0.0001
    q, v = np.linspace(0, 1, 11), np.linspace(0, 2 * math.pi, 49)
    b.sheet(np.array([[(r * x * math.cos(y), r * x * math.sin(y), level + 0.0009 * x ** 14) for x in q] for y in v]), "coffee", np.array([[(x, y) for x in q] for y in v]), uvoff=False)
    return b.mesh(name)


def dish(R, h, well, name):
    """Saucer or plate of the same china: foot ring, flat well, raised rim."""
    b = MB(222)
    f = 0.62 * R
    b.rev([(0.0001, 0.0024), (f - 0.004, 0.0024), (f - 0.003, 0.0), (f, 0.0), (f + 0.002, 0.0022), (0.86 * R, 0.55 * h), (R - 0.001, h - 0.0028), (R, h - 0.0014), (R - 0.0010, h), (R - 0.0032, h - 0.0004), (0.84 * R, 0.62 * h + 0.0022), (f + 0.004, 0.0064), (well + 0.004, 0.0056),
           (well, 0.0050), (0.0001, 0.0050)], "china", 64, crease=50)
    return b.mesh(name)


def pourer():
    """Sugar pourer: glass jar three quarters full, steel cap with its flap."""
    b = MB(223)
    b.rev([(0.0001, 0.0), (0.0300, 0.0), (0.0330, 0.0022), (0.0338, 0.0080), (0.0338, 0.0850), (0.0300, 0.0990), (0.0300, 0.1080), (0.0272, 0.1080), (0.0272, 0.0985), (0.0310, 0.0845), (0.0310, 0.0095), (0.0290, 0.0060), (0.0001, 0.0060)], "tumbler", 48)
    a = np.linspace(0, 2 * math.pi, 41)
    top = 0.071 + 0.0060 * np.cos(a - 0.6)
    b.sheet(np.array([[(0.0305 * math.cos(q), 0.0305 * math.sin(q), z) for q in a] for z in (0.0066, 0.0070)] + [[(0.0307 * math.cos(q), 0.0307 * math.sin(q), t) for q, t in zip(a, top)]] + [[(0.0307 * k * math.cos(q), 0.0307 * k * math.sin(q), 0.071 + 0.0060 * k * math.cos(q - 0.6) + 0.0012 * math.sin(5 * q + 9 * k) * (1 - k)) for q in a] for k in (0.75, 0.5, 0.25, 0.01)]), "sugar", flip=True)
    b.rev([(0.0312, 0.0985), (0.0318, 0.0990), (0.0318, 0.1120), (0.0290, 0.1165), (0.0120, 0.1200), (0.0065, 0.1210), (0.0065, 0.1330), (0.0050, 0.1335), (0.0001, 0.1335)], "chrome", 48)
    b.box((0.0035, 0, 0.1345), (0.0095, 0.0068, 0.0007), "chrome", r=0.0005, R=bl.ry(-0.05))
    return b.mesh("unit_sugar")


plain("sugar", (0.80, 0.79, 0.76), 0.85, noise=0.05, scale=700, bump=0.0006, bscale=1500)


def scatter(o, seed, spots, mat, n, size, name, others):
    """Crumbs or sugar on the table o itself, in its own frame. spots: (x, y, length, width, turn, share). What falls beside a board stays at its edge; `others` (things on the table) keep their place."""
    r = np.random.default_rng(seed)
    T, O = tree_of([o]), tree_of(others)
    M = o.matrix_basis.copy() if o.rotation_mode != "QUATERNION" else mathutils.Matrix.LocRotScale(o.location, o.rotation_quaternion, None)
    I = M.inverted()
    down = (M.to_3x3() @ mathutils.Vector((0, 0, -1))).normalized()

    def height(x, y):
        h = T.ray_cast(M @ mathutils.Vector((x, y, 0.80)), down, 0.3)[0]
        return -1.0 if h is None else (I @ h).z
    top = max(height(x, 0.0) for x in np.linspace(-0.2, 0.2, 21))
    b = MB(seed)
    p = np.array([q[5] for q in spots], float)
    for i in r.choice(len(spots), 3 * n, p=p / p.sum()):
        x0, y0, ln, wd, a, _ = spots[i]
        u, v = r.standard_t(3) * ln * 0.5, r.standard_t(3) * wd * 0.5
        x, y = x0 + u * math.cos(a) - v * math.sin(a), y0 + u * math.sin(a) + v * math.cos(a)
        s = float(np.clip(size * r.lognormal(0, 0.62), 0.25 * size, 4.5 * size))
        flat = mat == "crumb" and s > 1.6 * size
        e = np.array([s * r.uniform(0.7, 1.7), s * r.uniform(0.6, 1.1), 0.22 * s if flat else 0.5 * s])
        R = bl.rz(r.uniform(0, 6.28)) @ bl.ry(r.normal(0, 0.06 if flat else 0.25))
        under = [R @ (e * (g, h, 0)) for g in (-1, 0, 1) for h in (-1, 0, 1)]
        k, step = 0, 0.0012 * r.choice([-1, 1])
        ground = [height(x + q[0], y + q[1]) for q in under]
        while min(ground) < top - 0.0022 and k < 9:
            y, k = y + step, k + 1
            ground = [height(x + q[0], y + q[1]) for q in under]
        if min(ground) < top - 0.0022 or max(abs(x), abs(y)) > 0.335:
            continue
        c = M @ mathutils.Vector((x, y, max(ground) + float(np.abs(R[2]) @ e) + 0.00012))
        if O.find_nearest(c, 1.8 * float(e.max()) + 0.0008)[0] is not None:
            continue
        b.box(tuple(c - o.location), tuple(e), mat, r=0.25 * float(e.min()), R=np.array(M.to_3x3()) @ R)
        n -= 1
        if n <= 0:
            break
    q = b.obj(name, o.users_collection[0], o.location)
    return q


def _coffee(m):
    """What is left in the cup: dried foam along the edge, a dark mirror in the middle."""
    n = Nodes(m)
    u = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
    f = n.ramp(n.math("ADD", u.outputs[0], n.ramp(n.noise(160, n.objpos(), 6, 0.7), 0.3, 0.7, -0.5, 0.35)), 0.55, 0.95)
    n.bsdf(n.mix((0.028, 0.011, 0.005), (0.33, 0.185, 0.085), f), n.ramp(f, 0, 1, 0.04, 0.6), 0.0, n.bump(n.math("MULTIPLY", f, n.noise(900, n.objpos(), 3)), 0.0008, 0.6))


MATS["coffee"] = _coffee
plain("crumb", (0.38, 0.20, 0.075), 0.85, noise=0.25, scale=300)
plain("napkin", (0.74, 0.72, 0.67), 0.95, noise=0.03, scale=60, bump=0.0004, bscale=900)
plain("sachet", (0.70, 0.67, 0.60), 0.45, noise=0.05, scale=90)
plain("sachet_brown", (0.30, 0.17, 0.075), 0.50, noise=0.05, scale=90)


def _water(m):
    n = Nodes(m)
    n.bsdf((0.94, 0.97, 0.965), 0.0, 0.0, Transmission_Weight=1.0, IOR=1.33)


MATS["water"] = _water


def leftovers(M):
    """Things of a table somebody has just left: napkin, torn sugar sachets, glass with a rest of water, menu, crumbs. Unit meshes."""
    r = np.random.default_rng(213)
    b = MB(213)                                              # paper napkin: still folded in four, wiped with, pushed together and let go
    i, j = np.meshgrid(np.linspace(-1, 1, 45), np.linspace(-1, 1, 45), indexing="ij")
    f = r.uniform(0, 6.28, 8)
    base = np.zeros_like(i)
    for q, (a, o, k) in enumerate(((0.5, -0.25, 0.0060), (2.0, 0.30, 0.0045), (1.1, 0.45, 0.0035), (2.8, -0.5, 0.0030), (0.1, 0.05, 0.0025))):          # ridges where it was squeezed
        t = i * math.cos(a) + j * math.sin(a) - o + 0.05 * np.sin(3 * (j * math.cos(a) - i * math.sin(a)) + f[q])
        base += k * np.maximum(0, 1 - np.abs(t) / 0.22) ** 1.3 * (0.6 + 0.4 * np.sin(2.2 * (j * math.cos(a) - i * math.sin(a)) + f[q]))
    for q in range(4):
        k = 0.054 - 0.0012 * q
        w = 0.05 * (q - 1.5)
        x, y = i * k, j * k
        lift = 0.0006 + 0.0011 * q + base * (1 + 0.05 * q)
        lift = lift + (q + 1) / 4 * (0.012 * np.clip((i + j) / 2 - 0.35, 0, 1) ** 1.3 + 0.006 * np.clip((-i + j) / 2 - 0.5, 0, 1)) + 0.0003 * np.sin(9 * i + f[5]) * np.sin(8 * j + q)
        b.sheet(np.stack([x * math.cos(w) - y * math.sin(w), x * math.sin(w) + y * math.cos(w), lift], -1), "napkin")
    M["napkin"] = b.mesh("unit_napkin")
    for q in range(2):
        b = MB(214 + q)                                      # sugar sachet, corner torn off, a little sugar beside it
        i, j = np.meshgrid(np.linspace(0, 1, 13), np.linspace(0, 1, 9), indexing="ij")
        puff = 0.0035 * (np.sin(math.pi * i) * np.sin(math.pi * j)) ** 0.6 * (1 + 0.3 * np.sin(9 * i + 4 * j))
        cut = np.where(i > 0.8, 1 - (i - 0.8) * (2.2 if q else 0.7), 1)
        for s in (1, -1):
            b.sheet(np.stack([(i - 0.5) * 0.062, (j * cut - 0.5) * 0.042, 0.0008 + (puff if s > 0 else -0.0002) + 0.004 * q * i ** 2], -1), ("sachet", "sachet_brown")[q], flip=s < 0)
        M[f"sachet{q}"] = b.mesh(f"unit_sachet{q}")
    b = MB(216)                                              # tumbler; wall and water separate, both closed
    b.rev([(0.0001, 0.0), (0.0255, 0.0), (0.0272, 0.0012), (0.0330, 0.0955), (0.0336, 0.1000), (0.0332, 0.1004), (0.0326, 0.1000), (0.0258, 0.0075), (0.0240, 0.0060), (0.0001, 0.0060)], "tumbler", 44)
    b.rev([(0.0001, 0.0066), (0.0236, 0.0066), (0.0253, 0.0080), (0.02745, 0.0350), (0.0001, 0.0346)], "water", 44)
    M["glass"] = b.mesh("unit_glass")
    b = MB(217)                                              # menu: two boards of printed card, lying
    b.box((0, 0.031, 0.0007), (0.0523, 0.1048, 0.0005), "paper", r=0.0003)
    props.sheet(b, (-0.0525, -0.074, 0.0018), (1.0, 0, 0), (0, 1.0, 0), 0.105, "menu", "print_gloss", wave=0.0004)
    M["menu"] = b.mesh("unit_menu")
    return M


def crockery(coll):
    M = dict(cup=cup(0.0225, "unit_cup"), cupb=cup(0.0135, "unit_cupb"), saucer=dish(0.0745, 0.0159, 0.0270, "unit_saucer"), plate=dish(0.0935, 0.0177, 0.060, "unit_plate"), sugar=pourer())
    o = bl.gltf("croissant")["croissant"]
    v, _ = bl.arrays(o.data)
    lo, hi = v.min(0), v.max(0)
    bl.move(o.data, bl.EYE, (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))
    M["croissant"] = o.data
    leftovers(M)
    b = MB(210)                                              # teaspoon: a bent strip
    s = np.linspace(0, 1, 12)
    w = np.where(s < 0.62, 0.0022 + 0.0012 * (0.62 - s), 0.0022 + 0.0085 * np.sin(np.clip((s - 0.62) / 0.38, 0, 1) * math.pi) ** 0.7)
    z = 0.0012 + 0.004 * np.sin(np.clip(s / 0.62, 0, 1) * math.pi) - 0.0 * s
    G = np.array([[(x, q * ww, zz + 0.0010 * (abs(q)) * (x > 0.08)) for q in (-1, -0.5, 0, 0.5, 1)] for x, ww, zz in zip(s * 0.13, w, z)])
    b.sheet(G, "chrome")
    b.sheet(G - (0, 0, 0.0008), "chrome", flip=True)
    M["spoon"] = b.mesh("unit_spoon")
    b = MB(211)                                              # folded card standing on the table
    for s in (-1, 1):
        b.box((s * 0.018, 0, 0.0525), (0.0005, 0.05, 0.053), "paper", r=0, R=bl.ry(-s * 0.33))
    M["card"] = b.mesh("unit_card")
    sets = dict(table0=[("saucer", -0.17, 0.10, 0), ("cup", -0.17, 0.10, 0.6), ("plate", 0.13, -0.13, 0), ("croissant", 0.13, -0.13, 1.0), ("card", 0.02, 0.24, 0.4), ("spoon", -0.02, 0.02, 0.2)],
                table1=[("saucer", 0.16, 0.14, 1), ("cup", 0.16, 0.14, 2.5), ("saucer", -0.15, -0.11, 0), ("cupb", -0.15, -0.11, 4.0), ("sugar", 0.02, -0.24, 1.2), ("menu", -0.17, 0.19, 1.9), ("napkin", 0.02, -0.03, 0.4), ("sachet0", 0.05, 0.16, 2.1),
                        ("sachet1", 0.22, -0.04, 0.7), ("spoon", -0.19, 0.02, 0.35), ("glass", -0.02, 0.10, 0.0)],
                table2=[("card", 0.0, 0.02, 0.8), ("saucer", 0.20, -0.08, 0.2), ("cup", 0.20, -0.08, 3.3), ("sachet0", 0.10, -0.03, 1.0)],
                table3=[("saucer", 0.12, 0.10, 0), ("cupb", 0.12, 0.10, 5.2), ("plate", -0.14, -0.10, 1), ("sugar", 0.14, -0.20, 2.0), ("card", -0.10, 0.22, 2.7), ("napkin", -0.12, -0.105, 1.1), ("sachet1", 0.03, 0.02, 2.6), ("spoon", 0.20, 0.00, 1.2),
                        ("glass", 0.01, 0.17, 0.0)],
                table4=[("card", 0.03, 0.0, 0.2)], table5=[("card", 0.03, 0.05, 1.2), ("saucer", 0.17, 0.12, 0), ("cup", 0.17, 0.12, 1.0), ("napkin", 0.02, -0.12, 0.3)], table6=[("card", -0.06, 0.0, 2.2)])
    for t, S in sets.items():
        o = bpy.data.objects.get(t)
        if o is None:
            continue
        q = o.rotation_quaternion
        n = q @ mathutils.Vector((0, 0, 1))
        base = [o]
        for i, (k, x, y, a) in enumerate(S):
            w = o.location + q @ mathutils.Vector((x, y, 0.80))
            yaw = a + 2 * math.atan2(q.z, q.w)
            u = put(coll, f"{t}_{k}{i}", M[k], w.x, w.y, w.z + 0.06, yaw, tree_of(base), normal=n)
            if u:
                base.append(u)
        for i, (mat, k, size, spots) in enumerate(dict(table0=[("crumb", 34, 0.0011, ((0.12, 0.02, 0.09, 0.03, 0.4, 3), (0.24, -0.20, 0.05, 0.05, 0.0, 1)))],
                                                       table1=[("crumb", 30, 0.0010, ((0.10, -0.02, 0.10, 0.025, 1.1, 3), (0.22, 0.03, 0.04, 0.04, 0.0, 1), (-0.05, -0.24, 0.08, 0.02, 0.0, 1))), ("sachet", 34, 0.00030, ((0.10, 0.17, 0.035, 0.006, 0.7, 3), (0.27, -0.05, 0.02, 0.01, 0.0, 1)))],
                                                       table3=[("crumb", 44, 0.0012, ((-0.05, 0.01, 0.10, 0.03, 0.8, 3), (-0.25, -0.05, 0.03, 0.07, 0.0, 1), (0.06, -0.22, 0.05, 0.03, 0.3, 1))), ("sachet", 26, 0.00030, ((0.07, 0.04, 0.03, 0.006, 2.4, 1),))]).get(t, ())):
            scatter(o, 230 + 7 * int(t[-1]) + i, spots, mat, k, size, f"{t}_crumbs{i}", base[1:])


def comfort(coll):
    """For the cool evening: a cushion on some of the fixed chairs, a fleece over the back of another."""
    for i, n in enumerate(("chair41", "chair51", "chair60")):
        o = bpy.data.objects.get(n)
        if o:
            b = MB(230 + i)
            props.cushion(b, 0.355, "cushion", seed=i)
            q = o.rotation_quaternion
            p = o.location + q @ mathutils.Vector((0.097, 0, 0.60))           # clear of the back, whose lowest slat overhangs the seat
            put(coll, f"prop_cushion{i}", b.mesh(f"cushion{i}"), p.x, p.y, p.z, 2 * math.atan2(q.z, q.w) + 0.05 * (i - 1), tree_of([o]), normal=q @ mathutils.Vector((0, 0, 1)))
    o = bpy.data.objects.get("chair50")
    if o:
        b = MB(233)
        props.folded(b, props.back_path(bl.arrays(o.data)[0], 0.36, 0.565), 0.34, "fleece")
        props.drop(b, o.data)
        t = b.obj("prop_fleece", coll, o.location)
        t.rotation_quaternion = o.rotation_quaternion


def signs(coll):
    import town
    b = MB(220)                                              # street name on the corner house
    F = town.Face(b, (L.X_NSIDE, L.Y_N, 0), (0, -1.0, 0))
    F.box(0.30, 1.35, 3.05, 3.33, 0.001, 0.006, "enamel", r=0.001)
    town.letters(F, "Marktplatz", 0.825, 3.19, 0.262, 0.0062, "enamel_white", 0.0008, "Poppins-Medium.ttf")
    for a in (0.33, 1.32):                                   # its screws, with a sleeve between sheet and plaster
        for z in (3.08, 3.30):
            b.tube([F.P(a, z, -0.0037), F.P(a, z, 0.0007)], 0.007, "steel", 12)
            b.rev([(0.0055, 0.0), (0.0050, 0.0016), (0.0001, 0.0024)], "steel", 12, c=F.P(a, z, 0.0063), R=np.stack([F.u, np.array([0, 0, 1.0]), F.n], 1))
    b.obj("street_name", coll)


def build(coll):
    bollards(coll)
    crockery(coll)
    comfort(coll)
    signs(coll)
    import lobby
    lobby.low_table(coll)
