"""Bollards, crockery on the cafe tables, small signs."""
import math

import bpy
import mathutils
import numpy as np
from mathutils.bvhtree import BVHTree

import bl
import layout as L
from bl import MB, plain

plain("bollard", (0.022, 0.027, 0.028), 0.40, noise=0.14, scale=20, bump=0.0004, bscale=380, wear=(0.09, 0.075, 0.06))
plain("reflector", (0.72, 0.72, 0.70), 0.30, noise=0.04, scale=60)
plain("paper", (0.74, 0.73, 0.69), 0.8, noise=0.05, scale=40)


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
    v, _ = bl.arrays(me)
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
    o = bpy.data.objects.new(name, me)
    o.rotation_mode = "QUATERNION"
    o.rotation_quaternion = q
    o.location = (x, y, z - dz + gap)
    coll.objects.link(o)
    return o


def bollards(coll):
    b = MB(200)
    h, R = L.BOLLARD["h"], L.BOLLARD["r"]
    b.rev([(0.0001, 0.0), (R - 0.002, 0.0), (R, 0.002), (R, 0.010), (R - 0.002, 0.014), (R - 0.0035, 0.10), (R - 0.0035, 0.70), (R - 0.0015, 0.703), (R - 0.0015, 0.715), (R - 0.0038, 0.718, "reflector"), (R - 0.0038, 0.768), (R - 0.0015, 0.771),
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
        coll.objects.link(o)


def crockery(coll):
    p = bl.gltf("tea_set_01")
    c = bl.gltf("croissant")
    M = {}
    for k, o in dict(cup=p["tea_set_01_cup_small_01"], saucer=p["tea_set_01_saucer_circular_04"], plate=p["tea_set_01_plate_large_circular_03"], sugar=p["tea_set_01_sugar_cup_01"], croissant=c["croissant"]).items():
        v, _ = bl.arrays(o.data)
        lo, hi = v.min(0), v.max(0)
        m = v[v[:, 2] < lo[2] + 0.004].mean(0) if k == "cup" else (lo + hi) / 2                              # the foot ring is the middle, not the handle
        bl.move(o.data, bl.EYE, (-m[0], -m[1], -lo[2]))
        o.data.name = "unit_" + k
        M[k] = o.data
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
                table1=[("saucer", 0.16, 0.14, 1), ("cup", 0.16, 0.14, 2.5), ("saucer", -0.15, -0.11, 0), ("cup", -0.15, -0.11, 4.0), ("sugar", 0.02, -0.24, 1.2), ("card", -0.05, 0.22, 1.9)],
                table2=[("card", 0.0, 0.02, 0.8), ("saucer", 0.20, -0.08, 0.2), ("cup", 0.20, -0.08, 3.3)],
                table3=[("saucer", 0.12, 0.10, 0), ("cup", 0.12, 0.10, 5.2), ("plate", -0.14, -0.10, 1), ("sugar", 0.14, -0.20, 2.0), ("card", -0.10, 0.22, 2.7)],
                table4=[("card", 0.03, 0.0, 0.2)], table5=[("card", 0.03, 0.05, 1.2), ("saucer", 0.17, 0.12, 0), ("cup", 0.17, 0.12, 1.0)], table6=[("card", -0.06, 0.0, 2.2)])
    for t, S in sets.items():
        o = bpy.data.objects[t]
        q = o.rotation_quaternion
        n = q @ mathutils.Vector((0, 0, 1))
        base = [o]
        for i, (k, x, y, a) in enumerate(S):
            w = o.location + q @ mathutils.Vector((x, y, 0.80))
            yaw = a + 2 * math.atan2(q.z, q.w)
            u = put(coll, f"{t}_{k}{i}", M[k], w.x, w.y, w.z + 0.06, yaw, tree_of(base), normal=n)
            if u:
                base.append(u)


def signs(coll):
    import town
    b = MB(220)                                              # street name on the corner house
    F = town.Face(b, (L.X_NSIDE, L.Y_N, 0), (0, -1.0, 0))
    F.box(0.30, 1.35, 3.05, 3.33, 0.001, 0.006, "enamel", r=0.001)
    town.letters(F, "Marktplatz", 0.825, 3.19, 0.135, 0.0062, "enamel_white", 0.0008, "Poppins-Medium.ttf")
    b.obj("street_name", coll)


def build(coll):
    bollards(coll)
    crockery(coll)
    signs(coll)
