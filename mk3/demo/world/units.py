"""Furniture, clutter and street furniture: one mesh per kind, origin on the floor under its middle, front along +x."""
import math

import bpy
import numpy as np

import bl
from bl import MB, pbr, plain, rx, ry, rz, unit

# ---- materials
pbr("cardboard", "acg/Cardboard002_1K", 0.6, val=0.78, sat=0.72, macro=0.05, tintk=0.10, spec=0.3)
pbr("cardboard_worn", "acg/Cardboard004_1K", 0.7, val=0.70, sat=0.66, macro=0.06, spec=0.3)
plain("tape", (0.42, 0.27, 0.12), 0.28, noise=0.08, scale=60, Coat_Weight=0.3)
plain("label", (0.78, 0.77, 0.73), 0.55, noise=0.05, scale=40)
plain("paper", (0.74, 0.73, 0.69), 0.8, noise=0.05, scale=40)
plain("ink", (0.02, 0.02, 0.022), 0.5)
plain("cone_orange", (0.80, 0.115, 0.018), 0.48, noise=0.10, scale=14, bump=0.0006, bscale=260, wear=(0.23, 0.08, 0.04))
plain("cone_white", (0.72, 0.71, 0.68), 0.35, noise=0.12, scale=18, wear=(0.36, 0.33, 0.30))
plain("rubber", (0.022, 0.021, 0.020), 0.75, noise=0.12, scale=30, bump=0.0004, bscale=350)
plain("steel_paint", (0.030, 0.033, 0.036), 0.42, noise=0.12, scale=22, bump=0.0003, bscale=420)
plain("green_paint", (0.026, 0.047, 0.040), 0.40, noise=0.12, scale=22, bump=0.0003, bscale=420)
plain("steel", (0.56, 0.56, 0.55), 0.30, 1.0, noise=0.14, scale=26)
plain("galv", (0.50, 0.52, 0.53), 0.46, 0.85, noise=0.18, scale=34)
plain("chrome", (0.75, 0.75, 0.76), 0.12, 1.0, noise=0.05, scale=40)
plain("alu", (0.70, 0.70, 0.71), 0.34, 1.0, noise=0.08, scale=60)
plain("concrete_cast", (0.36, 0.35, 0.33), 0.82, noise=0.12, scale=16, bump=0.0008, bscale=160)
plain("bike_paint", (0.018, 0.085, 0.095), 0.22, noise=0.05, scale=30, Coat_Weight=0.6)
plain("bike_paint2", (0.30, 0.036, 0.024), 0.25, noise=0.05, scale=30, Coat_Weight=0.6)
plain("saddle", (0.060, 0.030, 0.017), 0.45, noise=0.10, scale=40, bump=0.0005, bscale=300)
plain("sign_red", (0.52, 0.018, 0.022), 0.30, noise=0.06, scale=20)
plain("sign_blue", (0.012, 0.075, 0.36), 0.30, noise=0.06, scale=20)
plain("sign_white", (0.76, 0.77, 0.77), 0.32, noise=0.06, scale=20)
plain("black_plastic", (0.018, 0.018, 0.019), 0.5, noise=0.1, scale=40)


def _canvas(m):
    n = bl.Nodes(m)
    f = bl.tex_files("acg/Fabric030_1K")
    vec = n.uv(0.35)
    c = n.hsv((0.68, 0.60, 0.47, 1.0), v=n.ramp(n.noise(1.7, detail=5), 0.3, 0.7, 0.88, 1.04))
    nn = n.normal(f["normal"], vec, 0.5)
    a = n.new("ShaderNodeBsdfDiffuse", {"Color": c, "Roughness": 0.4, "Normal": nn})
    b = n.new("ShaderNodeBsdfTranslucent", {"Color": c, "Normal": nn})
    n.surface(n.new("ShaderNodeMixShader", {0: 0.32, 1: a, 2: b}))


bl.MATS["canvas"] = _canvas


def _norm(o, front, centre=None):
    """Turn `front` (x, y) into +x, put the floor centre of the bounding box at the origin."""
    R = rz(-math.atan2(front[1], front[0]))
    v, _ = bl.arrays(o.data)
    w = v @ R.T
    lo, hi = w.min(0), w.max(0)
    c = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]) if centre is None else np.asarray(centre)
    bl.move(o.data, R, -c)
    return o


def table():
    return _norm(bl.gltf("outdoor_table_chair_set_01")["outdoor_table_chair_set_01_table"], (1, 0))


def chair():
    o = bl.gltf("outdoor_table_chair_set_01")["outdoor_table_chair_set_01_chair_02"]
    v, _ = bl.arrays(o.data)
    d = v[(v[:, 2] > 0.33) & (v[:, 2] < 0.40)].mean(0) - v[v[:, 2] > 0.6].mean(0)
    return _norm(o, d[:2])


def crate():
    return _norm(bl.gltf("plastic_crate_02")["plastic_crate_02"], (1, 0))


BALL_R = 0.10994                                            # as the physics (shapes.json)


def _faces32():
    """Unit normals of a truncated icosahedron: 12 pentagons, 20 hexagons, and their distances from the middle (edge = 1)."""
    g = (1 + 5 ** 0.5) / 2
    P = unit(np.array([q for a in (-1, 1) for b in (-g, g) for q in ((0, a, b), (a, b, 0), (b, 0, a))], float))
    H = [unit(P[i] + P[j] + P[k]) for i in range(12) for j in range(i) for k in range(j) if min(P[i] @ P[j], P[j] @ P[k], P[i] @ P[k]) > 0.4]
    return np.vstack([P, H]), np.array([2.32744] * 12 + [2.26728] * 20)


def _football(m):
    """Old ball: white and black panels of coated leather, cracked and scuffed, grey from asphalt and green from grass; stitched seams, valve."""
    n = bl.Nodes(m)
    p = n.objpos()
    seam, along, black, tone = (n.attr(k) for k in ("seam", "along", "black", "panel"))
    N = lambda sc, d=4, r=0.6: n.noise(sc, p, d, r)                                                      # noqa: E731
    grain = n.new("ShaderNodeTexVoronoi", {"Vector": p, "Scale": 620.0}).outputs[0]
    c = n.mix((0.60, 0.575, 0.515), (0.022, 0.021, 0.021), n.math("GREATER_THAN", black, 0.5))
    c = n.hsv(c, v=n.math("MULTIPLY_ADD", tone, 0.10, 1.0))
    worn = n.math("MULTIPLY", n.ramp(N(42, 9, 0.72), 0.52, 0.66), n.ramp(N(11, 3), 0.42, 0.62))           # coating rubbed off, fabric below
    c = n.mix(c, (0.30, 0.265, 0.215), n.math("MULTIPLY", worn, 0.85))
    sq = n.new("ShaderNodeMapping", {"Vector": p, "Rotation": (0.4, 0.9, 0.2), "Scale": (14.0, 150.0, 60.0)}).outputs[0]
    sq2 = n.new("ShaderNodeMapping", {"Vector": p, "Rotation": (1.4, 0.2, 1.1), "Scale": (190.0, 16.0, 70.0)}).outputs[0]
    scr = n.math("MAXIMUM", n.ramp(n.noise(1.0, sq, 2), 0.66, 0.72), n.ramp(n.noise(1.0, sq2, 2), 0.67, 0.73))
    scr = n.math("MULTIPLY", scr, n.ramp(N(16, 2), 0.45, 0.60))                                          # scratches from asphalt
    c = n.mix(c, n.mix((0.10, 0.095, 0.088), (0.26, 0.245, 0.22), n.math("GREATER_THAN", black, 0.5)), n.math("MULTIPLY", scr, 0.75))
    dirt = n.ramp(N(9, 8, 0.7), 0.46, 0.76)
    c = n.mix(c, (0.150, 0.118, 0.078), n.math("MULTIPLY", dirt, 0.62))
    c = n.mix(c, (0.105, 0.125, 0.040), n.math("MULTIPLY", n.ramp(N(7, 6, 0.65), 0.60, 0.74), 0.55))
    rim = n.ramp(seam, 0.0055, 0.0010)                       # dirt stays beside the seams, black in them
    c = n.mix(c, (0.075, 0.058, 0.040), n.math("MULTIPLY", rim, n.ramp(N(30, 4), 0.3, 0.7, 0.45, 0.85)))
    c = n.mix(c, (0.012, 0.010, 0.008), n.ramp(seam, 0.0012, 0.0004))
    st = n.math("MULTIPLY", n.ramp(n.math("SINE", n.math("MULTIPLY", along, 2 * math.pi / 0.0052)), 0.45, 0.75), n.math("MULTIPLY", n.ramp(seam, 0.0010, 0.0014), n.ramp(seam, 0.0030, 0.0025)))
    vd = n.new("ShaderNodeVectorMath", {0: p, 1: tuple(float(q) for q in np.array([0, 0, BALL_R]) + _faces32()[0][25] * BALL_R)}, operation="DISTANCE").outputs["Value"]
    c = n.mix(c, (0.030, 0.028, 0.026), n.math("MULTIPLY", n.ramp(vd, 0.0056, 0.0050), 0.9))
    c = n.mix(c, (0.002, 0.002, 0.002), n.ramp(vd, 0.0013, 0.0009))
    h = n.math("ADD", n.math("MULTIPLY", grain, 0.10), n.math("MULTIPLY", st, -0.55))
    h = n.math("ADD", h, n.math("ADD", n.math("MULTIPLY", N(170, 5, 0.65), 0.22), n.math("MULTIPLY", n.math("MAXIMUM", worn, scr), -0.12)))
    h = n.math("ADD", h, n.math("ADD", n.math("MULTIPLY", n.ramp(vd, 0.0058, 0.0050), -0.35), n.math("MULTIPLY", n.ramp(vd, 0.0013, 0.0009), -1.2)))
    r = n.ramp(n.math("MAXIMUM", n.math("MAXIMUM", worn, scr), n.math("MULTIPLY", dirt, 0.8)), 0.0, 1.0, 0.40, 0.85)
    n.bsdf(c, r, 0.0, n.bump(h, 0.0011, 0.8), Specular_IOR_Level=0.45)


bl.MATS["football"] = _football


def ball():
    """32 panels, bulged between the seams; 2 mm mesh so that the seams are real grooves. Radius as in the physics."""
    import bmesh
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=7, radius=1.0)
    me = bpy.data.meshes.new("ball")
    bm.to_mesh(me)
    bm.free()
    d, _ = bl.arrays(me)
    d = unit(d.astype(float))
    F, h = _faces32()
    q = d @ F.T / h
    o = np.argsort(-q, axis=1)[:, :2]
    i, j = o[:, 0], o[:, 1]
    k = np.arange(len(d))
    g = np.linalg.norm(F[i] / h[i, None] - F[j] / h[j, None], axis=1)
    dist = (q[k, i] - q[k, j]) / g * BALL_R                    # distance from the nearest seam, on the surface
    al = np.einsum("ij,ij->i", d, unit(np.cross(F[np.minimum(i, j)], F[np.maximum(i, j)]))) * BALL_R
    r = np.random.default_rng(3)
    rad = BALL_R + 0.0005 - 0.0019 * np.exp(-(dist / 0.0019) ** 2) - 0.0007 * np.exp(-(dist / 0.0070) ** 2)
    low = sum(0.00022 * np.sin(d @ (r.normal(0, 1, 3) * 3.1) + r.uniform(0, 6.28)) for _ in range(4))       # not perfectly round any more
    v = d * (rad + low)[:, None]
    v[:, 2] += -v[:, 2].min()
    me.vertices.foreach_set("co", v.astype(np.float32).ravel())
    tone = r.normal(0, 1, 32)
    for n, a in (("seam", dist), ("along", al), ("black", (i < 12).astype(float)), ("panel", tone[i])):
        me.attributes.new(n, "FLOAT", "POINT").data.foreach_set("value", a.astype(np.float32))
    me.polygons.foreach_set("use_smooth", np.ones(len(me.polygons), bool))
    me.materials.append(bl.mat("football"))
    me.update()
    return bpy.data.objects.new("ball", me)


def board():
    return _norm(bl.gltf("standing_chalkboard_01")["standing_chalkboard_01"], (0, -1))


def wetsign():
    return _norm(bl.gltf("WetFloorSign_01")["WetFloorSign_01"], (0, -1))


def cabinet1():
    return _norm(bl.gltf("utility_box_01")["utility_box_01_box"], (0, -1))


def cabinet2():
    return _norm(bl.gltf("utility_box_02")["utility_box_02"], (0, -1))


def car_scan():
    p = bl.gltf("covered_car")
    return _norm(bl.join(list(p.values()), "car"), (1, 0))


def _tarp(m, k):
    """Cover of woven polyester, coated: panels sewn together (double seam, slightly puckered), pale with dust above, water marks, dirt along the hem."""
    n = bl.Nodes(m)
    p = n.objpos()
    x, y, z = (n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[i] for i in range(3))
    ab = n.math("ABSOLUTE", x)
    seam = None                                               # along the edges of the roof, across at both ends of the roof, once round below the windows
    for v, at in ((ab, 0.565), (y, -0.93), (y, 1.08), (z, 0.80 if k == 0 else 0.74)):
        d = n.math("ABSOLUTE", n.math("SUBTRACT", v, at))
        q = n.ramp(d, 0.0, 0.007, 1.0, 0.0)
        seam = q if seam is None else n.math("MAXIMUM", seam, q)
    pk = n.math("MULTIPLY", n.math("SINE", n.math("MULTIPLY", n.math("ADD", n.math("ADD", x, y), z), 2 * math.pi / 0.021)), seam)
    w = n.math("MULTIPLY", n.math("SINE", n.math("MULTIPLY", n.math("ADD", y, z), 2 * math.pi / 0.0021)), n.math("SINE", n.math("MULTIPLY", n.math("SUBTRACT", y, z), 2 * math.pi / 0.0021)))
    base = ((0.215, 0.222, 0.228), (0.300, 0.305, 0.305)) if k == 0 else ((0.030, 0.043, 0.066), (0.052, 0.066, 0.088))
    c = n.mix(*base, n.ramp(n.noise(1.7, p, 7, 0.65), 0.35, 0.68))
    up = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["Normal"]}).outputs[2]
    dust = n.math("MULTIPLY", n.ramp(up, 0.25, 0.95), n.ramp(n.noise(5, p, 8, 0.7), 0.35, 0.75, 0.12, 0.55))
    c = n.mix(c, (0.205, 0.188, 0.155), dust)
    run = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Scale": (7, 7, 0.6)}).outputs[0], 6, 0.7)
    c = n.mix(c, (0.085, 0.076, 0.060), n.math("MULTIPLY", n.math("MULTIPLY", n.ramp(run, 0.52, 0.72), n.ramp(up, 0.75, 0.2)), 0.42))
    c = n.mix(c, (0.075, 0.066, 0.052), n.math("MULTIPLY", n.ramp(z, 0.62, 0.20), n.ramp(n.noise(9, p, 6, 0.7), 0.30, 0.72, 0.15, 0.85)))
    c = n.hsv(c, v=n.math("SUBTRACT", 1.0, n.math("MULTIPLY", seam, 0.28)))
    nn = n.bump(n.math("ADD", n.math("MULTIPLY", w, 0.10), n.math("ADD", n.math("MULTIPLY", pk, 1.6), n.math("MULTIPLY", seam, 2.2))), 0.0007, 0.8)
    r = n.math("ADD", n.ramp(n.noise(3, p, 5), 0.3, 0.7, 0.50, 0.62), n.math("MULTIPLY", dust, 0.25))
    c, r, nn, sp = n.rain(c, r, nn, porous=0.25, spec=0.42)
    a = n.bsdf(c, r, 0.0, nn, link=False, Specular_IOR_Level=sp)
    n.surface(n.new("ShaderNodeMixShader", {0: 0.05, 1: a, 2: n.new("ShaderNodeBsdfTranslucent", {0: c})}))


bl.MATS["tarp0"], bl.MATS["tarp1"] = lambda m: _tarp(m, 0), lambda m: _tarp(m, 1)
plain("webbing", (0.018, 0.018, 0.019), 0.75)


def under_cover(o, g, big, cloth, k):
    """What the scan has under its cover is a little larger than the car on which the new cover fell: nothing of it may stand through the cloth. The four wheels move
    inwards until they are free, sills and floor shrink."""
    from mathutils.bvhtree import BVHTree
    v, t = bl.arrays(o.data)
    v = v.astype(float)
    g = g[g != big]                                           # the corners that are left, in the same order
    assert len(g) == len(v), (len(g), len(v))
    wheel = np.full(len(v), -1)
    for i in np.unique(g):
        w = g == i
        a, b = v[w].min(0), v[w].max(0)
        if (b - a)[1] < 0.62 and (b - a)[0] < 0.20 and abs((a + b)[0]) / 2 > 0.6 and a[2] < 0.2 and abs(abs((a + b)[1]) / 2 - 1.35) < 0.35 and (b - a)[2] > 0.28:
            wheel[w] = 2 * ((a + b)[0] > 0) + ((a + b)[1] > 0)
    note = []
    for i in range(4):
        w = wheel == i
        f = t[w[t].all(1)]
        s = np.sign(v[w][:, 0].mean())
        for d in np.arange(0, 0.12, 0.004):
            q = v - np.array([s * d, 0, 0])
            if not BVHTree.FromPolygons(q.tolist(), f.tolist(), all_triangles=True).overlap(cloth):
                break
        d += 0.003 if d else 0.0
        v[w, 0] -= s * d
        note.append(round(1e3 * d))
        v[w, 2] -= v[w, 2].min()                              # each stands on the ground
    body = wheel < 0
    f = t[body[t].all(1)]
    for k_ in range(21):                                      # the ends in front of the front wheels and behind the rear ones give way most
        q, y = v.copy(), np.abs(v[:, 1])
        q[:, 0] *= 1 - 0.005 * k_
        q[:, 1] = np.sign(v[:, 1]) * np.where(y > 1.55, 1.55 + (y - 1.55) * (1 - 0.045 * k_), y)
        cut = BVHTree.FromPolygons(q.tolist(), f.tolist(), all_triangles=True).overlap(cloth)
        if not cut:
            break
    v[body] = q[body]
    print(f"  car {k}: wheels moved in by {note} mm, floor {1 - 0.005 * k_:.3f} as wide, its ends {1 - 0.045 * k_:.2f} as long, cuts the cover in {len(cut)} places")
    o.data.vertices.foreach_set("co", v.astype(np.float32).ravel())


def car(k=0):
    """Wheels of the scan under a cover that has fallen on it (drape.py); two belts under the car hold it."""
    import drape
    o = car_scan()
    if not drape.has(f"cover{k}"):
        print("  no new cover for car", k)
        return o
    v, t = bl.arrays(o.data)
    q = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_inverse=True)[1].ravel()
    from collections import Counter
    root = np.arange(q.max() + 1)

    def find(i):
        while root[i] != i:
            root[i] = root[root[i]]
            i = root[i]
        return i
    for a, b, c in q[t]:
        root[find(a)] = find(b)
        root[find(c)] = find(b)
    g = np.array([find(i) for i in q])
    big = Counter(g.tolist()).most_common(1)[0][0]
    import bmesh
    bm = bmesh.new()
    bm.from_mesh(o.data)
    bm.verts.ensure_lookup_table()
    bmesh.ops.delete(bm, geom=[bm.verts[i] for i in np.flatnonzero(g == big)], context="VERTS")
    bm.to_mesh(o.data)
    bm.free()
    b = MB(470 + k)
    V, T, _ = drape.soft(b, f"cover{k}", f"tarp{k}", 0.0009, 1, smooth=2, half=(0.8925, 2.188))
    n = np.zeros_like(V)
    for i in range(3):
        np.add.at(n, T[:, i], np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]))
    n = bl.unit(n)
    if (n * (V - V.mean(0))).sum(1).mean() < 0:
        n = -n
    from mathutils.bvhtree import BVHTree
    cloth = BVHTree.FromPolygons(np.concatenate(b.V).tolist(), [tuple(q) for f in b.F for q in f.tolist()])                 # both faces of it, as it is built

    def crossed(P):                                           # in which rows a strap of points n x 6 cuts the cloth, whichever way its quads are divided
        i = np.arange(len(P) - 1)[:, None] * 6 + np.arange(5)
        t = np.stack([i, i + 1, i + 7, i, i + 7, i + 6, i, i + 1, i + 6, i + 1, i + 7, i + 6], -1).reshape(-1, 3)
        return {q[0] // 20 for q in BVHTree.FromPolygons(P.reshape(-1, 3).tolist(), t.tolist(), all_triangles=True).overlap(cloth)}
    under_cover(o, g, big, cloth, k)
    sv, st = bl.arrays(o.data)
    for y in (-0.62, 0.70):                                   # from hem to hem, drawn tight against the lowest places under the floor of the car, sewn on 9 cm above the hem
        Y = y + np.linspace(-0.0125, 0.0125, 6)
        ends = []
        for s in (-1, 1):
            w = (np.abs(V[:, 1] - y) < 0.025) & (np.sign(V[:, 0]) == s) & (V[:, 2] < 0.75)
            hem = V[w, 2].min()
            P = np.zeros((14, 6, 3))
            for a_, h in enumerate(np.linspace(hem + 0.09, hem, 14)):
                for c_, q in enumerate(Y):                    # outside on the cloth, whatever fold it makes there
                    x = [abs(g[0].x) for e in (-0.004, 0, 0.004) for g in [cloth.ray_cast((s * 1.2, q + e, h), (-s, 0, 0), 0.8)] if g[0]]
                    P[a_, c_] = s * max(x) if x else np.nan, q, h
            for c_ in range(6):                               # the hem hangs unevenly: down to the lowest corner of it the strap goes straight on
                u = P[:, c_, 0]
                u[np.isnan(u)] = u[~np.isnan(u)][-1]
            P0 = P[..., 0].copy()
            wide = np.abs(P0)
            wide = np.maximum(wide, wide.max(1, keepdims=True) - 0.004)               # a stiff strap does not follow every wrinkle
            for _ in range(30):
                P[..., 0] = s * (wide + 0.0010)
                cut = crossed(P)
                if not cut:
                    break
                for i_ in cut:                                # where it still cuts a fold it lies further out
                    wide[max(0, i_ - 1):i_ + 3] += 0.0008
            print("  strap", y, s, f"at most {1e3 * float((wide - np.abs(P0)).max()) + 1.0:.1f} mm off the cloth, cuts it in {len(cut)} places")
            ends.append(P)
        q = sv[st].astype(float)                              # what is lowest under the car there
        low = [q.reshape(-1, 3)[np.abs(q.reshape(-1, 3)[:, 1] - y) < 0.014]]
        for e in (-0.013, 0.0, 0.013):
            d = q[..., 1] - (y + e)
            for a_, c_ in ((0, 1), (1, 2), (2, 0)):
                m = d[:, a_] * d[:, c_] < 0
                low.append(q[m, a_] + (q[m, c_] - q[m, a_]) * (d[m, a_] / (d[m, a_] - d[m, c_]))[:, None])
        low = np.concatenate(low)[:, [0, 2]] - (0, 0.004)
        for drop in np.arange(0.010, 0.080, 0.004):           # as far below the hem as it takes to pass under its folds
            e0, e1 = (np.array([p[-1, :, 0].mean(), p[-1, 0, 2] - drop]) for p in ends)
            pts = [e0, *sorted(low[np.abs(low[:, 0]) < 0.84].tolist()), e1]
            hull = []
            for p in map(np.asarray, pts):                    # lower hull: a tight strap touches only the lowest places
                while len(hull) > 1 and np.cross(hull[-1] - hull[-2], p - hull[-2]) <= 0:
                    hull.pop()
                hull.append(p)
            hull = np.array(hull)
            xs = np.unique(np.concatenate([hull[:, 0], np.linspace(hull[0, 0], hull[-1, 0], 25)]))
            under = np.stack([np.stack([np.full(6, x), Y, np.full(6, z)], 1) for x, z in zip(xs, np.interp(xs, hull[:, 0], hull[:, 1]))])
            P = np.concatenate([ends[0], under, ends[1][::-1]])
            cut = crossed(P)
            if not cut:
                break
        print("  strap", y, f"passes {1e3 * drop:.0f} mm below the hem, cuts the cloth in {len(cut)} places")
        b.sheet(P, "webbing")
    c = bpy.data.objects.new(f"cover{k}", b.mesh(f"cover{k}"))
    return bl.join([o, c], "car" if k == 0 else f"car{k}")


def armchair():
    return _norm(bl.gltf("modern_arm_chair_01")["modern_arm_chair_01"], (0, -1))


def coffeetable():
    return _norm(bl.gltf("modern_coffee_table_01")["modern_coffee_table_01"], (1, 0))


def tubplant():
    p = bl.gltf("potted_plant_01")
    q = p["potted_plant_01_pebbles"]                        # keep the pebbles one can see
    import bmesh
    b = bmesh.new()
    b.from_mesh(q.data)
    bmesh.ops.delete(b, geom=[f for f in b.faces if f.calc_center_median().z < 0.40], context="FACES")
    bmesh.ops.delete(b, geom=[e for e in b.verts if not e.link_faces], context="VERTS")
    b.to_mesh(q.data)
    b.free()
    return _norm(bl.join(list(p.values()), "tubplant"), (1, 0), (0, 0, 0))


def tubplant_b():
    p = bl.gltf("potted_plant_02")
    return _norm(bl.join(list(p.values()), "tubplant_b"), (1, 0), (0, 0, 0))


def lamp():
    return _norm(bl.gltf("street_lamp_01")["street_lamp_01"], (0, 1), (0, 0, 0))


def _coated(m):
    """The steel of the bench: dark powder coat, whole on the faces, rubbed and chipped only along the edges where the scan is worn most; dust above, rain."""
    im = {k: n.image for n in m.node_tree.nodes if n.type == "TEX_IMAGE" and n.image for k in ("diff", "nor_gl") if "_" + k in n.image.name}
    n = bl.Nodes(m)
    uv = n.uv(1.0)
    tex = lambda k: n.new("ShaderNodeTexImage", {"Vector": uv}, image=im[k]).outputs[0]                      # noqa: E731
    g = n.new("ShaderNodeRGBToBW", {0: tex("diff")}).outputs[0]
    p = n.objpos()
    worn = n.math("MULTIPLY", n.ramp(g, 0.115, 0.19), n.ramp(n.noise(34, p, 6, 0.7), 0.56, 0.66))
    q = n.noise(3.5, p, 6, 0.65)
    c = n.mix((0.0165, 0.0175, 0.0190), (0.0260, 0.0265, 0.0270), n.ramp(q, 0.35, 0.65))
    dust = n.math("MULTIPLY", n.ramp(n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["Normal"]}).outputs[2], 0.3, 0.9), n.ramp(n.noise(11, p, 6, 0.7), 0.35, 0.75, 0.05, 0.40))
    c = n.mix(c, (0.17, 0.155, 0.13), dust)
    c = n.mix(c, n.mix((0.075, 0.074, 0.072), (0.11, 0.048, 0.022), n.ramp(n.noise(60, p, 3), 0.45, 0.6)), worn)
    r = n.math("ADD", n.ramp(n.noise(18, p, 5), 0.3, 0.7, 0.36, 0.50), n.math("MULTIPLY", n.math("MAXIMUM", dust, worn), 0.35))
    nn = n.new("ShaderNodeNormalMap", {"Strength": 0.8, "Color": tex("nor_gl")}, uv_map="UVMap").outputs[0]
    nn = n.bump(n.noise(900, p, 2), 0.0001, 0.5, nn)          # orange peel
    c, r, nn, sp = n.rain(c, r, nn, porous=0.0, spec=0.5)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


def bench():
    p = bl.gltf("modular_street_seating")
    parts = [p[k] for k in ("seat", "seat_back", "crossbar", "back_support_l", "back_support_r", "legs_single", "arm_rest_01")]
    for k in ("legs_single", "arm_rest_01"):                    # the same end frame, mirrored to the other side
        o = p[k].copy()
        o.data = p[k].data.copy()
        v, _ = bl.arrays(o.data)
        S = np.diag([-1.0, 1, 1])
        bl.move(o.data, S, (-2.32, 0, 0))
        o.data.flip_normals()
        parts.append(o)
    # The scan is a kit of loose modules laid out side by side: ends, boards and struts of the back 10 to 15 cm apart, the arm rests 10 cm above the ends.
    # Put together within the length that it has (the collision boxes stay as they are): the boards run on to the ends and lie on their ledges
    mid = -1.16
    for k, half in (("seat", 1.1175), ("seat_back", 1.0375), ("crossbar", 1.1195)):
        me = p[k].data
        v, f = bl.arrays(me)
        n = np.array([w.index for w in me.vertices])
        E = np.array([e.vertices[:] for e in me.edges])
        q = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_inverse=True)[1].ravel()
        g, last = np.arange(q.max() + 1), None
        while last is None or (g != last).any():              # each board gets the smallest number among its corners
            last = g.copy()
            for a, c in ((0, 1), (1, 0)):
                np.minimum.at(g, q[E[:, a]], last[q[E[:, c]]])
        g = g[q]
        for i in np.unique(g):                                # the board of the seat between the struts of the back is shorter
            c = n[g == i]
            h = np.abs(v[c, 0] - mid).max()
            v[c, 0] = mid + (v[c, 0] - mid) * ((1.0375 if k == "seat" and h < 0.88 else half) / h)
        me.vertices.foreach_set("co", v.astype(np.float32).ravel())
        me.update()
    for k in ("back_support_l", "back_support_r"):
        v, _ = bl.arrays(p[k].data)
        bl.move(p[k].data, np.eye(3), (0.0993 * np.sign(v[:, 0].mean() - mid), 0, 0))
    for o in [q for q in parts if q.name.startswith("arm_rest")]:
        v, _ = bl.arrays(o.data)
        v[v[:, 2] < v[:, 2].min() + 0.004, 2] -= 0.0995
        o.data.vertices.foreach_set("co", v.astype(np.float32).ravel())
        o.data.update()
    o = bl.join(parts, "bench")
    for m in o.data.materials:
        if "timber" not in m.name:
            _coated(m)
    return _norm(o, (0, -1))


def carton(w=0.34, d=0.47, h=0.34, name="carton", worn=False, seed=1):
    """Closed parcel: walls 4 mm, two top flaps with a slit, tape, label."""
    b = MB(seed)
    m = "cardboard_worn" if worn else "cardboard"
    t = 0.004
    b.box((0, 0, h / 2 - t / 2), (w / 2, d / 2, h / 2 - t / 2), m, r=0.003, grain=2)
    for s in (-1, 1):
        b.box((s * (w / 4 + 0.0008), 0, h - t / 2 - 0.0002), (w / 4 - 0.0008, d / 2, t / 2), m, r=0.0012)
    b.box((0, 0, h + 0.00015), (0.025, d / 2 + 0.0004, 0.0002), "tape", r=0.0)
    for s in (-1, 1):
        b.box((0, s * (d / 2 + 0.0002), h - 0.045), (0.025, 0.0002, 0.045), "tape", r=0.0)
    b.box((w / 2 + 0.0002, 0.03, h * 0.56), (0.0002, 0.075, 0.05), "label", r=0.0)
    for i, (y, z, q) in enumerate(((0.0, 0.025, 0.055), (0.02, 0.012, 0.035), (0.01, 0.002, 0.045))):
        b.box((w / 2 + 0.0005, 0.03 - y, h * 0.56 + z), (0.0001, q, 0.0022), "ink", r=0.0)
    for i in range(18):
        b.box((w / 2 + 0.0005, 0.075 - i * 0.0052 + 0.0008 * (i % 3), h * 0.56 - 0.030), (0.0001, 0.0009 + 0.0005 * (i * 7 % 3), 0.012), "ink", r=0.0)
    return b.obj(name, bpy.context.scene.collection)


def parcel():
    return carton(0.30, 0.40, 0.18, "parcel", False, 5)


def cone():
    b = MB(3)
    b.box((0, 0, 0.0145), (0.14, 0.14, 0.0145), "cone_orange", r=0.006)
    r0, r1, z0, z1 = 0.105, 0.028, 0.028, 0.470
    R = lambda z: r0 + (r1 - r0) * (z - z0) / (z1 - z0)                       # noqa: E731
    P = [(0.128, z0, "cone_orange"), (0.112, z0 + 0.006, "cone_orange"), (R(0.045), 0.045, "cone_orange")]
    for a, z in ((0.17, 0.27), (0.33, 0.395)):
        P += [(R(a), a, "cone_orange"), (R(a) + 0.0008, a + 0.0008, "cone_white"), (R(z) + 0.0008, z, "cone_white"), (R(z), z + 0.0008, "cone_orange")]
    P += [(r1 + 0.001, z1 - 0.004, "cone_orange"), (r1 - 0.002, z1, "cone_orange"), (r1 - 0.007, z1 - 0.002, "cone_orange"), (r1 - 0.006, z1 - 0.06, "ink"), (0.0001, z1 - 0.06, "ink")]
    b.rev(P, "cone_orange", 40)
    return b.obj("cone", bpy.context.scene.collection)


def cone_b():
    """One that was driven over and came up again: the wall dented inwards in two places, the tip a little askew. Never outside of the good one."""
    o = BUILD["cone"]()
    import bmesh
    bm = bmesh.new()
    bm.from_mesh(o.data)
    e = [q for q in bm.edges if abs(q.verts[0].co.z - q.verts[1].co.z) > 0.05]
    bmesh.ops.subdivide_edges(bm, edges=e, cuts=7, use_grid_fill=True)
    bm.to_mesh(o.data)
    bm.free()
    v, t = bl.arrays(o.data)
    a, z, r = np.arctan2(v[:, 1], v[:, 0]), v[:, 2], np.hypot(v[:, 0], v[:, 1])
    k = np.ones(len(v))
    for a0, z0, da, dz, deep in ((0.7, 0.33, 0.75, 0.075, 0.30), (3.5, 0.17, 0.55, 0.050, 0.16)):
        d = (a - a0 + math.pi) % (2 * math.pi) - math.pi
        k -= deep * np.exp(-(d / da) ** 2 - ((z - z0) / dz) ** 2) * (r > 0.02) * (z > 0.05)
    old = np.empty(len(o.data.loops) * 3, np.float32)
    o.data.corner_normals.foreach_get("vector", old)
    li = np.empty(len(o.data.loops), np.int32)
    o.data.loops.foreach_get("vertex_index", li)
    v = v.astype(float)
    v[:, :2] *= k[:, None]
    q = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_inverse=True)[1].ravel()
    f = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    n = np.zeros((q.max() + 1, 3))
    for i in range(3):
        np.add.at(n, q[t[:, i]], f)
    new = np.where((k[li] < 0.997)[:, None], bl.unit(n)[q][li], old.reshape(-1, 3))
    o.data.vertices.foreach_set("co", v.astype(np.float32).ravel())
    o.data.update()
    o.data.normals_split_custom_set(new.tolist())
    return o


def _wet_paper(size, rows):
    def make(m):
        """Printed paper that lay in the rain two hours ago and was trodden on: grey and see-through where it is still wet, a fold, dirt of soles."""
        n = bl.Nodes(m)
        s = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
        u, v = s.outputs[0], s.outputs[1]
        row = n.math("GREATER_THAN", n.math("SINE", n.math("MULTIPLY", v, 2 * math.pi / rows)), 0.1)
        w = n.new("ShaderNodeTexWhiteNoise", {0: n.new("ShaderNodeCombineXYZ", {0: n.math("FLOOR", n.math("DIVIDE", u, 0.0019)), 1: n.math("FLOOR", n.math("DIVIDE", v, rows))}).outputs[0]}).outputs[0]
        ink = n.math("MULTIPLY", n.math("MULTIPLY", row, n.math("GREATER_THAN", w, 0.36)), n.math("LESS_THAN", n.math("ABSOLUTE", u), size * 0.42))
        head = n.math("MULTIPLY", n.math("LESS_THAN", n.math("ABSOLUTE", n.math("SUBTRACT", v, size * 0.55)), 0.005), n.math("LESS_THAN", n.math("ABSOLUTE", u), size * 0.26))
        c = n.mix((0.50, 0.485, 0.44), (0.12, 0.12, 0.14), n.math("MULTIPLY", n.math("MAXIMUM", ink, head), 0.75))
        c = n.mix(c, (0.23, 0.215, 0.185), n.ramp(n.noise(14, detail=5), 0.42, 0.62, 0.0, 0.75))                                  # wet through: the stone below shows
        fold = n.math("LESS_THAN", n.math("ABSOLUTE", n.math("ADD", v, n.math("MULTIPLY", u, 0.12))), 0.0009)
        c = n.mix(c, (0.17, 0.15, 0.12), n.math("MULTIPLY", fold, 0.6))
        n.bsdf(n.mix(c, (0.10, 0.085, 0.065), n.ramp(n.noise(38, detail=8), 0.50, 0.70, 0.0, 0.7)), 0.6)
    return make


bl.MATS["paper_wet"] = _wet_paper(0.10, 0.0060)
bl.MATS["receipt"] = _wet_paper(0.057, 0.0042)


def bin_():
    """Litter bin: slatted steel drum on a plinth, hood with an opening all round."""
    b = MB(4)
    b.rev([(0.0001, 0.0), (0.16, 0.0), (0.165, 0.005), (0.165, 0.05), (0.0001, 0.05)][:4] + [(0.0001, 0.051)], "steel_paint", 40)
    b.rev([(0.192, 0.06), (0.196, 0.062), (0.196, 0.66), (0.190, 0.66), (0.188, 0.10), (0.0001, 0.10)], "ink", 48)
    for k in range(36):
        a = 2 * math.pi * k / 36
        b.box((0.203 * math.cos(a), 0.203 * math.sin(a), 0.375), (0.0035, 0.0125, 0.300), "green_paint", r=0.0015, R=rz(a))
    for z in (0.085, 0.655):
        b.rev([(0.2065, z - 0.02), (0.2125, z - 0.018), (0.2125, z + 0.018), (0.2065, z + 0.02)], "green_paint", 48)
    for k in range(4):
        a = math.pi / 4 + math.pi / 2 * k
        b.box((0.185 * math.cos(a), 0.185 * math.sin(a), 0.745), (0.004, 0.014, 0.085), "green_paint", r=0.002, R=rz(a))
    b.rev([(0.0001, 0.0513), (0.060, 0.0513), (0.060, 0.0997), (0.0001, 0.0997)], "steel_paint", 24)                          # the foot between plinth and drum
    for z in (0.085, 0.655):                                 # rings on the drum that carry the slats
        b.rev([(0.1963, z - 0.010), (0.1992, z - 0.010), (0.1992, z + 0.010), (0.1963, z + 0.010)], "ink", 48)
    b.rev([(0.188, 0.826), (0.214, 0.826), (0.2145, 0.832), (0.205, 0.862), (0.16, 0.888), (0.08, 0.902), (0.0001, 0.906)], "green_paint", 48)
    return b.obj("bin", bpy.context.scene.collection)


def stand():
    """Sheffield bicycle stand."""
    b = MB(6)
    a = np.linspace(0, math.pi / 2, 8)
    r = 0.10
    P = [(-0.35, 0, 0)] + [(-0.35 + r - r * math.cos(t), 0, 0.76 - r + r * math.sin(t)) for t in a] + [(0.35 - r + r * math.sin(t), 0, 0.76 - r + r * math.cos(t)) for t in a] + [(0.35, 0, 0)]
    b.tube(P, 0.024, "galv", 20, caps=False)
    for s in (-0.35, 0.35):
        b.rev([(0.026, 0.008), (0.055, 0.007), (0.058, 0.004), (0.058, 0.0)][::-1], "galv", 24, c=(s, 0, 0))
    return b.obj("stand", bpy.context.scene.collection)


def sign():
    """No-stopping sign on a post: discs of plain colour, no brand."""
    b = MB(7)
    b.rev([(0.030, 0.0), (0.030, 2.55), (0.026, 2.558), (0.0001, 2.56)], "galv", 20)
    c = np.array([0.036, 0, 2.20])
    R = ry(math.pi / 2)
    b.rev([(0.0001, -0.002), (0.30, -0.002), (0.302, 0.0), (0.302, 0.002), (0.30, 0.004)], "galv", 56, c=c, R=R)
    b.rev([(0.30, 0.0040), (0.296, 0.0042), (0.248, 0.0042)], "sign_red", 56, c=c, R=R)
    b.rev([(0.248, 0.0042), (0.0001, 0.0042)], "sign_blue", 56, c=c, R=R)
    for a in (math.pi / 4,):
        b.box(c + np.array([0.0046, 0, 0]), (0.0004, 0.252, 0.026), "sign_red", r=0.0, R=rx(a))
    for z in (2.05, 2.35):
        b.rev([(0.0315, z - 0.012), (0.0335, z - 0.011), (0.0335, z + 0.011), (0.0315, z + 0.012)], "galv", 20)
    return b.obj("sign", bpy.context.scene.collection)


def parasol():
    """Market umbrella 2.7 x 2.7 m on a concrete foot: canvas between eight ribs sags a little."""
    b = MB(8)
    b.box((0, 0, 0.035), (0.30, 0.30, 0.035), "concrete_cast", r=0.008)
    b.rev([(0.045, 0.07), (0.045, 0.074), (0.030, 0.078), (0.030, 0.36), (0.0245, 0.364), (0.0245, 2.62), (0.0001, 2.625)], "steel_paint", 24)
    top, rim, half = 2.62, 2.18, 1.35
    pt = lambda k: np.array([[1, 0], [1, 1], [0, 1], [-1, 1], [-1, 0], [-1, -1], [0, -1], [1, -1]][k % 8], float) * half    # noqa: E731
    ns, nt = 14, 9
    for k in range(8):
        p, q = pt(k), pt(k + 1)
        G = np.zeros((ns, nt, 3))
        for i, s in enumerate(np.linspace(0.02, 1, ns)):
            for j, t in enumerate(np.linspace(0, 1, nt)):
                e = p * (1 - t) + q * t
                sag = 0.055 * s * (4 * t * (1 - t)) * (0.55 + 0.45 * s) + 0.035 * 4 * s * (1 - s)
                G[i, j] = (e[0] * s, e[1] * s, top - (top - rim) * s - sag)
        b.sheet(G, "canvas")
        e = G[-1]                                                     # valance
        V = np.stack([e, e + np.array([0, 0, -0.16]) + 0.012 * np.stack([np.sin(np.arange(nt) * 1.7 + k), np.cos(np.arange(nt) * 1.3 + k), 0 * np.arange(nt)], 1)])
        b.sheet(V, "canvas")
        a, c = np.array([p[0] * 0.03, p[1] * 0.03, top - 0.03]), np.array([p[0] * 0.99, p[1] * 0.99, rim - 0.012])
        L = [a + (c - a) * s + np.array([0, 0, -0.035 * 4 * s * (1 - s)]) for s in np.linspace(0, 1, 7)]
        b.tube(L, 0.007, "steel_paint", 8)
        m = a + (c - a) * 0.5 + np.array([0, 0, -0.045])
        b.tube([np.array([0.035 * unit(p)[0], 0.035 * unit(p)[1], 1.92]), m], 0.006, "steel_paint", 8)
    b.rev([(0.0255, 1.88), (0.042, 1.885), (0.042, 1.95), (0.0255, 1.955)], "black_plastic", 20)
    b.rev([(0.05, 2.602), (0.048, 2.625), (0.012, 2.64), (0.0001, 2.69)], "steel_paint", 20)
    return b.obj("parasol", bpy.context.scene.collection)


def bike(paint="bike_paint", name="bike", seed=11):
    """City bicycle, wheels 622 mm, leaning on nothing: it stands on its kickstand, 4 deg to the left (+y)."""
    b = MB(seed)
    R, xr, xf = 0.345, -0.54, 0.54

    def ring(cx, r, rr, m, seg=64, s2=10):
        a = np.linspace(0, 2 * math.pi, seg + 1)[:-1]
        b.tube([(cx + r * math.cos(t), 0, R + r * math.sin(t)) for t in a], rr, m, s2, closed=True)
    for cx in (xr, xf):
        ring(cx, R - 0.019, 0.019, "rubber")
        ring(cx, R - 0.044, 0.0095, "alu", 64, 8)
        b.tube([(cx, -0.05, R), (cx, 0.05, R)], 0.016, "steel", 14)
        for k in range(32):
            a = 2 * math.pi * k / 32
            s = 0.026 if k % 2 else -0.026
            h = a + (0.9 if k % 4 < 2 else -0.9)
            b.tube([(cx + 0.02 * math.cos(h), s, R + 0.02 * math.sin(h)), (cx + (R - 0.05) * math.cos(a), 0, R + (R - 0.05) * math.sin(a))], 0.0011, "chrome", 5, caps=False)
        a0, a1 = (-0.1, 3.3) if cx < 0 else (0.35, 2.9)                       # mudguards
        T = np.linspace(a0, a1, 26)
        G = np.array([[(cx + (R + 0.016 - 0.012 * abs(u) ** 2) * math.cos(t), 0.029 * u, R + (R + 0.016 - 0.012 * abs(u) ** 2) * math.sin(t)) for u in np.linspace(-1, 1, 7)] for t in T])
        b.sheet(G, paint)
    bb, head0, head1, seat1 = np.array([-0.06, 0, 0.29]), np.array([0.415, 0, 0.62]), np.array([0.37, 0, 0.83]), np.array([-0.24, 0, 0.80])
    ax = np.array([xr, 0, R])
    b.tube([bb, head0], 0.0185, paint, 14)
    b.tube([bb + (seat1 - bb) * 0.55, head1 - (head1 - head0) * 0.2], 0.0165, paint, 14)
    b.tube([bb, seat1], 0.0165, paint, 14)
    b.tube([head0 - (head1 - head0) * 0.12, head1 + (head1 - head0) * 0.10], 0.022, paint, 14)
    for s in (-1, 1):
        o = np.array([0, 0.058 * s, 0])
        b.tube([bb + 0.4 * o + (-0.03, 0, 0), ax + o * 0.98], 0.0095, paint, 10)
        b.tube([bb + (seat1 - bb) * 0.93 + 0.25 * o, ax + o * 0.98], 0.0075, paint, 10)
        fk = np.array([0.435, 0, 0.53])
        b.tube([fk + 0.8 * o, np.array([0.49, 0, 0.42]) + 0.95 * o, np.array([xf, 0, R]) + 0.98 * o], [0.0125, 0.011, 0.008], paint, 10)
        b.tube([ax + o + (0.01, 0, 0.02), np.array([-0.47, 0.055 * s, 0.735])], 0.005, "steel_paint", 8)
        b.tube([(-0.30, 0.055 * s, 0.735), (-0.72, 0.055 * s, 0.735)], 0.0055, "steel_paint", 8)
    for x in np.linspace(-0.70, -0.32, 6):
        b.tube([(x, -0.055, 0.735), (x, 0.055, 0.735)], 0.0045, "steel_paint", 8)
    b.tube([np.array([0.435, -0.05, 0.53]), np.array([0.435, 0.05, 0.53])], 0.0125, paint, 10)
    b.tube([seat1, seat1 + (seat1 - bb) * 0.30], 0.0135, "chrome", 12)
    st = seat1 + (seat1 - bb) * 0.30
    G = []
    for u in np.linspace(0, 1, 14):                                            # saddle
        w = 0.085 * (1 - u) ** 0.8 + 0.019 if u < 0.6 else 0.085 * 0.4 ** 0.8 * (1 - (u - 0.6) / 0.4) ** 0.7 + 0.019 * math.sqrt(max(0.05, 1 - (u - 0.6) / 0.42))
        G.append([(st[0] - 0.12 + 0.27 * u, w * math.sin(t), st[2] + 0.030 + 0.028 * math.cos(t) - 0.02 * u + (0.0 if abs(t) < 1.6 else -0.03)) for t in np.linspace(-2.2, 2.2, 13)])
    b.sheet(np.array(G), "saddle", flip=True)
    b.tube([st - (seat1 - bb) * 0.02, (st[0], 0, st[2] + 0.0098)], 0.0125, "steel", 12)             # clamp on the post, and the springs between its plate and the leather
    for x, y, h in ((-0.055, -0.011, 0.0514), (-0.055, 0.011, 0.0514), (0.060, 0.0, 0.0434)):
        b.tube([(st[0] + x, y, st[2] + 0.0262), (st[0] + x, y, st[2] + h)], 0.006, "steel", 10)
    b.box((st[0] - 0.01, 0, st[2] + 0.018), (0.10, 0.02, 0.008), "steel", r=0.003)
    stem = head1 + unit(head1 - head0) * 0.14
    b.tube([head1, stem, stem + (0.05, 0, 0.015)], 0.0125, "chrome", 12)
    c = stem + np.array([0.05, 0, 0.015])
    for s in (-1, 1):
        b.tube([c, c + (0.015, 0.09 * s, 0.03), c + (-0.03, 0.20 * s, 0.065), c + (-0.10, 0.27 * s, 0.06), c + (-0.21, 0.285 * s, 0.045)], 0.0112, "chrome", 12)
        b.tube([c + (-0.10, 0.27 * s, 0.06), c + (-0.155, 0.278 * s, 0.0525), c + (-0.215, 0.2855 * s, 0.0445)], 0.0165, "saddle", 12)
        b.tube([c + (-0.075, 0.262 * s, 0.045), c + (-0.16, 0.285 * s, 0.022)], 0.004, "alu", 8)
    b.tube([bb + (0, -0.062, 0), bb + (0, 0.062, 0)], 0.019, "steel", 14)
    ch = bb + np.array([0, -0.047, 0])
    a = np.linspace(0, 2 * math.pi, 41)[:-1]
    b.tube([ch + (0.088 * math.cos(t), 0, 0.088 * math.sin(t)) for t in a], 0.004, "steel", 6, closed=True)
    for k in range(5):
        t = 2 * math.pi * k / 5
        b.tube([ch, ch + (0.086 * math.cos(t), 0, 0.086 * math.sin(t))], 0.0045, "steel", 6)
    for s in (-1, 1):                                                      # chain runs
        b.tube([ch + (0, 0, 0.09 * s), np.array([xr, -0.047, R + 0.036 * s])], 0.0036, "rubber", 6)
    for s in (-1, 1):                                                      # cranks, pedals
        d = np.array([math.cos(0.5) * s, 0, math.sin(0.5) * s]) * 0.17
        p = bb + np.array([0, 0.068 * s, 0])
        b.tube([p, p + d], [0.011, 0.0085], "alu", 10)
        b.box(p + d + (0, 0.055 * s, 0), (0.042, 0.045, 0.010), "black_plastic", r=0.004)
    b.tube([bb + (-0.021, 0.03, -0.012), bb + (-0.05, 0.03, -0.01), (-0.16, 0.175, 0.0173)], 0.0075, "alu", 10)         # kickstand
    b.rev([(0.012, -0.04), (0.030, -0.036), (0.034, 0.010), (0.028, 0.030), (0.0001, 0.034)], "chrome", 20, c=(0.468, 0, 0.70), R=ry(math.pi / 2 + 0.05))
    o = b.obj(name, bpy.context.scene.collection)
    bl.move(o.data, rx(math.radians(-3.2)), (0, 0, 0))
    v, _ = bl.arrays(o.data)
    bl.move(o.data, np.eye(3), (0, 0, -float(v[:, 2].min())))
    return o


def bike_b():
    return bike("bike_paint2", "bike_b", 12)


BUILD = dict(table=table, chair=chair, cone=cone, carton=carton, parcel=parcel, ball=ball, crate=crate, board=board, wetsign=wetsign, parasol=parasol, bin=bin_, bench=bench,
             cabinet1=cabinet1, cabinet2=cabinet2, car=car, car_b=lambda: car(1), cone_b=cone_b, bike=bike, bike_b=bike_b, stand=stand, sign=sign, tubplant=tubplant, tubplant_b=tubplant_b, armchair=armchair,
             coffeetable=coffeetable, lamp=lamp)


def build_all(kinds=None):
    """{kind: mesh data} (objects are discarded)"""
    out = {}
    for k in kinds or BUILD:
        o = BUILD[k]()
        me = o.data
        me.name = "unit_" + k
        bpy.data.objects.remove(o)
        out[k] = me
    return out


if __name__ == "__main__":
    import os
    bpy.ops.wm.read_factory_settings(use_empty=True)
    out = {}
    for k, me in build_all().items():
        v, f = bl.arrays(me)
        out[k + "|v"], out[k + "|f"] = v, f
        print(k, len(f), "lo", v.min(0).round(3), "hi", v.max(0).round(3))
    os.makedirs(os.path.join(bl.HERE, "out"), exist_ok=True)
    np.savez_compressed(os.path.join(bl.HERE, "out", "units.npz"), **out)
