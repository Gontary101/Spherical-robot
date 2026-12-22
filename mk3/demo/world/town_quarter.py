"""
Houses of the larger world around the square: the market lane, the passage under the houses, the walls of park and yard.
Positions come from quarter.py; how a house is built comes from town.py. Called by build_scene.py after town.build().
Whatever a robot can reach (lower than a metre) lies in or behind the planes of quarter.solids(); only things above one's head stand out.
"""
import math

import bpy
import numpy as np

import bl
import layout as L
import quarter as Q
import town as T
from bl import MATS, MB, Nodes, pbr, plain, unit
from town import FREE, UP, Face, _face, _row, photo_house, photo_window, pipe

IN = 0.032                                                    # the fronts stand back by this much, their base course fills it up to the plane of the solid
z_lane = lambda x: L.KERB + (Q.Z_LANE - L.KERB) * (x - Q.LANE["x0"]) / (Q.LANE["x1"] - Q.LANE["x0"])         # noqa: E731
z_pass = lambda x: L.KERB + (Q.Z_YARD - L.KERB) * (x - Q.PASS["x0"]) / (Q.PASS["x1"] - Q.PASS["x0"])         # noqa: E731
H_CORNER, H_REAR0 = 9.45, 10.36                               # eaves of the corner house; top of the wall under the rear eaves of the bookshop


# ------------------------------------------------------------------ materials
def _bricks(m):
    """Garden wall of old bricks: lime that has come out, green under the coping and at the foot, soot."""
    n = Nodes(m)
    q = bl.tex_files("ph/red_bricks_04_2k")
    v = n.uv(2.5)
    z = n.new("ShaderNodeSeparateXYZ", {0: n.pos()}).outputs[2]
    g, f = n.noise(0.9, detail=6, rough=0.65), n.noise(5.0, detail=8, rough=0.7)
    c = n.hsv(n.img(q["color"], v), s=0.72, v=n.ramp(g, 0.3, 0.7, 0.85, 1.25))
    c = n.mix(c, (0.42, 0.40, 0.36, 1.0), n.ramp(n.math("ADD", f, n.ramp(g, 0.45, 0.7, -0.2, 0.12)), 0.58, 0.72, 0.0, 0.55))
    c = n.mix(c, (0.055, 0.066, 0.028, 1.0), n.math("MULTIPLY", n.ramp(n.math("ADD", z, n.ramp(f, 0.3, 0.7, -0.35, 0.35)), 1.0, 0.1), 0.65))
    c = n.mix(c, (0.050, 0.050, 0.034, 1.0), n.math("MULTIPLY", n.ramp(n.math("ADD", z, n.ramp(f, 0.3, 0.7, -0.25, 0.25)), 2.1, 2.6), 0.55))
    c, r, nn, sp = n.rain(c, 0.86, n.normal(q["normal"], v, 1.2), porous=0.9, foot=Q.Z_YARD, spec=0.3)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["brick_red"] = _bricks
pbr("beam_old", "ph/old_planks_02_2k", 1.7, val=0.42, sat=0.55, macro=0.14, tintk=0.18, nstr=1.0, spec=0.25)
plain("soot_ceiling", (0.30, 0.285, 0.25), 0.9, noise=0.16, scale=1.2, bump=0.0015, bscale=18)


def _pass_wall(m):
    """Walls of the passage: lime render under many coats, below shoulder height a green oil paint that peels, bare bricks where carts have knocked it off."""
    n = Nodes(m)
    a, q, k = bl.tex_files("ph/red_plaster_weathered_2k"), bl.tex_files("ph/rough_plaster_broken_2k"), bl.tex_files("ph/red_bricks_04_2k")
    z = n.new("ShaderNodeSeparateXYZ", {0: n.pos()}).outputs[2]
    big, mid, fine = n.noise(0.42, detail=6, rough=0.66), n.noise(2.3, detail=8, rough=0.72), n.noise(9.0, detail=8, rough=0.72)
    c = n.mul(n.hsv(n.img(a["color"], n.uv(5.3, 0.0, (0.17, 0.31))), s=0.25, v=1.0), 1 / 0.268)
    c = n.mix(c, n.mul(n.hsv(n.img(q["color"], n.uv(3.7, 0.0, (0.43, 0.08))), s=0.45, v=1.0), 1 / 0.282), n.ramp(big, 0.53, 0.60))
    c = n.mix(c, (0.56, 0.535, 0.46, 1.0), 1.0, "MULTIPLY")
    edge = n.math("ADD", z, n.ramp(n.noise(0.5, detail=2), 0.3, 0.7, -0.02, 0.02))
    there = n.math("MULTIPLY", n.ramp(edge, 1.435, 1.425), n.math("SUBTRACT", 1.0, n.math("MAXIMUM", n.ramp(mid, 0.555, 0.575), n.ramp(fine, 0.66, 0.68))))
    c = n.mix(c, n.mix((0.155, 0.190, 0.150, 1.0), (0.215, 0.235, 0.180, 1.0), n.ramp(fine, 0.35, 0.65)), there)
    c = n.mix(c, (0.075, 0.070, 0.058, 1.0), n.math("MULTIPLY", n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", edge, 1.45)), 0.016, 0.012), 0.8))       # the painter's line over it
    low = n.math("ADD", big, n.ramp(z, 0.95, 0.15, -0.10, 0.09))
    brick = n.ramp(n.math("ADD", low, n.ramp(mid, 0.3, 0.7, -0.05, 0.05)), 0.615, 0.625)
    c = n.mix(c, n.hsv(n.img(k["color"], n.uv(2.5)), s=0.8, v=0.95), brick)
    T._scanned(n, c, 0.10, 0.011, 0.75)


MATS["pass_wall"] = _pass_wall
plain("bed_mortar", (0.30, 0.285, 0.25), 0.9, noise=0.2, scale=30, bump=0.001, bscale=60)
plain("gas_yellow", (0.52, 0.36, 0.045), 0.5, noise=0.2, scale=22, wear=(0.20, 0.10, 0.05))
bl.glow("bulkhead", (1.0, 0.72, 0.42), 55.0)

# ------------------------------------------------------------------ fronts (a from the left, z over the ground of the house)
FREE.update(
    # corner of street and lane: shop towards the street, long side in the lane
    ln0=dict(w=4.148, h=H_CORNER - L.Z1, tone="white", foot=0.0, band="pl_band", paint=0, gf=3.45,
             win=_row(["green/n0", "green/n1"], (1.16, 2.98), 4.25, 1.0, 1.52, 0.80, turned=(1,)) + _row(["green/n1", "green/n0"], (1.16, 2.98), 6.85, 1.0, 1.36, 0.80)),
    ln1=dict(w=9.965, h=H_CORNER - z_lane(18.58), tone="white", foot=0.52, band="pl_band", paint=0, gate=(8.75, 1.04, 2.30, "shutter_green"),
             win=_row(["zaw/b3", "green/n1", "zaw/g7"], (1.35, 3.85, 6.35), 1.28, 0.98, 1.40, 0.62, turned=(1,)) + _row(["green/n0", "green/n1", "green/n0", "green/n1"], (1.35, 3.85, 6.35, 8.75), 4.03, 1.0, 1.52, 0.80, turned=(2,))
             + _row(["green/n1", "green/n0", "green/n1", "green/n0"], (1.35, 3.85, 6.35, 8.75), 6.63, 1.0, 1.36, 0.80, turned=(0,))),
    ln2=dict(w=5.16, h=7.95, tone="rose", foot=0.0, band="trim", paint=1, gf=3.35,
             win=_row(["zaw/a3", "zaw/b0"], (1.30, 3.80), 4.05, 1.08, 1.72, 0.55, turned=(1,)) + _row(["zaw/b3", "zaw/a5"], (1.30, 3.80), 6.20, 1.0, 1.20, 0.50)),
    ln3=dict(w=5.665, h=8.55, tone="cream", foot=0.55, band=None, paint=0, gate=(1.15, 1.08, 2.35, "door_wood"),
             win=_row(["zaw/g3", "zaw/b0"], (3.05, 4.65), 1.22, 1.05, 1.60, 0.55, turned=(1,)) + _row(["cob/u0", "zaw/a5", "cob/u0"], (1.05, 2.85, 4.65), 4.05, 0.98, 1.70, 0.60, turned=(2,)) + _row(["zaw/a1", "cob/u0", "zaw/b3"], (1.05, 2.85, 4.65), 6.55, 0.96, 1.36, 0.55)),
    ln3e=dict(w=9.45, h=8.55, tone="cream", foot=0.0, band=None, paint=0,
              win=_row(["zaw/a5", "zaw/b0", "zaw/g7"], (1.60, 4.70, 7.90), 3.25, 1.10, 1.75, 0.55, turned=(1,)) + _row(["zaw/b3", "zaw/a1"], (1.60, 7.90), 6.10, 1.05, 1.60, 0.55) + _row(["cob/u0"], (4.70,), 5.95, 1.05, 2.00, 0.55)),
    # south side: rear of the bookshop, a workshop, the house next to the library
    ls1=dict(w=5.905, h=H_REAR0 - z_lane(14.51), tone="cream", foot=0.50, band=None, paint=1, gate=(4.75, 1.06, 2.30, "shutter_brown"),
             win=_row(["zaw/g7", "zaw/b3"], (1.20, 3.00), 1.45, 0.92, 1.15, 0.50) + _row(["zaw/b0", "zaw/a5"], (1.25, 4.75), 4.15, 1.02, 1.62, 0.55, turned=(1,)) + _row(["zaw/g3"], (3.05,), 5.15, 0.80, 1.40, 0.45) + _row(["zaw/a1", "zaw/b3"], (1.25, 4.75), 7.05, 1.02, 1.55, 0.55)),
    ls2=dict(w=4.86, h=3.72, tone="cream", foot=0.40, band=None, paint=2, gate=(4.02, 0.98, 2.12, "shutter_brown"), entry=False, roller=(0.45, 3.05, 2.62), roller_m="roller_pale", win=[]),
    ls3=dict(w=10.455, h=9.05, tone="white", foot=0.60, band="trim", paint=0, gate=(7.35, 2.15, 2.75, "shutter_green"),
             win=_row(["zaw/b0", "cob/u0", "zaw/g3"], (1.45, 3.75, 5.45), 1.25, 1.02, 1.66, 0.60, turned=(1,)) + _row(["cob/u0", "zaw/a5", "cob/u0", "zaw/b3", "cob/u0"], (1.25, 3.20, 5.20, 7.25, 9.25), 4.15, 1.0, 1.80, 0.62, turned=(2, 4))
             + _row(["zaw/a3", "cob/u0", "zaw/b0", "cob/u0", "zaw/a1"], (1.25, 3.20, 5.20, 7.25, 9.25), 6.85, 0.98, 1.42, 0.58, turned=(1, 3))),
    ls3e=dict(w=9.4, h=9.05, tone="white", foot=0.0, band=None, paint=0,
              win=_row(["zaw/b3", "cob/u0", "zaw/a3", "zaw/b0"], (1.30, 3.55, 5.85, 8.10), 3.20, 1.05, 1.75, 0.58, turned=(1,)) + _row(["cob/u0", "zaw/a1", "zaw/b0"], (1.30, 3.55, 8.10), 6.25, 1.0, 1.50, 0.55) + _row(["zaw/g7"], (5.85,), 6.60, 0.80, 1.10, 0.45)),
)


# ------------------------------------------------------------------ parts
def drop(coll, name):
    o = bpy.data.objects.get(name)
    if o:
        me = o.data
        bpy.data.objects.remove(o)
        if not me.users:
            bpy.data.meshes.remove(me)


def garden_wall(coll, name, x0, x1, y0, y1, h, seed):
    """Brick wall with piers in the plane of the solid, fields 30 mm behind it, courses not quite level; coping of bricks on edge."""
    r = np.random.default_rng(seed)
    b = MB(seed)
    e = 0.004
    along = y1 - y0 > x1 - x0

    def low(a, d):                                            # founded under the ground at the face d
        x, y = (max(d, x1), a) if along else (a, d)
        return float(max(Q.park_z(x, y), Q.park_z(x, y + 0.1), Q.park_z(x, y - 0.1))) - 0.06 if along or d > (y0 + y1) / 2 else Q.Z_YARD - 0.06
    a0, a1 = (y0, y1) if along else (x0, x1)
    k = max(1, int(round((a1 - a0) / 3.1)))
    P = np.linspace(a0 + e, a1 - e, k + 1)
    top = h - 0.115
    for s in (0, 1):                                          # the two faces
        d = ((x0 + e, x1 - e) if along else (y0 + e, y1 - e))[s]
        sg = -1.0 if s == 0 else 1.0
        n = np.array([sg, 0, 0]) if along else np.array([0, sg, 0])
        cut, lay = [P[0]], []
        for i in range(k):
            p, q = P[i] + (0.0 if i == 0 else 0.18), P[i + 1] - (0.0 if i == k - 1 else 0.18)
            p, q = p + (0.36 if i == 0 else 0), q - (0.36 if i == k - 1 else 0)
            cut += [p, p, q, q]
            lay += [0.0, 0.030]
        cut.append(P[-1])
        lay.append(0.0)
        prev = None
        for (p, q), dp in zip(zip(cut[::2], cut[1::2]), lay):
            m = max(2, int((q - p) / 0.35) + 1)
            A, Z = np.meshgrid(np.linspace(p, q, m), np.linspace(0, 1, 9), indexing="ij")
            zb = np.array([low(a, d) for a in A[:, 0]])[:, None]
            Z = zb + (top - zb) * Z
            D = d - sg * (dp + 0.0025 * (1 + np.sin(A * 1.7 + 3 * Z + seed)) * (0.0 if dp == 0 else 1.0))
            V = np.stack([D, A, Z], -1) if along else np.stack([A, D, Z], -1)
            b.sheet(V, "brick_red", np.stack([A + s * 1.13, Z + 0.004 * np.sin(A * 0.6)], -1), flip=(sg < 0) == along, uvoff=False)
            if prev is not None:                              # the little return between pier and field
                w = [(d - sg * prev, p), (d - sg * dp, p)]
                v = [np.array([c, a, z]) if along else np.array([a, c, z]) for (c, a), z in ((w[0], low(p, d)), (w[1], low(p, d)), (w[1], top), (w[0], top))]
                b.quad(v, "brick_red", [(0, 0), (0.03, 0), (0.03, top), (0, top)])
                b.quad(v[::-1], "brick_red", [(0, top), (0.03, top), (0.03, 0), (0, 0)])
            prev = dp
            if s == 0:                                        # bed of mortar under the coping
                o = ((y0 + y1) / 2 if not along else (x0 + x1) / 2) * 2 - d
                c0, c1 = d + 0.001 + dp * 1.17, o - 0.001 - dp * 1.17
                v = [np.array([c, a, top]) if along else np.array([a, c, top]) for a, c in ((p, c0), (q, c0), (q, c1), (p, c1))]
                b.quad(v[::-1] if along else v, "bed_mortar", uvoff=False)
    for a, sg in ((P[0], -1), (P[-1], 1)):                    # ends
        c0, c1 = (x0 + e, x1 - e) if along else (y0 + e, y1 - e)
        v = [np.array([c, a, z]) if along else np.array([a, c, z]) for c, z in ((c0, low(a, c0)), (c1, low(a, c1)), (c1, top), (c0, top))]
        b.quad(v if (sg < 0) == along else v[::-1], "brick_red", [(0, 0), (c1 - c0, 0), (c1 - c0, top), (0, top)] if (sg < 0) == along else [(0, top), (c1 - c0, top), (c1 - c0, 0), (0, 0)])
    a = P[0]
    while a < P[-1] - 0.03:                                   # coping, brick by brick
        w = 0.071
        if r.random() > 0.012:
            j = r.uniform(0, 0.004, 3)
            box = (x0 + e + j[0], x1 - e - j[1], a + 0.004, a + w - 0.004) if along else (a + 0.004, a + w - 0.004, y0 + e + j[0], y1 - e - j[1])
            b.abox(*box, top - 0.001, h - 0.002 - j[2] * 1.5, "brick_red", r=0.005, tint=float(r.uniform(-1, 1)))
        a += w
    b.obj(name, coll)


def balcony(b, F, a, z, w, r):
    """Small steel balcony at a rear wall: slab on two brackets, bars, something left on it."""
    F.box(a - w / 2, a + w / 2, z - 0.13, z, 0.002, 1.12, "trim", r=0.008)
    for q in (a - w / 2 + 0.16, a + w / 2 - 0.16):
        b.tube([F.P(q, z - 0.75, 0.01), F.P(q, z - 0.16, 1.00)], 0.022, "cast_iron", 6)
    pts = [(a - w / 2 + 0.04, 0.03), (a - w / 2 + 0.04, 1.07), (a + w / 2 - 0.04, 1.07), (a + w / 2 - 0.04, 0.03)]
    for zz, rad in ((z + 0.10, 0.012), (z + 1.0, 0.020)):
        b.tube([F.P(p, zz, d) for p, d in pts], rad, "cast_iron", 6)
    for (p, d), (q, e) in zip(pts[:-1], pts[1:]):
        k = int(math.hypot(q - p, e - d) / 0.12)
        for i in range(k + 1):
            t = i / k
            b.tube([F.P(p + (q - p) * t, z + 0.10, d + (e - d) * t), F.P(p + (q - p) * t, z + 1.0, d + (e - d) * t)], 0.0065, "cast_iron", 5, caps=False)
    c = str(r.choice(["shutter_blue", "sign_white", "awning_cream"]))
    x0, x1 = a - 0.1, a + w / 2 - 0.12                        # a blanket over the rail
    v = np.array([[F.P(x, z + 1.024 - dz, 1.095 + 0.012 * math.sin(9 * x + 5 * dz)) for dz in np.linspace(0, 0.62, 5)] for x in np.linspace(x0, x1, 12)])
    b.sheet(v, c, flip=True)
    b.sheet(v, c)


def front(coll, name, key, o, n, zg, zfoot, seed, **k):
    b = MB(seed)
    r = np.random.default_rng(seed)
    F, H = photo_house(b, o, n, key, zg, r, shell=True, flush=True, zfoot=zfoot, door=None, **k)
    return b, F, H, r


# ------------------------------------------------------------------ the lane
def lamp(coll, name, p, watt, size=0.09):
    q = bpy.data.lights.new(name, "POINT")
    q.energy, q.color, q.shadow_soft_size = watt, (1.0, 0.74, 0.46), size
    o = bpy.data.objects.new(q.name, q)
    o.location = p
    coll.objects.link(o)


def cheese(coll, o, z):
    """Window of the cheese shop: loaves on two boards behind the pane, cut ones among them, price cards, two lamps that are on."""
    b, r = MB(721), np.random.default_rng(721)
    F = Face(b, (o[0], o[1], 0.0), (0, -1.0, 0))
    a0, a1 = 2.02, 4.62
    F.box(a0, a1, z + 0.62, z + 0.65, -0.64, -0.13, "door_wood", r=0.004)
    F.box(a0, a1, z + 0.90, z + 0.925, -0.94, -0.64, "door_wood", r=0.004)
    for a in (a0 + 0.12, (a0 + a1) / 2, a1 - 0.12):
        F.box(a - 0.025, a + 0.025, z + 0.0008, z + 0.6198, -0.60, -0.55, "door_wood", r=0.003)
        F.box(a - 0.025, a + 0.025, z + 0.0008, z + 0.8998, -0.90, -0.85, "door_wood", r=0.003)
    for zz, d in ((0.6503, -0.385), (0.9253, -0.79)):
        a = a0 + 0.06
        while a < a1 - 0.36:
            R = float(r.uniform(0.09, 0.165 if d > -0.5 else 0.115))
            m = str(r.choice(["cheese_rind", "cheese_rind", "cheese_red", "cheese_grey"]))
            top = z + zz
            for k in range(int(r.integers(1, 4 if R > 0.12 else 3))):
                h = float(r.uniform(0.060, 0.105))
                c = F.P(a + R + float(r.normal(0, 0.004)), top, d + float(r.normal(0, 0.010)))
                cut = float(r.uniform(0.6, 1.7)) if r.random() < 0.45 else 0.0
                t0 = float(r.uniform(math.pi * 1.15, math.pi * 1.5)) + cut                      # the cut looks at the street
                prof = [(0.0, 0.0), (R - 0.010, 0.0), (R, 0.012), (R + 0.003, h / 2), (R, h - 0.012), (R - 0.010, h), (0.0, h)]
                b.rev(prof, m, 28, c=tuple(c), a0=t0, a1=t0 + 2 * math.pi - cut, tint=float(r.normal(0, 1)))
                if cut:
                    for t, s in ((t0, 1), (t0 - cut, -1)):
                        e = np.array([math.cos(t), math.sin(t), 0.0]) * (R - 0.004)
                        q = [c + (0, 0, 0.003), c + e + (0, 0, 0.003), c + e + (0, 0, h - 0.003), c + (0, 0, h - 0.003)]
                        b.quad(q if s > 0 else q[::-1], "cheese_cut", tint=float(r.normal(0, 1)))
                top += h + 0.001
            if r.random() < 0.7:
                F.box(a + R - 0.035, a + R + 0.035, z + zz + 0.0003, z + zz + 0.052, d + R + 0.020, d + R + 0.022, "sign_white", r=0.0004)
            a += 2 * R + float(r.uniform(0.02, 0.09))
    for k, zz in enumerate((0.9, 1.35, 1.8, 2.25)):           # shelves at the back: loaves below, jars and bottles above
        a = 0.45 + 0.34
        while a < 4.71 - 0.55:
            top, d = z + zz + 0.001, -2.4 + 0.155
            if k < 2:
                R, h = float(r.uniform(0.075, 0.125)), float(r.uniform(0.06, 0.12))
                m = str(r.choice(["cheese_rind", "cheese_grey", "cheese_rind", "cheese_red"]))
                b.rev([(0.0, 0.0), (R - 0.008, 0.0), (R, 0.010), (R, h - 0.010), (R - 0.008, h), (0.0, h)], m, 20, c=tuple(F.P(a + R, top, d)), tint=float(r.normal(0, 1)))
            elif k == 2 or r.random() < 0.5:                  # preserving jars in rows of a kind
                R, h = float(r.uniform(0.036, 0.046)), float(r.uniform(0.09, 0.13))
                m, lid = str(r.choice(["jar_amber", "jar_red", "jar_olive"])), str(r.choice(["cheese_red", "brass", "cheese_cut"]))
                for j in range(int(r.integers(2, 6))):
                    if a + 2 * R > 4.71 - 0.40:
                        break
                    c = tuple(F.P(a + R, top, d + float(r.normal(0, 0.012))))
                    b.rev([(0.0, 0.0), (R - 0.004, 0.0), (R, 0.006), (R, h - 0.016), (R - 0.007, h - 0.004), (R - 0.007, h + 0.0155)], m, 16, c=c)
                    b.rev([(R - 0.003, h - 0.001), (R - 0.003, h + 0.013), (R - 0.006, h + 0.016), (0.0, h + 0.016)], lid, 16, c=c)
                    a += 2 * R + 0.006
                a -= 2 * R
            else:                                             # bottles
                R, h = 0.037, float(r.uniform(0.29, 0.32))
                for j in range(int(r.integers(1, 5))):
                    if a + 2 * R > 4.71 - 0.40:
                        break
                    b.rev([(0.0, 0.0), (R, 0.0), (R, h * 0.60), (R * 0.75, h * 0.69), (0.0145, h * 0.78), (0.0145, h), (0.0, h)], "bottle_green", 16, c=tuple(F.P(a + R, top, d + float(r.normal(0, 0.012)))))
                    a += 2 * R + 0.012
                a -= 2 * R
            a += 2 * R + float(r.uniform(0.015, 0.10))
    b.obj("shop_cheese", coll)
    for i, a in enumerate((2.6, 4.1)):
        lamp(coll, f"cheese_light{i}", F.P(a, z + 2.25, -0.75), 22.0, 0.07)


plain("cheese_rind", (0.56, 0.36, 0.10), 0.55, noise=0.2, scale=16, wear=(0.42, 0.27, 0.10))
plain("cheese_red", (0.36, 0.045, 0.025), 0.35, noise=0.1, scale=12)
plain("cheese_grey", (0.38, 0.34, 0.27), 0.9, noise=0.35, scale=22, wear=(0.60, 0.56, 0.48))
plain("jar_amber", (0.34, 0.15, 0.025), 0.08)
plain("jar_red", (0.20, 0.018, 0.012), 0.08)
plain("jar_olive", (0.13, 0.13, 0.035), 0.08)
plain("bottle_green", (0.020, 0.038, 0.016), 0.06)
plain("cheese_cut", (0.74, 0.60, 0.30), 0.45, noise=0.06, scale=30)


def _plinth_lane(m):
    """Sandstone at the foot of the houses in the lane, brighter than the granite of the square; soil thrown up along the falling setts."""
    n = Nodes(m)
    q = bl.tex_files("acg/Granite005B_2K")
    c = n.mul(n.hsv(n.img(q["color"], n.uv(0.8)), s=0.45, v=n.ramp(n.noise(0.9, detail=5), 0.3, 0.7, 0.92, 1.22)), 1.0)
    c = n.mix(c, (1.0, 0.90, 0.74, 1.0), 1.0, "MULTIPLY")
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    foot = n.ramp(p.outputs[0], Q.LANE["x0"], Q.LANE["x1"], z_lane(Q.LANE["x0"]), z_lane(Q.LANE["x1"]))
    h = n.math("SUBTRACT", p.outputs[2], foot)
    g = n.noise(4.5, detail=8, rough=0.7)
    c = n.mix(c, n.mix(c, (0.40, 0.33, 0.25, 1.0), 1.0, "MULTIPLY"), n.ramp(n.math("ADD", h, n.ramp(g, 0.3, 0.7, -0.12, 0.12)), 0.24, 0.0, 0.0, 0.85))
    c = n.mix(c, (0.060, 0.072, 0.030, 1.0), n.math("MULTIPLY", n.ramp(n.math("ADD", h, n.ramp(g, 0.3, 0.7, -0.04, 0.04)), 0.05, 0.0), n.ramp(n.noise(1.3, detail=3), 0.45, 0.6, 0.0, 0.8)))
    a = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", n.math("ADD", p.outputs[0], p.outputs[1]), 6.0), 1: n.math("MULTIPLY", p.outputs[2], 0.8)}).outputs[0]
    c = n.mix(c, n.mix(c, (0.50, 0.46, 0.40, 1.0), 1.0, "MULTIPLY"), n.ramp(n.noise(1.0, a, 5, 0.65), 0.48, 0.72, 0.0, 0.6))
    n.bsdf(c, 0.72, 0.0, n.normal(q["normal"], n.uv(0.8), 0.6))


MATS["plinth_lane"] = _plinth_lane
for _k in ("ln1", "ln2", "ln3", "ls1", "ls2", "ls3"):
    FREE[_k]["plinth"] = "plinth_lane"


def lantern(b, F, a, z):
    """Old gas lantern on a bracket, turned to electric light; switched off by day."""
    F.box(a - 0.05, a + 0.05, z - 0.02, z + 0.26, 0.001, 0.016, "cast_iron", r=0.004)
    b.tube([F.P(a, z + 0.20, 0.014), F.P(a, z + 0.29, 0.10), F.P(a, z + 0.31, 0.24), F.P(a, z + 0.27, 0.34), F.P(a, z + 0.20, 0.36)], 0.010, "cast_iron", 10)
    b.tube([F.P(a, z + 0.02, 0.014), F.P(a, z + 0.10, 0.12), F.P(a, z + 0.28, 0.20)], 0.007, "cast_iron", 8)
    c = F.P(a, z - 0.24, 0.36)
    b.rev([(0.0, 0.0), (0.030, 0.0), (0.075, 0.030), (0.078, 0.040), (0.0, 0.042)], "cast_iron", 12, c=tuple(c))
    b.rev([(0.074, 0.043), (0.115, 0.300)], "milk_glass", 6, c=tuple(c))
    for i in range(6):
        t = 2 * math.pi * i / 6
        d = np.array([math.cos(t), math.sin(t), 0.0])
        b.tube([c + d * 0.077 + (0, 0, 0.040), c + d * 0.119 + (0, 0, 0.304)], 0.0045, "cast_iron", 6)
    b.rev([(0.134, 0.300), (0.136, 0.312), (0.070, 0.375), (0.036, 0.385), (0.036, 0.410), (0.012, 0.425), (0.0, 0.440)], "cast_iron", 12, c=tuple(c))


plain("milk_glass", (0.62, 0.62, 0.58), 0.22, noise=0.06, scale=9)


def lane(coll):
    X0, X1, YS, YN = 8.6, 29.968, Q.LANE["y0"] - IN, Q.LANE["y1"] + IN
    drop(coll, "house_ne2")
    # corner house: narrow front to the street, its long side to the lane
    b = MB(711)
    r = np.random.default_rng(711)
    photo_house(b, (X0, YN + 4.148), (-1.0, 0, 0), "ln0", L.Z1, r, depth=10.0, side=(0, 2), rooftop="roof_pan", pitch=46, dormers=0, shop="PAPIERWAREN", style="shutter_blue", door=None, flush=True, zfoot=0.0)
    b.obj("house_ln0", coll)
    b, F, H, r = front(coll, "ln1", "ln1", (X0 + 0.002, YN - 0.002), (0, -1.0, 0), z_lane(18.58), 0.0, 712)
    F.quad(9.966, 10.51, 0.0, H - 0.66, -0.001, "pl_r_white%d" % int(z_lane(18.58) * 100))                      # up to the next house, under the rear eaves
    F.box(9.966, 10.51, 0.0, z_lane(19.1) + 0.50, 0.0005, 0.028, "plinth_lane", r=0.006)
    T.cable(F, [(0.35, 3.62), (5.1, 3.60), (9.6, 3.66)], r)
    lantern(b, F, 5.10, 3.30)
    b.obj("house_ln1", coll)
    for key, x, w, seed, kw in (("ln2", 19.12, 5.16, 713, dict(shop="KÄSELADEN", style="frame_brown", rooftop="roof_clay", dormers=2, depth=9.2)), ("ln3", 24.30, 5.665, 714, dict(rooftop="roof_pan", dormers=1, depth=9.45, side=(0, 2), pitch=42))):
        b = MB(seed)
        F, _ = photo_house(b, (x, YN), (0, -1.0, 0), key, z_lane(x + w), np.random.default_rng(seed), door=None, flush=True, zfoot=0.1, **kw)
        rf = np.random.default_rng(seed + 50)
        for a, z, q in ((1.30, 4.05, 1.08), (3.80, 4.05, 1.08), (1.30, 6.20, 1.0)) if key == "ln2" else ((1.05, 4.05, 0.98), (4.65, 4.05, 0.98)):
            T.flowerbox(F, a, z_lane(x + w) + z, q * 0.86, rf)
        b.obj("house_" + key, coll)
    cheese(coll, (19.12, YN), z_lane(19.12 + 5.16) + 0.02)
    b, F, H, r = front(coll, "ln3e", "ln3e", (X1, YN + 0.001), (1.0, 0, 0), Q.Z_LANE, -0.2, 715)
    balcony(b, F, 4.70, Q.Z_LANE + 5.90, 2.3, r)
    pipe(F, 9.2, 2.55, H, arms=True)
    b.obj("house_ln3e", coll)
    # south side: rear of the bookshop under its own eaves
    b, F, H, r = front(coll, "ls1", "ls1", (14.51, YS), (0, 1.0, 0), z_lane(14.51), 0.0, 716)
    y0 = L.Y_N + 10.5
    y0 += 0.03
    F.b.quad([(X0 + 0.004, y0, H), (14.51, y0, H), (14.51, YS, H), (X0 + 0.004, YS, H)], "zinc")
    m = "pl_r_cream15"
    MATS.setdefault(m, T._render((0.555, 0.495, 0.385), L.Z1))
    G = Face(b, (X0 + 0.004, YS, 0.0), (-1.0, 0, 0))
    G.quad(0.0, YS - y0, -0.2, H, 0.0, m)
    pipe(G, YS - y0 - 0.02, L.Z1, H - 0.3, arms=True)
    b.quad([(14.51, y0, -0.1), (14.51, YS, -0.1), (14.51, YS, H), (14.51, y0, H)], m)
    b.obj("house_ls1", coll)
    # workshop with a lean-to roof against the rear wall of the green house
    b, F, H, r = front(coll, "ls2", "ls2", (19.47, YS), (0, 1.0, 0), z_lane(19.47), 0.0, 717)
    d = YS - (L.Y_N + 9.02)
    u = np.linspace(0.004, 4.86, 15)
    V = np.array([[F.P(a, H + 0.05 + (0.36 - t * (d + 0.36)) * -0.42 + 0.006 * math.sin(3 * a + 7 * t), 0.36 - t * (d + 0.36)) for t in np.linspace(0, 1, 8)] for a in u])
    b.sheet(V, "rooftile", np.stack(np.meshgrid(u, np.linspace(0, (d + 0.36) * 1.085, 8), indexing="ij"), -1), uvoff=False)
    b.quad([F.P(0, H - 0.02, 0.0), F.P(4.86, H - 0.02, 0.0), F.P(4.86, H - 0.12, 0.36), F.P(0, H - 0.12, 0.36)], "frame_brown")
    for a in (0.004, 4.856):
        b.quad([F.P(a, -0.1, 0), F.P(a, -0.1, -d), F.P(a, H + 0.42 * d, -d), F.P(a, H, 0)][::1 if a > 1 else -1], "pl_r_cream38")
    MATS.setdefault("pl_r_cream38", T._render((0.555, 0.495, 0.385), 0.38))
    T.letters(F, "WERKSTATT", 1.75, z_lane(19.47) + 3.08, 0.26, 0.004, "soot_letters", 0.0012, "Poppins-Medium.ttf")
    b.obj("house_ls2", coll)
    b = MB(718)
    F, _ = photo_house(b, (X1, YS), (0, 1.0, 0), "ls3", Q.Z_LANE, np.random.default_rng(718), depth=9.4, side=(2, 0), rooftop="roof_clay", pitch=43, dormers=3, door=None, flush=True, zfoot=0.1)
    lantern(b, F, 4.60, Q.Z_LANE + 3.35)
    for a in (1.25, 5.20):
        T.flowerbox(F, a, Q.Z_LANE + 4.15, 0.86, np.random.default_rng(int(a * 100)))
    b.obj("house_ls3", coll)
    b, F, H, r = front(coll, "ls3e", "ls3e", (X1 + 0.003, YS - 9.4), (1.0, 0, 0), Q.Z_LANE, -0.2, 719)
    balcony(b, F, 3.55, Q.Z_LANE + 6.10, 2.2, r)
    pipe(F, 9.15, 2.55, H, arms=True)
    G = Face(b, (X1 - 0.12, L.Y_N + 0.03, 0.0), (1.0, 0, 0))   # low wing between it and the library
    w, h = YS - 9.4 - L.Y_N - 0.05, 4.15
    G.wall(0, w, -0.2, h, [(0.42, 1.12, 2.85, 3.65)], "pl_r_white62", drips=[(0.4, 1.14, 2.83, 1.0, 0.6)])
    photo_window(G, ("zaw/g7", 0.42, 1.12, 2.85, 3.65, False, 0.5, 0), "pl_r_white62", deep=0.16)
    b.quad([G.P(-0.02, h - 0.03, 0.10), G.P(w, h - 0.03, 0.10), G.P(w, h + 0.55, -2.4), G.P(-0.02, h + 0.55, -2.4)], "zinc")
    b.quad([G.P(-0.02, h - 0.11, 0.10), G.P(w, h - 0.11, 0.10), G.P(w, h - 0.03, 0.10), G.P(-0.02, h - 0.03, 0.10)], "zinc")
    b.obj("house_ls3e", coll)


plain("roller_pale", (0.50, 0.495, 0.47), 0.5, noise=0.25, scale=2.4, tintk=0.08, wear=(0.34, 0.30, 0.24), rain=dict(porous=0.1, run=0.35))
plain("soot_letters", (0.10, 0.075, 0.055), 0.85, noise=0.3, scale=14, wear=(0.36, 0.34, 0.31))


# ------------------------------------------------------------------ the passage
def _tear(r, p, q, k=9):
    """Torn edge from p to q: broken line, finer and finer."""
    P = np.array([p, q], float)
    amp = 0.13 * np.linalg.norm(P[1] - P[0])
    for _ in range(4):
        m = (P[:-1] + P[1:]) / 2 + r.normal(0, amp / 2, (len(P) - 1, 2))
        P = np.insert(P, np.arange(1, len(P)), m, 0)
        amp *= 0.55
    return P


def bills(F, r, a0, a1):
    """Posters pasted over each other, corners torn off; flat on the wall. All of it is invented."""
    T_ = (("FLOHMARKT", "Sonntag 10 bis 16 Uhr", "am alten Speicher"), ("HERBSTFEST", "Musik und Tanz", "Freitag ab 19 Uhr"), ("WOCHENMARKT", "jeden Mittwoch", "in der Marktgasse"), ("LESUNG", "Geschichten vom Fluss", "Eintritt frei"))
    a, i = a0, int(r.integers(0, 4))
    while a < a1 - 0.4:
        w = 0.42 if r.random() < 0.7 else 0.594
        h = w * 1.414
        z = float(r.uniform(1.10, 1.26)) + (0.12 if w < 0.5 else 0.0)
        s = float(r.normal(0, 0.012))

        def place(P, d):
            return np.array([F.P(a + w * 0.5 + (x - 0.5) * w - (y - 0.5) * h * s, z + y * h + (x - 0.5) * w * s, d) for x, y in P])

        C = [np.array(c, float) for c in ((0, 0), (1, 0), (1, 1), (0, 1))]
        torn = {int(k): (float(r.uniform(0.08, 0.42)), float(r.uniform(0.05, 0.24))) for k in r.permutation(4)[:int(r.integers(0, 3))]}
        out = {}
        for grow in (1.0, 0.86):                              # print, and the white of the paper along the tear
            P = []
            for k in range(4):
                c, e0, e1 = C[k], C[k - 1] - C[k], C[(k + 1) % 4] - C[k]
                if k in torn:
                    u, v = torn[k] if k % 2 else torn[k][::-1]
                    P += list(np.clip(_tear(np.random.default_rng(i * 7 + k), c + e0 * u * grow, c + e1 * v * grow), 0, 1))
                else:
                    P.append(c)
                P += [c + e1 * t for t in (0.45, 0.5, 0.55)]
            out[grow] = np.vstack([[(0.5, 0.5)], np.array(P)])
        kind = i % 4
        for grow, m, d in ((0.86, "paper_torn", 0.0007 + 0.0009 * (i % 2)), (1.0, f"bill{kind}", 0.0011 + 0.0009 * (i % 2))):
            U = out[grow]
            k = len(U) - 1
            j = np.arange(k)
            F.b.raw(place(U, d), np.stack([np.zeros(k, int), 1 + j, 1 + (j + 1) % k], 1), m, U, np.tile(F.n, (len(U), 1)), float(r.normal(0, 1)), uvoff=False)
        for q, y, sz in zip(T_[kind], (0.335, 0.235, 0.165), (0.115, 0.050, 0.050)):
            T.letters(F, q, a + w / 2, z + h * y, w * sz * (9.0 / max(9, len(q)) if sz > 0.1 else 1.0), 0.0014 + 0.0009 * (i % 2), "print_ink", 0.0002, "Poppins-SemiBold.ttf" if sz > 0.1 else "Poppins-Medium.ttf")
        a += w + float(r.uniform(-0.05, 0.30))
        i += 1


def _bill(kind):
    """Print of a poster: paper gone yellow, one simple picture in the upper half, colours bleached, wrinkles from the paste."""
    paper = ((0.60, 0.56, 0.45), (0.58, 0.52, 0.40), (0.62, 0.60, 0.52), (0.55, 0.52, 0.45))[kind]
    inks = (((0.40, 0.13, 0.06), (0.52, 0.36, 0.10)), ((0.46, 0.20, 0.05), (0.16, 0.10, 0.07)), ((0.15, 0.24, 0.12), (0.50, 0.38, 0.12)), ((0.09, 0.16, 0.22), (0.42, 0.42, 0.36)))[kind]

    def build(m):
        n = Nodes(m)
        q = n.new("ShaderNodeSeparateXYZ", {0: n.uv(1.0)})
        x, y = q.outputs[0], n.math("MULTIPLY", q.outputs[1], 1.414)

        def disc(cx, cy, rad):
            d = n.math("SQRT", n.math("ADD", n.math("POWER", n.math("SUBTRACT", x, cx), 2.0), n.math("POWER", n.math("SUBTRACT", y, cy), 2.0)))
            return n.ramp(d, rad, rad - 0.006)

        def above(v, h):
            return n.ramp(v, h, h + 0.005)
        field = n.math("MULTIPLY", n.math("MULTIPLY", above(y, 0.64), above(n.math("SUBTRACT", 1.36, y), 0.0)), n.math("MULTIPLY", above(x, 0.06), above(n.math("SUBTRACT", 0.94, x), 0.0)))
        if kind == 0:                                         # rows of roofs
            a, c = field, n.math("MULTIPLY", field, above(n.math("SUBTRACT", n.math("ADD", 0.78, n.math("PINGPONG", n.math("MULTIPLY", x, 1.0), 0.147)), y), 0.0))
        elif kind == 1:                                       # low sun over a hill
            a, c = disc(0.52, 1.00, 0.26), n.math("MULTIPLY", field, above(n.math("SUBTRACT", n.math("ADD", 0.80, n.math("MULTIPLY", n.math("SINE", n.math("MULTIPLY", x, 4.6)), 0.09)), y), 0.0))
        elif kind == 2:                                       # stripes of a stall roof
            a, c = n.math("MULTIPLY", field, n.math("GREATER_THAN", n.math("FRACT", n.math("MULTIPLY", x, 5.68)), 0.5)), n.math("MULTIPLY", field, n.math("LESS_THAN", y, 0.72))
        else:                                                 # moon and water
            a, c = field, n.math("MULTIPLY", field, n.math("MAXIMUM", disc(0.66, 1.12, 0.11), n.math("MULTIPLY", n.math("LESS_THAN", y, 0.86), n.math("GREATER_THAN", n.math("FRACT", n.math("MULTIPLY", y, 26.0)), 0.62))))
        old = n.noise(5.0, detail=6, rough=0.65)
        col = n.mix(n.mix(paper, inks[0], a), inks[1], c)
        col = n.mix(col, paper, n.ramp(old, 0.35, 0.75, 0.10, 0.45))
        fold = n.noise(26.0, detail=4, rough=0.6)
        ridge = n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", n.noise(7.5, detail=3), 0.5)), 0.0, 0.014, 1.0, 0.0)        # creases where the paper came off the paste
        col = n.mix(col, (0.50, 0.47, 0.40, 1.0), n.math("MULTIPLY", ridge, 0.45))
        col = n.mix(col, (0.22, 0.19, 0.14, 1.0), n.math("MULTIPLY", n.ramp(n.noise(2.2, detail=7, rough=0.7), 0.50, 0.75), 0.45))        # water marks
        n.bsdf(col, 0.82, normal=n.bump(n.math("ADD", n.math("MULTIPLY", ridge, 0.8), n.math("MULTIPLY", fold, 0.5)), 0.0015, 0.8))
    return build


for _k in range(4):
    MATS[f"bill{_k}"] = _bill(_k)
plain("paper_torn", (0.60, 0.57, 0.50), 0.9, noise=0.1, scale=20)
plain("print_ink", (0.075, 0.065, 0.060), 0.8, noise=0.15, scale=20, wear=(0.42, 0.39, 0.32))


def passage(coll):
    P = Q.PASS
    yn, ys, top = P["y1"], P["y0"], P["h"]
    drop(coll, "house_se0")
    b = MB(411)
    a0, a1, a2 = 0.30, yn - ys, 3.54
    F, _ = photo_house(b, (L.X_NSIDE, yn), (-1.0, 0, 0), "se0", L.Z1, np.random.default_rng(273), side=(1, 0), depth=11.0, door=2, dormers=2, rooftop="roof_pan", arch=(a0, a1, top, a2))
    r = np.random.default_rng(720)
    t, n = F.u, F.n                                           # portal of dressed stone
    o = F.P(0, 0, 0.045)
    z = L.Z1 + 0.003
    for i, h in enumerate((0.42, 0.36, 0.38, 0.33, 0.37, 0.35, 0.36, 0.375)):
        zt = min(z + h - 0.006, top - 0.001)
        _face(b, o + 0.004 * t, t, n, a0 - 0.004, z, zt, "wall_old_a", r, 0.044, float(r.normal(0, 0.5)))
        w = 0.34 if i % 2 else 0.335
        _face(b, o + a1 * t, t, n, w, z, zt, "wall_old_a", r, 0.044, float(r.normal(0, 0.5)))
        for a, s in ((a0, 1), (a1, -1)):                      # the stones run round into the passage
            q = [F.P(a, z, 0.040), F.P(a, z, -0.32), F.P(a, zt, -0.32), F.P(a, zt, 0.040)]
            b.quad(q if s > 0 else q[::-1], "wall_old_a", None, float(r.normal(0, 0.5)))
        z += h
        if z > top - 0.05:
            break
    for a, s in ((a0, 1), (a1, -1)):                          # mortar under them, 3 mm set back: no gap over the setts
        q = [F.P(a - 0.003 * s, h, d) for h, d in ((L.Z1 - 0.025, -0.001), (L.Z1 - 0.025, -0.32), (L.Z1 + 0.0075, -0.32), (L.Z1 + 0.0075, -0.001))]
        b.quad(q if s > 0 else q[::-1], "soot_ceiling", uvoff=False)
    k = 9
    c = np.linspace(0.004, 3.536, k + 1)
    for i in range(k):                                        # flat arch: the key stone is higher
        _face(b, o + (c[i] + 0.003) * t, t, n, c[i + 1] - c[i] - 0.006, top + 0.002, top + (0.46 if i != k // 2 else 0.56), "wall_old_a", r, 0.044, float(r.normal(0, 0.5)))
    b.quad([F.P(a0, top, 0.040), F.P(a0, top, -0.32), F.P(a1, top, -0.32), F.P(a1, top, 0.040)], "wall_old_a")
    b.quad([F.P(a0, top, 0.040), F.P(a1, top, 0.040), F.P(a1, top, -0.32), F.P(a0, top, -0.32)], "wall_old_a")
    b.obj("house_se0", coll)

    b = MB(721)
    xa, xm, xb, e = L.X_NSIDE + 0.325, 13.52, P["x1"] - 0.015, 0.004
    yi = yn - 0.003                                           # the side wall of the house above stands in the plane itself
    N2, S = Face(b, (xm, yi, 0.0), (0, -1.0, 0)), Face(b, (xb, ys - e, 0.0), (0, 1.0, 0))
    # N1 runs from the portal to x = 13.52 (its wall is 0.3 m thick), N2 from there to the yard, S is the other side
    N1 = Face(b, (xa, yn - a0 + e, 0.0), (0, -1.0, 0))
    drips = lambda w: [(float(q), float(q + r.uniform(0.3, 1.4)), 2.9, float(r.uniform(0.6, 1.8)), float(r.uniform(0.2, 0.7))) for q in r.uniform(0, w - 1.4, int(w / 2.2))]     # noqa: E731
    w1, w2, ws = xm - xa, xb - xm, xb - xa
    d1, d2, d3 = ws - (24.0 - xa), 0.98, 2.12                 # steel door to the cellar in the south wall
    for G, x, w in ((N1, xa, w1), (N2, xm, w2)):              # these begin on the setts, which fall towards the yard
        z = z_pass(x) + 0.004
        G.wall(0, w, z, top, [], "pass_wall", drips=drips(w))
        b.quad([G.P(0, z, 0), G.P(w, z_pass(x + w) + 0.004, 0), G.P(w, z, 0), G.P(0, z, 0)], "pass_wall", [(0, z), (w, z_pass(x + w)), (w, z), (0, z)], uvoff=False)
    z = z_pass(xm) + 0.004
    b.quad([(xm, yi, z), (xm, yn - a0 + e, z), (xm, yn - a0 + e, top), (xm, yi, top)][::-1], "pass_wall")
    for q in ([(xm, yn + 0.012), (xb, yn + 0.012)], [(xb, ys - 0.012), (xa, ys - 0.012)]):                      # no light from outside under the walls' feet
        b.quad([(q[0][0], q[0][1], -0.20), (q[1][0], q[1][1], -0.20), (q[1][0], q[1][1], 0.10), (q[0][0], q[0][1], 0.10)], "soot_ceiling")
    zd = z_pass(24.0) + 0.02
    S.wall(0, ws, -0.05, top, [(d1, d1 + d2, zd, zd + d3)], "pass_wall", drips=drips(ws))
    S.reveal(d1, d1 + d2, zd, zd + d3, 0.09, "steel_paint")
    S.box(d1 + 0.002, d1 + d2 - 0.004, zd + 0.006, zd + d3 - 0.004, -0.085, -0.050, "steel_paint", r=0.003)
    b.tube([S.P(d1 + 0.12, zd + 1.0, -0.05), S.P(d1 + 0.12, zd + 1.0, -0.012), S.P(d1 + 0.24, zd + 1.0, -0.012)], 0.009, "inox", 8)
    # ceiling: planks on beams, then beams under plaster
    b.quad([(xa, ys - e, top), (xb, ys - e, top), (xb, yi, top), (xa, yi, top)][::-1], "soot_ceiling")
    x = xa + 0.35
    while x < xb - 0.2:
        y1 = yn - a0 + e if x < xm + 0.1 else yi - 0.001
        h, w = float(r.uniform(0.18, 0.22)), float(r.uniform(0.075, 0.095))
        b.abox(x - w, x + w, ys - e, y1, top - h, top - 0.0005, "beam_old", r=0.012, tint=float(r.uniform(-1, 1)))
        x += float(r.uniform(0.92, 1.08))
    # cables, a box, two lamps in cages over head height
    T.cable(N2, [(0.0, 2.62), (w2 - 0.1, 2.60)], r, 0.009, "galv")
    T.cable(N2, [(0.0, 2.68), (w2 - 0.1, 2.66)], r, 0.006)
    T.cable(S, [(0.2, 2.64), (ws - 0.1, 2.62)], r, 0.008, "black_plastic")
    # gas pipe on brackets, right through
    b.tube([S.P(0.15, 2.36, 0.055), S.P(ws - 0.12, 2.36, 0.055)], 0.021, "gas_yellow", 12)
    for a in np.arange(0.8, ws - 0.5, 1.9):
        S.box(a - 0.012, a + 0.012, 2.325, 2.40, 0.0005, 0.080, "cast_iron", r=0.002)
    for a in (4.2, 11.7, 17.3):
        b.tube([S.P(a - 0.03, 2.36, 0.055), S.P(a + 0.03, 2.36, 0.055)], 0.029, "gas_yellow", 12)
    bills(N1, r, 0.7, 4.0)
    bills(S, r, ws - 7.2, ws - 4.6)
    S.box(6.0, 6.36, 1.55, 2.05, 0.0005, 0.11, "galv", r=0.005)
    b.tube([S.P(6.18, 2.05, 0.03), S.P(6.18, 2.63, 0.02)], 0.009, "galv", 8)
    for i, (G, a) in enumerate(((N1, 2.9), (N2, 7.4))):
        c = G.P(a, 2.42, 0.0)
        R = np.stack([G.u, UP, G.n], 1)
        b.rev([(0.0001, 0.001), (0.118, 0.001), (0.118, 0.035), (0.104, 0.045), (0.100, 0.045)], "steel_paint", 24, c=c, R=R)
        b.rev([(0.098, 0.046), (0.094, 0.075), (0.070, 0.105), (0.035, 0.122), (0.0001, 0.126)], "bulkhead", 24, c=c, R=R)
        for q in (0.0, math.pi / 2):                          # cage
            b.tube([c + R @ np.array([math.cos(q) * v, math.sin(q) * v, h]) for v, h in ((-0.110, 0.03), (-0.102, 0.082), (-0.055, 0.128), (0.0, 0.138), (0.055, 0.128), (0.102, 0.082), (0.110, 0.03))], 0.0035, "steel_paint", 6)
        lamp(coll, f"passage_light{i}", G.P(a, 2.42, 0.26), 14.0)
    T.letters(S, "DURCHGANG FREIHALTEN", ws - 1.9, z_pass(10.5) + 1.72, 0.085, 0.0072, "enamel_white", 0.0008, "Poppins-Medium.ttf")
    S.box(ws - 2.62, ws - 1.18, z_pass(10.5) + 1.64, z_pass(10.5) + 1.82, 0.0005, 0.0070, "enamel", r=0.003)
    b.obj("passage_inside", coll)


# ------------------------------------------------------------------ walls of park and yard
def garden_walls(coll):
    for n, x0, x1, ya, yb, h in (("garden_wall1", 30.0, 30.24, 2.75, Q.LANE["y0"], 2.6), ("garden_wall2", 30.0, 30.24, -12.0, L.LOBBY["y0"] - 0.15, 2.6), ("garden_wall3", 30.0, 30.24, Q.LANE["y1"], 30.0, 2.6),
                                 ("gate_wall_w", 30.0, Q.GATE["x0"], -12.24, -12.0, 2.2), ("gate_wall_e", Q.GATE["x1"], 61.62, -12.24, -12.0, 2.2)):
        garden_wall(coll, n, x0, x1, ya, yb, h, 740 + sum(map(ord, n)) % 97)


def build(coll):
    lane(coll)
    passage(coll)
    garden_walls(coll)
