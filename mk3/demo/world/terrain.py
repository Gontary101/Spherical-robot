"""Ground of the quarter outside the square, from the numbers of quarter.py: park with gravel paths and brook, bridge, culvert, market lane,
passage, yard, zebra crossing. Every upper surface lies on the collision shape of the same name; lawn and houses are up to green.py, town.py."""
import math
import os

import numpy as np

import bl
import layout as L
import quarter as Q
from bl import MATS, MB, Nodes, pbr, plain, unit
from ground import DER, water  # noqa: F401

S = {s["name"]: s for s in Q.solids()}


# ------------------------------------------------------------------ materials
def _park(m):
    """Lawn soil, bare earth, gravel and the bed of the brook in one surface; park.png says what is where."""
    n = Nodes(m)
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    P = Q.PARK
    uv = n.new("ShaderNodeCombineXYZ", {0: n.ramp(p.outputs[0], P["x0"], P["x1"]), 1: n.ramp(p.outputs[1], P["y0"], P["y1"])})
    s = n.new("ShaderNodeSeparateColor", {0: n.img(os.path.join(DER, "park.png"), uv.outputs[0], True, "EXTEND")})
    fine = n.noise(17, detail=5, rough=0.7)
    path = n.ramp(n.math("ADD", s.outputs[0], n.ramp(fine, 0.3, 0.7, -0.35, 0.35)), 0.40, 0.62)
    bare = n.ramp(n.math("ADD", s.outputs[1], n.ramp(fine, 0.3, 0.7, -0.30, 0.30)), 0.30, 0.75)
    damp = s.outputs[2]
    g, leaf, mud, grav, peb = (bl.tex_files(k) for k in ("ph/grass_ground_2k", "ph/leafy_grass_2k", "ph/brown_mud_leaves_01_2k", "ph/gravel_floor_02_2k", "ph/ganges_river_pebbles_2k"))
    va, vb, vc, vd, ve = n.uv(2.5), n.uv(2.0, 0.4), n.uv(1.3, 0.9), n.uv(2.0, 1.2), n.uv(2.16, 0.2)
    patch = n.ramp(n.noise(0.55, detail=5, rough=0.6), 0.42, 0.58)
    c = n.mix(n.hsv(n.img(g["color"], va), s=1.05, v=0.85), n.hsv(n.img(leaf["color"], vb), h=0.505, s=0.9, v=0.70), patch)
    nn = n.normal(leaf["normal"], vb, 1.0)
    r = 0.92
    c = n.mix(c, n.hsv(n.img(mud["color"], vc), s=0.85, v=0.85), bare)
    # gravel: warm crushed stone, rolled in two lanes, coarser and mossy at the edges
    track = n.ramp(n.noise(0.8, detail=4), 0.35, 0.65, 0.88, 1.08)
    gr = n.mix(n.hsv(n.img(grav["color"], vd), s=0.9, v=1.0), (1.0, 0.86, 0.66), 1.0, "MULTIPLY")
    gr = n.mul(gr, track)
    gr = n.mix(gr, (0.10, 0.085, 0.055), n.ramp(n.noise(5.5, detail=7, rough=0.72), 0.48, 0.75, 0.0, 0.55))
    c = n.mix(c, gr, path)
    nn = n.mix(nn, n.normal(grav["normal"], vd, 0.8), path)
    # brook: pebbles under the water, dark mud on the wet slope
    low = n.math("SUBTRACT", p.outputs[2], n.math("MULTIPLY_ADD", n.math("SUBTRACT", p.outputs[1], P["y0"]), Q.BROOK["fall"], Q.BROOK["z"] + Q.BROOK["water"]))      # height over the water
    edge = n.math("ADD", low, n.ramp(n.noise(6.0, detail=5), 0.3, 0.7, -0.06, 0.06))
    c = n.mix(c, n.hsv(n.img(mud["color"], vc), s=0.8, v=0.42), n.ramp(edge, 0.34, 0.14))
    c = n.mix(c, n.hsv(n.img(peb["color"], ve), s=0.9, v=0.62), n.ramp(edge, 0.07, 0.01))
    nn = n.mix(nn, n.normal(peb["normal"], ve, 1.4), n.ramp(edge, 0.10, 0.0))
    c = n.mix(c, (0.035, 0.050, 0.014), n.math("MULTIPLY", n.ramp(damp, 0.45, 1.0), n.ramp(fine, 0.42, 0.62, 0.0, 0.45)))
    c, r, nn, sp = n.rain(c, r, nn, porous=0.7, spec=0.3)
    r = n.math("MULTIPLY", r, n.ramp(edge, 0.0, 0.16, 0.35, 1.0))
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


def _brook(m):
    """Clear shallow water, a little brown, rippled along its way; light reaches the bed."""
    n = Nodes(m)
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    q = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", p.outputs[0], 1.0), 1: n.math("MULTIPLY", p.outputs[1], 0.45)}).outputs[0]
    h = n.math("ADD", n.noise(7.0, q, 4, 0.55), n.math("MULTIPLY", n.noise(26.0, q, 3, 0.6), 0.25))
    nn = n.bump(h, 0.022, 0.55)
    f = n.new("ShaderNodeFresnel", {"IOR": 1.33, "Normal": nn}).outputs[0]
    clear = n.new("ShaderNodeBsdfRefraction", {"Color": (0.86, 0.86, 0.74, 1.0), "Roughness": 0.0, "IOR": 1.33, "Normal": nn}).outputs[0]
    gl = n.new("ShaderNodeBsdfGlossy", {"Color": (1, 1, 1, 1), "Roughness": 0.02, "Normal": nn}).outputs[0]
    s = n.new("ShaderNodeMixShader", {0: f, 1: clear, 2: gl}).outputs[0]
    lp = n.new("ShaderNodeLightPath")
    n.surface(n.new("ShaderNodeMixShader", {0: n.math("MAXIMUM", lp.outputs["Is Shadow Ray"], lp.outputs["Is Diffuse Ray"]), 1: s, 2: n.new("ShaderNodeBsdfTransparent", {"Color": (0.80, 0.80, 0.70, 1.0)}).outputs[0]}))


MATS["park_ground"] = _park
MATS["brook"] = _brook
pbr("plank", "ph/old_planks_02_2k", 2.0, val=0.95, sat=0.7, macro=0.12, tintk=0.22, nstr=1.0, spec=0.3, rain=dict(porous=0.85))
pbr("slab_old", "ph/brushed_concrete_2k", 2.0, val=0.80, sat=0.6, macro=0.12, dirt=0.5, nstr=1.0, tone=(1.0, 0.97, 0.90), rain=dict(porous=0.9))
pbr("yard_slab", "acg/Concrete036_2K", 2.4, val=0.78, sat=0.6, macro=0.16, tintk=0.10, dirt=0.65, nstr=1.0, tone=(1.0, 0.98, 0.93), rain=dict(porous=0.9))
pbr("yard_asphalt", "acg/Asphalt031_2K", 1.9, val=0.80, sat=0.5, macro=0.14, dirt=0.4, nstr=1.0, rain=dict(porous=0.55))


def _paint(m):
    """White of the crossing, some years old: gone to the grain of the asphalt where the tyres run and along ragged edges, there the road itself shows through."""
    n = Nodes(m)
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    x, y = p.outputs[0], p.outputs[1]
    fine, mid, slow = n.noise(210, detail=4), n.noise(9, detail=6, rough=0.7), n.noise(1.3, detail=4)
    c = (L.X_OPP + L.GUT_X) / 2
    side = n.math("ABSOLUTE", n.math("SUBTRACT", n.math("ABSOLUTE", n.math("SUBTRACT", x, c)), 1.70))                # 0 in the middle of a lane
    track = n.ramp(n.math("ADD", n.math("ABSOLUTE", n.math("SUBTRACT", side, 0.75)), n.ramp(slow, 0.3, 0.7, -0.08, 0.08)), 0.34, 0.06)
    u = n.math("SUBTRACT", x, L.X_OPP + 0.30 + 0.25)
    u = n.math("ABSOLUTE", n.math("SUBTRACT", u, n.math("ROUND", u)))                                               # from the middle of its stripe
    e = n.math("MINIMUM", n.math("SUBTRACT", 0.25, u), n.math("SUBTRACT", Q.ZEBRA["w"] / 2, n.math("ABSOLUTE", n.math("SUBTRACT", y, Q.ZEBRA["y"]))))
    w = n.math("ADD", n.math("MULTIPLY", n.ramp(fine, 0.3, 0.7), 0.55), n.math("MULTIPLY", n.ramp(mid, 0.3, 0.7), 0.85))
    w = n.math("ADD", n.math("ADD", w, n.math("MULTIPLY_ADD", track, 0.78, -0.50)), n.math("ADD", n.ramp(e, 0.0, 0.009, 0.55, 0.0), n.ramp(slow, 0.35, 0.65, -0.08, 0.10)))
    left = n.ramp(w, 0.62, 0.92, 1.0, 0.0)
    along = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", x, 24.0), 1: n.math("MULTIPLY", y, 0.7)}).outputs[0]
    dark = n.math("MULTIPLY", n.ramp(n.noise(1.0, along, 4, 0.6), 0.42, 0.66), n.math("MULTIPLY_ADD", track, 0.34, 0.07))       # rubber of the tyres, lengthwise
    k = n.math("MULTIPLY", n.ramp(mid, 0.2, 0.8, 1.04, 0.80), n.math("SUBTRACT", 1.0, dark))
    col = n.mix(n.mul((0.57, 0.56, 0.515, 1.0), k), (0.30, 0.275, 0.23, 1.0), n.ramp(slow, 0.45, 0.75, 0.0, 0.30))
    col, r, nn, sp = n.rain(col, n.ramp(fine, 0.3, 0.7, 0.50, 0.74), n.bump(n.math("ADD", fine, n.math("MULTIPLY", left, 0.8)), 0.0007, 0.7), porous=0.25, spec=0.4)
    s = n.bsdf(col, r, 0.0, nn, link=False, Specular_IOR_Level=sp)
    n.surface(n.new("ShaderNodeMixShader", {0: left, 1: n.new("ShaderNodeBsdfTransparent").outputs[0], 2: s}))


MATS["road_paint"] = _paint
plain("rubber_cover", (0.030, 0.030, 0.029), 0.62, 0.0, noise=0.25, scale=30, bump=0.0006, bscale=260, wear=(0.10, 0.095, 0.085), rain=dict(porous=0.2))
plain("cover_yellow", (0.62, 0.40, 0.035), 0.5, 0.0, noise=0.18, scale=26, wear=(0.20, 0.15, 0.06), rain=dict(porous=0.0))


# ------------------------------------------------------------------ helpers
def tops(s, u, v):
    """Points on the upper face of a box of quarter.py that may be pitched (about y) or rolled (about x): u along x, v along y, -1 .. 1."""
    R = bl.ry(s["pitch"]) if "pitch" in s else bl.rx(s.get("roll", 0.0))
    h = s["size"]
    return np.array(s["pos"]) + np.stack(np.broadcast_arrays(np.asarray(u) * h[0], np.asarray(v) * h[1], h[2]), -1) @ R.T


# ------------------------------------------------------------------ park
def park(coll):
    P, d = Q.PARK, 0.10
    X, Y = np.meshgrid(np.arange(P["x0"], P["x1"] + d / 2, d), np.arange(P["y0"], P["y1"] + d / 2, d), indexing="ij")
    b = MB(601)
    Z = Q.park_z(X, Y)
    G = np.stack([X, Y, Z], -1)
    b.sheet(G, "park_ground", np.stack([X, Y], -1), uvoff=False)
    b.obj("park_ground", coll)
    b = MB(602)                                               # water: level across, falling along the brook
    y = np.linspace(P["y0"] + 0.002, P["y1"] - 0.002, 211)
    c = np.stack([Q.brook_x(y), y], -1)
    t = unit(np.gradient(c, axis=0))
    q = np.linspace(-1.05, 1.05, 9)
    W = c[:, None] + q[None, :, None] * np.stack([t[:, 1], -t[:, 0]], -1)[:, None]
    W = np.concatenate([W, np.broadcast_to((Q.brook_z(y) + Q.BROOK["water"])[:, None, None], (*W.shape[:2], 1))], -1)
    b.sheet(W, "brook", W[..., :2], uvoff=False, flip=True)
    b.obj("brook_water", coll)
    bridge(coll)


def bridge(coll):
    r = np.random.default_rng(63)
    s, b = S["bridge"], MB(603)
    R = bl.ry(s["pitch"])
    c, h = np.array(s["pos"]), s["size"]
    n = 23                                                    # planks across the way, 8 mm apart
    w = 2 * h[0] / n
    for i in range(n):
        x = -h[0] + (i + 0.5) * w
        e = r.uniform(-0.012, 0.012, 2)
        b.box(c + R @ np.array([x, (e[0] - e[1]) / 2, h[2] - 0.0225]), (w / 2 - 0.004, h[1] - 0.012 + (e[0] + e[1]) / 2, 0.0225), "plank", r=0.004, R=R, tint=float(r.uniform(-1, 1)))
        for y in (-0.62, 0.62):
            b.rev([(0.0001, 0.0012), (0.004, 0.0009), (0.0055, 0.0001)], "cast_iron", 10, c=c + R @ np.array([x, y + r.uniform(-0.01, 0.01), h[2]]), R=R)
    for y in (-0.62, 0.0, 0.62):                              # beams from bank to bank
        b.box(c + R @ np.array([0, y, h[2] - 0.045 - 0.0905]), (h[0] - 0.05, 0.06, 0.09), "plank", r=0.004, R=R, tint=-1.0)
    b.obj("bridge", coll)
    s, b = S["culvert"], MB(604)
    R = bl.ry(s["pitch"])
    c, h = np.array(s["pos"]), s["size"]
    b.box(c - R @ np.array([0, 0, 0.04]), (h[0], h[1], h[2] + 0.04), "slab_old", r=0.012, R=R)
    b.obj("culvert", coll)


# ------------------------------------------------------------------ lane, passage, crossing
def cobbled(name, s, coll, seed):
    """Rows of setts across a plate of quarter.py; the crowns of the stones lie in its upper face."""
    r = np.random.default_rng(seed)
    b, u, k = MB(seed), 0.0, 0
    J = L.sett_scan()[1]
    ln, half = 2 * s["size"][0], s["size"][1]
    top = float(np.percentile(L.sett_relief(L.sett_uv(np.linspace(0, 3, 400)[:, None], np.linspace(0.2, 0.8, 7)[None], 3, 0.0)), 97))
    nz = np.array([math.sin(s.get("pitch", 0.0)), 0, math.cos(s.get("pitch", 0.0))])
    while u < ln - 0.02:
        k = int(r.choice([q for q in range(12) if q != k]))
        h = min(((J[(k + 1) % 12] + (1 if k == 11 else 0)) - J[k]) * L.SETT_TILE, ln - u)
        V, F = np.meshgrid(np.linspace(-1, 1, 161), np.linspace(0, 1, 8), indexing="ij")
        uv = L.sett_uv(V * half, 1 - F, k, float(r.uniform(0, 9)))
        P = tops(s, (u + F * h) / ln * 2 - 1, V) + np.minimum(L.sett_relief(uv) - top, 0.0)[..., None] * nz
        b.sheet(P, "setts", uv, tint=float(r.uniform(-1, 1)), uvoff=False, flip=True)
        u += h
    # sand in the joints, uneven and here and there washed out, so that no slit between two rows is open
    X, V = np.meshgrid(np.linspace(-1, 1, int(ln / 0.03)), np.linspace(-1, 1, int(2 * half / 0.03)), indexing="ij")
    P = tops(s, X, V)
    P = P + (L.sett_sand(P[..., 0], P[..., 1]) - L.sett_plane(P[..., 0], P[..., 1]) - 0.0015)[..., None] * nz
    b.sheet(P, "sett_sand", P[..., :2], uvoff=False, flip=P[1, 0, 0] < P[0, 0, 0])
    b.obj(name, coll)


def lanes(coll):
    cobbled("lane", S["lane"], coll, 611)
    cobbled("passage", S["passage"], coll, 612)
    b = MB(613)                                               # cable bridge: rubber halves with ribs, a yellow lid
    s = S["cable_bridge"]
    x, y0, y1, z = s["pos"][0], Q.PASS["y0"] + 0.004, Q.PASS["y1"] - 0.004, s["pos"][2] + s["size"][2]
    floor = lambda q: float(tops(S["passage"], (q - S["passage"]["pos"][0]) / S["passage"]["size"][0], 0.0)[2]) + 0.0004        # noqa: E731  lies on the crowns of the stones
    n = 4
    for i in range(n):
        a, c = y0 + (y1 - y0) * i / n + 0.002, y0 + (y1 - y0) * (i + 1) / n - 0.002
        b.abox(x - 0.15, x + 0.15, a, c, floor(x - 0.15), z - 0.0005, "rubber_cover", r=0.003, tint=0.0)
        b.abox(x - 0.115, x + 0.115, a + 0.01, c - 0.01, z - 0.004, z, "cover_yellow", r=0.0012)
        for q in ("cable_bridge_w", "cable_bridge_e"):
            P = tops(S[q], np.array([[-1, 1], [-1, 1]]), np.array([[a, a], [c, c]]) * 0)
            P[0, :, 1], P[1, :, 1] = a, c
            P[..., 2] = np.maximum(P[..., 2], floor(P[..., 0].min()))
            b.sheet(P, "rubber_cover")
            sg = -1 if q.endswith("w") else 1
            for j in range(5):                                # ribs against slipping, 1.5 mm
                f = (j + 0.7) / 5.6 * 2 - 1
                m = tops(S[q], f, 0.0)
                Rm = bl.ry(S[q]["pitch"])
                b.box((m[0], (a + c) / 2, m[2]), (0.004, (c - a) / 2 - 0.03, 0.0015), "rubber_cover", r=0.0006, R=Rm)
    b.obj("cable_bridge", coll)


RETURN = 0.10                                                # m, width of the stones that close the pavement beside the lowered kerbs


def crossing(coll):
    """Stripes on the carriageway, both kerbs lowered to 30 mm, slabs with a grid of studs for people who cannot see."""
    b = MB(621)
    ya, yb = Q.ZEBRA["y"] - Q.ZEBRA["w"] / 2, Q.ZEBRA["y"] + Q.ZEBRA["w"] / 2
    x, k = L.X_OPP + 0.30, 0
    while x + 0.5 < L.GUT_X:
        X, Y = np.meshgrid(np.linspace(x, x + 0.5, 3), np.linspace(ya, yb, 13), indexing="ij")
        b.sheet(np.stack([X, Y, np.full(X.shape, 0.0014)], -1), "road_paint", np.stack([X, Y], -1), uvoff=False)
        x += 1.0
    b.obj("zebra_stripes", coll)
    b = MB(622)
    for nm in ("zebra_e", "zebra_w"):
        s = S[nm]
        w = 2 * s["size"][0]
        n, m = 2, 9
        for i in range(n):
            for j in range(m):
                u0, u1 = -1 + 2 * i / n + 0.004 / w * 2, -1 + 2 * (i + 1) / n - 0.004 / w * 2
                v0, v1 = -1 + 2 * j / m + 0.0025 / s["size"][1], -1 + 2 * (j + 1) / m - 0.0025 / s["size"][1]
                c = (tops(s, u0, v0) + tops(s, u1, v1)) / 2
                Rm = bl.ry(s["pitch"])
                h = (np.linalg.norm(tops(s, u1, v0) - tops(s, u0, v0)) / 2, abs(v1 - v0) * s["size"][1] / 2, 0.03)
                b.box(c - Rm @ np.array([0, 0, 0.03]), h, "kerbstone", r=0.003, R=Rm, tint=float(b.r.uniform(-1, 1)))
        t = np.linspace(-0.988, 0.988, 60)                            # sand in the joints between them, 2.5 mm below the stones
        for j in range(1, m):
            d = 0.0023 / s["size"][1]
            P = np.array([[tops(s, u, -1 + 2 * j / m + q * d) - (0, 0, 0.0025 + 0.0004 * math.sin(41 * u + 7 * j)) for q in (-1, 0, 1)] for u in t])
            b.sheet(P, "sett_sand", P[..., :2], uvoff=False, flip=np.cross(P[1, 0] - P[0, 0], P[0, 1] - P[0, 0])[2] < 0)
        for j in range(m):
            v = np.linspace(-1 + 2 * j / m + 0.0026 / s["size"][1], -1 + 2 * (j + 1) / m - 0.0026 / s["size"][1], 12)
            P = np.array([[tops(s, q * 0.0066 / w, u) - (0, 0, 0.0025 + 0.0004 * math.sin(41 * u + 7 * j)) for q in (-1, 0, 1)] for u in v])
            b.sheet(P, "sett_sand", P[..., :2], uvoff=False, flip=np.cross(P[1, 0] - P[0, 0], P[0, 1] - P[0, 0])[2] < 0)
    s = S["zebra_gutter"]
    b.abox(L.GUT_X, L.X_KERB, ya, yb, -0.1, 0.0, "kerbstone", r=0.003)
    g = 0.002                                                # where the pavement stays up a stone lies along the slope, as deep as the pavement is there
    for x0, x1 in ((L.X_KERB, L.X_KERB + 0.8), (L.X_OPP - 0.8, L.X_OPP)):
        for y0, y1 in ((ya - g - RETURN, ya - g), (yb + g, yb + g + RETURN)):
            b.abox(x0, x1, y0, y1, -0.05, L.Z1, "kerbstone", r=0.005, tint=float(b.r.uniform(-1, 1)))
        y0, y1 = ya - g - RETURN - 0.003, yb + g + RETURN + 0.003
        e, sg = (x1, 1) if x0 == L.X_KERB else (x0, -1)       # the seam towards the paving that stays: filled up to 1.5 mm below the stones
        P = np.array([[(e + sg * d, y, L.Z1 - 0.0016 + 0.0006 * math.sin(37 * y + 90 * d) * math.sin(11 * y)) for d in ((-0.0036, -0.0016, 0.0002, 0.0018) if ya <= y <= yb else (0.0001, 0.0006, 0.0012, 0.0018))]
                      for y in np.r_[np.linspace(y0 + 0.003, ya - g, 8), np.linspace(ya, yb, 150), np.linspace(yb + g, y1 - 0.003, 8)]])
        b.sheet(P, "sett_sand", P[..., :2], uvoff=False, flip=sg > 0)
        b.quad([(x0, y0, -0.052), (x1, y0, -0.052), (x1, y1, -0.052), (x0, y1, -0.052)], "pit")           # dark ground in the joints
    b.obj("zebra_kerbs", coll)


def yard(coll):
    """Concrete slabs of 4 x 4 m with sealed joints, a strip of asphalt where trucks have worn them out."""
    b = MB(631)
    Y, z = Q.YARD, Q.Z_YARD
    nx, ny = 8, 9
    gx, gy = np.linspace(Y["x0"], Y["x1"], nx + 1), np.linspace(Y["y0"], Y["y1"] + 0.24, ny + 1)
    for i in range(nx):
        for j in range(ny):
            new = (3 <= i <= 4 and 3 <= j <= 7)
            X, V = np.meshgrid(np.linspace(gx[i] + 0.004, gx[i + 1] - 0.004, 5), np.linspace(gy[j] + 0.004, gy[j + 1] - 0.004, 5), indexing="ij")
            b.sheet(np.stack([X, V, np.full(X.shape, z)], -1), "yard_asphalt" if new else "yard_slab", tint=float(b.r.uniform(-1, 1)))
    b.obj("yard_ground", coll)
    b = MB(632)
    b.quad([(Y["x0"], Y["y0"], z - 0.012), (Y["x1"], Y["y0"], z - 0.012), (Y["x1"], Y["y1"] + 0.24, z - 0.012), (Y["x0"], Y["y1"] + 0.24, z - 0.012)], "bed")
    b.obj("yard_bed", coll)


def fence(coll):
    """Bar fence round park and yard: panels of 2.5 m, one mesh for all."""
    r = np.random.default_rng(64)
    b = MB(641)
    h, w = 1.80, 2.5
    b.abox(-0.03, 0.03, -0.03, 0.03, -0.35, h + 0.06, "cast_iron", r=0.004)
    for z in (0.16, h - 0.14):
        b.abox(0.032, w - 0.032, -0.02, 0.02, z - 0.02, z + 0.02, "cast_iron", r=0.003)
    for i in range(19):
        x = 0.032 + (w - 0.064) * (i + 0.5) / 19
        b.tube([(x, 0, 0.08), (x, 0, h)], 0.008, "cast_iron", 8)
    import bpy
    me = b.mesh("fence_panel")
    k = 0
    for (x0, y0, x1, y1) in ((61.9, -47.9, 61.9, 29.8), (30.3, 29.9, 61.8, 29.9)):
        ln = math.hypot(x1 - x0, y1 - y0)
        m = int(round(ln / w))
        a = math.atan2(y1 - y0, x1 - x0)
        for i in range(m):
            x, y = x0 + (x1 - x0) * i / m, y0 + (y1 - y0) * i / m
            z = float(Q.park_z(x, y)) if y > Q.PARK["y0"] else Q.Z_YARD
            if abs(x - Q.brook_x(29.9)) < 2.6 and y > 29:      # over the brook the fence stays on the banks' level
                z = Q.Z_YARD
            o = bpy.data.objects.new(f"fence_{k}", me)
            o.location, o.rotation_euler, o.scale = (x, y, z), (0, 0, a + r.normal(0, 0.002)), (ln / m / w, 1, 1)
            coll.objects.link(o)
            k += 1


def openings():
    """Where ground of the quarter takes the place of ground of the square: (x0, x1, y0, y1, names)."""
    ya, yb, g = Q.ZEBRA["y"] - Q.ZEBRA["w"] / 2, Q.ZEBRA["y"] + Q.ZEBRA["w"] / 2, 0.002
    k = g + RETURN + 0.003                                   # room for the stones along the slope
    paved = ("pavement_slabs", "pavement_bed", "pavement_far")
    return [(L.X_KERB - 0.01, L.X_KERB + 0.8 + g, ya - k, yb + k, ("kerb", "kerb_joints", "setts", *paved)), (L.X_OPP - 0.8 - g, L.X_OPP + 0.01, ya - k, yb + k, ("kerb_opposite", "kerb_joints", *paved)),
            (L.GUT_X - 0.0005, L.X_KERB, ya - g, yb + g, ("gutter",)),
            *((q["x0"] - g, q["x1"], q["y0"] - g, q["y1"] + g, paved) for q in (Q.LANE, Q.PASS))]


def open_ground(coll, only=None):
    """Cuts these places out of the meshes of ground.py, as quarter.cuts() does with the solids of the physics. only: one mesh (mend.py makes the setts again)."""
    import bmesh
    import bpy
    for x0, x1, y0, y1, names in openings():
        for n in names:
            o = bpy.data.objects.get(n)
            if o is None or only not in (None, n):
                continue
            m = bmesh.new()
            m.from_mesh(o.data)

            def hit():
                out = []
                for f in m.faces:
                    X, Y = [v.co.x for v in f.verts], [v.co.y for v in f.verts]
                    if max(X) > x0 + 1e-6 and min(X) < x1 - 1e-6 and max(Y) > y0 + 1e-6 and min(Y) < y1 - 1e-6:
                        out.append(f)
                return out
            for co, no in (((x0, 0, 0), (1, 0, 0)), ((x1, 0, 0), (1, 0, 0)), ((0, y0, 0), (0, 1, 0)), ((0, y1, 0), (0, 1, 0))):
                F = hit()
                if F:
                    bmesh.ops.bisect_plane(m, geom=F + list({e for f in F for e in f.edges}) + list({v for f in F for v in f.verts}), dist=1e-6, plane_co=co, plane_no=no)
            F = [f for f in hit() if x0 < f.calc_center_median().x < x1 and y0 < f.calc_center_median().y < y1]
            if F:
                bmesh.ops.delete(m, geom=F, context="FACES")
                m.to_mesh(o.data)
                print(f"  terrain: {n} opened at x {x0:.1f} .. {x1:.1f}, y {y0:.1f} .. {y1:.1f}")
            m.free()


def build(coll):
    open_ground(coll)
    park(coll)
    lanes(coll)
    crossing(coll)
    yard(coll)
    fence(coll)
