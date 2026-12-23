"""Trees, planters, ivy, small plants. A tree is a skeleton (stem, limbs, branches, branchlets; one mesh) that carries shoots: small
meshes with real leaves (outline, holes and picture of scanned leaves), many shapes, each in the poses of its flutter. A shoot is an
instance, so a crown costs memory once and moves by its transforms alone (wind.py). Where a shoot stands follows from the light that
reaches it: inside the crown the wood is bare, outside it is dense, and every crown comes out different."""
import json
import math
import os

import bpy
import mathutils
import numpy as np

import bl
import layout as L
from bl import MATS, MB, Nodes, pbr, plain, unit
from ground import masonry
from wind import KA, KP

_L = None


def outlines(name):
    global _L
    if _L is None:
        _L = json.load(open(os.path.join(bl.ASSETS, "derived", "leaves.json")))
    return [np.array(p) for p in _L[name]["polys"]]


# ------------------------------------------------------------------ materials
def _leafmat(key, hue, sat, val, trans=0.50, rough=0.62, spec=0.25, vary=0.05, turn=None):
    """Leaf lying on the ground (litter.py): matt, a little shiny on the upper side only, paler below; about as much light goes through as
    comes back, yellower. `tint` is the shade of the single leaf; beyond 1.0 it has begun to turn (turn = its colour then)."""
    def build(m):
        n = Nodes(m)
        f = bl.tex_files(key)
        t = n.attr("tint")
        tex = n.img(f["color"], n.uv(1.0))
        c = n.hsv(tex, h=n.math("MULTIPLY_ADD", t, vary, hue), s=n.math("MULTIPLY_ADD", t, 0.06, sat), v=n.math("MULTIPLY_ADD", t, 0.20, val))
        if turn:
            c = n.mix(c, n.mix(n.hsv(tex, s=0.0, v=1.9), turn, 1.0, "MULTIPLY"), n.ramp(t, 0.95, 1.35, 0.0, 0.85))
        back = n.new("ShaderNodeNewGeometry").outputs["Backfacing"]
        top = n.mix(c, n.hsv(c, s=0.72, v=1.22), back)
        a = n.bsdf(top, n.ramp(back, 0.0, 1.0, rough, 0.85), 0.0, None, False, Specular_IOR_Level=spec)
        b = n.new("ShaderNodeBsdfTranslucent", {"Color": n.hsv(c, h=0.488, s=1.12, v=1.65)})
        n.surface(n.new("ShaderNodeMixShader", {0: trans, 1: a, 2: b}))
    return build


def _living(key, hue=0.5, sat=1.0, val=1.0, trans=0.45, rough=0.55, spec=0.30, under=(0.85, 1.08), turn=(0.55, 0.36, 0.045), start=1.0, normal=0.6, spread=1.0, pale=0.0):
    """Leaf on the plant. Shade = the leaf's own `tint` + the shoot's `shade` (attribute of the instance). High shades have begun to turn: first
    between the veins and from the rim (`rim`: 1 at the edge of the blade), the oldest get a dry brown rim. The upper side has the wax and
    the relief of the scan, the lower one is paler and matt; what goes through is yellower than what comes back."""
    def build(m):
        n = Nodes(m)
        f = bl.tex_files(key)
        t = n.math("ADD", n.math("MULTIPLY", n.attr("tint"), 0.62), n.new("ShaderNodeAttribute", attribute_name="shade", attribute_type="INSTANCER").outputs["Fac"])
        tex = n.img(f["color"], n.uv(1.0))
        c = n.hsv(tex, h=n.math("MULTIPLY_ADD", t, -0.012 * spread, hue), s=n.math("MULTIPLY_ADD", t, 0.02, sat), v=n.math("MULTIPLY_ADD", t, 0.16 * val * spread, val))
        rim = n.attr("rim")
        if pale:                                              # thin rim, lighter and greyer
            c = n.mix(c, n.hsv(c, s=0.62, v=1.9), n.math("MULTIPLY", n.math("POWER", rim, 2.0), pale))
        spots = n.ramp(n.noise(26, n.uv(1.0), 4, 0.65), 0.3, 0.7, -0.45, 0.45)
        k = n.math("ADD", n.math("ADD", t, spots), n.math("MULTIPLY", rim, 0.35))
        grey = n.new("ShaderNodeRGBToBW", {0: tex})
        k1 = n.ramp(k, start, start + 0.55, 0.0, 0.92)
        c = n.mix(c, n.mul((*turn, 1.0), n.math("MULTIPLY_ADD", grey, 1.6, 0.42)), k1)
        dry = n.ramp(k, start + 0.62, start + 0.80)
        c = n.mix(c, (0.115, 0.058, 0.022), dry)
        back = n.new("ShaderNodeNewGeometry").outputs["Backfacing"]
        top = n.mix(c, n.hsv(c, s=under[0], v=under[1]), back)
        nn = n.normal(f["normal"], n.uv(1.0), normal) if normal else None
        a = n.bsdf(top, n.ramp(back, 0.0, 1.0, rough, 0.80), 0.0, nn, False, Specular_IOR_Level=spec)
        b = n.new("ShaderNodeBsdfTranslucent", {"Color": n.hsv(c, h=0.486, s=1.15, v=1.55)})
        n.surface(n.new("ShaderNodeMixShader", {0: n.math("MULTIPLY_ADD", dry, -0.8 * trans, trans), 1: a, 2: b}))
    return build


MATS["leaf_tree"] = _leafmat("acg/LeafSet024_2K", 0.490, 0.86, 0.58, turn=(0.62, 0.42, 0.07))
MATS["leaf_tree_a"] = _living("acg/LeafSet024_2K", 0.494, 0.84, 0.50, spread=1.6)
MATS["leaf_tree_b"] = _living("acg/LeafSet014_2K", 0.496, 0.95, 0.30, normal=0.0)
MATS["leaf_tree_c"] = _living("acg/LeafSet023_2K", 0.505, 0.90, 0.30, normal=0.0, spec=0.22)
MATS["leaf_tree_d"] = _living("acg/LeafSet021_2K", 0.515, 0.95, 0.62, normal=0.0, start=0.9)


def _bark(m):
    """Bark of the scan, thinner and smoother on young wood (`tint`: 0 stem .. 1 branchlet); algae and moss where the sun never dries it."""
    n = Nodes(m)
    f = bl.tex_files("acg/Bark012_2K")
    young = n.attr("tint")
    v = n.uv(0.62)
    c = n.hsv(n.img(f["color"], v), 0.495, 0.62, 0.62)
    c = n.mix(c, (0.082, 0.062, 0.046), n.ramp(young, 0.15, 0.8, 0.0, 0.85))
    L_ = n.ramp(n.noise(3.2, detail=5, rough=0.62), 0.35, 0.65, 0.78, 1.20)
    c = n.mul(c, L_)
    g = n.new("ShaderNodeNewGeometry")
    a = math.radians(L.SUN["az"])
    lit = n.new("ShaderNodeVectorMath", {0: g.outputs["Normal"], 1: (math.cos(a), math.sin(a), 0.0)}, operation="DOT_PRODUCT").outputs["Value"]
    up = n.new("ShaderNodeSeparateXYZ", {0: g.outputs["Normal"]}).outputs[2]
    damp = n.math("ADD", n.math("ADD", n.math("MULTIPLY", lit, -0.55), n.math("MULTIPLY", up, 0.45)), n.ramp(n.noise(7.5, detail=7, rough=0.68), 0.25, 0.75, -0.55, 0.55))
    algae = n.ramp(damp, 0.12, 0.60, 0.0, 0.62)
    c = n.mix(c, (0.075, 0.090, 0.026), algae)
    lichen = n.math("MULTIPLY", n.ramp(n.noise(34, detail=3, rough=0.6), 0.62, 0.66), n.ramp(n.noise(4.1, detail=2), 0.48, 0.62, 0.0, 0.75))
    c = n.mix(c, (0.30, 0.31, 0.23), n.math("MULTIPLY", lichen, n.ramp(young, 0.3, 0.8, 1.0, 0.25)))
    h = n.img(f["disp"], v, True) if "disp" in f else n.noise(90)
    nn = n.bump(n.math("MULTIPLY", h, n.ramp(young, 0.1, 0.8, 1.0, 0.15)), 0.0035, 0.9)
    r, sp = 0.88, 0.3
    if hasattr(n, "rain"):
        c, r, nn, sp = n.rain(c, n.ramp(young, 0, 1, 0.92, 0.70), nn, porous=0.6, k=0.7, spec=0.3)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["bark"] = _bark
MATS["bark_shoot"] = lambda m: Nodes(m).bsdf((0.10, 0.055, 0.032), 0.6, Specular_IOR_Level=0.35)


def _corten(m):
    """Weathering steel some ten years old: dark brown-violet, lighter runs below the rim, a dark tide line at the foot where splashed rain
    dries last, rubbed bare to a warm sheen at rim and corners, earth on the rim."""
    n = Nodes(m)
    f = bl.tex_files("acg/Rust007_2K")
    p = n.objpos()
    sep = n.new("ShaderNodeSeparateXYZ", {0: p})
    z = sep.outputs[2]
    v = n.uv(0.62)
    g = n.new("ShaderNodeRGBToBW", {0: n.img(f["color"], v)})
    fine = n.ramp(g, 0.05, 0.34, 0.55, 1.50)
    big = n.noise(2.3, p, 5, 0.62)
    c = n.mix((0.130, 0.070, 0.053), (0.200, 0.104, 0.067), n.ramp(big, 0.36, 0.64))
    c = n.mix(c, (0.092, 0.057, 0.052), n.ramp(n.noise(7.0, p, 6, 0.7), 0.52, 0.70, 0.0, 0.8))
    st = n.new("ShaderNodeMapping", {"Vector": p, "Scale": (1.0, 1.0, 0.055)}).outputs[0]
    run = n.math("MULTIPLY", n.ramp(n.noise(30, st, 3, 0.6), 0.55, 0.72), n.ramp(n.noise(5, st, 2), 0.42, 0.62))
    run = n.math("MULTIPLY", run, n.ramp(n.math("ADD", z, n.ramp(n.noise(9, st, 2), 0.3, 0.7, -0.22, 0.22)), 0.04, 0.42))
    c = n.mix(c, (0.250, 0.125, 0.066), n.math("MULTIPLY", run, 0.55))
    lime = n.math("MULTIPLY", n.ramp(n.noise(22, st, 2, 0.5), 0.66, 0.74), n.ramp(n.noise(3.1, st, 1), 0.56, 0.66))
    c = n.mix(c, (0.26, 0.21, 0.17), n.math("MULTIPLY", lime, 0.30))
    c = n.mul(c, fine)
    edge = n.math("ADD", z, n.ramp(n.noise(11, p, 5, 0.65), 0.25, 0.75, -0.035, 0.035))
    c = n.mul(c, n.math("MINIMUM", n.ramp(edge, 0.045, 0.085, 0.42, 1.0), n.ramp(edge, 0.10, 0.16, 0.86, 1.0)))              # tide line and the damp zone below it
    c = n.mix(c, (0.105, 0.088, 0.068), n.math("MULTIPLY", n.ramp(edge, 0.0, 0.075, 1.0, 0.0), n.ramp(n.noise(28, p, 5, 0.7), 0.40, 0.62, 0.0, 0.65)))      # splashed dirt
    H = L.PLANTER["h"]
    rub = n.math("MULTIPLY", n.ramp(z, H - 0.035, H - 0.004), n.ramp(n.noise(6.5, p, 4, 0.6), 0.40, 0.60))
    c = n.mix(c, (0.155, 0.086, 0.056), n.math("MULTIPLY", rub, 0.75))
    up = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["Normal"]}).outputs[2]
    earth = n.math("MULTIPLY", n.ramp(up, 0.6, 0.9), n.ramp(n.noise(13, p, 6, 0.72), 0.48, 0.60, 0.0, 0.85))
    c = n.mix(c, (0.040, 0.028, 0.020), earth)
    r = n.ramp(n.math("SUBTRACT", g, n.math("MULTIPLY", rub, 0.12)), 0.02, 0.30, 0.58, 0.90)
    nn = n.bump(n.math("ADD", g, n.math("MULTIPLY", n.noise(260, p, 3, 0.7), 0.35)), 0.0012, 0.55)
    c, r, nn, sp = n.rain(c, r, nn, porous=0.45, k=0.7, spec=0.32)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


def _soil_(m):
    """Potting earth with bark and grit after rain: near black and shining in the hollows, crumbs already dry on top."""
    n = Nodes(m)
    f = bl.tex_files("acg/Ground037_2K")
    v = n.uv(0.55)
    c = n.hsv(n.img(f["color"], v), 0.492, 0.62, 0.40)
    p = n.objpos()
    dry = n.ramp(n.noise(5.5, p, 6, 0.7), 0.52, 0.66)
    c = n.mix(n.mul(c, 0.50), n.mul(c, 1.05), dry)
    h = n.img(f["disp"], v, True) if "disp" in f else n.noise(60, p)
    nn = n.bump(n.math("ADD", h, n.math("MULTIPLY", n.noise(150, p, 4, 0.7), 0.35)), 0.010, 1.0)
    c, r, nn, sp = n.rain(c, n.ramp(dry, 0, 1, 0.80, 0.98), nn, porous=1.0, spec=0.18)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["corten"], MATS["soil"] = _corten, _soil_
pbr("lawn", "acg/Ground037_2K", 1.9, val=0.80, sat=1.05, macro=0.15, nstr=1.2)

# scan, blade length (m), petiole (share of the blade), where the stalk is in the picture, number of leaves on a shoot, material, droop, fold
SPECIES = dict(
    a=dict(src="LeafSet024", size=0.056, stalk=0.13, base="down", mat="leaf_tree_a", droop=0.30, fold=0.22, cut=0.0),
    b=dict(src="LeafSet014", size=0.082, stalk=0.12, base="down", mat="leaf_tree_b", droop=0.35, fold=0.20, cut=0.12),
    c=dict(src="LeafSet023", size=0.088, stalk=0.40, base="left", mat="leaf_tree_c", droop=0.75, fold=0.18, cut=0.20),
    d=dict(src="LeafSet021", size=0.095, stalk=0.60, base="down", mat="leaf_tree_d", droop=0.55, fold=0.14, cut=0.45))


# ------------------------------------------------------------------ leaves and shoots
_BL = {}


def blade(src, base, cut, fine):
    """Every leaf of a scan as triangles inside its true outline: x across, y from the foot of the blade to its tip (length 1), distance to
    the rim, uv. cut: share of the outline's length at the foot that is stalk (the shoot gets a round one instead)."""
    key = src, base, fine
    if key in _BL:
        return _BL[key]
    out = []
    for p in outlines(src):
        q = p[:, ::-1] * (1, 1) if base == "left" else p.copy()                 # v along the leaf
        asp = _L[src]["aspect"]
        w = np.stack([q[:, 0] * (asp if base == "left" else 1.0), q[:, 1] * (1.0 if base == "left" else asp)], 1)
        y0, y1 = w[:, 1].min(), w[:, 1].max()
        foot = y0 + cut * (y1 - y0)
        ln = y1 - foot
        e = w[np.argsort(np.abs(w[:, 1] - max(foot, y0 + 0.04 * (y1 - y0))))[:2], 0].mean()
        tip = w[np.argmax(w[:, 1])]
        P = np.stack([w[:, 0] - e, w[:, 1] - foot], 1) / ln
        a = math.atan2(tip[0] - e, ln)                                              # tip straight ahead
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        P = P @ R.T
        keep = P[:, 1] > -0.02
        keep |= np.roll(keep, 1) | np.roll(keep, -1)
        P, uv = P[keep], p[keep]
        P[:, 1] = np.maximum(P[:, 1], -0.01)
        step = 0.20 if fine else 0.34
        if not fine:                                          # fewer corners for trees far away
            idx = np.unique(np.linspace(0, len(P) - 1, 14).astype(int))
            idx = np.unique(np.concatenate([idx, [int(np.argmax(P[:, 1])), int(np.argmin(P[:, 1]))]]))
            P, uv = P[idx], uv[idx]
        n = len(P)
        g = np.array([(x, y) for y in np.arange(0.05, 1.0, step) for x in np.arange(-0.6, 0.61, step)] + [(0.0, y) for y in np.arange(0.05, 0.99, step / 1.6)])
        A = np.column_stack([P, np.ones(n)])
        M = np.linalg.lstsq(A, uv, rcond=None)[0]                                    # back to the picture
        d = np.linalg.norm(g[:, None] - P[None], axis=2).min(1)
        g = g[d > step * 0.30]
        V = [mathutils.Vector(map(float, v)) for v in np.vstack([P, g])]
        r = mathutils.geometry.delaunay_2d_cdt(V, [(i, (i + 1) % n) for i in range(n)], [], 1, 1e-5)
        W = np.array([v[:] for v in r[0]])
        T = np.array([f[::-1] if (W[f[1]] - W[f[0]])[0] * (W[f[2]] - W[f[0]])[1] - (W[f[1]] - W[f[0]])[1] * (W[f[2]] - W[f[0]])[0] < 0 else f for f in (np.array(q) for q in r[2]) if len(f) == 3])
        rim = np.array([1.0 if any(k < n for k in o) else 0.0 for o in r[3]])
        used = np.unique(T)
        lut = np.zeros(len(W), int)
        lut[used] = np.arange(len(used))
        W, T, rim = W[used], lut[T], rim[used]
        out.append((W[:, 0], W[:, 1], rim, np.column_stack([W, np.ones(len(W))]) @ M, T))
    _BL[key] = out
    return out


def rot(a, w):
    """Rotation matrices about axes a (.., 3) by angles w (..)."""
    a = np.asarray(a, float)
    w = np.asarray(w, float)
    K = np.zeros(a.shape[:-1] + (3, 3))
    K[..., 0, 1], K[..., 0, 2], K[..., 1, 0], K[..., 1, 2], K[..., 2, 0], K[..., 2, 1] = -a[..., 2], a[..., 1], a[..., 2], -a[..., 0], -a[..., 1], a[..., 0]
    return np.eye(3) + np.sin(w)[..., None, None] * K + (1 - np.cos(w))[..., None, None] * (K @ K)


def quat(R):
    """Rotation matrices (n, 3, 3) -> quaternions w x y z."""
    m = R
    t = np.stack([1 + m[:, 0, 0] + m[:, 1, 1] + m[:, 2, 2], 1 + m[:, 0, 0] - m[:, 1, 1] - m[:, 2, 2], 1 - m[:, 0, 0] + m[:, 1, 1] - m[:, 2, 2], 1 - m[:, 0, 0] - m[:, 1, 1] + m[:, 2, 2]], 1)
    k = t.argmax(1)
    q = np.empty((len(m), 4))
    a = lambda i, j: m[:, i, j]                                # noqa: E731
    C = [np.stack([t[:, 0], a(2, 1) - a(1, 2), a(0, 2) - a(2, 0), a(1, 0) - a(0, 1)], 1), np.stack([a(2, 1) - a(1, 2), t[:, 1], a(0, 1) + a(1, 0), a(0, 2) + a(2, 0)], 1),
         np.stack([a(0, 2) - a(2, 0), a(0, 1) + a(1, 0), t[:, 2], a(1, 2) + a(2, 1)], 1), np.stack([a(1, 0) - a(0, 1), a(0, 2) + a(2, 0), a(1, 2) + a(2, 1), t[:, 3]], 1)]
    for i in range(4):
        q[k == i] = C[i][k == i]
    return q / np.linalg.norm(q, axis=1, keepdims=True)


def shoots(kind, n=14, leaves=(5, 9), span=(0.12, 0.20), fine=True, side=0, seed=0):
    """Library of shoots of a species: collection with n shapes x (1 + KA * KP) poses. A shoot grows along +x with its upper side at +z, leaves
    in two rows, each hanging on its stalk; in a pose every blade is turned about its stalk by its own share of the flutter."""
    sp = SPECIES[kind]
    B = blade(sp["src"], sp["base"], sp["cut"], fine)
    coll = bpy.data.collections.new("shoots_" + kind + ("" if fine else "_far"))
    coll.use_fake_user = True
    r = np.random.default_rng(700 + seed + ord(kind))
    lens = np.linspace(span[0], span[1], n)
    for v in range(n):
        ln = float(lens[v])
        axes = [(np.zeros(3), np.array([1.0, 0, 0]), ln)]
        for j in range(side):                                 # branched shoots for the big trees
            s = 0.18 + 0.55 * (j + r.uniform(0, 0.8)) / side
            sg = 1 if j % 2 else -1
            axes.append((np.array([s * ln, 0, 0]), unit([0.72, 0.70 * sg, r.uniform(-0.1, 0.2)]), ln * r.uniform(0.45, 0.7)))
        LV, tubes = [], []
        for a0, ad, al in axes:
            m = 5
            P = [a0]
            d = ad.copy()
            for i in range(m):
                d = unit(d + r.normal(0, 0.07, 3) + np.array([0, 0, 0.03]))
                P.append(P[-1] + d * al / m)
            P = np.array(P)
            tubes.append(P)
            k = max(2, int(round(np.interp(al, span, leaves))))
            S = np.concatenate([(np.arange(k - 1) + r.uniform(0.35, 0.65, k - 1)) / (k - 1) * 0.94 + 0.02, [1.0]])
            for i, s in enumerate(S):
                p = np.array([np.interp(s * m, np.arange(m + 1), P[:, c]) for c in range(3)])
                sg = 1 if i % 2 else -1
                an = r.normal(0.95, 0.16) * sg if i < k - 1 else r.normal(0, 0.3)      # angle of the stalk to the shoot; the last leaf goes on ahead
                fwd = unit(np.array([math.cos(an) * ad[0] - math.sin(an) * ad[1], math.sin(an) * ad[0] + math.cos(an) * ad[1], r.normal(0.12, 0.18)]))
                LV.append((p, fwd, sp["size"] * float(np.clip(r.normal(0.90, 0.20), 0.42, 1.12)) * (0.70 if s < 0.15 else 0.72 if i == k - 1 else 1.0 if s < 0.7 else 0.85)))
        nl = len(LV)
        pick = r.integers(0, len(B), nl)
        tint = np.clip(r.normal(0, 0.55, nl), -1.3, 1.5)
        tint[r.random(nl) < 0.05] += 0.9                       # single leaves turn before their neighbours
        droop = np.clip(r.normal(sp["droop"], 0.22, nl), -0.25, 1.3)
        fold = np.clip(r.normal(sp["fold"], 0.10, nl), 0.0, 0.6)
        curl = np.clip(r.normal(0.12, 0.13, nl), -0.12, 0.55)
        bank = r.normal(0, 0.28, nl)
        wave = r.uniform(0, 0.025, nl)
        ph, har = r.uniform(0, 2 * math.pi, nl), r.choice([1, 1, 2], nl)
        amp = np.clip(r.lognormal(0, 0.45, nl), 0.3, 2.2)
        for pose in range(1 + KA * KP):
            A = 0.0 if pose == 0 else ((pose - 1) // KP + 1) / KA
            th = 2 * math.pi * ((pose - 1) % KP) / KP
            b = MB(seed)
            rims = []
            for P in tubes:
                rad = np.linspace(0.0014, 0.0007, len(P)) * (1.0 if fine else 1.5)
                k0 = b.n
                b.tube(P, rad, "bark_shoot", 4 if fine else 3, caps=False)
                rims.append(np.zeros(b.n - k0))
            for i, (p, fwd, size) in enumerate(LV):
                X, Y, rim, uv, T = B[pick[i]]
                w = A * amp[i] * math.sin(har[i] * th + ph[i])
                w2 = A * amp[i] * math.sin(har[i] * th + ph[i] + 1.3)
                q = p + fwd * size * sp["stalk"] + np.array([0, 0, -0.25 * droop[i] * sp["stalk"] * size])
                d = unit(fwd + np.array([0, 0, -math.tan(min(1.2, droop[i])) * 0.8]))
                d = rot(np.array([0, 0, 1.0]), 0.12 * w2) @ d
                sd = unit(np.cross(d, (0, 0, 1.0)))
                d = rot(sd, 0.22 * w2) @ d
                sd = rot(d, bank[i] + 0.42 * w) @ sd
                nn = np.cross(sd, d)
                Z = np.abs(X) * fold[i] - curl[i] * Y ** 2 + wave[i] * np.sin(9 * Y + ph[i]) * np.sign(X) * np.minimum(1, np.abs(X) * 4)
                V = q + size * (X[:, None] * sd + Y[:, None] * d + Z[:, None] * nn)
                k0 = b.n
                b.raw(V, T, sp["mat"], uv, None, float(tint[i]), uvoff=False)
                if fine:
                    b.tube(np.array([p, (p + q) / 2 + np.array([0, 0, 0.04 * size]), q + d * 0.02 * size]), 0.00055, "bark_shoot", 3, caps=False)
                rims += [rim, np.zeros(b.n - k0 - len(rim))]
            me = b.mesh(f"{coll.name}_{v:02d}_{pose:02d}")
            at = me.attributes.new("rim", "FLOAT", "POINT")
            at.data.foreach_set("value", np.concatenate(rims).astype(np.float32))
            coll.objects.link(bpy.data.objects.new(me.name, me))
    coll["shapes"], coll["poses"] = n, 1 + KA * KP
    coll["lens"] = [float(x) for x in lens]
    return coll


# ------------------------------------------------------------------ skeleton
class Wood:
    """Branches as chains of nodes. Every chain knows the node of its parent it grows from."""

    def __init__(self):
        self.P, self.R, self.par, self.lvl, self.n = [], [], [], [], 0
        self.first = []

    def add(self, P, R, par, lvl):
        self.P.append(np.asarray(P, float))
        self.R.append(np.broadcast_to(np.asarray(R, float), (len(P),)).copy())
        self.par.append(par)
        self.lvl.append(lvl)
        self.first.append(self.n)
        self.n += len(P)
        return len(self.P) - 1

    def at(self, c, s):
        """point, direction, radius, nearest node at share s of chain c"""
        P, R = self.P[c], self.R[c]
        k = len(P) - 1
        f = min(max(s * k, 0), k - 1e-6)
        i = int(f)
        u = f - i
        return P[i] * (1 - u) + P[i + 1] * u, unit(P[i + 1] - P[i]), R[i] * (1 - u) + R[i + 1] * u, self.first[c] + int(round(f))

    def mesh(self, name, sides=(14, 8, 5, 4, 3)):
        """One mesh, bark; vertex attribute `node` for the wind."""
        b, node = MB(1), []
        groups = {}
        for c in range(len(self.P)):
            groups.setdefault((self.lvl[c], len(self.P[c])), []).append(c)
        for (lv, n), C in sorted(groups.items()):
            seg = sides[min(lv, len(sides) - 1)]
            P, R = np.stack([self.P[c] for c in C]), np.stack([self.R[c] for c in C])
            T = np.gradient(P, axis=1)
            T /= np.linalg.norm(T, axis=2, keepdims=True) + 1e-12
            ref = np.where(np.abs(T[:, :1, 2:]) < 0.9, np.array([0, 0, 1.0]), np.array([1.0, 0, 0]))[:, 0]
            u = unit(np.cross(T[:, 0], ref))
            s = np.concatenate([np.zeros((len(C), 1)), np.cumsum(np.linalg.norm(np.diff(P, axis=1), axis=2), 1)], 1)
            a = np.linspace(0, 2 * math.pi, seg + 1)
            V, N = np.empty((len(C), n, seg + 1, 3)), np.empty((len(C), n, seg + 1, 3))
            for i in range(n):
                u = unit(u - T[:, i] * (u * T[:, i]).sum(1, keepdims=True))
                w = np.cross(T[:, i], u)
                N[:, i] = np.cos(a)[None, :, None] * u[:, None] + np.sin(a)[None, :, None] * w[:, None]
                V[:, i] = P[:, i, None] + R[:, i, None, None] * N[:, i]
            UV = np.stack([np.broadcast_to(a * np.maximum(R[:, :1, None], 0.004), (len(C), n, seg + 1)) + np.arange(len(C))[:, None, None] * 0.37, np.broadcast_to(s[..., None], (len(C), n, seg + 1))], -1)
            i, j = np.meshgrid(np.arange(n - 1), np.arange(seg), indexing="ij")
            k = seg + 1
            f = np.stack([i * k + j, i * k + j + 1, (i + 1) * k + j + 1, (i + 1) * k + j], -1).reshape(-1, 4)
            F = (f[None] + np.arange(len(C))[:, None, None] * n * k).reshape(-1, 4)
            tint = np.clip(1.15 - np.log(np.maximum(R, 1e-4) / 0.0018) / math.log(20), 0, 1)
            b.raw(V, F, "bark", UV, N, np.repeat(tint.ravel(), k), uvoff=False)
            node.append(np.repeat((np.array([self.first[c] for c in C])[:, None] + np.arange(n)).ravel(), k))
        me = b.mesh(name)
        me.attributes.new("node", "INT", "POINT").data.foreach_set("value", np.concatenate(node).astype(np.int32))
        return me


def stem_of(seed, stem, top, r0):
    """The stem: its lower 2.4 m are a collision shape of the physics (build_scene.dressing), so the random sequence stays as it is."""
    r = np.random.default_rng(seed)
    k = 9
    zs = np.linspace(-0.02, top * 0.93, k)
    w = np.cumsum(r.normal(0, 0.034 * top / 4, (k, 2)), 0) * np.linspace(0, 1, k)[:, None]
    return r, np.column_stack([w, zs]), r0 * (1 - 0.80 * (zs / zs[-1]).clip(0, 1) ** 1.2) * (1 + 0.45 * np.exp(-zs / (0.06 * top)))


def light(P, w, size=0.16, k=1.1):
    """Share of the sky that each point still sees through leaves of weight w at the points P (steps along 14 directions, more from above)."""
    lo = P.min(0) - size
    n = ((P.max(0) - lo) / size).astype(int) + 2
    G = np.zeros(n)
    i = ((P - lo) / size).astype(int)
    np.add.at(G, tuple(i.T), w)
    r = np.random.default_rng(5)
    D = unit(r.normal(0, 1, (14, 3)) + np.array([0, 0, 0.9]))
    D = D[D[:, 2] > -0.25]
    E = np.zeros(len(P))
    for d in D:
        s = np.zeros(len(P))
        for q in range(1, int(max(n) * 1.2)):
            j = ((P + d * size * q - lo) / size).astype(int)
            ok = ((j >= 0) & (j < n)).all(1)
            if not ok.any():
                break
            s[ok] += G[tuple(j[ok].T)]
        E += np.exp(-k * s)
    return E / len(D)


def grow(seed, stem, top, crown, r0, limbs, step2, step3, big=False, vary=0):
    """Wood of a tree and the places of its shoots. Limbs go up around the stem, branches stand on them in two rows, bend to the light and get
    shorter towards the tip; every limb has its own vigour, so the outline is open and uneven."""
    r, S, rad = stem_of(seed, stem, top, r0)
    r = np.random.default_rng(seed + 900 + 37 * vary)
    W = Wood()
    W.add(S, rad, -1, 0)
    mid, hz = stem + 0.42 * (top - stem), (top - stem) / 2 * 1.10
    side = r.uniform(0, 2 * math.pi)

    def reach(z, a):                                          # half width of the crown: an egg, wider on one side
        q = (z - mid) / (hz * (1.22 if z > mid else 0.92))
        return crown * math.sqrt(max(0.02, 1 - min(1.0, q * q))) * (1 + 0.16 * math.cos(a - side))

    def bough(p, d, ln, n, wig, lift):
        Q, q, e = [p], p, unit(d)
        for i in range(n):
            e = unit(e + r.normal(0, wig, 3) + np.array([0, 0, lift * (0.4 + 1.2 * i / n)]))
            q = q + e * ln / n
            Q.append(q)
        return np.array(Q)
    SH = []                                                   # place, direction, node, length wished, chain level
    zs = S[:, 2]
    ga = r.uniform(0, 6.28)
    z_tip = zs[-1]
    n3 = 5 if big else 4
    for i in range(limbs):
        u = (i + r.uniform(-0.25, 0.25)) / limbs
        z = stem + (z_tip * 0.985 - stem) * max(0.0, u) ** 0.92
        s = float(np.interp(z, zs, np.arange(len(zs)))) / (len(zs) - 1)
        p, ax, rr, nd = W.at(0, s)
        a = ga + i * 2.39996 + r.normal(0, 0.28)
        el = 0.42 + 0.72 * u + r.normal(0, 0.08)              # flat below, steep near the top
        vig = float(np.clip(r.normal(0.98, 0.17), 0.50, 1.28))
        ln = max(0.22, reach(min(z + 0.45 * crown * math.sin(el), top * 0.99), a) * vig) / math.cos(min(el, 1.05)) ** 0.7
        ra = min(rr * 0.62, 0.0085 * ln ** 1.25 * (1.35 if big else 1.0) + 0.002)
        d = np.array([math.cos(a) * math.cos(el), math.sin(a) * math.cos(el), math.sin(el)])
        Q = bough(p, d, ln, 8 if big else 7, 0.085, 0.055)
        c1 = W.add(Q, ra * (1 - 0.82 * np.linspace(0, 1, len(Q)) ** 0.9), nd, 1)
        SH.append((Q[-1], unit(Q[-1] - Q[-2]), W.first[c1] + len(Q) - 1, 1.0, 1))
        m = max(3, int(ln / step2))
        for j in range(m):
            s1 = 0.14 + 0.84 * (j + r.uniform(0.1, 0.9)) / m
            p1, a1, r1, n1 = W.at(c1, s1)
            sg = 1 if j % 2 else -1
            lat = unit(np.cross(a1, (0, 0, 1.0))) * sg
            nrm = np.cross(lat, a1) * sg
            roll = r.normal(0.15, 0.50)
            o = lat * math.cos(roll) + nrm * math.sin(roll)
            sp = r.normal(0.88, 0.14)
            d2 = a1 * math.cos(sp) + o * math.sin(sp)
            l2 = ln * (0.52 - 0.36 * s1) * float(np.clip(r.lognormal(0, 0.28), 0.45, 1.7)) + 0.05
            r2 = max(0.0016, min(r1 * 0.62, 0.0075 * l2 ** 1.2 * (1.3 if big else 1.0) + 0.0012))
            Q2 = bough(p1, d2, l2, 5, 0.11, 0.06)
            c2 = W.add(Q2, r2 * (1 - 0.70 * np.linspace(0, 1, 6)), n1, 2)
            SH.append((Q2[-1], unit(Q2[-1] - Q2[-2]), W.first[c2] + 5, 1.0, 2))
            m2 = max(2, int(l2 / step3))
            for h in range(m2):
                s2 = 0.10 + 0.86 * (h + r.uniform(0.1, 0.9)) / m2
                p2, a2, rr2, n2 = W.at(c2, s2)
                sg = 1 if h % 2 else -1
                lat = unit(np.cross(a2, (0, 0, 1.0))) * sg
                roll = r.normal(0.15, 0.45)
                o = lat * math.cos(roll) + np.cross(lat, a2) * sg * math.sin(roll)
                sp = r.normal(0.85, 0.18)
                d3 = a2 * math.cos(sp) + o * math.sin(sp)
                if not big:
                    SH.append((p2, d3, n2, float(np.clip(1.05 - 0.45 * s2 + r.normal(0, 0.2), 0.1, 1.0)), 3))
                    continue
                l3 = l2 * (0.55 - 0.32 * s2) * float(np.clip(r.lognormal(0, 0.3), 0.4, 1.8)) + 0.05
                Q3 = bough(p2, d3, l3, 3, 0.12, 0.05)
                r3 = max(0.0014, min(rr2 * 0.6, 0.007 * l3 + 0.001))
                c3 = W.add(Q3, r3 * (1 - 0.6 * np.linspace(0, 1, 4)), n2, 3)
                SH.append((Q3[-1], unit(Q3[-1] - Q3[-2]), W.first[c3] + 3, 1.0, 3))
                for q in range(int(l3 / 0.15)):
                    p3, a3, _, nn3 = W.at(c3, 0.2 + 0.7 * r.random())
                    lat = unit(np.cross(a3, (0, 0, 1.0))) * (1 if q % 2 else -1)
                    SH.append((p3, unit(a3 * 0.7 + lat * 0.7 + r.normal(0, 0.2, 3)), nn3, float(r.uniform(0.2, 0.9)), 4))
    return W, SH, r


def foliage(W, SH, r, lib, big=False, turn=0.0, bare=0.03, yellow=0.0):
    """Which shoots live, and how they stand: by the light at their place. yellow: share of the leaves that have turned, branch by branch."""
    P = np.array([s[0] for s in SH])
    D = unit(np.array([s[1] for s in SH]))
    node = np.array([s[2] for s in SH])
    want = np.array([s[3] for s in SH])
    size = 0.30 if big else 0.16
    E = light(P + D * 0.08, np.full(len(P), 1.0), size, 0.16 if big else 0.13)
    E = np.clip((E - E.min()) / (np.percentile(E, 92) - E.min()), 0, None)
    # leaf area 4 to 5 times the ground below the crown, in clumps along the branches with gaps between them
    w = unit(r.normal(0, 1, (7, 3))) * (2 * math.pi / r.uniform(*((0.8, 1.9) if big else (0.32, 0.75)), 7))[:, None]
    c = sum(np.sin(P @ q + p) for q, p in zip(w, r.uniform(0, 6.28, 7))) / 1.87
    live = r.random(len(P)) < (0.58 if big else 1.0) * np.clip(0.06 + 1.6 * E ** 1.2, 0, 1.15) * np.clip(1.0 + (0.9 if big else 1.3) * c, 0.0, 2.2)
    live &= r.random(len(P)) > bare
    n, poses = lib["shapes"], lib["poses"]
    P, D, node, want, E = P[live], D[live], node[live], want[live], E[live]
    k = len(P)
    # to the light: shoots outside turn up, those in the shade lie flat
    x = unit(D + r.normal(0, 0.16, (k, 3)) + np.array([0, 0, 1.0]) * (0.05 + 0.25 * np.clip(E, 0, 1))[:, None])
    up = unit(np.array([0, 0, 1.0]) + r.normal(0, 0.28, (k, 3)))
    y = unit(np.cross(up, x))
    z = np.cross(x, y)
    R = np.stack([x, y, z], 2)
    v = np.clip((want * (0.45 + 0.65 * np.clip(E, 0, 1)) * n + r.normal(0, 0.10 * n, k)).astype(int), 0, n - 1)
    # colour: neighbours alike (a slow field through the crown), light shoots paler, some branches turn first
    w = r.normal(0, 1, (4, 3)) * (0.8 if big else 1.9)
    f = sum(np.sin(P @ q + c) for q, c in zip(w, r.uniform(0, 6.28, 4))) / 2
    shade = 0.34 * f + 0.24 * (np.clip(E, 0, 1.2) - 0.5) + r.normal(0, 0.22, k) + turn + 0.10 + 0.55 * (r.random(k) < 0.05)
    if yellow:                                                # the shoots that turn first are drawn up in shade, the others stay
        rank = np.argsort(np.argsort(f * 0.8 + shade)) / k
        shade = np.minimum(shade, 0.55) + 0.70 * np.clip((rank - (1 - 2 * yellow)) / (2 * yellow), 0, 1) ** 0.8
    return dict(P=P, R=R, node=node, idx=v * poses, shade=shade, size=np.clip((1.04 - 0.16 * np.clip(E, 0, 1)) * r.normal(1.0, 0.12, k), 0.62, 1.10))


def _attr(me, name, kind, v):
    a = me.attributes.get(name) or me.attributes.new(name, kind, "POINT")
    a.data.foreach_set("vector" if kind == "FLOAT_VECTOR" else "value", np.asarray(v, np.int32 if kind == "INT" else np.float32).ravel())


def scatter(name, lib, F, coll):
    """Object that carries the shoots F as instances of a library."""
    me = bpy.data.meshes.new(name)
    me.vertices.add(len(F["P"]))
    me.vertices.foreach_set("co", F["P"].astype(np.float32).ravel())
    _attr(me, "rot", "QUATERNION", quat(F["R"]))
    _attr(me, "rot1", "QUATERNION", quat(F["R"]))
    _attr(me, "co1", "FLOAT_VECTOR", F["P"])
    _attr(me, "f0", "FLOAT", np.full(len(F["P"]), -0.5))
    _attr(me, "size", "FLOAT", F["size"])
    _attr(me, "shade", "FLOAT", F["shade"])
    _attr(me, "idx", "INT", F["idx"])
    _attr(me, "node", "INT", F["node"])
    o = bpy.data.objects.new(name, me)
    for m in {m.name: m for q in lib.objects for m in q.data.materials}.values():
        me.materials.append(m)
    md = o.modifiers.new("shoots", "NODES")
    md.node_group = _group(lib)
    coll.objects.link(o)
    return o


def _group(lib):
    n = "scatter_" + lib.name
    g = bpy.data.node_groups.get(n)
    if g:
        return g
    g = bpy.data.node_groups.new(n, "GeometryNodeTree")
    g.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    g.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    new = g.nodes.new
    i, o, ci, ip = new("NodeGroupInput"), new("NodeGroupOutput"), new("GeometryNodeCollectionInfo"), new("GeometryNodeInstanceOnPoints")
    ci.inputs["Collection"].default_value = lib
    ci.inputs["Separate Children"].default_value = ci.inputs["Reset Children"].default_value = True
    ip.inputs["Pick Instance"].default_value = True

    def na(name, kind):
        a = new("GeometryNodeInputNamedAttribute")
        a.data_type = kind
        a.inputs["Name"].default_value = name
        return next(s for s in a.outputs if s.name == "Attribute" and s.enabled)
    # between two states of the wind (wind.pose_tree): co, rot at frame f0; co1, rot1 one frame later
    tm, sub = new("GeometryNodeInputSceneTime"), new("ShaderNodeMath")
    sub.operation, sub.use_clamp = "SUBTRACT", True
    g.links.new(tm.outputs["Frame"], sub.inputs[0])
    g.links.new(na("f0", "FLOAT"), sub.inputs[1])
    pos, sp, mp, mr = new("GeometryNodeInputPosition"), new("GeometryNodeSetPosition"), new("ShaderNodeMix"), new("ShaderNodeMix")
    mp.data_type, mr.data_type = "VECTOR", "ROTATION"
    use = lambda m, k: next(q for q in m.inputs if q.enabled and q.name == k)            # noqa: E731
    for m, u, v in ((mp, pos.outputs[0], na("co1", "FLOAT_VECTOR")), (mr, na("rot", "QUATERNION"), na("rot1", "QUATERNION"))):
        g.links.new(sub.outputs[0], use(m, "Factor"))
        g.links.new(u, use(m, "A"))
        g.links.new(v, use(m, "B"))
    g.links.new(i.outputs[0], sp.inputs["Geometry"])
    g.links.new(next(q for q in mp.outputs if q.enabled), sp.inputs["Position"])
    g.links.new(sp.outputs[0], ip.inputs["Points"])
    g.links.new(ci.outputs[0], ip.inputs["Instance"])
    g.links.new(na("idx", "INT"), ip.inputs["Instance Index"])
    g.links.new(next(q for q in mr.outputs if q.enabled), ip.inputs["Rotation"])
    g.links.new(na("size", "FLOAT"), ip.inputs["Scale"])
    g.links.new(ip.outputs[0], o.inputs[0])
    return g


# ------------------------------------------------------------------ libraries of small things: ivy leaves, tufts of grass
MATS["leaf_ivy"] = _living("acg/LeafSet029_2K", 0.500, 0.76, 0.36, trans=0.36, rough=0.40, spec=0.50, under=(0.75, 1.5), start=1.25, normal=0.7, spread=1.4, pale=0.6)
MATS["blade"] = _living("acg/Foliage001_2K", 0.475, 0.80, 1.05, trans=0.40, rough=0.50, spec=0.30, under=(0.9, 1.05), turn=(0.42, 0.31, 0.12), start=0.75, normal=0.0)


def single(n=9, seed=0):
    """Ivy leaves one by one, each on its stalk: stalk from the origin along +x, face to +z (away from the wall), in the poses of its flutter."""
    B = blade("LeafSet029", "left", 0.0, True)
    coll = bpy.data.collections.new("ivy_leaves")
    coll.use_fake_user = True
    r = np.random.default_rng(730 + seed)
    for v in range(n):
        X, Y, rim, uv, T = B[v % len(B)]
        droop, bank, fold, ph = r.uniform(0.25, 0.75), r.normal(0, 0.2), r.uniform(0.05, 0.25), r.uniform(0, 6.28)
        for pose in range(1 + KA * KP):
            A = 0.0 if pose == 0 else ((pose - 1) // KP + 1) / KA
            th = 2 * math.pi * ((pose - 1) % KP) / KP
            b = MB(seed)
            st = 0.75 * r.uniform(0.95, 1.05) if pose == 0 else st
            p = np.array([[0, 0, 0], [0.4 * st, 0, 0.26 * st], [0.85 * st, 0, 0.42 * st]])
            d = unit(np.array([math.cos(droop + 0.16 * A * math.sin(th + ph + 1)), 0, -math.sin(droop + 0.16 * A * math.sin(th + ph + 1)) * 0.6]))
            sd = rot(d, bank + 0.30 * A * math.sin(th + ph)) @ np.array([0, 1.0, 0])
            nn = np.cross(d, sd)
            Z = np.abs(X) * fold - 0.10 * Y ** 2 + 0.02 * np.sin(8 * Y + ph) * np.sign(X)
            V = p[-1] + X[:, None] * sd * -1 + Y[:, None] * d + Z[:, None] * nn
            b.raw(V, T[:, ::1], "leaf_ivy", uv, None, float(np.random.default_rng(v).normal(0, 0.4)), uvoff=False)
            k = b.n
            b.tube(p, 0.016, "bark_shoot", 4, caps=False)
            me = b.mesh(f"ivy_leaves_{v:02d}_{pose:02d}")
            me.attributes.new("rim", "FLOAT", "POINT").data.foreach_set("value", np.concatenate([rim, np.zeros(b.n - k)]).astype(np.float32))
            coll.objects.link(bpy.data.objects.new(me.name, me))
    coll["shapes"], coll["poses"] = n, 1 + KA * KP
    return coll


def tufts(name, n=5, blades_=(60, 90), h=(0.22, 0.42), width=0.0042, foot=0.035, dry=0.16, seed=0, open_=0.55):
    """Tufts of grass or sedge, blades cut from scans: they rise from a dense foot, bow over by their weight, some are bent, some dry."""
    B = outlines("Foliage001")
    coll = bpy.data.collections.new(name)
    coll.use_fake_user = True
    r = np.random.default_rng(760 + seed)
    for v in range(n):
        k = int(r.integers(*blades_))
        az = r.uniform(0, 2 * math.pi, k)
        rr = foot * np.sqrt(r.random(k))
        fa = r.uniform(0, 2 * math.pi, k)
        H = r.uniform(*h, k) * np.where(r.random(k) < 0.25, 0.6, 1.0)
        lean = np.clip(r.normal(0.22, 0.16, k), 0.0, 0.8) + 0.25 * rr / foot
        bow = np.clip(r.normal(open_ * 2.2, 0.5, k), 0.2, 2.6)
        wd = width * r.uniform(0.7, 1.25, k)
        ph, tw = r.uniform(0, 6.28, k), r.normal(0, 0.5, k)
        tint = np.where(r.random(k) < dry, r.uniform(1.6, 2.4, k), r.normal(0, 0.6, k).clip(-1.2, 0.9))
        src = r.integers(0, len(B) - 1, k)
        m = 7
        s = np.linspace(0, 1, m)
        for pose in range(1 + KA * KP):
            A = 0.0 if pose == 0 else ((pose - 1) // KP + 1) / KA
            th = 2 * math.pi * ((pose - 1) % KP) / KP
            b = MB(seed)
            for i in range(k):
                an = lean[i] + bow[i] * s ** 1.6 * (1 + 0.16 * A * math.sin(th + ph[i])) + 0.10 * A * s * math.sin(th + ph[i])
                dl = H[i] / (m - 1)
                rad = np.concatenate([[0], np.cumsum(np.sin((an[1:] + an[:-1]) / 2) * dl)])
                z = np.concatenate([[0], np.cumsum(np.cos((an[1:] + an[:-1]) / 2) * dl)])
                a_ = az[i] + 0.35 * np.sin(ph[i]) * s ** 2 + 0.10 * A * math.sin(th + 1.7 * ph[i]) * s
                C = np.stack([rr[i] * math.cos(fa[i]) + rad * np.cos(a_), rr[i] * math.sin(fa[i]) + rad * np.sin(a_), np.maximum(z, -0.02 + 0.03 * s)], 1)
                side = np.stack([-np.sin(a_ + tw[i] * s), np.cos(a_ + tw[i] * s), np.zeros(m)], 1)
                w = wd[i] * np.interp(s, [0, 0.3, 0.75, 1.0], [0.75, 1.0, 0.72, 0.06])
                p = B[src[i]]
                v0, v1 = p[:, 1].min(), p[:, 1].max()
                y = v0 + (v1 - v0) * np.clip(s * 0.96 + 0.02, 0, 1)
                q = np.vstack([p, p[:1]])
                mid = []
                for yy in y:
                    xs = [a[0] + (c[0] - a[0]) * (yy - a[1]) / (c[1] - a[1]) for a, c in zip(q[:-1], q[1:]) if (a[1] - yy) * (c[1] - yy) < 0]
                    mid.append((min(xs), max(xs)) if len(xs) > 1 else (p[:, 0].mean(),) * 2)
                mid = np.array(mid)
                fold = np.cross(np.gradient(C, axis=0), side)
                fold = unit(fold)
                V = np.concatenate([C - side * w[:, None] / 2 + fold * w[:, None] * 0.12, C, C + side * w[:, None] / 2 + fold * w[:, None] * 0.12])
                U = np.concatenate([np.stack([mid[:, 0], y], 1), np.stack([mid.mean(1), y], 1), np.stack([mid[:, 1], y], 1)])
                f = np.array([[a + e * m, a + 1 + e * m, a + 1 + (e + 1) * m, a + (e + 1) * m] for e in range(2) for a in range(m - 1)])
                b.raw(V, f, "blade", U, None, np.tile(tint[i] / 0.62 + 0.7 * (s > 0.8) * (r.random() < 0.0), 3), uvoff=False)
            me = b.mesh(f"{name}_{v:02d}_{pose:02d}")
            coll.objects.link(bpy.data.objects.new(me.name, me))
    coll["shapes"], coll["poses"] = n, 1 + KA * KP
    return coll


plain("heather", (0.30, 0.085, 0.18), 0.75, noise=0.25, scale=160, tintk=0.35)
plain("heath_green", (0.060, 0.085, 0.022), 0.75, noise=0.15, scale=120, tintk=0.3)


def heather(n=3, seed=0):
    """Pots of heather in flower: dense upright sprigs, scale leaves below, bells along the upper half."""
    coll = bpy.data.collections.new("heather")
    coll.use_fake_user = True
    r = np.random.default_rng(790 + seed)
    bit = np.array([[0, 0, 0], [0.55, 0.42, 0.45], [1.0, 0, 0.75], [0.55, -0.42, 0.45], [0.60, 0, 1.0]])
    bf = np.array([[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]])
    for v in range(n):
        k = 54
        rr = 0.105 * np.sqrt((np.arange(k) + 0.5) / k)
        az = np.arange(k) * 2.39996 + r.normal(0, 0.2, k)
        sprig = []
        for i in range(k):
            H = float(r.uniform(0.15, 0.24)) * (1.06 - 2.6 * rr[i])
            lean = 4.2 * rr[i] + r.normal(0, 0.08)
            sprig.append((H, lean, float(r.uniform(0, 6.28)), int(H / 0.0042), int(r.integers(1 << 30))))
        for pose in range(1 + KA * KP):
            A = 0.0 if pose == 0 else ((pose - 1) // KP + 1) / KA
            th = 2 * math.pi * ((pose - 1) % KP) / KP
            b = MB(seed)
            for i, (H, lean, ph, m, sd) in enumerate(sprig):
                q = np.random.default_rng(sd)
                s_ = np.linspace(0, 1, 5)
                an = lean * (1 - 0.45 * s_) + 0.09 * A * s_ * math.sin(th + ph)
                d = np.stack([np.sin(an) * math.cos(az[i]), np.sin(an) * math.sin(az[i]), np.cos(an)], 1)
                C = np.vstack([[0, 0, 0], np.cumsum((d[1:] + d[:-1]) / 2 * H / 4, 0)]) + [0.45 * rr[i] * math.cos(az[i]), 0.45 * rr[i] * math.sin(az[i]), 0]
                b.tube(C, np.linspace(0.0011, 0.0005, 5), "bark_shoot", 3, caps=False)
                t = np.sort(q.uniform(0.18, 1.0, m))
                p = np.stack([np.interp(t, s_, C[:, c]) for c in range(3)], 1)
                a = np.arange(m) * 2.4 + ph
                e = np.stack([np.cos(a), np.sin(a), 0.25 + 0 * a], 1)
                R = frames(e, d[2])
                fl = t > q.uniform(0.34, 0.50)
                for g, mat_, sz, tn in ((fl, "heather", 0.0062, 1.0), (~fl, "heath_green", 0.0050, 1.0)):
                    j = np.flatnonzero(g)
                    if len(j) == 0:
                        continue
                    w = sz * q.uniform(0.7, 1.2, len(j))
                    V = p[j, None] + np.einsum("nij,kj->nki", R[j], bit) * w[:, None, None]
                    b.raw(V.reshape(-1, 3), (bf[None] + 5 * np.arange(len(j))[:, None, None]).reshape(-1, 3), mat_, None, None, np.repeat(q.normal(0, tn, len(j)), 5))
            me = b.mesh(f"heather_{v:02d}_{pose:02d}")
            coll.objects.link(bpy.data.objects.new(me.name, me))
    coll["shapes"], coll["poses"] = n, 1 + KA * KP
    return coll


def frames(x, up):
    """Rotation matrices with the first axis along x and the third close to up."""
    x = unit(x)
    y = unit(np.cross(up, x))
    return np.stack([x, y, np.cross(x, y)], 2)


def ivy_paths(r, starts, step, side, n_max, up=1.0, fork=0.055, wig=0.32):
    """Runners in a plane: (u, v) polylines that grow in the direction `up` of v, fork, and stay inside side(u, v)."""
    todo = [(np.array(p, float), a, n_max) for p, a in starts]
    out = []
    while todo:
        p, a, n = todo.pop()
        Q = [p]
        for i in range(n):
            a += r.normal(0, wig) - 0.10 * math.sin(a) + (0.0 if up > 0 else 0.0)
            q = Q[-1] + step * np.array([math.sin(a), up * math.cos(a)])
            if not side(*q):
                break
            Q.append(q)
            if r.random() < fork and n - i > 6:
                todo.append((q, a + r.choice([-1, 1]) * r.uniform(0.5, 1.1), int((n - i) * r.uniform(0.4, 0.9))))
        if len(Q) > 3:
            out.append(np.array(Q))
    return out


# ------------------------------------------------------------------ planters
TREES = ((5, 4.3, 1.25), (6, 4.15, 1.18), (9, 4.45, 1.22))     # seed, top, half width of the crown


def _join(a, b):
    return {k: np.concatenate([a[k], b[k]]) for k in a}


def _still(P, R, idx, shade, size):
    n = len(P)
    return dict(P=np.asarray(P, float).reshape(-1, 3), R=np.asarray(R, float).reshape(-1, 3, 3), node=np.zeros(n, int), idx=np.asarray(idx, int), shade=np.asarray(shade, float), size=np.asarray(size, float))


def ivy_on_planter(r, h, H, lib, n=16, sides=(1, 2, 0)):
    """Runners that start in the soil near the edge, lie over the rim and hang down outside; leaves in two rows look away from what is behind."""
    P, R, idx, sh, sz, stems = [], [], [], [], [], []
    k = 0
    root = {q: r.uniform(-0.75, 0.75, 2) * h for q in range(4)}                       # two plants on each of three sides, one stays bare
    while k < n:
        q = int(sides[int(r.choice(3, p=(0.48, 0.32, 0.20)))])
        a = q * math.pi / 2
        t0 = float(np.clip(root[q][int(r.integers(0, 2))] + r.normal(0, 0.10), -h + 0.05, h - 0.05))
        out = np.array([math.cos(a), math.sin(a), 0.0])
        along = np.array([-math.sin(a), math.cos(a), 0.0])
        down = float(np.clip(r.gamma(2.6, 0.075), 0.05, 0.42))
        drift = r.normal(0, 0.12)
        pts = [out * (h - r.uniform(0.10, 0.20)) + along * (t0 - 0.05 * drift) + [0, 0, H - 0.072]]
        pts.append(out * (h - 0.055) + along * t0 + [0, 0, H + 0.004])
        pts.append(out * (h - 0.015) + along * (t0 + 0.01 * drift) + [0, 0, H + 0.012])
        pts.append(out * (h + 0.010) + along * (t0 + 0.02 * drift) + [0, 0, H - 0.010])
        m = max(2, int(down / 0.045))
        x = t0 + 0.02 * drift
        for i in range(m):
            x += r.normal(drift * 0.10, 0.008)
            pts.append(out * (h + 0.012 + 0.010 * r.random() + 0.05 * max(0, i - 6) / 8) + along * float(np.clip(x, -h + 0.02, h - 0.02)) + [0, 0, H - 0.010 - (i + 1) * down / m])
        pts = np.array(pts)
        stems.append(pts)
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
        L_ = np.arange(0.015, s[-1], 0.026) + 0.0
        for j, u in enumerate(L_):
            u = u + r.normal(0, 0.004)
            p = np.array([np.interp(u, s, pts[:, c]) for c in range(3)])
            d = unit(np.array([np.interp(min(u + 0.02, s[-1]), s, pts[:, c]) for c in range(3)]) - np.array([np.interp(max(u - 0.02, 0), s, pts[:, c]) for c in range(3)]))
            w = float(np.clip((p @ out - (h - 0.06)) / 0.05, 0, 1))
            nrm = unit(out * w + np.array([0, 0, 1.0]) * (1.05 - w) + r.normal(0, 0.12, 3))
            lat = unit(np.cross(nrm, d)) * (1 if j % 2 else -1)
            x_ = unit(lat * 0.8 + d * 0.45 + r.normal(0, 0.22, 3))
            P.append(p + nrm * 0.002)
            R.append(frames(x_[None], nrm[None])[0])
            end = np.clip((s[-1] - u) / 0.12, 0.30, 1.0)      # young small leaves at the tip
            sz.append(float(0.050 * end * np.clip(r.normal(1, 0.2), 0.5, 1.4)))
            sh.append(float(-0.9 + 1.2 * (1 - end) + r.normal(0, 0.25)))
            idx.append(int(r.choice(9, p=(.13, .13, .13, .13, .13, .13, .16, .03, .03))) * lib["poses"])
        k += 1
    return _still(P, R, idx, sh, sz), stems


def dead_leaf(b, r, at, ground, bank, stage=None):
    """A fallen leaf of the kinds that lie on the square (litter.leaf_bank), its lowest points on the ground."""
    import litter
    kinds = list(litter.LEAVES)
    k = str(r.choice(kinds, p=np.array([litter.LEAVES[q][0] for q in kinds]) / sum(litter.LEAVES[q][0] for q in kinds)))
    _, ln, sd, _, stalk, _, own = litter.LEAVES[k]
    X, Y, rim, uv, T = bank[k][int(r.integers(0, len(bank[k])))]
    size = float(np.clip(r.normal(ln, sd), 0.6 * ln, 1.4 * ln))
    V = litter.leaf_form(r, X, Y, size, str(r.choice(["stuck", "limp", "curled"], p=(0.15, 0.40, 0.45))))
    V = V @ (bl.rz(r.uniform(0, 6.28)) @ bl.rx(r.normal(0, 0.30)) @ bl.ry(r.normal(0, 0.25))).T
    V[:, :2] += at
    lift = np.sort(ground(V[:, 0], V[:, 1]) - V[:, 2])
    V[:, 2] += lift[-max(2, len(lift) // 10)] + 0.0006
    s = float(np.clip(r.beta(2.2, 1.6) * 1.15, 0.05, 1.1)) if stage is None else stage
    b.raw(V, T, "lying_" + k, uv, None, s + 0.3 * rim, uvoff=False)


def _soil(x, y, bumps, H):
    """Height of the soil in a planter: heaped round the stem, sunk at the steel, crumbs."""
    z = H - 0.078 + 0.045 * np.exp(-(x ** 2 + y ** 2) / 0.05)
    for a, b, c, w in bumps:
        z = z + c * np.exp(-((x - a) ** 2 + (y - b) ** 2) / (2 * w * w))
    return z


def planter_box():
    P = L.PLANTER
    h, H, t = P["half"], P["h"], P["t"]
    b = MB(300)                                              # sheet steel box with a folded rim
    for s in (-1, 1):
        b.abox(s * h - (t if s > 0 else 0), s * h + (t if s < 0 else 0), -h, h, 0, H, "corten", r=0.0015)
        b.abox(-h + t + 0.0002, h - t - 0.0002, s * h - (t if s > 0 else 0), s * h + (t if s < 0 else 0), 0, H, "corten", r=0.0015)
    rim = 0.045
    for s in (-1, 1):
        b.abox(s * (h - t) - (rim if s > 0 else 0), s * (h - t) + (rim if s < 0 else 0), -h + t, h - t, H - t, H - 0.0002, "corten", r=0.0015)
        b.abox(-h + t + rim + 0.0005, h - t - rim - 0.0005, s * (h - t) - (rim if s > 0 else 0), s * (h - t) + (rim if s < 0 else 0), H - t, H - 0.0002, "corten", r=0.0015)
    return b.mesh("planter_box")


# what grows in each planter besides ivy: (kind, x, y, size); kinds: sedge, fescue, fern, vinca, sage (small grey shrub)
BEDS = ([("sedge", -0.27, -0.27, 1.1), ("sedge", -0.10, -0.33, 0.9), ("heather", 0.24, -0.27, 1.15), ("heather", 0.31, -0.10, 0.95), ("sedge", 0.27, 0.24, 1.0), ("vinca", 0.06, 0.30, 1.0), ("vinca", -0.27, 0.22, 0.9), ("vinca", -0.30, -0.02, 1.0), ("fescue", 0.10, -0.33, 1.0), ("vinca", 0.33, 0.07, 0.9)],
        [("sedge", 0.27, -0.25, 1.05), ("vinca", -0.25, -0.26, 1.0), ("heather", 0.05, 0.30, 1.1), ("heather", -0.13, 0.31, 1.0), ("shrub", -0.28, 0.12, 1.0), ("fescue", 0.28, 0.25, 1.1), ("sedge", 0.31, 0.02, 0.9), ("vinca", 0.0, -0.31, 1.0)],
        [("sedge", 0.25, 0.27, 1.15), ("sedge", -0.02, 0.32, 0.95), ("shrub", -0.27, 0.25, 1.1), ("heather", 0.27, -0.24, 1.15), ("heather", 0.30, -0.04, 1.0), ("vinca", -0.30, -0.03, 1.0), ("fescue", -0.26, -0.28, 1.1), ("vinca", 0.02, -0.30, 1.0), ("sedge", -0.16, -0.32, 0.8)],
        [("shrub", 0.26, 0.26, 1.1), ("sedge", -0.27, 0.24, 1.1), ("sedge", -0.29, -0.22, 0.95), ("heather", 0.05, -0.31, 1.1), ("vinca", 0.28, -0.05, 1.0), ("vinca", 0.0, 0.30, 1.0), ("fescue", 0.27, -0.29, 1.0), ("heather", -0.12, -0.32, 0.95), ("sedge", -0.32, 0.03, 0.8)],
        [("sedge", 0.28, -0.24, 1.1), ("shrub", 0.27, 0.22, 1.0), ("heather", -0.25, 0.28, 1.15), ("heather", -0.31, 0.11, 0.95), ("vinca", -0.02, -0.30, 1.0), ("vinca", 0.30, 0.0, 0.9), ("vinca", -0.26, -0.25, 0.85), ("sedge", 0.0, 0.31, 1.0), ("fescue", 0.12, -0.32, 0.9)])


def planters(coll):
    import litter
    import wind
    bank = litter.leaf_bank()
    P = L.PLANTER
    h, H = P["half"], P["h"]
    box = planter_box()
    lib = shoots("a", n=14, leaves=(7, 12), fine=True)
    ivy, sedge, fescue, heath = single(), tufts("sedge", 5, (110, 150), (0.30, 0.52), 0.0046, 0.040), tufts("fescue", 4, (150, 200), (0.16, 0.28), 0.0022, 0.03, 0.22, 5, 0.40), heather()
    f, v, q = bl.gltf("fern_02"), bl.gltf("periwinkle_plant"), bl.gltf("shrub_04")
    scans = dict(fern=[f["fern_02_b"], f["fern_02_d"]], vinca=[v[f"periwinkle_plant_0{i}_LOD0"] for i in (1, 2, 3, 4)], shrub=[q[k] for k in sorted(q)][:4])
    U_ = {}
    for k, objs in scans.items():
        for o in objs:                                       # origin at the root
            w, _ = bl.arrays(o.data)
            lo = w[w[:, 2] < w[:, 2].min() + 0.03]
            c = lo.mean(0)
            bl.move(o.data, bl.EYE, (-c[0], -c[1], -lo[:, 2].min()))
            w, _ = bl.arrays(o.data)
            U_.setdefault(k, []).append((o.data, float(np.percentile(np.hypot(w[:, 0], w[:, 1]), 98))))
    for i, (x, y) in enumerate(L.PLANTERS):
        z = L.planter_z(i)
        seed, top, crown = TREES[i % 3]
        r = np.random.default_rng(60 + i)
        o = bpy.data.objects.new(f"planter{i}", box)
        o.location = (x, y, z)
        coll.objects.link(o)
        # the stem of the three seeds is a collision shape; the crown above it is different on every tree
        W, SH, rr = grow(seed, 2.15, top, crown, 0.060, 16 + i % 3, 0.082, 0.045, vary=i)
        F = foliage(W, SH, rr, lib, turn=(0.0, 0.05, 0.08, -0.05, 0.03)[i], yellow=(0.11, 0.15, 0.17, 0.10, 0.13)[i])
        t = bpy.data.objects.new(f"tree{i}", W.mesh(f"tree{i}"))
        loc, yaw = np.array([x, y, z + H - 0.03]), 1.3 * i
        c = scatter(f"tree{i}_leaves", lib, F, coll)
        coll.objects.link(t)
        for e in (t, c):
            e.location, e.rotation_euler = loc, (0, 0, yaw)
        wind.store(c, wind.rig(W, F, lib["poses"], loc, yaw, 1.0, 7 * 0.0026, 100 + i))
        c["wood"] = t.name
        # soil, wet where the sun does not reach
        bumps = [(*r.uniform(-h, h, 2), r.normal(0, 0.010), r.uniform(0.03, 0.09)) for _ in range(26)]
        g = np.linspace(-h + P["t"] + 0.001, h - P["t"] - 0.001, 70)
        X, Y = np.meshgrid(g, g, indexing="ij")
        b = MB(310 + i)
        b.sheet(np.stack([X, Y, _soil(X, Y, bumps, H) + r.normal(0, 0.0022, X.shape)], -1), "soil")
        sz = lambda a, c_: float(_soil(np.array(a), np.array(c_), bumps, H))            # noqa: E731
        for _ in range(170):                                 # crumbs and chips of bark mulch
            a, c_ = r.uniform(-h + 0.05, h - 0.05, 2)
            s_ = float(np.clip(r.lognormal(-4.9, 0.5), 0.003, 0.018))
            b.box((a, c_, sz(a, c_) + 0.2 * s_), (s_, s_ * r.uniform(0.3, 0.8), s_ * r.uniform(0.15, 0.4)), "mulch", r=0.001, R=bl.rz(r.uniform(0, 6.28)) @ bl.rx(r.normal(0, 0.3)), tint=float(r.normal(0, 1)))
        beds = BEDS[i]
        free = lambda a, c_: math.hypot(a, c_) > 0.09 and all(math.hypot(a - u, c_ - w) > 0.05 for _, u, w, _ in beds)            # noqa: E731
        for _ in range(38):
            while True:
                at = r.uniform(-h + 0.07, h - 0.07, 2)
                if free(*at):
                    break
            dead_leaf(b, r, at, lambda u, w: _soil(u, w, bumps, H), bank)
        b.seat([(k, k + 1) for k in range(1, len(b.V))])
        o = b.obj(f"planter_bed{i}", coll, loc=(x, y, z))
        # plants
        for j, (k, dx, dy, s_) in enumerate(beds):
            zz = sz(dx, dy) - 0.006
            if k in ("sedge", "fescue", "heather"):
                continue
            m, R_ = U_[k][int(r.integers(0, len(U_[k])))]
            lim = h - max(abs(dx), abs(dy)) + (0.10 if k == "fern" else 0.05)
            s_ = min(s_, max(0.5, lim / R_)) * (1.0 if k != "shrub" else 0.95)
            o = bpy.data.objects.new(f"plant{i}_{j}", m)
            o.location, o.scale, o.rotation_euler = (x + dx, y + dy, z + zz), (s_,) * 3, (0, 0, float(r.uniform(0, 6.28)))
            coll.objects.link(o)
        for k, lb in (("sedge", sedge), ("fescue", fescue), ("heather", heath)):
            B_ = [e for e in beds if e[0] == k]
            if B_:
                A_ = r.uniform(0, 6.28, len(B_))
                Fg = _still([(x + e[1], y + e[2], z + sz(e[1], e[2]) - 0.008) for e in B_], np.stack([bl.rz(a) for a in A_]), r.integers(0, lb["shapes"], len(B_)) * lb["poses"], r.normal(0, 0.2, len(B_)), [e[3] for e in B_])
                wind.store(scatter(f"plant{i}_{k}", lb, Fg, coll), wind.small(Fg, 0.0, 170 + i))
        Fi, stems = ivy_on_planter(r, h, H, ivy, 34 + 5 * (i % 3), ((1, 2, 0), (3, 2, 1), (1, 2, 3), (2, 1, 0), (2, 1, 3))[i])
        Fi["P"] += np.array([x, y, z])
        wind.store(scatter(f"plant{i}_ivy", ivy, Fi, coll), wind.small(Fi, 0.6, 180 + i))
        b = MB(320 + i)
        for p in stems:
            b.tube(p, np.linspace(0.0022, 0.0010, len(p)), "bark_shoot", 5, caps=False)
        b.obj(f"plant{i}_runners", coll, loc=(x, y, z))


def loose_leaves():
    """Single leaves of length 1 for the wind, the kinds that lie on the square: bent lengthways as wind.fly takes them, face up."""
    import litter
    from wind import bows
    bank, out = litter.leaf_bank(), []
    r = np.random.default_rng(78)
    O = [(k, q) for k in ("LeafSet024", "LeafSet014", "LeafSet021") for q in bank[k][:8]]
    O = [O[i] for i in r.permutation(len(O))]
    bow = bows(len(O))
    for i, (k, (X, Y, rim, uv, T)) in enumerate(O):
        b = MB(77 + i)
        Z = bow[i] * (4 * X ** 2 - 0.5) + (0.10 + 0.5 * (bow[i] > 0.25)) * np.abs(Y) * (1 + 0.6 * np.sin(5 * X + i))
        b.raw(np.column_stack([X, Y, Z]), T, "lying_" + k, uv, None, float(r.uniform(0.15, 0.7) if bow[i] < 0.25 else r.uniform(0.7, 1.1)) + 0.3 * rim, uvoff=False)
        out.append(b.mesh(f"loose_leaf_{i:02d}"))
    return out


plain("mulch", (0.050, 0.030, 0.019), 0.9, noise=0.2, scale=70, tintk=0.35)


# ------------------------------------------------------------------ the park across the street
# x, y, kind of leaves, seed, height, half width, stem, thickness: old limes, hornbeams and two maples that turn first; none like the other
PARK = ((-10.6, -9.0, "c", 21, 8.8, 3.0, 2.5, 0.165), (-11.5, -16.5, "b", 22, 7.6, 2.5, 2.2, 0.135), (-9.9, -24.0, "c", 23, 9.4, 3.2, 2.7, 0.18), (-11.0, -32.0, "d", 24, 8.0, 2.9, 2.3, 0.15), (-10.2, -40.5, "b", 25, 8.4, 2.7, 2.4, 0.15),
        (-17.5, -8.0, "b", 26, 8.9, 2.9, 2.5, 0.155), (-18.5, -15.0, "c", 21, 9.8, 3.4, 2.8, 0.19), (-17.0, -23.0, "b", 22, 8.6, 2.8, 2.5, 0.15), (-18.0, -31.0, "c", 23, 10.2, 3.5, 2.9, 0.19), (-17.5, -39.0, "c", 24, 9.0, 3.1, 2.6, 0.17),
        (-25.0, -11.0, "c", 25, 10.4, 3.6, 2.9, 0.20), (-25.5, -19.0, "d", 26, 9.0, 3.2, 2.6, 0.17), (-24.5, -27.5, "b", 21, 9.6, 3.1, 2.7, 0.17), (-25.0, -36.0, "c", 22, 9.9, 3.4, 2.8, 0.18))


def park_wall(coll):
    b = MB(320)
    x1, y1 = L.X_WEST, -3.60
    b.quad([(-34, -48, L.Z1 - 0.02), (x1 - 0.3, -48, L.Z1 - 0.02), (x1 - 0.3, y1 + 0.0545, L.Z1 - 0.02), (-34, y1 + 0.0545, L.Z1 - 0.02)], "lawn")          # up to the side wall of the house
    y = -47.0
    y1 -= 0.03
    while y < y1 - 0.01:                                     # low wall with a coping
        e = min(y1 - 0.002, y + 1.2)
        b.abox(x1 - 0.30, x1, y + 0.002, e - 0.002, 0.89, 0.95, "coping", r=0.006, tint=float(b.r.uniform(-1, 1)))
        y = e
    masonry(b, x1 - 0.285, x1 - 0.015, -47, y1 - 0.002, 0.0, 0.8895, "wall_old")
    b.obj("park_wall", coll)


def park(coll):
    import wind
    park_wall(coll)
    lib = {k: shoots(k, n=10, leaves=(5, 9), span=(0.20, 0.42), fine=False, side=2) for k in "bcd"}
    for i, (x, y, k, seed, top, crown, stem, r0) in enumerate(PARK):
        near = i in (0, 1, 2, 5)
        W, SH, r = grow(seed, stem, top, crown, r0, 19, 0.24, 0.17, big=True, vary=i)
        F = foliage(W, SH, r, lib[k], big=True, turn=dict(b=0.05, c=-0.02, d=0.45)[k] + (0.12 if i % 4 == 2 else 0.0))
        t = bpy.data.objects.new(f"park_tree{i}", W.mesh(f"park_tree{i}", (14, 9, 5, 4, 3) if near else (12, 7, 4, 3, 3)))
        c = scatter(f"park_tree{i}_leaves", lib[k], F, coll)
        coll.objects.link(t)
        loc, yaw = np.array([x, y, L.Z1 - 0.06]), float(r.uniform(0, 6.28))
        for e in (t, c):
            e.location, e.rotation_euler = loc, (0, 0, yaw)
        wind.store(c, wind.rig(W, F, lib[k]["poses"], loc, yaw, 1.0, 19 * SPECIES[k]["size"] ** 2 * 0.62, 200 + i, move_wood=near))
        c["wood"] = t.name
    undergrowth(coll)


def _joined(me):
    """A sprig of the scan that ends in the air beside its branch moves over to it."""
    from mathutils.bvhtree import BVHTree
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    v, t = bl.arrays(me)
    v = v.astype(float)
    q = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_inverse=True)[1].ravel()
    e = q[t]
    n = q.max() + 1
    c = connected_components(coo_matrix((np.ones(2 * len(e)), (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 2]])), shape=(n, n)), directed=False)[1][q]
    tree = {}
    for i in range(c.max() + 1):
        w = c == i
        a, b = BVHTree.FromPolygons(v.tolist(), t[~w[t[:, 0]]].tolist()), BVHTree.FromPolygons(v.tolist(), t[w[t[:, 0]]].tolist())
        if a.overlap(b):
            continue
        near = [(d, np.array(p) - x) for x in v[w] for p, _, _, d in [a.find_nearest(x.tolist())]]
        near += [(d, x - np.array(p)) for x in v[~w] for p, _, _, d in [b.find_nearest(x.tolist(), 0.01)] if p]
        d, step = min(near, key=lambda k: k[0])
        if d > 0.0002:
            tree[i] = d
            v[w] += step
    me.vertices.foreach_set("co", v.astype(np.float32).ravel())
    print("  sprigs moved to their branch by mm:", [round(1e3 * d, 1) for d in tree.values()])


def _dense(me, knee=0.55, k=0.46):
    """A bush that has been cut back now and then: above the knee its thin, half bare tips are drawn down. A leaf stays as it is and goes down as a whole,
    as far as the twig (or the leaf) goes at the place where it grows on it: it keeps its hold."""
    from mathutils.bvhtree import BVHTree
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    v, t = bl.arrays(me)
    v = v.astype(float)
    q = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_inverse=True)[1].ravel()
    e = q[t]
    n = q.max() + 1
    c = connected_components(coo_matrix((np.ones(2 * len(e)), (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 2]])), shape=(n, n)), directed=False)[1][q]
    lo, hi = np.full((c.max() + 1, 3), 9.0), np.full((c.max() + 1, 3), -9.0)
    np.minimum.at(lo, c, v)
    np.maximum.at(hi, c, v)
    down = lambda z: np.maximum(z - knee, 0) * (1 - k)                                          # noqa: E731
    leaf = np.linalg.norm(hi - lo, axis=1) < 0.16
    d = np.where(leaf, np.nan, 0.0)                           # of a leaf; twigs: 0, they bend with their height
    d[leaf & (hi[:, 2] < knee - 0.02)] = 0.0
    fresh, tc = ~np.isnan(d), c[t[:, 0]]
    for near in (0.0015, 0.0031, 0.0031, 0.0031, 0.012, 0.012, 9.0):                           # first what sits on a twig, then what sits on that
        f = t[fresh[tc]]
        if not len(f):
            continue
        T, own = BVHTree.FromPolygons(v.tolist(), f.tolist(), all_triangles=True), tc[fresh[tc]]
        i = np.flatnonzero(np.isnan(d)[c])
        best = {}
        for j in i:
            h = T.find_nearest(v[j], near)
            if h[0] is not None and h[3] < best.get(c[j], (9.9,))[0]:
                best[c[j]] = h[3], (float(down(h[0][2])) if not leaf[own[h[2]]] else d[own[h[2]]])
        for j, (_, x) in best.items():
            d[j] = x
        fresh = fresh | ~np.isnan(d)
    d = np.where(np.isnan(d), down((lo[:, 2] + hi[:, 2]) / 2), d)
    v[:, 2] -= np.where(leaf[c], d[c], down(v[:, 2]))
    me.vertices.foreach_set("co", v.astype(np.float32).ravel())
    me.update()


def _through(m):
    """Leaves of a scan: matt, and the light goes through them; bark stays."""
    from props import Refit
    n = Refit(m)
    c = n.take("Base Color")
    n.give(Roughness=0.82, Specular_IOR_Level=0.12)
    b = n.new("ShaderNodeBsdfTranslucent", {"Color": n.hsv(c, h=0.484, s=1.15, v=1.7)})
    out = next(q for q in n.t.nodes if q.type == "OUTPUT_MATERIAL" and q.is_active_output).inputs[0]
    old = out.links[0].from_socket
    if old.node.type == "MIX_SHADER":                          # cut out by a mask: the mix goes inside
        out = next(i for i in old.node.inputs if i.is_linked and i.links[0].from_node == n.p)
        old = n.p.outputs[0]
    mix = n.new("ShaderNodeMixShader", {0: 0.42, 1: old, 2: b})
    n.t.links.new(mix.outputs[0] if hasattr(mix, "outputs") else mix, out)


def undergrowth(coll):
    """Bushes behind the park wall and between the trees, never cut in a line: they stand before the ground floors of the houses at the back."""
    from props import Refit
    kinds = [o for n, o in sorted(bl.gltf("shrub_02").items())]
    for o in kinds:
        v, _ = bl.arrays(o.data)
        lo, hi = v.min(0), v.max(0)
        bl.move(o.data, bl.EYE, (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))
        _joined(o.data)
        for m in o.data.materials:                            # less fresh: it is September
            n = Refit(m)
            c = n.take("Base Color")
            old = n.ramp(n.noise(1.3, n.pos(), 5), 0.40, 0.66)
            c = n.mix(n.hsv(c, h=0.485, s=0.80, v=0.62), n.hsv(c, h=0.445, s=0.85, v=0.80), old)
            n.give(Base_Color=n.hsv(c, v=n.ramp(n.new("ShaderNodeObjectInfo").outputs["Random"], 0, 1, 0.62, 1.12)))
            _through(m)
        _dense(o.data)
    r = np.random.default_rng(471)
    n = 0
    for x0, spread, step, keep in ((-8.75, 0.25, 0.95, 0.80), (-13.6, 0.9, 1.7, 0.60), (-21.2, 1.0, 1.5, 0.70), (-28.0, 0.5, 1.3, 0.85)):
        y = -4.9
        while y > -46:
            y -= step * float(r.uniform(0.6, 1.5))
            x, a, s, k = x0 + float(r.normal(0, spread * 0.5)), float(r.uniform(0, 6.28)), float(np.clip(r.normal(1.05, 0.28), 0.55, 1.65)), int(r.integers(len(kinds)))
            if r.random() > keep or min(math.hypot(x - q[0], y - q[1]) for q in PARK) < 0.75:
                continue
            o = bpy.data.objects.new(f"undergrowth{n}", kinds[k].data)
            o.location, o.rotation_euler = (min(x, L.X_WEST - 0.36 - 0.75 * s), y, L.Z1 - 0.05), (float(r.normal(0, 0.05)), float(r.normal(0, 0.05)), a)
            o.scale = (s, s, s * float(r.uniform(0.85, 1.2)))
            coll.objects.link(o)
            _twin(o, coll)
            n += 1
    print("  undergrowth:", n, "bushes, each of two plants")


def _twin(o, coll):
    """A second plant in the same hole, turned: nobody sees through one to the other side."""
    q = bpy.data.objects.new(o.name + "b", o.data)
    a, s = o.rotation_euler, o.scale
    q.location, q.rotation_euler, q.scale = (o.location[0] - 0.06, o.location[1] + 0.11, o.location[2]), (-a[0], -a[1], a[2] + 2.1), (s[0] * 0.94, s[1] * 0.94, s[2] * 1.04)
    coll.objects.link(q)




# ------------------------------------------------------------------ ivy on a wall
def _noise1(r, n=9, lo=0.6, hi=6.0):
    """Smooth random function of one variable, about -1 .. 1."""
    f, p, a = np.exp(r.uniform(math.log(lo), math.log(hi), n)), r.uniform(0, 6.28, n), r.uniform(0.5, 1.0, n)
    return lambda x: (np.sin(np.multiply.outer(np.asarray(x, float), f) + p) * a / np.sqrt(f)).sum(-1) * 0.75


def ivy_face(r, u0, u1, top, reach, lib, size=0.052, down=True, dens=1050.0, thick=0.07, clear=None, calm=0.0, floor=0.0, wall=None, stem=None):
    """Ivy on an upright face, coordinates u along, v up, w off the wall. It hangs from the edge v = top (down) or climbs from v = 0 as far as
    reach(u). Leaves overlap like tiles, look outwards and up to the light, tips down; it is thick where it is old, single runners lead away
    from the border. Returns places (n, 3) in u v w, rotation matrices in these axes, sizes, shades and the runners."""
    g, g2, g3 = _noise1(r), _noise1(r, 12, 3, 18), _noise1(r, 12, 4, 25)
    edge = lambda u: np.clip(1 - np.abs((u - (u0 + u1) / 2) / ((u1 - u0) / 2)) ** 3, 0, 1)            # noqa: E731
    hang = lambda u: np.maximum(0, reach * edge(u) * (0.55 + 0.25 * calm + (1 - 0.6 * calm) * (0.45 * g(u) + 0.30 * g2(u))))            # noqa: E731
    n = int((u1 - u0) * (reach * 1.6 + 0.3) * dens)
    u = r.uniform(u0, u1, n)
    v = r.uniform(-0.16 if down else 0.0, reach * 1.6, n)                                   # distance from the root edge, along the wall
    h = hang(u)
    fill = (v < h) & (r.random(n) < np.clip(1.25 - 0.75 * np.clip(v, 0, 9) / np.maximum(h, 0.05) + 0.35 * g3(u * 1.3 + v), 0, 1))
    u, v, h = u[fill], v[fill], h[fill]
    old = np.clip(1 - np.maximum(v, 0) / np.maximum(h, 0.02), 0, 1)
    w = 0.012 + thick * old ** 0.7 * np.clip(0.55 + 0.45 * g3(u + 2 * v) + 0.25 * g2(3 * v + u), 0.05, 1.4) * r.random(len(u)) ** 0.5
    sz = size * np.clip(r.lognormal(-0.02, 0.25, len(u)), 0.45, 1.5) * (0.62 + 0.38 * np.clip(old * 3, 0, 1))
    P = np.stack([u, (top - v) if down else v, w], 1)
    if down:                                                 # over the coping: lies on its top, behind the edge
        on = v < 0
        P[on, 1] = top + 0.010 + 0.6 * thick * r.random(on.sum()) ** 0.6 * np.clip(0.6 + 0.4 * g3(u[on]), 0.1, 1)
        P[on, 2] = -(-v[on]) * 1.6 + 0.02
    # runners beyond the border
    runs = []
    for _ in range(int((u1 - u0) * 8)):
        a = float(r.uniform(u0, u1))
        s0 = float(hang(np.array(a))) * 0.7
        if s0 < 0.04:
            continue
        ln = float(r.gamma(2.2, 0.10))
        m = max(3, int(ln / 0.03))
        x = a + np.cumsum(r.normal(0, 0.006, m) + r.normal(0, 0.006))
        y = s0 + np.arange(m) * 0.03
        Q = np.stack([x, (top - y) if down else y, np.full(m, 0.008) + 0.004 * r.random(m)], 1)
        Q = Q[Q[:, 1] > floor + 0.012] if down else Q
        if len(Q) < 3:
            continue
        runs.append(Q)
        k = np.arange(1, len(Q))
        P = np.concatenate([P, Q[k] + np.stack([0.016 * np.where(k % 2, 1, -1), 0 * k, 0.004 + 0 * k], 1)])
        sz = np.concatenate([sz, size * np.linspace(0.75, 0.35, len(k))])
        old = np.concatenate([old, np.linspace(0.1, -0.35, len(k))])
        u = np.concatenate([u, Q[k, 0]])
    if wall is not None:                                      # the stones are rough: leaves and runners stand on the face that is there
        P[:, 2] += wall(P[:, 0], P[:, 1])
    if stem is not None:                                      # a runner holds on to the stone: over what stands out between its points, too
        for q in runs:
            t = np.arange(0, len(q) - 1 + 1e-6, 0.25)
            w = stem(*(np.interp(t, np.arange(len(q)), q[:, c]) for c in (0, 1)))
            q[:, 2] = [w[max(0, 4 * i - 4):4 * i + 5].max() + 0.0029 for i in range(len(q))]
    if clear is not None or down:
        ok = (P[:, 1] > floor + 0.03) if down else np.ones(len(P), bool)
        ok &= clear(P) if clear is not None else True
        P, sz, old, u = P[ok], sz[ok], old[ok], u[ok]
    n = len(P)
    tipdir = r.normal(0, 0.75, n)
    x = unit(np.stack([np.sin(tipdir), -np.cos(tipdir), r.normal(0.10, 0.16, n)], 1))
    up = unit(np.stack([r.normal(0, 0.26, n), r.normal(0.42, 0.24, n), np.ones(n)], 1))
    lying = down & (P[:, 1] > top + 0.004)
    up[lying] = unit(np.stack([r.normal(0, 0.25, lying.sum()), np.ones(lying.sum()), r.normal(0.25, 0.25, lying.sum())], 1))
    x[lying] = unit(np.stack([r.normal(0, 0.8, lying.sum()), r.normal(0, 0.1, lying.sum()), r.normal(0.5, 0.7, lying.sum())], 1))
    shade = -0.75 + 0.45 * np.clip(-old, 0, 1) * 3 + 0.18 * g(u) + r.normal(0, 0.28, n)
    idx = r.choice(9, n, p=(.13, .13, .13, .13, .13, .13, .17, .03, .02)) * lib["poses"]
    return P, frames(x, up), sz, shade, idx, runs


def ivy_wall(name, coll, r, lib, O, eu, en, pieces, seed):
    """Ivy in several pieces on one wall: O corner, eu along, en off the wall; pieces: keyword sets of ivy_face."""
    import wind
    M = np.stack([np.asarray(eu, float), np.array([0, 0, 1.0]), np.asarray(en, float)], 1)
    F, b = None, MB(seed)
    flip = np.linalg.det(M) < 0
    for kw in pieces:
        P, R, sz, sh, idx, runs = ivy_face(r, lib=lib, **kw)
        Rw = np.einsum("ij,njk->nik", M, R)
        if flip:
            Rw[:, :, 1] *= -1
        G_ = _still(P @ M.T + O, Rw, idx, sh, sz)
        F = G_ if F is None else _join(F, G_)
        for q in runs:
            b.tube(q @ M.T + O, np.linspace(0.0024, 0.0011, len(q)), "bark_shoot", 4, caps=False)
    wind.store(scatter(name, lib, F, coll), wind.small(F, 0.75, seed))
    b.obj(name + "_runners", coll)
    print("  ivy", name, len(F["P"]))


def face_of(coll, O, eu, en, reach=0.30):
    """The built surface behind the plane O, eu, z as a function: distance off the plane at u, v (rays against the walls that stand there)."""
    bpy.context.view_layer.update()
    O, eu, en = (np.asarray(a, float) for a in (O, eu, en))
    near = []
    for o in coll.all_objects:
        if o.type == "MESH" and len(o.data.polygons) and "rig" not in o and not o.name.startswith(("ivy", "tree", "plant", "park_tree", "fly_", "weed", "moss", "fallen")):
            B = np.array([o.matrix_world @ mathutils.Vector(q) for q in o.bound_box]) - O
            if (B @ en).min() < reach and (B @ en).max() > -reach:
                near.append((o, o.matrix_world.inverted(), (B @ eu).min(), (B @ eu).max(), B[:, 2].min(), B[:, 2].max()))

    def f(u, v):
        out = np.zeros(len(u))
        for i, (a, b) in enumerate(zip(u, v)):
            p = mathutils.Vector(O + a * eu + (0, 0, b) + reach * en)
            best = None
            for o, Mi, u0, u1, z0, z1 in near:
                if u0 <= a <= u1 and z0 <= b <= z1:
                    q = Mi @ p
                    ok, hit, _, _ = o.ray_cast(q, (Mi.to_3x3() @ mathutils.Vector(-en)).normalized(), distance=2 * reach)
                    if ok and (best is None or (hit - q).length < best):
                        best = (hit - q).length
            out[i] = reach - best if best is not None else 0.0
        return out
    return f


def climbers(coll):
    """Ivy that hangs from the park over its wall, and one plant that came up between pavement and terrace wall."""
    lib = single()
    r = np.random.default_rng(770)
    x = L.X_WEST
    park = face_of(coll, (x, 0, 0), (0, 1, 0), (1, 0, 0))
    foot = 0.112                                              # top of the pavement under the park wall
    kw = [dict(u0=-8.6, u1=-4.5, reach=0.50, dens=760, size=0.060), dict(u0=-10.6, u1=-9.5, reach=0.26, dens=620, size=0.052), dict(u0=-14.0, u1=-10.9, reach=0.42, dens=760, size=0.060),
          dict(u0=-20.8, u1=-15.6, reach=0.62, dens=620, size=0.066), dict(u0=-29.4, u1=-24.2, reach=0.55, dens=420, size=0.080)]
    ivy_wall("ivy_park", coll, r, lib, (x, 0, 0), (0, 1, 0), (1, 0, 0), [dict(k, top=0.95, floor=foot, stem=park) for k in kw], 471)
    zf = L.Z1
    O, eu, en = (L.X_SQ, 0, zf), (0, 1, 0), (-1, 0, 0)
    stones = face_of(coll, O, eu, en)
    ivy_wall("ivy_terrace", coll, r, lib, O, eu, en, [dict(u0=-7.9, u1=-5.2, top=0, reach=1.05, down=False, dens=1000, calm=1.0, wall=stones, stem=stones, clear=lambda P: P[:, 1] < L.Z2 + 0.45 - L.COPING - zf - 0.02)], 472)


def build(coll):
    planters(coll)
    park(coll)
    climbers(coll)
