"""Houses round the square: fronts with recessed windows, sills, cornices, roofs, doors and shop fronts; the glazed entrance of the main building."""
import math
import os

import bpy
import numpy as np

import bl
import layout as L
import units  # noqa: F401  (its materials)
from bl import MATS, MB, Nodes, pbr, plain, unit


UP = np.array([0, 0, 1.0])
TONES = dict(ochre=(0.95, 0.70, 0.40), cream=(1.0, 0.90, 0.72), salmon=(0.96, 0.66, 0.50), white=(1.0, 0.97, 0.90), sage=(0.74, 0.80, 0.66), grey=(0.80, 0.80, 0.78), rose=(0.93, 0.75, 0.66), sand=(0.97, 0.82, 0.60))


def weather(n, c, z0, leak=0.75, soot=0.5):
    """What years of rain leave on a front: streaks below sills, ledges and gutters (the `tint` of the wall's points is 1 right under an
    edge that drips and falls to 0 below it, 2 .. 3 beside a leaking pipe), splash water and damp at the foot, soot where the rain never washes."""
    p = n.pos()
    s = n.new("ShaderNodeSeparateXYZ", {0: p})
    t = n.attr("tint")
    run = n.math("ADD", s.outputs[0], s.outputs[1])           # along the wall, whichever way it faces
    d = bl.tex_files("acg/Leaking008_2K")["opacity"]
    v = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", run, 0.52), 1: n.ramp(t, 0.0, 1.0, 0.86, 0.10)})
    m = n.ramp(n.img(d, v.outputs[0], True), 0.04, 0.62)
    m = n.math("MULTIPLY", m, n.ramp(t, 0.02, 0.45))
    fine = n.noise(1.0, n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", run, 9.0), 1: n.math("MULTIPLY", s.outputs[2], 0.35)}).outputs[0], 5, 0.7)
    rain = n.math("MULTIPLY", n.ramp(fine, 0.50, 0.80), 0.30)
    low = n.noise(1.6, detail=6, rough=0.62)
    foot = n.ramp(n.math("ADD", n.math("SUBTRACT", s.outputs[2], z0), n.ramp(low, 0.25, 0.75, -0.42, 0.42)), 0.05, 0.95, 0.80, 0.0)
    old = n.img(bl.tex_files("acg/Plaster007_2K")["color"], n.uv(4.7, 0.0, (0.31, 0.17)))
    c = n.mix(c, old, soot, "MULTIPLY")
    c = n.mix(c, n.mix(c, (0.23, 0.205, 0.165), 1.0, "MULTIPLY"), n.math("MAXIMUM", n.math("MULTIPLY", m, leak), n.math("MAXIMUM", rain, foot)))
    return c, low


def _plaster(tone, z0):
    def build(m):
        n = Nodes(m)
        f = bl.tex_files("ph/painted_plaster_wall_2k")
        g = bl.tex_files("ph/plastered_wall_2k")
        v = n.uv(3.1)
        c = n.hsv(n.img(f["color"], v), s=0.15, v=1.12)
        c = n.mix(c, n.hsv(n.img(f["color"], n.uv(11.0, 0.5)), s=0.0, v=1.55), 0.5, "MULTIPLY")
        paint = n.ramp(n.noise(0.35, detail=3), 0.35, 0.65)    # the sun has bleached the paint unevenly
        c = n.mix(c, n.mix(tone, n.hsv(tone if len(tone) == 4 else (*tone, 1.0), s=0.62, v=1.05), paint), 1.0, "MULTIPLY")
        q = n.noise(0.62, detail=9, rough=0.66)
        lost, edge = n.ramp(q, 0.672, 0.680), n.ramp(q, 0.655, 0.673)                                     # paint and finish gone, a dirty rim round it
        c = n.mix(c, n.mix((0.40, 0.355, 0.29), (0.52, 0.47, 0.39), n.ramp(n.noise(14, detail=4), 0.3, 0.7)), lost)
        r2 = n.noise(0.31, n.new("ShaderNodeVectorMath", {0: n.pos(), 1: (3.3, 7.1, 1.9)}, operation="ADD").outputs[0], 7, 0.52)
        mend = n.math("MULTIPLY", n.ramp(r2, 0.640, 0.644), 0.8)                                            # mended later, painted in almost the same tone
        c = n.mix(c, n.mix(c, (0.80, 0.80, 0.78), 1.0, "MULTIPLY"), mend)
        c, _ = weather(n, c, z0)
        h = n.math("MULTIPLY_ADD", lost, -0.35, n.noise(0.7, detail=2))
        nn = n.bump(n.math("SUBTRACT", h, n.math("MULTIPLY", edge, 0.10)), 0.018, 0.35, n.normal(g["normal"], n.uv(1.6), 0.9))
        n.bsdf(c, 0.88, 0.0, nn, Specular_IOR_Level=0.25)
    return build


for _k, _t in TONES.items():
    MATS["pl_" + _k] = _plaster(_t, L.Z1)
    MATS["pls_" + _k] = _plaster(_t, L.Z2)


def _ashlar(val, sat, nstr, z0):
    """Sandstone front: every block its own shade, weathered like the plaster."""
    def build(m):
        n = Nodes(m)
        f = bl.tex_files("ph/sandstone_blocks_08_2k")
        v = n.uv(3.0)
        c = n.hsv(n.img(f["color"], v), s=sat, v=n.math("ADD", val, n.ramp(n.noise(0.9, detail=5), 0.3, 0.7, -0.16, 0.12)))
        rough = n.img(bl.tex_files("ph/plastered_wall_03_2k")["color"], n.uv(1.9, 0.3))                     # crust and flaking of old stone
        c = n.mix(c, n.hsv(rough, s=0.35, v=1.75), 0.55, "MULTIPLY")
        c, _ = weather(n, c, z0, 0.8, 0.55)
        n.bsdf(c, 0.86, 0.0, n.bump(n.noise(38, detail=6, rough=0.7), 0.0025, 0.6, n.normal(f["normal"], v, nstr)), Specular_IOR_Level=0.25)
    return build


MATS["ashlar"] = _ashlar(1.72, 0.42, 1.3, L.Z2)
MATS["ashlar_top"] = _ashlar(1.80, 0.34, 0.8, L.Z2)


def _window(coat=True):
    """Glass with a room behind it that shifts against the frame as one moves (parallax in the shader, no geometry): net curtains, side
    curtains, blinds let down to different heights, a plant or a lamp on the sill, a lighter wall in the depth. uv = metres from the middle
    of the sill; `tint` picks the flat."""
    def build(m):
        n = Nodes(m)
        uv = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
        x, y, t = uv.outputs[0], uv.outputs[1], n.attr("tint")
        rnd = lambda k: n.math("FRACT", n.math("MULTIPLY", t, k))                                          # noqa: E731
        r1, r2, r3, r4, r5 = (rnd(k) for k in (37.7, 91.3, 173.9, 311.1, 523.7))
        geo = n.new("ShaderNodeNewGeometry")
        nor, inc = geo.outputs["True Normal"], geo.outputs["Incoming"]
        u = n.new("ShaderNodeVectorMath", {0: (0, 0, 1), 1: nor}, operation="CROSS_PRODUCT").outputs[0]
        dot = lambda a, b: n.new("ShaderNodeVectorMath", {0: a, 1: b}, operation="DOT_PRODUCT").outputs["Value"]           # noqa: E731
        ci = n.math("MAXIMUM", dot(inc, nor), 0.16)
        cu, cz = n.math("DIVIDE", dot(inc, u), ci), n.math("DIVIDE", n.new("ShaderNodeSeparateXYZ", {0: inc}).outputs[2], ci)
        at = lambda d: (n.math("MULTIPLY_ADD", cu, -d, x), n.math("MULTIPLY_ADD", cz, -d, y))                # noqa: E731
        # the room: back wall 3 m deep with furniture and a door, ceiling and floor
        x3, y3 = at(3.0)
        wall = n.ramp(n.noise(1.0, n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY_ADD", x3, 0.9, n.math("MULTIPLY", t, 77.0)), 1: n.math("MULTIPLY", y3, 0.5)}).outputs[0], 1), 0.40, 0.60)
        room = n.mix((0.010, 0.0095, 0.009), (0.060, 0.050, 0.038), wall)
        up = n.ramp(y3, 1.75, 1.95)                             # ceiling, lit from the window
        room = n.mix(room, (0.085, 0.080, 0.072), n.math("MULTIPLY", up, 0.8))
        room = n.mix(room, (0.006, 0.0055, 0.005), n.ramp(y3, -0.55, -0.85))
        lampx = n.math("SUBTRACT", x3, n.ramp(r4, 0.0, 1.0, -1.2, 1.2))
        lampd = n.math("SQRT", n.math("ADD", n.math("MULTIPLY", lampx, lampx), n.math("POWER", n.math("SUBTRACT", y3, 1.25), 2.0)))
        room = n.mix(room, (0.9, 0.55, 0.24), n.math("MULTIPLY", n.ramp(lampd, 0.16, 0.10), n.math("GREATER_THAN", r5, 0.90)))
        # on the sill inside: pots with leaves
        xs, ys = at(0.13)
        leaf = n.noise(9.0, n.new("ShaderNodeCombineXYZ", {0: xs, 1: ys, 2: n.math("MULTIPLY", t, 31.0)}).outputs[0], 4, 0.6)
        tall = n.ramp(n.noise(3.2, n.new("ShaderNodeCombineXYZ", {0: xs, 1: n.math("MULTIPLY", t, 63.0)}).outputs[0], 0), 0.42, 0.62, -0.10, 0.52)
        pot = n.math("MULTIPLY", n.ramp(n.math("SUBTRACT", n.math("MULTIPLY_ADD", leaf, 0.5, ys), tall), 0.27, 0.24), n.math("GREATER_THAN", r4, 0.60))
        room = n.mix(room, n.mix((0.020, 0.040, 0.012), (0.060, 0.095, 0.030), leaf), pot)
        # curtains 9 cm behind the glass
        x1, y1 = at(0.09)
        side = n.math("ABSOLUTE", n.math("ADD", x1, n.ramp(r3, 0.0, 1.0, -0.10, 0.10)))
        wob = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", x1, 13.0), 1: n.math("MULTIPLY_ADD", y1, 0.35, n.math("MULTIPLY", t, 50.0))})
        fold = n.noise(1.0, wob.outputs[0], 3, 0.6)
        open_ = n.ramp(r1, 0.10, 0.90, 0.06, 0.62)              # beyond 0.55: no curtain to be seen
        gather = n.math("MULTIPLY", n.ramp(y1, 0.35, 1.1, 0.10, 0.0), n.math("GREATER_THAN", r2, 0.55))        # tied back halfway up
        cur = n.ramp(n.math("SUBTRACT", n.math("MULTIPLY_ADD", fold, 0.06, side), n.math("ADD", open_, gather)), 0.0, 0.012)
        dye = n.new("ShaderNodeValToRGB", {0: r3})
        dye.color_ramp.interpolation = "CONSTANT"
        e = dye.color_ramp.elements
        cs = [(0.0, (0.60, 0.58, 0.53)), (0.35, (0.46, 0.40, 0.30)), (0.55, (0.62, 0.61, 0.59)), (0.75, (0.30, 0.13, 0.085)), (0.84, (0.20, 0.25, 0.27)), (0.92, (0.52, 0.42, 0.20))]
        while len(e) < len(cs):
            e.new(0.5)
        for q, (p, c) in zip(e, cs):
            q.position, q.color = p, (*c, 1)
        cloth = n.mul(dye.outputs[0], n.ramp(fold, 0.25, 0.75, 0.28, 1.0))
        c = n.mix(room, cloth, n.math("MULTIPLY", cur, 0.75))
        net = n.math("MULTIPLY", n.math("LESS_THAN", r2, 0.34), n.math("LESS_THAN", y1, n.ramp(r5, 0.45, 0.55, 0.72, 3.0)))      # net curtain, half or full height
        c = n.mix(c, n.mul((0.62, 0.62, 0.60, 1.0), n.ramp(fold, 0.3, 0.7, 0.55, 1.0)), n.math("MULTIPLY", net, 0.55))
        # roller blind outside the curtain, let down to where it stopped
        y0 = at(0.02)[1]
        hang = n.ramp(r2, 0.72, 1.0, 1.9, 0.15)
        blind = n.math("GREATER_THAN", n.math("ADD", y0, n.math("MULTIPLY", x, n.ramp(r3, 0.0, 1.0, -0.018, 0.018))), hang)
        slat = n.ramp(n.math("SINE", n.math("MULTIPLY", y0, 150.0)), -0.9, 0.6, 0.45, 1.0)
        c = n.mix(c, n.mul(n.mix((0.46, 0.44, 0.39), (0.30, 0.30, 0.29), n.math("GREATER_THAN", r4, 0.5)), slat), n.math("MULTIPLY", blind, 0.9))
        if coat:
            wave = n.math("ADD", n.noise(0.55, detail=1), n.math("MULTIPLY", n.noise(3.1, detail=2), 0.10))
            smear = n.ramp(n.noise(5, detail=7, rough=0.7), 0.35, 0.80)
            c = n.mix(c, (0.22, 0.21, 0.19), n.math("MULTIPLY", smear, n.ramp(y, 0.35, 0.05, 0.05, 0.30)))      # dust, more of it above the sill
            n.bsdf(c, n.ramp(smear, 0.0, 1.0, 0.010, 0.075), 0.0, n.bump(wave, 0.010, 0.35), Specular_IOR_Level=0.75, Coat_Weight=1.0, Coat_Roughness=0.01, Coat_IOR=1.5)
        else:
            n.bsdf(n.mul(c, 0.55), 0.9, Specular_IOR_Level=0.1)
    return build


MATS["window"] = _window()
MATS["window_open"] = _window(False)
bl.pane("pane")
pbr("trim", "ph/plastered_wall_03_2k", 2.4, val=1.45, sat=0.35, macro=0.08, nstr=0.5, dirt=0.35, tone=(1.0, 0.95, 0.86))
def _plinth(m):
    """Granite at the foot of the houses: soil that the rain throws up, dust in its pores, runs, a green edge where it never dries."""
    n = Nodes(m)
    q = bl.tex_files("acg/Granite005B_2K")
    c = n.hsv(n.img(q["color"], n.uv(0.6)), s=0.35, v=n.ramp(n.noise(0.7, detail=4), 0.3, 0.7, 0.46, 0.62))
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    z = p.outputs[2]
    foot = n.math("MULTIPLY_ADD", n.math("GREATER_THAN", z, L.Z2 - 0.06), L.Z2 - L.Z1, L.Z1)
    h = n.math("SUBTRACT", z, foot)
    g = n.noise(4.5, detail=8, rough=0.7)
    soil = n.ramp(n.math("ADD", h, n.ramp(g, 0.3, 0.7, -0.10, 0.10)), 0.20, 0.0, 0.0, 0.78)
    c = n.mix(c, n.mix(c, (0.36, 0.30, 0.225, 1.0), 1.0, "MULTIPLY"), soil)
    c = n.mix(c, (0.050, 0.060, 0.026, 1.0), n.math("MULTIPLY", n.ramp(n.math("ADD", h, n.ramp(g, 0.3, 0.7, -0.03, 0.03)), 0.035, 0.0), n.ramp(n.noise(1.3, detail=3), 0.45, 0.6, 0.0, 0.8)))
    a = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", n.math("ADD", p.outputs[0], p.outputs[1]), 7.0), 1: n.math("MULTIPLY", z, 0.8)}).outputs[0]
    t = n.noise(1.0, a, 5, 0.65)
    c = n.mix(c, n.mix(c, (0.42, 0.40, 0.36, 1.0), 1.0, "MULTIPLY"), n.ramp(t, 0.50, 0.72, 0.0, 0.55))
    c, r, nn, sp = n.rain(c, 0.62, n.normal(q["normal"], n.uv(0.6), 0.5), porous=0.6, foot=L.Z1, run=n.ramp(t, 0.62, 0.8, 0.0, 0.5), spec=0.4)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["plinth"] = _plinth


def _awning(col):
    """Awning cloth after some summers: bleached, water marks that run down with the slope, soot and a green shade towards the wall and the hem."""
    def build(m):
        n = Nodes(m)
        p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
        a = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", n.math("ADD", p.outputs[0], p.outputs[1]), 9.0), 1: n.math("MULTIPLY", p.outputs[2], 2.2)}).outputs[0]
        t, g = n.noise(1.0, a, 6, 0.65), n.noise(2.6, detail=7, rough=0.65)
        c = n.mix((*col, 1.0), (0.40, 0.36, 0.30, 1.0), n.ramp(g, 0.3, 0.75, 0.05, 0.30))
        c = n.mix(c, n.mix(c, (0.40, 0.39, 0.31, 1.0), 1.0, "MULTIPLY"), n.ramp(t, 0.46, 0.74, 0.06, 0.62))
        c = n.mix(c, n.mix(c, (0.34, 0.36, 0.25, 1.0), 1.0, "MULTIPLY"), n.ramp(g, 0.56, 0.74, 0.0, 0.55))
        c, r, nn, sp = n.rain(c, 0.88, None, porous=0.7, run=n.ramp(t, 0.6, 0.8, 0.0, 0.4), spec=0.3)
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    return build

pbr("rooftile", "ph/clay_roof_tiles_02_2k", 3.6, val=0.62, sat=0.72, macro=0.14, nstr=1.0, dirt=0.4)
pbr("roofslate", "ph/roof_slates_02_2k", 3.0, val=0.42, sat=0.4, macro=0.12, nstr=1.0, tone=(0.86, 0.92, 1.0))
plain("frame_white", (0.66, 0.65, 0.61), 0.42, noise=0.10, scale=9, bump=0.0004, bscale=90)
plain("frame_green", (0.030, 0.062, 0.045), 0.40, noise=0.10, scale=9)
plain("frame_brown", (0.085, 0.045, 0.024), 0.45, noise=0.12, scale=9)
plain("shutter_green", (0.045, 0.090, 0.066), 0.55, noise=0.14, scale=7, tintk=0.2)
plain("shutter_blue", (0.085, 0.125, 0.150), 0.55, noise=0.14, scale=7, tintk=0.2)
plain("shutter_brown", (0.13, 0.070, 0.038), 0.55, noise=0.14, scale=7, tintk=0.2)
plain("zinc", (0.30, 0.31, 0.32), 0.48, 0.8, noise=0.18, scale=6)
plain("copper", (0.15, 0.085, 0.055), 0.5, 0.7, noise=0.20, scale=6, wear=(0.10, 0.19, 0.15))
plain("bronze", (0.075, 0.058, 0.042), 0.38, 0.75, noise=0.10, scale=12)
plain("brass", (0.52, 0.36, 0.14), 0.28, 1.0, noise=0.10, scale=30)
pbr("door_wood", "acg/Wood049_1K", 0.9, val=0.42, sat=0.9, macro=0.05, tone=(0.75, 0.52, 0.36), spec=0.5)
plain("letters", (0.045, 0.038, 0.030), 0.35, 0.8, noise=0.08, scale=30)
plain("enamel", (0.010, 0.050, 0.20), 0.16, noise=0.03, scale=20, Coat_Weight=0.5)
plain("enamel_white", (0.80, 0.80, 0.77), 0.18, noise=0.03, scale=20)
MATS["awning_red"], MATS["awning_cream"] = _awning((0.27, 0.045, 0.035)), _awning((0.60, 0.55, 0.44))
plain("terracotta", (0.36, 0.135, 0.065), 0.8, noise=0.10, scale=14)
MATS["box_leaf"] = lambda m: _petal(m, (0.045, 0.095, 0.020), 0.35)
MATS["box_flower"] = lambda m: _petal(m, (0.55, 0.030, 0.035), 0.25)


def _petal(m, c, trans):
    n = Nodes(m)
    q = n.hsv((*c, 1.0), h=n.math("MULTIPLY_ADD", n.attr("tint"), 0.018, 0.5), v=n.math("MULTIPLY_ADD", n.attr("tint"), 0.22, 1.0))
    n.surface(n.new("ShaderNodeMixShader", {0: trans, 1: n.bsdf(q, 0.55, link=False, Specular_IOR_Level=0.3), 2: n.new("ShaderNodeBsdfTranslucent", {0: n.hsv(q, v=1.5)})}))


pbr("slate", "ph/roof_slates_02_2k", 5.0, val=0.34, sat=0.3, macro=0.12, nstr=0.3, tone=(0.95, 0.97, 1.0), rain=dict(porous=0.5))
plain("dark_room", (0.030, 0.024, 0.020), 0.8, noise=0.1, scale=2)
pbr("brick", "ph/white_sandstone_bricks_03_2k", 1.6, val=0.55, sat=0.8, macro=0.1, tone=(1.0, 0.62, 0.45))


class Face:
    """A front: o = its lower left corner seen from outside, n = outward normal; a runs to the right, z up, d outward."""

    def __init__(self, b, o, n):
        self.b, self.o, self.n = b, np.asarray(o, float), np.asarray(n, float)
        self.u = np.cross(UP, self.n)
        self.R = np.stack([self.u, -self.n, UP], 1)

    def P(self, a, z, d=0.0):
        return self.o + a * self.u + z * UP + d * self.n

    def quad(self, a0, a1, z0, z1, d, m, uv=None, tint=0.0):
        self.b.quad([self.P(a0, z0, d), self.P(a1, z0, d), self.P(a1, z1, d), self.P(a0, z1, d)], m, uv if uv is not None else [(a0, z0), (a1, z0), (a1, z1), (a0, z1)], tint, uvoff=False)

    def box(self, a0, a1, z0, z1, d0, d1, m, r=0.004, tint=0.0):
        self.b.box(self.P((a0 + a1) / 2, (z0 + z1) / 2, (d0 + d1) / 2), ((a1 - a0) / 2, (d1 - d0) / 2, (z1 - z0) / 2), m, r, self.R, tint)

    def wall(self, a0, a1, z0, z1, holes, m, low=None, zlow=0.0, drips=(), pipes=()):
        """Wall with openings [(a0, a1, z0, z1)]; the strip below zlow in another material. drips: edges [(a0, a1, z, length, strength)]
        from which dirty water runs down the wall; pipes: places where a downpipe has leaked."""
        E = 0.13
        cut = [q for d in drips for q in (d[0] - E, d[0], d[1], d[1] + E)] + [q for p in pipes for q in (p - 0.22, p, p + 0.22)]
        A = sorted({a0, a1, *[h[k] for h in holes for k in (0, 1)], *[min(a1, max(a0, q)) for q in cut]})
        Z = sorted({z0, z1, *[h[k] for h in holes for k in (2, 3)], *([zlow] if low else []), *[min(z1, max(z0, q)) for d in drips for q in (d[2], d[2] - d[3])]})
        A = [q for i, q in enumerate(A) if i == 0 or q - A[i - 1] > 1e-5]
        Z = [q for i, q in enumerate(Z) if i == 0 or q - Z[i - 1] > 1e-5]

        def wet(a, z, up):                                    # `up`: value just below an edge, not just above it
            t = 0.0
            for d in drips:
                if z <= d[2] + (1e-4 if up else -1e-4):
                    t = max(t, d[4] * min(1.0, max(0.0, 1 - (d[0] - a) / E), max(0.0, 1 - (a - d[1]) / E)) * max(0.0, 1 - (d[2] - z) / d[3]))
            for p in pipes:
                t = max(t, 0.55 * max(0.0, 1 - abs(a - p) / 0.22))
            return t
        for p, q in zip(A[:-1], A[1:]):
            for s, t in zip(Z[:-1], Z[1:]):
                if any(h[0] - 1e-6 < (p + q) / 2 < h[1] + 1e-6 and h[2] - 1e-6 < (s + t) / 2 < h[3] + 1e-6 for h in holes):
                    continue
                self.quad(p, q, s, t, 0.0, low if low and t <= zlow + 1e-6 else m, tint=np.array([wet(p, s, False), wet(q, s, False), wet(q, t, True), wet(p, t, True)]))

    def reveal(self, a0, a1, z0, z1, d, m, floor=True):
        P = self.P
        for q in (((a0, z0), (a0, z1)), ((a1, z1), (a1, z0)), ((a0, z1), (a1, z1))) + ((((a1, z0), (a0, z0)),) if floor else ()):
            (a, s), (c, t) = q
            v = [P(a, s, 0), P(a, s, -d), P(c, t, -d), P(c, t, 0)]
            ln = abs(a - c) + abs(s - t)
            self.b.quad(v, m, [(0, 0), (d, 0), (d, ln), (0, ln)])

    def window(self, a, z, w, h, frame="frame_white", wall="trim", depth=0.17, bars=1, trim=0.13, head=0.0, sill="trim", shutters=None, r=None, arch=False, still=False):
        """Window with the middle of its sill at (a, z). Some stand open or tilted, some have their shutters closed or not quite back."""
        r = r or self.b.r
        a0, a1, z1 = a - w / 2, a + w / 2, z + h
        self.reveal(a0, a1, z, z1, depth + 0.03, wall)
        f, d0, d1 = 0.055, -depth - 0.03, -depth + 0.035
        self.box(a0, a0 + f, z, z1, d0, d1, frame)
        self.box(a1 - f, a1, z, z1, d0, d1, frame)
        self.box(a0 + f, a1 - f, z1 - f, z1, d0, d1, frame)
        self.box(a0 + f, a1 - f, z, z + f + 0.015, d0, d1, frame)
        t = float(r.uniform(0, 1))
        shut = shutters and not still and r.random() < 0.10
        tall = h > 1.5
        zt = z + h * 0.70 if tall else z1 - f
        self.box(a - 0.05, a + 0.05, z + f + 0.015, zt, d0, d1 + 0.012, frame)
        if tall:
            self.box(a0 + f, a1 - f, zt, zt + 0.055, d0, d1 + 0.008, frame)
        ed = -depth - 0.005
        q = float(r.random())
        mode = {} if still or shut or q > 0.17 else {(-1 if q < 0.085 else 1): ("tilt" if q % 0.02 < 0.013 else "turn")}
        for s in (-1, 1):
            p0, p1 = sorted((a + s * 0.05, a + s * (w / 2 - f)))
            zb = z + f + 0.0152
            if s not in mode:
                for k in range(bars):
                    zz = z + f + (zt - z - f) * (k + 1) / (bars + 1)
                    self.box(p0, p1, zz - 0.013, zz + 0.013, d0 + 0.02, d1 - 0.012, frame, r=0.003)
                continue
            lw, lh = p1 - p0 - 0.004, zt - zb - 0.004         # this sash is open: its own frame, turned about its hinge
            if mode[s] == "tilt":
                R, o, x0 = self.R @ bl.rx(-math.radians(r.uniform(6, 9))), self.P(p0 + 0.002, zb + 0.002, -depth), 0.0
            else:
                R = self.R @ bl.rz(s * -math.radians(r.uniform(28, 78)) * -1.0)
                o, x0 = self.P(p1 - 0.002 if s > 0 else p0 + 0.002, zb + 0.002, -depth), (-lw if s > 0 else 0.0)
            g, e = 0.042, 0.018
            for c, hh in (((x0 + g / 2, 0, lh / 2), (g / 2, e, lh / 2)), ((x0 + lw - g / 2, 0, lh / 2), (g / 2, e, lh / 2)), ((x0 + lw / 2, 0, g / 2), (lw / 2 - g, e, g / 2)), ((x0 + lw / 2, 0, lh - g / 2), (lw / 2 - g, e, g / 2)),
                          *[((x0 + lw / 2, 0, lh * (k + 1) / (bars + 1)), (lw / 2 - g, 0.010, 0.012)) for k in range(bars)]):
                self.b.box(o + R @ np.array(c), hh, frame, 0.003, R)
            v = np.array([o + R @ np.array(c) for c in ((x0 + g, 0, g), (x0 + lw - g, 0, g), (x0 + lw - g, 0, lh - g), (x0 + g, 0, lh - g))])
            self.b.quad(v, "pane")
            m = 0.35                                          # what one sees through the gap
            self.quad(a0 - m, a1 + m, z - m, z1 + m, -depth - 0.62, "window_open", [(-w / 2 - m, -m), (w / 2 + m, -m), (w / 2 + m, h + m), (-w / 2 - m, h + m)], t)
        for s, (p, q, c, e) in zip((-1, 1, 0), [(a0 + f, a - 0.05, z + f, zt), (a + 0.05, a1 - f, z + f, zt)] + ([(a0 + f, a1 - f, zt + 0.05, z1 - f)] if tall else [])):
            if s in mode:
                continue
            k = self.b.r.normal(0, 0.0022, 3)                # panes never hang exactly parallel
            uv = [(p - a, c - z), (q - a, c - z), (q - a, e - z), (p - a, e - z)]
            v = np.array([self.P(p, c, ed), self.P(q, c, ed), self.P(q, e, ed), self.P(p, e, ed)])
            self.b.raw(v, np.array([[0, 1, 2, 3]]), "window", uv, np.tile(unit(self.n + k), (4, 1)), t, uvoff=False)
        if sill:
            self.box(a0 - 0.05, a1 + 0.05, z - 0.055, z - 0.001, -depth + 0.02, 0.065, sill, r=0.006)
        if trim:
            for p, q in ((a0 - trim, a0 - 0.001), (a1 + 0.001, a1 + trim)):
                self.box(p, q, z + 0.001, z1, 0.001, 0.030, wall, r=0.005)
            self.box(a0 - trim, a1 + trim, z1 + 0.001, z1 + trim * 1.15, 0.001, 0.036, wall, r=0.005)
        if head:
            self.box(a0 - trim - 0.05, a1 + trim + 0.05, z1 + trim * 1.15 + 0.001, z1 + trim * 1.15 + 0.07, 0.001, head, wall, r=0.008)
        if shutters:
            tn = float(r.uniform(-1, 1))
            for s in (-1, 1):
                if r.random() < 0.03 or not shut and not 0.03 < a + s * (w + trim) < getattr(self, "wide", 1e9) - 0.03:
                    continue                                  # taken down, never put back; or no room beside the neighbour's house
                q = w / 2 - 0.01
                if shut:
                    self.shutter(min(a, a + s * w / 2) + 0.004, max(a, a + s * w / 2) - 0.004, z + 0.004, h - 0.008, shutters, tn, -0.050)
                    continue
                th = math.radians(float(r.choice([r.uniform(0.5, 3.0), r.uniform(4, 11), r.uniform(60, 82)], p=[0.62, 0.32, 0.06]) if not still else 1.0))
                G = Face(self.b, self.P(a + s * (w / 2 + trim + 0.012), 0.0), self.n * math.cos(th) - s * self.u * math.sin(th))
                G.shutter(*sorted((0.0, s * q)), z + float(r.normal(0, 0.004)), h, shutters, tn + float(r.normal(0, 0.15)), 0.0)

    def shutter(self, e0, e1, z, h, m, tn, d):
        """Louvred leaf from e0 to e1, its back 12 mm + d before the plane."""
        z1 = z + h
        for p in ((e0, e0 + 0.055), (e1 - 0.055, e1)):
            self.box(*p, z, z1, d + 0.012, d + 0.045, m, r=0.003, tint=tn)
        for p in ((z, z + 0.075), (z + h * 0.48, z + h * 0.48 + 0.07), (z1 - 0.075, z1)):
            self.box(e0 + 0.055, e1 - 0.055, *p, d + 0.012, d + 0.043, m, r=0.003, tint=tn)
        k = int(h / 0.052)
        for i in range(k):
            zz = z + 0.075 + (h - 0.15) * i / k
            y = [self.P(e0 + 0.055, zz, d + 0.040), self.P(e1 - 0.055, zz, d + 0.040), self.P(e1 - 0.055, zz + 0.055, d + 0.016), self.P(e0 + 0.055, zz + 0.055, d + 0.016)]
            self.b.quad(y, m, None, tn + (0.0 if self.b.r.random() > 0.03 else -0.8))

    def cornice(self, a0, a1, z, prof, m):
        """Moulding: prof = [(z above, how far it stands out)] stepwise."""
        for (h0, d0), (h1, _) in zip(prof[:-1], prof[1:]):
            self.box(a0, a1, z + h0, z + h1 - 0.0005, 0.001, d0, m, r=0.007)

    def door(self, a, z, w, h, m="door_wood", frame="trim", r=None, step=True):
        a0, a1, z1 = a - w / 2, a + w / 2, z + h
        self.reveal(a0, a1, z, z1, 0.22, frame)
        self.box(a0, a1, z + h - 0.42, z + h - 0.36, -0.20, -0.12, m)
        self.quad(a0 + 0.001, a1 - 0.001, z + h - 0.36, z1, -0.16, "window", [(-w / 2, 0.3), (w / 2, 0.3), (w / 2, 0.66), (-w / 2, 0.66)], 0.3)
        q = w / 2 if w > 1.25 else w
        for k in range(int(round(w / q))):
            p = a0 + k * q
            self.box(p + 0.004, p + q - 0.004, z + 0.012, z + h - 0.424, -0.20, -0.15, m, r=0.004)
            for zz, hh in ((z + 0.18, 0.62), (z + 0.92, (h - 0.42) - 1.10)):
                self.box(p + 0.12, p + q - 0.12, zz, zz + hh, -0.1495, -0.132, m, r=0.010)
        self.b.rev([(0.011, 0), (0.011, 0.045), (0.028, 0.055), (0.030, 0.07), (0.022, 0.085), (0.0001, 0.088)], "brass", 20, c=self.P(a + 0.07 if q < w else a1 - 0.09, z + 1.05, -0.1495), R=np.stack([self.u, UP, self.n], 1) @ np.diag([1, 1, 1.0]))
        if step:
            self.box(a0 - 0.02, a1 + 0.02, z - 0.1592, z + 0.010, 0.002, 0.18, "plinth", r=0.010)
        self.box(a0 + 0.001, a1 - 0.001, z - 0.02, z + 0.010, -0.21, 0.001, "plinth", r=0.002)
        for p, e in ((a0 - 0.16, a0 - 0.001), (a1 + 0.001, a1 + 0.16)):
            self.box(p, e, z + 0.011, z1, 0.001, 0.045, frame, r=0.006)
        self.box(a0 - 0.16, a1 + 0.16, z1 + 0.001, z1 + 0.20, 0.001, 0.055, frame, r=0.006)
        self.box(a0 - 0.24, a1 + 0.24, z1 + 0.2005, z1 + 0.28, 0.001, 0.16, frame, r=0.010)


# ------------------------------------------------------------------ fronts measured off photographs (facades.py)
_J = {}


def facts():
    if not _J:
        import json
        _J.update(json.load(open(os.path.join(bl.HERE, "fronts", "facades.json"))))
    return _J


def derived(name):
    return os.path.join(bl.HERE, "fronts", name)


def _streaks(n):
    """0..1 where dirty water has run down: `tint` of the wall's points is 1 right under an edge that drips, 0 below it."""
    s = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    t = n.attr("tint")
    run = n.math("ADD", s.outputs[0], s.outputs[1])
    v = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", run, 0.52), 1: n.ramp(t, 0.0, 1.0, 0.86, 0.10)})
    return n.math("MULTIPLY", n.ramp(n.img(bl.tex_files("acg/Leaking008_2K")["opacity"], v.outputs[0], True), 0.04, 0.62), n.ramp(t, 0.02, 0.45))


def _scanned(n, c, foot, bump, leak, rough=0.88):
    """What all photographed walls share: relief out of their own light and dark, streaks, the rain of today."""
    h = n.new("ShaderNodeRGBToBW", {0: c}).outputs[0]
    h = n.math("MULTIPLY_ADD", n.noise(55, detail=5, rough=0.7), 0.25, h)
    st = _streaks(n)
    c = n.mix(c, n.mix(c, (0.40, 0.365, 0.31), 1.0, "MULTIPLY"), n.math("MULTIPLY", st, leak))
    c = n.dirt(c, foot, 0.7, 0.45)
    c, r, nn, sp = n.rain(c, rough, n.bump(h, bump, 0.55), 1.0, 0.0, foot, n.math("MULTIPLY", st, 0.75), spec=0.25)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


def photo_wall(name, z0, foot, bump=0.012, leak=0.55):
    """Material of the front `name`: uv = metres on the front, z0 = world height of its lower edge."""
    f = facts()["front"][name]

    def build(m):
        n = Nodes(m)
        c = n.img(derived("fac_" + name + ".jpg"), n.uv((f["w"], f["h"]), 0.0, (0.0, -z0 / f["h"])), ext="EXTEND")
        _scanned(n, c, foot, bump, leak)
    MATS["pl_f_" + name] = build
    return "pl_f_" + name


def _render(tone, z0):
    """Side walls and gables: old render in the colour of the house, weathered; near the ground and in some patches it has come loose and been mended."""
    def build(m):
        n = Nodes(m)
        p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
        a, q = bl.tex_files("ph/red_plaster_weathered_2k"), bl.tex_files("ph/rough_plaster_broken_2k")
        v, w = n.uv(5.3, 0.0, (0.17, 0.31)), n.uv(4.4, 0.0, (0.43, 0.08))
        ca = n.mul(n.hsv(n.img(a["color"], v), s=0.22, v=1.0), 1 / 0.268)
        far = n.noise(0.17, detail=2)
        cq = n.mix(n.img(q["color"], w), n.img(q["color"], n.uv(2.3, 1.2, (0.61, 0.37))), n.ramp(n.noise(0.4, detail=2), 0.47, 0.53))
        cq = n.mul(n.hsv(cq, s=0.45, v=1.0), 1 / 0.282)
        g = n.math("ADD", n.math("ADD", n.noise(0.33, detail=7, rough=0.70), n.ramp(far, 0.35, 0.65, -0.12, 0.06)), n.ramp(p.outputs[2], z0 + 2.1, z0 + 0.1, 0.0, 0.20))
        k = n.ramp(g, 0.600, 0.635)
        ca = n.mix(n.mul(n.hsv(n.img(a["color"], n.uv(8.1, 1.55, (0.4, 0.7))), s=0.22, v=1.0), 1 / 0.268), ca, n.ramp(n.noise(0.23, detail=3), 0.46, 0.56, 0.15, 0.9))
        c = n.mix(n.mix(ca, cq, k), tuple(tone), 1.0, "MULTIPLY")
        c = n.mul(c, n.ramp(n.noise(0.45, detail=5), 0.3, 0.7, 0.88, 1.10))
        _scanned(n, c, z0, 0.010, 0.6)
    return build


def photo_glass(scan, k, refl=1.0):
    """Windows of a scan: frames as paint, the panes with what was behind and before them, and over it the reflection of this place."""
    def build(m):
        n = Nodes(m)
        v = n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]
        c, f = n.img(derived(f"win_{scan}.jpg"), v, ext="EXTEND"), n.img(derived(f"win_{scan}_m.png"), v, True, ext="EXTEND")
        t = n.attr("tint")                                    # 0 white, 1 oak brown, 2 bottle green
        paint = n.mix(n.mix(c, (0.24, 0.135, 0.075), 1.0, "MULTIPLY"), n.mix(c, (0.115, 0.17, 0.13), 1.0, "MULTIPLY"), n.math("GREATER_THAN", t, 1.5))
        wood = n.bsdf(n.mix(n.hsv(c, s=0.8, v=0.92), paint, n.math("GREATER_THAN", t, 0.5)), 0.42, link=False, Specular_IOR_Level=0.45)
        w = n.math("ADD", n.noise(0.8, detail=1), n.math("MULTIPLY", n.noise(3.4, detail=2), 0.12))
        own = n.new("ShaderNodeSeparateColor", {0: n.img(derived(f"win_{scan}_p.png"), v, True, ext="EXTEND", interp="Closest")})      # facades.panes()
        N_ = n.new("ShaderNodeNewGeometry").outputs["Normal"]
        side = n.new("ShaderNodeVectorMath", {0: N_, 1: (0.0, 0.0, 1.0)}, operation="CROSS_PRODUCT").outputs[0]
        lean_ = lambda q: n.math("MULTIPLY", n.math("SUBTRACT", q, 0.502), 0.050)                                                     # 0.5 degrees and more  # noqa: E731
        N_ = n.new("ShaderNodeVectorMath", {0: side, 1: n.new("ShaderNodeCombineXYZ", {0: lean_(own.outputs[0]), 1: lean_(own.outputs[0]), 2: lean_(own.outputs[0])}).outputs[0], 2: N_}, operation="MULTIPLY_ADD").outputs[0]
        N_ = n.new("ShaderNodeVectorMath", {0: N_, 1: n.new("ShaderNodeCombineXYZ", {2: lean_(own.outputs[1])}).outputs[0]}).outputs[0]
        nn = n.bump(w, 0.012, 0.35, n.new("ShaderNodeVectorMath", {0: N_}, operation="NORMALIZE").outputs[0])
        film = n.ramp(n.noise(2.6, detail=7, rough=0.7), 0.35, 0.75, 0.0, 0.055)                                                       # dust and dried rain, thicker towards the lower bar
        fr = n.math("MULTIPLY", n.new("ShaderNodeFresnel", {"IOR": 1.5, "Normal": nn}).outputs[0], 1.8 * refl, clamp=True)
        # what hangs behind: curtains drawn to the sides, a blind let down some way, a net over the lower half (photo_window: cu, cv, ck, ca)
        cu, cv, ck, ca = (n.attr(q) for q in ("cu", "cv", "ck", "ca"))
        edge = n.math("SUBTRACT", 0.5, n.math("ABSOLUTE", n.math("SUBTRACT", cu, 0.5)))
        wavy = n.math("MULTIPLY", n.math("SUBTRACT", n.noise(3.0, detail=2), 0.5), 0.10)
        drawn = n.math("LESS_THAN", n.math("ADD", edge, wavy), ca)
        down = n.math("GREATER_THAN", cv, n.math("SUBTRACT", 1.0, ca))
        net = n.math("LESS_THAN", cv, ca)
        is_ = lambda q: n.math("COMPARE", ck, q, 0.4)                                                                                  # noqa: E731
        hang = n.math("ADD", n.math("ADD", n.math("MULTIPLY", is_(1.0), drawn), n.math("MULTIPLY", is_(2.0), down)), n.math("MULTIPLY", n.math("MULTIPLY", is_(3.0), net), 0.72), clamp=True)
        ply = n.math("SINE", n.math("ADD", n.math("MULTIPLY", cu, 88.0), n.math("MULTIPLY", n.noise(4.0, detail=3), 9.0)))
        ply = n.math("MULTIPLY_ADD", n.math("MULTIPLY", ply, n.math("SUBTRACT", 1.0, is_(2.0))), 0.16, 0.84)
        cloth = n.mix((0.62, 0.59, 0.52), (0.50, 0.42, 0.33), n.new("ShaderNodeObjectInfo").outputs["Random"])
        cloth = n.mul(n.mix(cloth, (0.70, 0.69, 0.66), is_(3.0)), n.math("MULTIPLY", ply, 0.62))
        inside = n.new("ShaderNodeMixShader", {0: hang, 1: n.new("ShaderNodeEmission", {"Color": c, "Strength": 0.38 * k}), 2: n.new("ShaderNodeBsdfDiffuse", {"Color": cloth})})
        inside = n.new("ShaderNodeMixShader", {0: film, 1: inside, 2: n.new("ShaderNodeBsdfDiffuse", {"Color": (0.42, 0.40, 0.36, 1.0)})})
        gl = n.new("ShaderNodeMixShader", {0: fr, 1: inside, 2: n.new("ShaderNodeBsdfGlossy", {"Color": (0.97, 1, 0.99, 1), "Roughness": 0.015, "Normal": nn})})
        n.surface(n.new("ShaderNodeMixShader", {0: f, 1: gl, 2: wood}))
    return build


MATS["window_zaw"] = photo_glass("zaw", 0.85)
MATS["window_cob"] = photo_glass("cob", 0.80)
MATS["window_green"] = photo_glass("green", 0.80)


def photo_window(F, q, m, scan="zaw", sill="zinc", out=0.035, paint=0, splay=0.0, deep=0.0):
    """Opening of a photographed front: reveals in the stuff of the wall (its picture folded round the corner), the window at its depth, sill of zinc."""
    n, a0, a1, z0, z1, turned, k, rise = q
    if "/" in n:
        scan, n = n.split("/")
    if scan == "cob" and n == "u1":                           # burnt out by the sun in the photograph: the other one, turned
        n, turned = "u0", not turned
    J = facts()["win"][scan]
    d = max(J["d"][n] * k, deep)
    P = F.P
    zs = z1 - rise                                            # springing of the arch
    B = lambda a: a + splay * (a1 - a) / (a1 - a0)            # noqa: E731  (splay: the left jamb runs in by that much towards the pane)
    for a, s in ((a0, -1), (a1, 1)):                          # s: away from the opening
        v = [P(a, z0, 0), P(B(a), z0, -d), P(B(a), zs, -d), P(a, zs, 0)]
        t = [(a, z0), (a + s * d, z0), (a + s * d, zs), (a, zs)]
        F.b.quad(v if s < 0 else v[::-1], m, t if s < 0 else t[::-1], uvoff=False)
    u0, v0, uw, uh = J["at"][n]
    e = 0.004
    U = lambda a: u0 + uw * (e + (1 - 2 * e) * ((a1 - a) if turned else (a - a0)) / (a1 - a0))             # noqa: E731
    V = lambda z: v0 + uh * (e + (1 - 2 * e) * (z - z0) / (z1 - z0))                                       # noqa: E731
    c = (a0 + a1) / 2
    N = 12 if rise > 0 else 1
    x = np.linspace(a0, a1, N + 1)
    if rise > 0:
        R = ((a1 - a0) ** 2 / 4 + rise ** 2) / (2 * rise)
        y = z1 - R + np.sqrt(R * R - (x - c) ** 2)
    else:
        y = np.full(N + 1, z1)
    tilt = F.b.r.normal(0, 0.006, 3)
    q_ = np.random.default_rng(int(abs(a0 * 100) * 7 + abs(z0 * 100) * 3 + 17 * abs(F.o[0] + 3 * F.o[1])))                 # its own draws: the others stay as they were
    ck = int(q_.choice([0, 1, 2, 3], p=[0.36, 0.30, 0.18, 0.16]))
    ca = float([0.0, q_.uniform(0.10, 0.34), q_.uniform(0.15, 0.62), q_.uniform(0.42, 0.55)][ck])
    for i in range(N):
        F.b.raw([P(B(x[i]), z0, -d), P(B(x[i + 1]), z0, -d), P(B(x[i + 1]), y[i + 1], -d), P(B(x[i]), y[i], -d)], np.array([[0, 1, 2, 3]]), "window_" + scan,
                [(U(B(x[i])), V(z0)), (U(B(x[i + 1])), V(z0)), (U(B(x[i + 1])), V(y[i + 1])), (U(B(x[i])), V(y[i]))], np.tile(unit(F.n + tilt), (4, 1)), float(paint), uvoff=False,
                extra=dict(cu=[(B(q) - a0) / (a1 - a0) for q in (x[i], x[i + 1], x[i + 1], x[i])], cv=[0.0, 0.0, (y[i + 1] - z0) / (z1 - z0), (y[i] - z0) / (z1 - z0)], ck=[ck] * 4, ca=[ca] * 4))
        F.b.quad([P(x[i], y[i], 0), P(B(x[i]), y[i], -d), P(B(x[i + 1]), y[i + 1], -d), P(x[i + 1], y[i + 1], 0)], m, [(x[i], z1 + 0.02), (x[i], z1 + 0.02 + d), (x[i + 1], z1 + 0.02 + d), (x[i + 1], z1 + 0.02)], uvoff=False)
        if rise > 0:                                          # spandrels between the arch and the square opening in the wall
            F.b.quad([P(x[i], y[i], 0), P(x[i + 1], y[i + 1], 0), P(x[i + 1], z1 + 0.002, 0), P(x[i], z1 + 0.002, 0)], m, [(x[i], y[i]), (x[i + 1], y[i + 1]), (x[i + 1], z1 + 0.002), (x[i], z1 + 0.002)], uvoff=False)
    if sill:
        t = 0.009
        v = [P(a0 - 0.02, z0 - 0.006, out), P(a1 + 0.02, z0 - 0.006, out), P(a1 + 0.02, z0 + 0.022, -d), P(a0 - 0.02, z0 + 0.022, -d)]
        F.b.quad(v, sill)
        F.b.quad([v[0] - UP * 0.022, v[1] - UP * 0.022, v[1], v[0]], sill)
        for a, s in ((a0 - 0.02, 1), (a1 + 0.02, -1)):
            w = [P(a, z0 - 0.028, out), P(a, z0 - 0.028, 0.0), P(a, z0 + 0.0, 0.0), P(a, z0 - 0.006, out)]
            F.b.quad(w if s < 0 else w[::-1], sill)


def relief(F, a0, a1, z0, z1, d, m):
    """A piece of the photographed wall that stands out by d: band, sill, cornice."""
    P = F.P
    F.quad(a0, a1, z0, z1, d, m)
    F.b.quad([P(a0, z1, d), P(a1, z1, d), P(a1, z1, 0), P(a0, z1, 0)], m, [(a0, z1 - 0.02), (a1, z1 - 0.02), (a1, z1 - 0.01), (a0, z1 - 0.01)], uvoff=False)
    F.b.quad([P(a0, z0, 0), P(a1, z0, 0), P(a1, z0, d), P(a0, z0, d)], m, [(a0, z0 + 0.01), (a1, z0 + 0.01), (a1, z0 + 0.02), (a0, z0 + 0.02)], uvoff=False)
    for a, s in ((a0, -1), (a1, 1)):
        v = [P(a, z0, d), P(a, z0, 0), P(a, z1, 0), P(a, z1, d)]
        t = [(a - s * 0.02, z0), (a - s * 0.01, z0), (a - s * 0.01, z1), (a - s * 0.02, z1)]
        F.b.quad(v if s > 0 else v[::-1], m, t if s > 0 else t[::-1], uvoff=False)


def lean(b, F, r, k=1.0):
    """Old houses are not true: the front leans a little, bulges between the storeys, courses have settled. Everything of the house moves together."""
    a, q, c = r.uniform(-1, 1, 3), r.uniform(0.25, 0.6, 3), r.uniform(0, 6.28, 3)
    for i, v in enumerate(b.V):
        w = v - F.o
        x, z = w @ F.u, np.maximum(0.0, v[:, 2] - 1.2)
        up = np.minimum(1.0, z / 2.0)
        out = (0.0022 * a[0] * z + 0.012 * np.sin(q[0] * x + c[0]) * np.sin(q[1] * 1.6 * z + c[1])) * up
        dz = 0.010 * np.sin(q[2] * x + c[2]) * up
        b.V[i] = v + k * (out[:, None] * F.n + dz[:, None] * UP)


def pipe(F, a, z0, z1, m="zinc", arms=False):
    F.b.tube([F.P(a, z0 + 0.12, 0.085), F.P(a, z1 - 0.55, 0.085), F.P(a, z1 - 0.25, 0.30), F.P(a, z1 - 0.06, 0.40)], 0.045, m, 12)
    for z in np.arange(z0 + 1.0, z1 - 1.0, 2.2):
        F.b.rev([(0.046, -0.012), (0.051, -0.012), (0.051, 0.012), (0.046, 0.012)], m, 14, c=F.P(a, z, 0.085))
        if arms:                                              # it ends above the ground: only the clips hold it
            F.box(a - 0.006, a + 0.006, z - 0.009, z + 0.009, 0.001, 0.0365, m, r=0.0005)


MATS["roof_clay"] = lambda m: _tile(m, ((0.0, (0.115, 0.062, 0.045)), (0.22, (0.235, 0.105, 0.062)), (0.55, (0.335, 0.150, 0.085)), (0.82, (0.400, 0.205, 0.120)), (1.0, (0.300, 0.215, 0.150))))
MATS["roof_pan"] = lambda m: _tile(m, ((0.0, (0.090, 0.060, 0.048)), (0.22, (0.225, 0.110, 0.072)), (0.55, (0.300, 0.148, 0.092)), (0.80, (0.345, 0.190, 0.122)), (1.0, (0.460, 0.255, 0.165))))
MATS["roof_dark"] = lambda m: _tile(m, ((0.0, (0.060, 0.048, 0.042)), (0.35, (0.110, 0.078, 0.062)), (0.75, (0.165, 0.110, 0.082)), (1.0, (0.215, 0.165, 0.125))))


def _tile(m, cols):
    """Beaver-tail tiles: every tile its own firing (tint), lichen and soot in patches, moss on the shaded overlaps."""
    n = Nodes(m)
    t = n.attr("tint")
    e = n.new("ShaderNodeValToRGB", {0: n.math("ADD", n.ramp(t, -1.6, 1.6, 0.08, 0.92), n.ramp(n.noise(0.5, detail=4), 0.3, 0.7, -0.14, 0.14))})
    el = e.color_ramp.elements
    while len(el) < len(cols):
        el.new(0.5)
    for q, (p, c) in zip(el, cols):
        q.position, q.color = p, (*c, 1)
    c = n.mul(e.outputs[0], n.ramp(n.noise(28, detail=5, rough=0.7), 0.25, 0.75, 0.78, 1.18))
    lich = n.ramp(n.math("MULTIPLY_ADD", n.noise(1.1, detail=4), 0.6, n.math("MULTIPLY", n.noise(19, detail=5, rough=0.65), 0.6)), 0.64, 0.70)
    c = n.mix(c, n.mix((0.30, 0.29, 0.22), (0.15, 0.16, 0.10), n.noise(3.0, detail=2)), n.math("MULTIPLY", lich, 0.75))
    c, r, nn, sp = n.rain(c, 0.82, n.bump(n.noise(60, detail=5, rough=0.7), 0.003, 0.5), 0.8, spec=0.35, bias=n.math("MULTIPLY", t, 0.12))
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


def tiles(b, a0, a1, s0, s1, pt, nrm, m, r, ew=0.18, es=0.155):
    """Courses of tiles on a slope: a across, s metres down from the ridge; pt(a, s) -> point of the slope, nrm: its normal. Every tile is a leaf
    with a rounded end that lies on the next one, none quite straight; one in eighty has slipped, one in fifty stands up."""
    nc, nt = max(1, int(round((s1 - s0) / es))), max(1, int(round((a1 - a0) / ew)))
    A, S = np.meshgrid(np.arange(nt + 1), np.arange(nc), indexing="xy")
    A, S = A.ravel(), S.ravel()
    k = len(A)
    ew, es = (a1 - a0) / nt, (s1 - s0) / nc
    x = a0 + (A + 0.5 * (S % 2)) * ew + r.normal(0, 0.0035, k)
    y = s0 + (S + 1) * es + r.normal(0, 0.005, k) + np.where(r.random(k) < 0.012, r.uniform(0.02, 0.06, k), 0)
    lo, hi = np.clip(x - ew * 0.488, a0, a1), np.clip(x + ew * 0.488, a0, a1)
    ok = hi - lo > 0.02
    x, y, lo, hi = x[ok], y[ok], lo[ok], hi[ok]
    k = len(x)
    lift = 0.030 + r.normal(0, 0.0025, k) + np.where(r.random(k) < 0.02, r.uniform(0.004, 0.018, k), 0)
    roll = r.normal(0, 0.004, k)
    q = r.random(k)
    tn = np.where(q < 0.03, r.uniform(1.4, 2.0, k), np.where(q < 0.08, r.uniform(-2.0, -1.4, k), np.clip(r.normal(0, 0.6, k), -1.4, 1.3)))
    c, w = (lo + hi) / 2, hi - lo
    V = []
    for f, dy, up in ((-0.5, -es * 1.15, 0), (0.5, -es * 1.15, 0), (0.5, -0.034, 1), (0.27, -0.004, 1), (-0.27, -0.004, 1), (-0.5, -0.034, 1)):
        V.append(pt(c + f * w, y + dy) + nrm * ((lift if up else 0.006) + roll * f * 2)[:, None])
    for f, dy in ((0.5, -0.034), (0.27, -0.004), (-0.27, -0.004), (-0.5, -0.034)):
        V.append(pt(c + f * w, y + dy) + nrm * (lift - 0.015 + roll * f * 2)[:, None])
    V = np.stack(V, 1)
    i = np.arange(k)[:, None] * 10
    F4 = np.concatenate([i + np.array([q]) for q in ([0, 5, 2, 1], [5, 4, 3, 2], [2, 3, 7, 6], [3, 4, 8, 7], [4, 5, 9, 8])])
    a, q = V[0, 1] - V[0, 0], V[0, 5] - V[0, 0]
    if np.cross(q, a) @ nrm < 0:
        F4 = F4[:, ::-1]
    N = np.tile(nrm, (k * 10, 1))
    b.raw(V.reshape(-1, 3), F4, m, np.zeros((k * 10, 2)), N, np.repeat(tn, 10), uvoff=False)


def pantiles(b, a0, a1, s0, s1, pt, nrm, m, r, ew=0.212, es=0.315):
    """Hollow tiles with their wave: the shadows of the waves and of the courses draw the roof even from far away. Colours of several firings, some
    replaced ones, moss in the lowest courses."""
    nc, nt = max(1, int(round((s1 - s0) / es))), max(1, int(round((a1 - a0) / ew)))
    A, S = np.meshgrid(np.arange(nt), np.arange(nc), indexing="xy")
    A, S = A.ravel(), S.ravel()
    k = len(A)
    ew, es = (a1 - a0) / nt, (s1 - s0) / nc
    p = np.array([0.0, 0.10, 0.24, 0.40, 0.56, 0.70, 0.84, 1.0])                # across: a high roll on the left, a flat trough
    w = np.array([0.018, 0.046, 0.054, 0.034, 0.010, 0.002, 0.006, 0.022])
    x = a0 + A * ew + r.normal(0, 0.003, k)
    y = s0 + (S + 1) * es + r.normal(0, 0.007, k) + np.where(r.random(k) < 0.01, r.uniform(0.03, 0.08, k), 0)
    lift = 0.016 + r.normal(0, 0.003, k) + np.where(r.random(k) < 0.015, r.uniform(0.006, 0.02, k), 0)
    q = r.random(k)
    tn = np.where(q < 0.035, r.uniform(1.3, 2.0, k), np.where(q < 0.09, r.uniform(-2.0, -1.4, k), np.clip(r.normal(-0.1, 0.55, k), -1.3, 1.2)))
    V, N = [], []
    slope = np.gradient(w, p * ew)
    t = pt(np.array([a0 + 1.0]), np.array([s0 + 1.0]))[0] - pt(np.array([a0]), np.array([s0 + 1.0]))[0]
    t = unit(t)
    for dy, up in ((-es * 1.12, 0.0), (0.0, 1.0)):
        for pp, ww, sl in zip(p, w, slope):
            V.append(pt(np.clip(x + pp * ew * 1.03, a0, a1), y + dy) + nrm * (ww + lift * up)[:, None])
            N.append(np.tile(unit(nrm - sl * t), (k, 1)))
    down = unit(pt(np.array([a0 + 1.0]), np.array([s0 + 1.0]))[0] - pt(np.array([a0 + 1.0]), np.array([s0]))[0])
    for ww, pp in zip(w, p):                                  # front edge
        V.append(pt(np.clip(x + pp * ew * 1.03, a0, a1), y) + nrm * (ww + lift)[:, None])
        N.append(np.tile(down, (k, 1)))
    for ww, pp in zip(w, p):
        V.append(pt(np.clip(x + pp * ew * 1.03, a0, a1), y) + nrm * (ww * 0.9 + lift - 0.020)[:, None])
        N.append(np.tile(down, (k, 1)))
    V, N = np.stack(V, 1), np.stack(N, 1)
    i = np.arange(k)[:, None] * 32
    F4 = np.concatenate([i + np.array([[o + j, o + j + 1, o + 9 + j, o + 8 + j]]) for o in (0, 16) for j in range(7)])
    a, c = V[0, 1] - V[0, 0], V[0, 8] - V[0, 0]
    if np.cross(a, c) @ nrm < 0:
        F4 = F4[:, ::-1]
    b.raw(V.reshape(-1, 3), F4, m, np.zeros((k * 32, 2)), N.reshape(-1, 3), np.repeat(tn, 32), uvoff=False)


def roof(F, a0, a1, zt, depth, m, pitch=36, over=0.42, r=None, dormers=0):
    """Gable roof over a house whose front is F; the ridge has sunk a little between the gables, no course of tiles is quite straight;
    eaves with a gutter."""
    r = r or np.random.default_rng(int(abs(F.o[0]) * 97 + abs(F.o[1]) * 31 + a1 * 7))
    k = math.tan(math.radians(pitch))
    ln = 1 / math.cos(math.radians(pitch))
    half = depth / 2
    zr = zt + half * k
    e = over
    P = F.P
    W = a1 - a0
    sag = float(r.uniform(0.015, 0.05)) * min(1.0, W / 8)
    nu, nv = max(3, int(W / 0.42) + 1), max(3, int((half + e) * ln / 0.36) + 1)
    U, T = np.linspace(a0, a1, nu), np.linspace(0, 1, nv)
    wave = [(float(r.uniform(0.6, 2.2)), float(r.uniform(0.5, 1.6)), float(r.uniform(0, 6.28))) for _ in range(4)]

    def z_at(x, d):                                           # height of the tiles over (a, d)
        edge = min(1.0, (x - a0) / 0.5, (a1 - x) / 0.5)
        g = sum(math.sin(p * x + q * d + c) for p, q, c in wave) * 0.006
        return zt + 0.10 - d * k - (sag * 4 * (x - a0) * (a1 - x) / W ** 2 * min(1.0, (e - d) / (half + e)) - g) * max(0.0, edge)
    for back in (0, 1):
        G = np.empty((nu, nv, 3))
        J = r.normal(0, 0.0045, (nu, nv))
        for i, x in enumerate(U):
            for j, t in enumerate(T):
                d = e - t * (half + e)
                inner = 0 < i < nu - 1 and 0 < j < nv - 1
                G[i, j] = P(x, z_at(x, d) + (J[i, j] if inner else 0.0), d if not back else -depth - d)
        uv = np.stack(np.meshgrid(U, T * (half + e) * ln, indexing="ij"), -1)
        if m.startswith("roof_") and not back:
            F.b.sheet(G - UP * 0.012, "dark_room", uv, uvoff=False)
            nr = unit(F.n * k + UP)

            def pt(x, y):
                d = -half + y / ln
                edge = np.minimum(1.0, np.minimum((x - a0) / 0.5, (a1 - x) / 0.5))
                g = sum(np.sin(p * x + q * d + c) for p, q, c in wave) * 0.006
                z = zt + 0.10 - d * k - (sag * 4 * (x - a0) * (a1 - x) / W ** 2 * np.minimum(1.0, (e - d) / (half + e)) - g) * np.maximum(0.0, edge)
                return F.o + x[:, None] * F.u + d[:, None] * F.n + z[:, None] * UP
            (pantiles if m == "roof_pan" else tiles)(F.b, a0, a1, 0.05, (half + e) * ln + 0.035, pt, nr, m, r)
        else:
            F.b.sheet(G, m, uv, flip=bool(back), uvoff=False)
    F.b.quad([P(a0, zt - 0.02, 0.0), P(a1, zt - 0.02, 0.0), P(a1, zt - e * k + 0.06, e), P(a0, zt - e * k + 0.06, e)], "frame_brown")      # soffit
    X = np.linspace(a0 + 0.02, a1 - 0.02, nu)
    if m.startswith("roof_"):                                 # ridge tiles, one over the other
        nn = max(2, int(W / 0.36))
        for i in range(nn):
            x0, x1 = a0 + W * i / nn, min(a1, a0 + W * (i + 1) / nn + 0.04)
            q = float(r.normal(0, 0.006))
            F.b.tube([P(x0, z_at(x0, -half) + 0.022 + q, -half), P(x1, z_at(x1, -half) + 0.034 + q, -half)], [0.098, 0.112], m, 12, tint=float(r.normal(0, 0.7)))
    else:
        F.b.tube([P(x, z_at(x, -half) + 0.02 + float(r.normal(0, 0.004)), -half) for x in X], 0.10, m, 10)
    for x in (a0, a1):                                        # verge: boards under the last row of tiles
        F.b.quad([P(x, zt - e * k + 0.10, e), P(x, zr + 0.10, -half), P(x, zr - 0.02, -half), P(x, zt - e * k - 0.02, e)][::1 if x == a0 else -1], "frame_brown")
    a = np.linspace(math.pi * 0.02, -math.pi * 1.02, 9)                                                    # gutter, half round, falls to the pipe
    zg, dg, q = zt - e * k + 0.13, e + 0.06, 0.07
    G = np.array([[P(x, zg + q * math.sin(t) - 0.03 * (x - a0) / W, dg - q * math.cos(t)) for t in a] for x in np.linspace(a0 + 0.01, a1 - 0.01, 4)])
    F.b.sheet(G, "zinc")
    F.b.sheet(G - 0.0, "zinc", flip=True)
    for i in range(dormers):                                  # dormers with a lean-to roof, or a roof light
        x = a0 + W * (i + 0.5) / dormers + float(r.uniform(-0.3, 0.3))
        if r.random() < 0.65:
            dormer(F, x, zt, k, m, z_at, r)
        else:
            d = -float(r.uniform(1.2, 2.2))
            th = math.radians(pitch)
            R = F.R @ bl.rx(th)
            c = P(x, z_at(x, d) + 0.035, d)
            F.b.box(c, (0.39, 0.57, 0.045), "zinc", 0.004, R)
            F.b.quad([c + R @ np.array(p) for p in ((-0.32, -0.50, 0.046), (0.32, -0.50, 0.046), (0.32, 0.50, 0.046), (-0.32, 0.50, 0.046))], "window", [(-0.3, 0.2), (0.3, 0.2), (0.3, 1.2), (-0.3, 1.2)], float(r.random()), uvoff=False)
    return zr


def dormer(F, x, zt, k, m, z_at, r):
    w, d0, h = 1.24, 0.95, 1.22
    P = F.P
    zb = zt + 0.10 + d0 * k - 0.06
    zu, s = zb + h + 0.06, math.tan(math.radians(14))
    xe = (zu - zt - 0.10 - s * d0) / (k - s) + 0.05
    x0, x1 = x - w / 2, x + w / 2
    D = Face(F.b, P(0, 0, -d0), F.n)
    hole = (x - 0.39, x + 0.39, zb + 0.17, zb + 0.17 + 0.92)
    D.wall(x0, x1, zb, zu, [hole], "frame_brown" if r.random() < 0.4 else "zinc")
    D.window(x, zb + 0.17, 0.78, 0.92, "frame_white", "frame_white", 0.06, bars=0, trim=0.06, still=True, r=r)
    for q, sg in ((x0, -1), (x1, 1)):
        v = [P(q, zb, -d0), P(q, zu, -d0), P(q, zu + s * (xe - d0), -xe)]
        F.b.raw(v, np.array([[0, 1, 2]] if sg < 0 else [[2, 1, 0]]), "zinc", None, np.tile(F.u * sg, (3, 1)))
    o = 0.13
    top = np.array([[P(a, zu + 0.03 + s * (t - d0), -t) for t in (d0 - o, (d0 + xe) / 2, xe + 0.10)] for a in (x0 - o, x, x1 + o)])
    F.b.sheet(top, m)
    lip = [P(x0 - o, zu + 0.03 - s * o, -d0 + o), P(x1 + o, zu + 0.03 - s * o, -d0 + o)]
    F.b.quad([lip[0] - UP * 0.07, lip[1] - UP * 0.07, lip[1], lip[0]], "zinc")
    F.b.quad([P(x0 - o, zu - 0.04 - s * o, -d0 + o), P(x1 + o, zu - 0.04 - s * o, -d0 + o), P(x1 + o, zu - 0.04, -d0), P(x0 - o, zu - 0.04, -d0)][::-1], "frame_brown")


def gable(F, a, side, z0, zt, depth, m, pitch=36):
    """Side wall of a house at a (side -1 left, +1 right) up to the roof."""
    k = math.tan(math.radians(pitch))
    p = [F.P(a, z0, 0), F.P(a, zt, 0), F.P(a, zt + depth / 2 * k, -depth / 2), F.P(a, zt, -depth), F.P(a, z0, -depth)]
    uv = np.array([(0, z0), (0, zt), (depth / 2, zt + depth / 2 * k), (depth, zt), (depth, z0)])
    f = np.array([[0, 1, 2], [0, 2, 3], [0, 3, 4]])
    F.b.raw(p, f if side < 0 else f[:, ::-1], m, uv, np.tile(F.u * side, (5, 1)), 0.0, uvoff=False)


def chimney(F, a, d, z0, z1):
    F.box(a - 0.35, a + 0.35, z0, z1, d - 0.28, d + 0.28, "brick", r=0.01)
    F.box(a - 0.40, a + 0.40, z1 + 0.001, z1 + 0.08, d - 0.33, d + 0.33, "trim", r=0.01)
    for s in (-0.17, 0.17):
        F.b.rev([(0.10, z1 + 0.081), (0.085, z1 + 0.42), (0.105, z1 + 0.43), (0.105, z1 + 0.47), (0.07, z1 + 0.47), (0.07, z1 + 0.2)], "rooftile", 14, c=F.P(a + s, -F.o[2], d) * (1, 1, 1))


def aerial(F, a, d, z, r):
    """Old television aerial on a pole, a little out of plumb."""
    top = F.P(a + float(r.normal(0, 0.05)), z + 2.1, d)
    F.b.tube([F.P(a, z - 0.8, d), top], 0.016, "galv", 6)
    q = r.uniform(0, 3.14)
    u = math.cos(q) * F.u + math.sin(q) * F.n
    v = np.cross(UP, u)
    for zz, n in ((-0.10, 7), (-0.62, 4)):
        c = top + UP * zz
        F.b.tube([c - u * 0.45, c + u * 0.45], 0.008, "galv", 5)
        for i in range(n):
            p = c + u * (-0.42 + 0.84 * i / (n - 1))
            w = 0.15 + 0.10 * i / n
            F.b.tube([p - v * w, p + v * w], 0.004, "galv", 4, caps=False)


def dish(F, a, z, d, r, R=0.36):
    """Satellite dish on a bracket; all of them look the same way (south-south-east, 32 deg up)."""
    az, el = math.radians(-70), math.radians(32)
    n = np.array([math.cos(az) * math.cos(el), math.sin(az) * math.cos(el), math.sin(el)])
    u = unit(np.cross(UP, n))
    M = np.stack([u, np.cross(n, u), n], 1)
    c = F.P(a, z, d)
    F.b.rev([(0.0001, 0.0), (R * 0.5, 0.022), (R * 0.85, 0.064), (R, 0.090)], "sign_white", 22, c=c, R=M)
    F.b.rev([(R, 0.091), (R * 0.85, 0.066), (R * 0.5, 0.024), (0.0001, 0.002)][::1], "sign_white", 22, c=c, R=M)
    F.b.tube([c + M @ np.array([0, -R, 0.07]), c + n * 0.42], 0.009, "galv", 6)
    F.b.rev([(0.0001, 0), (0.03, 0), (0.03, 0.09), (0.0001, 0.09)], "sign_white", 10, c=c + n * 0.40, R=M)
    F.b.tube([c, F.P(a, z - 0.12, 0.02) if d > 0 else c - UP * 0.5], 0.018, "galv", 8)


def cable(F, pts, r, rad=0.0055, m="black_plastic"):
    """Cable clipped to the wall, hanging a little between the clips. pts: [(a, z)]"""
    Q = []
    for (a, z), (b, y) in zip(pts[:-1], pts[1:]):
        L_ = math.hypot(b - a, y - z)
        k = max(1, int(L_ / 0.75))
        for i in range(k * 4):
            t = i / (k * 4)
            g = abs(b - a) / (L_ + 1e-6)
            Q.append(F.P(a + (b - a) * t + (1 - g) * float(r.normal(0, 0.003)), z + (y - z) * t - g * 0.022 * math.sin(math.pi * (i % 4) / 4) * float(r.uniform(0.3, 1.0)), 0.004 + rad))
    Q.append(F.P(*pts[-1], 0.004 + rad))
    F.b.tube(Q, rad, m, 6)


def entry(F, a, z, r):
    """Beside a house door: letterbox, bell plate, sometimes a lamp."""
    n = int(r.integers(1, 4))
    m = str(r.choice(["enamel_white", "steel_paint", "alu", "shutter_green"]))
    for i in range(n):
        zz = z + 1.02 + i * 0.36
        F.box(a - 0.175, a + 0.175, zz, zz + 0.33, 0.0005, 0.098, m, r=0.006, tint=float(r.uniform(-1, 1)))
        F.box(a - 0.150, a + 0.150, zz + 0.262, zz + 0.292, 0.0985, 0.103, "alu", r=0.002)
        F.box(a - 0.060, a + 0.060, zz + 0.10, zz + 0.125, 0.0985, 0.0995, "paper", r=0)
        if r.random() < 0.4:                                  # a leaflet nobody has taken in
            F.b.box(F.P(a + 0.03, zz + 0.285, 0.125), (0.10, 0.035, 0.0012), "awning_red", 0, F.R @ bl.rx(-0.5))
    b0 = a + 0.29
    F.box(b0 - 0.050, b0 + 0.050, z + 1.28, z + 1.28 + 0.05 + 0.045 * (n + 1), 0.0005, 0.012, "alu", r=0.002)
    for i in range(n + 1):
        F.box(b0 - 0.040, b0 + 0.012, z + 1.305 + 0.045 * i, z + 1.327 + 0.045 * i, 0.0121, 0.0128, "paper", r=0)
        F.b.rev([(0.0085, 0), (0.0085, 0.003), (0.0001, 0.0036)], "black_plastic", 10, c=F.P(b0 + 0.030, z + 1.316 + 0.045 * i, 0.0121), R=np.stack([F.u, UP, F.n], 1))


def flowerbox(F, a, z, w, r):
    """Box with geraniums on a sill: a few hundred small leaves, some dry, and heads of flowers."""
    F.box(a - w / 2, a + w / 2, z + 0.001, z + 0.15, -0.075, 0.062, str(r.choice(["terracotta", "shutter_brown", "shutter_green"])), r=0.006)
    n = int(520 * w)
    p = np.stack([r.uniform(-w / 2 - 0.05, w / 2 + 0.05, n), z + 0.13 + np.abs(r.normal(0, 0.10, n)) * r.uniform(0.3, 1.2, n), r.normal(0.03, 0.075, n)], 1)
    over = r.random(n) < 0.35
    p[over, 1], p[over, 2] = z + r.uniform(-0.16, 0.12, over.sum()), r.uniform(0.07, 0.17, over.sum())
    for mm, sel, sz in (("box_leaf", slice(0, n * 4 // 5), 0.026), ("box_flower", slice(n * 4 // 5, n), 0.021)):
        q = p[sel]
        if mm == "box_flower":                                # heads: a dozen florets close together
            c = q[r.integers(0, max(1, len(q) // 9), len(q))]
            q = c + r.normal(0, 0.017, c.shape) + (0, 0.035, 0.02)
        k = len(q)
        A = unit(r.normal(0, 1, (k, 3)) + (0, 0, 0.0))
        B = unit(np.cross(A, unit(r.normal(0, 0.6, (k, 3)) + (0, 0.7, 0.7))))
        W = np.array([F.P(a + v[0], v[1], v[2]) for v in q])
        M = np.stack([F.u, UP, F.n], 1)
        A, B, h = A @ M.T, B @ M.T, sz * r.uniform(0.6, 1.2, (k, 1))
        V = np.stack([W - A * h, W - B * h * 0.8, W + A * h, W + B * h * 0.8], 1).reshape(-1, 3)
        F.b.raw(V, np.arange(4 * k).reshape(-1, 4), mm, None, None, np.repeat(r.normal(0, 1, k), 4))


def shopfront(F, a0, a1, z, h, r, sign=None, m="frame_green", awning=None):
    """Shop window: timber front with a door; behind the panes a shallow lit room with shelves."""
    w = a1 - a0
    F.reveal(a0, a1, z, z + h, 0.10, m)
    F.box(a0, a1, z + h - 0.42, z + h, -0.10, 0.05, m, r=0.006)                                             # fascia
    F.box(a0 - 0.06, a1 + 0.06, z + h + 0.001, z + h + 0.07, 0.001, 0.13, m, r=0.010)
    da = a0 + 0.95 if r.random() < 0.5 else a1 - 0.95
    seg = [(a0, da - 0.5), (da + 0.5, a1)]
    for p, q in seg:
        if q - p < 0.4:
            continue
        F.box(p, q, z, z + 0.52, -0.10, 0.0, m, r=0.006)
        k = max(1, int(round((q - p) / 1.3)))
        for i in range(k):
            c, d = p + (q - p) * i / k, p + (q - p) * (i + 1) / k
            F.box(c + 0.06, d - 0.06, z + 0.09, z + 0.43, 0.0005, 0.018, m, r=0.007)
        for i in range(k + 1):
            c = p + (q - p) * i / k
            F.box(max(p, c - 0.03), min(q, c + 0.03), z + 0.52, z + h - 0.42, -0.10, -0.03, m, r=0.004)
        F.quad(p, q, z + 0.52, z + h - 0.42, -0.07, "pane")
    F.box(da - 0.5, da - 0.44, z, z + h - 0.42, -0.10, -0.02, m)
    F.box(da + 0.44, da + 0.5, z, z + h - 0.42, -0.10, -0.02, m)
    F.box(da - 0.439, da + 0.439, z + 0.015, z + 0.40, -0.09, -0.045, m)
    F.box(da - 0.439, da + 0.439, z + 2.05, z + 2.12, -0.09, -0.045, m)
    for s in (-1, 1):
        F.box(da + s * 0.439 - (0.08 if s > 0 else 0), da + s * 0.439 + (0.08 if s < 0 else 0), z + 0.4005, z + 2.0495, -0.09, -0.045, m)
    F.quad(da - 0.36, da + 0.36, z + 0.40, z + 2.05, -0.067, "pane")
    F.quad(da - 0.439, da + 0.439, z + 2.12, z + h - 0.42, -0.067, "pane")
    F.b.tube([F.P(da + 0.33, z + 0.95, -0.02), F.P(da + 0.33, z + 1.30, -0.02)], 0.012, "brass", 10)
    for zz in (1.02, 1.23):                                  # its two feet, cranked over to the frame of the door
        F.b.tube([F.P(da + 0.335, z + zz, -0.02), F.P(da + 0.372, z + zz, -0.02), F.P(da + 0.380, z + zz, -0.028), F.P(da + 0.380, z + zz, -0.0447)], 0.007, "brass", 8)
    F.box(a0 + 0.001, a1 - 0.001, z - 0.05, z + 0.004, -0.12, -0.002, "plinth", r=0.003)
    # the room: back wall, floor, ceiling, shelves
    D = 2.4
    z1 = z + h - 0.3
    F.quad(a0, a1, z, z1, -D, "shop_wall")
    for a, s in ((a0, 1), (a1, -1)):
        q = [F.P(a, z, -0.11), F.P(a, z, -D), F.P(a, z1, -D), F.P(a, z1, -0.11)]
        F.b.quad(q if s > 0 else q[::-1], "shop_wall")
    F.b.quad([F.P(a0, z + 0.003, -0.11), F.P(a1, z + 0.003, -0.11), F.P(a1, z + 0.003, -D), F.P(a0, z + 0.003, -D)], "shop_floor")
    F.b.quad([F.P(a0, z1, -D), F.P(a1, z1, -D), F.P(a1, z1, -0.11), F.P(a0, z1, -0.11)], "shop_wall")
    for zz in (0.9, 1.35, 1.8, 2.25):
        if z + zz < z1 - 0.2:
            F.box(a0 + 0.2, a1 - 0.2, z + zz - 0.03, z + zz, -D + 0.002, -D + 0.30, "door_wood", r=0.003)
            a = a0 + 0.3
            while a < a1 - 0.5:
                bw, bh = float(r.uniform(0.05, 0.16)), float(r.uniform(0.10, 0.30))
                if r.random() < 0.8 and sign != "KÄSELADEN":     # that one is filled by town_quarter.cheese()
                    F.box(a, a + bw, z + zz + 0.001, z + zz + bh, -D + 0.06, -D + 0.06 + min(bw, 0.16), str(r.choice(["cardboard", "sign_white", "enamel", "awning_red", "shutter_green", "door_wood", "brass"])), r=0.004)
                a += bw + float(r.uniform(0.02, 0.12))
    F.box(a0 + 0.6, a1 - 0.6, z + 0.004, z + 1.02, -D + 0.9, -D + 1.45, "door_wood", r=0.01)
    F.quad((a0 + a1) / 2 - w * 0.35, (a0 + a1) / 2 + w * 0.35, z1 - 0.32, z1 - 0.28, -1.2, "shop_glow")
    for s in (-0.3, 0.3):                                    # the lamp hangs on two wires
        F.b.tube([F.P((a0 + a1) / 2 + w * s, z1 - 0.2797, -1.2), F.P((a0 + a1) / 2 + w * s, z1 - 0.0005, -1.2)], 0.0015, "steel_paint", 6)
    if sign == "BUCHHANDLUNG":
        import props
        if hasattr(props, "book_window"):
            for p, q in seg:
                if q - p > 0.8:
                    props.book_window(F, p, q, z + 0.52, r)
    if sign:
        letters(F, sign, (a0 + a1) / 2, z + h - 0.21, 0.24, 0.051, "sign_white")
    if awning:
        n = max(4, int((a1 - a0) / 0.24))
        za, out, dr = z + h + 0.02, 1.25, 0.62
        for i in range(n):
            c, d = a0 + (a1 - a0) * i / n, a0 + (a1 - a0) * (i + 1) / n
            mm = awning if i % 2 else "awning_cream"
            v = [F.P(c, za - dr, out), F.P(d, za - dr, out), F.P(d, za, 0.14), F.P(c, za, 0.14)]
            F.b.quad(v, mm)
            F.b.quad([x - np.array([0, 0, 0.004]) for x in v][::-1], mm)
            y = [F.P(c, za - dr - 0.20, out + 0.002), F.P((c + d) / 2, za - dr - 0.225, out + 0.002), F.P(d, za - dr - 0.20, out + 0.002), F.P(d, za - dr + 0.001, out + 0.002), F.P(c, za - dr + 0.001, out + 0.002)]
            F.b.raw(y, np.array([[0, 1, 3], [0, 3, 4], [1, 2, 3]]), mm, None, np.tile(F.n, (5, 1)))
        F.b.tube([F.P(a0, za - dr - 0.014, out - 0.045), F.P(a1, za - dr - 0.014, out - 0.045)], 0.016, "steel_paint", 8)
        for a in (a0 + 0.05, a1 - 0.05):
            F.b.tube([F.P(a, z + h - 0.75, 0.05), F.P(a, za - dr - 0.014, out - 0.045)], 0.012, "steel_paint", 8)
        # what carries it: the cloth's upper edge lies in a rail on the cornice and its front on a batten along the bar, the arms sit on a plate on the posts
        F.box(a0 + 0.002, a1 - 0.002, z + h - 0.02, z + h + 0.0100, 0.1303, 0.150, "steel_paint", r=0.001)
        g = math.hypot(dr, out - 0.14)
        F.b.tube([F.P(a, za - dr - 0.014 + 0.0233 * (out - 0.14) / g, out - 0.045 + 0.0233 * dr / g) for a in (a0 + 0.004, a1 - 0.004)], 0.0070, "steel_paint", 8)
        for a, s in ((a0, 1), (a1, -1)):
            F.box(*sorted((a + s * 0.003, a + s * 0.072)), z + h - 0.785, z + h - 0.715, -0.0297, 0.0495, "steel_paint", r=0.003)


def letters(F, s, a, z, size, d, m, depth=0.02, font="Poppins-SemiBold.ttf"):
    me = bl.text(s, size, font, depth, min(0.0008, depth * 0.2))
    v, t = bl.arrays(me)
    q = F.P(a, z, d + depth / 2) + v[:, :1] * F.u + v[:, 1:2] * UP + v[:, 2:3] * F.n
    w = q[t.ravel()]
    k = np.arange(len(w)).reshape(-1, 3)
    fn = unit(np.cross(w[k[:, 1]] - w[k[:, 0]], w[k[:, 2]] - w[k[:, 0]]))
    F.b.raw(w, k, m, None, np.repeat(fn, 3, 0))
    bpy.data.meshes.remove(me)


plain("shop_wall", (0.50, 0.42, 0.31), 0.8, noise=0.08, scale=3)
plain("shop_floor", (0.16, 0.10, 0.06), 0.35, noise=0.08, scale=5)
bl.glow("shop_glow", (1.0, 0.74, 0.45), 26.0)


def house(b, o, n, w, zg, tone, r, depth=10.0, floors=3, gf=3.5, fh=2.95, shop=None, style=0, zfoot=None, side=(0, 0), rooftop="rooftile", awning=None, door=True, near=True):
    """One house: front width w, ground level zg (absolute), side = (left, right): 1 where the side wall is seen."""
    F = Face(b, (o[0], o[1], 0.0), n)
    F.wide = w
    H = zg + gf + fh * (floors - 1) + 0.35
    zf = zg - 0.3 if zfoot is None else zfoot
    pl = ("pls_" if zg > 0.6 else "pl_") + tone
    frame = ("frame_white", "frame_white", "frame_green", "frame_brown")[style % 4]
    shut = (None, "shutter_green", "shutter_blue", "shutter_brown", None)[style % 5]
    n_ax = max(2, int(round((w - 0.9) / (2.15 if shut else 1.95))))
    ax = [w * (i + 0.5) / n_ax for i in range(n_ax)]
    ww, wh = (0.98, 1.62) if shut else (1.05, 1.72)
    holes, wins = [], []
    for f in range(1, floors):
        z = zg + gf + (f - 1) * fh + 0.85
        hh = wh * (0.82 if f == floors - 1 and floors > 3 else 1.0)
        for a in ax:
            wins.append((a, z, ww, hh))
    zs = zg + 0.02
    gdoor = None
    if shop:
        holes.append((0.45, w - 0.45, zs, zs + gf - 0.45))
    else:
        gdoor = int(r.integers(0, n_ax)) if door else -1
        for i, a in enumerate(ax):
            if i == gdoor:
                holes.append((a - 0.575, a + 0.575, zs + 0.14, zs + 0.14 + 2.55))
            else:
                wins.append((a, zg + 1.05, ww, wh * 0.95))
    holes += [(a - q / 2, a + q / 2, z, z + h) for a, z, q, h in wins]
    drips = [(a - q / 2 - 0.05, a + q / 2 + 0.05, z - 0.055, 1.15, float(r.uniform(0.25, 1.0))) for a, z, q, h in wins] + [(0.0, w, H - 0.36, 0.8, 0.55)]
    F.wall(0, w, zf, H, holes, pl, "plinth", zg + 0.55, drips, (w - 0.16,) if r.random() < 0.6 else ())
    F.box(0.0, w, zg + 0.551, zg + 0.60, 0.001, 0.030, "trim", r=0.008) if not shop and gdoor == -1 else None
    bars = int(r.choice([0, 1, 1, 2]))
    for a, z, q, h in wins:
        F.window(a, z, q, h, frame, "trim", shutters=shut if z > zg + 2 else None, head=0.10 if style % 3 == 0 and z > zg + 2 else 0.0, r=r, bars=bars if r.random() > 0.10 else 0)
        if near and z > zg + 2 and r.random() < 0.13:
            flowerbox(F, a, z, q * 0.86, r)
    if gdoor is not None and gdoor >= 0:
        F.door(ax[gdoor], zs + 0.14, 1.15, 2.55, "door_wood" if style % 2 else "shutter_green")
        q = [c for c in (ax[gdoor] - 0.98, ax[gdoor] + 1.02) if 0.3 < c < w - 0.45 and all(abs(c - a) > q / 2 + 0.22 for a, z, q, h in wins if z < zg + 2)]
        if q:
            entry(F, q[0], zg, r)
        if r.random() < 0.8:
            q = ax[gdoor] + 0.79
            F.box(q - 0.09, q + 0.09, zg + 2.05, zg + 2.21, 0.001, 0.008, "enamel", r=0.002)
            letters(F, str(int(r.integers(2, 40))), q, zg + 2.13, 0.11, 0.0082, "enamel_white", 0.001)
    if shop:
        shopfront(F, 0.45, w - 0.45, zs, gf - 0.45, r, shop, ("frame_green", "frame_brown", "shutter_blue")[style % 3], awning)
        F.cornice(0, w, zg + gf + 0.10, [(0, 0.04), (0.10, 0.09), (0.16, 0)], "trim")
    F.cornice(0, w, H - 0.36, [(0, 0.05), (0.10, 0.11), (0.20, 0.20), (0.30, 0)], "trim")
    zr = roof(F, 0.0, w, H, depth, rooftop, r=r, dormers=int(r.choice([0, 1, 2, 3], p=[0.35, 0.2, 0.3, 0.15])) if floors < 4 else 0)
    for k, a in ((0, 0.0), (1, w)):
        gable(F, a, 1 if k else -1, H if side[k] else zf, H, depth, pl)
        if side[k]:                                          # a side one can see: windows on every floor
            nn = F.u * (1 if k else -1)
            S = Face(b, F.P(a if k else 0.0, 0.0, 0.0 if k else -depth), nn)
            m = max(2, int(depth / 2.9))
            sw = [(depth * (i + 0.5) / m, zg + (1.05 if q == 0 else gf + (q - 1) * fh + 0.85), 0.95, wh * 0.95) for i in range(m) for q in range(floors) if r.random() < 0.8]
            S.wall(0, depth, zf, H, [(c - q / 2, c + q / 2, z, z + h) for c, z, q, h in sw], pl, "plinth", max(zf + 0.3, zg + 0.55), [(c - q / 2 - 0.05, c + q / 2 + 0.05, z - 0.055, 1.15, float(r.uniform(0.25, 1.0))) for c, z, q, h in sw])
            for c, z, q, h in sw:
                S.window(c, z, q, h, frame, "trim", shutters=shut if z > zg + 2 else None, r=r)
    F.b.quad([F.P(w, zf, -depth), F.P(0, zf, -depth), F.P(0, H, -depth), F.P(w, H, -depth)], pl)
    pipe(F, w - 0.16, zg, H)
    ca = w * float(r.uniform(0.2, 0.8))
    chimney(F, ca, -depth / 2 + float(r.uniform(-1.5, -0.6)), H + 1.5, zr + float(r.uniform(0.9, 1.5)))
    if r.random() < 0.55:
        aerial(F, float(r.uniform(0.6, w - 0.6)), -depth / 2 - 0.3, zr + 0.1, r)
    if r.random() < 0.35:
        dish(F, float(r.uniform(0.8, w - 0.8)), zr - 0.9, -depth / 2 + 1.75, r)
    # what electricians and telephone companies have left on the front
    zc = zg + gf + (0.02 if not shop else 0.30)
    y = float(r.uniform(-0.05, 0.05))
    cable(F, [(0.02, zc + y), (w - 0.30, zc + y + 0.03), (w - 0.30, H - 0.45)] if r.random() < 0.5 else [(0.02, zc + y), (w - 0.02, zc + y + float(r.uniform(-0.04, 0.04)))], r)
    if near:
        cable(F, [(0.09, zg + 0.62), (0.09, zc + 0.02)], r, 0.0045, "sign_white")
        F.box(0.05, 0.17, zc - 0.10, zc + 0.05, 0.0005, 0.055, "galv", r=0.004)
    return F, H


def _row(names, centres, z0, w, h, k, rise=0.0, turned=()):
    return [(n, c - w / 2, c + w / 2, z0, z0 + h, i in turned, k, rise) for i, (n, c) in enumerate(zip(names, centres))]


# Fronts of old render without a photographed wall: openings by hand, windows from the scans. z over the ground of the house.
FREE = dict(
    e0=dict(w=6.68, h=8.35, tone="sage", foot=0.42, band="pl_band", paint=0, gate=(1.35, 1.02, 2.35, "shutter_brown"),
            win=_row(["green/n0", "green/n1"], (3.45, 5.35), 1.22, 0.98, 1.36, 0.93) + _row(["green/n1", "green/n0", "green/n0"], (1.30, 3.42, 5.38), 3.92, 0.98, 1.36, 0.93, turned=(1,)) + _row(["green/n0", "green/n1", "green/n1"], (1.32, 3.40, 5.36), 6.42, 0.96, 1.24, 0.90, turned=(0, 2))),
    e1=dict(w=10.18, h=7.75, tone="cream", foot=0.0, band=None, paint=1, gate=(8.75, 1.10, 2.45, "door_wood"), roller=(0.70, 4.10, 2.72), signs=((0.9, 3.05, 2.9),),
            win=_row(["zaw/g3", "zaw/b3"], (5.35, 6.95), 1.05, 1.05, 1.62, 0.55) + _row(["zaw/a1", "zaw/b0", "zaw/a5", "zaw/g7", "zaw/b4"], (1.15, 3.10, 5.05, 7.05, 8.95), 4.55, 1.12, 1.86, 0.6, turned=(2,))),
    se1=dict(w=7.58, h=8.9, tone="rose", foot=0.55, band="trim", paint=0, gate=(3.85, 1.12, 2.45, "shutter_green"),
             win=_row(["cob/u0", "cob/u0"], (1.45, 6.10), 1.10, 0.98, 1.72, 0.62, turned=(1,)) + _row(["cob/u0", "zaw/b0", "cob/u1"], (1.42, 3.80, 6.12), 4.10, 1.0, 1.84, 0.62) + _row(["zaw/a3", "cob/u0", "zaw/a1"], (1.42, 3.80, 6.12), 6.85, 0.96, 1.42, 0.55, turned=(1,))),
    w1=dict(w=7.38, h=9.7, tone="white", foot=0.0, band="trim", paint=2, gf=3.6,
            win=_row(["cob/u0", "zaw/b0", "cob/u1", "zaw/a5"], (0.98, 2.80, 4.60, 6.42), 4.35, 1.0, 1.84, 0.62, turned=(2,)) + _row(["zaw/b3", "zaw/a3", "cob/u0", "zaw/b0"], (0.98, 2.80, 4.60, 6.42), 7.10, 0.98, 1.50, 0.58, turned=(1,))),
)
plain("pl_band", (0.60, 0.575, 0.51), 0.85, noise=0.10, scale=9, bump=0.0008, bscale=60, rain=dict(porous=1.0))


plain("roller", (0.36, 0.335, 0.285), 0.55, noise=0.22, scale=2.2, tintk=0.08, rain=dict(porous=0.1, run=0.3))


def roller(F, a0, a1, z0, z1, r, m="roller"):
    """Shop closed for good: the roller shutter is down, not quite to the ground."""
    F.reveal(a0, a1, z0, z1, 0.16, "trim")
    z = z0 + 0.05
    F.quad(a0, a1, z0, z0 + 0.06, -0.15, "dark_room")
    while z < z1 - 0.03:
        h = min(0.078, z1 - z)
        t = float(r.normal(0, 0.3))
        F.b.quad([F.P(a0, z, -0.085), F.P(a1, z, -0.085), F.P(a1, z + h * 0.88, -0.0835), F.P(a0, z + h * 0.88, -0.0835)], m, None, t)
        F.b.quad([F.P(a0, z + h * 0.88, -0.0835), F.P(a1, z + h * 0.88, -0.0835), F.P(a1, z + h, -0.085), F.P(a0, z + h, -0.085)], m, None, t - 1.5)
        z += h
    for a in (a0, a1 - 0.05):
        F.box(a, a + 0.05, z0, z1, -0.10, -0.03, "steel_paint", r=0.004)
    F.box((a0 + a1) / 2 - 0.09, (a0 + a1) / 2 + 0.09, z0 + 0.12, z0 + 0.16, -0.0825, -0.055, "cast_iron", r=0.004)


def photo_house(b, o, n, name, zg, r, depth=10.0, door=1, side=(0, 0), rooftop="roof_clay", pitch=44, dormers=2, eaves=0.5, shop=None, style="frame_green", awning=None, zfoot=None, sill="zinc", shop_a0=None, shell=False, flush=False, arch=None):
    """House with a photographed front (facades.FRONTS[name]) on ground level zg; one of the windows below becomes the door, or shop: a shop front.
    side: 1 a side wall one can see, 2 its gable only (the wall is another front). shell: only the front. flush: stands on a sloping lane (zfoot: under its
    lowest point), nothing in reach stands out. arch=(a0, a1, top, a2): passage through the house, windows below up to a2 give way."""
    import facades
    free = FREE.get(name)
    f = dict(scan="zaw", scale=0.6, gf=None, **free) if free and not free.get("gf") else dict(scan="zaw", scale=0.6, **free) if free else facts()["front"][name]
    F = Face(b, (o[0], o[1], 0.0), n)
    w, H = f["w"], zg + f["h"]
    tone = facades.TONES.get(f["tone"], (0.33, 0.37, 0.24))
    fix_tones(facades.TONES)
    ps = f"pl_r_{f['tone']}{int(zg * 100)}"
    MATS.setdefault(ps, _render(tone, zg))
    m = ps if free else photo_wall(name, zg, zg)
    scan = f["scan"]
    k = f["scale"]
    paint = f.get("paint", 0)
    wins = [(q[0], q[1], q[2], q[3] + zg, q[4] + zg, q[5], q[6], q[7]) for q in f["win"]]
    low = sorted((q for q in wins if q[3] < zg + 2), key=lambda q: q[1])
    gone = [q for q in low if arch and q[1] < arch[3]]
    gate = low[door] if door is not None and door < len(low) and not free else None
    holes = []
    for q in wins:
        if q in gone:
            continue
        if q is gate:
            holes.append((q[1], q[2], zg + 0.15, q[4]))
        else:
            holes.append((q[1], q[2], q[3], q[4]))
            photo_window(F, q, m, scan, None if q[0] in ("door", "s") else sill, paint=paint)
            if f.get("band"):                                 # painted bands or stone round the window
                g, dd = (0.13, 0.014) if f["band"] == "pl_band" else (0.145, 0.035)
                for box in ((q[1] - g, q[1] - 0.001, q[3] - 0.03, q[4] + g), (q[2] + 0.001, q[2] + g, q[3] - 0.03, q[4] + g), (q[1] - 0.0005, q[2] + 0.0005, q[4] + 0.001, q[4] + g)):
                    F.box(*box, 0.001, dd, f["band"], r=0.004)
    if free and "gate" in f:
        a, gw, gh, gm = f["gate"]
        holes.append((a - gw / 2, a + gw / 2, zg + 0.16, zg + 0.16 + gh))
        F.door(a, zg + 0.16, gw - 0.004, gh, gm, "trim", step=not flush)
        if f.get("entry", True):
            entry(F, a + gw / 2 + 0.42 if a + gw / 2 + 0.95 < min([q[1] for q in low if q[1] > a] + [w]) else a - gw / 2 - 0.55, zg, r)
    if free and "roller" in f:
        a0, a1, gh = f["roller"]
        holes.append((a0, a1, zg + 0.02, zg + gh))
        roller(F, a0, a1, zg + 0.02, zg + gh, r, f.get("roller_m", "roller"))
        for x in (a0 + 0.3, (a0 + a1) / 2, a1 - 0.3):         # irons of the sign that hung here
            F.box(x - 0.02, x + 0.02, zg + gh + 0.22, zg + gh + 0.30, 0.001, 0.05, "cast_iron", r=0.004)
    if arch:
        holes.append((arch[0], arch[1], zg + 0.003, arch[2]))
    for h in f.get("open", ()):
        holes.append((h[0], h[1], zg + h[2], zg + h[3]))
    s0 = shop_a0 or 0.45
    if shop:
        gf = f["gf"]
        holes.append((s0, w - 0.45, zg + 0.02, zg + gf - 0.43))
        shopfront(F, s0, w - 0.45, zg + 0.02, gf - 0.45, r, shop, style, awning)
        F.cornice(0.002, w - 0.002, zg + gf - 0.10, [(0, 0.04), (0.07, 0.09), (0.12, 0)], "trim")
    drips = [(q[1] - 0.03, q[2] + 0.03, q[3] - 0.03, 1.0, float(r.uniform(0.1, 0.75))) for q in wins if q is not gate] + [(0.0, w, H - 0.02, 1.3, 0.62)]
    if gone:
        drips = [d for d in drips if not any(abs(d[0] + 0.03 - q[1]) < 1e-6 and abs(d[2] + 0.03 - q[3]) < 1e-6 for q in gone)]
    F.wall(0, w, zg + (0.003 if arch else 0.0), H, holes, m, drips=drips, pipes=(w - 0.16,) if r.random() < 0.8 else ())
    if zfoot is not None:
        F.quad(0, w, zfoot, zg, 0.0, f.get("plinth", "plinth"))
    base = ((0.002, gate[1] - 0.17), (gate[2] + 0.17, w - 0.002)) if gate else ((0.002, s0 - 0.01 if not shop_a0 else shop_a0 - 0.37), (w - 0.44, w - 0.002)) if shop else [(p, q) for p, q in (((0.002, f["gate"][0] - f["gate"][1] / 2 - 0.17), (f["gate"][0] + f["gate"][1] / 2 + 0.17, w - 0.002)) if "gate" in f else ((0.002, w - 0.002),)) if f["foot"] and q - p > 0.05] if free else ((0.002, 3.12), (4.93 - 0.24, 4.928)) if scan == "green" else ((0.002, w - 0.002),)
    if arch:
        base = [(max(p, arch[3]), q) for p, q in base if q > arch[3] + 0.1]
    for p, q in base:
        F.box(p, q, zfoot if flush else zg + 0.002, zg + (f["foot"] if free and f["foot"] else 0.24), 0.001, 0.045 if not free else 0.028, f.get("plinth", "plinth"), r=0.012)                                  # base course of granite
    if gate:
        a, h = (gate[1] + gate[2]) / 2, gate[4] - zg - 0.15
        F.door(a, zg + 0.16, gate[2] - gate[1] - 0.004, h - 0.012, str(r.choice(["door_wood", "shutter_green", "shutter_brown"])), "trim")
        nx = [q[1] for q in low if q[1] > gate[2]]
        entry(F, gate[2] + 0.42 if (nx[0] if nx else w) > gate[2] + 0.85 else gate[1] - 0.52, zg, r)
    F.cornice(0.002, w - 0.002, H - 0.30, [(0, 0.05), (0.08, 0.10), (0.16, 0.17), (0.25, 0.24), (0.30, 0)], "trim")
    if shell:
        return F, H
    zr = roof(F, 0.0, w, H, depth, rooftop, pitch=pitch, over=eaves, r=r, dormers=dormers)
    for i, a in ((0, 0.0), (1, w)):
        gable(F, a, 1 if i else -1, H if side[i] else zg - 0.2, H, depth, ps, pitch=pitch)
        if side[i] == 1:
            S = Face(b, F.P(a, 0.0, 0.0 if i else -depth), F.u * (1 if i else -1))
            zs = zg if zfoot is None else L.Z1                # beside the square the street and the yard lie lower
            if zfoot is not None:
                ps = f"pl_r_{f['tone']}{int(zs * 100)}"
                MATS.setdefault(ps, _render(tone, zs))
            sw = []
            for z, h, k2, pick in ((float(r.uniform(4.2, 5.2)), 1.30, 0.9, ["green/n0", "green/n1"]), (float(r.uniform(1.5, 2.1)), 0.92, 0.42, ["zaw/b3", "zaw/a3", "zaw/g7"])):
                c = float(r.uniform(1.6, depth - 1.8))
                ww = h * (0.72 if "green" in pick[0] else 0.62)
                if z + h < f["h"] - 0.4 and not any(abs(c - (q[1] + q[2]) / 2) < 0.8 for q in sw):
                    sw.append((str(r.choice(pick)), c - ww / 2, c + ww / 2, zg + z, zg + z + h, bool(r.random() < 0.5), k2, 0))
            S.wall(0, depth, zfoot if zfoot is not None else zg + 0.003 if arch else zg - 0.2, H, [q[1:5] for q in sw], ps, drips=[(q[1] - 0.03, q[2] + 0.03, q[3] - 0.03, 1.1, float(r.uniform(0.2, 0.9))) for q in sw])
            S.box(0.002 if name != "cafe" else 0.27, depth - 0.002, zs + 0.002, zs + 0.42, 0.001, 0.045, "plinth", r=0.012)
            for i_, q in enumerate(sw):
                photo_window(S, q, ps, paint=i_ % 2, deep=0.21)
                fr, g = ("frame_white", "frame_brown")[i_ % 2], 0.045
                a0, a1, c0, c1 = q[1] + 0.001, q[2] - 0.001, q[3] + 0.024, q[4] - 0.001
                for x0, x1, y0, y1 in ((a0, a0 + g, c0, c1), (a1 - g, a1, c0, c1), (a0 + g + 0.0005, a1 - g - 0.0005, c0, c0 + g), (a0 + g + 0.0005, a1 - g - 0.0005, c1 - g, c1)):
                    S.box(x0, x1, y0, y1, -0.205, -0.165, fr, r=0.004)
            mended(S, depth, zg, H, [q[1:5] for q in sw], r, "pl_fix_" + f["tone"] if f["tone"] in facades.TONES else "pl_fix")
    for p, q, z in ((0, w, zg - 0.2),) if not arch else ((0, arch[3], arch[2] + 0.3), (arch[3], w, zg - 0.2)):
        F.b.quad([F.P(q, z, -depth), F.P(p, z, -depth), F.P(p, H, -depth), F.P(q, H, -depth)], ps)
    if flush:                                                 # the pipe goes into the wall above one's head
        pipe(F, w - 0.16, zg + 2.1, H)
        b.tube([F.P(w - 0.16, zg + 2.23, 0.085), F.P(w - 0.16, zg + 2.15, 0.07), F.P(w - 0.16, zg + 2.08, -0.02)], 0.052, "cast_iron", 12)
    else:
        pipe(F, w - 0.16 if scan != "green" else 0.10, zg, H)
    chimney(F, w * float(r.uniform(0.2, 0.8)), -depth / 2 + float(r.uniform(-1.5, -0.6)), H + 1.5, zr + float(r.uniform(0.7, 1.2)))
    if r.random() < 0.6:
        aerial(F, float(r.uniform(0.6, w - 0.6)), -depth / 2 - 0.3, zr + 0.1, r)
    if r.random() < 0.4:
        dish(F, float(r.uniform(0.8, w - 0.8)), zr - 1.2, -depth / 2 + 1.4, r)
    if scan == "green":                                       # board shutters, from their photograph
        for p, q in ((1.225, 1.80), (3.04, 3.625)):
            relief(F, (p - 1.02) * k, (q - 1.02) * k, zg + (-0.22 + 1.08) * k, zg + (1.27 + 1.08) * k, 0.045, m)
    y = zg + 0.95 + (3.35 + 0.87) * k if not shop and not free else zg + f["gf"] + 0.18 if shop else zg + min(q[3] for q in f["win"] if q[3] > 3) - 0.45
    cable(F, [(0.02, y), (w - 0.30, y + 0.03), (w - 0.30, H - 0.45)] if r.random() < 0.5 else [(0.02, y), (w - 0.02, y + float(r.uniform(-0.04, 0.04)))], r)
    if not awning and not flush:                              # the cloth of an awning is taken over by wind.py, which wants it square
        lean(b, F, r)
    return F, H


def mended(S, w, z0, z1, holes, r, fix="pl_fix"):
    """What a side wall collects in a hundred years: patches of newer render, a ventilation grille, a clamp of the tie rods, screws of a sign that has gone."""
    def free(a, c, z, y):
        return a > 0.15 and c < w - 0.15 and z > z0 + 0.4 and y < z1 - 0.3 and all(c < h[0] - 0.12 or a > h[1] + 0.12 or y < h[2] - 0.35 or z > h[3] + 0.12 for h in holes)

    def spot(dx, dz, lo=0.5, hi=None):
        for _ in range(30):
            a, z = float(r.uniform(0.2, w - dx - 0.2)), float(r.uniform(z0 + lo, (hi or z1) - dz - 0.3))
            if free(a, a + dx, z, z + dz):
                holes.append((a, a + dx, z, z + dz))
                return a, z
    for _ in range(int(r.integers(2, 5))):
        dx, dz = float(r.uniform(0.35, 1.5)), float(r.uniform(0.25, 0.9))
        q = spot(dx, dz)
        if q:
            m = 140
            t = np.linspace(0, 2 * math.pi, m, endpoint=False)
            e = float(r.uniform(3.0, 9.0)) * 0.35 + 1.1       # between an oval and a rectangle, edge as the trowel left it: bays, tongues, crumbs
            g = np.random.default_rng(int(1e6 * dx))
            rag = sum(k / q ** 0.8 * np.sin(q * t + p) for q, k, p in zip(range(2, 40), g.normal(0, 0.075, 38), g.uniform(0, 6.28, 38)))
            rad = (np.abs(np.cos(t)) ** e + np.abs(np.sin(t)) ** e) ** (-1 / e) * np.clip(1 + rag, 0.62, 1.2)
            r.normal(0, 1, 26)                                # keeps everything after it where it was
            A, Z = q[0] + dx / 2 * (1 + rad * np.cos(t)), q[1] + dz / 2 * (1 + rad * np.sin(t))
            V = np.array([S.P(q[0] + dx / 2, q[1] + dz / 2, 0.0022)] + [S.P(a, z, 0.0022) for a, z in zip(q[0] + dx / 2 + (A - q[0] - dx / 2) * 0.97, q[1] + dz / 2 + (Z - q[1] - dz / 2) * 0.97)] + [S.P(a, z, -0.001) for a, z in zip(A, Z)])
            i = np.arange(m)
            j = (i + 1) % m
            uv = np.concatenate([[(dx / 2, dz / 2)], np.stack([A - q[0], Z - q[1]], 1), np.stack([A - q[0], Z - q[1]], 1)])
            nn = np.tile(S.n, (len(V), 1))
            S.b.raw(V, [np.stack([np.zeros(m, int), 1 + i, 1 + j], 1), np.stack([1 + i, 1 + m + i, 1 + m + j, 1 + j], 1)], fix, uv, nn, float(r.uniform(-1, 1)))
    q = spot(0.24, 0.16, 2.0, z0 + 3.6)
    if q:                                                     # grille
        S.box(q[0], q[0] + 0.24, q[1], q[1] + 0.16, 0.001, 0.012, "zinc", r=0.003)
        for i in range(6):
            S.box(q[0] + 0.018, q[0] + 0.222, q[1] + 0.018 + i * 0.022, q[1] + 0.029 + i * 0.022, 0.0121, 0.016, "cast_iron", r=0.0006)
    q = spot(0.7, 0.5, 2.4, z0 + 4.2)
    if q:                                                     # four plugs and the paler field of a sign that has gone
        for da, dz in ((0.02, 0.02), (0.68, 0.02), (0.02, 0.48), (0.68, 0.48)):
            S.b.rev([(0.007, 0.001), (0.007, 0.006), (0.0001, 0.009)], "cast_iron", 8, c=S.P(q[0] + da, q[1] + dz, 0.0), R=np.stack([S.u, UP, S.n], 1))
    for z in (z0 + 3.9, z0 + 6.9):                             # anchors of the tie rods
        for a in (0.55, w - 0.55):
            if z < z1 - 0.6 and free(a - 0.1, a + 0.1, z - 0.3, z + 0.3):
                S.b.tube([S.P(a - 0.09, z - 0.26, 0.012), S.P(a + 0.09, z + 0.26, 0.012)], 0.012, "cast_iron", 6)
                S.b.tube([S.P(a + 0.09, z - 0.26, 0.022), S.P(a - 0.09, z + 0.26, 0.022)], 0.012, "cast_iron", 6)


pbr("pl_fix", "ph/plastered_wall_03_2k", 1.6, val=0.95, sat=0.6, macro=0.12, tintk=0.16, nstr=1.0, tone=(0.92, 0.90, 0.86), rain=dict(porous=1.0))
def fix_tones(tones):
    """Newer render on a side wall: painted over once, a little greyer and darker than the wall."""
    for k, t in tones.items():
        if "pl_fix_" + k not in MATS:
            pbr("pl_fix_" + k, "ph/plastered_wall_03_2k", 1.6, val=0.97, sat=0.9, macro=0.12, tintk=0.05, nstr=1.0, tone=tuple((0.62 * a + 0.30 * b) / c for a, b, c in zip(t, (0.40, 0.375, 0.33), (0.248, 0.205, 0.168))), rain=dict(porous=1.0))



def photo_row(name, coll, o, n, items, zg, first=0, gap=0.02):
    """Photographed houses side by side; items: [(front, keywords)]"""
    F = Face(None, (*o, 0), n)
    a = 0.0
    for i, (nm, kw) in enumerate(items):
        b = MB(first * 37 + i + 300)
        photo_house(b, F.P(a, 0), n, nm, zg, np.random.default_rng(first * 91 + i), **kw)
        b.obj(f"{name}{i}", coll)
        a += (FREE.get(nm) or facts()["front"][nm])["w"] + gap


def row(name, coll, o, n, widths, zg, r, first=0, skip=0, **k):
    """Houses side by side, one object each."""
    F = Face(None, (*o, 0), n)
    a = 0.0
    tones = ["cream", "ochre", "white", "salmon", "sage", "sand", "rose", "grey"]
    out = []
    for i, w in enumerate(widths):
        if i < skip:                                          # stands already
            a += w
            continue
        b = MB(first * 31 + i + 100)
        p = F.P(a, 0)
        q = k.get("per", {}).get(i, {})
        kw = dict(tone=tones[(first + i * 3) % 8], floors=int(r.choice([2, 3, 3, 4], p=[0.12, 0.30, 0.28, 0.30])), gf=float(r.uniform(3.1, 3.9)), fh=float(r.uniform(2.7, 3.2)), style=int(r.integers(0, 60)), rooftop=("roof_clay", "roof_clay", "roof_dark", "roofslate")[int(r.integers(0, 4))])
        kw.update({c: v for c, v in k.items() if c != "per"})
        kw.update(q)
        house(b, p - F.n * float(r.uniform(0.0, 0.25) if not kw.get("near", True) else 0.0), n, w - 0.02, zg if not callable(zg) else zg(p), r=np.random.default_rng(first * 97 + i), **kw)
        out.append(b.obj(f"{name}{i}", coll))
        a += w
    return out


# ------------------------------------------------------------------ photographs in the distance
def _far(name, gain, sat=1.0, picture=None):
    def build(m):
        n = Nodes(m)
        im = n.new("ShaderNodeTexImage", {"Vector": n.uv(1.0)}, image=bl.image(os.path.join(bl.ASSETS, "derived", (picture or name) + ".png"), True), extension="EXTEND")
        c = n.new("ShaderNodeVectorMath", {0: im.outputs[0], 1: im.outputs[0]}, operation="MULTIPLY").outputs[0]            # stored as the square root
        e = n.new("ShaderNodeEmission", {"Color": n.hsv(c, s=sat), "Strength": gain})
        n.surface(n.new("ShaderNodeMixShader", {0: im.outputs[1], 1: n.new("ShaderNodeBsdfTransparent"), 2: e}))
    MATS[name] = build


_far("far_ulm", 2.6)
_far("far_trees_a", 2.6)
_far("far_trees_b", 4.4)
_far("far_east", 1.1, picture="far_trees_a")                    # the lane is shown 1.6 stops brighter than the street: these are dark trees


def distance(coll):
    """Photographed trees and gables on an arc behind the park and the end of the street, at the height they have at that distance."""
    R, c, k = 78.0, np.array([0.0, -5.0]), 0.36
    a = -177.0
    for i, (n, wide, high, flip) in enumerate((("trees_a", 72.0, 30.0, False), ("ulm", 55.1, 27.0, False), ("trees_b", 91.1, 30.0, True), ("trees_a", 72.0, 30.0, True))):
        b = MB(560 + i)
        t = np.radians(np.linspace(a, a + wide * k, 24))
        P = np.array([[(c[0] + R * math.cos(q), c[1] + R * math.sin(q), L.Z1 + 1.0 + R * math.tan(math.radians(e * k))) for e in (-1.0, high)] for q in t])
        P = np.concatenate([P[:, :1] * (1, 1, 0) + (0, 0, -0.62), P], 1)      # a foot down to the soil
        u = np.linspace(1.0, 0.0, 24) if not flip else np.linspace(0.0, 1.0, 24)                            # seen from inside, azimuth grows to the left
        b.sheet(P, "far_" + n, np.stack([np.stack([u, np.full(24, q)], -1) for q in (0.0, 0.0, 1.0)], 1), uvoff=False)
        o = b.obj(f"far_{i}", coll)
        o.visible_shadow = o.visible_diffuse = False
        a += wide * k + 0.01
    # and east of the park, where the lane ends in the sky picture alone: trees in the sun behind them, with edges
    a = 2.0
    for i, (n, wide, high, flip) in enumerate((("trees_a", 72.0, 30.0, True), ("trees_a", 72.0, 30.0, False))):
        b = MB(570 + i)
        t = np.radians(np.linspace(a, a + wide * k, 24))
        P = np.array([[(c[0] + R * math.cos(q), c[1] + R * math.sin(q), L.Z1 + 1.0 + R * math.tan(math.radians(e * k))) for e in (-1.0, high)] for q in t])
        P = np.concatenate([P[:, :1] * (1, 1, 0) + (0, 0, -0.62), P], 1)
        u = np.linspace(1.0, 0.0, 24) if not flip else np.linspace(0.0, 1.0, 24)
        b.sheet(P, "far_east", np.stack([np.stack([u, np.full(24, q)], -1) for q in (0.0, 0.0, 1.0)], 1), uvoff=False)
        o = b.obj(f"far_{4 + i}", coll)
        o.visible_shadow = o.visible_diffuse = False
        a += wide * k + 0.01
    church(coll, (-19.0, -183.0))
    row("house_back", coll, (13.0, -84.0), (0, 1.0, 0), (12.5, 10.5, 13.0, 11.0), 5.5, np.random.default_rng(808), 3, depth=15.0, near=False, floors=4)


def church(coll, c):
    """Tower of the parish church, 62 m, two hundred metres behind the end of the street: shaft, belfry, eight-sided storey, copper dome with lantern."""
    b = MB(808)
    MATS.setdefault("pl_r_tower", _render((0.50, 0.455, 0.37), -20.0))

    def prism(prof, m, n=8, h=0.0, smooth=False):
        a = (np.arange(n + 1) + h) * 2 * math.pi / n
        for (r0, z0), (r1, z1) in zip(prof[:-1], prof[1:]):
            for i in range(n):
                p = [np.array([c[0] + q * math.cos(t), c[1] + q * math.sin(t), z]) for q, z, t in ((r0, z0, a[i]), (r0, z0, a[i + 1]), (r1, z1, a[i + 1]), (r1, z1, a[i]))]
                w = r0 * 2 * math.pi / n
                b.quad(p, m, [(0, z0), (w, z0), (w, z1), (0, z1)], float(b.r.uniform(-1, 1)))
    s = math.sqrt(2)
    prism([(4.0 * s, -0.62), (4.0 * s, 43.0)], "pl_r_tower", 4, 0.5)
    for z, o, h in ((20.0, 0.25, 0.5), (33.0, 0.3, 0.6), (42.4, 0.55, 0.9)):                                  # cornices
        prism([(4.0 * s, z), ((4.0 + o) * s, z + h * 0.6), ((4.0 + o) * s, z + h), (4.0 * s, z + h + 0.12)], "trim", 4, 0.5)
    for i in range(4):
        n = np.array([(1.0, 0, 0), (0, 1.0, 0), (-1.0, 0, 0), (0, -1.0, 0)][i])
        F = Face(b, np.array([c[0], c[1], 0.0]) + n * 4.0 - np.cross(UP, n) * 4.0, n)
        for a in (0.35, 7.65):                                 # corner strips
            F.box(a - 0.35, a + 0.35, 0.0, 42.4, 0.001, 0.14, "trim", r=0.02)
        for a in (2.75, 5.25):                                # sound openings with louvres
            F.quad(a - 0.62, a + 0.62, 35.2, 40.2, 0.01, "dark_room")
            for j in range(12):
                F.b.quad([F.P(a - 0.62, 35.25 + j * 0.41, 0.22), F.P(a + 0.62, 35.25 + j * 0.41, 0.22), F.P(a + 0.62, 35.52 + j * 0.41, 0.02), F.P(a - 0.62, 35.52 + j * 0.41, 0.02)], "frame_brown")
            for q in ((a - 0.85, a - 0.62), (a + 0.62, a + 0.85)):
                F.box(*q, 35.0, 40.3, 0.001, 0.25, "trim", r=0.02)
            F.box(a - 0.95, a + 0.95, 40.3, 40.65, 0.001, 0.30, "trim", r=0.02)
        R = np.stack([F.u, UP, F.n], 1)
        F.b.rev([(1.35, 0.0), (1.35, 0.12), (0.0001, 0.14)], "dark_room", 32, c=F.P(4.0, 31.0, 0.0), R=R)                 # clock
        for j in range(12):
            t = j * math.pi / 6
            F.b.box(F.P(4.0 + 1.13 * math.sin(t), 31.0 + 1.13 * math.cos(t), 0.16), (0.05, 0.15, 0.01), "brass", 0, F.R @ np.eye(3))
        for t, ln, w in ((1.9, 0.72, 0.06), (3.4, 1.02, 0.045)):
            F.b.tube([F.P(4.0, 31.0, 0.18), F.P(4.0 + ln * math.sin(t), 31.0 + ln * math.cos(t), 0.18)], w, "brass", 6)
    prism([(4.55 * s, 43.42), (3.55 * s, 44.0)], "roof_patina", 4, 0.5)
    prism([(3.75, 43.9), (3.75, 48.6)], "pl_r_tower", 8, 0.5)
    prism([(3.75, 48.6), (4.15, 48.9), (4.15, 49.2)], "trim", 8, 0.5)
    for i in range(8):
        t = i * math.pi / 4
        n = np.array([math.cos(t), math.sin(t), 0.0])
        d = 3.75 * math.cos(math.pi / 8)
        F = Face(b, np.array([c[0], c[1], 0.0]) + n * d - np.cross(UP, n) * 0.5, n)
        F.quad(0.0, 1.0, 45.0, 47.6, 0.02, "dark_room")
    dome = [(4.15, 49.2), (4.10, 49.6), (3.95, 50.4), (3.60, 51.3), (3.05, 52.1), (2.35, 52.7), (1.75, 53.1), (1.45, 53.5)]
    prism(dome, "roof_patina", 8, 0.5)
    for i in range(8):
        t = (i + 0.5) * math.pi / 4
        b.tube([(c[0] + 1.18 * math.cos(t), c[1] + 1.18 * math.sin(t), z) for z in (53.4, 55.9)], 0.14, "trim", 6)
        b.tube([(c[0] + q * math.cos(t), c[1] + q * math.sin(t), z + 0.03) for q, z in dome], 0.07, "roof_patina", 5)
    prism([(1.45, 55.8), (1.75, 56.0), (1.70, 56.4), (1.35, 57.1), (0.75, 57.7), (0.28, 58.2), (0.12, 59.6), (0.05, 60.2)], "roof_patina", 8, 0.5)
    b.rev([(0.0001, -0.32), (0.22, -0.22), (0.32, 0.0), (0.22, 0.22), (0.0001, 0.32)], "brass", 12, c=(c[0], c[1], 60.3))
    b.tube([(c[0], c[1], 60.5), (c[0], c[1], 62.4)], 0.05, "brass", 6)
    b.tube([(c[0] - 0.5, c[1], 61.7), (c[0] + 0.5, c[1], 61.7)], 0.05, "brass", 6)
    b.obj("church", coll)


plain("roof_patina", (0.150, 0.235, 0.190), 0.62, noise=0.30, scale=1.6, tintk=0.10)


def _pane_used(m):
    """Glass of a door that is pushed open by hand all day: prints and wiped patches at the height of hands and noses, dust below."""
    n = Nodes(m)
    p = n.pos()
    h = n.math("SUBTRACT", n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[2], L.Z2)
    hands = n.math("MULTIPLY", n.ramp(h, 0.65, 0.95), n.ramp(h, 1.60, 1.30))
    prints = n.new("ShaderNodeTexVoronoi", {"Vector": p, "Scale": 26.0})
    blot = n.math("MULTIPLY", n.ramp(prints.outputs["Distance"], 0.36, 0.22), n.math("GREATER_THAN", n.noise(6.0, detail=2), 0.55))
    wipe = n.ramp(n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Rotation": (0.6, 0, 0), "Scale": (3.0, 3.0, 24.0)}).outputs[0], 5, 0.7), 0.48, 0.80)
    dust = n.math("MULTIPLY", n.ramp(h, 0.75, 0.10), n.ramp(n.noise(7, detail=6, rough=0.7), 0.35, 0.8))
    f = n.math("ADD", n.math("MULTIPLY", hands, n.math("ADD", n.math("MULTIPLY", blot, 0.075), n.math("MULTIPLY", wipe, 0.050))), n.math("ADD", n.math("MULTIPLY", dust, 0.075), n.math("MULTIPLY", wipe, 0.018)))
    lp = n.new("ShaderNodeLightPath")
    fr = n.math("MULTIPLY", n.math("MULTIPLY", n.new("ShaderNodeFresnel", {"IOR": 1.5}), 1.75, clamp=True), n.math("SUBTRACT", 1.0, lp.outputs["Is Shadow Ray"]))
    glass = n.new("ShaderNodeMixShader", {0: fr, 1: n.new("ShaderNodeBsdfTransparent", {0: (0.93, 0.96, 0.95, 1.0)}), 2: n.new("ShaderNodeBsdfGlossy", {"Color": (1, 1, 1, 1), "Roughness": n.math("MULTIPLY", f, 0.9)})})
    veil = n.new("ShaderNodeMixShader", {0: 0.5, 1: n.new("ShaderNodeBsdfDiffuse", {0: (0.75, 0.74, 0.70, 1.0)}), 2: n.new("ShaderNodeBsdfTranslucent", {0: (0.75, 0.74, 0.70, 1.0)})})
    n.surface(n.new("ShaderNodeMixShader", {0: f, 1: glass, 2: veil}))


MATS["pane_used"] = _pane_used


# ------------------------------------------------------------------ the main building with the entrance
def main_front(coll):
    """The library: the sandstone front of facades.main_building() with its arched windows, string course and sills as relief, the glazed portal in the middle."""
    b = MB(500)
    x, y0, y1 = L.X_WALL, L.Y_S, L.Y_N
    F = Face(b, (x, y1, 0.0), (-1, 0, 0))                    # a = Y_N - y
    A = lambda y: y1 - y                                      # noqa: E731
    W = y1 - y0
    z = L.Z2
    P = L.PORTAL
    f = facts()["front"]["main"]
    H = z + f["h"]
    m = photo_wall("main", z, z, 0.020, 0.45)
    r = np.random.default_rng(51)
    wins = [("u0" if q[0] == "u1" else q[0], q[1], q[2], q[3] + z, q[4] + z, q[5] != (q[0] == "u1"), q[6], q[7]) for q in f["win"]]      # u1: burnt out by the sun in the photograph
    holes = [q[1:5] for q in wins] + [(A(P["y1"]), A(P["y0"]), z, z + P["h"])]
    lo = [h for h in holes if h[2] < z + 4]
    run = [(q[1] - 0.1, q[2] + 0.1, q[3] - 0.17, 0.9, float(r.uniform(0.25, 0.9))) for q in wins]
    zb = z + 4.53                                             # string course
    F.wall(0, W, z - 0.1, zb + 0.3, lo, m, drips=[q for q in run if q[2] < z + 4] + [(0.0, W, zb, 0.75, 0.6), (A(P["y1"]) - 0.32, A(P["y0"]) + 0.32, z + P["h"] + 0.40, 0.5, 0.6)], pipes=(1.55, W - 1.6))
    F.wall(0, W, zb + 0.3, H, [h for h in holes if h[2] > z + 4], m, drips=[q for q in run if q[2] > z + 4] + [(0.0, W, H - 0.25, 0.7, 0.5)], pipes=(W - 1.6,))
    for q in wins:
        photo_window(F, q, m, "cob", None, splay=0.17 if q[3] < z + 4 and abs(q[1] - A(L.LOBBY["y0"])) < 0.4 else 0.0)       # there the lobby's wall stands behind
        s0, s1 = q[1] - 0.05, q[2] + 0.19                     # as far as the picture of the sill goes (seen from the left; turned pieces the other way)
        if q[1] > 16.28:                                     # the turned bays
            s0, s1 = q[1] - 0.19, q[2] + 0.05
        if q[7]:                                              # below: slab of slate on a stone moulding
            relief(F, s0 + 0.03, s1 - 0.03, q[3] - 0.165, q[3] - 0.045, 0.065, m)
            F.box(s0, s1, q[3] - 0.045, q[3] - 0.004, -0.10, 0.105, "slate", r=0.004)
        else:
            relief(F, s0 + 0.04, s1 - 0.04, q[3] - 0.37, q[3] - 0.17, 0.085, m)
            relief(F, s0, s1, q[3] - 0.17, q[3] - 0.03, 0.16, m)
            F.box(s0 - 0.006, s1 + 0.006, q[3] - 0.03, q[3] - 0.004, -0.10, 0.172, "zinc", r=0.002)
    relief(F, 0.0, W, zb, zb + 0.25, 0.07, m)
    relief(F, 0.0, W, zb + 0.25, zb + 0.565, 0.16, m)
    F.b.quad([F.P(0, zb + 0.572, 0.175), F.P(W, zb + 0.572, 0.175), F.P(W, zb + 0.63, 0.0), F.P(0, zb + 0.63, 0.0)], "zinc")           # flashing
    F.b.quad([F.P(0, zb + 0.55, 0.175), F.P(W, zb + 0.55, 0.175), F.P(W, zb + 0.572, 0.175), F.P(0, zb + 0.572, 0.175)], "zinc")
    roof(F, 0, W, H, 10.0, "roof_dark", 42, 0.40, r=np.random.default_rng(511), dormers=0)
    for i in range(int(W / 0.62)):                           # ends of the rafters
        a = 0.31 + i * 0.62
        F.box(a - 0.05, a + 0.05, H - 0.20, H - 0.05, 0.002, 0.33, "frame_brown", r=0.004)
    for a in (0.16, W - 0.16):
        pipe(F, a, z, H, "copper")
    for a in (5.0, 13.0, 20.5):
        chimney(F, a, -6.2, H + 2.0, H + 5.2)
    # portal: stone jambs, bronze frame, panes; the way through is y -1.2 +- 0.5
    q0, q1 = A(P["y1"]), A(P["y0"])                          # left and right as seen from the square
    zt = z + P["h"]
    F.reveal(q0, q1, z + 0.0006, zt, 0.2485, "trim", False)
    for p, q in ((q0 - 0.24, q0 - 0.001), (q1 + 0.001, q1 + 0.24)):
        F.box(p, q, z + 0.001, zt + 0.0, 0.001, 0.022, "trim", r=0.006)
    F.box(q0 - 0.24, q1 + 0.24, zt + 0.001, zt + 0.40, 0.001, 0.028, "trim", r=0.006)
    F.box(q0 - 0.32, q1 + 0.32, zt + 0.401, zt + 0.50, 0.001, 0.26, "trim", r=0.012)
    letters(F, "BIBLIOTHEK", (q0 + q1) / 2, zt + 0.200, 0.235, 0.0285, "letters", 0.005, "Poppins-Medium.ttf")
    d0, d1 = -0.14, -0.04                                     # depth of the bronze frame
    D = L.DOOR
    a0, a1 = A(D["y"] + D["w"] / 2), A(D["y"] - D["w"] / 2)
    hd = z + D["h"]
    f = 0.05
    for p, q in ((q0, q0 + f), (a0 - f, a0), (a1, a1 + f), (q1 - f, q1)):
        F.box(p, q, z + 0.0005, zt, d0, d1, "bronze", r=0.003)
    for p, q in ((q0 + f, a0 - f), (a1 + f, q1 - f)):
        F.box(p, q, z + 0.0005, z + 0.12, d0, d1, "bronze", r=0.003)
        F.box(p, q, hd, hd + 0.08, d0, d1, "bronze", r=0.003)
        F.box(p, q, zt - f, zt, d0, d1, "bronze", r=0.003)
        m = (p + q) / 2
        F.box(m - 0.02, m + 0.02, z + 0.1201, hd - 0.0001, d0, d1, "bronze", r=0.003)
        for g0, g1 in ((p, m - 0.02), (m + 0.02, q)):
            F.quad(g0, g1, z + 0.12, hd, -0.09, "pane_used")
        F.quad(p, q, hd + 0.08, zt - f, -0.09, "pane")
    F.box(a0, a1, hd, hd + 0.08, d0, d1, "bronze", r=0.003)
    F.box(a0, a1, zt - f, zt, d0, d1, "bronze", r=0.003)
    F.quad(a0, a1, hd + 0.08, zt - f, -0.09, "pane")
    for zz in L.HINGES:                                       # hinge plates between frame and leaf
        b.abox(L.X_WALL + 0.1402, L.DOOR_LEAF["x"] - 0.0123, L.DOOR_LEAF["y"] - 0.009, L.DOOR_LEAF["y"] + 0.009, z + zz - 0.054, z + zz + 0.054, "inox", r=0.001)
    b.obj("main_building", coll)
    # door leaf: glass in a bronze frame, bar handles; origin on the hinge axis, closed = along -y
    E = L.DOOR_LEAF
    b = MB(501)
    w, h, t, g = E["w"], E["h"], E["t"], 0.008
    for p in ((0, 0.075, g, g + h), (w - 0.075, w, g, g + h), (0.075, w - 0.075, g, g + 0.16), (0.075, w - 0.075, g + h - 0.09, g + h)):
        b.abox(p[0], p[1], -t / 2, t / 2, p[2], p[3], "bronze", r=0.003)
    b.quad([(0.075, 0, g + 0.16), (w - 0.075, 0, g + 0.16), (w - 0.075, 0, g + h - 0.09), (0.075, 0, g + h - 0.09)], "pane_used")
    for s in (-1, 1):
        y = s * L.HANDLE["d"]
        b.tube([(w - 0.115 + 0.075, y, L.HANDLE["z0"]), (w - 0.115 + 0.075, y, L.HANDLE["z1"])], L.HANDLE["r"], "inox", 16)
        for zz in (L.HANDLE["z0"] + 0.08, L.HANDLE["z1"] - 0.08):
            b.tube([(w - 0.04, s * t / 2, zz), (w - 0.04, y - s * L.HANDLE["r"] * 0.9, zz)], 0.008, "inox", 10, caps=False)
    for zz in L.HINGES:                                       # knuckles round the axis
        b.rev([(0.0001, zz - 0.055), (0.0115, zz - 0.055), (0.012, zz - 0.0545), (0.012, zz + 0.0545), (0.0115, zz + 0.055), (0.0001, zz + 0.055)], "inox", 20)
    a = math.radians(E["open"] - 90)
    o = b.obj("door_leaf", coll, (E["x"], E["y"], z), a)
    return o


def cafe_front(coll):
    b = MB(520)
    r = np.random.default_rng(52)
    n = (0, 1.0, 0)                                           # south side of the square, looking north
    photo_house(b, (19.45, L.Y_S), n, "cafe", L.Z2, r, depth=10.9, door=None, side=(0, 1), rooftop="roof_clay", dormers=2, shop="CAFÉ AM PLATZ", style="frame_green", awning="awning_red", zfoot=0.0)
    b.obj("house_cafe", coll)
    b = MB(522)                                               # piers in the corners of the square, where the cornices of the main building end; wall of the yard
    b.abox(19.475, 20.60, L.Y_N + 0.03, L.Y_N + 1.0, L.Z2 + 0.0006, L.Z2 + 12.0, "pls_sage", r=0.01)
    b.obj("house_pier_n", coll)
    b = MB(523)
    b.abox(19.475, 20.60, L.Y_S - 1.0, L.Y_S - 0.03, L.Z2 + 0.0006, L.Z2 + 12.0, "pls_salmon", r=0.01)
    b.obj("house_pier_s", coll)
    b = MB(524)
    b.abox(13.56, 13.80, L.Y_S - 11.36, L.Y_S - 11.03, L.Z1 + 0.0006, 3.2, "wall_old", r=0.01)
    b.obj("house_yard_wall", coll)


# ------------------------------------------------------------------ the old walls of the terrace, stone by stone
# Faces of single stones in the scans (left, right, top, bottom as shares of the picture, joints left out), and the size of a scan in metres
STONES = {"wall_old_a": (1.75, ((0.905, 1.255, 0.072, 0.302), (0.265, 0.572, 0.072, 0.302), (0.59, 0.878, 0.076, 0.302), (0.206, 0.495, 0.318, 0.565), (0.51, 0.835, 0.318, 0.565), (0.852, 1.195, 0.318, 0.565),
                                 (0.297, 0.428, 0.585, 0.815), (0.44, 0.92, 0.585, 0.815), (0.935, 1.285, 0.585, 0.815), (0.138, 0.508, 0.838, 1.06), (0.528, 0.715, 0.838, 1.06), (0.735, 1.12, 0.838, 1.06))),
          "wall_old_b": (1.9, ((0.147, 0.463, 0.010, 0.190), (0.482, 0.772, 0.010, 0.190), (0.79, 1.13, 0.010, 0.190), (0.047, 0.273, 0.210, 0.392), (0.292, 0.655, 0.210, 0.392), (0.678, 0.838, 0.210, 0.392),
                               (0.022, 0.368, 0.410, 0.595), (0.388, 0.562, 0.410, 0.595), (0.582, 1.0, 0.410, 0.595), (-0.035, 0.302, 0.615, 0.798), (0.316, 0.742, 0.615, 0.798), (0.762, 0.942, 0.615, 0.798),
                               (0.192, 0.508, 0.818, 0.992), (0.528, 0.632, 0.818, 0.992), (0.652, 1.0, 0.818, 0.992)))}


def _old_stone(key, val, sat, tone):
    def f(m):
        """Weathered sandstone: black crust and runs below the joints of the coping, moss and splashes at the foot, every stone its own tone."""
        n = Nodes(m)
        q = bl.tex_files(key)
        v = n.uv(1.0)
        c = n.hsv(n.img(q["color"], v), s=sat, v=n.math("MULTIPLY_ADD", n.attr("tint"), 0.16 * val, val))
        c = n.mix(c, tone, 1.0, "MULTIPLY")
        p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
        run = n.math("ADD", p.outputs[0], p.outputs[1])
        s = n.noise(1.0, n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", run, 4.3), 1: n.math("MULTIPLY", p.outputs[2], 0.5)}).outputs[0], 6, 0.65)
        k = n.math("MULTIPLY", n.ramp(s, 0.50, 0.76, 0.0, 0.62), n.ramp(n.noise(0.7, detail=2), 0.40, 0.62))
        c = n.mix(c, n.mix(c, (0.25, 0.235, 0.21), 1.0, "MULTIPLY"), k)
        g = n.noise(2.4, detail=7, rough=0.68)
        foot = n.ramp(n.math("ADD", p.outputs[2], n.ramp(g, 0.3, 0.7, -0.20, 0.20)), L.Z1 + 0.02, L.Z1 + 0.40, 0.85, 0.0)
        c = n.mix(c, n.mix(n.mix(c, (0.30, 0.255, 0.20), 1.0, "MULTIPLY"), (0.045, 0.062, 0.018), n.ramp(g, 0.52, 0.64, 0.0, 0.7)), foot)
        c, r, nn, sp = n.rain(c, 0.9, n.normal(q["normal"], v, 1.15), porous=0.85, foot=L.Z1, run=n.ramp(s, 0.60, 0.80, 0.0, 0.8), spec=0.25, bias=n.math("MULTIPLY", n.attr("tint"), 0.2))
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    return f


MATS["wall_old_a"] = _old_stone("ph/large_sandstone_blocks_01_2k", 0.95, 0.60, (1.0, 0.985, 0.95))
MATS["wall_old_b"] = _old_stone("ph/medieval_blocks_03_2k", 1.45, 0.55, (1.0, 0.975, 0.92))
pbr("wall_old_m", "acg/Concrete034_2K", 0.9, val=0.62, sat=0.8, macro=0.35, nstr=1.6, tone=(1.0, 0.95, 0.84), rain=dict(porous=1.0, cavity=0.8, foot=L.Z1))


def _face(b, P, t, n, w, z0, z1, mat, r, deep, tint, top=None):
    """One dressed face, w wide from P along t, up from z0 to z1 (top(s): a sloping upper edge), outward n: worn hand-made edges down to the mortar at depth deep."""
    size, src = STONES[mat]
    h = z1 - z0
    fit = [q for q in src if (q[1] - q[0]) * size > 0.86 * w and (q[3] - q[2]) * size > 0.80 * h] or [max(src, key=lambda q: min((q[1] - q[0]) * size / w, (q[3] - q[2]) * size / h))]
    q = fit[int(r.integers(0, len(fit)))]
    s = min(1.0, (q[1] - q[0]) * size / w, (q[3] - q[2]) * size / h)
    uw, vh = w * s / size, h * s / size
    u0 = q[0] + r.uniform(0, max(q[1] - q[0] - uw, 0))
    v0 = 1 - q[3] + r.uniform(0, max(q[3] - q[2] - vh, 0))
    mir = r.random() < 0.5
    rim = []
    nw, nh = max(2, int(w / 0.045)), max(2, int(h / 0.045))
    zt = top or (lambda a: z1)
    for i in range(nw):
        rim.append((w * i / nw, z0, 0, -1))
    for i in range(nh):
        rim.append((w, z0 + (zt(w) - z0) * i / nh, 1, 0))
    for i in range(nw):
        a = w * (1 - i / nw)
        rim.append((a, zt(a), 0, 1))
    for i in range(nh):
        rim.append((0.0, zt(0) - (zt(0) - z0) * i / nh, -1, 0))
    rim = np.array(rim, float)
    m = len(rim)
    room = np.array([min(zt(a) - z0, w) for a in rim[:, 0]])   # thin ends of a cut stone get a narrow edge
    e = 0.0055 + 0.0045 * np.abs(np.convolve(np.tile(r.normal(0, 1, m), 3), (0.25, 0.5, 0.25), "same")[m:2 * m]) + (r.random(m) < 0.05) * r.uniform(0.004, 0.016, m)      # chipped here and there
    e = np.minimum(e, 0.17 * room)
    mid = np.array([w / 2, (z0 + zt(w / 2)) / 2])
    corner = np.zeros(m, bool)
    corner[[0, nw, nw + nh, 2 * nw + nh]] = True
    d = rim[:, 2:4].copy()
    d[corner] = np.sign(rim[corner, :2] - mid)
    face = float(r.uniform(0.0, 0.0045))                       # this stone stands back a little and is not quite in plane
    tx, tz = r.normal(0, 0.004, 2)
    lay = lambda a, z: face + np.clip((a - w / 2) * tx + (z - mid[1]) * tz, -0.002, 0.004) + 0.0002      # noqa: E731
    rings = []
    for k, (inn, dd, nz) in enumerate(((2.4, 0.0, 1.0), (1.0, 0.0010, 0.92), (0.30, 0.0045, 0.55), (0.0, deep, 0.15))):
        a = rim[:, 0] - d[:, 0] * e * inn
        z = rim[:, 1] - d[:, 1] * e * inn
        dep = lay(a, z) + dd if k < 3 else np.full(m, deep)
        V = np.asarray(P)[None] + a[:, None] * t + z[:, None] * UP - dep[:, None] * n
        dn = d / np.linalg.norm(d, axis=1, keepdims=True)
        N = unit(nz * n[None] + math.sqrt(max(0.0, 1 - nz * nz)) * (dn[:, :1] * t + dn[:, 1:] * UP))
        UV = np.stack([u0 + (uw - a * s / size if mir else a * s / size), v0 + (z - z0) * s / size], 1)
        rings.append((V, N, UV))
    c = np.asarray(P) + mid[0] * t + mid[1] * UP - lay(*mid) * n
    V = np.vstack([c[None]] + [q[0] for q in rings])
    N = np.vstack([n[None]] + [q[1] for q in rings])
    UV = np.vstack([[(u0 + uw / 2, v0 + (mid[1] - z0) * s / size)]] + [q[2] for q in rings])
    i = np.arange(m)
    j = (i + 1) % m
    F = [np.stack([np.zeros(m, int), 1 + i, 1 + j], 1)] + []
    Q = np.vstack([np.stack([1 + k * m + i, 1 + (k + 1) * m + i, 1 + (k + 1) * m + j, 1 + k * m + j], 1) for k in range(3)])
    b.raw(V, F + [Q], mat, UV, N, tint, uvoff=False)


def ashlar(b, x0, x1, y0, y1, z0, z1, r, top=None, courses=None, sides=("w", "s", "e", "n")):
    """Free-standing wall of dressed stones in courses of different height; the stones at the ends are one piece with the face round the corner.
    top(x): sloping upper edge of a stair cheek (then only for walls along x)."""
    C = [np.array(p, float) for p in ((x0, y1, 0), (x0, y0, 0), (x1, y0, 0), (x1, y1, 0))]                       # round the wall, outside on the left hand
    side = dict(w=(C[0], C[1]), s=(C[1], C[2]), e=(C[2], C[3]), n=(C[3], C[0]))
    if courses is None:
        courses, z = [z0], z0
        while z1 - z > 0.36:
            z += float(r.choice((0.20, 0.235, 0.27, 0.31), p=(0.2, 0.3, 0.3, 0.2)))
            if z1 - z < 0.17:
                z = (courses[-1] + z1) / 2
            courses.append(z)
        courses.append(z1)
    J = 0.0045                                                 # half a joint
    thick = min(x1 - x0, y1 - y0)
    for nm in sides:
        A, B = side[nm]
        t = unit(B - A)
        n = np.array([t[1], -t[0], 0.0])
        ln = float(np.linalg.norm(B - A))
        for ci, (a, c) in enumerate(zip(courses[:-1], courses[1:])):
            if ln <= thick + 0.01:
                cut = [0.0, ln]
            else:
                first = lambda e: (0.44, 0.27)[(ci + e) % 2] + r.uniform(-0.04, 0.06)      # noqa: E731
                lo, hi = first(0), ln - first(1)
                if hi - lo < 0.18:
                    cut = [0.0, ln] if ln < 0.6 else [0.0, ln * r.uniform(0.38, 0.62), ln]
                else:
                    k = max(1, int(round((hi - lo) / r.uniform(0.40, 0.56))))
                    g = r.uniform(0.62, 1.38, k)
                    cut = [0.0, *(lo + (hi - lo) * np.concatenate([[0], np.cumsum(g) / g.sum()])), ln]
            for p, q in zip(cut[:-1], cut[1:]):
                u, v = p + (J * r.uniform(0.7, 1.7) if p > 0 else 0.0), q - (J * r.uniform(0.7, 1.7) if q < ln else 0.0)
                f = None
                za, zb = a + J * r.uniform(0.7, 1.5), c - J * r.uniform(0.7, 1.5)
                if top is not None:
                    X = lambda s, u=u: float((A + t * (u + s))[0])                          # noqa: E731
                    q_ = np.linspace(u, v, 200)
                    ok = q_[[top(float((A + t * e_)[0])) - za > 0.045 for e_ in q_]]
                    if len(ok) < 2 or ok[-1] - ok[0] < 0.06:
                        continue
                    u, v = float(ok[0]), float(ok[-1])
                    if min(top(X(0, u)), top(X(v - u, u))) < zb:
                        f = lambda s, zb=zb, X=X, u=u: min(zb, top(X(s, u)) - 0.003)      # noqa: E731
                m = "wall_old_a" if r.random() < 0.72 else "wall_old_b"
                _face(b, A + t * u, t, n, v - u, za, zb, m, r, 0.021, float(r.normal(0, 0.55)), f)
        # mortar: in some joints flush, in others washed out
        nu, nv = max(2, int(ln / 0.035)), max(2, int((z1 - z0) / 0.035))
        s = np.linspace(0.004, ln - 0.004, nu)
        z = np.linspace(z0, z1, nv)
        S, Z = np.meshgrid(s, z, indexing="ij")
        dep = 0.0140 + 0.0020 * np.sin(S * 2.3 + 5 * Z + r.uniform(0, 6)) + 0.0015 * np.sin(S * 7.1 - Z * 9 + r.uniform(0, 6)) + r.uniform(-0.0012, 0.0012, S.shape)
        if top is not None:
            Z = np.minimum(Z, np.array([top(float((A + t * q)[0])) - 0.002 for q in s])[:, None])
        b.sheet(A + S[..., None] * t + Z[..., None] * UP - dep[..., None] * n, "wall_old_m")


def coping(b, x0, x1, y0, y1, z1, r):
    """Coping stones of 60 mm, 0.7 to 1.3 m long, each a little askew under its level top."""
    along = 1 if y1 - y0 > x1 - x0 else 0
    a, c = (y0, y1) if along else (x0, x1)
    k = max(1, int(round((c - a) / 1.05)))
    g = r.uniform(0.75, 1.25, k)
    cut = a + (c - a) * np.concatenate([[0], np.cumsum(g) / g.sum()])
    for p, q in zip(cut[:-1], cut[1:]):
        p, q = p + r.uniform(0.0015, 0.004), q - r.uniform(0.0015, 0.004)
        i, j = r.uniform(0, 0.003, 2)
        box = (x0 + i, x1 - j, p, q) if along else (p, q, y0 + i, y1 - j)
        b.abox(*box, z1 - L.COPING + 0.0005, z1, "coping", r=float(r.uniform(0.005, 0.009)), tint=float(r.uniform(-1, 1)))


def walls(coll):
    """Terrace and ramp walls (layout.WALLS) and the cheeks of the stairs, stone by stone. Outer planes and heights are those of the layout."""
    g = L.WALL_IN
    for n, x0, x1, y0, y1, z0, z1 in L.WALLS:
        r = np.random.default_rng(sum(map(ord, n)))
        b = MB(sum(map(ord, n)))
        ashlar(b, x0 + g, x1 - g, y0 + 0.001, y1 - 0.001, L.Z1 - 0.12, z1 - L.COPING, r)
        coping(b, x0, x1, y0, y1, z1, r)
        b.obj(n, coll)
    C = L.CHEEKS
    for j, (y0, y1) in enumerate(C["y"]):
        r = np.random.default_rng(630 + j)
        b = MB(30 + j)
        x0, xs, x1, z0, z1 = C["x0"], L.X_SQ, C["x1"], C["z0"], C["z1"]
        k, h = (z1 - z0) / (xs - x0), L.COPING
        a = math.atan(k)
        zc = lambda x: z0 + (x - x0) * k                      # noqa: E731
        ashlar(b, x0 + g, x1 - g, y0 + g, y1 - g, L.Z1 - 0.05, z1 - h, r, top=lambda x: min(z1 - h, max(zc(x) - h / math.cos(a), z0 - h * math.cos(a) - 0.004)), courses=[L.Z1 - 0.05, 0.36, 0.60, 0.86, 1.13, z1 - h])
        # coping: two sloping stones and a level one
        ln = (xs - x0) / math.cos(a)
        for i in range(2):
            m = (i + 0.5) / 2
            c = np.array([x0 + (xs - x0) * m, (y0 + y1) / 2, zc(x0 + (xs - x0) * m)]) + h / 2 * np.array([math.sin(a), 0, -math.cos(a)])
            R = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])
            b.box(c, (ln / 4 - 0.002, (y1 - y0) / 2, h / 2), "coping", r=0.006, R=R, tint=float(b.r.uniform(-1, 1)))
        b.abox(xs + h * math.sin(a) + 0.002, x1, y0, y1, z1 - h, z1, "coping", r=0.006, tint=0.3)
        b.obj(f"stair_cheek{j}", coll)


def build(coll):
    r = np.random.default_rng(77)
    distance(coll)
    main_front(coll)
    Y, X = L.Y_N, L.X_NSIDE
    # north side of the square, a = towards +x is left to right seen from the south: n = (0,-1,0), u = (1,0,0)
    photo_row("house_n", coll, (X, Y), (0, -1.0, 0), [("n0", dict(side=(1, 0), depth=10.5, door=None, shop="BUCHHANDLUNG", style="shutter_blue", zfoot=-0.2, dormers=2, shop_a0=1.27, rooftop="roof_pan")), ("n1", dict(depth=9.0, door=None, dormers=2, rooftop="roof_dark", pitch=50))], L.Z2, 1)
    # south side: cafe house from the corner x = 13.5
    cafe_front(coll)
    # east side of the street, north and south of the square: n = (-1,0,0), a runs towards -y
    row("house_ne", coll, (X, 47.0), (-1.0, 0, 0), (8.0, 7.6, 7.38), L.Z1, r, 2, depth=10.0)
    photo_row("house_se", coll, (X, L.Y_S - 11.5), (-1.0, 0, 0), [("se0", dict(side=(1, 0), depth=11.0, door=2, dormers=2, rooftop="roof_pan")), ("se1", dict(depth=12.0, dormers=1, rooftop="roof_dark", pitch=48)), ("se2", dict(depth=10.0, door=1, dormers=3))], L.Z1, 3)
    # west side of the street: n = (1,0,0), a runs towards +y
    photo_row("house_w", coll, (L.X_WEST, -3.5), (1.0, 0, 0), [("w0", dict(side=(1, 0), depth=9.0, door=2)), ("w1", dict(depth=9.0, door=None, rooftop="roof_dark", dormers=1, shop="BÄCKEREI", style="frame_brown", awning="awning_cream"))], L.Z1, 4)
    row("house_w", coll, (L.X_WEST, -3.5), (1.0, 0, 0), (8.6, 7.4, 9.2, 8.0, 8.8, 8.4), L.Z1, r, 4, 2, depth=9.0, per={0: dict(tone="ochre", floors=3, style=1, side=(1, 0)), 1: dict(tone="white", shop="BÄCKEREI", style=1, awning="awning_red"), 2: dict(tone="rose", style=2), 3: dict(style=8)})
    # beyond the park
    row("house_park", coll, (-34.0, -48.0), (1.0, 0, 0), (9.0, 6.4, 11.2, 7.3, 10.6, 8.7), L.Z1, r, 7, depth=9.0, near=False)
    # street ends
    row("house_ne_end", coll, (L.X_WEST - 1, 47.0), (0, -1.0, 0), (8.0, 8.1), 0.0, r, 5, depth=10.0, near=False)
    photo_row("house_se_end", coll, (X + 1, -47.0), (0, 1.0, 0), [("e0", dict(dormers=1, rooftop="roof_pan", pitch=50)), ("e1", dict(dormers=3, rooftop="roof_dark", pitch=47)), ("e2", dict(door=1, rooftop="roof_pan"))], 0.0, 6)
