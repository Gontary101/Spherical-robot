"""The lit room behind the entrance: polished terrazzo, timber slats, desk, shelves with books, lift."""
import math
import os

import bpy
import mathutils
import numpy as np

import bl
import drape
import ground
import layout as L
import props
import town
from bl import MATS, MB, Nodes, pbr, plain
from street_things import put, tree_of

UP = np.array([0, 0, 1.0])


def _terrazzo(m):
    """Ground and polished, dulled where everybody walks (door, desk, lift), black strokes of rubber heels, a cleaner's cloth marks."""
    n = Nodes(m)
    f = bl.tex_files("acg/Terrazzo005_2K")
    v = n.uv(0.34)
    c = n.hsv(n.img(f["color"], v), s=0.6, v=n.ramp(n.noise(0.8, detail=4), 0.3, 0.7, 0.60, 0.70))
    c = n.mix(c, (0.40, 0.385, 0.36), 0.35)
    c = n.mix(c, (1.0, 0.94, 0.84), 1.0, "MULTIPLY")
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    x, y = p.outputs[0], p.outputs[1]

    def lane(x0, y0, x1, y1, w):                              # nearness to the way from one place to another
        ln = math.hypot(x1 - x0, y1 - y0)
        ux, uy = (x1 - x0) / ln, (y1 - y0) / ln
        dx, dy = n.math("SUBTRACT", x, x0), n.math("SUBTRACT", y, y0)
        across = n.math("ABSOLUTE", n.math("ADD", n.math("MULTIPLY", dx, -uy), n.math("MULTIPLY", dy, ux)))
        along = n.math("ADD", n.math("MULTIPLY", dx, ux), n.math("MULTIPLY", dy, uy))
        ends = n.math("MULTIPLY", n.ramp(along, -0.5, 0.3), n.ramp(along, ln + 0.5, ln - 0.3))
        return n.math("MULTIPLY", n.ramp(across, w, w * 0.25), ends)
    walk = n.math("MAXIMUM", lane(20.3, -1.2, 24.1, -1.9, 0.75), lane(21.9, -1.0, 25.4, 1.3, 0.60))
    cloud = n.noise(2.2, detail=8, rough=0.7)
    dull = n.math("ADD", n.ramp(cloud, 0.40, 0.75, 0.0, 0.55), n.math("MULTIPLY", walk, n.ramp(cloud, 0.3, 0.6, 0.45, 0.95)), clamp=True)
    mop = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.pos(), "Rotation": (0, 0, 0.5), "Scale": (1.1, 11.0, 1.0)}).outputs[0], 4, 0.6)
    dull = n.math("ADD", dull, n.ramp(mop, 0.45, 0.75, 0.0, 0.25), clamp=True)
    F = FLOOR
    q = n.new("ShaderNodeCombineXYZ", {0: n.ramp(x, F[0], F[1]), 1: n.ramp(y, F[2], F[3])}).outputs[0]
    m3 = n.new("ShaderNodeSeparateColor", {0: n.img(os.path.join(bl.ASSETS, "derived", "lobby_floor.png"), q, True, "EXTEND")})
    wet, dirt, dark = m3.outputs[0], m3.outputs[1], m3.outputs[2]                                          # props_art.floor_map
    c = n.mix(c, n.mix(c, (0.70, 0.66, 0.60), 1.0, "MULTIPLY"), n.math("MULTIPLY", walk, n.ramp(cloud, 0.3, 0.65, 0.35, 0.90)))                   # the track is greyer, the sealer has gone
    # laid in fields of 1.2 m with zinc strips; every field has its own mix
    cell = n.new("ShaderNodeTexWhiteNoise", {0: n.new("ShaderNodeCombineXYZ", {0: n.math("FLOOR", n.math("DIVIDE", x, FIELD)), 1: n.math("FLOOR", n.math("DIVIDE", y, FIELD))}).outputs[0]}).outputs[0]
    c = n.hsv(c, v=n.math("MULTIPLY_ADD", cell, 0.07, 0.965))
    gap = lambda t: n.math("ABSOLUTE", n.math("SUBTRACT", n.math("PINGPONG", t, FIELD / 2), 0.0))          # noqa: E731
    near = n.math("MINIMUM", gap(x), gap(y))
    strip, grime = n.ramp(near, 0.0022, 0.0014), n.ramp(near, 0.012, 0.0015)
    c = n.mix(c, (0.105, 0.090, 0.070), n.math("MULTIPLY", grime, n.ramp(cloud, 0.3, 0.7, 0.15, 0.65)))
    c = n.mix(c, (0.20, 0.195, 0.18), strip)
    c = n.mix(c, n.mix(c, (0.42, 0.37, 0.31), 1.0, "MULTIPLY"), n.math("MULTIPLY", dirt, 0.62))
    c = n.mix(c, (0.040, 0.037, 0.035), n.math("MULTIPLY", dark, 0.75))
    c = n.hsv(c, v=n.math("MULTIPLY_ADD", wet, -0.30, 1.0))
    r = n.math("ADD", n.ramp(dull, 0.0, 1.0, 0.045, 0.34), n.math("ADD", n.math("MULTIPLY", dirt, 0.24), n.math("MULTIPLY", dark, 0.20)))
    r = n.math("MULTIPLY_ADD", wet, n.math("SUBTRACT", 0.025, r), r)
    nn = n.bump(n.noise(0.9, detail=2), 0.004, 0.12)
    nn = n.bump(n.math("ADD", wet, n.math("MULTIPLY", grime, -0.35)), 0.0006, 0.6, nn)
    n.bsdf(c, r, n.math("MULTIPLY", strip, 0.6), nn, Specular_IOR_Level=0.58)


FLOOR, FIELD = (19.95, 26.05, -5.05, 2.65), 1.2               # as in props_art.floor_map


def _matting(m):
    """Ribbed mat of the entrance: sand and grey dust between the ribs, trodden smooth in the middle."""
    n = Nodes(m)
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    mid = n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", p.outputs[1], -1.2)), 0.75, 0.15)
    fuzz = n.noise(420, detail=2)
    c = n.hsv((0.036, 0.034, 0.032, 1.0), v=n.ramp(fuzz, 0.3, 0.7, 0.55, 1.5))
    dust = n.math("MULTIPLY", n.ramp(n.noise(4.5, detail=8, rough=0.72), 0.36, 0.70), n.math("MULTIPLY_ADD", mid, 0.42, 0.22))
    c = n.mix(c, (0.175, 0.150, 0.118), dust)
    v = n.new("ShaderNodeTexVoronoi", {"Vector": n.pos(), "Scale": 210.0})
    k = n.new("ShaderNodeSeparateColor", {0: v.outputs["Color"]})
    grit = n.math("MULTIPLY", n.math("LESS_THAN", v.outputs["Distance"], 0.20), n.math("GREATER_THAN", n.math("MULTIPLY", k.outputs[0], n.ramp(n.noise(3.0, detail=4), 0.35, 0.7, 0.6, 1.15)), 0.86))
    c = n.mix(c, n.mix((0.34, 0.29, 0.22), (0.10, 0.085, 0.07), k.outputs[1]), grit)
    n.bsdf(c, 0.95, 0.0, n.bump(n.math("ADD", fuzz, n.math("MULTIPLY", grit, 1.2)), 0.0016, 0.9), Specular_IOR_Level=0.2, Sheen_Weight=0.15)


def _scuffed(n, k, vec):
    """Wall that people, chairs and trolleys have touched."""
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    h = n.math("SUBTRACT", p.outputs[2], L.Z2)
    run = n.math("ADD", p.outputs[0], p.outputs[1])
    low = n.math("MULTIPLY", n.ramp(h, 1.15, 0.75), n.ramp(h, 0.10, 0.25))
    q = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", run, 3.2), 1: n.math("MULTIPLY", h, 55.0)}).outputs[0]
    stroke = n.math("MULTIPLY", n.ramp(n.noise(1.0, q, 2), 0.67, 0.72), n.ramp(n.noise(0.9, detail=3), 0.46, 0.60))
    k["color"] = n.mix(k["color"], (0.640, 0.615, 0.560), 0.80)                                          # two coats of paint over the plaster
    k["normal"] = n.bump(n.noise(230, detail=3, rough=0.6), 0.0007, 0.5, k["normal"])
    soil = n.math("MULTIPLY", n.ramp(n.noise(1.4, detail=6, rough=0.65), 0.45, 0.75), n.ramp(h, 1.7, 0.2, 0.10, 0.50))
    c = n.mix(k["color"], n.mix(k["color"], (0.62, 0.56, 0.47), 1.0, "MULTIPLY"), soil)
    k["color"] = n.mix(c, (0.16, 0.15, 0.14), n.math("MULTIPLY", n.math("MULTIPLY", stroke, low), 0.55))


MATS["terrazzo"] = _terrazzo
MATS["mat_rib"] = _matting
pbr("lobby_wall", "acg/PaintedPlaster017_2K", 2.6, val=1.18, sat=0.3, macro=0.03, nstr=0.10, tone=(1.0, 0.965, 0.90), extra=_scuffed)
plain("ceiling", (0.78, 0.77, 0.74), 0.9, noise=0.02, scale=3)
def _kicked(n, k, vec):
    """Front of the desk: shoe polish and dents below knee height, darker where hands pull the doors."""
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    h = n.math("SUBTRACT", p.outputs[2], L.Z2)
    q = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", n.math("ADD", p.outputs[0], p.outputs[1]), 9.0), 1: n.math("MULTIPLY", h, 70.0)}).outputs[0]
    stroke = n.math("MULTIPLY", n.ramp(n.noise(1.0, q, 2), 0.63, 0.69), n.math("MULTIPLY", n.ramp(h, 0.42, 0.14), n.ramp(n.noise(2.4, detail=3), 0.40, 0.58)))
    c = n.mix(k["color"], (0.045, 0.036, 0.030), n.math("MULTIPLY", stroke, 0.65))
    grease = n.math("MULTIPLY", n.ramp(n.noise(5.5, detail=5, rough=0.6), 0.48, 0.72), n.math("MULTIPLY", n.ramp(h, 0.55, 0.85), n.ramp(h, 1.10, 1.00)))
    c = n.mix(c, n.mix(c, (0.62, 0.52, 0.42), 1.0, "MULTIPLY"), grease)
    k["color"] = n.mix(c, n.mix(c, (0.60, 0.55, 0.50), 1.0, "MULTIPLY"), n.math("MULTIPLY", n.ramp(h, 0.16, 0.07), 0.8))
    k["rough"] = n.math("MULTIPLY_ADD", grease, -0.16, k["rough"])


def _counter(n, k, vec):
    """Desk top: rings of cups, a rubbed edge on the visitors' side, streaks of the cloth."""
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    x, y = p.outputs[0], p.outputs[1]
    c, wob = k["color"], n.ramp(n.noise(30, detail=3), 0.3, 0.7, -0.0016, 0.0016)
    for u, v, q, a in ((24.752, -1.655, 0.034, 0.60), (24.900, -1.560, 0.036, 0.35), (25.17, -2.05, 0.034, 0.5), (24.79, -2.62, 0.030, 0.4)):
        d = n.new("ShaderNodeVectorMath", {0: n.new("ShaderNodeCombineXYZ", {0: x, 1: y}).outputs[0], 1: (u, v, 0.0)}, operation="DISTANCE").outputs["Value"]
        ring = n.math("MULTIPLY", n.ramp(n.math("ABSOLUTE", n.math("SUBTRACT", n.math("ADD", d, wob), q)), 0.0022, 0.0008), n.ramp(n.noise(24, detail=2), 0.36, 0.52))
        c = n.mix(c, n.mix(c, (0.34, 0.24, 0.17), 1.0, "MULTIPLY"), n.math("MULTIPLY", ring, a))
    rub = n.math("MULTIPLY", n.ramp(x, 24.665, 24.605), n.ramp(n.noise(4.0, detail=6, rough=0.65), 0.35, 0.65))
    c = n.mix(c, n.mix(c, (0.70, 0.62, 0.54), 1.0, "MULTIPLY"), n.math("MULTIPLY", rub, 0.8))
    wipe = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.pos(), "Rotation": (0, 0, 0.3), "Scale": (26.0, 2.2, 1.0)}).outputs[0], 4, 0.6)
    k["color"] = c
    k["rough"] = n.math("ADD", k["rough"], n.ramp(wipe, 0.4, 0.7, -0.05, 0.10))


pbr("oak", "ph/oak_veneer_01_2k", 1.5, val=0.62, sat=0.88, macro=0.05, tintk=0.10, spec=0.45, tone=(1.0, 0.90, 0.78))
pbr("oak_top", "ph/oak_veneer_01_2k", 1.5, val=0.56, sat=0.88, macro=0.05, rough=(0.15, 0.65), spec=0.5, tone=(1.0, 0.90, 0.78), extra=_counter)
pbr("oak_front", "ph/oak_veneer_01_2k", 1.5, val=0.62, sat=0.88, macro=0.07, tintk=0.14, spec=0.45, tone=(1.0, 0.90, 0.78), extra=_kicked)
plain("skirting", (0.16, 0.12, 0.085), 0.45, noise=0.08, scale=8)
plain("felt", (0.045, 0.043, 0.040), 0.95, noise=0.05, scale=30)
plain("black_wood", (0.022, 0.020, 0.018), 0.45, noise=0.05, scale=30)
plain("mount", (0.74, 0.72, 0.68), 0.85)
plain("screen", (0.010, 0.010, 0.011), 0.12)


def _lift(m):
    """Brushed steel: grain upright, wiped, with hands at the height of the button."""
    n = Nodes(m)
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    h = n.math("SUBTRACT", p.outputs[2], L.Z2)
    g = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.pos(), "Scale": (900.0, 900.0, 5.0)}).outputs[0], 3)
    hands = n.math("MULTIPLY", n.ramp(n.noise(8.0, detail=6, rough=0.65), 0.46, 0.66), n.math("MULTIPLY", n.ramp(h, 0.7, 1.0), n.ramp(h, 1.7, 1.35)))
    c = n.hsv((0.50, 0.495, 0.48, 1.0), v=n.math("ADD", n.ramp(g, 0.3, 0.7, 0.86, 1.08), n.math("MULTIPLY", hands, -0.14)))
    kick = n.math("MULTIPLY", n.ramp(n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.pos(), "Scale": (5.0, 5.0, 60.0)}).outputs[0], 2), 0.62, 0.68), n.ramp(h, 0.4, 0.1))
    c = n.mix(c, (0.05, 0.048, 0.045), n.math("MULTIPLY", kick, 0.5))
    n.bsdf(c, n.math("ADD", n.ramp(g, 0.3, 0.7, 0.26, 0.38), n.math("MULTIPLY", hands, 0.16)), 1.0, n.bump(g, 0.00012, 0.4), Anisotropic=0.6)


MATS["lift_steel"] = _lift


def _tube_light(color, power):
    """Opal cover of a ceiling lamp. The area light beside it does the lighting; here the camera and mirrors see its true brightness."""
    def build(m):
        n = Nodes(m)
        lp = n.new("ShaderNodeLightPath")
        s = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
        w = n.math("ABSOLUTE", n.math("SUBTRACT", s.outputs[0], 0.065))
        k = n.math("MULTIPLY", n.ramp(w, 0.062, 0.018, 0.45, 1.25), n.math("SUBTRACT", 1.0, lp.outputs["Is Diffuse Ray"]))
        n.surface(n.new("ShaderNodeEmission", {"Color": (*color, 1.0), "Strength": n.math("MULTIPLY", k, power)}))
        m.cycles.emission_sampling = "NONE"
    return build


WARM = ((1.0, 0.80, 0.58), (1.0, 0.80, 0.58), (1.0, 0.88, 0.73))                                          # the last row was fitted with new tubes
LIGHT = (26.0, 42.0, 60.0)                                    # W per row: a sensor dims those near the glass; the day outside gives 9 W/m2
for _i, _c in enumerate(WARM):
    MATS[f"panel_light{_i}"] = _tube_light(_c, LIGHT[_i] / (math.pi * 0.13 * 4.5))
bl.glow("led", (1.0, 0.45, 0.12), 6.0)


def _book(m):
    n = Nodes(m)
    c = n.img(os.path.join(bl.ASSETS, "derived", "books.png"), n.uv(1.0), ext="EXTEND")
    n.bsdf(n.hsv(c, v=0.80), n.ramp(n.noise(4, detail=0), 0.35, 0.65, 0.35, 0.70), 0.0, Specular_IOR_Level=0.4)


def _pages(m):
    n = Nodes(m)
    s = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
    q = n.noise(1.0, n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", s.outputs[0], 2600.0)}).outputs[0], 1)
    c = n.hsv((0.60, 0.545, 0.43, 1.0), v=n.math("MULTIPLY_ADD", n.attr("tint"), 0.12, n.ramp(q, 0.3, 0.7, 0.72, 1.05)))
    n.bsdf(c, 0.9, Specular_IOR_Level=0.2)


MATS["book"], MATS["pages"] = _book, _pages


plain("cork", (0.36, 0.22, 0.12), 0.95, noise=0.20, scale=120, bump=0.0008, bscale=260)


def _cotton(m):
    """Raw cotton, plain weave, handled for years: grey at the straps and along the bottom."""
    n = Nodes(m)
    p, u = n.objpos(), n.new("ShaderNodeSeparateXYZ", {0: n.uv(1.0)})
    w = n.math("MULTIPLY", n.math("SINE", n.math("MULTIPLY", u.outputs[0], 2 * math.pi / 0.0011)), n.math("SINE", n.math("MULTIPLY", u.outputs[1], 2 * math.pi / 0.0011)))
    fleck = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.uv(1.0), "Scale": (900, 60, 1)}).outputs[0], 3)
    c = n.hsv((0.47, 0.405, 0.30, 1.0), v=n.math("ADD", n.ramp(fleck, 0.3, 0.7, 0.86, 1.10), n.math("MULTIPLY", w, 0.04)))
    z = n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[2]
    soil = n.math("MULTIPLY", n.ramp(n.noise(12, p, 6, 0.65), 0.35, 0.70), n.math("MAXIMUM", n.ramp(z, 0.09, 0.0), n.ramp(z, 0.33, 0.42)))
    c = n.mix(c, (0.20, 0.165, 0.12), n.math("MULTIPLY", soil, 0.65))
    a = n.bsdf(c, 0.95, 0.0, n.bump(n.math("ADD", w, n.math("MULTIPLY", fleck, 0.8)), 0.0003, 0.6), link=False, Specular_IOR_Level=0.15, Sheen_Weight=0.1)
    n.surface(n.new("ShaderNodeMixShader", {0: 0.12, 1: a, 2: n.new("ShaderNodeBsdfTranslucent", {0: c})}))


MATS["tote"] = _cotton


def _jacket(m):
    """Waxed cotton of a work jacket: olive brown, pale where it creases and at the seams, a little shine."""
    n = Nodes(m)
    p = n.objpos()
    u = n.new("ShaderNodeSeparateXYZ", {0: n.uv(1.0)})
    w = n.math("MULTIPLY", n.math("SINE", n.math("MULTIPLY", n.math("ADD", u.outputs[0], u.outputs[1]), 2 * math.pi / 0.0016)), 1.0)
    old_ = n.ramp(n.noise(9, p, 7, 0.7), 0.40, 0.68)
    c = n.mix((0.040, 0.041, 0.028), (0.088, 0.082, 0.056), n.math("MULTIPLY", old_, 0.8))
    q = n.new("ShaderNodeNewGeometry").outputs["Pointiness"]
    c = n.mix(c, (0.135, 0.125, 0.090), n.math("MULTIPLY", n.ramp(q, 0.52, 0.62), 0.55))
    c = n.hsv(c, v=n.ramp(w, -1, 1, 0.93, 1.05))
    nn = n.bump(n.math("ADD", n.math("MULTIPLY", w, 0.2), n.noise(160, p, 4, 0.7)), 0.0005, 0.6)
    n.bsdf(c, n.ramp(old_, 0, 1, 0.52, 0.78), 0.0, nn, Specular_IOR_Level=0.35, Sheen_Weight=0.05)


MATS["jacket"] = _jacket
plain("mug", (0.055, 0.085, 0.12), 0.25, noise=0.05, scale=20, Coat_Weight=0.5)
plain("coffee", (0.030, 0.013, 0.006), 0.08)
plain("note_yellow", (0.78, 0.62, 0.13), 0.8)
plain("phone", (0.075, 0.074, 0.072), 0.42, noise=0.08, scale=50)
plain("tin", (0.30, 0.31, 0.31), 0.38, 0.9, noise=0.12, scale=40)
plain("pen_blue", (0.015, 0.040, 0.22), 0.25)
plain("pen_red", (0.35, 0.020, 0.018), 0.25)
plain("pencil", (0.50, 0.26, 0.035), 0.40)
plain("lanyard", (0.020, 0.085, 0.10), 0.85, noise=0.10, scale=300)
plain("newsprint", (0.55, 0.53, 0.47), 0.9, noise=0.05, scale=30)
plain("crook", (0.13, 0.060, 0.025), 0.30, noise=0.12, scale=30, Coat_Weight=0.5)
plain("extinguisher", (0.42, 0.010, 0.012), 0.24, noise=0.07, scale=14, Coat_Weight=0.4)
plain("umbrella_black", (0.012, 0.012, 0.014), 0.45, noise=0.12, scale=40, bump=0.0004, bscale=700)
plain("umbrella_red", (0.20, 0.012, 0.022), 0.48, noise=0.12, scale=40, bump=0.0004, bscale=700)


def _leaf_dry(m):
    n = Nodes(m)
    v = n.noise(2.6, n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0], 5)
    c = n.mix((0.21, 0.125, 0.040), (0.10, 0.045, 0.018), n.ramp(n.math("ADD", v, n.math("MULTIPLY", n.attr("tint"), 0.12)), 0.35, 0.65))
    n.bsdf(c, 0.55, 0.0, Specular_IOR_Level=0.35)


MATS["leaf_dry"] = _leaf_dry
plain("twig", (0.115, 0.080, 0.052), 0.8, noise=0.1, scale=120)
plain("leaf_grey", (0.150, 0.165, 0.115), 0.62, noise=0.12, scale=60, tintk=0.28)


def _apple(m):
    n = Nodes(m)
    p = n.objpos()
    q = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": p, "Scale": (150.0, 150.0, 14.0)}).outputs[0], 4)
    s = n.ramp(n.math("ADD", n.noise(16, p, 2), n.math("MULTIPLY", q, 0.35)), 0.50, 0.80)
    c = n.mix((0.36, 0.30, 0.055), n.mix((0.30, 0.022, 0.018), (0.36, 0.075, 0.030), q), s)
    n.bsdf(c, 0.28, 0.0, n.bump(n.noise(300, p, 2), 0.0002, 0.3), Subsurface_Weight=0.12, Subsurface_Radius=(0.006, 0.002, 0.001), Subsurface_Scale=0.5)


MATS["apple"] = _apple
bl.glow("exit_green", (0.02, 0.55, 0.16), 2.2)
bl.glow("exit_white", (0.9, 1.0, 0.92), 3.0)


_BOOKS = None
SUBJECTS = (0, 1, 2, 3, 0, 1, 2, 3, 4, 5, 6, 7, 11, 10, 9, 8, 4, 5, 6, 7)


def book(b, o, ax, up, out, k, dep, tint):
    """One book: spine (picture k of the chart, rounded), covers in its colour, pages 3 mm inside them. o = foot of the spine's left edge,
    ax = along the shelf, up, out = towards the reader."""
    global _BOOKS
    if _BOOKS is None:
        import json
        _BOOKS = json.load(open(os.path.join(bl.ASSETS, "derived", "books.json")))
    u0, u1, v0, v1, t, h, hard = _BOOKS[k % len(_BOOKS)]
    P = lambda a, z, d: o + a * ax + z * up + d * out                                                      # noqa: E731
    e = 0.0032 if hard else 0.0002
    c = 0.0024 if hard else 0.0005
    q = np.linspace(-1, 1, 7)
    bulge = (0.0045 if hard else 0.0012) * min(1.0, t / 0.025)
    G = np.array([[P((x + 1) / 2 * t, z, -bulge * x * x) for z in (0.0, h)] for x in q])
    N = np.array([[bl.unit(out + 0.75 * bulge / 0.0045 * x * ax)] * 2 for x in q])
    U = np.array([[(u0 + (x + 1) / 2 * (u1 - u0), v) for v in (v0, v1)] for x in q])
    f = np.array([[i * 2, (i + 1) * 2, (i + 1) * 2 + 1, i * 2 + 1] for i in range(6)])
    b.raw(G.reshape(-1, 3), f, "book", U.reshape(-1, 2), N.reshape(-1, 3), 0.0, uvoff=False)
    uc = [(u0 + 0.12 * (u1 - u0), v0 + 0.45 * (v1 - v0)), (u0 + 0.12 * (u1 - u0), v0 + 0.55 * (v1 - v0))]
    for a0, a1 in ((0.0, c), (t - c, t)):                      # the two covers
        V = np.array([P(a, z, d) for d in (-bulge, -dep) for z in (0.0, h) for a in (a0, a1)])
        F = np.array([[0, 2, 6, 4], [1, 5, 7, 3], [2, 3, 7, 6], [4, 6, 7, 5], [0, 4, 5, 1]])
        for g in F:
            n = bl.unit(np.cross(V[g[1]] - V[g[0]], V[g[2]] - V[g[0]]))
            m = V[g].mean(0) - V.mean(0)
            g = g if n @ m > 0 else g[::-1]
            b.raw(V[g], np.array([[0, 1, 2, 3]]), "book", [uc[0], uc[0], uc[1], uc[1]], np.tile(n if n @ m > 0 else -n, (4, 1)), 0.0, uvoff=False)
    b.quad([P(c, h - e, -bulge - 0.001), P(t - c, h - e, -bulge - 0.001), P(t - c, h - e, -dep + e), P(c, h - e, -dep + e)], "pages", [(0, 0), (t, 0), (t, 0.1), (0, 0.1)], tint)
    b.quad([P(c, e, -dep + e), P(t - c, e, -dep + e), P(t - c, h - e, -dep + e), P(c, h - e, -dep + e)][::-1], "pages", [(0, 0), (t, 0), (t, 0.1), (0, 0.1)], tint)
    return t, h


def shelve(b, S, a, c, z, room, depth, r):
    """Fill one compartment as readers leave it: runs from the left, from the right or both, gaps in between, books that lean on their neighbour, lie on
    the shelf or on top of the others, one turned to show its cover; some compartments tight, a few all but empty."""
    import json
    global _BOOKS
    if _BOOKS is None:
        _BOOKS = json.load(open(os.path.join(bl.ASSETS, "derived", "books.json")))
    fit = [i for i, q in enumerate(_BOOKS) if q[5] < room - 0.006]
    ax, up, out = S.u, np.array([0, 0, 1.0]), S.n
    size = r.choice([0.19, 0.21, 0.23, 0.25])                  # neighbours are of a kind
    fit = sorted(fit, key=lambda i: abs(_BOOKS[i][5] - size) + 0.085 * r.random())[:110]
    front, W = depth - 0.030, c - a
    pushed = float(r.choice([0.0, 0.0, 0.012, 0.035]))         # some rows stand further back
    tall = []                                                 # (from, to, height) of what stands
    pick = lambda: int(r.choice(fit))                         # noqa: E731

    def dep(h, d):
        return min(float(r.uniform(0.60, 0.74)) * h, d - 0.020)

    def run(k, end, sg, other=None):
        """Upright books from k to end (sg 1: to the right, -1: to the left), the last one leaning if there is room for it, up to the end of the other row"""
        n, hl, wild = 0, 0.0, float(r.uniform(0.003, 0.012))
        while True:
            i = pick()
            t, h = _BOOKS[i][4], _BOOKS[i][5]
            if (end - k) * sg < t:
                break
            d = front - pushed - float(np.clip(abs(r.normal(0, wild)), 0, 0.03)) - (float(r.uniform(0.02, 0.07)) if r.random() < 0.07 else 0.0)
            x = k if sg > 0 else k - t
            book(b, S.P(x, z, d), ax, up, out, i, dep(h, d), float(r.normal(0, 1)))
            tall.append((x, x + t, h))
            k += sg * (t + float(abs(r.normal(0, 0.0004))) + 0.0002)
            hl, n = h, n + 1
        edge, th, F = (c - 0.004) if sg > 0 else (a + 0.004 if other is None else other + 0.004), math.radians(float(r.uniform(4, 21))), None
        for _ in range(int(r.choice([0, 1, 1, 2, 3])) if n else 0):      # one leans on the row, the next ones on it
            i = pick()
            t, h = _BOOKS[i][4], _BOOKS[i][5]
            G = k + sg * (h * math.sin(th) + 0.0003) if F is None else F          # where it stands on the shelf
            if (F is None and h * math.cos(th) > hl) or (edge - G) * sg < t * math.cos(th) + 0.01:
                break
            d = front - pushed - float(r.uniform(0.0, 0.025))
            if sg > 0:
                o, A, B = S.P(G, z, d), ax * math.cos(th) + up * math.sin(th), up * math.cos(th) - ax * math.sin(th)
            else:
                o, A, B = S.P(G - t * math.cos(th), z + t * math.sin(th), d), ax * math.cos(th) - up * math.sin(th), up * math.cos(th) + ax * math.sin(th)
            book(b, o, A, B, out, i, min(0.67 * h, depth - 0.055 - pushed), float(r.normal(0, 1)))
            k, F = G + sg * (t * math.cos(th) + 0.003), G + sg * (t / math.cos(th) + 0.0004)
        return k

    def lying(x0, x1, y, n):
        for _ in range(n):
            i = pick()
            t, h = _BOOKS[i][4], _BOOKS[i][5]
            if h > x1 - x0 - 0.004:
                continue
            x = x0 + float(r.uniform(0, x1 - x0 - h))
            turn = r.random() < 0.8                           # spine to the front, mostly
            if turn:
                book(b, S.P(x + h, y, front - float(r.uniform(0.0, 0.03))), up, -ax, out, i, min(0.66 * h, depth - 0.06), float(r.normal(0, 1)))
            else:
                book(b, S.P(x, y + t, front - float(r.uniform(0.0, 0.03))), -up, ax, out, i, min(0.66 * h, depth - 0.06), float(r.normal(0, 1)))
            y += t + 0.0003
        return y

    kind = r.choice(["left", "right", "both", "tight", "few", "pile", "bare"], p=[0.22, 0.17, 0.27, 0.16, 0.09, 0.06, 0.03])
    lo, hi = a + 0.003, c - 0.003
    if kind == "tight":
        k = run(lo, hi, 1)
    elif kind == "left":
        k = run(lo, a + W * float(r.uniform(0.45, 0.86)), 1)
        if c - k > 0.30 and r.random() < 0.5:
            lying(k + 0.02, hi, z, int(r.integers(1, 5)))
    elif kind == "right":
        k = run(hi, c - W * float(r.uniform(0.45, 0.88)), -1)
        if k - a > 0.30 and r.random() < 0.4:
            lying(lo, k - 0.02, z, int(r.integers(1, 4)))
    elif kind == "both":
        m = float(r.uniform(0.30, 0.62))
        k = run(lo, a + W * m, 1)
        g = float(r.uniform(0.10, 0.26)) * W
        if c - k - g > 0.10:
            q = run(hi, k + g, -1, k)
            if q - k > 0.30 and r.random() < 0.5:
                lying(k + 0.02, q - 0.02, z, 1)
    elif kind == "few":
        k = run(lo, a + 0.03 + W * float(r.uniform(0.08, 0.22)), 1) if r.random() < 0.5 else run(hi, c - 0.03 - W * float(r.uniform(0.08, 0.22)), -1)
    elif kind == "pile":
        lying(a + W * float(r.uniform(0.02, 0.2)), a + W * float(r.uniform(0.55, 0.98)), z, int(r.integers(4, 9)))
    elif r.random() < 0.6:
        lying(a + 0.1 * W, hi, z, 1)
    if tall and r.random() < 0.42:                            # put down on top of the row: it rests on two books on both sides of its middle
        for _ in range(12):
            i = pick()
            t, h = _BOOKS[i][4], _BOOKS[i][5]
            x0, x1 = min(q[0] for q in tall), max(q[1] for q in tall)
            if x1 - x0 < h:
                break
            x = float(r.uniform(x0, x1 - h))
            on = [q for q in tall if q[1] > x and q[0] < x + h]
            if not on:
                continue
            top = max(q[2] for q in on)
            hit = [(max(q[0], x) + min(q[1], x + h)) / 2 for q in on if q[2] > top - 0.0012]
            if top + t < room - 0.012 and min(hit) < x + 0.42 * h and max(hit) > x + 0.58 * h:
                book(b, S.P(x + h, z + top + 0.0002, front - pushed - float(r.uniform(0.0, 0.02))), up, -ax, out, i, min(0.66 * h, depth - 0.07 - pushed), float(r.normal(0, 1)))
                break


def poster(F, a, z, w, name):
    """Poster in a snap frame of aluminium behind a clear sheet."""
    h = w / props.art(name)[4]
    e = 0.021
    l, g = 0.006, 0.0003                                      # the frame lies round the sheet, its lip in front of it
    x0, x1, y0, y1 = a - w / 2 - g, a + w / 2 + g, z - g, z + h + g
    for q in ((x0 - e, x1 + e, y0 - e, y0), (x0 - e, x1 + e, y1, y1 + e), (x0 - e, x0, y0 + g, y1 - g), (x1, x1 + e, y0 + g, y1 - g)):
        F.box(*q, 0.0006, 0.013, "alu", r=0.0015)
    for q in ((x0, x1, y0, y0 + l), (x0, x1, y1 - l, y1), (x0, x0 + l, y0 + l + g, y1 - l - g), (x1 - l, x1, y0 + l + g, y1 - l - g)):
        F.box(*q, 0.0056, 0.0128, "alu", r=0.0010)
    props.sheet(F.b, F.P(a - w / 2, z, 0.0040), F.u, UP, w, name, "print_gloss", wave=0.0011, phase=a)


def photo(name, az, el, fov, w=512, h=724):
    """A framed photograph: a view into the sky scan (its houses and bridges are not used anywhere else)."""
    p = os.path.join(bl.ASSETS, "derived", name + ".png")
    if not os.path.exists(p):
        im = bpy.data.images.load(os.path.join(bl.ASSETS, "hdri", "san_giuseppe_bridge_2k.hdr"))
        W, H = im.size
        a = np.empty(W * H * 4, np.float32)
        im.pixels.foreach_get(a)
        a = a.reshape(H, W, 4)[..., :3]
        t = math.tan(math.radians(fov) / 2)
        X, Y = np.meshgrid(np.linspace(-t, t, w) * w / h, np.linspace(-t, t, h))
        ph = np.arctan2(X, 1.0) + math.radians(az)
        th = np.arctan2(Y, np.hypot(X, 1.0)) + math.radians(el)
        c = a[np.clip(((th / math.pi + 0.5) * H).astype(int), 0, H - 1), ((ph / (2 * math.pi) + 0.5) % 1.0 * W).astype(int)]
        g = float(np.exp(np.log(c.mean(-1) + 1e-4).mean()))
        c = c * 0.20 / g
        c = np.clip(c / (1 + c * 0.8), 0, 1)
        c = (0.75 * c + 0.25 * c.mean(-1, keepdims=True)) ** (1 / 2.2)
        out = bpy.data.images.new(name, w, h)
        out.pixels.foreach_set(np.concatenate([c, np.ones((h, w, 1))], -1).astype(np.float32).ravel())
        out.filepath_raw, out.file_format = p, "PNG"
        out.save()
        bpy.data.images.remove(out)
        bpy.data.images.remove(im)

    def mat(m):
        n = Nodes(m)
        n.bsdf(n.img(p, n.uv(1.0)), 0.35, Specular_IOR_Level=0.3)
    MATS[name] = mat


def framed(F, a, z, name, w=0.52, h=0.735):
    """Black wooden frame, white mount, photograph."""
    e = 0.022
    for q in ((a - w / 2, a + w / 2, z, z + e), (a - w / 2, a + w / 2, z + h - e, z + h), (a - w / 2, a - w / 2 + e, z + e, z + h - e), (a + w / 2 - e, a + w / 2, z + e, z + h - e)):
        F.box(*q, 0.0006, 0.024, "black_wood", r=0.002)
    F.quad(a - w / 2 + e, a + w / 2 - e, z + e, z + h - e, 0.010, "mount")
    x, y = w / 2 - e - 0.055, 0.055 + e
    P = [F.P(a - x, z + y, 0.0104), F.P(a + x, z + y, 0.0104), F.P(a + x, z + h - y, 0.0104), F.P(a - x, z + h - y, 0.0104)]
    F.b.quad(P, name, [(0, 0), (1, 0), (1, 1), (0, 1)], uvoff=False)


def build(coll):
    B = L.LOBBY
    x0, x1, y0, y1, z, h = B["x0"], B["x1"], B["y0"], B["y1"], L.Z2, B["h"]
    P = L.PORTAL
    M = L.MAT
    b = MB(400)
    inside = lambda x, y: M["x0"] < x < M["x1"] and M["y0"] < y < M["y1"]                                 # noqa: E731
    ground.holes(b, [x0, M["x0"], M["x1"], x1 - 0.001], [y0 + 0.001, M["y0"], M["y1"], y1 - 0.001], inside, "terrazzo", z)
    p = np.array([(L.X_WALL + 0.001, P["y0"] + 0.001, z), (x0, P["y0"] + 0.001, z), (x0, P["y1"] - 0.001, z), (L.X_WALL + 0.001, P["y1"] - 0.001, z)])
    b.quad(p, "terrazzo", p[:, :2], uvoff=False)
    b.obj("lobby_floor", coll)
    b = MB(401)
    M = dict(x0=M["x0"] + 0.0006, x1=M["x1"] - 0.0006, y0=M["y0"] + 0.0006, y1=M["y1"] - 0.0006)
    t = 0.004                                                # brass frame, ribbed mat, all flush
    for q in ((M["x0"], M["x0"] + t, M["y0"], M["y1"]), (M["x1"] - t, M["x1"], M["y0"], M["y1"]), (M["x0"] + t, M["x1"] - t, M["y0"], M["y0"] + t), (M["x0"] + t, M["x1"] - t, M["y1"] - t, M["y1"])):
        b.quad([(q[0], q[2], z), (q[1], q[2], z), (q[1], q[3], z), (q[0], q[3], z)], "brass")
    xs = np.arange(M["x0"] + t, M["x1"] - t, 0.0225)
    for i, x in enumerate(xs):
        e = min(x + 0.0225, M["x1"] - t)
        zz = z - 0.0003 if i % 2 else z
        b.quad([(x, M["y0"] + t, zz), (e, M["y0"] + t, zz), (e, M["y1"] - t, zz), (x, M["y1"] - t, zz)], "mat_rib" if i % 2 == 0 else "felt")
    b.obj("lobby_mat", coll)
    # shell
    b = MB(402)
    z += 0.0007
    W = town.Face(b, (x0, y0, 0), (1.0, 0, 0))               # inside of the front wall: a = y - y0
    W.wall(0, y1 - y0, z, z + h, [(P["y0"] - y0, P["y1"] - y0, z, z + P["h"])], "lobby_wall")
    N = town.Face(b, (x0, y1, 0), (0, -1.0, 0))              # a = x - x0
    N.quad(0, x1 - x0, z, z + h, 0, "lobby_wall")
    S = S_ = town.Face(b, (x1, y0, 0), (0, 1.0, 0))          # a = x1 - x
    S.quad(0, x1 - x0, z, z + h, 0, "lobby_wall")
    E = town.Face(b, (x1, y1, 0), (-1.0, 0, 0))              # a = y1 - y
    E.quad(0, y1 - y0, z, z + h, 0, "lobby_wall")
    b.quad([(x0, y1, z + h), (x1, y1, z + h), (x1, y0, z + h), (x0, y0, z + h)], "ceiling")
    for F, a0, a1 in ((W, 0.0, P["y0"] - y0 - 0.001), (W, P["y1"] - y0 + 0.001, y1 - y0), (N, 0.013, x1 - x0 - 0.013), (S, 0.013, x1 - x0 - 0.013)):
        F.box(a0, a1, z + 0.0005, z + 0.10, 0.0002, 0.012, "skirting", r=0.003)
    b.obj("lobby_shell", coll)
    z -= 0.0007
    # timber slats behind the desk, lift beside them
    b = MB(403)
    E.b = b
    a0, a1 = y1 + 0.25, y1 - y0 - 0.02
    E.quad(a0, a1, z + 0.02, z + 2.72, 0.004, "felt")
    a = a0
    while a < a1 - 0.03:
        E.box(a, a + 0.030, z + 0.02, z + 2.72, 0.005, 0.042, "oak", r=0.002, tint=float(b.r.uniform(-1, 1)))
        a += 0.046
    town.letters(E, "AUSKUNFT", (a0 + a1) / 2 - 0.3, z + 2.92, 0.17, 0.001, "letters", 0.012, "Poppins-Medium.ttf")
    b.obj("lobby_slats", coll)
    b = MB(404)
    E.b = b
    a = y1 - 1.35                                            # lift, middle at y = 1.35
    w = 1.0
    for q in ((a - w / 2 - 0.09, a - w / 2 - 0.0005), (a + w / 2 + 0.0005, a + w / 2 + 0.09)):
        E.box(*q, z + 0.0005, z + 2.16, 0.001, 0.045, "lift_steel", r=0.003)
    E.box(a - w / 2 - 0.09, a + w / 2 + 0.09, z + 2.1605, z + 2.26, 0.001, 0.045, "lift_steel", r=0.003)
    for s in (-1, 1):
        E.box(min(a, a + s * w / 2) + 0.001, max(a, a + s * w / 2) - 0.001, z + 0.006, z + 2.155, 0.001, 0.018, "lift_steel", r=0.002)
    E.box(a + w / 2 + 0.22, a + w / 2 + 0.30, z + 1.0, z + 1.22, 0.001, 0.010, "lift_steel", r=0.002)
    for i in range(2):
        b.rev([(0.013, 0.0), (0.013, 0.004), (0.011, 0.0055), (0.0001, 0.0055)], "led" if i else "steel", 20, c=E.P(a + w / 2 + 0.26, z + 1.06 + 0.09 * i, 0.0102), R=np.stack([E.u, np.array([0, 0, 1.0]), E.n], 1))
    b.obj("lift", coll)
    # desk
    D = L.DESK
    b = MB(405)
    zt = z + D["h"]
    b.abox(D["x0"], D["x1"], D["y0"], D["y1"], zt - 0.04, zt, "oak_top", r=0.004, grain=1)
    b.abox(D["x0"] + 0.045, D["x1"] - 0.02, D["y0"] + 0.045, D["y1"] - 0.045, z + 0.0005, z + 0.08, "felt", r=0.002)
    n = 4
    for i in range(n):
        a, c = D["y0"] + 0.015 + (D["y1"] - D["y0"] - 0.03) * i / n, D["y0"] + 0.015 + (D["y1"] - D["y0"] - 0.03) * (i + 1) / n
        b.abox(D["x0"] + 0.015, D["x0"] + 0.035, a + 0.0015, c - 0.0015, z + 0.081, zt - 0.0405, "oak_front", r=0.0025, tint=float(b.r.uniform(-1.6, 1.6)))
    for y, s in ((D["y0"] + 0.015, 1), (D["y1"] - 0.035, 1)):
        b.abox(D["x0"] + 0.0355, D["x1"] - 0.015, y, y + 0.02, z + 0.081, zt - 0.0405, "oak_front", r=0.0025)
    b.abox(D["x0"] + 0.0352, D["x0"] + 0.0372, D["y0"] + 0.0353, D["y1"] - 0.0353, z + 0.0802, zt - 0.0403, "oak", r=0.0005)     # hardboard that carries the fronts,
    b.abox(D["x0"] + 0.0373, D["x0"] + 0.0600, D["y0"] + 0.0460, D["y1"] - 0.0460, z + 0.0802, z + 0.0822, "oak", r=0.0005)      # with its foot on the plinth
    props.sheet(b, ((D["x0"] + D["x1"]) / 2 + 0.1485, D["y1"] - 0.0145, z + 0.52), (-1, 0, 0), (0, 0, 1), 0.297, "return", "print", wave=0.0003, n=(4, 3))         # on the end that faces the door
    b.obj("desk", coll)
    base = [bpy.data.objects["desk"]]
    b = MB(406)                                              # screen on the desk
    b.box((0, 0, 0.004), (0.10, 0.12, 0.004), "black_plastic", r=0.002)
    b.box((0.03, 0, 0.16), (0.009, 0.03, 0.152), "black_plastic", r=0.003)
    b.box((0.012, 0, 0.32), (0.007, 0.27, 0.16), "black_plastic", r=0.003)
    b.box((0.0205, 0, 0.32), (0.001, 0.262, 0.152), "screen", r=0.0)
    b.box((0.0005, 0, 0.292), (0.0095, 0.150, 0.085), "black_plastic", r=0.007)                         # back: housing with air slots, foot joint, plugs
    for i in range(23):
        b.box((-0.0090, -0.110 + 0.010 * i, 0.352), (0.0003, 0.0030, 0.0090), "ink", r=0.0)
    b.box((-0.0100, 0, 0.268), (0.0035, 0.036, 0.036), "black_plastic", r=0.0025)
    b.box((-0.0100, 0.095, 0.231), (0.0010, 0.022, 0.010), "sign_white", r=0.0003)
    for y in (-0.085, -0.060):
        b.box((-0.002, y, 0.200), (0.005, 0.0075, 0.012), "ink", r=0.002)
        b.tube([(-0.002, y, 0.190), (0.000, y * 0.95, 0.120), (0.012, y * 0.6, 0.045), (0.050, y * 0.4, 0.0115), (0.110, y * 0.3 - 0.01, 0.0045)], 0.0026, "ink", 8)
    me = b.mesh("unit_screen")
    T = tree_of(base)
    put(coll, "desk_screen", me, 24.93, -1.35, zt + 0.02, 0.12, T)
    q = bl.gltf("desk_lamp_arm_01")
    o = next(iter(q.values()))
    v, _ = bl.arrays(o.data)
    lo = v.min(0)
    foot = v[v[:, 2] < lo[2] + 0.02].mean(0)
    for m in o.data.materials:
        if "_light" in m.name:                                # its bulb
            props.Refit(m).give(Emission_Color=(1.0, 0.70, 0.40, 1.0), Emission_Strength=60.0)
    bl.move(o.data, bl.EYE, (-foot[0], -foot[1], -lo[2]))
    o = put(coll, "desk_lamp", o.data, 24.98, -2.75, zt + 0.02, 2.6, T)
    a = bpy.data.lights.new("desk_bulb", "SPOT")              # it is on: warm light on the papers
    a.energy, a.color, a.shadow_soft_size, a.spot_size, a.spot_blend = 9.0, (1.0, 0.66, 0.36), 0.022, math.radians(105), 0.35
    a = bpy.data.objects.new("desk_bulb", a)
    a.location, a.visible_camera = (24.90, -2.88, 2.80), False
    a.rotation_euler = mathutils.Vector((0.10, -0.55, 1.0)).to_track_quat("Z", "Y").to_euler()
    coll.objects.link(a)
    q = bl.gltf("ceramic_vase_01")
    put(coll, "desk_vase", next(iter(q.values())).data, 24.92, -0.86, zt + 0.02, 0.0, T)
    b = MB(407)                                              # leaflets
    for i in range(14):
        b.box((0.002 * math.sin(i * 1.7), 0.002 * math.cos(i * 2.3), 0.0006 + i * 0.0012), (0.105, 0.0745, 0.0005), "paper" if i != 13 else "sign_white", r=0, R=bl.rz(0.02 * math.sin(i * 2.1)))
    put(coll, "desk_leaflets", b.mesh("unit_leaflets"), 24.80, -2.1, zt + 0.01, 0.2, T)
    clutter(coll, zt, T)
    desk_more(coll, zt, T)
    # shelves along the south wall
    Q = L.SHELF
    b = MB(408)
    r = np.random.default_rng(12)
    d = Q["d"]
    S = town.Face(b, (Q["x1"], y0, 0), (0, 1.0, 0))
    w = Q["x1"] - Q["x0"]
    n = 4
    for i in range(n + 1):
        a = i * (w - 0.025) / n
        S.box(a, a + 0.025, z + 0.0005, z + Q["h"], 0.013, d, "oak", r=0.0015, tint=float(r.uniform(-1, 1)))
    rows = 6
    for j in range(rows + 1):
        zz = z + 0.08 + (Q["h"] - 0.08 - 0.025) * j / rows
        for i in range(n):
            a, c = i * (w - 0.025) / n + 0.0255, (i + 1) * (w - 0.025) / n - 0.0005
            S.box(a, c, zz, zz + 0.022, 0.013, d - 0.002, "oak", r=0.0015, tint=float(r.uniform(-1, 1)))
            if j == rows:
                continue
            k = SUBJECTS[(j * n + i) % len(SUBJECTS)]
            if r.random() < 0.85:                              # subject on the edge of the board, in a clear holder
                e = a + (c - a) * float(r.uniform(0.12, 0.55))
                S.box(e - 0.057, e + 0.057, zz + 0.0005, zz + 0.0215, d - 0.0019, d - 0.0005, "alu", r=0.0005)
                props.sheet(b, S.P(e - 0.055, zz + 0.001, d - 0.0002), S.u, UP, 0.110, f"shelf_{k}", "print_gloss", n=(2, 2))
            shelve(b, S, a, c, zz + 0.0222, (Q["h"] - 0.08 - 0.025) / rows - 0.022, d, np.random.default_rng(700 + 10 * j + i))
    b.obj("bookshelf", coll)
    # pictures, posters, clock on the north wall
    b = MB(409)
    N.b = b
    poster(N, 1.25, z + 1.15, 0.60, "poster_a")
    poster(N, 2.05, z + 1.15, 0.60, "poster_b")
    S.b = b
    poster(S, Q["x1"] - 24.94, z + 1.02, 0.66, "concert")     # beside the shelves; a runs from their end to the west
    S.b = None
    b.obj("posters", coll)
    for i, (x, az, el) in enumerate(((23.45, -60, 2), (24.35, 100, 3))):
        photo(f"photo_{i}", az, el, 58)
        b = MB(420 + i)
        N.b = b
        framed(N, x - x0, z + 1.20, f"photo_{i}")
        b.obj(f"picture{i}", coll)
    q = bl.gltf("wall_clock")
    o = bl.join(list(q.values()), "wall_clock")
    v, _ = bl.arrays(o.data)
    o.location = (22.95, y1 - float(v[:, 1].max()) - 0.001, z + 2.35)
    coll.objects.link(o)
    fittings(coll, W, N, S_, E, z, h)
    wall_more(coll, W, N, S_, E, z, h)
    # light: three lines of panels in the ceiling
    for i, x in enumerate((21.6, 23.2, 24.9)):
        b = MB(410 + i)
        b.box((x, -1.2, z + h - 0.0190), (0.075, 2.3, 0.0195), "enamel_white", r=0.003)
        q = [(x - 0.065, -3.45, z + h - 0.0392), (x - 0.065, 1.05, z + h - 0.0392), (x + 0.065, 1.05, z + h - 0.0392), (x + 0.065, -3.45, z + h - 0.0392)]
        b.quad(q, f"panel_light{i}", [(p[0] - x + 0.065, p[1]) for p in q], uvoff=False)
        b.obj(f"ceiling_light{i}", coll)
        a = bpy.data.lights.new(f"lobby_light{i}", "AREA")
        a.shape, a.size, a.size_y, a.energy, a.color = "RECTANGLE", 0.13, 4.5, LIGHT[i], WARM[i]
        o = bpy.data.objects.new(f"lobby_light{i}", a)
        o.location = (x, -1.2, z + h - 0.06)
        o.visible_camera = False
        o.visible_glossy = False
        coll.objects.link(o)


def pile(coll, name, x, y, z, yaw, n, k0, base):
    """A few books one on the other, not quite square."""
    r = np.random.default_rng(k0)
    b = MB(434)
    zz = 0.0
    for i in range(n):
        a = float(r.normal(0, 0.12))
        e, f = np.array([math.cos(a), math.sin(a), 0]), np.array([math.sin(a), -math.cos(a), 0])
        t, h = book(b, np.array([0, 0, zz]) - 0.11 * e + 0.07 * f, np.array([0, 0, 1.0]), e, f, k0 + 7 * i, 0.15, 0.0)
        zz += t + 0.0003
    put(coll, name, b.mesh("unit_" + name), x, y, z + 0.02, yaw, base)


def phone(b):
    """Office telephone, one casting with a trough for the handset: display and keys to the right of it, a coiled cord. 210 x 170 x 81 mm, the cord 55 mm beside it."""
    A, B, r = 0.105, 0.085, 0.012
    x, y = np.meshgrid(np.linspace(-A, A, 141), np.linspace(-B, B, 115), indexing="ij")
    soft = lambda q: (lambda t: t * t * (3 - 2 * t))(np.clip(q, 0, 1))                          # noqa: E731

    def top(x, y):
        z = 0.0230 + 0.0385 * (x + A) / (2 * A) + 0.0030 * soft((x - 0.02) / 0.08)
        z = z - 0.0055 * soft((y - 0.024) / 0.010)                                             # the trough and its two cups
        for c in (-0.074, 0.074):
            z = z - 0.0085 * soft((0.0285 - np.hypot(x - c, (y - 0.054) * 1.02)) / 0.007)
        return z - 0.0016 * soft((0.0245 - np.abs(x - 0.066)) / 0.0015) * soft((0.0445 - np.abs(y + 0.030)) / 0.0015)             # glass lies in a recess
    ex, ey = np.maximum(np.abs(x) - (A - r), 0), np.maximum(np.abs(y) - (B - r), 0)
    k = np.minimum(1, r / np.maximum(np.hypot(ex, ey), 1e-9))                                 # square to rounded corners
    x, y = np.sign(x) * (np.minimum(np.abs(x), A - r) + ex * k), np.sign(y) * (np.minimum(np.abs(y), B - r) + ey * k)
    e = np.minimum(r - np.hypot(np.maximum(np.abs(x) - (A - r), 0), np.maximum(np.abs(y) - (B - r), 0)), np.minimum(A - np.abs(x), B - np.abs(y)) * 1.0)
    z = top(x, y) - 0.0045 * (1 - np.sqrt(np.clip(1 - (1 - np.clip(e / 0.0045, 0, 1)) ** 2, 0, 1)))
    b.sheet(np.stack([x, y, z], -1), "phone", uvoff=False)
    i = [(j, 0) for j in range(141)] + [(140, j) for j in range(1, 115)] + [(j, 114) for j in range(139, -1, -1)] + [(0, j) for j in range(113, 0, -1)]
    P = np.array([(x[j], y[j], z[j]) for j in i + i[:1]])
    foot = lambda q, h: np.column_stack([P[:, :2] * q, np.full(len(P), h)])                     # noqa: E731
    b.sheet(np.stack([P, foot(1.0, 0.0085), foot(0.990, 0.0068), foot(0.965, 0.0050), foot(0.955, 0.0004)], 1), "phone", uvoff=False, flip=True)
    tilt = math.atan(0.0385 / (2 * A))
    R, on = bl.ry(-tilt), lambda x, y: float(top(np.array(x), np.array(y)))                    # noqa: E731
    b.box((0.066, -0.030, on(0.066, -0.030) + 0.0006), (0.0235, 0.0435, 0.0009), "screen", r=0.0007, R=bl.ry(-tilt - 0.0030 / 0.08))
    for i in range(4):
        for j in range(3):
            b.box((-0.004 - i * 0.0180, -0.006 - j * 0.0200, on(-0.004 - i * 0.0180, -0.006 - j * 0.0200) + 0.0004), (0.0063, 0.0078, 0.0021), "sign_white" if (i, j) != (3, 0) else "black_plastic", r=0.0016, R=R)
        b.box((-0.004 - i * 0.0180, -0.071, on(-0.004 - i * 0.0180, -0.071) + 0.0002), (0.0045, 0.0072, 0.0016), "black_plastic", r=0.0012, R=R)
    for j in range(4):
        b.box((0.0305, 0.002 - j * 0.0215, on(0.0305, 0.002 - j * 0.0215) + 0.0002), (0.0038, 0.0080, 0.0015), "black_plastic", r=0.0011, R=bl.ry(-tilt - 0.0030 / 0.08))
    b.box((-0.092, -0.030, on(-0.092, -0.030) - 0.0001), (0.0065, 0.036, 0.0004), "sign_white", r=0.0003, R=R)                       # paper strip under a clear cover
    # handset: a flat bow, thick and round at both ends, laid into the cups
    s = np.sin(np.linspace(-math.pi / 2, math.pi / 2, 90)) * 0.100
    w = np.linspace(0, 2 * math.pi, 41)
    u = np.abs(s) / 0.100
    end = np.sqrt(np.clip(1 - np.clip((u - 0.80) / 0.20, 0, 1) ** 2.2, 0, 1))
    wide = (0.0165 + 0.0065 * soft((u - 0.35) / 0.35)) * end + 1e-5
    up, down = (0.0080 + 0.0015 * soft((u - 0.3) / 0.4)) * end, (0.0075 + 0.0105 * soft((u - 0.42) / 0.20)) * end
    c, d = np.sign(np.cos(w)) * np.abs(np.cos(w)) ** 0.72, np.sign(np.sin(w)) * np.abs(np.sin(w)) ** 0.72
    zc = 0.0135 * (1 - (s / 0.100) ** 2)
    S = np.repeat(s[:, None], 41, 1)
    H = np.stack([S, 0.054 + wide[:, None] * c, zc[:, None] + np.where(d > 0, up[:, None], down[:, None]) * d], -1)
    q = (np.abs(H[..., 0]) < A - 0.001) & (H[..., 1] < B - 0.001)
    tip = np.polyfit([-0.074, 0.074], [on(-0.074, 0.054), on(0.074, 0.054)], 1)[0]               # it lies as steep as the casting
    H[..., 2] += tip * S
    gap = (H[..., 2] - top(H[..., 0], H[..., 1]))[q].min()
    H[..., 2] += 0.0003 - gap
    b.sheet(H, "phone", uvoff=False)
    assert H[..., 2].max() < 0.0805, H[..., 2].max()
    # cord: from the lower end of the handset down to the desk, in a bow, back to the casting
    t = np.linspace(0, 1, 1500)
    z0 = float(H[0, :, 2].mean())
    cx, cy = -0.1005 - 0.0490 * np.sin(math.pi * t) ** 0.8, 0.054 - 0.112 * t
    cz = 0.0056 + (z0 - 0.0056) * np.clip(1 - t / 0.20, 0, 1) ** 2 + 0.0030 * np.clip((t - 0.93) / 0.07, 0, 1)
    C, a = np.stack([cx, cy, cz], 1), 2 * math.pi * 52 * t
    T = bl.unit(np.gradient(C, axis=0))
    n1 = bl.unit(np.cross(T, (0, 0, 1.0)))
    n2 = np.cross(n1, T)
    rad = 0.0041 * np.clip(np.minimum(t, 1 - t) * 30, 0, 1)
    b.tube(C + (n1 * np.cos(a)[:, None] + n2 * np.sin(a)[:, None]) * rad[:, None], 0.00115, "phone", 6)


def desk_more(coll, zt, T):
    """Reception at work: sign, bell, telephone, pens, trays, notes, badge on its lanyard, tape, cables."""
    r = np.random.default_rng(79)
    b = MB(460)                                               # sign in a bent acrylic holder, leaning back
    R = bl.ry(-0.22)
    G = [(-0.030, 0, 0.0012), (0.030, 0, 0.0012)]
    b.box((0.0, 0, 0.0012), (0.035, 0.107, 0.0012), "acrylic", r=0.0008)
    b.box(np.array([0.0, 0, 0.078]) + (0.012, 0, 0.0), (0.0011, 0.107, 0.077), "acrylic", r=0.0008, R=bl.ry(0.22))
    o = bl.ry(0.22) @ np.array([-0.0016, 0.105, -0.0735]) + (0.012, 0, 0.078)
    props.sheet(b, o, (0, -1.0, 0), bl.ry(0.22) @ UP, 0.21, "ring", "print_gloss", n=(2, 2))
    del R, G
    put(coll, "desk_sign", b.mesh("unit_sign_ring"), 24.72, -1.17, zt + 0.02, 0.10, T)
    b = MB(461)                                               # counter bell
    b.rev([(0.0001, 0.0002), (0.042, 0.0002), (0.0425, 0.004), (0.040, 0.007), (0.012, 0.009), (0.010, 0.014)], "black_plastic", 36)
    b.rev([(0.0365, 0.0125), (0.0375, 0.0125), (0.0365, 0.020), (0.031, 0.031), (0.021, 0.039), (0.008, 0.043), (0.0045, 0.0435), (0.0045, 0.049), (0.007, 0.051), (0.0068, 0.0535), (0.0001, 0.0545)], "chrome", 40)
    b.rev([(0.0098, 0.0143), (0.0052, 0.0146), (0.0048, 0.0155), (0.0048, 0.0425), (0.0001, 0.0425)], "chrome", 16)                      # the pin that carries it
    b.mesh("unit_bell")                                       # not put down: a set of single clean things is what gives a desk away (its shape stays in dressing.json)
    b = MB(462)
    phone(b)
    put(coll, "desk_phone", b.mesh("unit_phone"), 25.10, -1.82, zt + 0.03, 0.12, T)
    b = MB(463)                                               # pens in a tin
    b.rev([(0.0001, 0.0002), (0.034, 0.0002), (0.035, 0.002), (0.035, 0.098), (0.0342, 0.0985), (0.0335, 0.098), (0.0335, 0.003), (0.0001, 0.003)], "tin", 32)
    for i in range(7):
        a, l = float(r.uniform(0, 6.28)), float(r.uniform(0.125, 0.150))
        p = np.array([0.026 * math.cos(a + 2.7), 0.026 * math.sin(a + 2.7), 0.0065])
        e = bl.unit(np.array([0.028 * math.cos(a), 0.028 * math.sin(a), 0.098]) - p)
        m = str(r.choice(["pen_blue", "pen_red", "pencil", "black_plastic", "pencil"]))
        b.tube([p, p + e * l * 0.9, p + e * l], [0.0037, 0.0037, 0.0030], m, 8)
    put(coll, "desk_pens", b.mesh("unit_pens"), 25.165, -2.085, zt + 0.02, 0.4, T)
    b = MB(464)                                               # two letter trays with post
    for k in range(2):
        z = 0.062 * k
        b.box((0, 0, z + 0.0022), (0.165, 0.125, 0.0018), "phone", r=0.001)
        for y in (-0.1235, 0.1235):
            b.box((0, y, z + 0.030), (0.165, 0.0015, 0.026), "phone", r=0.0008)
        b.box((0.1635, 0, z + 0.030), (0.0015, 0.122, 0.026), "phone", r=0.0008)
        for i in range(9 if k == 0 else 5):
            b.box((float(r.normal(0, 0.004)) - 0.006, float(r.normal(0, 0.003)), z + 0.0045 + 0.0016 * i), (0.1485, 0.105, 0.0004), "paper", r=0, R=bl.rz(float(r.normal(0, 0.02))), tint=float(r.normal(0, 1)))
    props.sheet(b, np.array([0.147, -0.105, 0.062 + 0.0045 + 0.0016 * 5]), (0, 1.0, 0), (-1.0, 0, 0), 0.21, "form", "print", wave=0.0005)
    for x in (-0.150, 0.150):                                # studs under the upper tray
        for y in (-0.1235, 0.1235):
            b.box((x, y, 0.0592), (0.004, 0.0013, 0.0029), "phone", r=0.0004)
    put(coll, "desk_trays", b.mesh("unit_trays"), 25.10, -3.00, zt + 0.02, 0.03, T)
    b = MB(465)                                               # badge and lanyard, thrown down
    props.sheet(b, (-0.043, -0.027, 0.0012), (1.0, 0, 0), (0, 1.0, 0), 0.086, "badge", "print_gloss", n=(2, 2))
    b.box((0, 0, 0.0006), (0.0445, 0.0285, 0.0004), "acrylic", r=0.0)
    a = np.linspace(0, 2 * math.pi, 90)
    lx, ly = 0.055 + 0.085 * (1 - np.cos(a)) * 0.8 + 0.010 * np.sin(3 * a + 0.6), 0.075 * np.sin(a) + 0.020 * np.sin(2 * a)
    e = bl.unit(np.stack([np.gradient(ly), -np.gradient(lx), 0 * lx], 1))
    C = np.stack([lx, ly, 0.0010 + 0.0012 * (np.sin(5 * a) > 0.2)], 1)
    b.sheet(np.stack([C - e * 0.0075, C + e * 0.0075], 1), "lanyard")
    put(coll, "desk_badge", b.mesh("unit_badge"), 24.80, -2.86, zt + 0.02, 2.2, T)
    b = MB(466)                                               # leaflets in a stand of clear plastic
    for k in range(3):
        y = -0.112 + 0.112 * k
        b.box((0.0132, y, 0.0015), (0.0248, 0.054, 0.0015), "acrylic", r=0.0006)
        b.box((0.034, y, 0.080), (0.0010, 0.054, 0.080), "acrylic", r=0.0006, R=bl.ry(0.12))
        n = (7, 3, 9)[k]
        for i in range(n):
            c = np.array([0.026 - 0.0013 * i, y, 0.108]) + (float(r.normal(0, 0.0003)), float(r.normal(0, 0.0012)), float(r.normal(0, 0.0015)))
            b.box(c, (0.0004, 0.0495, 0.105), "paper", r=0, R=bl.ry(0.12))
        c = np.array([0.026 - 0.0013 * n, y, 0.108])
        props.sheet(b, c + bl.ry(0.12) @ np.array([0, 0.0495, -0.105]), (0, -1.0, 0), bl.ry(0.12) @ UP, 0.099, f"leaflet_{k}", "print_gloss", n=(2, 5), wave=0.0004)
        b.box((-0.004 - 0.0006 * n, y, 0.030), (0.0010, 0.054, 0.027), "acrylic", r=0.0006, R=bl.ry(0.12))
    put(coll, "desk_stand", b.mesh("unit_leaflet_stand"), 24.72, -2.45 + 0.02, zt + 0.02, 0.0, T)
    b = MB(467)                                               # tape dispenser
    b.box((0, 0, 0.012), (0.075, 0.026, 0.0118), "black_plastic", r=0.004)
    b.rev([(0.030, -0.011), (0.030, 0.011), (0.020, 0.0112), (0.020, -0.0112), (0.030, -0.011)], "tape", 32, c=(0.022, 0, 0.0545), R=bl.rx(math.pi / 2))
    for y in (-0.0195, 0.0195):
        b.box((0.022, y, 0.0405), (0.020, 0.0025, 0.026), "black_plastic", r=0.002)
    b.rev([(0.0001, -0.0172), (0.0197, -0.0172), (0.0197, 0.0172), (0.0001, 0.0172)], "black_plastic", 24, c=(0.022, 0, 0.0545), R=bl.rx(math.pi / 2))        # the hub the roll turns on
    b.box((-0.066, 0, 0.034), (0.004, 0.017, 0.012), "steel", r=0.0012)
    put(coll, "desk_tape", b.mesh("unit_tape"), 25.13, -2.62, zt + 0.02, 1.35, T)
    b = MB(470)                                               # dried branches in the vase, leaning on its neck
    o = bpy.data.objects["desk_vase"]
    v = tree_of([o])
    mid = np.array([24.92, -0.8647, 2.462])
    neck = lambda a: min(v.ray_cast(mathutils.Vector(mid - (0, 0, q)), mathutils.Vector((math.cos(a), math.sin(a), 0)), 0.2)[3] or 0.03 for q in np.linspace(0, 0.075, 9))         # noqa: E731
    deep = (v.ray_cast(mathutils.Vector(mid), mathutils.Vector((0, 0, -1.0)), 1.0)[3] or 0.08) - 0.0008
    for i in range(9):
        a, t = 0.7 * i + float(r.uniform(-0.3, 0.3)), float(r.uniform(0.16, 0.42))
        d = np.array([math.cos(a) * t, math.sin(a) * t, 1.0])
        ln = float(r.uniform(0.26, 0.52))
        s = np.linspace(0, 1, 12)
        g = np.array([math.cos(a), math.sin(a), 0]) * (neck(a) - 0.0019)
        P = mid + g + (s[:, None] * d + (s ** 2)[:, None] * d * (0.45, 0.45, -0.20)) * ln
        b.tube(np.vstack([[mid - (0, 0, deep) + g * 0.1], P]), 0.0016, "twig", 5)
        for q in range(3, 26):
            c = np.array([np.interp(0.30 + 0.70 * q / 25, s, P[:, k]) for k in range(3)])
            w = float(r.uniform(0, 6.28))
            e = bl.unit(np.array([math.cos(w), math.sin(w), float(r.uniform(-0.1, 0.8))]))
            u = bl.unit(np.cross(e, r.normal(0, 1, 3)))
            l_ = float(r.uniform(0.020, 0.034)) * (1.1 - 0.4 * q / 25)
            x, y = np.meshgrid(np.linspace(0, 1, 6), np.linspace(-1, 1, 3), indexing="ij")
            wd = 0.42 * l_ * np.sin(math.pi * np.clip(x, 0.03, 1.0) ** 0.75) ** 0.7
            b.sheet(c + 0.003 * e + (x * l_)[..., None] * e + (y * wd)[..., None] * u + (0.18 * l_ * (x ** 2 + 0.6 * np.abs(y)))[..., None] * np.cross(e, u), "leaf_grey", np.stack([x, y], -1), tint=float(r.uniform(-1, 1)))
    b.obj("prop_twigs", coll)
    b = MB(471)                                               # an apple for later
    t = np.linspace(0.04, math.pi - 0.05, 22)
    R = 0.036 * (1 + 0.05 * np.cos(t)) * np.sin(t) ** 0.88
    Z = 0.031 * (np.cos(math.pi - t) + 1) - 0.010 * np.exp(-((t - math.pi) / 0.42) ** 2) - 0.0
    b.rev([(0.0001, float(Z[0]) + 0.004)] + [(float(x), float(y)) for x, y in zip(R, Z)], "apple", 36, crease=80)
    b.tube([(0, 0, float(Z[-1]) - 0.002), (0.002, 0.001, float(Z[-1]) + 0.008), (0.005, 0.002, float(Z[-1]) + 0.016)], 0.0012, "twig", 6)
    b.mesh("unit_apple")                                      # not put down either
    b = MB(468)                                               # what is stuck on the desk: note, returned leaflets, a pen
    props.sheet(b, (0.0, 0.0, 0.0007), (0, -1.0, 0), (1.0, 0, 0), 0.076, "note_b", "print", curl=0.004, n=(4, 5))
    put(coll, "desk_note", b.mesh("unit_note"), 24.66, -0.72, zt + 0.02, -0.25, T)
    b = MB(469)
    e = bl.unit(np.array([0.3, 1.0, 0]))
    b.tube([-0.07 * e + (0, 0, 0.0042), 0.055 * e + (0, 0, 0.0042), 0.068 * e + (0, 0, 0.0040), 0.074 * e + (0, 0, 0.0036)], [0.0041, 0.0041, 0.0030, 0.0008], "pen_blue", 10)
    put(coll, "desk_pen", b.mesh("unit_pen"), 24.70, -1.95, zt + 0.02, 0.5, T)


def jacket(coll, at):
    """Hung up in drape.py: a lined jacket by the loop in its collar."""
    if drape.has("jacket"):
        b = MB(481)
        drape.tailor(b, *drape.soft(None, "jacket", "jacket", 0.0016, 1, at), "jacket", 0.0016)
        q = np.linspace(-0.9, math.pi + 0.9, 28)              # the loop itself, a cord round the peg, sewn to the collar with both ends
        C = np.array([(0.0, 0.0044, -0.0112), *((0.0, 0.0095 * math.cos(k), 0.0095 * math.sin(k)) for k in q), (0.0, -0.0044, -0.0112)])
        b.tube(C + at - (0.021, 0, 0), 0.0009, "jacket", 8)
        b.obj("hung_jacket", coll)


def wall_more(coll, W, N, S, E, z, h):
    """A jacket on its peg, floor plan by the lift, fire extinguisher, umbrellas, detector and speaker in the ceiling. Solid ones: prop_*."""
    x0, x1, y0, y1 = (L.LOBBY[k] for k in ("x0", "x1", "y0", "y1"))
    xs = x1 - 0.042                                           # face of the slats
    b = MB(480)
    for y in (-0.42, -0.98, -1.54):                           # turned pegs
        b.rev([(0.0085, 0.0), (0.0085, 0.056), (0.014, 0.060), (0.0155, 0.068), (0.012, 0.075), (0.0001, 0.077)], "black_wood", 20, c=(xs - 0.0004, y, z + 1.72), R=bl.ry(-math.pi / 2))
    b.obj("lobby_pegs", coll)
    jacket(coll, np.array([xs - 0.001, -0.42, z + 1.72]))
    b = MB(483)
    for F in (W, N, S, E):
        F.b = b
    a = y1 - 0.12
    E.box(a - 0.135, a + 0.135, z + 1.32, z + 1.32 + 0.354, 0.0004, 0.004, "acrylic", r=0.001)
    props.sheet(b, E.P(a - 0.13, z + 1.327, 0.0046), E.u, UP, 0.26, "floors", "print_gloss", n=(2, 2))
    a = 24.80 - x0
    N.box(a - 0.10, a + 0.10, z + 1.55, z + 1.75, 0.0004, 0.002, "enamel_white", r=0.0005)
    props.sheet(b, N.P(a - 0.10, z + 1.55, 0.0024), N.u, UP, 0.20, "fire", "print_gloss", n=(2, 2))
    N.box(a - 0.028, a + 0.028, z + 0.72, z + 0.80, 0.0004, 0.012, "steel_paint", r=0.002)
    c = np.array([23.9, -1.95, z + h])                        # smoke detector, speaker, a hatch
    b.rev([(0.052, 0.0), (0.052, 0.012), (0.040, 0.020), (0.036, 0.034), (0.020, 0.040), (0.0001, 0.041)], "enamel_white", 32, c=c, R=bl.rx(math.pi))
    c = np.array([22.4, 0.6, z + h])
    b.rev([(0.105, 0.0), (0.105, 0.004), (0.098, 0.008), (0.092, 0.006), (0.0001, 0.006)], "enamel_white", 40, c=c, R=bl.rx(math.pi))
    for i in range(1, 6):
        for k in range(6 * i):
            t = 2 * math.pi * k / (6 * i)
            b.rev([(0.0035, 0.0064), (0.0001, 0.0064)], "ink", 6, c=c + (0.0155 * i * math.cos(t), 0.0155 * i * math.sin(t), 0), R=bl.rx(math.pi))
    b.obj("lobby_signs", coll)
    b = MB(484)                                               # fire extinguisher on its hook
    y = y1 - 0.012 - 0.0755
    c = (24.80, y, z + 0.33)
    b.rev([(0.0001, 0.004), (0.050, 0.0), (0.068, 0.010), (0.075, 0.030), (0.075, 0.395), (0.071, 0.425), (0.055, 0.455), (0.028, 0.472), (0.020, 0.476), (0.020, 0.500), (0.0001, 0.500)], "extinguisher", 44, c=c)
    b.box((c[0], y, c[2] + 0.512), (0.016, 0.030, 0.012), "black_plastic", r=0.003)
    b.box((c[0], y - 0.020, c[2] + 0.545), (0.010, 0.062, 0.005), "black_plastic", r=0.003, R=bl.rx(0.24))
    b.box((c[0], y - 0.018, c[2] + 0.522), (0.009, 0.058, 0.004), "black_plastic", r=0.003, R=bl.rx(-0.05))
    b.rev([(0.0165, 0.0), (0.0165, 0.012), (0.0145, 0.014), (0.0001, 0.014)], "sign_white", 20, c=(c[0] + 0.016, y - 0.004, c[2] + 0.505), R=bl.ry(math.pi / 2))
    q = np.linspace(0, 1, 24)
    P = np.stack([-0.018 - 0.082 * np.sin(math.pi * np.clip(q * 1.15, 0, 1)) ** 0.8, np.full(24, -0.02), 0.505 - 0.33 * q], 1)
    k = [16, 17, 18, 23]                                      # from here round the bottle; the horn hangs beside it, within the square of its collision shape
    P[16:, 0], P[16:, 1] = np.interp(range(16, 24), k, (-0.0775, -0.0665, -0.0650, -0.0638)), np.interp(range(16, 24), k, (-0.040, -0.0585, -0.0622, -0.0638))
    b.tube(P + (c[0], y, c[2]), 0.0075, "rubber", 10)
    b.tube([(c[0] - 0.0638, y - 0.0638, c[2] + 0.19), (c[0] - 0.0638, y - 0.0638, c[2] + 0.11)], [0.009, 0.0110], "black_plastic", 12)
    u0, u1, v0, v1, q = props.art("foam")
    a = np.linspace(-0.72, 0.72, 13)
    G = np.array([[(c[0] + 0.0756 * math.sin(t), y - 0.0756 * math.cos(t), c[2] + 0.16 + 0.147 * k) for k in (0, 1)] for t in a])
    b.sheet(G, "print_gloss", np.array([[(u0 + (u1 - u0) * i / 12, v0 + (v1 - v0) * k) for k in (0, 1)] for i in range(13)]), uvoff=False)
    b.obj("prop_extinguisher", coll)
    b = MB(485)                                               # umbrella stand: rolled sheet with holes for the eye, a dish for the water
    X, Y = 20.52, 1.08
    b.rev([(0.0001, 0.0006), (0.118, 0.0006), (0.121, 0.004), (0.121, 0.020), (0.118, 0.0215), (0.114, 0.0205), (0.113, 0.006), (0.0001, 0.006)], "steel_paint", 40, c=(X, Y, z))
    b.rev([(0.105, 0.0065), (0.105, 0.478), (0.1075, 0.482), (0.1075, 0.487), (0.1035, 0.487), (0.1035, 0.0065)], "steel_paint", 40, c=(X, Y, z))
    b.obj("prop_stand", coll)
    b = MB(486)
    umbrella(b, np.array([X - 0.046, Y - 0.050, z + 0.0072]), np.array([X + 0.042, Y + 0.046, z + 0.487]), 0.90, "umbrella_black", True)
    umbrella(b, np.array([X + 0.052, Y - 0.040, z + 0.0072]), np.array([X - 0.046, Y - 0.040, z + 0.487]), 0.84, "umbrella_red", False)
    b.obj("prop_umbrellas", coll)
    b = MB(487)                                               # leaves the plants have dropped
    r = np.random.default_rng(91)
    T = [t for t in L.THINGS if t[0] in ("tubplant2", "tubplant3", "tubplant4")]
    for t in T:
        for _ in range(9):
            a, q = float(r.uniform(0, 6.28)), float(r.uniform(0.22, 0.52))
            x, y = t[2] + q * math.cos(a), t[3] + q * math.sin(a)
            if x0 + 0.08 < x < x1 - 0.08 and y0 + 0.08 < y < y1 - 0.08 and not (x < L.SHELF["x1"] + 0.06 and y < y0 + L.SHELF["d"] + 0.06) and not (x > 24.55 and y > -3.3 and y < 0.6):
                dry_leaf(b, (x, y, z), float(r.uniform(0, 6.28)), float(r.uniform(0.035, 0.065)), r)
    b.obj("prop_leaves", coll)


def umbrella(b, foot, at, length, m, crook):
    """Furled umbrella from its tip through the point `at` (rim of the stand)."""
    e = bl.unit(at - foot)
    u = bl.unit(np.cross(e, (0.3, 1.0, 0)))
    v = np.cross(e, u)
    r = np.random.default_rng(int(length * 100))
    b.tube([foot, foot + e * 0.055], [0.0035, 0.0045], "steel", 8)
    s = np.linspace(0.05, 0.70, 30)
    a = np.linspace(0, 2 * math.pi, 57)
    G = []
    for q in s:
        t = (q - 0.05) / 0.65
        R = 0.007 + 0.021 * math.sin(math.pi * min(1.0, 0.14 + 0.62 * t)) ** 1.2 - 0.0055 * math.exp(-((t - 0.60) / 0.05) ** 2)
        k = 0.24 * (0.4 + 0.6 * t)
        w = a + 2.1 * t                                       # the panels are wound round the stick
        G.append([foot + e * (q * length / 0.9) + (R * (1 + k * np.abs(np.sin(4 * p + 1.4 * t)) - k * 0.5)) * (math.cos(p) * u + math.sin(p) * v) for p in w])
    ring = lambda q, R: [foot + e * (q * length / 0.9) + R * (math.cos(p) * u + math.sin(p) * v) for p in a]                 # noqa: E731
    b.sheet(np.array([ring(s[0], 0.0047)] + G + [ring(s[-1], 0.0048)]), m, flip=True)                  # gathered on the stick at both ends
    c = foot + e * (0.70 * length / 0.9)
    b.tube([c - e * 0.01, foot + e * (length * 0.93)], 0.0045, "steel", 8)
    if crook:
        t = np.linspace(0, math.pi * 1.08, 16)
        d = bl.unit(u * 0.8 + v * 0.6)
        top = foot + e * (length * 0.93)
        b.tube([top - e * 0.035] + [top + e * (0.040 * math.sin(q)) + d * (0.040 - 0.040 * math.cos(q)) for q in t], 0.0082, "crook", 12)
    else:
        b.tube([foot + e * (length * 0.86), foot + e * (length * 0.99), foot + e * length], [0.0125, 0.0145, 0.010], "black_plastic", 12)
    del r


def dry_leaf(b, p, yaw, ln, r):
    """Leaf of an indoor plant that fell a week ago: folded along the rib, tip and edge curled up."""
    i, j = np.meshgrid(np.linspace(0, 1, 9), np.linspace(-1, 1, 7), indexing="ij")
    w = 0.30 * ln * np.sin(math.pi * np.clip(i, 0.02, 0.98) ** 0.8) ** 0.85
    k = float(r.uniform(0.15, 0.55))
    P = np.stack([i * ln - ln / 2, j * w, k * np.abs(j) ** 1.5 * w * 0.8 + 0.18 * k * ln * np.clip(i - 0.55, 0, 1) ** 1.5 + 0.10 * k * ln * np.clip(0.3 - i, 0, 1)], -1)
    P[..., 2] += 0.0004 - P[..., 2].min()
    b.sheet(P @ bl.rz(yaw).T + np.asarray(p, float), "leaf_dry", np.stack([i, j * 0.5 + 0.5], -1), tint=float(r.uniform(-1, 1)), uvoff=False)
    b.tube([np.array(q) @ bl.rz(yaw).T + np.asarray(p, float) for q in ((-ln / 2 - 0.018, 0.003, 0.0012), (-ln / 2 - 0.006, 0.0, 0.0014), (-ln / 2 + 0.004, 0.0, 0.0016))], 0.0007, "leaf_dry", 5)


def low_table(coll):
    """Reading matter on the table between the armchairs (after the furniture is set down)."""
    T = tree_of([bpy.data.objects["coffeetable0"]])
    z = L.Z2 + 0.6
    for i, (n, x, y, a, w) in enumerate((("cover_7", 22.06, -3.66, 1.9, 0.136), ("cover_2", 22.40, -3.45, 1.35, 0.128))):
        b = MB(436 + i)                                       # books with their covers up
        h = w / props.art(n)[4]
        b.box((0, 0, 0.0115), (w / 2 - 0.0025, h / 2 - 0.0025, 0.0095), "paper", r=0.0)
        for zz in (0.0011, 0.0221):
            b.box((0, 0, zz), (w / 2, h / 2, 0.0011), "black_wood", r=0.0006)
        b.box((-w / 2 + 0.0012, 0, 0.0116), (0.0012, h / 2, 0.0112), "black_wood", r=0.0008)
        props.sheet(b, (-w / 2, -h / 2, 0.0235), (1.0, 0, 0), (0, 1.0, 0), w, n, "print_gloss", n=(2, 2))
        put(coll, f"coffeetable0_book{i}", b.mesh(f"unit_flatbook{i}"), x, y, z, a, T)
    b = MB(438)                                               # today's paper, folded once, read
    w, h = 0.30, 0.23
    for i in range(4):
        x, y = np.meshgrid(np.linspace(0, 1, 13), np.linspace(0, 1, 11), indexing="ij")
        q = 0.0011 + (0.0003 + 0.0013 * np.minimum(1.0, x / 0.17)) * i + 0.0045 * (i + 1) / 4 * np.sin(math.pi * x) * (0.5 + 0.5 * np.sin(4 * y + i)) + 0.007 * (i + 1) / 4 * np.clip(x - 0.8, 0, 1) * 5 * y
        G = np.stack([(x - 0.5) * w * (1 - 0.006 * i), (y - 0.5) * h, q], -1)
        if i < 3:
            b.sheet(G, "newsprint")
        else:
            u0, u1, v0, v1, _ = props.art("paper")
            b.sheet(G, "print", np.stack([u0 + x * (u1 - u0), v0 + y * (v1 - v0)], -1), uvoff=False)
    put(coll, "coffeetable0_paper", b.mesh("unit_newspaper"), 22.20, -3.93, z, 1.72, T)


def clutter(coll, zt, T):
    """What lies on the desk and on the low table (each thing also a collision shape, see build_scene.dressing)."""
    r = np.random.default_rng(77)
    b = MB(430)                                               # keyboard
    b.box((0, 0, 0.006), (0.062, 0.205, 0.006), "black_plastic", r=0.003)
    for i in range(5):
        for j in range(14):
            b.box((-0.044 + i * 0.022, -0.185 + j * 0.0285, 0.0142), (0.0088, 0.0118, 0.0021), "black_plastic" if (i, j) != (0, 0) else "steel_paint", r=0.0015, tint=float(r.normal(0, 1)))
    put(coll, "desk_keyboard", b.mesh("unit_keyboard"), 25.13, -1.36, zt + 0.02, 0.06, T)
    b = MB(431)
    y = np.linspace(-1, 1, 11)
    X, Y = np.meshgrid(y, y, indexing="ij")
    R = np.maximum(0, 1 - (np.abs(X) ** 2.6 + np.abs(Y) ** 2.6))
    b.sheet(np.stack([X * 0.052, Y * 0.031, 0.0005 + 0.034 * R ** 0.42 * (1 + 0.15 * X)], -1), "black_plastic")
    put(coll, "desk_mouse", b.mesh("unit_mouse"), 25.12, -1.06, zt + 0.02, 0.2, T)
    b = MB(432)                                               # mug, half full
    b.rev([(0.0001, 0.0002), (0.031, 0.0002), (0.0385, 0.004), (0.041, 0.012), (0.041, 0.092), (0.0402, 0.0935), (0.0385, 0.0930), (0.0380, 0.090), (0.0375, 0.012), (0.0001, 0.008)], "mug", 32)
    b.rev([(0.0378, 0.058), (0.0001, 0.0585)], "coffee", 32)
    a = np.linspace(-1.35, 1.35, 14)
    b.tube(np.vstack([(0.0411, 0, 0.0203), np.stack([0.040 + 0.029 * np.cos(a), 0 * a, 0.050 + 0.030 * np.sin(a)], 1), (0.0411, 0, 0.0797)]), 0.0047, "mug", 10)
    put(coll, "desk_mug", b.mesh("unit_mug"), 24.86, -1.74, zt + 0.02, 1.9, T)
    b = MB(433)                                               # a pile of forms and returned books
    for i in range(22):
        b.box((float(r.normal(0, 0.0025)), float(r.normal(0, 0.0025)), 0.0004 + i * 0.00075), (0.1485, 0.105, 0.00033), "paper", r=0, R=bl.rz(float(r.normal(0, 0.03))), tint=float(r.normal(0, 1)))
    b.box((0.05, 0.02, 0.0215 - 0.0035), (0.038, 0.038, 0.0012), "note_yellow", r=0, R=bl.rz(0.2))
    put(coll, "desk_forms", b.mesh("unit_forms"), 25.08, -2.35, zt + 0.02, 0.12, T)
    pile(coll, "desk_books0", 24.86, -2.44, zt, 1.75, 4, 31, T)
    b = MB(440)                                               # cloth bag of the library, half full, against the front of the desk


def fittings(coll, W, N, S, E, z, h):
    """What every public room has on its walls: switches, sockets, notice board, exit sign, a thermostat, cables in clips."""
    b = MB(450)
    r = np.random.default_rng(78)
    for F in (W, N, S, E):
        F.b = b

    def plate(F, a, zz, n=1, kind="socket"):
        F.box(a - 0.0405, a + 0.0405 + 0.071 * (n - 1), zz - 0.0405, zz + 0.0405, 0.0004, 0.009, "enamel_white", r=0.004)
        for i in range(n):
            c = a + 0.071 * i
            if kind == "switch":
                F.box(c - 0.029, c + 0.029, zz - 0.029, zz + 0.029, 0.0092, 0.0125, "enamel_white", r=0.003)
            else:
                b.rev([(0.0215, 0.0092), (0.0195, 0.0092), (0.0190, 0.0010), (0.0001, 0.0010)], "sign_white", 24, c=F.P(c, zz, 0.0002), R=np.stack([F.u, np.array([0, 0, 1.0]), F.n], 1))
                for s in (-1, 1):
                    b.rev([(0.0024, 0.0014), (0.0001, 0.0014)], "ink", 8, c=F.P(c + s * 0.0095, zz, 0.0002), R=np.stack([F.u, np.array([0, 0, 1.0]), F.n], 1))
    x0, x1, y0, y1 = (L.LOBBY[k] for k in ("x0", "x1", "y0", "y1"))
    plate(W, L.PORTAL["y1"] - y0 + 0.35, z + 1.10, 3, "switch")
    plate(N, 0.55, z + 0.32, 2)
    plate(N, 4.75, z + 0.32, 1)
    plate(S, 0.28, z + 0.32, 2)
    plate(E, y1 - 2.28, z + 1.10, 1, "switch")
    N.box(5.35, 5.43, z + 1.42, z + 1.54, 0.0004, 0.022, "enamel_white", r=0.004)
    # notice board between door and corner
    a0, zz = L.PORTAL["y1"] - y0 + 0.75, z + 1.05
    W.box(a0, a0 + 0.95, zz, zz + 0.70, 0.0004, 0.010, "cork", r=0.001)
    for q in ((a0 - 0.018, a0 - 0.0002, zz - 0.018, zz + 0.718), (a0 + 0.9502, a0 + 0.968, zz - 0.018, zz + 0.718), (a0, a0 + 0.95, zz - 0.018, zz - 0.0002), (a0, a0 + 0.95, zz + 0.7002, zz + 0.718)):
        W.box(*q, 0.0004, 0.016, "oak", r=0.002)
    for i, (x, y, w, name, m) in enumerate(((0.130, 0.525, 0.21, "hours", "print_gloss"), (0.372, 0.505, 0.21, "cat", "print_cut"), (0.612, 0.520, 0.21, "concert", "print"), (0.838, 0.540, 0.148, "market", "print"), (0.108, 0.205, 0.148, "circle", "print"),
                                            (0.315, 0.262, 0.148, "wanted", "print"), (0.285, 0.110, 0.076, "note_a", "print"), (0.470, 0.215, 0.099, "leaflet_1", "print_gloss"), (0.640, 0.215, 0.076, "note_c", "print"), (0.835, 0.255, 0.148, "form", "print"), (0.560, 0.105, 0.076, "note_b", "print"))):
        t = float(r.normal(0, 0.030))
        u, v = W.u * math.cos(t) + UP * math.sin(t), UP * math.cos(t) - W.u * math.sin(t)
        q = w / props.art(name)[4]
        o = W.P(a0 + x, zz + y, 0.0112 + 0.0007 * i) - u * w / 2 - v * q / 2
        props.sheet(b, o, u, v, w, name, m, curl=float(r.uniform(0.002, 0.012)) * q / 0.2, foot=float(r.uniform(0, 0.006)), wave=0.0006, phase=i)
        for e in ((-0.42, 0.42) if w > 0.2 and i % 2 else (0.0,)):
            b.rev([(0.0055, 0), (0.0055, 0.004), (0.004, 0.007), (0.0001, 0.0075)], str(r.choice(["sign_red", "sign_blue", "enamel_white", "brass"])), 12, c=o + u * w * (0.5 + e) + v * (q - 0.012) + W.n * 0.0004, R=np.stack([W.u, UP, W.n], 1))
            h = o + u * w * (0.5 + e) + v * (q - 0.012)       # its needle, down to the cork
            b.tube([h - W.n * (0.0010 + 0.0007 * i), h + W.n * 0.0010], 0.0005, "brass", 6)
    town.letters(W, "AUSHANG", a0 + 0.475, zz + 0.79, 0.055, 0.0016, "letters", 0.002, "Poppins-Medium.ttf")
    # exit sign over the entrance, seen from inside: figure, door and arrow
    a, zz = (L.PORTAL["y0"] + L.PORTAL["y1"]) / 2 - y0, z + L.PORTAL["h"] + 0.16
    W.box(a - 0.17, a + 0.17, zz, zz + 0.17, 0.0004, 0.045, "enamel_white", r=0.004)
    W.quad(a - 0.16, a + 0.16, zz + 0.01, zz + 0.16, 0.0455, "exit_green")
    for q in ((0.055, 0.115, 0.025, 0.145),):
        W.quad(a + q[0], a + q[1], zz + q[2], zz + q[3], 0.0459, "exit_white")
    P = lambda u, v: W.P(a + u, zz + v, 0.0459)                                                           # noqa: E731
    for t in (((-0.12, 0.085), (-0.075, 0.125), (-0.075, 0.045)), ((-0.075, 0.098), (-0.075, 0.072), (-0.035, 0.072)), ((-0.075, 0.098), (-0.035, 0.072), (-0.035, 0.098))):
        v = np.array([P(*q) for q in t])
        n = np.cross(v[1] - v[0], v[2] - v[0])
        b.raw(v if n @ W.n > 0 else v[::-1], np.array([[0, 1, 2]]), "exit_white", None, None, uvoff=False)
    # cable of the desk: along the skirting to the socket
    town.cable(S, [(0.30, z + 0.30), (0.30, z + 0.125), (0.62, z + 0.125)], r, 0.0035)
    b.obj("lobby_fittings", coll)

