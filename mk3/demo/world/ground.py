"""Everything underfoot: street, gutter, kerb, setts, slabs, steps, ramp, walls. Heights come from layout.py, the same numbers as the physics."""
import math
import os

import numpy as np

import bl
import layout as L
import oldwall
from bl import MATS, MB, Nodes, pbr, plain, ry, rx

DER = os.path.join(bl.ASSETS, "derived")
E3 = np.eye(3)


# ------------------------------------------------------------------ materials
def marks(n, name):
    """History of the paving (prep.marks): dirt, depth of water (mm), density of chewing gum, rust."""
    x0, x1, y0, y1 = L.MARKS[name]
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    uv = n.new("ShaderNodeCombineXYZ", {0: n.ramp(p.outputs[0], x0, x1), 1: n.ramp(p.outputs[1], y0, y1)})
    im = bl.image(os.path.join(DER, f"marks_{name}.png"), True)
    im.alpha_mode = "CHANNEL_PACKED"
    t = n.new("ShaderNodeTexImage", {"Vector": uv}, image=im, extension="EXTEND")
    s = n.new("ShaderNodeSeparateColor", {0: t.outputs[0]})
    out = n.math("MAXIMUM", n.math("GREATER_THAN", y0 + 0.02, p.outputs[1]), n.math("GREATER_THAN", p.outputs[1], y1 - 0.02))      # beyond the picture: dry, clean
    keep = n.math("SUBTRACT", 1.0, out)
    wet = n.math("MULTIPLY_ADD", n.math("SUBTRACT", s.outputs[1], 0.5), 8.0, n.math("MULTIPLY", out, -9.0))
    return n.math("MULTIPLY", n.math("SUBTRACT", s.outputs[0], 0.5), n.math("MULTIPLY", keep, 2.0)), wet, s.outputs[2], n.math("MULTIPLY", n.math("SUBTRACT", 1.0, t.outputs[1]), keep)


def dirty(n, c, d, k=0.80):
    """d > 0: dirt, d < 0: trodden bright."""
    c = n.mix(c, n.mix(c, (0.20, 0.175, 0.14), 1.0, "MULTIPLY"), n.math("MULTIPLY", n.math("MAXIMUM", d, 0.0), k, clamp=True))
    return n.hsv(c, v=n.math("MULTIPLY_ADD", n.math("MINIMUM", d, 0.0), -0.9, 1.0))


def gum(n, c, dens):
    """Trodden chewing gum: flat spots of 15 to 30 mm, most of them long black."""
    x = n.new("ShaderNodeTexVoronoi", {"Vector": n.new("ShaderNodeVectorMath", {0: n.pos(), 1: (1.0, 1.0, 0.0)}, operation="MULTIPLY").outputs[0], "Scale": 3.4})
    q = n.new("ShaderNodeSeparateColor", {0: x.outputs["Color"]})
    size = n.ramp(q.outputs[1], 0.0, 1.0, 0.024, 0.050)
    edge = n.math("MULTIPLY_ADD", n.noise(55, detail=2), 0.026, n.math("SUBTRACT", x.outputs["Distance"], 0.013))
    m = n.math("MULTIPLY", n.ramp(n.math("SUBTRACT", edge, size), 0.004, -0.002), n.math("LESS_THAN", q.outputs[0], dens))
    c = n.mix(c, n.mix((0.040, 0.037, 0.034), (0.27, 0.255, 0.23), n.math("GREATER_THAN", q.outputs[2], 0.72)), n.math("MULTIPLY", m, 0.88))
    return c, m


def water(n, c, r, nn, depth):
    """depth in mm: a film of water where it is positive, its edge drawn in by the grain; round it a margin that is dark and still shines a little at the
    water and dries out over 10 to 30 cm; silt on the bottom, thickest where it is deep, a line of it where the water stood before."""
    slow, fine = n.math("SUBTRACT", n.noise(5.0, detail=3), 0.5), n.math("SUBTRACT", n.noise(38, detail=4), 0.5)
    grit = n.math("SUBTRACT", n.noise(300, detail=3, rough=0.7), 0.5)
    d = n.math("ADD", depth, n.math("MULTIPLY_ADD", slow, 0.16, n.math("MULTIPLY_ADD", fine, 0.16, n.math("MULTIPLY", grit, 0.75))))          # the edge is as rough as the grain, not as clouds
    film = n.ramp(d, -0.04, 0.26)
    wide = n.math("ADD", depth, n.math("MULTIPLY_ADD", n.math("SUBTRACT", n.noise(2.3, detail=6, rough=0.62), 0.5), 3.4, n.math("MULTIPLY", fine, 0.9)))
    damp = n.math("MAXIMUM", film, n.math("POWER", n.ramp(wide, -4.6, 0.1), 1.6))
    c = n.mix(c, n.hsv(c, s=1.12, v=0.44), damp)
    rim = n.math("MULTIPLY", n.ramp(n.math("ADD", d, n.math("MULTIPLY", slow, 0.35)), -0.34, -0.03), n.math("SUBTRACT", 1.0, film))        # 2 to 5 cm: soaked, the pores full
    c = n.mix(c, n.hsv(c, s=1.05, v=0.50), rim)
    line = n.math("MULTIPLY", n.ramp(n.math("ABSOLUTE", n.math("ADD", d, 0.55)), 0.30, 0.0), n.ramp(n.noise(11, detail=5), 0.45, 0.65))
    c = n.mix(c, (0.115, 0.098, 0.070), n.math("MULTIPLY", line, 0.30))
    silt = n.math("MULTIPLY", n.ramp(n.math("ADD", d, n.math("MULTIPLY", fine, 2.2)), 0.5, 3.4), n.ramp(n.noise(7.0, detail=6, rough=0.65), 0.30, 0.62, 0.35, 1.0))
    c = n.mix(c, n.mix((0.050, 0.043, 0.032), (0.090, 0.076, 0.054), n.ramp(n.noise(130, detail=3), 0.4, 0.65)), n.math("MULTIPLY", silt, 0.62))
    r = n.math("MULTIPLY", n.math("MULTIPLY_ADD", damp, -0.22, 1.0), r)
    r = n.math("MULTIPLY_ADD", rim, n.math("SUBTRACT", 0.80, r), r)               # soaked, but no film on it: it stays dark against the light as well
    r = n.math("MULTIPLY_ADD", film, n.math("SUBTRACT", 0.015, r), r)
    x = n.new("ShaderNodeMix", data_type="VECTOR")
    n.put(x.inputs["Factor"], film)
    n.put(x.inputs[4], nn)
    n.put(x.inputs[5], n.bump(n.noise(3.0, detail=1), 0.0006, 0.25, n.new("ShaderNodeCombineXYZ", {2: 1.0}).outputs[0]))
    return c, r, x.outputs[1]


def _asphalt(m):
    n = Nodes(m)
    a, c = bl.tex_files("acg/Asphalt031_2K"), bl.tex_files("ph/aerial_asphalt_01_2k")
    v1, v2 = n.uv(1.7), n.uv(9.0, 0.35)
    c1 = n.hsv(n.img(a["color"], v1), s=0.55, v=0.74)
    c1b = n.hsv(n.img(a["color"], n.uv(1.13, 1.1)), s=0.55, v=0.70)
    base = n.mix(c1, c1b, n.ramp(n.noise(0.8, detail=4), 0.42, 0.58))
    slow = n.hsv(n.img(c["color"], v2), s=0.25, v=1.35)
    base = n.mix(base, slow, 0.38, "OVERLAY")
    # broken stone of 5 to 11 mm in black bitumen: every stone has its own grey and stands out a little; seen from near only
    near = n.ramp(n.new("ShaderNodeLightPath").outputs["Ray Length"], 7.0, 2.5)
    bent = n.new("ShaderNodeVectorMath", {0: n.new("ShaderNodeTexNoise", {"Vector": n.pos(), "Scale": 90.0, "Detail": 1.0}).outputs["Color"], 1: (0.006, 0.006, 0.0), 2: n.pos()}, operation="MULTIPLY_ADD")
    v = n.new("ShaderNodeTexVoronoi", {"Vector": bent.outputs[0], "Scale": 118.0}, voronoi_dimensions="2D")
    q = n.new("ShaderNodeSeparateColor", {0: v.outputs["Color"]})
    size = n.ramp(q.outputs[1], 0.0, 1.0, 0.20, 0.52)
    stone = n.math("MULTIPLY", n.ramp(n.math("SUBTRACT", v.outputs["Distance"], size), 0.03, -0.09), n.math("GREATER_THAN", q.outputs[0], 0.22))
    shade = n.ramp(n.math("POWER", q.outputs[2], 1.7), 0.0, 1.0, 0.85, 2.1)
    grain = n.math("MULTIPLY_ADD", stone, n.math("SUBTRACT", shade, 0.74), 0.74)
    base = n.mul(base, n.math("MULTIPLY_ADD", near, n.math("SUBTRACT", grain, 1.0), 1.0))
    dome = n.math("MULTIPLY", n.math("MULTIPLY", stone, n.math("SUBTRACT", 1.0, n.math("MULTIPLY", v.outputs["Distance"], 0.9))), near)
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    w, h = L.GUT_X - L.X_OPP, 32.0
    uv = n.new("ShaderNodeCombineXYZ", {0: n.math("DIVIDE", n.math("SUBTRACT", p.outputs[0], L.X_OPP), w), 1: n.math("DIVIDE", n.math("ADD", p.outputs[1], 16.0), h)})
    s = n.new("ShaderNodeSeparateColor", {0: n.img(os.path.join(DER, "street.png"), uv.outputs[0], True, "MIRROR")})
    paint, crack, stain = s.outputs[0], s.outputs[1], s.outputs[2]
    fine, mid = n.noise(210, detail=4), n.noise(9, detail=6, rough=0.7)
    base = n.mul(base, n.ramp(n.math("ADD", stain, n.ramp(mid, 0.2, 0.8, -0.10, 0.10)), 0.0, 1.0, 1.32, 0.42))
    wear = n.math("ADD", n.math("MULTIPLY", n.ramp(fine, 0.3, 0.7), 0.55), n.math("MULTIPLY", n.ramp(mid, 0.3, 0.7), 0.85))
    pm = n.math("MULTIPLY", n.ramp(paint, 0.35, 0.6), n.ramp(wear, 0.55, 0.95, 1.0, 0.12))
    base = n.mix(base, n.mul((0.62, 0.61, 0.57, 1.0), n.ramp(mid, 0.2, 0.8, 0.78, 1.05)), n.math("MULTIPLY", pm, 0.92))
    seal = n.math("MULTIPLY", n.ramp(crack, 0.27, 0.36), n.ramp(crack, 0.46, 0.50, 1.0, 0.0))          # narrow: the rim of a crack passes through these values too
    deep = n.ramp(n.math("ADD", crack, n.math("ADD", n.ramp(fine, 0.3, 0.7, -0.10, 0.10), n.math("MULTIPLY", stone, -0.10))), 0.62, 0.74)     # runs round the hard stones
    base = n.mix(base, (0.017, 0.016, 0.016), n.math("MULTIPLY", seal, 0.88))
    base = n.mix(base, (0.014, 0.0125, 0.011), n.math("MULTIPLY", deep, 0.86))
    C = L.CRACKED                                            # the real ones (prep.cracks): sand and dirt in them, broken stone along the rim
    uvc = n.new("ShaderNodeCombineXYZ", {0: n.math("DIVIDE", n.math("SUBTRACT", p.outputs[0], C["x0"]), C["x1"] - C["x0"]), 1: n.math("DIVIDE", n.math("SUBTRACT", p.outputs[1], C["y0"]), C["y1"] - C["y0"])})
    k = n.new("ShaderNodeSeparateColor", {0: n.img(os.path.join(DER, "cracks.png"), uvc.outputs[0], True, "CLIP")})
    gap = n.ramp(k.outputs[0], 0.25, 0.75)
    base = n.mix(base, n.mul(c1, 1.25), n.math("MULTIPLY", n.math("MULTIPLY", k.outputs[2], n.math("SUBTRACT", 1.0, gap)), 0.35))
    dirt = n.mix((0.018, 0.016, 0.013), n.mul((0.115, 0.096, 0.070, 1.0), n.ramp(fine, 0.3, 0.7, 0.6, 1.2)), n.ramp(k.outputs[1], 0.72, 1.05))          # dark fill, pale sand here and there
    base = n.mix(base, dirt, n.math("MULTIPLY", gap, 0.93))
    deep = n.math("MAXIMUM", deep, gap)
    grit = n.ramp(n.math("ADD", p.outputs[0], n.ramp(n.noise(1.7, detail=8, rough=0.72), 0.3, 0.7, -0.30, 0.30)), 2.15, 2.70)              # sand and dust that the wheels throw to the side
    base = n.mix(base, n.mul((0.235, 0.205, 0.155, 1.0), n.ramp(fine, 0.3, 0.7, 0.55, 1.15)), n.math("MULTIPLY", grit, 0.55))
    r = n.math("SUBTRACT", n.math("SUBTRACT", 0.90, n.math("MULTIPLY", seal, 0.42)), n.math("MULTIPLY", pm, 0.26))
    nn = n.normal(a["normal"], v1, 0.9)
    hgt = n.math("ADD", n.math("MULTIPLY", pm, 0.35), n.math("MULTIPLY", deep, -1.0))
    nn = n.bump(dome, 0.0011, 0.6, nn)
    low = n.ramp(n.img(a["disp"], v1, True), 0.52, 0.45) if "disp" in a else 0.0
    base, r, nn, sp = n.rain(base, r, n.bump(hgt, 0.002, 0.8, nn), porous=0.62, cavity=n.math("MAXIMUM", deep, n.math("MULTIPLY", low, 0.8)), spec=0.35)
    _, wet, _, _ = marks(n, "street")
    base, r, nn = water(n, base, r, nn, wet)
    n.bsdf(base, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["asphalt"] = _asphalt
pbr("asphalt_new", "acg/Asphalt020S_2K", 1.4, val=0.36, sat=0.5, macro=0.04, rough=(0.55, 0.95), nstr=1.3, spec=0.4, rain=dict(porous=0.45))
pbr("manhole", "acg/ManholeCover011_2K", 1.0, val=0.62, macro=0.03, nstr=1.0, rain=dict(porous=0.3))
plain("cast_iron", (0.052, 0.045, 0.040), 0.52, 0.55, noise=0.22, scale=36, bump=0.0006, bscale=260, wear=(0.11, 0.055, 0.03))
plain("pit", (0.006, 0.005, 0.004), 0.9)


def _granite(m, key, tile, val, sat, edge=True, tone=None, street=False):
    """Sawn granite, walked on: grime in the hollows, polished edge, dark run-off."""
    n = Nodes(m)
    f = bl.tex_files(key)
    v = n.uv(tile)
    c = n.img(f["color"], v)
    c = n.hsv(c, s=sat, v=n.math("ADD", n.math("MULTIPLY_ADD", n.attr("tint"), 0.13, val), n.ramp(n.noise(1.7, detail=5), 0.3, 0.7, -0.10, 0.08)))
    c = n.mix(c, n.hsv(c, s=0.8, v=0.72), 0.45)              # softer grain contrast
    if tone:
        c = n.mix(c, tone, 1.0, "MULTIPLY")
    g = n.ramp(n.noise(5.5, detail=7, rough=0.72), 0.44, 0.74, 0.0, 0.62)
    c = n.mix(c, (0.050, 0.043, 0.034), g)
    spots = n.ramp(n.noise(46, detail=2), 0.70, 0.74, 0.0, 0.55)
    c = n.mix(c, (0.040, 0.037, 0.034), spots)
    if street:                                                # splashed foot, black rubber of tyres that rubbed along the face
        p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
        face = n.math("LESS_THAN", n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["Normal"]}).outputs[0], -0.6)
        wet = n.ramp(n.math("ADD", p.outputs[2], n.ramp(n.noise(7, detail=6, rough=0.7), 0.3, 0.7, -0.035, 0.035)), 0.055, -0.015, 0.0, 0.72)
        c = n.mix(c, n.mix(c, (0.30, 0.255, 0.20), 1.0, "MULTIPLY"), n.math("MULTIPLY", wet, face))
        q = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", p.outputs[1], 2.4), 1: n.math("MULTIPLY", p.outputs[2], 95.0)}).outputs[0]
        rub = n.math("MULTIPLY", n.ramp(n.noise(1.0, q, 3, 0.6), 0.56, 0.68), n.ramp(n.noise(0.55, n.new("ShaderNodeCombineXYZ", {0: p.outputs[1]}).outputs[0], 2), 0.50, 0.60))
        c = n.mix(c, (0.030, 0.029, 0.028), n.math("MULTIPLY", n.math("MULTIPLY", rub, face), n.ramp(n.noise(130, detail=3), 0.35, 0.6, 0.2, 0.75)))
    nn = n.normal(f["normal"], v, 0.35) if "normal" in f else None
    nn = n.bump(n.noise(70, detail=5, rough=0.7), 0.0011, 0.7, nn)
    c, r, nn, sp = n.rain(c, n.ramp(g, 0.0, 0.6, 0.62, 0.88), nn, porous=0.7, foot=-0.10 if street else None, spec=0.4, bias=n.math("MULTIPLY", n.attr("tint"), 0.10))
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["kerbstone"] = lambda m: _granite(m, "acg/Granite002B_2K", 0.42, 0.62, 0.7, tone=(1.0, 0.975, 0.93), street=True)


def _step(m):
    """Granite of the stairs: blocks of different batches, two of them new; dirt in the corner between tread and riser and running down the
    risers, the nosing rubbed light and smooth in the trodden lanes, chips with raw stone, a dark band inlaid behind the nosing."""
    n = Nodes(m)
    f = bl.tex_files("acg/Granite002B_2K")
    v = n.uv(0.40)
    t = n.attr("tint")
    chip = n.ramp(t, 1.15, 2.2)
    t = n.math("MINIMUM", t, 1.0)
    new = n.math("GREATER_THAN", t, 0.9)
    old = n.math("SUBTRACT", 1.0, n.math("MULTIPLY", new, 0.62))
    c = n.img(f["color"], v)
    c = n.hsv(c, s=n.math("MULTIPLY_ADD", t, 0.20, 0.80), v=n.math("ADD", n.math("MULTIPLY_ADD", t, 0.17, 0.60), n.ramp(n.noise(1.9, detail=5), 0.3, 0.7, -0.12, 0.09)))
    c = n.mix(c, n.hsv(c, s=0.8, v=0.72), 0.45)
    c = n.mix(c, n.mix((0.93, 0.965, 1.0), (1.0, 0.94, 0.85), n.math("FRACT", n.math("MULTIPLY", t, 7.31))), 1.0, "MULTIPLY")
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    X, Y, Z = p.outputs
    fx = n.math("FRACT", n.math("DIVIDE", n.math("SUBTRACT", X, L.X_STAIR - 10 * L.RUN - 0.002), L.RUN))
    fz = n.math("FRACT", n.math("DIVIDE", n.math("SUBTRACT", Z, L.Z1 - 0.004), L.RISE))
    nz = n.new("ShaderNodeSeparateXYZ", {0: n.c["pos"].outputs["Normal"]}).outputs[2]
    flat = n.ramp(nz, 0.75, 0.95)
    up = n.math("SUBTRACT", 1.0, flat)
    top = n.math("GREATER_THAN", L.Z2 - 0.004, Z)             # the landing has no corner
    q = n.noise(7, detail=7, rough=0.72)
    corner = n.math("MULTIPLY", n.math("MULTIPLY", n.ramp(n.math("ADD", fx, n.ramp(q, 0.3, 0.7, -0.16, 0.16)), 0.62, 0.95), flat), top)
    foot = n.math("MULTIPLY", n.ramp(n.math("ADD", fz, n.ramp(q, 0.3, 0.7, -0.30, 0.16)), 0.52, 0.02), up)
    # water that comes over the edge draws lines down the riser, thin and dense in some places
    k = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", Y, 30.0), 1: n.math("MULTIPLY", Z, 1.7), 2: n.math("FLOOR", n.math("DIVIDE", X, L.RUN))}).outputs[0]
    runs = n.math("MULTIPLY", n.ramp(n.noise(1.0, k, 5, 0.62), 0.50, 0.68), n.ramp(n.noise(1.4, detail=3), 0.42, 0.62, 0.12, 1.0))
    runs = n.math("MULTIPLY", n.math("MULTIPLY", runs, up), n.ramp(fz, 0.0, 0.9, 0.55, 1.0))
    my, hy = (L.STAIR_Y[0] + L.STAIR_Y[1]) / 2, (L.STAIR_Y[1] - L.STAIR_Y[0]) / 2
    bell = lambda y0, w: n.math("EXPONENT", n.math("MULTIPLY", n.math("POWER", n.math("DIVIDE", n.math("SUBTRACT", Y, y0), w), 2.0), -1.0))                  # noqa: E731
    walk = n.math("ADD", bell(my + 0.42 * hy, 0.42), n.math("MULTIPLY", bell(my - 0.45 * hy, 0.40), 0.85), clamp=True)
    sides = n.math("SUBTRACT", 1.0, walk)
    grime = n.math("ADD", n.math("MULTIPLY", n.math("MAXIMUM", corner, foot), 0.92), n.math("MULTIPLY", n.ramp(q, 0.42, 0.74), n.math("MULTIPLY_ADD", sides, 0.46, 0.22)), clamp=True)
    grime = n.math("MULTIPLY", n.math("MULTIPLY", n.math("MAXIMUM", grime, n.math("MULTIPLY", runs, 0.70)), old), n.math("MULTIPLY_ADD", walk, -0.45, 1.0))
    c = n.hsv(c, s=1.0, v=n.math("MULTIPLY_ADD", walk, n.math("MULTIPLY_ADD", flat, 0.20, 0.12), 0.93))       # trodden pale
    c = n.mix(c, (0.048, 0.040, 0.031), grime)
    moss = n.math("MULTIPLY", n.math("MULTIPLY", corner, n.ramp(sides, 0.70, 0.95)), n.ramp(n.noise(11, detail=6, rough=0.7), 0.46, 0.60))
    c = n.mix(c, (0.052, 0.066, 0.020), n.math("MULTIPLY", moss, 0.8))
    c = n.mix(c, (0.040, 0.037, 0.034), n.math("MULTIPLY", n.ramp(n.noise(46, detail=2), 0.70, 0.74, 0.0, 0.5), old))
    band = n.math("MULTIPLY", n.math("MULTIPLY", n.math("GREATER_THAN", fx, 0.10), n.math("LESS_THAN", fx, 0.267)), flat)
    band = n.math("MULTIPLY", band, n.math("LESS_THAN", X, L.X_SQ + 0.09))
    c = n.mix(c, n.hsv(c, s=0.6, v=n.math("MULTIPLY_ADD", n.math("MULTIPLY", walk, q), 0.55, 0.26)), n.math("MULTIPLY", band, 0.86))
    rub = n.math("MULTIPLY", n.ramp(fx, 0.10, 0.02), n.ramp(nz, 0.25, 0.7))                                # soles polish the edge
    rub = n.math("MULTIPLY", n.math("MULTIPLY", rub, n.math("MULTIPLY_ADD", walk, 0.75, 0.25)), n.ramp(q, 0.30, 0.55, 0.45, 1.0))
    c = n.mix(c, n.hsv(n.img(f["color"], v), s=0.6, v=0.88), n.math("MULTIPLY", rub, 0.60))
    c = n.mix(c, n.hsv(n.img(f["color"], v), s=0.5, v=n.ramp(n.noise(160, detail=3), 0.3, 0.7, 0.70, 1.12)), n.math("MULTIPLY", chip, n.ramp(n.noise(9), 0.35, 0.65, 0.25, 0.9)))
    nn = n.normal(f["normal"], v, 0.30) if "normal" in f else None
    nn = n.bump(n.noise(75, detail=5, rough=0.7), n.math("MULTIPLY_ADD", chip, 0.0035, 0.0010), 0.7, nn)
    r = n.math("SUBTRACT", n.ramp(grime, 0.0, 0.7, 0.58, 0.9), n.math("MULTIPLY", rub, 0.20))
    c, r, nn, sp = n.rain(c, r, nn, porous=0.7, cavity=n.math("MAXIMUM", corner, n.math("MULTIPLY", foot, 0.6)), run=n.math("MULTIPLY", runs, 0.55), spec=0.4, bias=n.math("MULTIPLY", t, 0.10))
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["step"] = _step


def _slab(key, val, sat, tone, nstr, tintk, warm, hist, hollow=(0.40, 0.33)):
    def build(m):
        n = Nodes(m)
        f = bl.tex_files(key)
        v = n.uv(1.0)
        c = n.img(f["color"], v)
        t = n.attr("tint")
        c = n.hsv(c, h=n.math("MULTIPLY_ADD", t, 0.006, 0.5), s=sat, v=n.math("ADD", n.math("MULTIPLY_ADD", t, tintk, val), n.ramp(n.noise(0.55, detail=5), 0.3, 0.7, -0.09, 0.09)))
        c = n.mix(c, tone, 1.0, "MULTIPLY")
        c = n.mix(c, n.mix(c, warm, 1.0, "MULTIPLY"), n.ramp(t, -0.2, 1.0))
        g = n.ramp(n.noise(3.1, detail=8, rough=0.72), 0.50, 0.78, 0.0, 0.30)
        c = n.mix(c, (0.048, 0.041, 0.032), g)
        d, wet, dens, rust = marks(n, hist)
        c = dirty(n, c, d, 1.0)
        c = n.mix(c, n.mix(c, (0.62, 0.27, 0.105), 1.0, "MULTIPLY"), n.math("MULTIPLY", rust, 0.92))
        c, _ = gum(n, c, n.math("MULTIPLY", dens, 1.6))
        r = n.ramp(n.img(f["rough"], v, True), 0.0, 1.0, 0.25, 1.0)
        r = n.math("ADD", r, n.math("MULTIPLY", g, 0.15), clamp=True)
        nn = n.bump(n.noise(120, detail=4, rough=0.7), 0.0006, 0.5, n.normal(f["normal"], v, nstr))
        low = n.ramp(n.img(f["disp"], v, True), *hollow) if "disp" in f else 0.0
        c, r, nn, sp = n.rain(c, r, nn, porous=0.85, cavity=n.math("MULTIPLY", low, 0.75), spec=0.38, bias=n.math("MULTIPLY_ADD", n.math("FRACT", n.math("MULTIPLY", n.attr("tint"), 13.7)), 0.50, -0.25))
        c, r, nn = water(n, c, r, nn, wet)
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    return build


MATS["pave"] = _slab("acg/PavingStones112_2K", 1.05, 0.55, (1.0, 0.955, 0.88), 0.9, 0.16, (1.05, 0.97, 0.86), "pave")
MATS["flag"] = _slab("ph/large_grey_tiles_2k", 1.12, 0.50, (1.0, 0.95, 0.865), 0.9, 0.17, (1.07, 0.96, 0.82), "square", (0.57, 0.48))


def _setts(m):
    n = Nodes(m)
    f = bl.tex_files("acg/PavingStones070_2K")
    v = n.uv(1.0)
    c = n.hsv(n.img(f["color"], v), s=0.85, v=n.math("ADD", n.math("MULTIPLY_ADD", n.attr("tint"), 0.12, 0.92), n.ramp(n.noise(0.7, detail=5), 0.3, 0.7, -0.12, 0.10)))
    c = n.mix(c, (0.05, 0.043, 0.033), n.ramp(n.noise(3.3, detail=7, rough=0.7), 0.50, 0.78, 0.0, 0.45))
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    gut = n.math("LESS_THAN", p.outputs[0], L.X_KERB)
    joint = n.ramp(n.img(f["disp"], v, True), 0.60, 0.47)     # sand and moss in the joints
    c = n.mix(c, n.mix((0.30, 0.255, 0.18), (0.055, 0.085, 0.022), n.ramp(n.noise(0.9, detail=4), 0.44, 0.60)), n.math("MULTIPLY", joint, n.ramp(n.noise(2.6, detail=5), 0.35, 0.62, 0.15, 0.85)))
    silt = n.math("MULTIPLY", n.ramp(n.math("ADD", p.outputs[0], n.ramp(n.noise(4.0, detail=7, rough=0.7), 0.3, 0.7, -0.09, 0.09)), L.GUT_X + 0.10, L.X_KERB - 0.02), gut)
    c = n.mix(c, (0.155, 0.128, 0.090), n.math("MULTIPLY", silt, 0.72))
    # the gutter has no fall along the street: after rain a few millimetres stand in its flat part against the kerb, up to the gully
    lev = n.math("ADD", n.ramp(n.noise(0.42, n.new("ShaderNodeCombineXYZ", {0: p.outputs[1]}).outputs[0], 2), 0.38, 0.60, -24.0, -17.6), n.math("MULTIPLY", n.math("ABSOLUTE", n.math("SUBTRACT", p.outputs[1], L.GULLY["y"] - 3.2)), -0.45))
    wet = n.math("SUBTRACT", n.math("MULTIPLY_ADD", n.math("SUBTRACT", 1.0, gut), -30.0, lev), n.math("MULTIPLY", p.outputs[2], 1000.0))
    r = n.ramp(n.img(f["rough"], v, True), 0.0, 1.0, 0.25, 0.95)
    c, r, nn, sp = n.rain(c, r, n.normal(f["normal"], v, 1.0), porous=0.8, cavity=joint, spec=0.45, bias=n.math("MULTIPLY", n.attr("tint"), 0.12))
    c, r, nn = water(n, c, r, nn, wet)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["setts"] = _setts


def _sett_sand(m):
    """Joint sand between the setts: washed grey in the middle, dark where it stays damp, cushions of moss."""
    n = Nodes(m)
    grain, soft = n.noise(420, detail=3, rough=0.75), n.noise(38, detail=5, rough=0.7)
    c = n.mul(n.mix((0.115, 0.096, 0.070), (0.34, 0.295, 0.225), n.ramp(grain, 0.32, 0.68)), n.ramp(n.noise(5.0, detail=5), 0.3, 0.7, 0.55, 1.1))
    moss = n.math("MULTIPLY", n.ramp(n.noise(1.6, detail=6, rough=0.7), 0.47, 0.60), n.ramp(soft, 0.36, 0.55))
    c = n.mix(c, n.mix((0.030, 0.050, 0.012), (0.105, 0.150, 0.035), n.ramp(grain, 0.35, 0.65)), moss)
    h = n.math("ADD", n.math("MULTIPLY", grain, 0.35), n.math("MULTIPLY", moss, n.math("MULTIPLY", soft, 1.6)))
    c, r, nn, sp = n.rain(c, 0.95, n.bump(h, 0.0016, 0.9), porous=1.0, cavity=0.35)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["sett_sand"] = _sett_sand


def _joint(n, k, vec):
    """Filling of the joints: grey sand, here and there moss, black where it is shaded."""
    q = n.noise(0.75, detail=6, rough=0.62)
    c = n.mix(k["color"], n.mul((0.33, 0.285, 0.21, 1.0), n.ramp(n.noise(160, detail=3), 0.3, 0.7, 0.6, 1.1)), n.ramp(q, 0.50, 0.40, 0.0, 0.75))
    k["color"] = n.mix(c, n.mix((0.030, 0.052, 0.012), (0.090, 0.135, 0.030), n.noise(60, detail=3)), n.ramp(q, 0.55, 0.62, 0.0, 0.90))


pbr("bed", "acg/Ground037_2K", 1.3, val=0.42, sat=0.75, macro=0.12, extra=_joint, rain=dict(porous=1.0, cavity=0.75))
pbr("bed_dry", "acg/Ground037_2K", 1.1, val=0.60, sat=0.45, macro=0.12, extra=_joint, rain=dict(porous=1.0, cavity=0.75))
pbr("ramp", "ph/brushed_concrete_2k", 2.2, val=1.35, sat=0.5, macro=0.10, nstr=1.2, dirt=0.45, rain=dict(porous=0.85))


def _wall_old(m):
    """Retaining walls of old sandstone: water comes down from the joints of the coping, moss and splashes at the foot, each block its own tone."""
    n = Nodes(m)
    f = bl.tex_files("ph/large_sandstone_blocks_01_2k")
    v = n.uv(1.75)
    c = n.hsv(n.img(f["color"], v), s=n.math("MULTIPLY_ADD", n.math("SINE", n.math("MULTIPLY", n.attr("tint"), 9.0)), 0.14, 0.60),
              v=n.math("MULTIPLY", n.ramp(n.noise(0.7, detail=5), 0.3, 0.7, 0.82, 1.08), n.math("MULTIPLY_ADD", n.attr("tint"), 0.13, 1.0)))
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    run = n.math("ADD", p.outputs[0], p.outputs[1])
    s = n.noise(1.0, n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", run, 5.0), 1: n.math("MULTIPLY", p.outputs[2], 0.45)}).outputs[0], 6, 0.65)
    c = n.mix(c, n.mix(c, (0.26, 0.24, 0.205), 1.0, "MULTIPLY"), n.math("MULTIPLY", n.ramp(s, 0.48, 0.78, 0.0, 0.60), n.ramp(n.noise(0.6, detail=2), 0.40, 0.62)))
    q = n.noise(2.2, detail=7, rough=0.68)
    foot = n.ramp(n.math("ADD", p.outputs[2], n.ramp(q, 0.3, 0.7, -0.20, 0.20)), L.Z1 + 0.02, L.Z1 + 0.42, 0.85, 0.0)
    c = n.mix(c, n.mix(n.mix(c, (0.28, 0.24, 0.19), 1.0, "MULTIPLY"), (0.050, 0.068, 0.020), n.ramp(q, 0.52, 0.64, 0.0, 0.7)), foot)
    c, r, nn, sp = n.rain(c, 0.9, n.normal(f["normal"], v, 1.1), porous=0.85, foot=L.Z1, run=n.ramp(s, 0.60, 0.80, 0.0, 0.8), spec=0.25)
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)


MATS["wall_old"] = _wall_old
pbr("coping", "acg/Concrete047A_2K", 1.6, val=1.30, sat=0.45, macro=0.10, tintk=0.10, dirt=0.35, tone=(1.0, 0.97, 0.90), rain=dict(porous=0.85))
plain("inox", (0.60, 0.60, 0.59), 0.27, 1.0, noise=0.035, scale=9)


# ------------------------------------------------------------------ street
def holes(b, X, Y, skip, mat, z=0.0, uvs=1.0):
    """Flat sheet cut along the lines X and Y, without the cells for which skip(xc, yc) is true."""
    for x0, x1 in zip(X[:-1], X[1:]):
        for y0, y1 in zip(Y[:-1], Y[1:]):
            if not skip((x0 + x1) / 2, (y0 + y1) / 2):
                p = np.array([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)])
                b.quad(p, mat, p[:, :2] * uvs, uvoff=False)


def street(coll):
    H, M, G = L.HATCH, L.MANHOLE, L.GULLY
    b = MB(1)
    hx, hy = H["sx"] / 2, H["sy"] / 2
    ms = M["s"] / 2
    C = L.CRACKED
    X = sorted({round(float(x), 6) for x in (-20.0, L.X_OPP + 0.0008, -2, 0, L.GUT_X - 0.0008, C["x0"], C["x1"], H["x"] - hx, H["x"] + hx, M["x"] - ms, M["x"] + ms)})
    Y = sorted({round(float(y), 6) for y in (*np.linspace(-48, 48, 13), C["y0"], C["y1"], H["y"] - hy, H["y"] + hy, M["y"] - ms, M["y"] + ms)})
    inside = lambda x, y: x < L.X_OPP + 0.0005 or (C["x0"] < x < C["x1"] and C["y0"] < y < C["y1"]) or (abs(x - H["x"]) < hx and abs(y - H["y"]) < hy) or (abs(x - M["x"]) < ms and abs(y - M["y"]) < ms)      # noqa: E731
    holes(b, X, Y, inside, "asphalt")
    with np.load(os.path.join(DER, "cracks.npz")) as f:       # beside the kerb the cracks are open grooves
        gx, gy, deep = f["gx"], f["gy"], {tuple(c): z for c, z in zip(f["cells"].tolist(), f["Z"])}
    for i in range(len(gx) - 1):
        for j in range(len(gy) - 1):
            if (i, j) in deep:
                z = deep[i, j]
                P = np.stack([*np.meshgrid(np.linspace(gx[i], gx[i + 1], len(z)), np.linspace(gy[j], gy[j + 1], len(z)), indexing="ij"), z], -1)
                b.sheet(P, "asphalt", P[..., :2], uvoff=False)
            elif not (abs((gx[i] + gx[i + 1]) / 2 - M["x"]) < ms and abs((gy[j] + gy[j + 1]) / 2 - M["y"]) < ms):
                p = np.array([(gx[i], gy[j], 0), (gx[i + 1], gy[j], 0), (gx[i + 1], gy[j + 1], 0), (gx[i], gy[j + 1], 0)])
                b.quad(p, "asphalt", p[:, :2], uvoff=False)
    b.obj("street", coll)
    # the repaired patch, 5 mm proud, with a rolled edge of bitumen
    b = MB(2)
    nx, ny = 23, 27
    gx, gy = np.linspace(-hx, hx, nx), np.linspace(-hy, hy, ny)
    Z = np.array([[0.005 * min(1.0, (min(hx - abs(x), hy - abs(y)) / 0.012 + 0.02)) for y in gy] for x in gx])
    P = np.stack([*np.meshgrid(gx, gy, indexing="ij"), Z], -1) + (H["x"], H["y"], 0)
    P[..., :2] = P[..., :2]
    b.sheet(P, "asphalt_new")
    b.obj("street_patch", coll)
    # manhole cover, flush
    b = MB(3)
    e = 0.955 / 2                                            # part of the picture the cover fills
    s = ms - 0.002
    p = np.array([(M["x"] - s, M["y"] - s, 0), (M["x"] + s, M["y"] - s, 0), (M["x"] + s, M["y"] + s, 0), (M["x"] - s, M["y"] + s, 0)])
    b.quad(p, "manhole", [(0.5 - e, 0.5 - e), (0.5 + e, 0.5 - e), (0.5 + e, 0.5 + e), (0.5 - e, 0.5 + e)], uvoff=False)
    b.obj("manhole", coll)
    # gutter: two rows of setts laid lengthwise, falling to the kerb; grate of the gully in it
    b = MB(4)
    r = np.random.default_rng(8)
    gz = lambda x: -L.GUT_D * np.clip((x - L.GUT_X) / 0.22, 0, 1)                                           # noqa: E731
    xs = np.linspace(L.GUT_X, L.X_KERB - 0.0032, 4)
    gx0, gx1, gy0, gy1 = G["x"] - G["sx"] / 2, G["x"] + G["sx"] / 2, G["y"] - G["sy"] / 2, G["y"] + G["sy"] / 2
    for i, (a, c) in enumerate(zip(xs[:-1], xs[1:])):
        cuts = [-48.0]
        while cuts[-1] < 48:
            cuts.append(cuts[-1] + float(r.uniform(2.0, 5.0)))
        cuts = sorted(set([min(48.0, y) for y in cuts] + [gy0, gy1]))
        for y0, y1 in zip(cuts[:-1], cuts[1:]):
            if y1 - y0 < 1e-6 or (gy0 - 1e-6 <= y0 and y1 <= gy1 + 1e-6):
                continue
            k, off, tn = int(r.integers(12)), float(r.uniform(0, 9)), float(r.uniform(-1, 1))
            q = [a] + [v for v in (L.GUT_X + 0.22,) if a < v < c] + [c]
            for s0, s1 in zip(q[:-1], q[1:]):
                P = np.array([(s0, y0, gz(s0)), (s1, y0, gz(s1)), (s1, y1, gz(s1)), (s0, y1, gz(s0))])
                f0, f1 = (s0 - a) / (c - a), (s1 - a) / (c - a)
                uv = [L.sett_uv(yy, ff, k, off) for yy, ff in ((y0, f0), (y0, f1), (y1, f1), (y1, f0))]
                b.quad(P, "setts", uv, tn - 0.6, uvoff=False)
    b.obj("gutter", coll)
    gx0, gx1, gy0, gy1 = gx0 + 0.001, min(gx1, L.X_KERB - 0.0045), gy0 + 0.001, gy1 - 0.001
    b = MB(5)
    t = 0.028
    slope = math.atan2(L.GUT_D, 0.22)
    z = lambda x: float(gz(np.array(x)))                                                                   # noqa: E731
    x0, x1 = gx0 + 0.003, gx1 - 0.006
    R = ry(slope)

    def bar(xa, xb, ya, yb):                                  # a bar whose top lies in the gutter's slope
        xm = (xa + xb) / 2
        n = R @ np.array([0, 0, 1.0])
        c = np.array([xm, (ya + yb) / 2, (z(xa) + z(xb)) / 2]) - n * t / 2 - np.array([0, 0, 0.0008])
        b.box(c, ((xb - xa) / 2 / math.cos(slope), (yb - ya) / 2, t / 2), "cast_iron", r=0.002, R=R if xb <= L.GUT_X + 0.221 else E3)
    xk = L.GUT_X + 0.22
    x1 = min(x1, xk)                                          # the grate covers the sloping part, a flat iron strip the rest
    bar(x0, x0 + 0.022, gy0 + 0.004, gy1 - 0.004)
    bar(x1 - 0.022, x1, gy0 + 0.004, gy1 - 0.004)
    for y in (gy0 + 0.004, gy1 - 0.026):
        bar(x0 + 0.0225, x1 - 0.0225, y, y + 0.022)
    n = 11
    for i in range(1, n):
        y = gy0 + 0.015 + (G["sy"] - 0.03) * i / n
        bar(x0 + 0.0225, x1 - 0.0225, y - 0.0085, y + 0.0085)
    b.box(((xk + gx1) / 2 + 0.002, (gy0 + gy1) / 2, -L.GUT_D - 0.0142), ((gx1 - xk) / 2 - 0.004, G["sy"] / 2 - 0.004, 0.014), "cast_iron", r=0.002)
    b.quad([(gx0, gy0, -0.40), (gx1, gy0, -0.40), (gx1, gy1, -0.40), (gx0, gy1, -0.40)], "pit")
    for p, q in (((gx0, gy0), (gx0, gy1)), ((gx0, gy1), (gx1, gy1)), ((gx1, gy1), (gx1, gy0)), ((gx1, gy0), (gx0, gy0))):
        b.quad([(*p, -0.4), (*q, -0.4), (*q, z(q[0]) - 0.001), (*p, z(p[0]) - 0.001)][::-1], "pit")
    b.obj("gully", coll)


def nose(x0, x1, z0, z1, r, seg=5, back=0.012):
    """Profile of a block with a rounded front edge at x0: from the foot of the front over the top to the back."""
    P = [(x0, z0), (x0, z1 - r)]
    P += [(x0 + r - r * math.cos(a), z1 - r + r * math.sin(a)) for a in np.linspace(0, math.pi / 2, seg + 1)[1:]]
    return P + [(x1, z1), (x1, z1 - back)]


def block(b, P, y0, y1, mat, tint, r=0.0025, seed=None):
    """Prism along y with the profile P (x, z), smooth over the rounded edge, small bevels at both ends."""
    P = np.array(P, float)
    n = len(P)
    d = bl.unit(np.diff(P, axis=0))
    fn = np.stack([-d[:, 1], d[:, 0]], 1)                    # outward for a profile that runs up the front and back over the top
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    off = b.r.uniform(0, 7, 2)
    for i in range(n - 1):
        e = []
        for j, o in ((i, i - 1), (i + 1, i + 1)):
            m = fn[i]
            if 0 <= o < n - 1 and fn[i] @ fn[o] > math.cos(math.radians(40)):
                if np.linalg.norm(P[o + 1] - P[o]) > 0.03 and np.linalg.norm(P[i + 1] - P[i]) < 0.03:
                    m = fn[o]                                # the arc takes the normal of the flat face it runs into
                elif np.linalg.norm(P[i + 1] - P[i]) < 0.03:
                    m = bl.unit(fn[i] + fn[o])
            e.append(m)
        V, N, U = [], [], []
        for yy, ins, end in ((y0, r, -0.8), (y0 + r, 0, 0), (y1 - r, 0, 0), (y1, r, 0.8)):
            for q, m, a in ((P[i], e[0], s[i]), (P[i + 1], e[1], s[i + 1])):
                V.append((q[0] - m[0] * ins, yy, q[1] - m[1] * ins))
                N.append(bl.unit(np.array([m[0], end, m[1]])))
                U.append((yy + off[0], a + off[1]))
        F = [[2 * k, 2 * k + 1, 2 * k + 3, 2 * k + 2] for k in range(3)]
        V, N, F = np.array(V), np.array(N), np.array(F)
        fx = np.cross(V[F[1][1]] - V[F[1][0]], V[F[1][2]] - V[F[1][0]])
        if fx @ np.array([fn[i][0], 0, fn[i][1]]) < 0:
            F = F[:, ::-1]
        b.raw(V, F, mat, U, N, tint, uvoff=False)
    for yy, sg in ((y0, -1.0), (y1, 1.0)):                   # end faces
        m = P.mean(0)
        V = np.vstack([[m[0], yy, m[1]], [(p[0] - 0.0, yy, p[1] - 0.0) for p in P]])
        F = np.array([[0, 1 + i, 2 + i] for i in range(n - 1)] + [[0, n, 1]])
        fx = np.cross(V[F[0][1]] - V[0], V[F[0][2]] - V[0])
        b.raw(V, F if fx[1] * sg > 0 else F[:, ::-1], mat, V[:, [0, 2]], np.tile([0, sg, 0], (len(V), 1)), tint)


def kerbs(coll):
    b = MB(6)
    for k in L.kerbs():
        x = L.X_KERB + (k["dx"] if k["phys"] else 0.0)
        z = k["z"] if k["phys"] else L.Z1
        t = float(np.random.default_rng(k["seed"]).uniform(-1, 1))
        block(b, nose(x, L.X_KERB + L.KERB_W - 0.002, -0.05, z, L.KERB_R, 6), k["y0"] + 0.003, k["y1"] - 0.003, "kerbstone", t, 0.0025)
    Y = [k["y0"] for k in L.kerbs()]
    for j in [*range(-48, round(min(Y))), *range(round(max(Y)) + 1, 48)]:                                          # on to the ends of the street, as in the physics
        block(b, nose(L.X_KERB, L.X_KERB + L.KERB_W - 0.002, -0.05, L.Z1, L.KERB_R, 6), j + 0.003, j + 0.997, "kerbstone", float(b.r.uniform(-1, 1)), 0.0025)
    b.obj("kerb", coll)
    b = MB(7)                                                # the kerb across the street and the pavement behind it
    for j in range(-48, 48):
        t = float(b.r.uniform(-1, 1))
        P = [(-p[0], p[1]) for p in nose(-L.X_OPP, -L.X_OPP + 0.15, -0.05, L.Z1, L.KERB_R, 4)][::-1]
        block(b, P, j + 0.003, j + 0.997, "kerbstone", t, 0.0025)
    b.obj("kerb_opposite", coll)
    b = MB(8)
    for x0, x1 in ((L.X_KERB - 0.0005, L.X_KERB + L.KERB_W + 0.002), (L.X_OPP - 0.155, L.X_OPP + 0.0005)):
        b.quad([(x0, -48, -0.052), (x1, -48, -0.052), (x1, 48, -0.052), (x0, 48, -0.052)], "pit")      # dark ground in the joints, both sides of the street
    b.quad([(2.9903, 2.302, -0.021), (L.X_KERB - 0.0007, 2.302, -0.021), (L.X_KERB - 0.0007, 2.798, -0.021), (2.9903, 2.798, -0.021)], "bed")          # between the frame of the gully and the kerb
    b.obj("kerb_joints", coll)


def setts(coll, near=(L.CORRIDOR[0] - 0.7, L.CORRIDOR[1] + 0.7), closed=False):
    """Band of small setts: every row shows a random row of the scan; in the y range `near` the relief is real. closed: each row has sides down into the sand
    (mend.py puts that one in the place of the first when everything lies on the ground)."""
    x0, x1 = L.X_KERB + L.KERB_W + 0.004, L.X_BAND - 0.004
    b = MB(9)
    for y, h, k, off, t in L.sett_rows():
        rel = near[0] < y < near[1]
        X, F = np.meshgrid(np.linspace(x0, x1, 122 if rel else 7), np.linspace(0, 1, 15 if rel else 2), indexing="ij")
        Y = y + F * h
        uv = L.sett_uv(X, 1 - F, k, off)                       # row k, top of the picture = far side
        Z = L.sett_plane(X, Y) + (L.sett_relief(uv) if rel else 0.0)
        P = np.stack([X, Y, Z], -1)
        b.sheet(P, "setts", uv, tint=t, uvoff=False)
        if closed:                                             # the side of a stone shows what lies as far inside as the side is deep: no streaks
            for e, w, inn, flip in ((P[:, 0], uv[:, 0], uv[:, 1] - uv[:, 0], True), (P[:, -1], uv[:, -1], uv[:, -2] - uv[:, -1], False), (P[0], uv[0], uv[1] - uv[0], False), (P[-1], uv[-1], uv[-2] - uv[-1], True)):
                d = np.clip(e[:, 2] - L.sett_sand(e[:, 0], e[:, 1]) + 0.0003, 0.0, 0.013)[:, None] * (0.0, 0.4, 1.0)              # into the sand, not into the bed of the slabs
                inn = inn / np.linalg.norm(inn, axis=-1, keepdims=True) / L.SETT_TILE
                b.sheet(e[:, None] - d[..., None] * (0, 0, 1.0), "setts", w[:, None] + inn[:, None] * d[..., None], tint=t - 0.6, uvoff=False, flip=flip)
    y0, y1 = near[0] - 0.1, near[1] + 0.1                     # sand and a little moss in the joints, a few millimetres below the stones
    X, Y = np.meshgrid(np.linspace(x0, x1, 106), np.linspace(y0, y1, int((y1 - y0) / 0.009)), indexing="ij")
    b.sheet(np.stack([X, Y, L.sett_sand(X, Y)], -1), "sett_sand", np.stack([X, Y], -1), uvoff=False)
    b.obj("setts", coll)


# ------------------------------------------------------------------ slabs
def bed(x, y):
    return L.undulation(x, y) - 0.0095


def slab(b, s, mat, src, flip=False, r=0.0028):
    """One stone: planar top (the physics box), small bevel, sides down to the bed; the picture of one scanned stone from joint to joint."""
    hx, hy = s["lx"] / 2, s["ly"] / 2
    u0, u1, v0, v1 = src
    R = ry(s["ry"]) @ rx(s["rx"])
    c = np.array([s["x"], s["y"], s["z"]])
    sg = -1.0 if s["rot"] else 1.0

    def uv(p):
        a, d = p[:, 1] / (2 * hy) * sg, -p[:, 0] / (2 * hx) * sg                                           # u along y, v along -x
        return np.stack([(u0 + u1) / 2 + a * (u1 - u0), 1 - ((v0 + v1) / 2 - d * (v1 - v0))], 1)
    q = np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)], float)
    top = np.concatenate([q * (hx - r, hy - r), np.zeros((4, 1))], 1)
    out = np.concatenate([q * (hx, hy), np.full((4, 1), -r)], 1)
    b.raw(top @ R.T + c, np.array([[0, 1, 2, 3]]), mat, uv(top), np.tile(R[:, 2], (4, 1)), s["tint"], uvoff=False)
    w = out @ R.T + c
    low = w.copy()
    zb = bed(w[:, 0], w[:, 1]) + L.Z1 * (s["z"] < 0.6) + L.Z2 * (s["z"] >= 0.6) + 0.0030
    low[:, 2] = np.minimum(zb, w[:, 2] - 0.002)
    wt = top @ R.T + c
    for i in range(4):
        j = (i + 1) % 4
        m = np.array([q[i][0] + q[j][0], q[i][1] + q[j][1], 0]) / 2
        n1, n2 = bl.unit(R @ np.array([m[0], m[1], 0.8])), R @ m
        b.raw([wt[i], w[i], w[j], wt[j]], np.array([[0, 1, 2, 3]]), mat, uv(np.array([top[i], out[i], out[j], top[j]])), np.array([bl.unit(R[:, 2] + 0.35 * m), n1, n1, bl.unit(R[:, 2] + 0.35 * m)]), s["tint"], uvoff=False)
        sx, sy = (np.array([m[0], m[1], 0]) / np.hypot(m[0], m[1]) * q_ for q_ in (0.020, 0.020 + float(np.mean(w[[i, j], 2] - low[[i, j], 2]))))           # the scan 20 mm inside its joint, as high as the side: no streaks
        b.raw([w[i], low[i], low[j], w[j]], np.array([[0, 1, 2, 3]]), mat, uv(np.array([out[i] - sx, out[i] - sy, out[j] - sy, out[j] - sx])), np.array([n1, n2, n2, n1]), s["tint"] - 1.2, uvoff=False)


def bedsheet(b, x0, x1, y0, y1, z, mat, d=0.25):
    X, Y = np.meshgrid(np.linspace(x0, x1, max(2, int((x1 - x0) / d) + 1)), np.linspace(y0, y1, max(2, int((y1 - y0) / d) + 1)), indexing="ij")
    b.sheet(np.stack([X, Y, z + bed(X, Y)], -1), mat, np.stack([X, Y], -1), uvoff=False)


def standing():
    """Outlines (x0, x1, y0, y1) of the terrace walls and the cheeks of the stairs as they stand: some faces lie WALL_IN behind the outline of the coping (walls())."""
    g = L.WALL_IN
    return [(x0 + g, x1 - g, y0 + 0.001, y1 - 0.001) for _, x0, x1, y0, y1, *_z in L.WALLS] + [(L.CHEEKS["x0"] + g, L.CHEEKS["x1"] - g, y0 + g, y1 - g) for y0, y1 in L.CHEEKS["y"]]


def left_over(x0, x1, y0, y1, taken, gap=0.002):
    """What a floor from x0 to x1 and y0 to y1 still needs round the outlines in `taken`: rectangles that end `gap` before them, cut at every one of their edges."""
    T = [(a - gap, b + gap, c - gap, d + gap) for a, b, c, d in taken]
    X = sorted({x0, x1, *(v for t in T for v in t[:2] if x0 < v < x1)})
    out = []
    for a, b in zip(X[:-1], X[1:]):
        free = [(y0, y1)]
        for t in T:
            if t[0] < (a + b) / 2 < t[1]:
                free = [q for c, d in free for q in ((c, min(d, t[2])), (max(c, t[3]), d)) if q[1] - q[0] > 1e-4]
        if b - a > 1e-3:
            out += [(a, b, *q) for q in free]
    return out


def paving(coll):
    S = L.slabs()
    b, q = MB(10), MB(11)
    for s in S:
        if s["region"] == "pave":
            slab(b, s, "pave", L.PAVE_SRC[s["src"]])
        elif s["region"] == "square":
            slab(q, s, "flag", L.FLAG_SRC[s["src"]])
        else:
            slab(q, dict(s, tint=-0.4 + 0.3 * s["tint"]), "flag", L.FLAG_SRC[s["src"]], r=0.002)
    b.obj("pavement_slabs", coll)
    # narrow edging stones between the terrace wall and the first row
    for y0, y1 in ((L.Y_S, L.STAIR_Y[0] - 0.2), (L.STAIR_Y[1] + 0.2, L.RAMP["y0"] - L.RWALL), (L.RAMP["y1"] + L.RWALL, L.Y_N)):
        n = max(1, int(round((y1 - y0) / 0.9)))
        for j in range(n):
            a, c = y0 + (y1 - y0) * j / n, y0 + (y1 - y0) * (j + 1) / n
            slab(q, dict(x=(L.X_SQ + 0.24 + L.X_NOSE) / 2, y=(a + c) / 2, z=L.Z2, lx=L.X_NOSE - L.X_SQ - 0.24 - 0.006, ly=c - a - 0.006, rx=0, ry=0, rot=j % 2, tint=float(q.r.uniform(-1, 1))), "flag", L.FLAG_SRC[j % 9], r=0.002)
    q.obj("square_slabs", coll)
    b = MB(12)
    foot = min(L.X_STAIR, L.X_RAMP)
    bedsheet(b, L.X_BAND - 0.003, foot - 0.0015, L.Y_S - 12, L.Y_N + 12, L.Z1, "bed")
    if foot < L.X_RAMP - 0.01:                                 # the stairs begin before the ramp does
        bedsheet(b, foot - 0.0015, L.X_RAMP - 0.0015, L.Y_S - 12, L.STAIR_Y[0] - 0.2 - 0.003, L.Z1, "bed")
        bedsheet(b, foot - 0.0015, L.X_RAMP - 0.0015, L.STAIR_Y[1] + 0.2 + 0.003, L.Y_N + 12, L.Z1, "bed")
    for y0, y1 in ((-14.0, L.STAIR_Y[0] - 0.2), (L.STAIR_Y[1] + 0.2, L.RAMP["y0"] - 0.002), (L.RAMP["y1"] + 0.002, L.Y_N)):
        bedsheet(b, L.X_RAMP - 0.0015, L.X_SQ + 0.012, y0 + 0.002, y1 - 0.003, L.Z1, "bed")
    b.quad([(L.X_KERB + 0.149, L.Y_S - 12, L.Z1 - 0.022), (L.X_BAND - 0.0035, L.Y_S - 12, L.Z1 - 0.022), (L.X_BAND - 0.0035, L.Y_N + 12, L.Z1 - 0.022), (L.X_KERB + 0.149, L.Y_N + 12, L.Z1 - 0.022)], "bed")
    b.obj("pavement_bed", coll)
    b = MB(13)
    e = L.X_RAMP + L.RAMP_RUN
    g, ya, yb = 0.003, L.Y_S + 0.003, L.Y_N - 0.003
    for y0, y1 in ((ya, L.STAIR_Y[0] - 0.2), (L.STAIR_Y[1] + 0.2 + g, L.RAMP["y0"] - L.RWALL - g), (L.RAMP["y1"] + L.RWALL + g, yb)):
        bedsheet(b, L.X_SQ + 0.24 + g, L.X_NOSE, y0, y1, L.Z2, "bed_dry")
    bedsheet(b, L.X_NOSE + 0.002, e, ya, L.RAMP["y0"] - L.RWALL - g, L.Z2, "bed_dry")
    bedsheet(b, L.X_NOSE + 0.002, e, L.RAMP["y1"] + L.RWALL + g, yb, L.Z2, "bed_dry")
    bedsheet(b, e + 0.001, L.X_DRAIN[0] - 0.001, ya, yb, L.Z2, "bed_dry")
    bedsheet(b, L.X_THR + 0.001, L.X_WALL - 0.0015, ya, yb, L.Z2, "bed_dry")
    b.obj("square_bed", coll)
    # pavement far along the street, both ends, and the one across: large slabs of texture, hardly seen
    b = MB(14)
    g, W, S = 0.003, L.X_NSIDE, L.Y_S
    for x0, x1, y0, y1 in ((L.X_KERB + 0.152, W - g, L.Y_N + 12.002, 46.99), (L.X_KERB + 0.152, W - g, -46.99, S - 12.002), (L.X_WEST + g, L.X_OPP - 0.152, -46.99, 46.99),
                           (L.X_RAMP + g, W - g, S - 12.0, S - 11.5), (L.X_RAMP + g, 13.51, S - 11.5 + g, -14.002), (L.X_SQ + g, 13.51, -14.0, S - 0.245), (L.X_RAMP + g, W - g, L.Y_N + 0.002, L.Y_N + 12)):
        p = np.array([(x0, y0, L.Z1 - 0.0005), (x1, y0, L.Z1 - 0.0005), (x1, y1, L.Z1 - 0.0005), (x0, y1, L.Z1 - 0.0005)])
        b.quad(p, "pave", p[:, :2] / 2.5, uvoff=False)
    b.obj("pavement_far", coll)


def ends(coll):
    """What the floors still need up to the walls and cheeks as they really stand (WALL_IN behind the outlines at which the beds of paving() end), and the
    mortar in the upright joints between the walls. Objects of their own: leaves, grit and cigarette ends (litter.py) look for a place on the
    stones of paving() alone, so they lie where they lay before these strips were found missing."""
    g, S, ya, yb = 0.003, L.Y_S, L.Y_S + 0.003, L.Y_N - 0.003
    foot = min(L.X_STAIR, L.X_RAMP)
    b = MB(19)                                               # feet of the cheeks; before the front of the house in the south
    beds = [(foot - 0.0015, L.X_SQ + 0.012, S, L.STAIR_Y[0] - 0.2 - 0.003), (foot - 0.0015, L.X_SQ + 0.012, L.STAIR_Y[1] + 0.2 + 0.002, L.RAMP["y0"] - 0.005)]
    for y0, y1 in ((L.CHEEKS["y"][0][0] - 0.004, L.CHEEKS["y"][0][1] - L.WALL_IN), (L.CHEEKS["y"][1][0] + L.WALL_IN, L.CHEEKS["y"][1][1] + 0.004)):
        for r in left_over(foot - 0.0010, L.X_SQ + 0.013, y0, y1, standing() + beds, 0.0005):
            bedsheet(b, *r, L.Z1, "bed")
    for y0, y1 in ((L.STAIR_Y[0] - L.WALL_IN, L.STAIR_Y[0]), (L.STAIR_Y[1], L.STAIR_Y[1] + L.WALL_IN)):                     # and in front of the mortar beside the lowest step
        bedsheet(b, foot - 0.0010, L.X_STAIR + 0.0095, y0, y1, L.Z1, "bed")
    laid = [(L.X_SQ + g + 0.002, 13.51 - 0.0015, -14.0 - 0.002, S - 0.245 - 0.0015)]
    for x0, x1, y0, y1 in [*left_over(L.X_SQ + g, 13.528, -14.0, S - 0.001, standing() + laid), (13.5105, 13.528, S - 11.5 + g, -14.002)]:
        p = np.array([(x0, y0, L.Z1 - 0.0005), (x1, y0, L.Z1 - 0.0005), (x1, y1, L.Z1 - 0.0005), (x0, y1, L.Z1 - 0.0005)])
        b.quad(p, "pave", p[:, :2] / 2.5, uvoff=False)
    for x0, x1 in ((L.X_KERB + 0.152, L.X_NSIDE - g), (L.X_WEST + g, L.X_OPP - 0.152)):       # and the last metre of the street, as far as its kerbs go
        for y0, y1 in ((-48.0, -46.993), (46.993, 48.0)):
            p = np.array([(x0, y0, L.Z1 - 0.0005), (x1, y0, L.Z1 - 0.0005), (x1, y1, L.Z1 - 0.0005), (x0, y1, L.Z1 - 0.0005)])
            b.quad(p, "pave", p[:, :2] / 2.5, uvoff=False)
    b.obj("pavement_ends", coll)
    b = MB(20)                                               # between the first row of slabs and the walls; one stone behind the head of each cheek
    beds = [(L.X_SQ + 0.24 + g, L.X_NOSE, y0, y1) for y0, y1 in ((ya, L.STAIR_Y[0] - 0.2), (L.STAIR_Y[1] + 0.2 + g, L.RAMP["y0"] - L.RWALL - g), (L.RAMP["y1"] + L.RWALL + g, yb))]
    beds += [(0, L.X_NOSE, *L.STAIR_Y), (0, L.X_NOSE, L.RAMP["y0"], L.RAMP["y1"])]
    for r in left_over(L.X_SQ + 0.24 - L.WALL_IN + 0.0005, L.X_NOSE, ya, yb, standing() + beds, 0.0005):
        bedsheet(b, *r, L.Z2, "bed_dry")
    bedsheet(b, L.X_DRAIN[1] + 0.003, 19.9985, S - 0.028, ya - 0.0005, L.Z2, "bed_dry")
    bedsheet(b, L.X_DRAIN[0] + 0.0015, L.X_DRAIN[1] + 0.0025, S - 0.028, ya - 0.0005, L.Z2, "bed_dry")         # between the end of the channel and the pier
    for y0, y1 in L.CHEEKS["y"]:
        slab(b, dict(x=(L.X_SQ + 0.24 + L.X_NOSE) / 2, y=(y0 + y1) / 2, z=L.Z2, lx=L.X_NOSE - L.X_SQ - 0.24 - 0.006, ly=y1 - y0 - 0.006, rx=0, ry=0, rot=0, tint=0.2), "flag", L.FLAG_SRC[4], r=0.002)
    b.obj("square_ends", coll)
    b = MB(21)
    Y = {n: (y0 + 0.001, y1 - 0.001) for n, _, _, y0, y1, *_z in L.WALLS}
    abut(b, Y["terrace_wall2"][1], 0.004, True)               # the ramp walls
    abut(b, Y["terrace_wall3"][0], -0.004, True)
    abut(b, Y["terrace_wall1"][1], 0.016, False)              # the cheeks of the stairs
    abut(b, Y["terrace_wall2"][0], -0.016, False)
    b.obj("wall_joints", coll)


def lane(y):
    """How much people walk on the stairs at y: two trodden lanes, 0..1."""
    m, h = (L.STAIR_Y[0] + L.STAIR_Y[1]) / 2, (L.STAIR_Y[1] - L.STAIR_Y[0]) / 2
    return np.exp(-((y - m - 0.42 * h) / 0.42) ** 2) + 0.85 * np.exp(-((y - m + 0.45 * h) / 0.40) ** 2)


def stepstone(b, x0, x1, y0, y1, z0, z1, tint, seed, landing):
    """One old granite step: trodden hollow at the nosing (1.5 mm at most), edge not quite straight, chips out of the edge. Stone is only ever
    taken away from the sharp block of the physics, and beside the robot's way no chip is deeper than 1.5 mm."""
    r = np.random.default_rng(seed)
    R = L.STEP_R + float(r.uniform(0.0, 0.003))
    ways = [w for W in L.WAYS for (a, w), (c, d) in zip(W[:-1], W[1:]) if min(a, c) < L.X_SQ and max(a, c) > L.X_STAIR for w in (w, d)]
    chips = []
    for _ in range(r.poisson(3.0 * (y1 - y0) / 1.1)):
        chips.append((r.uniform(y0, y1), r.uniform(0.005, 0.020), r.uniform(0.0015, 0.0055)))
    for e in (y0, y1):
        if r.random() < 0.30:
            chips.append((e, r.uniform(0.012, 0.034), r.uniform(0.006, 0.013)))
    chips = [(c, a, min(d, 0.0015) if any(abs(c - w) < 0.40 for w in ways) else d) for c, a, d in chips]
    Y = [y0, y0 + 0.002, y1 - 0.002, y1, *np.linspace(y0 + 0.02, y1 - 0.02, max(4, int((y1 - y0) / 0.03)))]
    for c, a, _ in chips:
        Y += [c + a * k for k in (-1.05, -0.8, -0.5, -0.2, 0.1, 0.4, 0.7, 1.0)]
    Y = np.unique(np.round([y for y in Y if y0 <= y <= y1], 4))
    H = z1 - R - z0
    prof = [(x0, z0 + H * k, -1.0, 0.0) for k in (0.0, 0.45, 0.75)] + [(x0, z1 - R - k, -1.0, 0.0) for k in (0.018, 0.009, 0.004)]
    prof += [(x0 + R - R * math.cos(a), z1 - R + R * math.sin(a), -math.cos(a), math.sin(a)) for a in np.linspace(0, math.pi / 2, 6)]
    prof += [(x0 + R + k, z1, 0.0, 1.0) for k in (0.004, 0.009, 0.018, 0.045, 0.10, 0.20)] + [(x1, z1, 0.0, 1.0)]
    prof = np.array(prof)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(prof[:, :2], axis=0), axis=1))])
    edge = (s[6] + s[11]) / 2 if len(s) > 11 else s[8]
    S, YY = np.meshgrid(s, Y)                                 # stations along y, profile
    cut = np.zeros(S.shape)
    ph = r.uniform(0, 6.28, 3)
    wavy = 0.0004 * (1 + np.sin(YY * 5.1 + ph[0])) * 0.5 + 0.0003 * (1 + np.sin(YY * 17 + ph[1])) * 0.5
    near = np.exp(-(np.maximum(S - edge, 0) / 0.055) ** 2) * np.exp(-(np.maximum(edge - S, 0) / 0.020) ** 2)
    cut += wavy * np.exp(-(np.abs(S - edge) / 0.05) ** 2) + 0.0011 * np.clip(lane(YY), 0, 1) * near * (0.0 if landing else 1.0)
    mark = np.zeros(S.shape)
    for c, a, d in chips:
        q = 1 - ((YY - c) / a) ** 2 - ((S - edge) / (0.75 * a + 0.002)) ** 2 + 0.22 * np.sin(YY * 900 + ph[2]) * np.cos(S * 700)
        cut = np.maximum(cut, d * np.clip(q * 1.7, 0, 1))
        mark = np.maximum(mark, np.clip(q * 2.0, 0, 1))
    ends = np.minimum(YY - y0, y1 - YY)
    cut += np.clip(0.002 - ends, 0, 0.002)
    V = np.stack([prof[None, :, 0] - prof[None, :, 2] * cut, YY, prof[None, :, 1] - prof[None, :, 3] * cut], -1)
    n, m = S.shape
    i, j = np.meshgrid(np.arange(n - 1), np.arange(m - 1), indexing="ij")
    F = np.stack([i * m + j, i * m + j + 1, (i + 1) * m + j + 1, (i + 1) * m + j], -1).reshape(-1, 4)
    a, c, d = (V.reshape(-1, 3)[F[m, k]] for k in (0, 1, 2))
    if np.cross(c - a, d - a) @ np.array([prof[1, 2], 0, prof[1, 3]]) < 0:
        F = F[:, ::-1]
    t = np.clip(tint, -1, 1) + mark * (3.0 - tint)
    b.raw(V, F, "step", np.stack([YY, S], -1), None, t.ravel())
    for k, sg in ((0, -1.0), (n - 1, 1.0)):                   # end faces, and the back that nobody sees is left open
        P = V[k]
        W = np.vstack([[(x0 + x1) / 2, P[0, 1], (z0 + z1) / 2 - 0.02], P, [x1, P[0, 1], z0]])
        F = np.array([[0, 1 + i, 2 + i] for i in range(m)] + [[0, m + 1, 1]])
        f = np.cross(W[F[2][1]] - W[0], W[F[2][2]] - W[0])
        b.raw(W, F if f[1] * sg > 0 else F[:, ::-1], "step", W[:, [0, 2]], np.tile([0, sg, 0], (len(W), 1)), float(tint))


def steps(coll):
    b = MB(15)
    new = {(2, 1), (4, 2)}                                   # two blocks replaced not long ago
    count = {}
    for s in L.steps():
        i = s["i"]
        z0 = s["z"] - L.RISE + 0.0016 if i else L.Z1 - 0.06
        q = np.random.default_rng(s["seed"])
        j = count[i] = count.get(i, -1) + 1
        t = 1.0 if (i, j) in new else float(q.uniform(-1, 0.55))
        a, c = (float(q.uniform(0.0021, 0.0042)) for _ in range(2))                                 # joints 4 to 8 mm
        stepstone(b, s["x0"] + s["dx"], s["x1"] - 0.0025, s["y0"] + (a if j else 0.0025), s["y1"] - (c if s["y1"] < L.STAIR_Y[1] else 0.0025), z0, s["z"] + s["dz"], t, s["seed"], i == L.NSTEP - 1)
    b.obj("stairs", coll)
    b = MB(16)
    J = {}
    for q in L.steps():                                      # mortar in the open joints between the blocks and at the cheeks
        J.setdefault(q["i"], set()).update((q["y0"], q["y1"]))
    for i, ys in J.items():
        x, z = L.X_STAIR + i * L.RUN, L.Z1 + i * L.RISE
        for y in ys:
            w = L.WALL_IN - 0.0005                           # the cheek stands that far behind the edge of its coping
            a, c = y - (0.0021 if y > L.STAIR_Y[0] else w), y + (0.0021 if y < L.STAIR_Y[1] else w)
            z0, z1 = z + (-0.010 if y in L.STAIR_Y else 0.003) if i else z - 0.05, z + L.RISE - (0.010 if i < L.NSTEP - 1 else 0.0115)                    # (the top one passes under the bed of the square)
            e = x + L.RUN + (0.010 if i < L.NSTEP - 1 else -0.010)                                      # on to the front of the next one
            b.quad([(x + 0.010, a, z0), (x + 0.010, a, z1), (x + 0.010, c, z1), (x + 0.010, c, z0)], "bed_dry")
            b.quad([(x + 0.010, a, z1), (e, a, z1), (e, c, z1), (x + 0.010, c, z1)], "bed_dry")
    b.obj("stairs_mortar", coll)


def ramp(coll):
    b = MB(17)
    y0, y1 = L.RAMP["y0"] + 0.002, L.RAMP["y1"] - 0.002
    k = math.tan(math.radians(L.RAMP["deg"]))
    X = [L.X_RAMP + 0.003] + [L.X_RAMP + 1.6 * i for i in range(1, 4)] + [L.X_RAMP + L.RAMP_RUN - 0.004]
    z = lambda x: L.Z1 + (x - L.X_RAMP) * k                   # noqa: E731
    n = bl.unit(np.array([-k, 0, 1.0]))
    for i, (a, c) in enumerate(zip(X[:-1], X[1:])):          # cast in fields with an open joint
        a, c = a + 0.003, c - 0.003
        r = 0.003
        t = float(b.r.uniform(-1, 1))
        P = np.array([[(x, y, z(x) - (r if yy in (0, 3) else 0)) for yy, y in enumerate((y0, y0 + r, y1 - r, y1))] for x in (a, a + r, c - r, c)])
        P[0, :, 2] -= r
        P[-1, :, 2] -= r
        uv = np.stack([P[..., 1], P[..., 0]], -1)
        N = np.tile(n, (16, 1)).reshape(4, 4, 3)
        N[0] += (-0.8, 0, 0)
        N[-1] += (0.8, 0, 0)
        N[:, 0] += (0, -0.8, 0)
        N[:, -1] += (0, 0.8, 0)
        ij = [(p, q) for p in range(3) for q in range(3)]
        F = np.array([[p * 4 + q, (p + 1) * 4 + q, (p + 1) * 4 + q + 1, p * 4 + q + 1] for p, q in ij])
        b.raw(P, F, "ramp", uv, bl.unit(N.reshape(-1, 3)), t)
        for y, sg in ((y0, -1), (y1, 1)):                      # flanks
            q = np.array([(a, y, L.Z1 - 0.03), (c, y, L.Z1 - 0.03), (c, y, z(c) - r), (a, y, z(a) - 2 * r)])
            b.raw(q, np.array([[0, 1, 2, 3]] if sg < 0 else [[3, 2, 1, 0]]), "ramp", q[:, [0, 2]], np.tile([0, sg, 0], (4, 1)), t - 0.5)
        for x, sg in ((a, -1), (c, 1)):
            q = np.array([(x, y0, z(x) - 0.03), (x, y1, z(x) - 0.03), (x, y1, z(x) - 2 * r), (x, y0, z(x) - 2 * r)])
            b.raw(q, np.array([[3, 2, 1, 0]] if sg < 0 else [[0, 1, 2, 3]]), "ramp", q[:, [1, 2]], np.tile([sg, 0, 0], (4, 1)), t - 1.0)
    b.obj("ramp", coll)
    b = MB(18)
    for x in X[1:-1]:
        b.sheet(np.array([[(q, y, z(q) - 0.012) for y in (y0, y1)] for q in (x - 0.0027, x + 0.0027)]), "bed_dry")
    b.obj("ramp_bed", coll)


# ------------------------------------------------------------------ walls, rails
COURSE = 0.43                                                 # height of the stones in the old walls
# the stones in the scan of the sandstone wall: rows from the top (first and last line, joints between the stones), in its pixels
ROWS = ((141, 635, (530, 1189, 1830)), (635, 1169, (414, 1034, 1722)), (1169, 1686, (598, 891, 1896)), (1686, 2189, (266, 1056, 1485)))
STONES = [(y0, y1, js[i], js[i + 1] if i < 2 else js[0] + 2048) for y0, y1, js in ROWS for i in range(3)]


def plane_run(ax, sd, at, u0, u1):
    """Ends of the wall face that contains u0 .. u1: walls that meet in one plane are one wall."""
    S = []
    for _, x0, x1, y0, y1, *_z in L.WALLS:
        g = L.WALL_IN
        q = ((x0 + g, -y1, -y0), (x1 - g, y0, y1), (y0, x0, x1), (y1, -x1, -x0))[2 * ax + (sd > 0)]
        if abs(q[0] - at) < 0.004:
            S.append(q[1:])
    for _ in S:
        for a, b in S:
            if a <= u1 + 0.01 and b >= u0 - 0.01:
                u0, u1 = min(u0, a), max(u1, b)
    return u0, u1


def bonded(u0, u1, key):
    """One course from u0 to u1: [(from, to, stone of the scan, turned over, first and last part of it that shows, tone)]. No stone follows
    itself, none is shorter than a hand, those at the corners are cut."""
    r = np.random.default_rng([k % 2 ** 32 for k in key])
    wide = [(b - a) / 2048 * 1.75 for _y0, _y1, a, b in STONES]
    out, u, last = [], u0, []
    while u < u1 - 1e-6:
        rest = u1 - u
        C = [i for i in range(12) if i not in last]
        ends = [i for i in C if wide[i] * 0.94 * 1.10 >= rest] or ([i for i in range(12) if wide[i] * 0.94 * 1.10 >= rest] if rest < 0.5 else [])
        if ends:                                             # the last one is cut to measure
            k = int(r.choice(ends))
            w, f0 = max(wide[k], rest / 0.94), 0.0 if out else 0.03
            e, f1 = u1, f0 + rest / w
        else:
            k = int(r.choice(C))
            w = wide[k] * r.uniform(0.92, 1.10)
            f0, f1 = 0.0 if out else (r.uniform(0.06, 0.45) if w > 0.5 else 0.06), 1.0           # at a corner: worked edge, no mortar
            e = u + w * (f1 - f0)
            if u1 - e < 0.24:
                e, f1 = u + rest / 2, f0 + rest / 2 / w
        out.append((u, e, k, bool(r.random() < 0.5), f0, min(f1, 1.0), float(r.uniform(-1, 1))))
        last, u = (last + [k])[-5:], e
    return out


def clipped(P, u0, u1, z0, z1):
    """Part of a convex outline between two joints and two beds."""
    for ax, v, sg in ((0, u0, 1), (0, u1, -1), (1, z0, 1), (1, z1, -1)):
        Q = []
        for p, q in zip(P, P[1:] + P[:1]):
            a, b = sg * (p[ax] - v), sg * (q[ax] - v)
            if a >= 0:
                Q.append(p)
            if a * b < 0:
                Q.append(tuple(np.add(p, np.subtract(q, p) * a / (a - b))))
        P = Q
        if len(P) < 3:
            return []
    return P


def coursed(b, k, at, P, top, mat, bend=None):
    """Face of an old wall in the plane `at` of axis k[0], looking to the side k[1], with the convex outline P [(u, z)] (u runs to the right
    for someone who looks at it), laid of single stones of the scan. bend = (radius, normals): the rounded edge at its right end."""
    ax, sd = k
    s = {(0, -1): -1, (0, 1): 1, (1, -1): 1, (1, 1): -1}[k]                                                       # u = s * coordinate along the wall
    n = np.eye(3)[ax] * sd
    us, zs = [p[0] for p in P], [p[1] for p in P]
    r0, r1 = plane_run(ax, sd, at, min(us), max(us))
    c = 0
    while top - c * COURSE > min(zs) + 1e-6:
        z1, z0 = top - c * COURSE, top - (c + 1) * COURSE
        for u, e, j, turn, f0, f1, tone in bonded(r0, r1, (ax, sd, int(round(at * 100)), int(round(r0 * 100)), c)):
            y0, y1, a, w = STONES[j]

            def uv(p, u=u, e=e, z0=z0, z1=z1, turn=turn, f0=f0, f1=f1, y0=y0, y1=y1, a=a, w=w):
                f = f0 + (f1 - f0) * (p[0] - u) / (e - u)
                return (a + (1 - f if turn else f) * (w - a)) / 2048 * 1.75, (1 - (y0 + (y1 - y0) * (z1 - p[1]) / (z1 - z0)) / 2048) * 1.75
            Q = clipped(list(P), u, e, z0, z1)
            if Q:
                V = np.array([(at, s * p[0], p[1]) if ax == 0 else (s * p[0], at, p[1]) for p in Q])
                b.raw(V, [np.array([[0, i, i + 1] for i in range(1, len(Q) - 1)])], mat, [uv(p) for p in Q], np.tile(n, (len(Q), 1)), tone, uvoff=False)
            if bend and u < max(us) <= e + 1e-6:              # its last stone goes round the edge
                rr, m = bend
                za, zb = max(z0, min(zs)), min(z1, max(zs))
                if zb > za + 1e-6:
                    p0 = np.array([at, s * max(us)] if ax == 0 else [s * max(us), at])
                    d = np.array([0, s] if ax == 0 else [s, 0]) * rr - n[:2] * rr
                    V = np.array([(*p0, za), (*(p0 + d), za), (*(p0 + d), zb), (*p0, zb)])
                    U = [uv((max(us) + q, z)) for q, z in ((0, za), (rr * 1.4, za), (rr * 1.4, zb), (0, zb))]
                    b.raw(V, np.array([[0, 1, 2, 3]]), mat, U, np.array([n, m, m, n]), tone, uvoff=False)
        c += 1


def masonry(b, x0, x1, y0, y1, z0, z1, mat, r=0.006):
    """Upright wall of old stones whose edges are worn round (r)."""
    for k, at, u0, u1, m in (((0, -1), x0, -y1, -y0, (0, -1, 0)), ((1, -1), y0, x0, x1, (1, 0, 0)), ((0, 1), x1, y0, y1, (0, 1, 0)), ((1, 1), y1, -x1, -x0, (-1, 0, 0))):
        P = [(u0 + r, z0), (u1 - r, z0), (u1 - r, z1), (u0 + r, z1)]
        coursed(b, k, at, P, z1, mat, (r, np.array(m, float)))
    P = np.array([(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)])
    b.quad(P, mat, P[:, :2], uvoff=False)


def abut(b, y, w, flush):
    """Mortar in the upright joint, seen from the street, between the end of a terrace wall at y and what stands w beside it: a ramp wall in the same plane
    (flush: the stones of the two go round the corner, only their coping has a joint) or the cheek of the stairs. Set back 3 to 5 mm like that of the other joints."""
    x, r, sg, top = L.X_SQ + L.WALL_IN, 0.006, math.copysign(1, w), L.WALLS[0][6]
    V = []
    for z in np.linspace(L.Z1 - 0.05, top - L.COPING - 0.0005, 60):
        t = 0.0040 + 0.0006 * math.sin(z * 23 + y) + 0.0004 * math.sin(z * 71 + 2 * y)                   # depth; the rounded edges close in with it
        V.append([(x + t, y - sg * (r - t - 0.0002), z), (x + t, y + w + (sg * (r - t - 0.0002) if flush else -sg * 0.0003), z)][::-int(sg)])
    if not flush:
        b.sheet(np.array(V)[:, ::-1], "bed_dry", np.array(V)[:, ::-1][..., 1:], uvoff=False)
        # the same towards the square, down to its slabs
        V = [[(2 * L.X_SQ + 0.24 - q[0], *q[1:]) for q in p] for p in V if p[0][2] > L.Z2 - 0.03]
        b.sheet(np.array(V), "bed_dry", np.array(V)[..., 1:], uvoff=False)
    if flush:                                                # and through the coping
        x, a, c, top = L.X_SQ + 0.0036, y + sg * 0.001 - 0.0018, y + sg * 0.001 + 0.0018, top - 0.0019         # between the stones, below their rounded edges
        b.quad([(x, c, top - L.COPING + 0.0029), (x, a, top - L.COPING + 0.0029), (x, a, top - 0.0036), (x, c, top - 0.0036)], "bed_dry", uvoff=False)
        b.quad([(x, a, top - 0.0036), (L.X_SQ + 0.24, a, top - 0.0036), (L.X_SQ + 0.24, c, top - 0.0036), (x, c, top - 0.0036)], "bed_dry", uvoff=False)
    else:                                                    # the coping of the cheek stands 1 mm beside that of the wall
        x, m = L.X_SQ + 0.0036, y + sg * 0.0005
        a, c = m - 0.0008, m + 0.0008
        b.quad([(x, m + 0.0004, top - L.COPING + 0.0015), (x, m - 0.0004, top - L.COPING + 0.0015), (x, m - 0.0004, top - 0.0025), (x, m + 0.0004, top - 0.0025)], "bed_dry", uvoff=False)
        b.quad([(x, a, top - 0.0025), (L.X_SQ + 0.24, a, top - 0.0025), (L.X_SQ + 0.24, c, top - 0.0025), (x, c, top - 0.0025)], "bed_dry", uvoff=False)


def walls(coll, old=False):
    """old: the plain walls of the scene before the stones got their faces. litter.py lays the leaves against those, so that they lie where they lay."""
    if not old:
        W = {w.name: w for w in oldwall.loops()}
        at, high = oldwall.strips(list(W.values()))
        with np.load(os.path.join(DER, "relief.npz")) as q:
            H = {k: q[k].astype(float) for k in q.files}
        B = {n: MB(sum(map(ord, n))) for n, *_ in L.WALLS}
        for n, twin in (("terrace_wall1", None), ("south_wall", None), ("terrace_wall2", "rampwall3"), ("terrace_wall3", "rampwall5")):
            oldwall.wall(lambda p, n=n, t=twin: B[t if t and p[0] > L.WALLS[1][2] else n], W[n], at, high, H)
    for n, x0, x1, y0, y1, z0, z1 in L.WALLS:
        b = MB(sum(map(ord, n))) if old else B[n]
        if old:
            g = L.WALL_IN
            masonry(b, x0 + g, x1 - g, y0 + 0.001, y1 - 0.001, z0, z1 - L.COPING, "wall_old")
        along = 1 if y1 - y0 > x1 - x0 else 0
        a, c = (y0, y1) if along else (x0, x1)
        k = max(1, int(round((c - a) / 1.15)))
        for i in range(k):
            p, q = a + (c - a) * i / k + 0.002, a + (c - a) * (i + 1) / k - 0.002
            t = float(b.r.uniform(-1, 1))
            box = (x0, x1, p, q) if along else (p, q, y0, y1)
            b.abox(*box, z1 - L.COPING + 0.0005, z1, "coping", r=0.005, tint=t)
        b.obj(n, coll)
    C = L.CHEEKS
    for j, (y0, y1) in enumerate(C["y"]):
        b = MB(30 + j)
        x0, xs, x1, z0, z1 = C["x0"], L.X_SQ, C["x1"], C["z0"], C["z1"]
        k, h = (z1 - z0) / (xs - x0), L.COPING
        a = math.atan(k)
        zc = lambda x: z0 + (x - x0) * k                      # noqa: E731
        if old:
            g = L.WALL_IN
            box = (x0 + g, x1 - g, y0 + g, y1 - g)
            poly = [(x0 + g, L.Z1 - 0.05), (x1 - g, L.Z1 - 0.05), (x1 - g, z1 - h), (xs, z1 - h), (x0 + g, zc(x0 + g) - h)]
            for y, sg in ((y0 + g, -1), (y1 - g, 1)):
                coursed(b, (1, sg), y, [(-sg * p[0], p[1]) for p in poly][::-sg], z1 - h, "wall_old")
            for xx, sg, zt in ((x0 + g, -1, zc(x0 + g) - h), (x1 - g, 1, z1 - h)):
                u = sorted((sg * (y0 + g), sg * (y1 - g)))
                coursed(b, (0, sg), xx, [(u[0], L.Z1 - 0.05), (u[1], L.Z1 - 0.05), (u[1], zt), (u[0], zt)], z1 - h, "wall_old")
        else:
            oldwall.wall(lambda p: b, W[f"stair_cheek{j}"], at, high, H)
        # coping: two sloping stones and a level one
        ln = (xs - x0) / math.cos(a)
        for i in range(2):
            m = (i + 0.5) / 2
            c = np.array([x0 + (xs - x0) * m, (y0 + y1) / 2, zc(x0 + (xs - x0) * m)]) + h / 2 * np.array([math.sin(a), 0, -math.cos(a)])
            b.box(c, (ln / 4 - 0.002, (y1 - y0) / 2, h / 2), "coping", r=0.005, R=ry(-a), tint=float(b.r.uniform(-1, 1)))
        b.abox(xs + h * math.sin(a) + 0.002, x1, y0, y1, z1 - h, z1, "coping", r=0.005, tint=0.3)
        b.obj(f"stair_cheek{j}", coll)
    for i, r in enumerate(L.rails()):
        b = MB(40 + i)
        P = [np.array(p, float) for p in r["line"]]
        Q = [P[0]]
        for p, q, s in zip(P[:-1], P[1:], P[2:] + [None]):     # rounded bends
            if s is None:
                Q.append(q)
            else:
                d1, d2 = bl.unit(p - q), bl.unit(s - q)
                w = 0.035
                Q += [q + d1 * w * (1 - t) ** 2 + d2 * w * t ** 2 for t in np.linspace(0, 1, 6)]
        b.tube(Q, L.RAIL_R, "inox", 20)
        for e, o in ((Q[0], Q[1]), (Q[-1], Q[-2])):
            d = bl.unit(e - o)
            Rm = np.stack([np.cross((0, 1, 0), d), (0, 1, 0), d], 1)
            b.rev([(L.RAIL_R, 0.0005), (L.RAIL_R * 0.92, 0.006), (L.RAIL_R * 0.6, 0.011), (0.0001, 0.013)], "inox", 20, c=e, R=Rm)
        for j, (x, y, za, zb) in enumerate(r["posts"]):
            a = -math.atan2(L.CHEEKS["z1"] - L.CHEEKS["z0"], L.X_SQ - L.CHEEKS["x0"]) if len(r["posts"]) == 3 and j == 0 else 0.0
            n = ry(a) @ np.array([0, 0, 1.0])                 # the first foot lies on the sloping coping, the post is cut to it
            b.tube([(x, y, za + 0.0006), (x, y, zb - 0.002 - L.RAIL_R * 0.8)], 0.018, "inox", 16, caps=False)
            V = b.V[-1]
            V[:17, 2] = za + 0.0060 / n[2] - (n[0] * (V[:17, 0] - x)) / n[2]
            b.rev([(0.0001, 0.0003), (0.0445, 0.0003), (0.045, 0.0008), (0.045, 0.004), (0.043, 0.006), (0.0185, 0.0061)], "inox", 24, c=(x, y, za), R=ry(a))
        b.obj(f"rail{i}", coll)


def drain(coll):
    """Channel in front of the building with a cast grating, 3 mm below the stones."""
    b = MB(50)
    x0, x1 = L.X_DRAIN
    z = L.Z2 - 0.003
    y = L.Y_S + 0.01
    while y < L.Y_N - 0.02:
        y1 = min(y + 0.5, L.Y_N - 0.01)
        for a, c in ((x0 + 0.004, x0 + 0.022), (x1 - 0.022, x1 - 0.004)):
            b.abox(a, c, y + 0.0015, y1 - 0.0015, z - 0.02, z, "cast_iron", r=0.0015)
        n = 20
        for i in range(n):
            c = y + (y1 - y) * (i + 0.5) / n
            b.abox(x0 + 0.0222, x1 - 0.0222, c - 0.0075, c + 0.0075, z - 0.018, z, "cast_iron", r=0.0015)
        y = y1 + 1e-9 if y1 < L.Y_N - 0.02 else 1e9
    ya, yb = L.Y_S + 0.004, L.Y_N - 0.004
    b.quad([(x0 + 0.001, ya, z - 0.12), (x1 - 0.001, ya, z - 0.12), (x1 - 0.001, yb, z - 0.12), (x0 + 0.001, yb, z - 0.12)], "pit")
    for x, s in ((x0 + 0.001, 1), (x1 - 0.001, -1)):
        q = [(x, ya, z - 0.12), (x, yb, z - 0.12), (x, yb, z), (x, ya, z)]
        b.quad(q if s < 0 else q[::-1], "pit")
    b.obj("drain", coll)


def earth(coll):
    """Dark soil under everything: what one sees through an open joint."""
    b = MB(51)
    b.quad([(-260, -260, -0.62), (260, -260, -0.62), (260, 260, -0.62), (-260, 260, -0.62)], "pit")
    b.obj("earth", coll)


oldwall.materials()


def build(coll):
    for f in (earth, street, kerbs, setts, paving, ends, steps, ramp, walls, drain):
        f(coll)
