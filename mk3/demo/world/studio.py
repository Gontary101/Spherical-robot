"""Workshop stage for product shots: painted concrete floor, a wall with bench, shelves and tools out of focus, big soft lights. Middle at S."""
import math
import os

import bpy
import numpy as np

import bl
import town
from bl import MB, pbr, plain

S = (60.0, 0.0, 0.0)                                        # the robot stands here


def _floor(m):
    """Power-floated concrete: cloudy, sealed, tyre marks, saw cuts every 2.4 m."""
    n = bl.Nodes(m)
    f = bl.tex_files("acg/Concrete034_2K")
    g = bl.tex_files("ph/brushed_concrete_2k")
    v, w = n.uv(3.1), n.uv(2.3, 0.7)
    c = n.hsv(n.img(f["color"], v), s=0.5, v=0.44)
    c = n.mix(c, n.hsv(n.img(g["color"], w), s=0.35, v=2.3), 0.55, "OVERLAY")
    cloud = n.noise(0.65, detail=6, rough=0.6)
    c = n.mul(c, n.ramp(cloud, 0.3, 0.7, 0.78, 1.12))
    c = n.mix(c, (0.045, 0.040, 0.034), n.ramp(n.noise(2.7, detail=8, rough=0.72), 0.52, 0.80, 0.0, 0.5))
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    cut = None
    for k, o in ((0, 1.35), (1, 1.15)):
        d = n.math("ABSOLUTE", n.math("SUBTRACT", n.math("FRACT", n.math("DIVIDE", n.math("ADD", p.outputs[k], o + 48.0), 2.4)), 0.5))
        q = n.ramp(d, 0.0009, 0.0014, 1.0, 0.0)
        cut = q if cut is None else n.math("MAXIMUM", cut, q)
    c = n.mix(c, (0.012, 0.011, 0.010), n.math("MULTIPLY", cut, 0.9))
    r = n.math("ADD", n.ramp(n.img(g["rough"], w, True), 0.2, 0.9, 0.16, 0.42), n.ramp(cloud, 0.3, 0.7, 0.10, -0.04))
    # years of use (prep.shop): rubber, oil, scratches, paint; dust that the broom left
    uv = n.new("ShaderNodeCombineXYZ", {0: n.ramp(p.outputs[0], S[0] - 5.0, S[0] + 4.6), 1: n.ramp(p.outputs[1], -5.0, 5.0)})
    use = n.new("ShaderNodeSeparateColor", {0: n.img(os.path.join(bl.ASSETS, "derived", "shop.png"), uv.outputs[0], True, "EXTEND")})
    dark = n.ramp(use.outputs[0], 0.25, 0.85)
    c = n.mix(c, (0.020, 0.019, 0.018), n.math("MULTIPLY", dark, 0.85))
    c = n.mix(c, (0.42, 0.41, 0.39), n.math("MULTIPLY", use.outputs[1], 0.75))
    c = n.mix(c, (0.55, 0.56, 0.54), n.math("GREATER_THAN", use.outputs[2], 0.5))
    pits = n.ramp(n.noise(140.0, detail=3, rough=0.6), 0.66, 0.72)
    c = n.mix(c, (0.03, 0.028, 0.025), n.math("MULTIPLY", pits, 0.6))
    r = n.math("ADD", r, n.math("MULTIPLY", use.outputs[1], 0.3))
    grain = n.noise(420.0, detail=2)
    c = n.mul(c, n.ramp(grain, 0.25, 0.75, 0.88, 1.12))
    nn = n.bump(n.math("SUBTRACT", n.math("MULTIPLY", grain, 0.25), pits), 0.0004, 0.7, n.normal(g["normal"], w, 0.25))
    n.bsdf(c, r, 0.0, n.bump(n.math("MULTIPLY", cut, -1.0), 0.003, 0.8, nn), Specular_IOR_Level=0.5)


def _dado(m):
    """Workshop wall: white emulsion, up to 1.25 m grey-green gloss paint, knocked and rubbed where trolleys and boxes touch it, dusty at the foot."""
    n = bl.Nodes(m)
    f = bl.tex_files("ph/plastered_wall_2k")
    v = n.uv(2.4)
    z = n.new("ShaderNodeSeparateXYZ", {0: n.pos()}).outputs[2]
    lum = n.math("MULTIPLY", n.new("ShaderNodeRGBToBW", {0: n.img(f["color"], v)}), 1.0)
    white = n.hsv(n.img(f["color"], v), s=0.25, v=0.80)
    paint = n.mix((0.155, 0.190, 0.168), (0.185, 0.225, 0.198), n.ramp(n.noise(0.7, detail=4), 0.35, 0.65))
    paint = n.mul(paint, n.ramp(lum, 0.3, 0.8, 0.85, 1.10))
    edge = n.math("ADD", z, n.ramp(n.noise(28, detail=4), 0.3, 0.7, -0.003, 0.003))
    low = n.ramp(edge, 1.249, 1.251, 1.0, 0.0)
    line = n.math("MULTIPLY", low, n.ramp(edge, 1.225, 1.227))
    c = n.mix(white, paint, low)
    c = n.mix(c, (0.050, 0.075, 0.065), line)
    # knocks: paint gone down to the plaster, most of them between 0.1 and 0.9 m; long rubs along the wall
    band = n.math("MULTIPLY", n.ramp(z, 0.05, 0.30), n.ramp(z, 1.0, 0.55))
    chip = n.math("MULTIPLY", n.ramp(n.math("ADD", n.noise(9.0, detail=9, rough=0.74), n.math("MULTIPLY", band, 0.07)), 0.695, 0.705), low)
    c = n.mix(c, (0.46, 0.43, 0.38), chip)
    q = n.new("ShaderNodeVectorMath", {0: n.pos(), 1: (0.8, 0.8, 26.0)}, operation="MULTIPLY").outputs[0]
    rub = n.math("MULTIPLY", n.ramp(n.noise(1.6, q, 6, 0.7), 0.60, 0.72), n.math("MULTIPLY", band, 0.75))
    c = n.mix(c, (0.030, 0.029, 0.027), n.math("MULTIPLY", rub, 0.8))
    dust = n.math("MULTIPLY", n.ramp(z, 0.24, 0.0), n.ramp(n.noise(3.0, detail=6, rough=0.7), 0.3, 0.7, 0.35, 0.9))
    c = n.mix(c, (0.085, 0.076, 0.064), dust)
    r = n.math("ADD", n.math("MULTIPLY_ADD", low, -0.42, 0.85), n.math("ADD", n.math("MULTIPLY", chip, 0.4), n.math("MULTIPLY", dust, 0.3)))
    nn = n.bump(n.math("ADD", n.math("MULTIPLY", chip, -1.0), n.math("MULTIPLY", line, 0.0)), 0.0006, 0.8, n.normal(f["normal"], v, 0.6))
    n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=0.5)


bl.MATS["shop_concrete"] = _floor
bl.MATS["shop_dado"] = _dado
plain("shop_cove", (0.055, 0.058, 0.056), 0.45, noise=0.25, scale=9, bump=0.0004, bscale=160, wear=(0.20, 0.19, 0.17))
plain("socket_dark", (0.012, 0.012, 0.012), 0.5)
plain("trunking", (0.52, 0.51, 0.47), 0.42, noise=0.15, scale=12, wear=(0.30, 0.28, 0.24))
pbr("shop_brick", "ph/white_sandstone_bricks_03_2k", 1.7, val=0.95, sat=0.18, macro=0.06, nstr=0.8, dirt=0.15)
pbr("shop_plaster", "ph/plastered_wall_2k", 2.4, val=0.78, sat=0.25, macro=0.05, nstr=0.6, dirt=0.15)
pbr("bench_top", "acg/Planks012_1K", 1.4, val=0.72, sat=0.8, macro=0.08, dirt=0.35)
plain("line_yellow", (0.62, 0.42, 0.035), 0.55, noise=0.14, scale=14, wear=(0.20, 0.19, 0.17))
bl.glow("soft_glow", (1.0, 0.97, 0.92), 3.2)


def build(coll):
    x0, x1, y0, y1, h = S[0] - 5.0, S[0] + 4.6, -5.0, 5.0, 4.2
    b = MB(700)
    p = np.array([(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)], float)
    b.quad(p, "shop_concrete", p[:, :2], uvoff=False)
    b.obj("studio_floor", coll)
    b = MB(701)                                              # worn floor marking behind the stage
    b.quad([(S[0] + 2.35, y0 + 0.4, 0.0004), (S[0] + 2.42, y0 + 0.4, 0.0004), (S[0] + 2.42, y1 - 0.4, 0.0004), (S[0] + 2.35, y1 - 0.4, 0.0004)], "line_yellow")
    b.obj("studio_line", coll)
    b = MB(702)
    E = town.Face(b, (x1, y1, 0), (-1.0, 0, 0))
    E.quad(0, y1 - y0, 0, h, 0, "shop_brick")
    N = town.Face(b, (x0, y1, 0), (0, -1.0, 0))
    N.quad(0, x1 - x0, 0, h, 0, "shop_dado")
    q = town.Face(b, (x1, y0, 0), (0, 1.0, 0))
    q.quad(0, x1 - x0, 0, h, 0, "shop_dado")
    W = town.Face(b, (x0, y0, 0), (1.0, 0, 0))
    W.quad(0, y1 - y0, 0, h, 0, "shop_dado")
    b.quad([(x0, y1, h), (x1, y1, h), (x1, y0, h), (x0, y0, h)], "ceiling")
    for F, w in ((E, y1 - y0), (N, x1 - x0), (q, x1 - x0)):
        F.box(0.012, w - 0.012, 0.0005, 0.10, 0.0005, 0.010, "shop_cove", r=0.003)
    W.box(0.012, y1 - y0 - 0.012, 0.0005, 0.10, 0.0005, 0.010, "shop_cove", r=0.003)
    # cable trunking along the wall with sockets, one pipe down in the corner
    for F, a, w in ((N, 1.0, x1 - x0 - 0.02), (W, 0.02, 6.6)):
        F.box(a, w, 0.62, 0.68, 0.0003, 0.040, "trunking", r=0.002)
        for u in np.arange(a + 0.9, w - 0.4, 2.1):
            F.box(u, u + 0.16, 0.605, 0.695, 0.0405, 0.052, "trunking", r=0.004)
            for q_ in (0.04, 0.12):
                F.box(u + q_ - 0.021, u + q_ + 0.021, 0.629, 0.671, 0.0523, 0.0535, "socket_dark", r=0.0005)
    F = N
    F.box(x1 - x0 - 0.10, x1 - x0 - 0.06, 0.685, h - 0.01, 0.0003, 0.030, "trunking", r=0.003)
    b.obj("studio_shell", coll)

    def add(model, pick, x, y, yaw, z=0.0005, name=None, scale=1.0):
        m = bl.gltf(model)
        o = bl.join([m[k] for k in m if pick is None or k in pick], name or model)
        v, _ = bl.arrays(o.data)
        lo, hi = v.min(0), v.max(0)
        bl.move(o.data, bl.EYE, (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))
        o.rotation_mode = "XYZ"                               # the reader of glTF sets quaternions
        o.location, o.rotation_euler, o.scale = (x, y, z), (0, 0, math.radians(yaw)), (scale,) * 3
        coll.objects.link(o)
        return o

    def lean(model, wall, at, deg, yaw=0.0):
        """Something put against a wall ("n": y = y1, "w": x = x0), tilted by deg: it stands on the floor and touches the wall with its top."""
        import mathutils
        o = add(model, None, 0.0, 0.0, 0.0)
        out = {"n": 0.0, "w": math.pi / 2}[wall]              # own +y towards the wall
        R = mathutils.Matrix.Rotation(out, 3, "Z") @ mathutils.Matrix.Rotation(math.radians(-deg), 3, "X") @ mathutils.Matrix.Rotation(math.radians(yaw), 3, "Z")
        v = bl.arrays(o.data)[0] @ np.array(R).T
        lo, hi = v.min(0), v.max(0)
        o.rotation_euler = R.to_euler()
        c = (lo + hi) / 2
        o.location = (at - c[0], y1 - 0.0012 - hi[1], 0.0005 - lo[2]) if wall == "n" else (x0 + 0.0012 - lo[0], at - c[1], 0.0005 - lo[2])
        top = v[hi[1] - v[:, 1] < 0.004] if wall == "n" else v[v[:, 0] - lo[0] < 0.004]
        print("  leaning %s: size %s, touches the wall at %.2f m" % (model, (hi - lo).round(2), top[:, 2].max() - lo[2]))
        return o
    lean("hand_truck", "n", S[0] - 2.35, 9.0)
    lean("plastic_broom", "n", S[0] - 3.55, 7.0)
    lean("old_tyre", "w", 4.1, 12.0)
    add("metal_toolbox", None, S[0] - 1.05, y1 - 0.42, 8)
    add("oil_tin", None, S[0] - 1.62, y1 - 0.30, -20)
    X = x1 - 0.02
    # work bench along the wall
    b = MB(703)
    bx0, bx1, by0, by1, zt = X - 0.76, X - 0.02, -1.6, 1.3, 0.90
    b.abox(bx0, bx1, by0, by1, zt - 0.05, zt, "bench_top", r=0.004, grain=1)
    for x in (bx0 + 0.05, bx1 - 0.05):
        for y in (by0 + 0.08, (by0 + by1) / 2, by1 - 0.08):
            b.abox(x - 0.03, x + 0.03, y - 0.03, y + 0.03, 0.0005, zt - 0.0505, "steel_paint", r=0.003)
    b.abox(bx0 + 0.0205, bx1 - 0.0205, by0 + 0.12, by1 - 0.12, 0.20, 0.22, "bench_top", r=0.003, grain=1)
    b.obj("work_bench", coll)
    add("drill_press_01", None, X - 0.42, 0.95, 90, zt + 0.0005)
    add("metal_tool_chest", None, X - 0.36, -0.95, -90, zt + 0.0005)
    add("desk_lamp_arm_01", None, X - 0.30, 0.25, 160, zt + 0.0005, "bench_lamp")
    add("steel_frame_shelves_03", None, X - 0.42, 3.1, -90)
    add("worn_metal_rack", None, X - 0.36, -3.2, -90)
    add("tool_cart", None, S[0] + 2.75, -3.05, 24)
    add("metal_stool_02", None, X - 1.25, 0.35, 15)
    add("industrial_storage_cart", None, S[0] + 0.4, y1 - 0.75, 3)
    U = {n: bpy.data.meshes.get("unit_" + n) for n in ("carton", "parcel", "cone", "crate")}
    for n, k, x, y, z, a in (("s_carton0", "carton", X - 0.35, -4.4, 0.0005, 80), ("s_carton1", "carton", X - 0.38, -4.38, 0.3412, 95), ("s_parcel0", "parcel", X - 1.0, -4.55, 0.0005, 10), ("s_cone0", "cone", S[0] + 3.0, 2.55, 0.0003, 0), ("s_crate0", "crate", S[0] + 3.4, 4.45, 0.0005, 5)):
        if U[k] is None:
            import units
            U.update(units.build_all([k]))
        o = bpy.data.objects.new(n, U[k])
        o.location, o.rotation_euler = (x, y, z), (0, 0, math.radians(a))
        coll.objects.link(o)
    # lights: large soft box above, strip from the back left, warm lamps along the wall
    def area(name, loc, at, sx, sy, power, col):
        import mathutils
        a = bpy.data.lights.new(name, "AREA")
        a.shape, a.size, a.size_y, a.energy, a.color = "RECTANGLE", sx, sy, power, col
        o = bpy.data.objects.new(name, a)
        o.location = loc
        o.rotation_euler = (mathutils.Vector(at) - mathutils.Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        coll.objects.link(o)
        o.visible_camera = False
        return o
    area("studio_key", (S[0] - 2.6, 2.6, 3.4), (S[0], 0, 0.3), 2.0, 1.4, 260, (1.0, 0.95, 0.88))
    area("studio_top", (S[0] + 0.2, -0.3, 4.05), (S[0] + 0.2, -0.3, 0), 3.2, 2.2, 150, (0.94, 0.97, 1.0))
    area("studio_rim", (S[0] + 2.6, -3.4, 2.6), (S[0], 0, 0.4), 0.5, 2.0, 170, (0.86, 0.93, 1.0))
    area("studio_wall", (X - 1.6, 0.0, 3.9), (X - 0.2, 0.0, 0.9), 0.3, 7.0, 120, (1.0, 0.78, 0.55))
