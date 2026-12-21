"""Workshop stage for product shots: painted concrete floor, a wall with bench, shelves and tools out of focus, big soft lights. Middle at S."""
import math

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
    nn = n.normal(g["normal"], w, 0.25)
    n.bsdf(c, r, 0.0, n.bump(n.math("MULTIPLY", cut, -1.0), 0.003, 0.8, nn), Specular_IOR_Level=0.5)


bl.MATS["shop_concrete"] = _floor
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
    N.quad(0, x1 - x0, 0, h, 0, "shop_plaster")
    q = town.Face(b, (x1, y0, 0), (0, 1.0, 0))
    q.quad(0, x1 - x0, 0, h, 0, "shop_plaster")
    W = town.Face(b, (x0, y0, 0), (1.0, 0, 0))
    W.quad(0, y1 - y0, 0, h, 0, "shop_plaster")
    b.quad([(x0, y1, h), (x1, y1, h), (x1, y0, h), (x0, y0, h)], "ceiling")
    for F, w in ((E, y1 - y0), (N, x1 - x0), (q, x1 - x0)):
        F.box(0.012, w - 0.012, 0.0005, 0.12, 0.0005, 0.010, "skirting", r=0.002)
    b.obj("studio_shell", coll)

    def add(model, pick, x, y, yaw, z=0.0005, name=None, scale=1.0):
        m = bl.gltf(model)
        o = bl.join([m[k] for k in m if pick is None or k in pick], name or model)
        v, _ = bl.arrays(o.data)
        lo, hi = v.min(0), v.max(0)
        bl.move(o.data, bl.EYE, (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))
        o.location, o.rotation_euler, o.scale = (x, y, z), (0, 0, math.radians(yaw)), (scale,) * 3
        coll.objects.link(o)
        return o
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
