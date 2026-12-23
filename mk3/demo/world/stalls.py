"""
Market stalls in the lane (quarter.solids(): stall1 fruit, stall2 vegetables, stall3 flowers) and the building site in the passage.
Everything lower than 1.2 m stands inside the boxes of the physics; only the awnings reach over the lane, above everyone's head.

    <bpy python> stalls.py --fruit      fruit as reduced meshes: out/fruit.npz
    python3 stalls_settle.py            pours them into the crates (MuJoCo), tips the stones on their heap: stalls.json (in the repository)
    build(coll)                         called by build_scene after terrain and town_quarter

A stall is made in its own frame: u to the right for the customer, v from the front to the back, z as in the world.
"""
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Quaternion, Vector
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bl  # noqa: E402
import layout as L  # noqa: E402
import quarter as Q  # noqa: E402
from bl import MATS, MB, Nodes, pbr, plain, rx, ry, rz, unit  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
FRUIT, POSES = os.path.join(HERE, "out", "fruit.npz"), os.path.join(HERE, "stalls.json")
CRATE = (0.46, 0.32, 0.125)                                   # outside: length, depth, height
WALL = (0.018, 0.012, 0.0085)                                 # from outside to the goods: ends, sides, floor
SIZES = (0.92, 0.97, 1.02, 1.07)

# kind: (scan, scale, colour of the mesh: hue, saturation, value, spread of brightness, spread of hue)
KINDS = dict(apple=("food_apple_01", 0.82, 0.5, 1.0, 1.0, 0.12, 0.012), boskoop=("food_apple_01", 0.92, 0.535, 0.80, 0.86, 0.16, 0.02), pear=("food_pears_asian_01", 1.30, 0.5, 0.95, 0.95, 0.14, 0.015),
             lemon=("lemon", 0.84, 0.507, 1.18, 1.32, 0.08, 0.006), lime=("food_lime_01", 0.84, 0.5, 1.0, 1.0, 0.14, 0.012), kiwi=("food_kiwi_01", 0.80, 0.5, 1.0, 1.0, 0.10, 0.008),
             pomegranate=("food_pomegranate_01", 0.84, 0.5, 1.0, 1.0, 0.14, 0.014), avocado=("food_avocado_01", 0.72, 0.5, 1.0, 1.0, 0.18, 0.015), onion=("yellow_onion", 0.95, 0.5, 1.0, 1.0, 0.12, 0.010),
             potato=("sweet_potato", 0.92, 0.545, 0.62, 1.35, 0.14, 0.012), sweet=("sweet_potato", 1.55, 0.5, 1.0, 1.0, 0.14, 0.012), pepper=(None, 1.0, 0.5, 1.0, 1.0, 0.0, 0.0),
             pumpkin=(None, 1.0, 0.5, 1.0, 1.0, 0.0, 0.0))
# crates per stall, seen by the customer from the left; row 0 in front, row 1 raised behind; (kind, number of the price board)
GOODS = dict(stall1=((("pear", 1), ("lemon", 2), ("apple", 0)), (("kiwi", 3), ("lime", 4), ("pomegranate", 5), ("boskoop", 6))),
             stall2=((("avocado", 11), ("onion", 8), ("pepper", 12)), (("potato", 9), ("sweet", 10), ("onion", 8), ("potato", 9))))


# ------------------------------------------------------------------ materials
def _fruit(m, src, h, s, v, dv, dh):
    """The scan's own shader, every fruit a little different; dull in the lane's dust, no water: they lie under the awning."""
    import props
    n = props.Refit(m)
    t = n.attr("tint")
    c = n.hsv(n.take("Base Color"), h=n.math("MULTIPLY_ADD", t, dh, h), s=s, v=n.math("MULTIPLY_ADD", t, dv, v))
    n.give(Base_Color=c)


def _pepper(m):
    n = Nodes(m)
    t = n.attr("tint")                                        # < 0 red, > 0 yellow; the stalk has its own material
    p = n.objpos()
    c = n.mix((0.40, 0.012, 0.008), (0.66, 0.29, 0.010), n.math("GREATER_THAN", t, 0.0))
    c = n.hsv(c, h=n.math("MULTIPLY_ADD", t, 0.012, 0.5), v=n.ramp(n.noise(9, p, 4), 0.3, 0.7, 0.75, 1.15))
    c = n.mix(c, (0.10, 0.13, 0.015), n.ramp(n.noise(5.5, p, 3), 0.66, 0.76, 0.0, 0.7))
    n.bsdf(c, n.ramp(n.noise(22, p, 4), 0.3, 0.7, 0.16, 0.30), 0.0, n.bump(n.noise(60, p, 3), 0.0004, 0.5), Subsurface_Weight=0.12, Subsurface_Radius=(0.012, 0.003, 0.001), Subsurface_Scale=0.6)


def _pumpkin(m):
    """Hokkaido: orange, paler in the ribs' grooves, corky flecks, dull."""
    n = Nodes(m)
    p = n.objpos()
    s = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
    rib = n.math("ABSOLUTE", n.math("SUBTRACT", n.math("FRACT", s.outputs[0]), 0.5))
    c = n.mix((0.62, 0.140, 0.012), (0.70, 0.27, 0.045), n.ramp(n.math("ADD", rib, n.ramp(n.noise(28, p, 4), 0.3, 0.7, -0.1, 0.1)), 0.36, 0.50, 0.0, 0.65))
    c = n.hsv(c, h=n.math("MULTIPLY_ADD", n.attr("tint"), 0.010, 0.498), v=n.math("MULTIPLY", n.ramp(n.noise(7, p, 6, 0.65), 0.3, 0.7, 0.74, 1.12), n.math("MULTIPLY_ADD", n.attr("tint"), 0.10, 1.0)))
    k = n.ramp(n.noise(75, p, 6, 0.7), 0.64, 0.68)
    place = n.new("ShaderNodeVectorMath", {0: p, 1: n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", n.attr("tint"), 3.7), 1: n.math("MULTIPLY", n.attr("tint"), -1.9), 2: 0.0}).outputs[0]}).outputs[0]     # no two alike
    line = n.math("ABSOLUTE", n.math("SUBTRACT", n.noise(13, place, 5, 0.62), 0.5))                       # scars of twigs and stones, healed to cork
    line = n.math("MULTIPLY", n.ramp(line, 0.012, 0.005), n.ramp(n.noise(6.5, place, 2), 0.56, 0.62))
    patch = n.ramp(n.noise(4.6, place, 7, 0.70), 0.655, 0.685)                                           # where it lay on the field: pale, rough, earth in it
    k = n.math("MAXIMUM", k, n.math("MAXIMUM", line, n.math("MULTIPLY", patch, n.ramp(n.noise(60, p, 5, 0.7), 0.3, 0.7, 0.5, 1.0))))
    c = n.mix(c, n.mix((0.52, 0.39, 0.22), (0.30, 0.22, 0.13), n.ramp(n.noise(33, p, 5, 0.7), 0.4, 0.7)), n.math("MULTIPLY", k, 0.80))
    c = n.mix(c, (0.21, 0.155, 0.10), n.ramp(n.noise(17, place, 7, 0.72), 0.58, 0.80, 0.0, 0.45))         # dust and dried earth
    n.bsdf(c, n.ramp(k, 0, 1, 0.42, 0.8), 0.0, n.bump(n.math("ADD", n.noise(45, p, 4), k), 0.0008, 0.7), Specular_IOR_Level=0.4)


def _canvas(a, b, band):
    """Awning cloth in stripes across u (a and b, band metres wide): bleached, tide marks above the hem, dust on the folds; light comes through."""
    def build(m):
        n = Nodes(m)
        q = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
        u, v, p = q.outputs[0], q.outputs[1], n.pos()
        k = n.math("GREATER_THAN", n.math("FRACT", n.math("DIVIDE", u, 2 * band)), 0.5)
        c = n.mix(a, b, k)
        run = n.noise(1.0, n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", u, 11.0), 1: n.math("MULTIPLY", v, 1.6)}).outputs[0], 6, 0.65)
        g = n.noise(2.1, p, 7, 0.66)
        c = n.mix(c, (0.44, 0.41, 0.35), n.ramp(g, 0.3, 0.75, 0.04, 0.26))
        c = n.mix(c, n.mix(c, (0.46, 0.43, 0.34), 1.0, "MULTIPLY"), n.ramp(run, 0.48, 0.76, 0.05, 0.55))
        c = n.mix(c, n.mix(c, (0.40, 0.42, 0.30), 1.0, "MULTIPLY"), n.ramp(n.math("ADD", v, n.ramp(g, 0.3, 0.7, -0.09, 0.09)), 0.14, 0.02, 0.0, 0.6))
        w = n.new("ShaderNodeTexWave", {"Vector": n.uv(1.0), "Scale": 380.0}, bands_direction="DIAGONAL")
        c, r, nn, sp = n.rain(c, 0.86, n.bump(w.outputs[1], 0.0003, 0.4), porous=0.6, spec=0.3)
        d = n.bsdf(c, r, 0.0, nn, link=False, Specular_IOR_Level=sp)
        t = n.new("ShaderNodeBsdfTranslucent", {"Color": n.hsv(c, s=1.15, v=0.9)})
        n.surface(n.new("ShaderNodeMixShader", {0: 0.30, 1: d, 2: t}))
    return build


def _cloth(col, check=None):
    """Table cloth, washed often; check: second colour of a woven check of 50 mm."""
    def build(m):
        n = Nodes(m)
        p = n.pos()
        c = (*col, 1.0)
        if check:
            q = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
            a, b = (n.math("GREATER_THAN", n.math("FRACT", n.math("DIVIDE", q.outputs[i], 0.10)), 0.5) for i in (0, 1))
            c = n.mix(c, check, n.math("MULTIPLY", n.math("ADD", a, b), 0.5))
        c = n.hsv(c, s=0.92, v=n.ramp(n.noise(3.4, p, 6, 0.65), 0.3, 0.7, 0.80, 1.08))
        z = n.noise(8.0, p, 7, 0.7)
        c = n.mix(c, n.mix(c, (0.52, 0.47, 0.40), 1.0, "MULTIPLY"), n.ramp(z, 0.60, 0.74, 0.0, 0.5))
        w = n.new("ShaderNodeTexWave", {"Vector": n.uv(1.0), "Scale": 420.0}, bands_direction="DIAGONAL")
        n.bsdf(c, 0.92, 0.0, n.bump(n.math("ADD", w.outputs[1], n.math("MULTIPLY", n.noise(16, p, 4), 6.0)), 0.0004, 0.6), Specular_IOR_Level=0.2, Sheen_Weight=0.25, Sheen_Roughness=0.5)
    return build


def _barrier(m):
    """Red and white fields of a barrier board (0.25 m, u along the board), retroreflecting film: scratched, splashed from below."""
    n = Nodes(m)
    q = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
    p = n.pos()
    k = n.math("GREATER_THAN", n.math("FRACT", n.math("DIVIDE", q.outputs[0], 0.4444)), 0.5)
    c = n.mix((0.50, 0.020, 0.014), (0.62, 0.62, 0.59), k)
    c = n.hsv(c, s=0.92, v=n.ramp(n.noise(4, p, 6, 0.65), 0.3, 0.7, 0.80, 1.05))
    import props
    s = props.scratches(n, p, 2.2, 0.02)
    c = n.mix(c, (0.40, 0.39, 0.37), n.math("MULTIPLY", s, 0.6))
    d = n.ramp(n.math("ADD", n.noise(9, p, 8, 0.72), n.ramp(q.outputs[1], 0.0, 0.25, 0.10, -0.06)), 0.52, 0.72, 0.0, 0.75)
    c = n.mix(c, (0.16, 0.135, 0.105), d)
    h = n.new("ShaderNodeTexVoronoi", {"Vector": n.uv(1.0), "Scale": 260.0}, feature="DISTANCE_TO_EDGE")
    n.bsdf(c, n.ramp(d, 0, 0.7, 0.30, 0.8), 0.0, n.bump(n.ramp(h.outputs[0], 0.0, 0.08), 0.0001, 0.35), Specular_IOR_Level=0.5)


MATS["pepper"], MATS["pumpkin"], MATS["barrier"] = _pepper, _pumpkin, _barrier
MATS["stall_green"], MATS["stall_cream"], MATS["stall_blue"] = _canvas((0.050, 0.135, 0.075), (0.60, 0.56, 0.45), 0.16), _canvas((0.58, 0.53, 0.42), (0.56, 0.51, 0.405), 0.4), _canvas((0.085, 0.150, 0.235), (0.62, 0.60, 0.54), 0.16)
MATS["cloth_green"], MATS["cloth_check"], MATS["cloth_grey"] = _cloth((0.030, 0.085, 0.048)), _cloth((0.50, 0.46, 0.38), (0.24, 0.035, 0.030)), _cloth((0.19, 0.20, 0.17))
pbr("crate_wood", "ph/oak_veneer_01_2k", 0.62, val=1.28, sat=0.52, macro=0.0, tintk=0.16, nstr=1.0, spec=0.25, tone=(1.0, 0.92, 0.78))
pbr("trestle", "ph/old_planks_02_2k", 1.3, val=0.85, sat=0.55, macro=0.08, tintk=0.12, nstr=0.8, spec=0.25)
plain("stalk", (0.105, 0.110, 0.035), 0.75, noise=0.2, scale=60)
plain("cork_stalk", (0.33, 0.255, 0.145), 0.9, noise=0.2, scale=70, bump=0.0008, bscale=160)
plain("staple", (0.30, 0.29, 0.27), 0.45, 0.8, noise=0.15, scale=60)
plain("kraft", (0.335, 0.215, 0.120), 0.82, noise=0.10, scale=30, bump=0.0004, bscale=60, tintk=0.10)
plain("scale_body", (0.50, 0.50, 0.475), 0.42, noise=0.10, scale=14, wear=(0.36, 0.34, 0.30))
plain("foot_rubber", (0.052, 0.050, 0.047), 0.86, noise=0.12, scale=25, bump=0.0014, bscale=140, wear=(0.13, 0.115, 0.095))
plain("post_white", (0.52, 0.52, 0.50), 0.5, noise=0.14, scale=9, wear=(0.33, 0.31, 0.28))
plain("lamp_yellow", (0.62, 0.34, 0.012), 0.45, noise=0.12, scale=12, wear=(0.38, 0.24, 0.06))
bl.glow("lamp_lens", (1.0, 0.42, 0.03), 7.0)
pbr("sett_loose", "acg/Granite002B_2K", 0.33, val=0.70, sat=0.7, macro=0.05, tintk=0.22, nstr=1.0, spec=0.35)
plain("sand", (0.345, 0.255, 0.155), 0.95, noise=0.25, scale=9, bump=0.0022, bscale=420, Specular_IOR_Level=0.15)
plain("bucket", (0.016, 0.017, 0.018), 0.42, noise=0.14, scale=18, wear=(0.065, 0.062, 0.056))
plain("petal_yellow", (0.70, 0.36, 0.015), 0.6, tintk=0.22)
plain("petal_mix", (0.42, 0.075, 0.24), 0.6, tintk=0.30)
plain("petal_white", (0.68, 0.66, 0.58), 0.6, tintk=0.12)
plain("petal_red", (0.38, 0.030, 0.022), 0.6, tintk=0.30)
plain("flower_eye", (0.060, 0.034, 0.014), 0.9, tintk=0.3)
plain("leaf_cut", (0.040, 0.085, 0.022), 0.5, tintk=0.35)
plain("heath_twig", (0.10, 0.060, 0.035), 0.8, tintk=0.3)
plain("heath_bell", (0.33, 0.085, 0.20), 0.75, tintk=0.35)


# ------------------------------------------------------------------ fruit
def _pepper_mesh(n):
    """Four lobes, dented at the stalk; about 85 mm."""
    a, t = np.linspace(0, 2 * math.pi, 25), np.linspace(0, 1, 19)
    A, T = np.meshgrid(a, t)
    lobe = 0.5 + 0.5 * np.cos(4 * A + 0.5 * np.sin(A))
    r = (0.0395 * np.sin(math.pi * np.clip(T * 0.94 + 0.03, 0, 1)) ** 0.55) * (0.87 + 0.13 * lobe) * (1.06 - 0.22 * T)
    r[0], r[-1] = 0.0004, 0.0004
    z = 0.043 - 0.088 * T - 0.016 * np.exp(-(T / 0.10) ** 2) + 0.010 * np.exp(-((1 - T) / 0.08) ** 2)
    b = MB(5)
    b.sheet(np.stack([r * np.cos(A), r * np.sin(A), z], -1), "pepper", flip=True, uvoff=False)
    b.tube([(0, 0, 0.024), (0.002, 0, 0.036), (0.006, 0.002, 0.050)], [0.008, 0.0045, 0.0055], "stalk", 7)
    return b


def _pumpkin_mesh(n):
    """Hokkaido of 150 mm with ten flat ribs; u of the texture counts the ribs."""
    k = 10
    a, t = np.linspace(0, 2 * math.pi, 8 * k + 1), np.linspace(0, 1, 23)
    A, T = np.meshgrid(a, t)
    f = 0.945 + 0.055 * np.abs(np.sin(k * A / 2)) ** 0.7
    r = 0.075 * np.sin(math.pi * np.clip(T * 0.97 + 0.015, 0, 1)) ** 0.72 * f
    r[0], r[-1] = 0.0005, 0.0005
    z = 0.060 * np.cos(math.pi * T) - 0.016 * np.exp(-(T / 0.10) ** 2) + 0.010 * np.exp(-((1 - T) / 0.10) ** 2) + 0.012 * (1 - T) ** 3
    b = MB(6)
    b.sheet(np.stack([r * np.cos(A), r * np.sin(A), z], -1), "pumpkin", np.stack([A / (2 * math.pi) * k + 0.5, T], -1), flip=True, uvoff=False)
    b.tube([(0, 0, 0.046), (0.002, 0, 0.066), (0.007, 0.003, 0.082), (0.014, 0.004, 0.090)], [0.013, 0.0080, 0.0068, 0.0085], "cork_stalk", 8)
    return b


def _reduced(o, tris):
    """Vertices split along the seams of the texture joined again, then collapsed to `tris` triangles; (v, loops, uv per loop, normal per loop)."""
    import bmesh
    b = bmesh.new()
    b.from_mesh(o.data)
    bmesh.ops.remove_doubles(b, verts=b.verts, dist=2e-5)
    me = bpy.data.meshes.new("red")
    b.to_mesh(me)
    b.free()
    q = bpy.data.objects.new("red", me)
    bpy.context.scene.collection.objects.link(q)
    d = q.modifiers.new("d", "DECIMATE")
    d.ratio = min(1.0, tris / max(1, len(me.polygons)))
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    e = bpy.data.meshes.new_from_object(q.evaluated_get(dg))
    e.polygons.foreach_set("use_smooth", np.ones(len(e.polygons), bool))
    v, t = bl.arrays(e)
    li = np.empty(len(e.loop_triangles) * 3, np.int32)
    e.loop_triangles.foreach_get("loops", li)
    uv = np.empty(len(e.loops) * 2, np.float32)
    e.uv_layers[0].data.foreach_get("uv", uv)
    nn = np.empty(len(e.vertices) * 3, np.float32)
    e.vertices.foreach_get("normal", nn)
    bpy.data.objects.remove(q)
    return v.astype(float), t, uv.reshape(-1, 2)[li].astype(float), nn.reshape(-1, 3).astype(float)


_SCAN = {}


def scans(name):
    """Parts of a scan, unlinked. The names stand here in full, because assets.py reads them from this file."""
    if name not in _SCAN:
        f = dict(food_apple_01=lambda: bl.gltf("food_apple_01"), food_pears_asian_01=lambda: bl.gltf("food_pears_asian_01"), lemon=lambda: bl.gltf("lemon"), food_lime_01=lambda: bl.gltf("food_lime_01"),
                 food_kiwi_01=lambda: bl.gltf("food_kiwi_01"), food_pomegranate_01=lambda: bl.gltf("food_pomegranate_01"), food_avocado_01=lambda: bl.gltf("food_avocado_01"),
                 yellow_onion=lambda: bl.gltf("yellow_onion"), sweet_potato=lambda: bl.gltf("sweet_potato"), bananas=lambda: bl.gltf("bananas"))[name]
        _SCAN[name] = [o for _, o in sorted(f().items())]
    return _SCAN[name]


def fruit(kind, tris):
    """[variants], each a list of parts (v, faces, uv per corner, normal per vertex, material); origin in the middle, natural size."""
    src, k = KINDS[kind][:2]
    if src is None:
        b = (_pepper_mesh if kind == "pepper" else _pumpkin_mesh)(tris)
        return [[(v, f, None, None, b) for v, f in [(np.concatenate(b.V), None)]]]
    name = "fruit_" + kind
    out = []
    for o in scans(src):
        if name not in bpy.data.materials:
            m = o.data.materials[0].copy()
            m.name = name
            _fruit(m, *([src] + list(KINDS[kind][2:])))
        v, t, uv, nn = _reduced(o, tris)
        v = (v - (v.max(0) + v.min(0)) / 2) * k
        out.append([(v, t, uv, nn, name)])
    return out


def add_fruit(b, parts, R, c, s, tint):
    for v, t, uv, nn, m in parts:
        if t is None:                                         # own model
            q = MB(0)
            q.merge(m, c=(0, 0, 0))
            q.V = [w * s for w in q.V]
            q.T = [np.full(len(w), tint) for w in q.V]
            b.merge(q, R, c)
            continue
        P, N = (v * s) @ R.T + c, nn @ R.T
        i = t.ravel()
        b.raw(P[i], np.arange(len(i)).reshape(-1, 3), m, uv, N[i], tint, uvoff=False)


def write_fruit():
    D = {}
    for kind in KINDS:
        for j, parts in enumerate(fruit(kind, 900)):
            D[f"{kind}|{j}"] = np.concatenate([p[0] for p in parts]).astype(np.float32)
    os.makedirs(os.path.dirname(FRUIT), exist_ok=True)
    np.savez_compressed(FRUIT, **D)
    print("fruit", {k: (v.max(0) - v.min(0)).round(3).tolist() for k, v in D.items()})


# ------------------------------------------------------------------ parts of a stall
def crate_box(b, R, c, seed, print_=True):
    """Crate of thin poplar slats on corner posts, the size of CRATE; origin in the middle of its floor's underside."""
    import props
    q = MB(seed)
    r = q.r
    lx, ly, h = CRATE[0] / 2, CRATE[1] / 2, CRATE[2]
    for i in range(5):                                        # floor
        y = -ly + 0.032 + (2 * ly - 0.064) * i / 4
        q.box((0, y, 0.0060), (lx - 0.0062, 0.0265, 0.0022), "crate_wood", r=0.0006, grain=0, tint=float(r.normal(0, 1)))
    for s in (-1, 1):
        q.box((s * (lx - 0.0245), 0, 0.0019), (0.018, ly - 0.0062, 0.0018), "crate_wood", r=0.0006, grain=1, tint=float(r.normal(0, 1)))
        for t in (-1, 1):                                     # posts, three-cornered in the real thing
            q.box((s * (lx - 0.0125), t * (ly - 0.0105), h / 2 + 0.0085), (0.0060, 0.0062, h / 2 - 0.0002), "crate_wood", r=0.001, grain=2, tint=float(r.normal(0, 1)))
        for k, z in enumerate((0.036, 0.095)):
            q.box((0, s * (ly - 0.0021), z), (lx - 0.0001, 0.0020, 0.0255), "crate_wood", r=0.0007, grain=0, tint=float(r.normal(0, 1.2)))
            q.box((s * (lx - 0.0032), 0, z), (0.0030, ly - 0.0044, 0.0255), "crate_wood", r=0.0007, grain=1, tint=float(r.normal(0, 1.2)))
            for t in (-1, 1):
                for e in (-0.012, 0.012):
                    q.box((t * (lx - 0.0125), s * (ly + 0.0001), z + e), (0.0055, 0.0003, 0.0006), "staple", r=0.0)
    if print_:
        for s in (-1, 1):
            props.sheet(q, (-s * 0.13, s * -0.0 - s * 0.0 + (-1 if s > 0 else 1) * (ly + 0.0002), 0.072), (s, 0, 0), (0, 0, 1), 0.26, "crate_stencil", "print_cut", n=(2, 2))
    b.merge(q, R, c)


def _hidden(P, rad):
    """Which fruits nobody sees from outside the heap: no free way from the middle to the upper half of the sky."""
    r = np.random.default_rng(1)
    d = unit(r.normal(0, 1, (60, 3)) * (1, 1, 0.6) + (0, 0, 0.55))
    out = []
    for i, p in enumerate(P):
        w = np.delete(P, i, 0) - p
        free = 0
        for e in d:
            t = w @ e
            free += not ((t > 0) & (np.linalg.norm(w - t[:, None] * e, axis=1) < rad * 0.93)).any()
        out.append(free < 2)
    return np.array(out)


def goods(b, key, kind, R, c, POSE, seed):
    r = np.random.default_rng(seed)
    hi, lo = fruit(kind, 900), fruit(kind, 150)
    T = POSE[key]
    P = np.array([t[2:5] for t in T])
    rad = float(np.mean([np.ptp(v[0][0], axis=0).mean() / 2 for v in hi]))
    hid = _hidden(P, rad)
    G = []
    for t, h in zip(T, hid):
        G.append(len(b.V))
        j, s = int(t[0]), SIZES[int(t[1])]
        M = np.array(Quaternion(t[5:9]).to_matrix())
        tint = float(np.clip(r.normal(0, 1), -2, 2))
        if kind == "pepper":
            tint = abs(tint) + 0.05 if (key.endswith("b") or t[2] > 0.02) else -abs(tint) - 0.05                  # two colours, each on its side
        add_fruit(b, (lo if h else hi)[j], R @ M, R @ np.array(t[2:5]) + c, s, tint)
    return list(zip(G, G[1:] + [len(b.V)]))


def price(b, at, R, k, w=0.135):
    """Slate on a flat stick, clipped behind the rear board of a crate; at = middle of the board's top edge."""
    import props
    q = MB(k)
    h = w / 1.5
    lean = rx(-0.05)
    c = np.array([0, 0.0042, 0.0])                            # stick behind the board, slate in front of the stick
    q.box(c + lean @ np.array([0, 0, 0.0125]), (0.007, 0.0014, 0.0575), "crate_wood", r=0.0004, R=lean, grain=2)
    m = c + lean @ np.array([0, -0.0038, 0.030 + h / 2])
    q.box(m, (w / 2 + 0.004, 0.0022, h / 2 + 0.004), "frame_brown", r=0.001, R=lean)
    o = m + lean @ np.array([-w / 2, -0.0026, -h / 2])
    props.sheet(q, o, lean @ (1, 0, 0), lean @ (0, 0, 1), w, f"price_{k}", "print", n=(2, 2))
    b.merge(q, R, at)


def loft(b, pts, p0, p1, mat, tint=0.0):
    """Prism with level ends: outline pts (u, v, counter-clockwise) from p0 up to p1."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    a = np.array([(x, y, 0) for x, y in pts])
    n = len(a)
    for i in range(n):
        j = (i + 1) % n
        b.quad([p0 + a[i], p0 + a[j], p1 + a[j], p1 + a[i]], mat, [(i * 0.05, 0), ((i + 1) * 0.05, 0), ((i + 1) * 0.05, 1), (i * 0.05, 1)], tint)
    for p, s in ((p0, -1), (p1, 1)):
        v = p + a
        b.raw(v, np.array([[0, i, i + 1][::s] for i in range(1, n - 1)]), mat, a[:, :2], np.tile((0, 0, float(s)), (n, 1)), tint)


def octo(x, y, c=0.003):
    return [(-x + c, -y), (x - c, -y), (x, -y + c), (x, y - c), (x - c, y), (-x + c, y), (-x, y - c), (-x, -y + c)]


class Ground:
    def __init__(self, names):
        from street_things import tree_of
        self.T = tree_of([bpy.data.objects[n] for n in names])

    def z(self, x, y):
        h = self.T.ray_cast(Vector((x, y, 2.5)), Vector((0, 0, -1)), 4.0)
        return h[0][2] if h[0] is not None else -1e9

    def under(self, x0, x1, y0, y1, n=9):
        """Highest stone under a foot."""
        return max(self.z(x, y) for x in np.linspace(x0, x1, n) for y in np.linspace(y0, y1, n)) + 2.5e-4


class Stall:
    def __init__(self, name, front):
        s = next(q for q in Q.solids() if q["name"] == name)
        self.name = name
        (x, y, z), (a, c, h) = s["pos"], s["size"]
        self.W, self.D, self.top = 2 * a, 2 * c, z + h
        self.R = np.eye(3) if front < 0 else rz(math.pi)
        self.o = np.array([x + front * a, y + front * c, 0.0])

    def P(self, u, v, z=0.0):
        return self.R @ np.array([u, v, z], float) + self.o

    def foot(self, G, u, v, hu, hv):
        a, c = self.P(u - hu, v - hv), self.P(u + hu, v + hv)
        return G.under(min(a[0], c[0]), max(a[0], c[0]), min(a[1], c[1]), max(a[1], c[1]))

    def add(self, b, name, coll):
        q = MB(0)
        q.merge(b, self.R, self.o)
        return q.obj(name, coll)


REAR = 0.0635                                                 # the awnings end this far in front of the wall side: downpipes and sills
IN_U, IN_F = 0.047, 0.028                                     # cloth back from the box of the physics: sides (the posts stand there), front


def skin(b, V, F, uv, mat, th):
    """Closed cloth of thickness th from an open surface: the visible side, the same turned inwards, and the hem."""
    n = np.zeros_like(V)
    f = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    for i in range(3):
        np.add.at(n, F[:, i], f)
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    ed = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    raw = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    _, i, k = np.unique(ed, axis=0, return_index=True, return_counts=True)
    r = raw[i[k == 1]]
    m = len(V)
    H = np.vstack([np.stack([r[:, 1], r[:, 0], r[:, 0] + m], 1), np.stack([r[:, 1], r[:, 0] + m, r[:, 1] + m], 1)])
    b.raw(np.vstack([V, V - n * th]), np.vstack([F, F[:, ::-1] + m, H]), mat, np.vstack([uv, uv]), np.vstack([n, -n]), uvoff=False)


def folds(W, seed):
    """The solver leaves the long front of a table cloth almost flat. A cloth that has been folded, washed and pulled straight by hand hangs in shallow folds that
    begin below the edge of the boards, grow wider downwards and lift the hem. Gives V -> V for drape.soft; stays between the front of the stand and the trestles."""
    r = np.random.default_rng(seed)
    f = r.uniform(0, 6.28, 9)

    def wave(s, t):                                           # s along the edge, t 0 at the boards .. 1 far below: -1 .. 1, more folds above than below
        w = s + 0.034 * np.sin(2 * math.pi * s / 0.73 + f[0]) + 0.021 * np.sin(2 * math.pi * s / 0.41 + f[1]) + 0.02 * t * np.sin(2 * math.pi * s / 0.95 + f[2])
        big, mid = np.sin(2 * math.pi * w / 0.232 + f[3]), np.sin(2 * math.pi * w / 0.139 + f[4])
        big = np.sign(big) * np.abs(big) ** 0.8
        a = np.clip(0.62 + 0.38 * np.sin(2 * math.pi * s / 0.88 + f[5]) + 0.22 * np.sin(2 * math.pi * s / 0.52 + f[6]), 0.10, 1.1)
        return a * (big * (0.45 + 0.55 * t) + 0.42 * mid * (1 - 0.55 * t))

    def form(V):
        V = V.copy()
        x, y, z = V.T.copy()
        soft = lambda q: (lambda t: t * t * (3 - 2 * t))(np.clip(q, 0, 1))                      # noqa: E731
        t = np.clip((-z - 0.016) / 0.48, 0, 1)
        grow = soft((-z - 0.012) / 0.05) * (0.25 + 0.75 * t ** 0.8)
        a = grow * soft((x - 0.14) / 0.16) * soft((W - 0.14 - x) / 0.16) * soft((0.045 - y) / 0.012)                                # the front, not the cascades at the corners
        d = wave(x, t)
        V[:, 1] -= a * np.where(d > 0, 0.0185, 0.0105) * np.tanh(1.15 * d)
        V[:, 2] += a * soft((t - 0.6) / 0.4) * (0.0075 * np.sin(2 * math.pi * x / 0.63 + f[7]) + 0.0060 * d) - a * 0.006 * soft((t - 0.6) / 0.4)
        t = np.clip((-z - 0.030) / 0.17, 0, 1)
        for sg, at in ((1, x), (-1, W - x)):                  # the short ends hang in front of the boards: only inwards, below them
            a = soft((0.075 - at) / 0.02) * soft((y - 0.20) / 0.14) * soft((-z - 0.036) / 0.07) * (0.35 + 0.65 * t)
            d = wave(y + 3.0 * sg, t)
            V[:, 0] += sg * a * 0.017 * (0.5 + 0.5 * np.tanh(1.3 * d))
            V[:, 2] += a * soft((t - 0.5) / 0.5) * (0.0080 * np.sin(2 * math.pi * y / 0.47 + f[8] + sg) + 0.0045 * d)
        return V
    return form


def table(S, G, coll, cloth, seed):
    """Boards on two trestles, a cloth that hangs to the ground in front and by a hand over the ends, falling from the corners in a cascade."""
    b = MB(seed)
    r = b.r
    zt = S.top - 0.0015                                       # upper face of the cloth's middle
    v0, v1 = IN_F + 0.006, S.D - 0.036
    n = 4
    w = (v1 - v0) / n
    for i in range(n):
        b.abox(IN_U + 0.004, S.W - IN_U - 0.004, v0 + i * w + 0.0015, v0 + (i + 1) * w - 0.0015, zt - 0.0255, zt - 0.0015, "trestle", r=0.003, grain=0, tint=float(r.normal(0, 1)))
    for u in (0.30, S.W - 0.30):
        z1 = zt - 0.0260
        b.abox(u - 0.030, u + 0.030, v0 + 0.03, v1 - 0.03, z1 - 0.058, z1, "trestle", r=0.003, grain=1, tint=float(r.normal(0, 1)))
        for s in (-1, 1):
            for v in (0.17, S.D - 0.17):
                f = (u + s * 0.17, v + (-0.05 if v < S.D / 2 else 0.05))
                zg = S.foot(G, *f, 0.022, 0.030)
                loft(b, octo(0.018, 0.027), (*f, zg), (u + s * 0.049, v, z1 - 0.004), "trestle", float(r.normal(0, 1)))
        zg = max(S.foot(G, u, v, 0.2, 0.05) for v in (0.15, S.D - 0.15)) + 0.17
        for s in (-1, 1):
            t = 0.17 + (0.049 - 0.17) * (0.17 / (z1 - zg + 0.17))
            b.box((u + s * (t - 0.027), S.D / 2, zg), (0.009, S.D / 2 - 0.105, 0.022), "trestle", r=0.002, grain=1, tint=float(r.normal(0, 1)))
    o1 = S.add(b, f"{S.name}_table", coll)
    b = MB(seed + 1)
    import drape
    if drape.has("table" + S.name[-1]):                       # hung in the cloth solver
        V, _, _ = drape.soft(b, "table" + S.name[-1], cloth, 0.0007, 1, (0, 0, zt), form=folds(S.W, seed + 5))
        lo, hi = V.min(0), V.max(0)
        assert lo[0] > 0.031 and hi[0] < S.W - 0.031 and lo[1] > 0.001 and hi[1] < S.D - 0.030 and hi[2] < zt + 1e-4, (S.name, lo, hi, S.W, S.D, zt)
        return o1, S.add(b, f"{S.name}_cloth", coll), float(lo[2])
    # cloth: flat on the boards, over the edge, down in folds
    rad = 0.012
    U0, U1, V0 = IN_U, S.W - IN_U, IN_F
    side = S.D - 0.034 - V0 - rad
    path = [(U0, V0 + side + rad - q, (-1, 0)) for q in np.linspace(0, side, 60)]
    path += [(U0 + rad - rad * math.cos(t), V0 + rad - rad * math.sin(t), (-math.cos(t), -math.sin(t))) for t in np.linspace(0, math.pi / 2, 9)[1:]]
    path += [(u, V0, (0, -1)) for u in np.linspace(U0 + rad, U1 - rad, 230)[1:]]
    path += [(U1 - rad + rad * math.sin(t), V0 + rad - rad * math.cos(t), (math.sin(t), -math.cos(t))) for t in np.linspace(0, math.pi / 2, 9)[1:]]
    path += [(U1, V0 + rad + q, (1, 0)) for q in np.linspace(0, side, 60)[1:]]
    p = np.array([(u, v) for u, v, _ in path])
    nn = np.array([q for _, _, q in path], float)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    f = r.uniform(0, 6.28, 6)
    warp = s + 0.030 * np.sin(2 * math.pi * s / 0.61 + f[0]) + 0.02 * np.sin(2 * math.pi * s / 0.37 + f[1])
    fold = 0.55 * np.sin(2 * math.pi * warp / 0.152 + f[2]) + 0.30 * np.sin(2 * math.pi * warp / 0.094 + f[3]) + 0.15 * np.sin(2 * math.pi * warp / 0.27 + f[4])
    amp = 0.55 + 0.45 * np.sin(2 * math.pi * s / 0.83 + f[5])
    corner = np.exp(-((s - side - 0.03) / 0.045) ** 2) + np.exp(-((s[-1] - s - side - 0.03) / 0.045) ** 2)
    x = np.clip((fold * 0.5 + 0.5) * amp, 0, 1) * (1 - 0.55 * corner) + 0.5 * corner                       # 0 .. 1, outwards
    out = 0.0115                                              # how far a fold may stand out
    zg = min(S.foot(G, u, 0.05, 0.02, 0.02) for u in (0.1, S.W - 0.1))
    hem = max(S.foot(G, u, 0.05, 0.02, 0.02) for u in (0.1, S.W - 0.1)) + 0.085
    prof = [(-0.0112, 0.0, 0.0)] + [(-0.008 + 0.008 * math.sin(t), -0.008 + 0.008 * math.cos(t), 0.0) for t in np.linspace(0, math.pi / 2, 6)] + [(0.0, -0.008 - q, 1.0) for q in np.linspace(0, zt - hem - 0.008, 26)[1:]]
    e = np.minimum(s, s[-1] - s)                              # way from the rear end of the cloth
    short = 0.215 + 0.020 * np.sin(4.1 * s + f[0])
    q = np.clip((e - (side - 0.36)) / 0.36, 0, 1)
    fall = np.where(e >= side, 1.0, 0.0)
    drop = (short + (zt - hem - short) * np.maximum(q ** 1.25, fall)) / (zt - hem)                         # length of the cloth: full in front
    ridge = 0.5 + 0.5 * np.sin(2 * math.pi * np.clip(q, 0, 1) * 2.6 - 0.7)                                  # folds of the cascade
    x = np.where((e < side) & (q > 0), (1 - q) * x + q * ridge * 0.95, x)
    C = np.zeros((len(p), len(prof), 3))
    for j, (d, z, k) in enumerate(prof):
        t = max(0.0, (-z - 0.008) / (zt - hem - 0.008))
        o_ = d + k * (out * x * min(1.0, 2.2 * t) ** 0.8 * (0.75 + 0.25 * np.sin(5 * t + s * 7)) - 0.010 * (1 - x) * t * 0.6)
        C[:, j, :2] = p + nn * o_[:, None]
        C[:, j, 2] = zt + (z if k == 0 else -0.008 + (z + 0.008) * (drop * (zt - hem) - 0.008) / (zt - hem - 0.008)) + (0.004 * np.sin(9 * s + 1.0) * t ** 3)
    uv = np.stack(np.broadcast_arrays((s - side - rad * math.pi / 2 + U0 + rad)[:, None], np.array([V0 + z + d for d, z, _ in prof])[None]), -1)
    n0, n1 = C.shape[:2]
    I = np.arange(n0 * n1).reshape(n0, n1)
    a, c, d, e = I[:-1, :-1].ravel(), I[1:, :-1].ravel(), I[1:, 1:].ravel(), I[:-1, 1:].ravel()
    V, UV = np.vstack([C.reshape(-1, 3), [[S.W / 2, S.D / 2, zt]]]), np.vstack([uv.reshape(-1, 2), [[0, 0]]])
    F = np.vstack([np.stack([a, e, d], 1), np.stack([a, d, c], 1), [[n0 * n1, I[i, 0], I[(i + 1) % n0, 0]] for i in range(n0)]])
    UV = np.where(np.abs(V[:, 2:] - zt) < 1e-6, V[:, :2], UV)  # the check runs on over the edge in front
    skin(b, V, F, UV, cloth, 0.0007)
    o2 = S.add(b, f"{S.name}_cloth", coll)
    return o1, o2, hem


def awning(S, G, coll, mat, seed, over=0.46):
    """Frame of square tube with foot plates, roof falling to the front, scalloped valance."""
    b = MB(seed)
    r = b.r
    back = S.D - REAR                                         # rear edge of the cloth
    vp = (0.016, back - 0.0125)
    g = [S.foot(G, u, v, 0.0125, 0.0125) for u in (0.016, S.W - 0.016) for v in vp]
    zg = max(g)
    zf, zb = zg + 2.20, zg + 2.40                             # rafters over the front and the rear posts
    k = (zf - zb) / (vp[1] - vp[0])
    rise = lambda v: zb + k * (vp[1] - v)                     # noqa: E731
    i = 0
    for u in (0.016, S.W - 0.016):
        for v in vp:
            z = g[i]
            b.abox(u - 0.0145, u + 0.0145, v - 0.0145, v + 0.0145, z, z + 0.030, "black_plastic", r=0.002)
            b.abox(u - 0.0125, u + 0.0125, v - 0.0125, v + 0.0125, z + 0.0302, rise(v) - 0.0125, "galv", r=0.002)
            b.abox(u - 0.0145, u + 0.0145, v - 0.0145, v + 0.0145, z + 1.16, z + 1.23, "black_plastic", r=0.003)                        # clamp of the telescope
            i += 1
    a = math.atan(-k)
    ln = math.hypot(1, k)
    us = (0.016, S.W / 2, S.W - 0.016)
    v0, v1 = -over, back
    for u in us:
        m = (v0 + v1) / 2
        b.box((u, m, rise(m)), (0.0125, (v1 - v0) / 2 * ln, 0.0125), "galv", r=0.002, R=rx(a), grain=1)
    for v, w in ((v0 + 0.014, 0), (vp[0], -0.0256), (vp[1], -0.0256)):
        z = rise(v) + w
        for u0, u1 in ((us[0] + 0.0128, us[1] - 0.0128), (us[1] + 0.0128, us[2] - 0.0128)) if w == 0 else ((us[0] + 0.0128, us[2] - 0.0128),):
            b.abox(u0, u1, v - 0.0125, v + 0.0125, z - 0.0125, z + 0.0125, "galv", r=0.002)
    o1 = S.add(b, f"{S.name}_frame", coll)
    b = MB(seed + 1)
    U, V = np.linspace(-0.012, S.W + 0.012, 61), np.linspace(back + 0.0015, v0 - 0.010, 41)
    uu, vv = np.meshgrid(U, V, indexing="ij")
    q = np.abs(np.sin(math.pi * np.clip((uu - us[0]) / (us[2] - us[0]), 0, 1) * 2)) ** 1.3
    t = np.clip((back - vv) / (v1 - v0), 0, 1)
    f = r.uniform(0, 6.28, 4)
    ends = np.minimum(1.0, np.minimum(uu + 0.012, S.W + 0.012 - uu) / 0.04)
    z = rise(vv) + 0.0141 + 0.0012 * ends - q * (0.011 * np.sin(math.pi * t) + 0.0025 * np.sin(7 * uu + 9 * vv + f[0]) * np.sin(math.pi * t))
    s = (v1 - vv) * ln
    P = np.stack([uu, vv, z], -1)
    b.sheet(P, mat, np.stack([uu, s.max() + 0.15 - s], -1), flip=True, uvoff=False)
    u = np.linspace(-0.012, S.W + 0.012, 226)                 # valance
    n = round((S.W + 0.024) / 0.16)
    sc = np.abs(np.sin(math.pi * (u + 0.012) / (S.W + 0.024) * n)) ** 0.7
    h = 0.095 + 0.035 * sc
    e = np.linspace(0, 1, 9)
    wave = 0.010 * np.sin(2 * math.pi * u / 0.31 + f[1]) + 0.006 * np.sin(2 * math.pi * u / 0.19 + f[2])
    ze = np.interp(u, U, P[:, -1, 2])
    F = np.stack([np.stack([u, np.full_like(u, V[-1] - 0.0005) - 0.004 * min(1, 4 * q_) + (wave - 0.012) * q_ ** 1.2 * 0.8, ze - 0.0002 - h * q_], -1) for q_ in e], 1)
    b.sheet(F, mat, np.stack(np.broadcast_arrays(u[:, None], (0.13 - h[:, None] * e[None])), -1), uvoff=False)
    o2 = S.add(b, f"{S.name}_awning", coll)
    return o1, o2


def crates(S, coll, POSE, seed, u0):
    """Two rows of crates; the front row leans on a batten, the rear row stands on a board over two upturned crates. u0: left end of the front row."""
    zt = S.top - 0.0015
    rows = GOODS[S.name]
    a = math.radians(9.0)
    v = IN_F + 0.022 + CRATE[1] / 2 * math.cos(a)
    R = rx(a)
    made = []
    low = np.array([0, -CRATE[1] / 2, 0.0001])
    b = MB(seed)
    hb = (CRATE[1] - 0.05) * math.sin(a)                      # batten under the front row
    wide = len(rows[0]) * 0.474
    vb = IN_F + 0.022 + (CRATE[1] - 0.05) * math.cos(a) - math.sin(a) * 0.0
    b.abox(u0 + 0.02, u0 + wide - 0.03, vb - 0.012, vb + 0.010, zt + 0.0001, zt + 0.0001 + hb - 0.0125 * math.tan(a), "trestle", r=0.001, grain=0)
    for i, (kind, k) in enumerate(rows[0]):
        q = MB(seed + 10 + i)
        c = np.array([u0 + CRATE[0] / 2 + i * 0.474, IN_F + 0.022, zt + 0.0003]) - R @ low
        crate_box(q, R, c, seed + 20 + i)
        q.seat(goods(q, f"{S.name}_0{i}", kind, R, c, POSE, seed + 40 + i))
        price(q, R @ np.array([0.02 * (-1) ** i, CRATE[1] / 2 + 0.0002, CRATE[2] - 0.004]) + c, R, k)
        made.append(S.add(q, f"{S.name}_crate{i}", coll))
    vr = S.D - 0.040 - CRATE[1] / 2 - 0.045                   # rear row
    zs = zt + 0.0002 + CRATE[2] + 0.0084                      # upturned crates stand on their posts
    n = len(rows[1])
    gap = (S.W - 2 * IN_U - 0.03) / n
    for i, u in enumerate((0.36, S.W - 0.36)):
        q = MB(seed + 60 + i)
        crate_box(q, rx(math.pi), np.array([u, vr, zs + 0.0]), seed + 64 + i, print_=False)
        made.append(S.add(q, f"{S.name}_step{i}", coll))
    b.abox(IN_U + 0.01, S.W - IN_U - 0.01, vr - 0.155, vr + 0.155, zs + 0.0002, zs + 0.0202, "trestle", r=0.003, grain=0, tint=0.6)
    for i, (kind, k) in enumerate(rows[1]):
        q = MB(seed + 70 + i)
        c = np.array([IN_U + 0.015 + gap * (i + 0.5), vr, zs + 0.0204])
        Z = rz(float(q.r.normal(0, 0.008)))
        crate_box(q, Z, c, seed + 80 + i)
        q.seat(goods(q, f"{S.name}_1{i}", kind, Z, c, POSE, seed + 90 + i))
        price(q, Z @ np.array([0.0, CRATE[1] / 2 + 0.0002, CRATE[2] - 0.004]) + c, Z, k)
        made.append(S.add(q, f"{S.name}_crate1{i}", coll))
    made.append(S.add(b, f"{S.name}_boards", coll))
    return made


def scales(S, coll, u, v, yaw=0.0):
    """Electronic scales: steel pan on a flat body, keys and display on both sides."""
    import props
    b = MB(77)
    z = S.top - 0.0014
    for x in (-0.12, 0.12):
        for y in (-0.09, 0.12):
            b.rev([(0.014, 0.0), (0.014, 0.010), (0.010, 0.014)], "black_plastic", 14, c=(x, y, 0))
    b.box((0, 0.015, 0.0455), (0.150, 0.140, 0.0320), "scale_body", r=0.010)
    b.box((0, 0.030, 0.0905), (0.140, 0.110, 0.0030), "inox", r=0.002)
    for s in (-1, 1):
        b.box((s * 0.139, 0.030, 0.0975), (0.0012, 0.110, 0.0060), "inox", r=0.0006)
        b.box((0, 0.030 + s * 0.109, 0.0975), (0.1376, 0.0012, 0.0060), "inox", r=0.0006)
    b.box((0, 0.030, 0.0825), (0.05, 0.05, 0.0052), "black_plastic", r=0.001)
    b.tube([(0, 0.168, 0.05), (0, 0.168, 0.25)], 0.011, "galv", 12)
    b.box((0, 0.160, 0.050), (0.02, 0.020, 0.018), "scale_body", r=0.004)
    b.box((0, 0.168, 0.285), (0.112, 0.020, 0.040), "scale_body", r=0.006)
    props.sheet(b, (-0.095, 0.1475, 0.258), (1, 0, 0), (0, 0, 1), 0.19, "scale_lcd", "print_gloss", n=(2, 2))
    props.sheet(b, (0.095, 0.1885, 0.258), (-1, 0, 0), (0, 0, 1), 0.19, "scale_lcd", "print_gloss", n=(2, 2))
    q = MB(0)
    q.merge(b, rz(yaw), (u, v, z))
    return S.add(q, f"{S.name}_scales", coll)


def paper_bags(S, coll, u, v, seed):
    """Flat stack of paper bags with a stone on it, and one that is opened and filled with apples' weight: it stands."""
    b = MB(seed)
    r = b.r
    z = S.top - 0.0014
    for i in range(14):
        b.box((u + r.normal(0, 0.0018), v + r.normal(0, 0.0018), z + 0.0009 + 0.0019 * i), (0.075, 0.105, 0.00085), "kraft", r=0.0004, R=rz(float(r.normal(0, 0.012))), tint=float(r.normal(0, 1)))
    o1 = S.add(b, f"{S.name}_bags", coll)
    return o1


def stand_bag(S, coll, u, v, yaw, seed, h=0.225):
    b = MB(seed)
    r = b.r
    z = S.top - 0.0013
    w, d = 0.066, 0.042
    m = 36
    p = np.array([(-w, -d), (0.0, -d), (w, -d), (w, 0.0), (w, d), (0, d), (-w, d), (-w, 0.0), (-w, -d)])
    s = np.linspace(0, 8, m * 2 + 1)
    ring = np.stack([np.interp(s, range(9), p[:, i]) for i in (0, 1)], 1)
    t = np.linspace(0, 1, 15)
    P = np.zeros((len(ring), len(t), 3))
    f = r.uniform(0, 6.28, 6)
    for j, q in enumerate(t):
        bulge = 1 + 0.10 * math.sin(math.pi * min(1, q * 1.3)) - 0.10 * q ** 2
        c = 0.0022 * np.sin(5 * s + 9 * q + f[0]) * np.sin(3 * s - 7 * q + f[1])
        side = np.exp(-((ring[:, 1] / d) ** 2) * 5) * 0.010 * q                                            # gussets go in towards the mouth
        P[:, j, 0] = ring[:, 0] * bulge - np.sign(ring[:, 0]) * side * (np.abs(ring[:, 0]) > 0.9 * w) + c
        P[:, j, 1] = ring[:, 1] * bulge + c
        P[:, j, 2] = h * q + (0.0035 * (np.floor(s * 6) % 2) if j == len(t) - 1 else 0) + 0.0
    P[-1] = P[0]
    P = P @ rz(yaw).T + (u, v, z)
    b.sheet(P, "kraft", uvoff=False)
    Qp = P[:-1, 0]
    b.raw(np.vstack([Qp.mean(0), Qp]), np.array([[0, 1 + (i + 1) % len(Qp), 1 + i] for i in range(len(Qp))]), "kraft", None, np.tile((0, 0, 1.0), (len(Qp) + 1, 1)))
    return S.add(b, f"{S.name}_bag{seed % 10}", coll)


def spare(S, G, coll, u, v, n, seed):
    """Empty crates stacked under the table."""
    k = (Q.Z_LANE - L.KERB) / (Q.LANE["x1"] - Q.LANE["x0"])
    R = ry(-math.atan(k * S.R[0, 0]))
    c = np.array([u, v, L.KERB + k * (S.P(u, v)[0] - Q.LANE["x0"]) + 0.0004])
    q = [c + R @ np.array([s * (CRATE[0] / 2 - 0.0245) + e, w, 0]) for s in (-1, 1) for e in np.linspace(-0.018, 0.018, 9) for w in np.linspace(-0.152, 0.152, 41)]
    c[2] -= min(p[2] - G.z(*S.P(p[0], p[1])[:2]) for p in q) - 1.5e-4
    for i in range(n):
        b = MB(seed + i)
        crate_box(b, R @ rz(float(b.r.normal(0, 0.02))), c + R @ np.array([b.r.normal(0, 0.004), b.r.normal(0, 0.004), i * (CRATE[2] + 0.0086)]), seed + 5 + i)
        S.add(b, f"{S.name}_spare{seed // 7 % 10}{i}", coll)


def hung_bags(S, coll, u, v, z, seed):
    """Paper bags on a string from the rear post."""
    import props
    b = MB(seed)
    r = b.r
    for i in range(9):
        c, R = np.array([u + 0.0021 * (i - 4), v + r.normal(0, 0.002), z - 0.115 + r.normal(0, 0.0015)]), rx(float(r.normal(0, 0.02)))
        b.box(c, (0.00085, 0.070, 0.105), "kraft", r=0.0003, R=R, tint=float(r.normal(0, 1)))
        if i in (0, 8):                                       # what one sees of the bundle carries the print of the market
            s = 1 if i else -1
            props.sheet(b, c + R @ np.array([s * 0.00115, -s * 0.050, -0.078]), R @ (0, s, 0), R @ (0, 0, 1), 0.100, "market_bag", "print_cut", n=(2, 2))
    w = S.D - REAR - 0.0125
    b.tube([(u - 0.011, v, z - 0.020), (u - 0.010, v + 0.004, z + 0.03), (u + 0.004, w - 0.030, z + 0.150), (u + 0.010, w - 0.0165, z + 0.158)], 0.0011, "cork_stalk", 5)
    b.tube([(u + 0.011, v, z - 0.020), (u + 0.010, v + 0.004, z + 0.03), (u + 0.006, w - 0.030, z + 0.154), (u + 0.012, w - 0.0165, z + 0.162)], 0.0011, "cork_stalk", 5)
    b.tube([(u - 0.011, v, z - 0.020), (u + 0.011, v, z - 0.020)], 0.0011, "cork_stalk", 5)
    q = S.W - 0.016
    c = [(q - 0.0137, w - 0.0137), (q + 0.0137, w - 0.0137), (q + 0.0137, w + 0.0137), (q - 0.0137, w + 0.0137)]
    for k in range(3):
        b.tube([(*p, z + 0.158 + 0.0024 * k) for p in c], 0.0011, "cork_stalk", 5, closed=True)
    S.add(b, f"{S.name}_hung", coll)


def bananas(S, coll, slots, seed):
    """Hands of bananas on the cloth, each lowered until it touches."""
    import street_things as ST
    from street_things import tree_of
    o = next(q for q in scans("bananas") if "bunch" in q.name)
    if "fruit_banana" not in bpy.data.materials:
        m = o.data.materials[0].copy()
        m.name = "fruit_banana"
    v, t, uv, nn = _reduced(o, 7000)
    v = v - (v.max(0) + v.min(0)) / 2
    T = tree_of([bpy.data.objects[f"{S.name}_cloth"]])
    for i, (u, w, yaw) in enumerate(slots):
        b = MB(seed + i)
        k = t.ravel()
        b.raw(v[k], np.arange(len(k)).reshape(-1, 3), "fruit_banana", uv, nn[k], 0.0, uvoff=False)
        me = b.mesh(f"{S.name}_bananas{i}")
        p = S.P(u, w, S.top + 0.12)
        ST.put(coll, f"{S.name}_bananas{i}", me, float(p[0]), float(p[1]), float(p[2]), yaw, T)


def pumpkins(S, coll, POSE, u, v, seed):
    b = MB(seed)
    c = np.array([u, v, S.top - 0.0013])
    goods(b, f"{S.name}_p", "pumpkin", np.eye(3), c, POSE, seed)
    return S.add(b, f"{S.name}_pumpkins", coll)


# ------------------------------------------------------------------ flowers
def bloom(b, r, c, n, kind, size):
    """One head at c, facing n."""
    n = unit(np.asarray(n, float))
    a = unit(np.cross(n, (0.3, 0.2, 1.0) if abs(n[2]) < 0.9 else (1.0, 0, 0)))
    e = np.cross(n, a)
    mat, rows, m = dict(sun=("petal_yellow", ((1.0, 0.10, 0.385), (0.92, 0.30, 0.385)), 17), aster=("petal_mix", ((1.0, 0.05, 0.16), (0.78, 0.35, 0.14)), 19), mum=("petal_red", ((1.0, 0.0, 0.1), (0.85, 0.40, 0.1), (0.62, 0.75, 0.05), (0.35, 0.95, 0.0)), 13),
                        white=("petal_white", ((1.0, 0.05, 0.24), (0.80, 0.35, 0.2)), 15))[kind]
    V, F, t = [], [], []
    tn = float(r.normal(0, 1))
    for q, (len_, up, r0) in enumerate(rows):
        for i in range(m):
            w = 2 * math.pi * (i + 0.5 * q) / m + r.normal(0, 0.05)
            d, s = math.cos(w) * a + math.sin(w) * e, -math.sin(w) * a + math.cos(w) * e
            h = up + r.normal(0, 0.10)
            L_ = size * len_ * r.uniform(0.9, 1.05)
            half = size * (1.9 / m) * (1.15 if kind == "sun" else 1.4)
            p0, p1, p2 = c + d * size * r0, c + (d * 0.65 + n * h * 0.40) * L_, c + (d + n * h * 0.75) * L_
            j = len(V)
            V += [p0, p1 - s * half, p2, p1 + s * half]
            F += [[j, j + 1, j + 2, j + 3]]
            t += [tn + r.normal(0, 0.25)] * 4
    b.raw(np.array(V), np.array(F), mat, None, None, 0.0)
    b.T[-1] = np.array(t)
    if kind != "mum":
        k = 0.40 if kind == "sun" else 0.20
        R = np.stack([a, e, n], 1)
        b.rev([(0.0001, -0.0006), (size * k * 0.98, -0.0006)], "leaf_cut", 12, c=c, R=R, tint=tn)          # calyx, on the stalk
        b.rev([(size * k, 0.0), (size * k * 0.92, size * 0.09), (size * k * 0.5, size * 0.13), (0.0001, size * 0.12)], "flower_eye" if kind != "aster" else "petal_yellow", 12, c=c, R=R, tint=tn)


def bouquet(b, at, kind, n, seed, h=0.30, spread=0.17, size=0.045, rim=0.095):
    r = np.random.default_rng(seed)
    at = np.asarray(at, float)
    for i in range(n):
        q = math.sqrt((i + 0.5) / n)
        w = 2.39996 * i + r.normal(0, 0.15)
        d = np.array([math.cos(w), math.sin(w), 0])
        top = at + d * spread * q + (0, 0, h * r.uniform(0.90, 1.10) * (1.05 - 0.28 * q ** 2))
        foot = at + d * rim * 0.75 * q + (0, 0, -0.10)
        mid = (top + foot) / 2 + d * 0.012
        b.tube([foot - (0, 0, 0.0196), foot, mid, top], 0.0022 if kind != "sun" else 0.0042, "leaf_cut", 5, caps=False, tint=float(r.normal(0, 1)))
        bloom(b, r, top, d * q * 0.9 + (0, 0, 0.75) + r.normal(0, 0.12, 3), kind, size * r.uniform(0.85, 1.12))
        for _ in range(3):                                    # leaves on the stalk
            t = r.uniform(0.45, 0.92)
            p = foot + (top - foot) * t + d * 0.012 * (1 - abs(2 * t - 1))          # on the stalk, which is bent
            g = unit(d * r.uniform(0.2, 1) + r.normal(0, 0.5, 3) * (1, 1, 0.3) + (0, 0, 0.25))
            s = unit(np.cross(g, (0, 0, 1.0)))
            L_ = r.uniform(0.05, 0.085)
            u = np.linspace(0, 1, 5)
            V = np.array([[p + g * L_ * a + s * k * 0.017 * math.sin(math.pi * min(0.97, a * 0.93 + 0.05)) - np.array([0, 0, 0.35 * L_ * a * a]) for k in (-1, 0, 1)] for a in u])
            b.sheet(V, "leaf_cut", tint=float(r.normal(0, 1)))


def pail(b, c, r0=0.105, h=0.235):
    p = [(0.0001, 0.0), (r0 * 0.78, 0.0), (r0 * 0.80, 0.003), (r0, h - 0.012), (r0 + 0.006, h - 0.010), (r0 + 0.006, h), (r0 - 0.002, h), (r0 * 0.80 - 0.003, 0.02), (0.0001, 0.02)]
    b.rev(p, "bucket", 32, c=c)


def heath(b, at, seed):
    """Pot of heather."""
    r = np.random.default_rng(seed)
    at = np.asarray(at, float)
    b.rev([(0.0001, 0.0), (0.043, 0.0), (0.056, 0.095), (0.059, 0.095), (0.059, 0.108), (0.054, 0.108), (0.052, 0.094), (0.0001, 0.094)], "terracotta", 28, c=at)
    V, F, V2, F2 = [], [], [], []
    bit = np.array([[0, 0, 0], [0.55, 0.42, 0.45], [1.0, 0, 0.75], [0.55, -0.42, 0.45]])
    for i in range(46):
        q = math.sqrt((i + 0.5) / 46)
        w = 2.39996 * i + r.normal(0, 0.2)
        d = np.array([math.cos(w), math.sin(w), 0])
        H = r.uniform(0.13, 0.20) * (1.05 - 0.45 * q)
        ax = unit(d * q * 0.75 + (0, 0, 1.0))
        p0 = at + d * 0.045 * q + (0, 0, 0.0945)
        m = int(H / 0.0048)
        b.tube([p0 - ax * 0.003, p0 + ax * H / 2, p0 + ax * H], (0.0011, 0.0008, 0.0004), "heath_twig", 4, caps=False)
        for j in range(m):
            t = (j + 1) / m
            a = j * 2.4 + w
            e = np.array([math.cos(a), math.sin(a), 0.2])
            s = np.array([-math.sin(a), math.cos(a), 0])
            B = np.stack([e, s, ax], 1) * r.uniform(0.0058, 0.0088)
            X = p0 + ax * H * t + bit @ B.T
            A, C = (V, F) if t > 0.42 else (V2, F2)
            C.append(np.arange(4) + 4 * len(A))
            A.append(X)
    b.raw(np.concatenate(V), np.array(F), "heath_bell", None, None, float(r.normal(0, 0.6)))
    b.raw(np.concatenate(V2), np.array(F2), "leaf_cut", None, None, float(r.normal(0, 0.6)))


def flowers(S, coll):
    import props
    z = S.top - 0.0014
    row = [("sun", 11, 0.072, 0.36, 0.15), ("aster", 26, 0.030, 0.25, 0.14), ("mum", 20, 0.036, 0.26, 0.14), ("white", 24, 0.032, 0.25, 0.14), ("aster", 26, 0.029, 0.24, 0.14), ("sun", 10, 0.074, 0.38, 0.15)]
    for i, (k, n, size, h, sp) in enumerate(row):             # buckets in the rear, pots in front
        b = MB(500 + i)
        u = 0.21 + (S.W - 0.42) * i / 5
        c = (u, S.D - 0.24, z)
        pail(b, c)
        bouquet(b, (u, c[1], z + 0.14), k, n, 520 + i, h=h, spread=sp, size=size)
        S.add(b, f"{S.name}_bucket{i}", coll)
    for i in range(11):
        b = MB(540 + i)
        heath(b, (0.15 + (S.W - 0.30) * i / 10, 0.13 + 0.15 * (i % 2) + 0.01 * math.sin(i), z), 560 + i)
        S.add(b, f"{S.name}_pot{i}", coll)
    b = MB(580)
    for u, k in ((0.45, 16), (1.12, 14), (1.72, 15)):         # price boards stand on little feet
        w, h = 0.15, 0.10
        q = MB(1)
        R = rx(-0.16)
        q.box((0, 0.008, 0.003), (0.03, 0.022, 0.0028), "crate_wood", r=0.0008)
        m = R @ np.array([0, 0, h / 2]) + (0, 0.0, 0.0085)
        q.box(m, (w / 2 + 0.004, 0.0022, h / 2 + 0.002), "frame_brown", r=0.001, R=R)
        props.sheet(q, m + R @ np.array([-w / 2, -0.0026, -h / 2]), R @ (1, 0, 0), R @ (0, 0, 1), w, f"price_{k}", "print", n=(2, 2))
        b.merge(q, np.eye(3), (u, 0.42, z))
    S.add(b, f"{S.name}_prices", coll)


# ------------------------------------------------------------------ the building site in the passage
FEET, FOOT = Q.FEET, Q.FOOT
HEAP = dict(x=20.6, y=-26.52, r=0.62, h=0.34)
STONES = dict(x=18.7, y=-26.55)


def site(coll, POSE, G):
    s = next(q for q in Q.solids() if q["name"] == "site_fence")
    y = s["pos"][1]
    x0 = s["pos"][0] - s["size"][0]
    face = y + s["size"][1] - 0.003                           # towards the free way
    b = MB(801)
    r = b.r
    zg = {}
    for x in FEET:
        z = G.under(x - FOOT["half"], x + FOOT["half"], FOOT["y0"], FOOT["y1"], 13)
        zg[x] = z
        b.abox(x - FOOT["half"], x + FOOT["half"], FOOT["y0"], FOOT["y1"], z, z + FOOT["h"], "foot_rubber", r=0.012, tint=float(r.normal(0, 1)))
        for q in (-25.72, -25.90):                            # empty sockets for other posts
            b.abox(x - 0.032, x + 0.032, q - 0.022, q + 0.022, z + FOOT["h"] - 0.0002, z + FOOT["h"] + 0.0006, "black_plastic", r=0.0002)
    b.obj("site_feet", coll)
    top = max(zg.values()) + 0.975
    b = MB(802)
    for x in FEET:
        b.abox(x - 0.020, x + 0.020, y - 0.030, y + 0.0225, zg[x] + FOOT["h"] + 0.0004, top + 0.012, "post_white", r=0.003)
    for i in range(3):
        a, c = x0 + 2.0 * i + 0.004, x0 + 2.0 * (i + 1) - 0.004
        for z0, h in ((top - 0.25, 0.25), (max(zg.values()) + 0.135, 0.15)):                               # board and the lower rail for the long cane
            dz = float(r.normal(0, 0.003))
            b.abox(a, c, face - 0.0220, face, z0 + dz, z0 + h + dz, "post_white", r=0.004)
            P = np.array([[(a + 0.004, face + 0.0004, z0 + dz + 0.004), (a + 0.004, face + 0.0004, z0 + h + dz - 0.004)], [(c - 0.004, face + 0.0004, z0 + dz + 0.004), (c - 0.004, face + 0.0004, z0 + h + dz - 0.004)]])
            uv = np.array([[(0, 0), (0, h)], [(2.0, 0), (2.0, h)]])
            b.sheet(P, "barrier", uv, uvoff=False, flip=True)
    b.obj("site_boards", coll)
    b = MB(803)
    for x in (FEET[0], FEET[-1]):                             # warning lamps, yellow
        z = top + 0.0125
        b.abox(x - 0.050, x + 0.050, y - 0.038, y + 0.036, z, z + 0.075, "lamp_yellow", r=0.006)
        R = rx(math.pi / 2)
        c = np.array([x, y - 0.001, z + 0.075 + 0.062])
        for sg in (-1, 1):
            Rr = R if sg < 0 else rx(-math.pi / 2)
            b.rev([(0.066, 0.0), (0.066, 0.016), (0.060, 0.019)], "lamp_yellow", 40, c=c, R=Rr)
            b.rev([(0.0598, 0.0185), (0.052, 0.024), (0.030, 0.029), (0.0001, 0.031)], "lamp_lens", 40, c=c, R=Rr)
    b.obj("site_lamps", coll)
    # sand, tipped from a barrow
    b = MB(804)
    H = HEAP
    a, q = np.linspace(0, 2 * math.pi, 73), np.linspace(0, 1, 26)
    A, T = np.meshgrid(a, q, indexing="ij")
    rim = H["r"] * (1 + 0.10 * np.sin(2 * A + 1.0) + 0.06 * np.sin(3 * A + 0.4) + 0.03 * np.sin(7 * A))
    X, Y = H["x"] + rim * T * np.cos(A), H["y"] + 0.92 * rim * T * np.sin(A)
    base = G.under(H["x"] - 0.7, H["x"] + 0.7, H["y"] - 0.62, H["y"] + 0.62, 45) + 0.0006
    prof = H["h"] * (1 - T) ** 1.12 * (1 - 0.35 * np.exp(-(T / 0.13) ** 2) * 0.6)
    bump = 0.010 * np.sin(19 * X + 3 * np.sin(13 * Y)) * np.sin(17 * Y + 2 * np.sin(11 * X)) + 0.006 * np.sin(41 * X + 9 * Y) * np.sin(37 * Y)
    Zs = base + np.maximum(prof + bump * np.minimum(1, 6 * (1 - T)) * (T > 0.02), 0.0) + 0.003 * (T < 1)
    fall = (Q.Z_YARD - L.KERB) / (Q.PASS["x1"] - Q.PASS["x0"])
    Zs += Q_z(H["x"]) + 0.0006 - base + fall * (X - H["x"])
    b.sheet(np.stack([X, Y, Zs], -1), "sand", flip=True, uvoff=False)
    b.obj("site_sand", coll)
    # setts taken up, thrown on a heap
    b = MB(805)
    c, T = np.array([STONES["x"], STONES["y"], Q_z(STONES["x"]) + 0.0003]), ry(-math.atan(fall))
    for t in POSE["stones"]:
        h = np.array(t[0:3])
        M = np.array(Quaternion(t[6:10]).to_matrix())
        b.box(T @ np.array(t[3:6]) + c, tuple(h), "sett_loose", r=0.007, R=T @ M, tint=float(r.normal(0, 1)))
    b.seat([(i, i + 1) for i in range(len(b.V))], G.T, heap=True)        # they were tipped with sharp corners and are worn round
    b.obj("site_setts", coll)


def Q_z(x):
    """Crowns of the setts in the passage."""
    return L.KERB + (Q.Z_YARD - L.KERB) * (x - Q.PASS["x0"]) / (Q.PASS["x1"] - Q.PASS["x0"])


def build(coll):
    POSE = json.load(open(POSES))
    G, GP = Ground(["lane"]), Ground(["passage"])
    S1, S2, S3 = Stall("stall1", -1), Stall("stall2", 1), Stall("stall3", -1)
    table(S1, G, coll, "cloth_green", 610)
    awning(S1, G, coll, "stall_green", 612)
    crates(S1, coll, POSE, 620, 0.075)
    scales(S1, coll, S1.W - 0.27, 0.27, 0.10)
    bananas(S1, coll, ((1.62, 0.17, 0.5),), 660)
    spare(S1, G, coll, 0.36 + 0.50, 0.50, 2, 670)
    spare(S1, G, coll, S1.W - 0.80, 0.50, 3, 677)
    table(S2, G, coll, "cloth_check", 710)
    awning(S2, G, coll, "stall_cream", 712)
    crates(S2, coll, POSE, 720, 0.075)
    pumpkins(S2, coll, POSE, S2.W - 0.345, 0.27, 750)
    paper_bags(S1, coll, 1.60, 0.40, 763)
    hung_bags(S2, coll, S2.W - 0.043, S2.D - 0.105, S2.top + 0.56, 765)
    stand_bag(S1, coll, 1.60, 0.61, 0.12, 766)
    spare(S2, G, coll, S2.W - 0.82, 0.50, 3, 770)
    spare(S2, G, coll, 0.84, 0.50, 2, 777)
    table(S3, G, coll, "cloth_grey", 810)
    awning(S3, G, coll, "stall_blue", 812)
    flowers(S3, coll)
    spare(S3, G, coll, 0.86, 0.50, 2, 870)
    site(coll, POSE, GP)


if __name__ == "__main__":
    if "--fruit" in sys.argv:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        write_fruit()
