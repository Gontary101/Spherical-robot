"""
CAD robot (mk3/out/robot.glb + robot.json, written by cad/mesh.py) -> Blender objects in robot axes with real materials.
Materials are chosen by the part's `look` key and its name, textured in the part's own metric coordinates (3-D procedural,
so nothing needs a uv map): machining marks, bead blast, anodising worn at the edges, handling smudges, dust.
"""
import json
import math
import os
import re

import bpy
import numpy as np
from mathutils import Matrix, Vector

import filmspec as FS  # noqa: E402

# look -> base colour (linear), metallic, roughness, then options:
#   grain (m, depth) bead blast / print / moulding texture; turned / milled: tool marks; wear: colour under the finish; dust; smudge; coat
ALU = (.77, .775, .785)
LOOK = {
    "alu":         dict(c=ALU, m=1, r=.27, tool=True, smudge=.10, dust=.05),
    "alu_dark":    dict(c=(.017, .018, .020), m=.35, r=.44, grain=(.00010, .000012), wear=(.55, .55, .56), smudge=.10, dust=.10),
    "motor":       dict(c=(.016, .0165, .018), m=.35, r=.40, grain=(.00012, .000010), wear=(.5, .5, .51), smudge=.08, dust=.08),
    "motor_black": dict(c=(.016, .0165, .018), m=.35, r=.40, grain=(.00012, .000010), wear=(.5, .5, .51), smudge=.08, dust=.08),
    "steel":       dict(c=(.56, .57, .58), m=1, r=.30, smudge=.12, dust=.05),
    "brass":       dict(c=(.72, .52, .22), m=1, r=.30, smudge=.10),
    "rubber":      dict(c=(.024, .0242, .0253), m=0, r=.78, grain=(.0011, .00004), spec=.40, tread=True),
    "tyre":        dict(c=(.019, .019, .020), m=0, r=.80, grain=(.0010, .00006), dust=.45, spec=.35),
    "tpu":         dict(c=(.026, .026, .028), m=0, r=.62, grain=(.0004, .00002), dust=.25),
    "nylon":       dict(c=(.030, .031, .033), m=0, r=.68, grain=(.00022, .00003), dust=.12, sheen=.15),
    "nylon_light": dict(c=(.62, .62, .60), m=0, r=.60, grain=(.00022, .00003), dust=.12),
    "carbon":      dict(c=(.018, .018, .020), m=.1, r=.35, weave=True, coat=.6),
    "battery":     dict(c=(.022, .023, .025), m=0, r=.46, grain=(.0006, .00003), dust=.12),
    "lidar_white": dict(c=(.62, .63, .63), m=0, r=.42, grain=(.0003, .00001), dust=.08),
    "white":       dict(c=(.70, .70, .69), m=0, r=.45, dust=.10),
    "orange":      dict(c=(.80, .14, .010), m=0, r=.42, grain=(.0003, .00001), dust=.10),
    "red":         dict(c=(.52, .012, .010), m=0, r=.35, dust=.06),
    "pcb":         dict(c=(.006, .075, .035), m=0, r=.40, coat=.7, pcb=True),
    "cap":         dict(c=(.0125, .013, .014), m=0, r=.36, spec=.42, smudge=.13, dust=.07, grain=(.0007, .000011), scuff=True),     # thermoformed polycarbonate, satin side out
    "foam":        dict(c=(.045, .046, .05), m=0, r=.85, grain=(.0022, .00012), dust=.05),                             # expanded polypropylene
    "glass":       dict(c=(.004, .005, .008), m=0, r=.035, film=430, bevel=0),
    "led":         dict(c=(1, .78, .50), m=0, r=.35, glow=9.0, bevel=0),
    "polycarb":    dict(c=(.96, .97, .98), m=0, r=.03, clear=True, bevel=0),
}
# The light line at the most the body allows (3.4 W/m): strip of 576 lm/m at 8 W/m (vendor), 0.8 through the milky silicone, 3 mm wide, even in all directions: 20,800 cd/m2. In town one unit of light is 7,600 lux
# (sky.TOTAL = 6.1 on open ground, 46,000 lux with the sun 27 degrees high), so 2.7 units, divided by the brightness of its colour (.81). In the workshop (taken as 1,000 lux, 60 times darker) the line is DIMMED, a real setting of the robot: 9 there is about 0.15 W/m.
GLOW = dict(campus=3.4, studio=9.0)
TURNED = re.compile(r"hub|shaft|snout|ring|flange|bearing|spacer|pin|axle|pulley|bush")


def _dim(shape_scale):
    return shape_scale


BEVEL = True                                                    # rounded edges of 0.5 mm, traced by rays: only when the camera is near enough to show them (blender_film.load_shot)


def material(look, name=""):
    k = LOOK.get(look, dict(c=(.35, .35, .36), m=0, r=.5)); turned = bool(k.get("tool") and TURNED.search(name)); axis_x = name.startswith("arm_pivot_x")
    key = f"R_{look}{'_turned' if turned else ''}"
    if key in bpy.data.materials: return bpy.data.materials[key]
    m = bpy.data.materials.new(key); m.use_nodes = True; nt = m.node_tree; N, L = nt.nodes, nt.links; b = N["Principled BSDF"]
    tc = N.new("ShaderNodeTexCoord").outputs["Object"]

    def op(o, a, bb=0.0, c=0.0, clamp=False):
        n = N.new("ShaderNodeMath"); n.operation, n.use_clamp = o, clamp
        for i, v in enumerate((a, bb, c)):
            if isinstance(v, (int, float)): n.inputs[i].default_value = v
            else: L.new(v, n.inputs[i])
        return n.outputs[0]

    def noise(size, detail=2.0, rough=.5, stretch=None):
        n = N.new("ShaderNodeTexNoise"); n.inputs["Scale"].default_value = 1.0 / size; n.inputs["Detail"].default_value = detail; n.inputs["Roughness"].default_value = rough; v = tc
        if stretch: mp = N.new("ShaderNodeMapping"); mp.inputs["Scale"].default_value = stretch; L.new(tc, mp.inputs[0]); v = mp.outputs[0]
        L.new(v, n.inputs["Vector"]); return n.outputs[0]

    def ramp(x, lo, hi): return op("SMOOTHSTEP" if False else "MULTIPLY_ADD", x, 1 / (hi - lo), -lo / (hi - lo), True)

    def mix(f, a, bb):
        n = N.new("ShaderNodeMix"); n.data_type = "RGBA"; L.new(f, n.inputs[0]) if not isinstance(f, (int, float)) else setattr(n.inputs[0], "default_value", f)
        for i, v in ((6, a), (7, bb)):
            if isinstance(v, tuple): n.inputs[i].default_value = (*v, 1)
            else: L.new(v, n.inputs[i])
        return n.outputs[2]
    if k.get("clear"):                                           # thin-walled clear sheet: reflection of both faces, straight transmission
        N.remove(b); out = N["Material Output"]; f = N.new("ShaderNodeFresnel"); f.inputs[0].default_value = 1.585; g = N.new("ShaderNodeBsdfGlossy"); t = N.new("ShaderNodeBsdfTransparent"); mx = N.new("ShaderNodeMixShader")
        t.inputs[0].default_value = (*k["c"], 1); sm = ramp(noise(.03, 4), .45, .75); L.new(op("MULTIPLY_ADD", sm, .10, .025), g.inputs["Roughness"])
        L.new(op("MULTIPLY", f.outputs[0], 1.5, clamp=True), mx.inputs[0]); L.new(t.outputs[0], mx.inputs[1]); L.new(g.outputs[0], mx.inputs[2]); L.new(mx.outputs[0], out.inputs[0]); return m
    # fine scratches round the five screws of the wheel cover (the driver slips), a few anywhere else (cloth and sand): lines a quarter of a millimetre wide
    sc = None
    if k.get("scuff"):
        rs_, ph = k.get("screws", (.15, 0.0)); sx = N.new("ShaderNodeSeparateXYZ"); L.new(tc, sx.inputs[0]); X, _, Z = sx.outputs; rr = op("SQRT", op("ADD", op("MULTIPLY", X, X), op("MULTIPLY", Z, Z)))
        a = op("WRAP", op("SUBTRACT", op("ARCTAN2", Z, X), ph), math.pi / 5, -math.pi / 5); d = op("SQRT", op("ADD", op("POWER", op("SUBTRACT", rr, rs_), 2.0), op("POWER", op("MULTIPLY", a, rs_), 2.0)))
        near = op("POWER", op("SUBTRACT", 1.0, op("DIVIDE", d, .034), clamp=True), 1.3)

        def lines(turn, thr):
            mp = N.new("ShaderNodeMapping"); mp.inputs["Rotation"].default_value = (0, turn, 0); mp.inputs["Scale"].default_value = (1 / .022, 1 / .022, 1 / .00045); L.new(tc, mp.inputs[0])
            n = N.new("ShaderNodeTexNoise"); n.inputs["Scale"].default_value = 1; n.inputs["Detail"].default_value = 0; n.inputs["Distortion"].default_value = .25; L.new(mp.outputs[0], n.inputs["Vector"]); return op("MULTIPLY_ADD", n.outputs[0], 1 / .05, -thr / .05, True)
        close = op("MAXIMUM", lines(.5, .69), op("MAXIMUM", lines(1.7, .70), lines(2.6, .69))); far = op("MULTIPLY", op("MAXIMUM", lines(.95, .775), lines(2.1, .78)), .55); sc = op("MAXIMUM", op("MULTIPLY", close, near), far)
    # height field in metres -> bump
    h = None
    if k.get("grain"): s, d = k["grain"]; h = op("MULTIPLY", noise(s, 1), d)
    if k.get("tool"):
        sx = N.new("ShaderNodeSeparateXYZ"); L.new(tc, sx.inputs[0]); X, Y, Z = sx.outputs
        if turned: q = op("ADD", op("SQRT", op("ADD", op("MULTIPLY", X, X), op("MULTIPLY", Z, Z))), Y)                       # feed marks: rings on faces, bands on cylinders
        else: q = op("ADD", op("MULTIPLY", X, .83), op("ADD", op("MULTIPLY", Z, .55), op("MULTIPLY", Y, .35)))
        q = op("ADD", q, op("MULTIPLY", noise(.004, 1), .00004)); h = op("ADD", op("MULTIPLY", op("SINE", op("MULTIPLY", q, 2 * math.pi / .00018)), .0000035), op("MULTIPLY", noise(.0009, 2, stretch=(1, .06, 1)), .000004))
        b.inputs["Anisotropic"].default_value = .55 if turned else .35
        if turned: tg = N.new("ShaderNodeTangent"); tg.direction_type, tg.axis = "RADIAL", "Y"; L.new(tg.outputs[0], b.inputs["Tangent"])
    nrm = None
    if k.get("bevel", 1) and BEVEL:
        bv = N.new("ShaderNodeBevel"); bv.samples = 3; bv.inputs["Radius"].default_value = .0005; nrm = bv.outputs[0]
    if h is not None:
        bp = N.new("ShaderNodeBump"); bp.inputs["Strength"].default_value = 1.0; bp.inputs["Distance"].default_value = 1.0; L.new(h, bp.inputs["Height"])
        if nrm: L.new(nrm, bp.inputs["Normal"])
        nrm_ = bp.outputs[0]
    else: nrm_ = nrm
    if nrm_: L.new(nrm_, b.inputs["Normal"])
    # colour: finish, wear at the edges, dust
    col, metal, rough = k["c"], k["m"], k["r"]; var = noise(.02, 5, .6)
    cs = mix(op("MULTIPLY", ramp(var, .3, .75), .5), tuple(col), tuple(min(1, x * (1.10 if metal == 1 else 1.7)) for x in col))
    rs = op("MULTIPLY_ADD", ramp(noise(.012, 5, .65), .35, .75), k.get("smudge", .06), rough); ms = float(metal)
    if k.get("weave"):
        ck = N.new("ShaderNodeTexChecker"); ck.inputs["Scale"].default_value = 1 / .004; L.new(tc, ck.inputs[0]); cs = mix(ck.outputs[1], cs, (.045, .046, .05))
    if k.get("pcb"):
        br = N.new("ShaderNodeTexBrick"); br.inputs["Scale"].default_value = 160; L.new(tc, br.inputs[0]); cs = mix(ramp(noise(.0022, 0), .56, .58), cs, (.01, .13, .06))
    if k.get("wear") and nrm is not None:
        ge = N.new("ShaderNodeNewGeometry"); dt = N.new("ShaderNodeVectorMath"); dt.operation = "DOT_PRODUCT"; L.new(nrm, dt.inputs[0]); L.new(ge.outputs["Normal"], dt.inputs[1])
        ed = op("MULTIPLY", ramp(op("SUBTRACT", 1.0, dt.outputs["Value"]), .03, .12), ramp(noise(.0035, 4, .7), .54, .66)); cs = mix(ed, cs, k["wear"]); ms = op("MAXIMUM", ed, ms); rs = op("MULTIPLY_ADD", ed, -.1, rs)
    if k.get("tread"):                                          # radius from the ball's centre: crowns at the outline, grooves below it
        ln = N.new("ShaderNodeVectorMath"); ln.operation = "LENGTH"; at = N.new("ShaderNodeAttribute"); at.attribute_name = "crown"; crown = at.outputs["Fac"]
        patch = ramp(noise(.05, 5, .6), .30, .70); groove = op("SUBTRACT", 1.0, crown); du = op("MULTIPLY", op("MULTIPLY_ADD", groove, .17, .012), op("MULTIPLY_ADD", patch, .75, .25))
        speck = ramp(noise(.0032, 3, .7), .60, .72); du = op("MAXIMUM", du, op("MULTIPLY", speck, op("MULTIPLY_ADD", groove, .13, .02)))
        cs = mix(du, cs, (.20, .192, .178)); pol = op("MULTIPLY", crown, ramp(noise(.018, 4, .6), .35, .8)); rs = op("ADD", op("MULTIPLY_ADD", pol, -.24, rs), op("MULTIPLY", du, .15))
    if sc is not None: cs = mix(op("MULTIPLY", sc, .55), cs, (.11, .112, .115)); rs = op("MULTIPLY_ADD", sc, .22, rs, True)
    if k.get("dust"):
        ge = N.new("ShaderNodeNewGeometry"); sn = N.new("ShaderNodeSeparateXYZ"); L.new(ge.outputs["Normal"], sn.inputs[0]); up = op("MULTIPLY_ADD", op("MAXIMUM", sn.outputs[2], 0.0), .6, .4)
        du = op("MULTIPLY", op("MULTIPLY", ramp(noise(.03, 6, .68), .32, .78), up), k["dust"]); cs = mix(du, cs, (.30, .27, .23)); rs = op("MULTIPLY_ADD", du, .5, rs, True); ms = op("MULTIPLY", ms, op("SUBTRACT", 1.0, du)) if metal else ms
    L.new(cs, b.inputs["Base Color"]); L.new(rs, b.inputs["Roughness"])
    if isinstance(ms, float): b.inputs["Metallic"].default_value = ms
    else: L.new(ms, b.inputs["Metallic"])
    b.inputs["Specular IOR Level"].default_value = k.get("spec", .5); b.inputs["Coat Weight"].default_value = k.get("coat", 0); b.inputs["Coat Roughness"].default_value = .08; b.inputs["Sheen Weight"].default_value = k.get("sheen", 0)
    if k.get("film"): b.inputs["Thin Film Thickness"].default_value = k["film"]; b.inputs["Thin Film IOR"].default_value = 1.38; b.inputs["IOR"].default_value = 1.62
    if k.get("glow"): b.inputs["Emission Color"].default_value = (*k["c"], 1); b.inputs["Emission Strength"].default_value = k["glow"]
    return m


def shell_standin(col):
    """While the CAD has no outer shell: treaded hemispheres, caps, rings and belt on the outline of spec.py."""
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
    import spec as SP
    P = np.array(SP.wheel_profile(4, 40)) / 1000; meta, parts = {}, {}; cum = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]

    def at(s, d=0.0):                                             # outline point at arc length s, sunk by d along the normal
        p = np.array([np.interp(s, cum, P[:, i]) for i in (0, 1)]); q = np.array([np.interp(s + 1e-3, cum, P[:, i]) for i in (0, 1)]) - np.array([np.interp(s - 1e-3, cum, P[:, i]) for i in (0, 1)])
        q = q / np.linalg.norm(q); return p + d * np.array([-q[1], q[0]])

    def add(name, v, f, look, body, smooth=True):
        me = bpy.data.meshes.new(name); me.from_pydata([tuple(x) for x in v], [], f); me.validate(); me.shade_auto_smooth(angle=.6) if False else [setattr(p, "use_smooth", smooth) for p in me.polygons]
        me.materials.append(material(look, name)); o = bpy.data.objects.new(name, me); col.objects.link(o); parts[name] = o; meta[name] = dict(body=body, sub="wheel", kind="custom", look=look, count=1, centre=[0, float(np.mean([x[1] for x in v])), 0])

    def lathe(name, prof, look, body, s=1, n=240, a0=0.0, a1=2 * math.pi):
        prof = np.asarray(prof, float); full = a1 - a0 > 6.28; a = np.linspace(a0, a1, n, endpoint=not full); m = len(prof); v = np.stack([prof[:, None, 0] * np.cos(a), np.broadcast_to(s * prof[:, None, 1], (m, n)), prof[:, None, 0] * np.sin(a)], -1).reshape(-1, 3)
        add(name, v, [(i * n + j, i * n + (j + 1) % n, (i + 1) * n + (j + 1) % n, (i + 1) * n + j)[::-s] for i in range(m - 1) for j in range(n if full else n - 1)], look, body)
    s_cap = float(np.interp(-SP.CAP_R / 1000, -P[:, 0], cum)); depth, NB = .009, 34
    rows = [(cum[2] + .002, .052, .30), (.058, .118, -.0), (.124, .190, 0), (.196, s_cap - .012, 0)]; rows = [(a, min(b, s_cap - .012)) for a, b, _ in rows if a < s_cap - .02]
    for s, sd in ((1, "L"), (-1, "R")):
        w = "wheel" + sd; lathe("carcass_" + sd, [at(x, -depth) for x in np.linspace(cum[1], s_cap - .004, 60)], "rubber", w, s)
        v, f = [], []
        for r, (a, b) in enumerate(rows):
            for k in range(NB):
                k0 = (k + .5 * (r % 2)) * 2 * math.pi / NB; wd = 2 * math.pi / NB * (.62 if r < 3 else .58); n0 = len(v); G = 7
                for top in (0.0, -depth - .001):
                    for i in range(G):
                        x = a + (b - a) * i / (G - 1); sk = .62 * (x - a) / .30 + .10 * r
                        for j in range(G): p = at(x, top); c = k0 + sk * 1.35 + wd * (j / (G - 1) - .5); v.append((p[0] * math.cos(c), s * p[1], p[0] * math.sin(c)))
                q = lambda i, j, t: n0 + t * G * G + i * G + j; F_ = [(q(i, j, 0), q(i, j + 1, 0), q(i + 1, j + 1, 0), q(i + 1, j, 0)) for i in range(G - 1) for j in range(G - 1)]
                for i in range(G - 1): F_ += [(q(i, 0, 1), q(i, 0, 0), q(i + 1, 0, 0), q(i + 1, 0, 1)), (q(i, G - 1, 0), q(i, G - 1, 1), q(i + 1, G - 1, 1), q(i + 1, G - 1, 0)), (q(0, i, 0), q(0, i, 1), q(0, i + 1, 1), q(0, i + 1, 0)), (q(G - 1, i, 1), q(G - 1, i, 0), q(G - 1, i + 1, 0), q(G - 1, i + 1, 1))]
                f += [t[::-s] for t in F_]
        add("tread_" + sd, v, f, "rubber", w, smooth=False)
        rr = SP.CAP_R / 1000; yr = at(s_cap)[1]; lathe("ring_" + sd, [(rr + .0055 * math.cos(t), yr - .001 + .0055 * math.sin(t)) for t in np.linspace(-.6, math.pi + .6, 12)], "white", w, s)
        lathe("cap_" + sd, [at(x) for x in np.linspace(s_cap + .008, cum[-1] - 1e-4, 40)], "nylon", w, s)
        lathe("led_" + sd, [(SP.BELT_R / 1000 + d, y) for d, y in ((-.004, .0615), (.0008, .0615), (.0008, .0645), (-.004, .0645))], "led", "base", s, a0=2.55, a1=2 * math.pi + .59)
    lathe("belt", [(SP.BELT_R / 1000 - (.006 if abs(y) > .0600 else 0), y) for y in np.linspace(-.066, .066, 23)], "nylon", "base", 1, a0=2.55, a1=2 * math.pi + .59)
    return meta, parts


SEEN_CELL = .008                                                   # m: triangles this close to a place that was seen, and facing the same way, stay


def visible(folder, parts, meta, pivots):
    """{part: mask of its triangles that can be seen from outside in any pose}: rays from all around against the whole robot with its arms
    stowed, half open and down, and the mast up. Parts that nobody can see are missing. Kept in out/visible.npz per robot file."""
    import hashlib
    from mathutils.bvhtree import BVHTree
    here = os.path.dirname(os.path.abspath(__file__)); f = os.path.join(here, "out", "visible.npz"); key = hashlib.sha1(open(os.path.join(folder, "robot.glb"), "rb").read()).hexdigest()[:16] + f"_{SEEN_CELL}_{len(parts)}"
    try:
        with np.load(f) as Z:
            if str(Z["robot"]) == key: return {str(n): np.unpackbits(Z[f"m{i}"])[:c].astype(bool) for i, (n, c) in enumerate(zip(Z["names"], Z["counts"]))}
    except (FileNotFoundError, KeyError, ValueError): pass
    geo = {}
    for n, o in parts.items():
        me = o.data; v = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", v); t = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", t); geo[n] = v.reshape(-1, 3), t.reshape(-1, 3)
    R = np.random.default_rng(1); names = list(geo); first = np.cumsum([0] + [len(geo[n][1]) for n in names]); own = np.repeat(np.arange(len(names)), np.diff(first)); hit, at = [], []
    V0 = np.concatenate([geo[n][0] for n in names]); off = np.cumsum([0] + [len(geo[n][0]) for n in names]); F = np.concatenate([geo[n][1] + off[i] for i, n in enumerate(names)])
    for arm, mast in ((0, 0), (90, .15), (185, .3), (215, 0)):
        V = V0.copy()
        for i, n in enumerate(names):
            b = meta[n]["body"]; k = slice(off[i], off[i + 1])
            if b.startswith(("arm", "tip")):                      # front arm over the top to the front, rear arm mirrored
                s = 1 if b.rstrip("i").endswith("F") else -1; a = math.radians(arm) * s; c = np.array(pivots["armF" if s > 0 else "armR"]); M = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]); V[k] = (V[k] - c) @ M.T + c
            elif b == "mast": V[k] += [0, 0, mast]
        T = BVHTree.FromPolygons(V.tolist(), F.tolist(), all_triangles=True); m = 160000; d = R.normal(size=(m, 3)); d /= np.linalg.norm(d, axis=1, keepdims=True); d[:, 2] = np.maximum(d[:, 2], -.45)
        q = R.normal(size=(m, 3)); q *= (.40 * R.uniform(size=m) ** (1 / 3) / np.linalg.norm(q, axis=1))[:, None]; g, w = [], []
        for x, y in zip((q + 2.5 * d).tolist(), (-d).tolist()):
            h = T.ray_cast(Vector(x), Vector(y))
            if h[2] is not None: g.append(h[2]); w.append(h[0][:])
        g, w = np.array(g), np.array(w); A, B, C = (V[F[g, i]] for i in range(3)); e1, e2, p = B - A, C - A, w - A                 # the same place on the part at home
        d11, d12, d22, dp1, dp2 = ((a_ * b_).sum(1) for a_, b_ in ((e1, e1), (e1, e2), (e2, e2), (p, e1), (p, e2))); D = np.maximum(d11 * d22 - d12 * d12, 1e-30); u, v = (d22 * dp1 - d12 * dp2) / D, (d11 * dp2 - d12 * dp1) / D
        hit.append(g); at.append(V0[F[g, 0]] * (1 - u - v)[:, None] + V0[F[g, 1]] * u[:, None] + V0[F[g, 2]] * v[:, None])
    hit, at = np.concatenate(hit), np.concatenate(at); nor = np.cross(V0[F[:, 1]] - V0[F[:, 0]], V0[F[:, 2]] - V0[F[:, 0]]); nor /= np.maximum(np.linalg.norm(nor, axis=1, keepdims=True), 1e-20); mid = V0[F].mean(1); K = {}
    code = lambda i, c, side: ((i.astype(np.int64) * 256 + c[:, 0] + 128) * 256 + c[:, 1] + 128) * 256 * 6 + (c[:, 2] + 128) * 6 + side
    for i, n in enumerate(names):
        h = own[hit] == i; k = np.arange(first[i], first[i + 1])
        if h.sum() < 2: continue
        keep = np.zeros(len(k), bool); keep[np.unique(hit[h]) - first[i]] = True; c = np.floor(at[h] / SEEN_CELL).astype(int); N = nor[hit[h]]; S = []
        for ax in range(6):
            ok = N[:, ax % 3] * (1 if ax < 3 else -1) > -.2
            for dx in np.ndindex(3, 3, 3): S.append(code(np.zeros(ok.sum(), int), c[ok] + np.array(dx) - 1, ax))
        side = np.argmax(np.c_[nor[k], -nor[k]], 1); keep |= np.isin(code(np.zeros(len(k), int), np.floor(mid[k] / SEEN_CELL).astype(int), side), np.unique(np.concatenate(S)))
        K[n] = np.ones(len(k), bool) if meta[n]["look"] in ("glass", "polycarb") else keep
    os.makedirs(os.path.dirname(f), exist_ok=True); np.savez(f, robot=key, names=np.array(list(K)), counts=[len(m) for m in K.values()], **{f"m{i}": np.packbits(m) for i, m in enumerate(K.values())}); return K


def cut(o, keep):
    """Leave out the triangles that are not in the mask."""
    import bmesh
    if keep.all(): return
    no = np.empty(3 * len(o.data.loops), np.float32); o.data.corner_normals.foreach_get("vector", no); b = bmesh.new(); b.from_mesh(o.data); b.faces.ensure_lookup_table()
    bmesh.ops.delete(b, geom=[b.faces[i] for i in np.flatnonzero(~keep)], context="FACES"); b.to_mesh(o.data); b.free()
    o.data.normals_split_custom_set(no.reshape(-1, 3, 3)[keep].reshape(-1, 3).tolist()); o.data.update()


def merge(parts, meta, keep):
    """Film version: what nobody can see is dropped, the rest joined per body and material (keep: from visible(); None: whole part)."""
    G = {}; n0 = sum(len(o.data.polygons) for o in parts.values())
    for n, o in parts.items():
        if n in keep:
            own = n if n.startswith(("crown_pad", "arm_detent_plunger")) or n == "pinion" else ""            # the tread's blocks, the sprung balls and the mast's pinion move on their own
            if keep[n] is not None and not n.startswith("arm_detent") and n != "pinion": cut(o, keep[n])
            G.setdefault((meta[n]["body"] + ("i" if meta[n]["body"].startswith("tip") and n.endswith("1") else ""), o.material_slots[0].material.name, own), []).append((n, o))       # tread blocks stay apart: touch.Rubber flattens those on the ground
        else: bpy.data.objects.remove(o)
    P, M = {}, {}
    for (b, m, own), L in G.items():
        obs = [o for _, o in L]
        if len(obs) > 1:
            with bpy.context.temp_override(active_object=obs[0], object=obs[0], selected_objects=obs, selected_editable_objects=obs): bpy.ops.object.join()
        n = own or f"{b}_{m}"; obs[0].name = n + ("1" if b.endswith("i") else ""); P[obs[0].name] = obs[0]; M[obs[0].name] = dict(meta[L[0][0]], count=len(L))
    bpy.data.batch_remove([m for m in bpy.data.meshes if not m.users]); print(f"robot: {len(parts)} nodes, {len(keep)} visible, {len(P)} objects, {n0} -> {sum(len(o.data.polygons) for o in P.values())} triangles", flush=True)
    return M, P


def two_wheels(parts, meta, tips):
    """The screws of an omni tip's second wheel become a part of their own, ..._1, which turns with that wheel (filmspec.inner). In one node with the others they would sweep through its plates."""
    for t in tips:
        y, side = FS.inner(meta, t)
        for n in [n for n in parts if n.startswith("fasteners") and meta[n]["body"] == t]:
            o = parts[n]; me = o.data; v = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", v); i = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", i); q = (v.reshape(-1, 3)[i, 1].reshape(-1, 3) - y) * side
            if ((q.min(1) < 0) & (q.max(1) > 0)).any(): raise SystemExit(f"{n}: a screw reaches from one wheel of {t} into the other")
            w = o.copy(); w.data = me.copy(); w.name = n + "_1"; cut(o, q[:, 0] < 0); cut(w, q[:, 0] > 0); [c.objects.link(w) for c in o.users_collection]; parts[w.name] = w; meta[w.name] = dict(meta[n])


def load(folder, col, _=None, film=False, tips=()):
    if not os.path.exists(os.path.join(folder, "robot.glb")):
        folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "robot_test")
    J = json.load(open(os.path.join(folder, "robot.json"))); meta, parts = dict(J["nodes"]), {}
    before = set(bpy.data.objects); bpy.ops.import_scene.gltf(filepath=os.path.join(folder, "robot.glb"), merge_vertices=False); new = [o for o in bpy.data.objects if o not in before]
    C = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)       # the importer turned (x, y, z) into (x, -z, y): undo it, the file is z up
    old = set(); LOOK["cap"].pop("screws", None)
    for o in [o for o in new if o.type == "MESH"]:
        n = o.name if o.name in meta else o.name.rsplit(".", 1)[0] if o.name.rsplit(".", 1)[0] in meta else o.parent.name if o.parent and o.parent.name in meta else None
        if n is None: print("unknown node", o.name); continue
        W = np.array(o.matrix_world); me = o.data; co = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", co); co = (co.reshape(-1, 3) @ W[:3, :3].T + W[:3, 3]) @ C.T
        no = np.empty(3 * len(me.loops)); me.loops.foreach_get("normal", no) if hasattr(me.loops[0], "normal") else None
        me.vertices.foreach_set("co", co.ravel()); o.parent = None; o.matrix_world = Matrix(); old |= {s.material for s in o.material_slots if s.material}
        if me.has_custom_normals:
            no = no.reshape(-1, 3) @ W[:3, :3].T @ C.T
            if meta[n]["look"] == "cap":                          # a true sphere: reflections must not show the triangles
                vi = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", vi); r = co[vi]; r = r / np.maximum(np.linalg.norm(r, axis=1, keepdims=True), 1e-9); d = (no * r).sum(1); no = np.where((abs(d) > .97)[:, None], np.sign(d)[:, None] * r, no)
            me.normals_split_custom_set(no.tolist())
        if meta[n]["look"] == "cap" and "screws" not in LOOK["cap"]:      # the screw holes: the points inside the rim, five times round the axle
            q = np.hypot(co[:, 0], co[:, 2]); w = np.arctan2(co[:, 2], co[:, 0]); i = (q > .8 * q.max()) & (q < q.max() - .0025); z = np.exp(5j * w[i]).mean() if i.sum() > 20 else 0
            if abs(z) > .5: LOOK["cap"]["screws"] = float(np.median(q[i])), float(np.angle(z) / 5)
        me.materials.clear(); me.materials.append(material(meta[n]["look"], n)); me.update(); parts[n] = o; o.name = n
        for c in list(o.users_collection): c.objects.unlink(o)
        col.objects.link(o)
    for o in new:
        if o.name not in parts and o not in parts.values(): bpy.data.objects.remove(o)
    for m in old: m.users == 0 and bpy.data.materials.remove(m)
    if not any(meta[n]["body"].startswith("wheel") and np.linalg.norm([max(abs(c[i]) for c in o.bound_box) for i in (0, 2)]) > .27 for n, o in parts.items()): a, b = shell_standin(col); meta.update(a); parts.update(b)
    for n, o in parts.items():
        if meta[n]["look"] == "rubber": crown(o)
    two_wheels(parts, meta, tips)
    if film: return merge(parts, meta, {**visible(folder, parts, meta, J["pivots"]), **{n: None for n in parts if n not in J["nodes"] and not n.endswith("_1")}})
    return {n: meta[n] for n in parts}, parts


def crown(o):
    """Point attribute `crown`: 1 on the tread's outer surface, 0 at the bottom of the grooves (distance to the outline of spec.py)."""
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
    import spec as SP
    me = o.data; co = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3) * 1000
    P = np.array(SP.wheel_profile(4, 40)); q = np.stack([np.hypot(co[:, 0], co[:, 2]), abs(co[:, 1])], 1); d = np.full(len(q), 1e9)
    for a, b in zip(P[:-1], P[1:]): t = np.clip(((q - a) @ (b - a)) / max(1e-9, (b - a) @ (b - a)), 0, 1); d = np.minimum(d, np.hypot(*(q - a - t[:, None] * (b - a)).T))
    at = me.attributes.new("crown", "FLOAT", "POINT"); at.data.foreach_set("value", np.clip(1 - (d - .8) / 5.0, 0, 1).astype(np.float32))
