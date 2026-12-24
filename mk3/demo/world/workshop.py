"""The workshop in which the robot is built: scene of the shots home, inside, end. A file of its own, so that the world (campus.blend) stays as it is.

    python3 workshop_prep.py                             pictures of the floor and of the drawings (numpy, scipy, pillow), once
    <bpy python> workshop.py [out/workshop.blend]        collections `studio` (the workshop) and `campus` (empty); robot parts from mk3/out/robot.glb

Same room, middle (S), floor height and wall marks as studio.py. Nothing new stands within 1.5 m of the robot's path; everything rests on something.
"""
import json
import math
import os
import sys

import bpy
import mathutils
import numpy as np
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "film")]
import bl                                                    # noqa: E402
import studio                                                # noqa: E402  (materials of the walls, S)
import town                                                  # noqa: E402
import units                                                 # noqa: E402, F401  (materials)
from bl import MB, pbr, plain                                # noqa: E402

S = studio.S
X0, X1, Y0, Y1, H = S[0] - 5.0, S[0] + 4.6, -5.0, 5.0, 4.2
ROBOT = os.path.join(HERE, "..", "..", "out")

# groups of robot parts: name -> (nodes of robot.json, look instead of the robot's own)
SEG = "shell{0}_L web{0}_L side_pad{0}_L crown_pad{0}_L"
GROUPS = dict(
    wheel=(" ".join(["shaft_L hub_L bearing0_L bearing1_L bearing2_L vring_L disc_L star_L edge_ring_L fasteners_wheel_wheelL_brass fasteners_wheel_wheelL_steel"]
                    + [SEG.format(i) for i in range(10)] + [f"stop_strip{i}_L" for i in range(10)] + [f"white_ring{i}_L" for i in range(5)]), None),
    cap=("cap_L", None),
    segment=(SEG.format(0), None),
    shell=("shell0_L web0_L", "print"),
    pad=("crown_pad0_L", None),
    drive=("drive_L snout_L circlip_L", None),
    pack=("pack_floor_L pack_frame_L pack_window_L holder_in_L holder_out_L cells_L cell_ends_L strips_in_L strips_out_L bms_L pack_fuse_L", None),
    arm=("arm_hub_F arm_tube_F arm_tip_F arm_journal_F arm_trunnion_F fasteners_arm_armF_steel", None),
    skate=("tip_shaft_F skate_core_F0 skate_tread_F0 skate_cap_F0 tip_clutch_F0 skate_core_F1 skate_tread_F1 skate_boss_F1 skate_cap_F1 tip_clutch_F1", None),
    frame=("plate_L plate_R belly_pan deck bulkhead_F bulkhead_R rim_arch_L rim_arch_R", None),
)
plain("print_grey", (0.235, 0.235, 0.23), 0.78, noise=0.10, scale=26, bump=0.0002, bscale=900)


def parts():
    """{group: mesh}, in robot axes, metres; the robot's own materials under other names (the film brings the robot with the first ones)."""
    import robot_materials as RM
    meta = json.load(open(os.path.join(ROBOT, "robot.json")))["nodes"]
    want = {n: g for g, (names, _) in GROUPS.items() for n in names.split()}
    old = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=os.path.join(ROBOT, "robot.glb"), merge_vertices=False)
    new = [o for o in bpy.data.objects if o not in old]
    C = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)    # as robot_materials.load: the file is z up
    got = {}
    for o in new:
        if o.type != "MESH":
            continue
        n = next((q for q in (o.name, o.name.rsplit(".", 1)[0], o.parent.name if o.parent else "") if q in meta), None)
        if n in want:
            W = np.array(o.matrix_world)
            me = o.data.copy()
            co = np.empty(3 * len(me.vertices))
            me.vertices.foreach_get("co", co)
            co = (co.reshape(-1, 3) @ W[:3, :3].T + W[:3, 3]) @ C.T
            no = None
            if me.has_custom_normals:
                no = np.empty(3 * len(me.loops))
                me.loops.foreach_get("normal", no)
                no = no.reshape(-1, 3) @ W[:3, :3].T @ C.T
            me.vertices.foreach_set("co", co.ravel())
            if no is not None:
                me.normals_split_custom_set(no.tolist())
            got[n] = me
    for o in new:
        bpy.data.objects.remove(o)
    lost = [n for n in want if n not in got]
    if lost:
        print("  robot.glb has no", ", ".join(lost))
    out = {}
    for g, (names, look) in GROUPS.items():
        obs = []
        for n in names.split():
            if n in got:
                me = got[n].copy()
                me.materials.clear()
                me.materials.append(bl.mat("print_grey") if look == "print" else RM.material(meta[n]["look"], n))
                q = bpy.data.objects.new("part", me)
                if meta[n]["look"] == "rubber":
                    RM.crown(q)
                obs.append(q)
        out[g] = bl.join(obs, "part_" + g).data
    for m in bpy.data.materials:
        if m.name.startswith("R_"):
            m.name = "W_" + m.name[2:]
    return out


def _floor(m):
    """studio.py's power-floated concrete with its tyre marks and scuffs; oil and dust where there were specks of paint (workshop_prep.py)."""
    n = bl.Nodes(m)
    f, g = bl.tex_files("acg/Concrete034_2K"), bl.tex_files("ph/brushed_concrete_2k")
    v, w = n.uv(3.1), n.uv(2.3, 0.7)
    c = n.hsv(n.img(f["color"], v), s=0.6, v=0.37)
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
    uv = n.new("ShaderNodeCombineXYZ", {0: n.ramp(p.outputs[0], X0, X1), 1: n.ramp(p.outputs[1], Y0, Y1)})
    use = n.new("ShaderNodeSeparateColor", {0: n.img(os.path.join(bl.ASSETS, "derived", "workshop_floor.png"), uv.outputs[0], True, "EXTEND")})
    c = n.mix(c, (0.020, 0.019, 0.018), n.math("MULTIPLY", n.ramp(use.outputs[0], 0.34, 0.95), 0.75))
    dust = n.math("MULTIPLY", use.outputs[1], n.ramp(n.noise(5.0, detail=8, rough=0.75), 0.30, 0.70, 0.25, 1.0))
    c = n.mix(c, (0.30, 0.285, 0.26), n.math("MULTIPLY", dust, 0.55))
    r = n.math("ADD", r, n.math("MULTIPLY", dust, 0.4))
    oil = n.ramp(use.outputs[2], 0.15, 0.80)
    c = n.mix(c, (0.010, 0.008, 0.006), n.math("MULTIPLY", oil, 0.62))
    r = n.math("MULTIPLY", r, n.math("SUBTRACT", 1.0, n.math("MULTIPLY", oil, 0.72)))
    grain = n.noise(420.0, detail=2)
    c = n.mul(c, n.ramp(grain, 0.25, 0.75, 0.88, 1.12))
    nn = n.bump(n.math("MULTIPLY", grain, n.math("SUBTRACT", 0.25, n.math("MULTIPLY", oil, 0.23))), 0.0004, 0.7, n.normal(g["normal"], w, 0.25))
    n.bsdf(c, r, 0.0, n.bump(n.math("MULTIPLY", cut, -1.0), 0.003, 0.8, nn), Specular_IOR_Level=0.5)


def _sheet(k):
    def build(m):
        n = bl.Nodes(m)
        n.bsdf(n.img(os.path.join(bl.ASSETS, "derived", f"workshop_sheet{k}.png"), n.new("ShaderNodeUVMap").outputs[0], ext="EXTEND"), 0.72)
    return build


def _peg(m):
    """Perforated steel panel, light grey paint: holes of 6 mm every 25 mm."""
    n = bl.Nodes(m)
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    q = [n.math("SUBTRACT", n.math("FRACT", n.math("DIVIDE", p.outputs[k], 0.025)), 0.5) for k in (1, 2)]
    d = n.math("SQRT", n.math("ADD", n.math("MULTIPLY", q[0], q[0]), n.math("MULTIPLY", q[1], q[1])))
    hole = n.ramp(d, 0.115, 0.130, 1.0, 0.0)
    c = n.mul((0.30, 0.325, 0.32, 1.0), n.ramp(n.noise(3.0, detail=7, rough=0.7), 0.3, 0.7, 0.86, 1.06))
    n.bsdf(n.mix(c, (0.010, 0.010, 0.010), hole), 0.45, 0.0, n.bump(hole, 0.001, -0.6))


bl.MATS["work_floor"], bl.MATS["peg_panel"], bl.MATS["sheet_a"], bl.MATS["sheet_b"], bl.MATS["sheet_c"] = _floor, _peg, _sheet(0), _sheet(1), _sheet(2)
plain("work_ceiling", (0.62, 0.61, 0.58), 0.9, noise=0.03, scale=3)
plain("esd_mat", (0.020, 0.075, 0.13), 0.62, noise=0.08, scale=30, bump=0.0002, bscale=700)
plain("rag", (0.062, 0.019, 0.016), 0.95, noise=0.55, scale=14, bump=0.0004, bscale=900)
plain("tape_roll", (0.45, 0.30, 0.13), 0.5, noise=0.05, scale=40)
plain("pine", (0.42, 0.285, 0.155), 0.62, noise=0.16, scale=18, bump=0.0003, bscale=160)
plain("door_steel", (0.24, 0.255, 0.26), 0.45, noise=0.12, scale=10, wear=(0.42, 0.42, 0.41))
plain("shade_in", (0.62, 0.60, 0.55), 0.5)

rx, ry, rz = bl.rx, bl.ry, bl.rz
R90 = math.pi / 2
UP = rx(R90)                                                  # wheel axis (robot y) upwards
FACE = rz(R90)                                                # wheel axis towards the camera's side (-x)
WINDOW = (61.0, 64.1, 2.85, 3.85)                             # x from, to; z from, to
SIDE = 200.0                                                  # W, soft light from the right, for the robot alone
DOOR = (56.6, 59.9, 3.0)                                      # roller door in the north wall: x from, to, height

CALM = dict(industrial_pastic_container=(0.465, 0.62, 0.55), plastic_crate_02=(0.5, 0.86, 0.85))      # hue (0.5: as it is), saturation, value: nothing louder than the robot's lamps


# Models of Poly Haven (CC0) in this room; assets.py finds them by this line: gltf("Drill_01") gltf("adjustable_wrench") gltf("bench_vice_01")
# gltf("cardboard_box_01") gltf("combination_wrench") gltf("cross_pein_hammer") gltf("drill_press_01") gltf("flathead_screwdriver")
# gltf("industrial_pastic_container") gltf("metal_stool_02") gltf("metal_toolbox") gltf("pipe_wrench") gltf("plastic_crate_02")
# gltf("plastic_crate_03") gltf("pliers") gltf("ratchet_wrench") gltf("retro_multimeter") gltf("rusted_hacksaw") gltf("screwdriver")
# gltf("steel_frame_shelves_03") gltf("tongue_groove_pliers") gltf("tool_cart") gltf("worn_metal_rack")


class Shop:
    def __init__(self, coll):
        self.c, self.R, self.cache, self.log, self.trees = coll, parts(), {}, [], {}

    def model(self, name, pick=None, skip=()):
        """Mesh of a Poly Haven model; its floor centre at the origin."""
        if (name, pick) not in self.cache:
            m = bl.gltf(name)
            me = bl.join([m[k] for k in m if (pick is None or k in pick) and not any(s in k for s in skip)], name + "_" + str(len(self.cache))).data
            for m in me.materials if name in CALM else ():
                t = m.node_tree
                q = next(n for n in t.nodes if n.type == "BSDF_PRINCIPLED").inputs["Base Color"]
                h = t.nodes.new("ShaderNodeHueSaturation")
                h.inputs["Hue"].default_value, h.inputs["Saturation"].default_value, h.inputs["Value"].default_value = CALM[name]
                a = q.links[0].from_socket
                t.links.new(a, h.inputs["Color"])
                t.links.new(h.outputs[0], q)
            v, _ = bl.arrays(me)
            lo, hi = v.min(0), v.max(0)
            bl.move(me, bl.EYE, (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))
            self.cache[name, pick] = me
        return self.cache[name, pick]

    def tree(self, me):
        if me.name not in self.trees:
            v, t = bl.arrays(me)
            v = v.astype(float)
            e = np.unique(np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), 1), axis=0)
            n = np.minimum(np.linalg.norm(v[e[:, 0]] - v[e[:, 1]], axis=1) / 0.004, 600).astype(int)      # points every 4 mm along the edges: edges meet as well
            if n.sum() < 400000:
                i = np.repeat(np.arange(len(e)), n)
                f = ((np.arange(len(i)) - np.repeat(np.cumsum(n) - n, n) + 1) / (n[i] + 1))[:, None]
                p = np.vstack([v, v[e[i, 0]] * (1 - f) + v[e[i, 1]] * f])
            else:
                p = v
            self.trees[me.name] = BVHTree.FromPolygons(v.tolist(), t.tolist(), all_triangles=True), p
        return self.trees[me.name]

    def settle(self, o, d=(0, 0, -1.0), start=0.03, gap=0.0002):
        """Takes the thing back by `start` and moves it along d until it touches what is already there."""
        d = np.array(d, float)
        ax = [i for i in range(3) if not d[i]]
        T, me = lambda q: (np.array(mathutils.Matrix.LocRotScale(None, q.rotation_quaternion, q.scale).to_3x3()), np.array(q.location)), o.data       # noqa: E731
        A, a = T(o)
        a = a - d * start
        tr, v = self.tree(me)
        w = v @ A.T + a
        lo, hi = w.min(0), w.max(0)
        far = 1.0
        for q in self.c.objects:
            if q is o or q.type != "MESH":
                continue
            B, b = T(q)
            t2, v2 = self.tree(q.data)
            u = v2 @ B.T + b
            l2, h2 = u.min(0), u.max(0)
            if any(l2[i] > hi[i] or h2[i] < lo[i] for i in ax) or min(w @ d) > max(u @ d) or min(u @ d) - max(w @ d) > start + 0.3:
                continue
            for P, box, tree, M, m, e in ((w, (l2, h2), t2, B, b, d), (u, (lo, hi), tr, A, a, -d)):
                k = np.ones(len(P), bool)
                for i in ax:
                    k &= (P[:, i] >= box[0][i]) & (P[:, i] <= box[1][i])
                P = P[k]
                if len(P) > 60000:
                    f = P @ e
                    P = P[f > np.partition(f, -60000)[-60000]]
                I = np.linalg.inv(M)
                n = np.linalg.norm(I @ e)
                e_ = mathutils.Vector(I @ e / n)
                for p in (P - m) @ I.T:
                    h = tree.ray_cast(mathutils.Vector(p), e_, far * n)
                    if h[0] is not None:
                        far = min(far, h[3] / n)
        if far == 1.0:
            print("   nothing under", o.name)
            far = start
        o.location = a + d * (far - gap)
        if abs(far - start) > 0.004:
            print("   settled %-26s by %.1f mm" % (o.name, 1e3 * (far - start)))

    def put(self, me, x, y, z, R=bl.EYE, name=None, scale=1.0, slope=None, on="z"):
        """Object with the mesh `me`, turned by R, its box centred over (x, y), lowest point on z + 0.3 mm. slope: angle; the thing lies on a plane
        that rises away from the room (+x) by this angle and starts at (x, y, z). on="wall": x is the wall, the thing touches it, z is its top."""
        v = bl.arrays(me)[0] @ np.asarray(R).T * scale
        lo, hi = v.min(0), v.max(0)
        if slope is not None:
            Q = ry(-slope)
            off = Q @ -np.array([lo[0], (lo[1] + hi[1]) / 2, lo[2] - 0.0003]) + (x, y, z)
            R = Q @ np.asarray(R)
        elif on == "wall":
            off = np.array([x - 0.0003 - hi[0], y - (lo[1] + hi[1]) / 2, z - hi[2]])
        else:
            off = np.array([x - (lo[0] + hi[0]) / 2, y - (lo[1] + hi[1]) / 2, z + 0.0003 - lo[2]])
        o = bpy.data.objects.new(name or me.name, me)
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = mathutils.Matrix(np.asarray(R).tolist()).to_quaternion()
        o.location, o.scale = off, (scale,) * 3
        self.c.objects.link(o)
        if slope is None:
            self.settle(o, *(((1.0, 0, 0), 0.05) if on == "wall" else ()))
        off = np.array(o.location)
        self.log.append((o.name, (np.asarray(off) + (lo if slope is None else 0)).round(3).tolist(), (hi - lo).round(3).tolist()))
        return o


def shell(coll):
    b = MB(700)
    p = np.array([(X0, Y0, 0), (X1, Y0, 0), (X1, Y1, 0), (X0, Y1, 0)], float)
    b.quad(p, "work_floor", p[:, :2], uvoff=False)
    b.obj("studio_floor", coll)
    b = MB(701)
    b.quad([(S[0] + 2.35, Y0 + 0.4, 0.0004), (S[0] + 2.42, Y0 + 0.4, 0.0004), (S[0] + 2.42, Y1 - 0.4, 0.0004), (S[0] + 2.35, Y1 - 0.4, 0.0004)], "line_yellow")
    b.obj("studio_line", coll)
    b = MB(702)
    E = town.Face(b, (X1, Y1, 0), (-1.0, 0, 0))
    E.quad(0, Y1 - Y0, 0, H, 0, "shop_brick")
    N = town.Face(b, (X0, Y1, 0), (0, -1.0, 0))
    a0, a1, dh = DOOR[0] - X0, DOOR[1] - X0, DOOR[2]
    N.quad(0, a0, 0, H, 0, "shop_dado")
    N.quad(a1, X1 - X0, 0, H, 0, "shop_dado")
    N.quad(a0, a1, dh, H, 0, "shop_dado")
    q = town.Face(b, (X1, Y0, 0), (0, 1.0, 0))
    q.quad(0, X1 - X0, 0, H, 0, "shop_dado")
    W = town.Face(b, (X0, Y0, 0), (1.0, 0, 0))
    W.quad(0, Y1 - Y0, 0, H, 0, "shop_dado")
    b.quad([(X0, Y1, H), (X1, Y1, H), (X1, Y0, H), (X0, Y0, H)], "work_ceiling")
    # the opening: reveals 0.3 deep, ground outside, guides of the roller door and its curtain above
    y2 = Y1 + 0.3
    b.quad([(DOOR[0], y2, 0), (DOOR[0], y2, dh), (DOOR[0], Y1, dh), (DOOR[0], Y1, 0)], "shop_plaster")
    b.quad([(DOOR[1], Y1, dh), (DOOR[1], y2, dh), (DOOR[1], y2, 0), (DOOR[1], Y1, 0)], "shop_plaster")
    b.quad([(DOOR[0], y2, dh), (DOOR[1], y2, dh), (DOOR[1], Y1, dh), (DOOR[0], Y1, dh)], "shop_plaster")
    b.quad([(DOOR[0], Y1, 0), (DOOR[1], Y1, 0), (DOOR[1], y2, 0), (DOOR[0], y2, 0)], "concrete_cast")
    # Enclose the service yard. Near-horizontal sight lines through
    # the open shutter must reach a building before the concrete ends.
    west, east, far = X0 - 22., X1 + 22., y2 + 28.
    b.quad([(west, y2, -0.02), (east, y2, -0.02), (east, far, -0.02), (west, far, -0.02)], "concrete_cast")
    facade = town.Face(b, (west, far, -0.02), (0., -1., 0.))
    facade.quad(0., east - west, 0., 4.5, 0., "shop_brick")
    facade.box(0.01, east-west-0.01, 4.42, 4.53, 0.002, 0.14, "door_steel")
    for bay in np.arange(2., east-west-4., 7.):
        facade.box(bay, bay + 3.8, .001, 3.34, .002, .035, "door_steel")
        for z in np.arange(.19, 3.34, .21):
            facade.box(bay, bay + 3.8, z, z+.018, .035, .043, "trunking", r=.002)
    for x, y, nx in ((west, y2, 1.), (east, far, -1.)):
        edge = town.Face(b, (x, y, -0.02), (nx, 0., 0.))
        edge.quad(0., far-y2, 0., 3.3, 0., "shop_brick")
    b.quad([(DOOR[0], y2, 0), (DOOR[1], y2, 0), (DOOR[1], y2, -0.02), (DOOR[0], y2, -0.02)][::-1], "concrete_cast")
    for x in (DOOR[0] - 0.06, DOOR[1]):
        b.abox(x, x + 0.06, Y1 - 0.075, Y1 - 0.0003, 0.0005, dh + 0.1, "door_steel", r=0.003)
    b.abox(DOOR[0] - 0.1, DOOR[1] + 0.1, Y1 - 0.42, Y1 - 0.0003, dh + 0.101, dh + 0.54, "door_steel", r=0.012)
    for k in range(3):
        b.abox(DOOR[0] + 0.001, DOOR[1] - 0.001, Y1 - 0.05, Y1 - 0.03, dh + 0.0005 - 0.1 * k, dh + 0.0995 - 0.1 * k, "door_steel", r=0.008)
    w = WINDOW
    for x in np.linspace(w[0], w[1], 5):
        b.abox(x - 0.022, x + 0.022, Y1 - 0.055, Y1 - 0.0003, w[2], w[3], "steel_paint", r=0.002)
    for z in (w[2], (w[2] + w[3]) / 2, w[3]):
        b.abox(w[0] - 0.022, w[1] + 0.022, Y1 - 0.060, Y1 - 0.0003, z - 0.022, z + 0.022, "steel_paint", r=0.002)
    L = X1 - X0
    for F, u0, u1 in ((E, 0.0, Y1 - Y0), (N, 0.0, a0 - 0.065), (N, a1 + 0.065, L), (q, 0.0, L), (W, 0.0, Y1 - Y0)):
        F.box(u0 + 0.012, u1 - 0.012, 0.0005, 0.10, 0.0005, 0.010, "shop_cove", r=0.003)
    for F, a, w in ((N, a1 + 0.35, L - 0.02), (W, 0.02, 6.6)):
        F.box(a, w, 0.62, 0.68, 0.0003, 0.040, "trunking", r=0.002)
        for u in np.arange(a + 0.6, w - 0.4, 1.7):
            F.box(u, u + 0.16, 0.605, 0.695, 0.0405, 0.052, "trunking", r=0.004)
            for q_ in (0.04, 0.12):
                F.box(u + q_ - 0.021, u + q_ + 0.021, 0.629, 0.671, 0.0523, 0.0535, "socket_dark", r=0.0005)
    N.box(L - 0.10, L - 0.06, 0.685, H - 0.01, 0.0003, 0.030, "trunking", r=0.003)
    for i, (u, z, w, hh) in enumerate(((7.12, 0.94, 0.594, 0.42), (7.79, 0.90, 0.594, 0.42))):      # drawings on the north wall, taped at the corners
        e = 0.0006
        c = [(X0 + u, Y1 - e, z), (X0 + u + w, Y1 - e, z), (X0 + u + w, Y1 - e, z + hh), (X0 + u, Y1 - e, z + hh)]
        b.quad(c, ("sheet_a", "sheet_b")[i], [(0, 0), (1, 0), (1, 1), (0, 1)], uvoff=False)
        for x, zz in ((X0 + u, z), (X0 + u + w, z), (X0 + u, z + hh), (X0 + u + w, z + hh)):
            b.abox(x - 0.022, x + 0.022, Y1 - 2 * e - 0.0003, Y1 - e - 0.0002, zz - 0.009, zz + 0.009, "tape", r=0.00005)
    b.obj("studio_shell", coll)


def label(b, x, y, z, w=0.075, h=0.030, lines=2):
    """Paper label on a front that faces the room (-x)."""
    b.abox(x - 0.0008, x - 0.0002, y - w / 2, y + w / 2, z, z + h, "label", r=0.0001)
    r = np.random.default_rng(int(1e4 * (y + z)) % 9973)
    for i in range(lines):
        a = h * (0.70 - 0.42 * i)
        b.abox(x - 0.0011, x - 0.0009, y + w * 0.42 - w * 0.84 * r.uniform(0.55, 1.0), y + w * 0.42, z + a - h * 0.09, z + a + h * 0.09, "ink", r=0.00005)


def dress(sh, coll):
    M, P, put = sh.model, sh.R, sh.put
    X = X1 - 0.02
    # ---- shelf: boards at 0.66, 1.09 (right), 1.32 (left), 1.75 (right); world y = 3.2315 - local x
    put(M("steel_frame_shelves_03"), X - 0.42, 3.1, 0.0002, rz(-R90))
    x = x_ = X - 0.42
    for i in range(5):                                        # tread segments, sorted, ready to be screwed on
        put(P["segment"], x - 0.16, 3.02 - 0.222 * i, 0.66, rz(math.pi + 0.05 * (i % 2)) @ UP, f"segment{i}")
    for i in range(3):
        put(P["shell"], x + 0.14, 2.94 - 0.24 * i, 0.66, rz(math.pi - 0.06 * i) @ UP, f"shell{i}")
    put(M("industrial_pastic_container"), x - 0.005, 3.97, 0.66, rz(R90))
    k = put(M("plastic_crate_02"), x - 0.03, 3.50, 0.66, bl.EYE)
    for i in range(2):
        put(P["shell"], x - 0.148 + 0.236 * i, 3.50, 0.66 + 0.02, rz(math.pi * i) @ UP, f"shell_box{i}")
    full = put(P["wheel"], x - 0.10, 2.32, 1.09, FACE, "wheel_ready")
    q = sh.R["cap"]
    o = bpy.data.objects.new("wheel_ready_cap", q)
    o.rotation_mode, o.rotation_quaternion, o.location = "QUATERNION", full.rotation_quaternion, full.location
    coll.objects.link(o)
    cy, r, b = 2.90, 0.163, MB(705)                           # caps stand one behind the other on two rails, pins between them
    for sg in (-1, 1):
        b.abox(x - 0.17, x + 0.17, cy + sg * 0.075 - 0.010, cy + sg * 0.075 + 0.010, 1.0902, 1.115, "pine", r=0.001, grain=0)
    lift = math.sqrt(r * r - 0.065 ** 2)                      # they touch the inner edges of the rails
    for i in range(5):
        for sg in (-1, 1):
            b.tube([(x - 0.104 + 0.062 * i, cy + sg * 0.075, 1.112), (x - 0.104 + 0.062 * i, cy + sg * 0.075, 1.19)], 0.003, "steel", seg=8)
    b.obj("cap_rack", coll)
    for i in range(5):
        put(P["cap"], x - 0.135 + 0.062 * i, cy, 1.115 + lift - r, FACE, f"cap{i}")
    put(M("cardboard_box_01"), x - 0.02, 3.98, 1.32, rz(-R90 + 0.06))
    put(M("cardboard_box_01"), x + 0.01, 3.46, 1.32, rz(R90 - 0.04), "cardboard_b")
    put(M("cardboard_box_01"), x - 0.01, 2.86, 1.75, rz(R90 + 0.05), "cardboard_c")
    put(M("plastic_crate_03"), x - 0.02, 2.30, 1.75, rz(R90))
    for i, y in enumerate((2.98, 2.50)):                      # on the floor under the shelf
        put(M("plastic_crate_02"), x - 0.03, y - 0.10, 0.0005, rz(0.02 * i), f"crate_low{i}")
    for i in range(4):
        put(P["pad"], x - 0.16 + 0.10 * i, 2.40, 0.02, rz(math.pi) @ UP, f"pad{i}")
    # ---- work bench
    b = MB(703)
    bx0, bx1, by0, by1, zt = X - 0.76, X - 0.02, -1.6, 1.3, 0.90
    b.abox(bx0, bx1, by0, by1, zt - 0.05, zt, "bench_top", r=0.004, grain=1)
    for x in (bx0 + 0.05, bx1 - 0.05):
        for y in (by0 + 0.08, (by0 + by1) / 2, by1 - 0.08):
            b.abox(x - 0.03, x + 0.03, y - 0.03, y + 0.03, 0.0005, zt - 0.0505, "steel_paint", r=0.003)
    b.abox(bx0 + 0.0205, bx1 - 0.0205, by0 + 0.12, by1 - 0.12, 0.20, 0.22, "bench_top", r=0.003, grain=1)
    b.abox(bx0 + 0.02, bx0 + 0.62, -0.60, -0.03, zt + 0.0002, zt + 0.0032, "esd_mat", r=0.0008)
    # cradle of the wheel: a board with two cheeks, wedges at the tread; stand for the battery; blocks under the frame
    wy, wx = 0.335, X - 0.33
    b.abox(wx - 0.10, wx + 0.12, wy - 0.22, wy + 0.22, zt + 0.0002, zt + 0.018, "pine", r=0.002, grain=1)
    for sg in (-1, 1):                                        # wedge: touches the tread (radius 0.297, axis 0.297 above the board) at 20 degrees
        a = math.radians(21)
        cx, cz = wy + sg * 0.2972 * math.sin(a), zt + 0.0183 + 0.2972 * (1 - math.cos(a))
        n_, t_ = np.array([sg * math.sin(a), -math.cos(a)]), np.array([sg * math.cos(a), math.sin(a)])
        z0 = zt + 0.0183
        lo = np.array([cx, cz]) - t_ * (cz - z0) / math.sin(a)
        hi = np.array([cx, cz]) + t_ * 0.028
        pts = [lo, hi, np.array([hi[0], z0])]
        A, B = (np.array([[xx, q[0], q[1]] for q in pts]) for xx in (wx - 0.06, wx + 0.08))
        for F in ((A[0], B[0], B[1], A[1]), (A[1], B[1], B[2], A[2]), (A[2], B[2], B[0], A[0])):
            F = np.array(F)
            m = np.cross(F[1] - F[0], F[3] - F[0])
            c = np.array([(A.mean(0) + B.mean(0)) / 2]).ravel()
            b.quad(F if m @ (F.mean(0) - c) > 0 else F[::-1], "pine")
        for T, s in ((A, -1), (B, 1)):
            m = np.cross(T[1] - T[0], T[2] - T[0])
            T = T if m[0] * s > 0 else T[::-1]
            b.raw(T, np.array([[0, 1, 2]]), "pine", T[:, 1:], np.tile((float(s), 0, 0), (3, 1)))
    for y in (-1.23, -0.93):
        b.abox(X - 0.42, X - 0.18, y - 0.035, y + 0.035, zt + 0.0002, zt + 0.045, "pine", r=0.002, grain=0)
    sl = math.radians(62)
    px, py = bx0 + 0.21, -0.30                                # sloping stand for the battery pack
    d_, w_ = 0.15, 0.17
    A = [np.array([(px, y, zt + 0.0035), (px + d_ * math.cos(sl), y, zt + 0.0035 + d_ * math.sin(sl)), (px + d_ * math.cos(sl) + 0.05, y, zt + 0.0035)]) for y in (py - w_, py + w_)]
    b.quad([A[0][0], A[0][1], A[1][1], A[1][0]][::-1], "pine")
    b.quad([A[0][1], A[0][2], A[1][2], A[1][1]][::-1], "pine")
    b.quad([A[0][2], A[0][0], A[1][0], A[1][2]][::-1], "pine")
    b.raw(A[0], np.array([[0, 2, 1]]), "pine", A[0][:, ::2], np.tile((0, -1.0, 0), (3, 1)))
    b.raw(A[1], np.array([[0, 1, 2]]), "pine", A[1][:, ::2], np.tile((0, 1.0, 0), (3, 1)))
    # panel with the tools
    pz0, pz1, py0, py1 = 0.96, 1.62, -1.58, -0.02
    b.abox(X1 - 0.022, X1 - 0.010, py0, py1, pz0, pz1, "peg_panel", r=0.001)
    for y in (py0 + 0.1, py1 - 0.1):
        for z in (pz0 + 0.1, pz1 - 0.1):
            b.abox(X1 - 0.0100, X1 - 0.0003, y - 0.02, y + 0.02, z - 0.02, z + 0.02, "steel_paint", r=0.001)
    face = X1 - 0.0222

    for z in (1.50, 1.13):                                    # magnetic bars hold the tools
        b.abox(face - 0.014, face, py0 + 0.03, py1 - 0.03, z - 0.016, z + 0.016, "steel_paint", r=0.001)
    held = []

    def hang(me, y, top, R, name=None, scale=1.0):
        held.append((me, y, top, R, name, scale))
    flat = rz(R90)                                            # models stand upright with their broad side to -y: broad side towards the room
    y = -0.10
    for i, s in enumerate((1.0, 0.88, 0.77, 0.68, 0.60, 0.53)):
        me = M("combination_wrench")
        hang(me, y - 0.062 * i, 1.56, rz(R90) @ rx(R90), f"wrench{i}", s)
    for nm, y, R in (("pliers", -0.53, flat), ("adjustable_wrench", -0.63, flat), ("cross_pein_hammer", -0.76, flat), ("ratchet_wrench", -0.90, flat),
                     ("pipe_wrench", -1.03, flat), ("rusted_hacksaw", -1.44, rx(R90) @ flat)):
        hang(M(nm), y, 1.56, R)
    hang(M("tongue_groove_pliers"), -1.17, 1.56, rz(R90) @ rx(R90))
    for i in range(5):
        hang(M(("screwdriver", "flathead_screwdriver")[i % 2]), -0.13 - 0.055 * i, 1.19, bl.EYE, f"driver{i}", 1.0 - 0.06 * (i // 2))
    v, _ = bl.arrays(P["arm"])                                # arms without their tips hang by the ring on pins
    q = v[:, [0, 2]]
    a = np.linalg.eigh(np.cov((q - q.mean(0)).T))[1][:, 1]
    a = a if a[0] < 0 else -a                                 # towards the ring
    t = np.array([-a[1], a[0]])
    e = q @ a > (q @ a).max() - 0.045
    w = q[e] @ t
    ro = (w.max() - w.min()) / 2
    c = a * ((q @ a).max() - ro) + t * (w.max() + w.min()) / 2
    ri = np.hypot(*(q[e] - c).T).min()
    Rh = np.stack([(0, -1, 0), (a[1], 0, -a[0]), (a[0], 0, a[1])]).astype(float)
    Rh[1] *= np.sign(np.linalg.det(Rh))
    back = -v[:, 1].min()
    print("arm: ring", c.round(4), "outer", round(ro, 4), "inner", round(float(ri), 4), "det", round(float(np.linalg.det(Rh)), 3))
    b.abox(X1 - 0.022, X1 - 0.0003, 1.28, 1.88, 1.455, 1.515, "pine", r=0.002, grain=1)
    for i in range(4):
        y, z, rp = 1.37 + 0.14 * i, 1.485, min(0.008, ri - 0.0005)
        b.tube([(X1 - 0.02, y, z), (X1 - 0.12, y, z)], rp, "steel", seg=16)
        held.append((Rh, c, X1 - 0.0225 - back, y, z, f"arm{i}"))
    b.obj("work_bench", coll)
    for h in held:
        if isinstance(h[0], bpy.types.Mesh):
            put(h[0], face - 0.014, *h[1:], on="wall")
            continue
        Rh, c, x, y, z, name = h
        o = bpy.data.objects.new(name, P["arm"])
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = mathutils.Matrix(Rh.tolist()).to_quaternion()
        o.location = np.array([x, y, z]) - Rh @ np.array([c[0], 0, c[1]])
        coll.objects.link(o)
        sh.settle(o, start=0.0)
    for i in range(4):
        put(P["skate"], bx0 + 0.10, 0.02 + 0.105 * i, zt, UP, f"skate{i}")
    put(M("drill_press_01"), X - 0.42, 1.06, zt, rz(R90))
    put(M("bench_vice_01", skip=("Icosphere",)), bx0 + 0.17, 0.77, zt, rz(-R90))
    put(P["wheel"], wx, wy, zt + 0.018, FACE, "wheel_open")
    put(P["drive"], bx0 + 0.16, -0.075, zt + 0.0032, UP)
    put(P["pack"], px, py, zt + 0.0035, rz(-R90) @ UP, slope=sl)
    put(P["frame"], X - 0.30, -1.08, zt + 0.045, FACE)
    put(M("retro_multimeter"), bx0 + 0.42, -0.62, zt + 0.0032, rz(-R90 + 0.25))
    put(M("Drill_01"), bx0 + 0.16, -1.42, zt, rz(R90 + 0.5))
    for i, (nm, y, R) in enumerate((("plastic_crate_02", 0.82, bl.EYE), ("plastic_crate_02", 0.36, rz(0.03)), ("metal_toolbox", -0.52, rz(-R90 + 0.05)), ("cardboard_box_01", -1.06, rz(-R90)))):
        put(M(nm), X - 0.40, y, 0.22, R, f"low{i}")
    for i in range(2):
        put(P["shell"], X - 0.518 + 0.236 * i, 0.82, 0.24, rz(math.pi * i) @ UP, f"shell_low{i}")
    put(M("metal_stool_02"), X - 1.30, 0.62, 0.0002, rz(0.3))
    traces(sh, coll, bx0, zt)
    # ---- by the north wall: finished wheels on a pallet, crates
    b, x, y = MB(706), 62.62, 4.60
    for sg in (-1, 0, 1):
        b.abox(x - 0.66, x + 0.66, y + sg * 0.27 - 0.03, y + sg * 0.27 + 0.03, 0.0005, 0.078, "pine", r=0.002, grain=0)
    for i in range(9):
        b.abox(x - 0.66 + 0.150 * i, x - 0.54 + 0.150 * i, y - 0.31, y + 0.31, 0.0782, 0.098, "pine", r=0.002, grain=1)
    b.obj("pallet", coll)
    for i in range(2):
        w = put(P["wheel"], x - 0.32 + 0.64 * i, y, 0.098, rz(0.4 + 1.1 * i) @ UP, f"wheel_pallet{i}")
        o = bpy.data.objects.new(f"wheel_pallet_cap{i}", P["cap"])
        o.rotation_mode, o.rotation_quaternion, o.location = "QUATERNION", w.rotation_quaternion, w.location
        coll.objects.link(o)
    for i in range(3):
        put(M("plastic_crate_02"), 61.55, 4.62, 0.0005 + 0.2545 * i, rz(0.03 * (i % 2)), f"crate_wall{i}")
    # ---- what stands along the other walls, seen only in reflections
    put(M("worn_metal_rack"), X - 0.36, -3.2, 0.0002, rz(-R90))
    put(M("tool_cart"), S[0] + 2.75, -3.05, 0.0002, rz(math.radians(24)))
    b = MB(704)
    for z in (0.352, 0.469, 0.586):                           # labels on the drawers, crates and boxes
        for y in (3.98, 3.50):
            label(b, X - 0.42 - 0.3605, y, z - 0.012)
    for i in range(4):                                        # no crate stays empty
        put(P["pad"], X - 0.55 + 0.10 * i, 0.36, 0.24, rz(math.pi) @ UP, f"pad_low{i}")
    for i in range(2):
        put(P["segment"], x_ - 0.150 + 0.236 * i, 2.88, 0.02, rz(math.pi * i) @ UP, f"segment_low{i}")
        put(P["shell"], 61.55 - 0.118 + 0.236 * i, 4.62, 0.53, rz(math.pi * i) @ UP, f"shell_wall{i}")
    sh.settle(b.obj("studio_labels", coll), (1.0, 0, 0), 0.02)


def traces(sh, coll, bx0, zt):
    """What work leaves behind: the drawing in use, a rag over the edge, swarf at the vice and under it, tape on the stool."""
    M, put, r = sh.model, sh.put, np.random.default_rng(31)
    b, R0 = MB(707), 0.028                                    # drawing, hangs over the front edge with its title block
    s = np.linspace(0, 0.42, 43)
    y = np.linspace(-0.735, -0.735 - 0.594, 13)
    flat, arc = 0.235, R0 * R90
    P = np.empty((len(s), len(y), 3))
    for i, q in enumerate(s):
        a = min(max(q - flat, 0) / R0, R90)
        d = max(q - flat - arc, 0)
        lift = 0.003 * math.sin(math.pi * min(q / flat, 1)) ** 2
        P[i, :, 0] = bx0 + flat - min(q, flat) - R0 * math.sin(a) - 0.10 * d
        P[i, :, 1] = y
        P[i, :, 2] = zt + 0.0006 + lift * (0.5 + 0.5 * np.sin(5 * y)) - R0 * (1 - math.cos(a)) - d
    U, V = np.meshgrid(np.linspace(0, 1, len(y)), 1 - s / 0.42, indexing="xy")
    b.sheet(P, "sheet_c", np.stack([U, V], -1), uvoff=False)
    b.obj("bench_drawing", coll)
    b = MB(708)                                               # rag
    n, m = 70, 44
    q, w = np.linspace(0, 0.33, n), np.linspace(-0.5, 0.5, m)
    P = np.empty((n, m, 3))
    for i, t in enumerate(q):
        a = min(max(t - 0.12, 0) / 0.012, R90)
        d = max(t - 0.12 - 0.012 * R90, 0)
        fold = np.sin(w * 17 + 0.6 + 2.0 * d) * 0.5 + 0.5 * np.sin(w * 31 + 1.1 - 3 * t)
        k = min(1.0, d / 0.10)
        half = 0.105 * (1 - 0.25 * k) + 0.012 * math.sin(9 * t)
        top = 0.0008 + (0.007 * (fold + 1) + 0.004 * np.sin(40 * t + 9 * w) + 0.004) * min(1, 1.4 * math.sin(min(t / 0.12, 1) * math.pi) ** 2 + 0.05)
        P[i, :, 0] = bx0 + 0.12 - min(t, 0.12) - (0.012 + 0.0008) * math.sin(a) - k * 0.011 * (1.1 + fold) - 0.002 * (a > 0)
        P[i, :, 1] = 0.525 + w * 2 * half
        P[i, :, 2] = zt + (top if a == 0 else 0.0014) - 0.012 * (1 - math.cos(a)) - d - (0.022 * np.cos(w * 5 + 0.7) * k)
    b.sheet(P, "rag")
    b.sheet(P - np.array([0.0006, 0, -0.0006]), "rag", flip=True)
    b.obj("rag", coll)
    for i, (nm, x) in enumerate((("tongue_groove_pliers", 0.262), ("flathead_screwdriver", 0.312))):      # tools in the open box
        put(M(nm), bx0 + x, -0.52 + 0.015 * i, 0.42, rx(R90) if i else bl.EYE, f"box_tool{i}", 0.9)
    b = MB(709)                                               # two rolls of tape on the stool
    b.rev([(0.038, 0.0), (0.052, 0.0), (0.052, 0.025), (0.038, 0.025), (0.038, 0.0)], "tape_roll", 40)
    me = b.mesh("tape_roll")
    put(me, 63.25, 0.60, 0.47, bl.EYE, "tape0")
    put(me, 63.258, 0.592, 0.50, bl.EYE, "tape1")
    others = [(sh.tree(o.data)[0], o.matrix_basis.inverted(), o) for o in coll.objects if o.type == "MESH" and o.name not in ("studio_floor", "studio_shell")]
    b, k = MB(710), 0                                         # swarf: curls of steel from the drill
    while k < 150:
        low = r.random() < 0.45
        px, py = (bx0 - 0.02 - abs(r.normal(0, 0.09)), r.normal(0.92, 0.17)) if low else (bx0 + r.uniform(0.012, 0.20), r.normal(0.93, 0.12))
        if not -1.5 < py < 1.28 or px < 63.4:
            continue
        rad, turns, rise = r.uniform(0.0012, 0.0032), r.uniform(1.0, 3.5), r.uniform(0.0012, 0.0030)
        t = np.linspace(0, turns * 2 * math.pi, int(9 * turns) + 3)
        c = np.stack([rise * t / (2 * math.pi) * 1.0, rad * np.cos(t), rad * np.sin(t)], 1)
        c[:, 0] -= c[:, 0].mean()
        c = c @ rz(r.uniform(0, 2 * math.pi)).T
        z = 0.0 if low else zt
        c += (px, py, z + 0.0005 - c[:, 2].min())
        if any((h := T.find_nearest(I @ mathutils.Vector((px, py, z + 0.004))))[0] is not None and h[3] < (0.009 if o.name != "work_bench" or low else 0.0) for T, I, o in others):
            continue
        b.tube(c, 0.00022, "steel", seg=5)
        k += 1
    b.obj("swarf", coll)


def lights(coll):
    def lamp(kind, name, loc, at, power, col, **k):
        a = bpy.data.lights.new(name, kind)
        a.energy, a.color = power, col
        for q, v in k.items():
            setattr(a, q, v)
        o = bpy.data.objects.new(name, a)
        o.location = loc
        o.rotation_euler = (mathutils.Vector(at) - mathutils.Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        coll.objects.link(o)
        o.visible_camera = False
        return o
    dx, dh = (DOOR[0] + DOOR[1]) / 2, DOOR[2]
    lamp("AREA", "door_sky", (dx, Y1 + 0.28, dh / 2 + 0.02), (dx, 0, dh / 2 - 0.4), 640, (0.86, 0.93, 1.0), shape="RECTANGLE", size=DOOR[1] - DOOR[0] - 0.02, size_y=dh - 0.06)
    a, e = math.radians(-28), math.radians(20)                # way of the sun: through the door, behind the robot, to the shelf
    d = np.array([math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), -math.sin(e)])
    lamp("SUN", "door_sun", (dx - 6 * d[0], Y1 - 6 * d[1], 2 - 6 * d[2]), (dx, Y1, 2), 26.0, (1.0, 0.70, 0.42), angle=math.radians(0.6))
    w = WINDOW                                                # high window behind the robot: the bright edge on its tread
    lamp("AREA", "window_sky", ((w[0] + w[1]) / 2, Y1 - 0.02, (w[2] + w[3]) / 2), (S[0], 0, 0.4), 640, (0.88, 0.94, 1.0), shape="RECTANGLE", size=w[1] - w[0] - 0.1, size_y=w[3] - w[2] - 0.1)
    X = X1 - 0.02
    lamp("AREA", "tube", (X - 0.95, 0.2, 3.0), (X - 0.15, 0.2, 1.2), 50, (1.0, 0.86, 0.66), shape="RECTANGLE", size=0.10, size_y=3.0)      # under the ceiling above the bench
    lamp("AREA", "bench_light", (X - 0.62, -0.35, 1.98), (X - 0.05, -0.45, 1.25), 9, (1.0, 0.74, 0.46), shape="RECTANGLE", size=0.9, size_y=0.05)
    lamp("AREA", "ceiling_bounce", (S[0], -0.8, 4.1), (S[0], -0.5, 0), 16, (0.92, 0.96, 1.0), shape="RECTANGLE", size=5.0, size_y=4.0)

    # large soft light to the right of the robot, behind it, outside every picture: a long reflection over the right cap and the edges of its tread.
    # Light linking leaves out everything in the workshop, so floor and walls stay as they are; it reaches only what the film brings in, the robot.
    o = lamp("AREA", "side_soft", (62.9, -2.1, 1.9), (S[0], 0, 0.35), SIDE, (0.88, 0.94, 1.0), shape="RECTANGLE", size=3.2, size_y=1.7)
    c = bpy.data.collections.new("not_side_soft")
    for q in coll.objects:
        if q.type == "MESH":
            c.objects.link(q)
    for q in c.collection_objects:
        q.light_linking.link_state = "EXCLUDE"
    o.light_linking.receiver_collection = c


def build(coll):
    shell(coll)
    sh = Shop(coll)
    dress(sh, coll)
    lights(coll)
    return sh


def main(out):
    import build_scene as BS
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    camp, stud = (bpy.data.collections.new(n) for n in ("campus", "studio"))
    s.collection.children.link(camp)
    s.collection.children.link(stud)
    BS.settings()
    sh = build(stud)
    for q in sh.log:
        print("  %-28s from %s size %s" % (q[0], q[1], q[2]))
    for c in (bpy.data.meshes, bpy.data.materials, bpy.data.images):
        for q in list(c):
            if not q.users:
                c.remove(q)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(out) + ".tmp.blend", compress=False)
    os.replace(os.path.abspath(out) + ".tmp.blend", os.path.abspath(out))
    print("saved", out, len(stud.objects), "objects,", sum(len(m.polygons) for m in bpy.data.meshes), "faces in meshes")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "out", "workshop.blend"))
