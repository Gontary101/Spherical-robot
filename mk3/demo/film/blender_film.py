"""
Photoreal renderer of the demo film: Blender Cycles plays the recordings of the physics simulation. Nothing here moves the
robot, the clutter or the people's paths: every pose comes from a recording (demo/record.py).

    $BPY blender_film.py -- worker <shot,shot|all> [--threads 2] [--quality q] [--frames a:b:step]   render missing frames (render.py calls this)
    $BPY blender_film.py -- still  <shot> <frame> [--scale .5] [--samples 48]                         one full frame -> out/still_<shot>_<frame>.exr
    $BPY blender_film.py -- save   <shot> [frame]                                                     out/<shot>.blend, to look around in Blender

Scene: world/out/campus.blend (collections `campus` and `studio`), else a simple stand-in from campus.geoms(). Robot: mk3/out/robot.glb.
Output per shot in out/raw/<shot>/: f####[_r#].exr (scene-linear RGB, `dyn` coverage) + f####.json, plate.exr for locked cameras.
"""
import hashlib
import json
import math
import os
import resource
import subprocess
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "world")]
import filmspec as FS  # noqa: E402
import people as PP  # noqa: E402
import robot_materials as RM  # noqa: E402
import touch  # noqa: E402

CAMPUS, ROBOT = FS.WORLD, FS.ROBOT
RAW = os.path.join(FS.OUT, "raw")
FPY = os.environ.get("FPY", "/tmp/claude-0/s/525340786753/scratchpad/film/pyenv/bin/python")
DIET = True                                                      # small textures for what is far, nothing out of sight
COMPACT = os.environ.get("COMPACT", "0") == "1"                    # smaller ray tracing trees: 0.1 GB less, 14 % slower
MERGE = True                                                     # leave out the robot's hidden parts and join the rest per body and material
SUB = 4                                                          # keys per film frame for the robot and clutter
# w, h, spp: moving rectangle of locked shots; plate_spp: their background; full: whole frames of moving cameras (finish.py averages neighbours)
Q = dict(final=dict(w=1600, h=900, spp=14, noise=.03, plate_spp=48, full=dict(w=1280, h=720, spp=6, hero=20)),
         medium=dict(w=1280, h=720, spp=10, noise=.04, plate_spp=32, full=dict(w=1120, h=630, spp=5, hero=16)),
         draft=dict(w=960, h=540, spp=12, noise=.06, plate_spp=32, full=dict(w=960, h=540, spp=6, hero=14)),
         best=dict(w=1920, h=1080, spp=64, noise=.01, plate_spp=256, full=dict(w=1920, h=1080, spp=40, hero=64)))


# ------------------------------------------------------------------------------------------------- small helpers
def channels(ob, name="film"):
    """Fresh layered action on an object -> function(data_path, index, frames, values) that adds a linear curve."""
    ad = ob.animation_data_create(); act = bpy.data.actions.new(f"{ob.name}_{name}"); ad.action = act
    slot = act.slots.new(id_type="OBJECT", name=ob.name); ad.action_slot = slot
    bag = act.layers.new("l").strips.new(type="KEYFRAME").channelbag(slot, ensure=True)

    def add(path, index, fr, v):
        fc = bag.fcurves.new(path, index=index); n = len(fr); fc.keyframe_points.add(n)
        co = np.empty(2 * n); co[::2], co[1::2] = fr, v
        fc.keyframe_points.foreach_set("co", co); fc.keyframe_points.foreach_set("interpolation", [1] * n); fc.update()
    return add


def key_pose(ob, fr, loc, quat):
    q = np.array(quat)
    for i in range(1, len(q)):
        if q[i] @ q[i - 1] < 0: q[i] *= -1
    ob.rotation_mode = "QUATERNION"; add = channels(ob)
    for i in range(3): add("location", i, fr, loc[:, i])
    for i in range(4): add("rotation_quaternion", i, fr, q[:, i])


def collection(name):
    c = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    if c.name not in bpy.context.scene.collection.children: bpy.context.scene.collection.children.link(c)
    return c


def mesh_object(name, v, f, mat=None, col=None):
    me = bpy.data.meshes.new(name); me.from_pydata([tuple(p) for p in v], [], [tuple(p) for p in f]); me.update()
    ob = bpy.data.objects.new(name, me); (col or bpy.context.scene.collection).objects.link(ob)
    if mat: me.materials.append(mat)
    return ob


# ------------------------------------------------------------------------------------------------- environment
def environment(geoms):
    """Open the environment scene, or build the stand-in from the solids stored in the recording."""
    if os.path.exists(CAMPUS) and not os.environ.get("STANDIN"):
        bpy.ops.wm.open_mainfile(filepath=CAMPUS, use_scripts=False)
        world = os.path.realpath(os.path.join(HERE, "..", "world"))
        for im in bpy.data.images:                               # the file may have been saved somewhere else: find its textures again
            if im.source == "FILE" and not im.packed_file and not os.path.exists(bpy.path.abspath(im.filepath)):
                f = im.filepath.replace(os.sep, "/"); p = next((q for q in (os.path.join(world, f.split("/demo/world/")[-1]), os.path.join(world, "out", f.lstrip("/"))) if os.path.exists(q)), None)
                if p: im.filepath = os.path.normpath(p)
                else: raise FileNotFoundError(f"texture {im.filepath} of {CAMPUS}")
        return True
    bpy.ops.wm.read_factory_settings(use_empty=True)
    standin(geoms); return False


def _box_mat(name, tex=None, scale=.5, color=(.5, .5, .5), rough=.7, metal=0.0):
    m = bpy.data.materials.new(name); m.use_nodes = True; N, L = m.node_tree.nodes, m.node_tree.links; b = N["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*color, 1); b.inputs["Roughness"].default_value = rough; b.inputs["Metallic"].default_value = metal
    if tex:
        d = os.path.join(HERE, "assets", "polyhaven", tex); c = N.new("ShaderNodeNewGeometry"); mp = N.new("ShaderNodeMapping"); mp.inputs["Scale"].default_value = (scale,) * 3
        L.new(c.outputs["Position"], mp.inputs[0])
        for s, sock, cs in (("diff", "Base Color", "sRGB"), ("rough", "Roughness", "Non-Color"), ("nor_gl", "Normal", "Non-Color")):
            t = N.new("ShaderNodeTexImage"); t.image = bpy.data.images.load(os.path.join(d, f"{tex}_{s}_2k.jpg"), check_existing=True); t.image.colorspace_settings.name = cs
            t.projection = "BOX"; t.projection_blend = .1; L.new(mp.outputs[0], t.inputs[0])
            if s == "nor_gl":
                n = N.new("ShaderNodeNormalMap"); L.new(t.outputs[0], n.inputs["Color"]); L.new(n.outputs[0], b.inputs[sock])
            else: L.new(t.outputs[0], b.inputs[sock])
    return m


def _quat(g):
    if "quat" in g: return g["quat"]
    return (Quaternion((0, 0, 1), g.get("yaw", 0)) @ Quaternion((0, 1, 0), g.get("pitch", 0)))[:]


def studio_sweep(stud):
    """A paper sweep and three soft boxes, used while the environment file has no studio of its own."""
    grey = _box_mat("studio_grey", color=(.60, .605, .61), rough=.6); v, f = [], []
    prof = [(-6, 0), (2.2, 0)] + [(2.2 + 1.2 * math.sin(a), 1.2 - 1.2 * math.cos(a)) for a in np.linspace(.1, math.pi / 2, 12)] + [(3.4, 6)]
    for y, z in prof: v += [(-9, y, z), (9, y, z)]
    f = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(prof) - 1)]; o = mesh_object("sweep", v, f, grey, stud)
    for p in o.data.polygons: p.use_smooth = True
    # black parts live from what they reflect: large soft sources all around, two strips from behind for the edges
    for n, loc, size, e in (("top", (.2, 0, 4.2), (3.6, 3.6), 420), ("key", (-3.2, -3.4, 3.0), (2.6, 2.6), 520), ("fill", (3.0, -4.2, 1.6), (3.0, 2.2), 260),
                            ("strip1", (3.0, 2.6, 2.0), (.5, 3.0), 300), ("strip2", (-2.8, 3.0, 2.0), (.5, 3.0), 300)):
        l = bpy.data.lights.new(n, "AREA"); l.shape = "RECTANGLE"; l.size, l.size_y, l.energy = *size, e; o = bpy.data.objects.new(n, l); o.location = loc
        o.rotation_euler = (Vector((0, 0, .4)) - Vector(loc)).to_track_quat("-Z", "Y").to_euler(); o.visible_camera = False; stud.objects.link(o)


def standin(geoms):
    S = bpy.context.scene; camp, stud = collection("campus"), collection("studio")
    G = dict(asphalt=_box_mat("asphalt", "asphalt_02", .35), paving=_box_mat("paving", "concrete_pavement", .5), concrete=_box_mat("concrete", "concrete_floor_worn_001", .4),
             steel=_box_mat("steel_dark", color=(.03, .03, .035), rough=.4, metal=.6), wood=_box_mat("wood", color=(.33, .19, .09), rough=.5), orange=_box_mat("orange", color=(.75, .17, .02)),
             white=_box_mat("white", color=(.75, .75, .75)), glass=_box_mat("glass", color=(.03, .05, .06), rough=.05), leaf=_box_mat("leaf", color=(.06, .13, .03)))
    alias = dict(paving2="paving", granite="concrete", facade="concrete", steel_dark="steel", card="wood", corten="orange", bark="wood", window="glass", rubber="steel", carpaint="glass")
    groups = {}; bpy.ops.mesh.primitive_plane_add(size=160, location=(0, 0, -.001)); o = bpy.context.object; o.data.materials.append(G["asphalt"]); bpy.context.scene.collection.objects.unlink(o); camp.objects.link(o)
    for g in geoms:
        if g["type"] == "sphere": bpy.ops.mesh.primitive_uv_sphere_add(radius=g["size"][0])
        elif g["type"] == "box": bpy.ops.mesh.primitive_cube_add(size=2); bpy.context.object.scale = g["size"]
        else: bpy.ops.mesh.primitive_cylinder_add(radius=g["size"][0], depth=2 * g["size"][1], vertices=32)
        o = bpy.context.object; o.name = g["name"]; o.data.materials.append(G.get(alias.get(g["mat"], g["mat"]), G["concrete"]))
        o.location, o.rotation_mode, o.rotation_quaternion = g["pos"], "QUATERNION", _quat(g)
        for c in list(o.users_collection): c.objects.unlink(o)
        camp.objects.link(o)
        if g.get("dyn"): groups.setdefault(g["obj"], []).append((o, g))
    for n, L in groups.items():
        e = bpy.data.objects.new(n, None); camp.objects.link(e); e.location, e.rotation_mode, e.rotation_quaternion = L[0][1]["body_pos"], "QUATERNION", L[0][1]["body_quat"]
        bpy.context.view_layer.update()
        for o, g in L: o.parent = e; o.matrix_parent_inverse = e.matrix_world.inverted()
    studio_sweep(stud)
    w = bpy.data.worlds.new("w"); S.world = w; w.use_nodes = True; N, L = w.node_tree.nodes, w.node_tree.links; e = N.new("ShaderNodeTexEnvironment")
    e.image = bpy.data.images.load(os.path.join(HERE, "assets/polyhaven/urban_street_04/urban_street_04_4k.hdr")); L.new(e.outputs[0], N["Background"].inputs[0])


def choose_scene(which):
    """Show `campus` or `studio` (and hide the other one, lights included); the studio has a dim neutral world."""
    S = bpy.context.scene
    for n in ("campus", "studio"):
        c = bpy.data.collections.get(n)
        if c:
            c.hide_render = n != which
            for lc in S.view_layers[0].layer_collection.children:
                if lc.name == n: lc.exclude = n != which
    if which == "studio":
        if not bpy.data.collections["studio"].all_objects: studio_sweep(bpy.data.collections["studio"])
        w = bpy.data.worlds.get("studio") or bpy.data.worlds.new("studio"); S.world = w; w.use_nodes = True
        b = w.node_tree.nodes.get("Background"); b.inputs[0].default_value = (.75, .8, .85, 1); b.inputs[1].default_value = .12


def sun_direction():
    """Unit vector towards the light, for the shadow bounds."""
    for o in bpy.context.scene.objects:
        if o.type == "LIGHT" and o.data.type == "SUN" and not o.hide_render: return np.array((o.matrix_world.to_3x3() @ Vector((0, 0, 1))).normalized())
    try:
        import layout as L
        e, a = math.radians(L.SUN["el"]), math.radians(L.SUN["az"]); return np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    except Exception:
        return np.array([-.4, -.5, .75])


# ------------------------------------------------------------------------------------------------- robot, clutter, people
class Actors:
    """Everything that moves in a shot. `dynamic` lists the objects a locked-camera plate must not contain."""

    def __init__(self, F, s, studio):
        self.F, self.s, self.r, self.dynamic = F, s, FS.shot_rec(s), []
        self.col = collection("film_actors"); self.studio = studio
        self.rigid = [*self.r["B"], *self.r["D"]]                # finish.py finds the pose of a pixel's body by this number
        self.k = np.arange(-SUB, (s["n"] + 1) * SUB + 1) / SUB   # film frame of each key; Blender frame = film frame
        self.t = FS.rec_time(F, s, self.k)
        self.rubber = None; self.robot(); self.clutter()
        self.people = [] if studio else self.crowd()

    def goto(self, S, k):
        """Everything as it is in film frame k."""
        S.frame_set(int(k), subframe=k - int(k))
        if self.rubber: self.rubber.press()

    def body_track(self, P):
        X = [FS.pose(P, self.r["hz"], t) for t in self.t]; return np.array([x[0] for x in X]), np.array([x[1] for x in X])

    def robot(self):
        r = self.r; self.bodies = {}
        for b, P in r["B"].items():
            e = bpy.data.objects.new("B_" + b, None); self.col.objects.link(e); key_pose(e, self.k, *self.body_track(P)); self.bodies[b] = e
        m = bpy.data.objects.new("B_mast", None); self.col.objects.link(m); m.parent = self.bodies["base"]
        z = np.interp(self.t * r["hz"], np.arange(len(r["mast"])), r["mast"]); add = channels(m); add("location", 2, self.k, z); self.bodies["mast"] = m
        self.meta, self.parts = RM.load(ROBOT, self.col, film=MERGE and self.s.get("explode") is None)
        for name, o in self.parts.items():
            d = self.meta[name]; b = d["body"]; b = b + "i" if name.endswith("1") and b.startswith("tip") and b + "i" in self.bodies else b; h = Vector(r["home"].get(b, (0, 0, 0))); o.parent = self.bodies.get(b, self.bodies["base"]); o.matrix_parent_inverse = Matrix()
            o.matrix_basis = Matrix.Translation(-h) @ o.matrix_basis; o["rest"] = tuple(o.location)
            o.pass_index = 1 + self.rigid.index(b) if b in self.rigid and self.s.get("explode") is None else 0
            if self.s.get("explode") is not None:
                X = [float(FS.val(self.s["explode"], min(1, max(0, k / max(1, self.s["n"] - 1))))) for k in range(-1, self.s["n"] + 2)]
                off = np.array([FS.explode_offset(d, x) for x in X]) + np.array(o.location); add = channels(o)
                for i in range(3): add("location", i, np.arange(-1, self.s["n"] + 2), off[:, i])
            self.dynamic.append(o)

    def clutter(self):
        obj = self.r.get("dyn_obj", {}); self.moved, self.loose = [], []
        for b, P in self.r["D"].items():
            o = bpy.data.objects.get(obj.get(b, b))
            if o is None: print("no object for body", b); continue
            loc, q = self.body_track(P); moves = np.abs(loc - loc[0]).max() > 5e-4 or np.abs(np.abs((q * q[0]).sum(1)) - 1).max() > 1e-6
            key_pose(o, self.k, loc, q) if moves else self._rest(o, loc[0], q[0])
            self.loose.append(o)
            if moves:
                self.moved += [o]; L = [c for c in [o, *o.children_recursive] if c.type == "MESH"]; self.dynamic += L
                for c in L: c.pass_index = 1 + self.rigid.index(b)

    @staticmethod
    def _rest(o, p, q):
        o.animation_data_clear(); o.rotation_mode = "QUATERNION"; o.location, o.rotation_quaternion = p, q

    def crowd(self):
        r = self.r; n = max((len(p) for p in r["people"]), default=0)
        if not n: return []
        names = ["P_" + PP.CAST[i % len(PP.CAST)][0] for i in range(n)]; miss = [x for x in dict.fromkeys(names) if x not in bpy.data.collections]
        if miss:
            with bpy.data.libraries.load(PP.LIB) as (a, b): b.collections = miss
        data = np.load(PP.GAITS); out = []
        try:
            import layout as L; ground = L.ground
        except Exception: ground = None
        for i in range(n):
            tr = [p[i] for p in r["people"]]; src = bpy.data.collections[names[i]]; cast = PP.CAST[i % len(PP.CAST)]; mp = {}
            for o in src.objects: c = o.copy(); self.col.objects.link(c); mp[o] = c
            for o, c in mp.items():
                if o.parent in mp: c.parent = mp[o.parent]
                for md in c.modifiers:
                    if md.type == "ARMATURE" and md.object in mp: md.object = mp[md.object]
            arm = next(c for c in mp.values() if c.type == "ARMATURE"); bpy.context.view_layer.update(); rest = arm.matrix_world.copy(); w = PP.Walker(arm, cast, data, ground, seed=i); B_ = r["B"]["base"][:, :3]; A = w.solve(tr, r["hz"], B_[np.minimum(np.arange(len(tr)), len(B_) - 1)] + [0, 0, .1])
            i0, i1 = [int(np.clip(round(x), 0, len(tr) - 1)) for x in (self.t[0] * r["hz"] - 3, self.t[-1] * r["hz"] + 3)]; ii = np.arange(i0, i1 + 1)
            fr = (ii / r["hz"] - self.s["from"]) / self.s["speed"] * self.F["fps"] if self.s["speed"] else ii * 0.0
            base = rest.to_quaternion(); arm.parent = None; arm.scale = rest.to_scale(); arm.rotation_mode = "QUATERNION"
            q = np.array([(Quaternion((0, 0, 1), a) @ base)[:] for a in A["yaw"][ii]]); fr = np.maximum.accumulate(fr + np.arange(len(fr)) * 1e-7)
            for k in range(1, len(q)):
                if q[k] @ q[k - 1] < 0: q[k] *= -1
            add = channels(arm)
            for k in range(3): add("location", k, fr, A["loc"][ii, k])
            for k in range(4): add("rotation_quaternion", k, fr, q[:, k])
            for b, v in A["bones"].items():
                pb = arm.pose.bones[b]; pb.rotation_mode = "QUATERNION"
                if v.ndim == 1: pb.rotation_quaternion = v; continue
                for k in range(4): add(f'pose.bones["{b}"].rotation_quaternion', k, fr, v[ii, k])
            ms = [c for c in mp.values() if c.type == "MESH"]; self.dynamic += ms; out.append(dict(arm=arm, meshes=ms, walker=w, anim=A, rest_matrix=rest))
        return out


# ------------------------------------------------------------------------------------------------- overlays: what the robot sees and plans
def glow(name, color, strength, alpha=1.0, edge=False, lines=0.0):
    """Unlit luminous material; soft edges across uv.x, or a line pattern on the unit cells of the uv map."""
    m = bpy.data.materials.new(name); m.use_nodes = True; nt = m.node_tree; N, L = nt.nodes, nt.links; N.clear()
    out, e, t, mx = N.new("ShaderNodeOutputMaterial"), N.new("ShaderNodeEmission"), N.new("ShaderNodeBsdfTransparent"), N.new("ShaderNodeMixShader")
    e.inputs[0].default_value = (*color, 1); e.inputs[1].default_value = strength; L.new(t.outputs[0], mx.inputs[1]); L.new(e.outputs[0], mx.inputs[2]); L.new(mx.outputs[0], out.inputs[0]); mx.inputs[0].default_value = alpha
    at = N.new("ShaderNodeAttribute"); at.attribute_name = "tint"
    if edge or lines:
        uv = N.new("ShaderNodeUVMap"); sx = N.new("ShaderNodeSeparateXYZ"); L.new(uv.outputs[0], sx.inputs[0])

        def op(o, a, b=0.0, c=0.0):
            n = N.new("ShaderNodeMath"); n.operation = o
            for k, v in enumerate((a, b, c)):
                if isinstance(v, (int, float)): n.inputs[k].default_value = v
                else: L.new(v, n.inputs[k])
            return n.outputs[0]
        if edge:
            d = op("ABSOLUTE", op("SUBTRACT", sx.outputs[0], .5)); a = op("SUBTRACT", 1.0, op("SMOOTH_MIN", 1.0, op("MULTIPLY", d, 2.0), .05)); a = op("MINIMUM", op("MULTIPLY", a, 5.0), 1.0)
            a = op("MULTIPLY", a, op("MULTIPLY", at.outputs["Fac"], alpha))
        else:
            q = [op("ABSOLUTE", op("SUBTRACT", op("FRACT", sx.outputs[k]), .5)) for k in (0, 1)]; a = op("MULTIPLY", op("GREATER_THAN", op("MAXIMUM", *q), .5 - lines), op("MULTIPLY", at.outputs["Fac"], alpha))
        L.new(a, mx.inputs[0])
    m.cycles.emission_sampling = "NONE"
    return m


class Overlays:
    def __init__(self, F, s, act):
        self.F, self.s, self.r, self.col, self.act, self.key, self.ob = F, s, act.r, act.col, act, {}, {}
        self.mat = dict(path=glow("ov_path", (1.0, .42, .14), 1.2, .45, edge=True), goal=glow("ov_goal", (1.0, .42, .14), 1.2, .40, edge=True),
                        points=glow("ov_points", (.16, .60, 1.0), 2.2), grid=glow("ov_grid", (.30, .70, 1.0), 1.0, .45, lines=.025))
        try:
            import layout as L; self.ground = L.ground
        except Exception: self.ground = lambda x, y: np.zeros(np.shape(x))

    def _ribbon(self, name, P, w, fade=None):
        P = np.asarray(P, float); d = np.gradient(P[:, :2], axis=0); d /= np.maximum(1e-9, np.linalg.norm(d, axis=1, keepdims=True)); nrm = np.c_[-d[:, 1], d[:, 0]] * w / 2
        lift = lambda q: np.c_[q, np.maximum.reduce([self.ground(q[:, 0] + a, q[:, 1] + b) for a in (-.02, .02) for b in (-.02, .02)]) + .008]
        a, b = lift(P[:, :2] + nrm), lift(P[:, :2] - nrm); n = len(P); v = np.empty((2 * n, 3)); v[::2], v[1::2] = a, b
        ob = mesh_object(name, v, [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(n - 1)], self.mat[name], self.col)
        uv = ob.data.uv_layers.new(name="UVMap"); vi = np.empty(len(ob.data.loops), int); ob.data.loops.foreach_get("vertex_index", vi); uv.data.foreach_set("uv", np.c_[vi % 2, vi // 2 / n].ravel())
        at = ob.data.attributes.new("tint", "FLOAT", "POINT"); at.data.foreach_set("value", np.repeat(np.ones(n) if fade is None else fade, 2)); return ob

    def _set(self, name, val, make):
        if self.key.get(name) is val and val is not None: return
        old = self.ob.pop(name, None)
        if old: me = old.data; bpy.data.objects.remove(old); getattr(bpy.data, "pointclouds" if me.id_type == "POINTCLOUD" else "meshes").remove(me)
        self.key[name] = val; ob = make(val) if val is not None else None
        if ob: self.ob[name] = ob; ob.visible_shadow = False; ob["dyn"] = 1; tag_dynamic(ob)

    def update(self, k):
        t = float(FS.rec_time(self.F, self.s, k)); i = t * self.r["hz"]; ov = self.s["overlays"]
        if "path" in ov:
            P = FS.latest(self.r["path"], i)
            if P and len(P) > 2:                                   # starts under the robot, fades in from there
                P = np.array(P)[:, :2]; here = FS.pose(self.r["B"]["base"], self.r["hz"], t)[0][:2]; j = int(np.argmin(np.hypot(*(P - here).T))); P = P[max(0, j):]
                c = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
                if c[-1] > .2:
                    m = np.arange(0, c[-1], .03); X = np.stack([np.interp(m, c, P[:, q]) for q in (0, 1)], 1); g = np.exp(-.5 * (np.arange(-6, 7) / 2.5) ** 2); g /= g.sum()
                    X = np.stack([np.convolve(np.pad(X[:, q], 6, mode="edge"), g, "valid") for q in (0, 1)], 1); fa = np.clip((m - .28) / .5, 0, 1) * np.clip((c[-1] - m) / .3, 0, 1)
                    self._set("path", X, lambda X: self._ribbon("path", X, .018, fa))
        if "goal" in ov:
            g = FS.latest(self.r["goal"], i); a = np.linspace(0, 2 * math.pi, 73)
            if g and self.key.get("goal_") != g: self.key["goal_"] = g; self._set("goal", np.c_[g[0] + .18 * np.cos(a), g[1] + .18 * np.sin(a)], lambda X: self._ribbon("goal", X, .012))
        if "points" in ov: self._set("points", FS.latest(self.r["points"], i), self._points)
        if "grid" in ov: self._set("grid", FS.latest(self.r["grid"], i), self._grid)

    def _points(self, P):
        P = np.asarray(P, np.float32); me = bpy.data.pointclouds.new("points"); me.resize(len(P)); me.attributes["position"].data.foreach_set("vector", P.ravel())
        a = me.attributes.get("radius") or me.attributes.new("radius", "FLOAT", "POINT"); a.data.foreach_set("value", np.full(len(P), .0055, np.float32)); me.materials.append(self.mat["points"])
        ob = bpy.data.objects.new("points", me); self.col.objects.link(ob); return ob

    def _grid(self, G):
        nx, ny = G["n"]; z = np.array([np.nan if v is None else v for v in G["z"]], float).reshape(nx, ny); I, J = np.meshgrid(np.arange(nx), np.arange(ny), indexing="ij"); ok = np.isfinite(z)
        v = np.stack([G["x0"] + I * G["d"], G["y0"] + J * G["d"], np.where(ok, z, 0) + .012], -1).reshape(-1, 3); q = ok[:-1, :-1] & ok[1:, :-1] & ok[1:, 1:] & ok[:-1, 1:]; a, b = np.nonzero(q)
        f = np.stack([a * ny + b, (a + 1) * ny + b, (a + 1) * ny + b + 1, a * ny + b + 1], 1); ob = mesh_object("grid", v, f.tolist(), self.mat["grid"], self.col)
        uv = ob.data.uv_layers.new(name="UVMap"); vi = np.empty(len(ob.data.loops), int); ob.data.loops.foreach_get("vertex_index", vi); uv.data.foreach_set("uv", np.c_[vi // ny, vi % ny].astype(float).ravel())
        c = v[:, :2] - np.array(FS.pose(self.r["B"]["base"], self.r["hz"], 0)[0][:2]) * 0; at = ob.data.attributes.new("tint", "FLOAT", "POINT"); m = c.mean(0); d = np.abs(c - m).max(1) / (np.abs(c - m).max() + 1e-9)
        at.data.foreach_set("value", np.clip((1 - d) * 4, 0, 1)); return ob


# ------------------------------------------------------------------------------------------------- render set-up
def tag_dynamic(ob):
    """Materials of moving things write their pixel coverage to the `dyn` pass (used to lay them over the plate)."""
    for sl in ob.material_slots if ob.type != "POINTCLOUD" else [type("S", (), dict(material=m)) for m in ob.data.materials]:
        m = sl.material
        if m is None or m.get("dyn"): continue
        m["dyn"] = 1; N = m.node_tree.nodes; a = N.new("ShaderNodeOutputAOV"); a.aov_name = "dyn"; a.inputs["Value"].default_value = 1.0
        a = N.new("ShaderNodeOutputAOV"); a.aov_name = "bid"; i = N.new("ShaderNodeObjectInfo"); m.node_tree.links.new(i.outputs["Object Index"], a.inputs["Value"])


def gpu():
    """FILM_DEVICE=GPU: OptiX, else CUDA; stops when there is neither (never silently on the processor). Default: processor."""
    if os.environ.get("FILM_DEVICE", "CPU") != "GPU": return "CPU"
    p = bpy.context.preferences.addons["cycles"].preferences
    for t in ("OPTIX", "CUDA"):
        try: p.compute_device_type = t; p.refresh_devices()
        except TypeError: continue
        if any(d.type == t for d in p.devices):
            for d in p.devices: d.use = d.type == t
            return "GPU"
    raise SystemExit("FILM_DEVICE=GPU, but Blender finds neither OptiX nor CUDA")


def setup(q, threads):
    S = bpy.context.scene; S.render.engine = "CYCLES"; c = S.cycles; c.device = gpu(); S.render.threads_mode = "FIXED"; S.render.threads = threads
    S.render.use_persistent_data = True; S.render.film_transparent = False
    c.use_adaptive_sampling = True; c.adaptive_threshold = q["noise"]; c.adaptive_min_samples = 5; c.use_light_tree = sum(o.type == "LIGHT" for o in S.objects) > 12; c.sampling_pattern = "AUTOMATIC"
    c.max_bounces, c.diffuse_bounces, c.glossy_bounces, c.transmission_bounces, c.transparent_max_bounces, c.volume_bounces = 6, 2, 3, 6, 16, 0
    c.sample_clamp_direct, c.sample_clamp_indirect, c.blur_glossy, c.caustics_reflective, c.caustics_refractive = 0, 6, .8, False, False
    c.use_fast_gi = True; c.fast_gi_method = "REPLACE"; c.ao_bounces_render = 2
    c.use_denoising = True; c.denoiser = "OPENIMAGEDENOISE"; c.denoising_input_passes = "RGB_ALBEDO_NORMAL"; c.denoising_prefilter = "FAST"; c.denoising_quality = "BALANCED"
    c.pixel_filter_type = "BLACKMAN_HARRIS"; c.filter_width = 1.4; c.use_animated_seed = True; c.debug_use_spatial_splits = False; c.debug_use_compact_bvh = COMPACT; c.tile_size = 4096; c.use_auto_tile = False
    S.render.use_motion_blur = True; S.render.motion_blur_position = "CENTER"; S.render.motion_blur_shutter = .5
    for ob in S.objects:                                            # deformation blur with one step; static things need none
        if ob.type == "MESH": ob.cycles.use_motion_blur = False
    vl = S.view_layers[0]; vl.use_pass_z = True
    for n in ("dyn", "bid"):                                    # coverage of moving things, number of their rigid body
        if n not in [a.name for a in vl.aovs]: a = vl.aovs.add(); a.name, a.type = n, "VALUE"
    im = S.render.image_settings; im.media_type = "MULTI_LAYER_IMAGE"; im.file_format = "OPEN_EXR_MULTILAYER"; im.color_depth = "16"; im.exr_codec = "ZIP"
    S.render.use_compositing = False; S.render.use_sequencer = False; S.render.resolution_percentage = 100
    S.render.resolution_x, S.render.resolution_y = q["w"], q["h"]
    if S.camera is None or S.camera.name != "film_cam":
        cam = bpy.data.cameras.new("film_cam"); co = bpy.data.objects.new("film_cam", cam); S.collection.objects.link(co); S.camera = co
    return S


def key_camera(F, s, S):
    co = S.camera; cam = co.data; cam.sensor_width = 36; cam.clip_start, cam.clip_end = .02, 500; k = np.arange(-2, 2 * s["n"] + 3) / 2
    C = [FS.camera(F, s, x) for x in k]; key_pose(co, k, np.array([c["pos"] for c in C]), np.array([Matrix(c["R"].tolist()).to_quaternion()[:] for c in C])); cam.dof.use_dof = True; cam.dof.aperture_blades = 7; cam.dof.aperture_rotation = .3
    S.render.motion_blur_shutter = s["camera"].get("shutter", .3)
    return C


def lens(F, s, S, k):
    c = FS.camera(F, s, k); d = S.camera.data; d.lens, d.dof.focus_distance, d.dof.aperture_fstop = c["lens"], c["focus"], c["fstop"]; return c


# ------------------------------------------------------------------------------------------------- which part of a frame moves
class Bounds:
    """Rectangles of the picture that hold moving things, their shadows and contact shadows."""

    def __init__(self, F, S, act):
        self.F, self.S, self.act, self.sun = F, S, act, sun_direction(); self.v = {}
        self.dyn = set(act.dynamic)

    def sample(self, dg, o):
        """A few dozen world points on the hull of an object: corners of its bounding box and scattered vertices."""
        e = o.evaluated_get(dg); M = np.array(e.matrix_world)
        if len(o.data.vertices) > 400 and any(m.type == "ARMATURE" for m in o.modifiers):
            me = e.data; co = np.empty(3 * len(me.vertices), np.float32); me.vertices.foreach_get("co", co); p = co.reshape(-1, 3)[::max(1, len(me.vertices) // 160)]
        else: p = np.array([c[:] for c in o.bound_box])
        return p @ M[:3, :3].T + M[:3, 3]

    def boxes(self, k, q, cam, rmax=3, pad=16):
        S = self.S; dg = bpy.context.evaluated_depsgraph_get(); g = {}; w, h = q["w"], q["h"]; sc = w / self.F["width"]
        for o in self.act.dynamic:
            root = o.parent.name if o.parent and o.parent.type == "ARMATURE" else "robot" if o.name in self.act.parts else o.name
            g.setdefault(root, []).append(self.sample(dg, o))
        rects, shade = [], []

        def box(A, need=0.0, pad=pad):
            """Rectangle around points; what passes behind the camera is taken to leave the picture at the bottom."""
            px, z = FS.project(cam, self.F, A); px = px * sc; f = z > .15
            if not f.any(): return None
            behind = need and (~f).mean() > need; px = px[f]; a, b = np.floor(px.min(0)).astype(int) - pad, np.ceil(px.max(0)).astype(int) + pad
            if behind: a[:], b[:] = 0, (w, h)
            elif (~f).any(): b[1] = h
            a, b = np.clip(a, 0, (w, h)), np.clip(b, 0, (w, h)); return [*a, *b] if (b - a).min() > 2 else None
        for n, P in g.items():
            P = np.concatenate(P); hits = []
            for p in P[::max(1, len(P) // 120)]:                      # shadow: follow the light from the object to what it hits
                x = Vector(p)
                for _ in range(12):
                    ok, x, _n, _i, hit, _m = S.ray_cast(dg, x - Vector(self.sun) * .004, Vector(-self.sun), distance=12)
                    if not ok: break
                    if hit.original not in self.dyn: hits.append(x[:]); break
            lo = P[P[:, 2] < P[:, 2].min() + .25]; ring = np.concatenate([lo + d for d in ([.10, 0, -.02], [-.10, 0, -.02], [0, .10, -.02], [0, -.10, -.02])])
            r = box(np.concatenate([P, ring]), need=.02, pad=8); r and rects.append(r)
            wide = np.concatenate([lo + d for d in ([.3, 0, -.03], [-.3, 0, -.03], [0, .3, -.03], [0, -.3, -.03])] + ([np.array(hits)] if hits else [])); r = box(wide); r and shade.append(r)
        for n, o in self.ov():
            r = box(np.array([v.co[:] for v in o.data.vertices])) if o.type == "MESH" and len(o.data.vertices) else [0, 0, w, h]; r and rects.append(r)

        def join(R, limit, spp):
            area = lambda r: (r[2] - r[0]) * (r[3] - r[1]); fixed = .65 / spp * w * h                             # a separate render costs as much as 0.65 samples per pixel of the whole picture (measured)
            while len(R) > 1:                                     # join while it saves work
                best = None
                for i in range(len(R)):
                    for j in range(i):
                        u = [min(R[i][0], R[j][0]), min(R[i][1], R[j][1]), max(R[i][2], R[j][2]), max(R[i][3], R[j][3])]; c = area(u) - area(R[i]) - area(R[j]) - fixed
                        if best is None or c < best[0]: best = (c, i, j, u)
                if best[0] > 0 and len(R) <= limit: break
                _, i, j, u = best; R = [r for k_, r in enumerate(R) if k_ not in (i, j)] + [u]
            return R
        few = max(3, round(.3 * q["spp"])); rects = join(rects, rmax, q["spp"]); shade = [r for r in join(shade, 2, few) if not any(q[0] <= r[0] and q[1] <= r[1] and q[2] >= r[2] and q[3] >= r[3] for q in rects)]
        return [(r, few) for r in shade] + [(r, q["spp"]) for r in rects]      # shadows need few samples: only their ratio to the plate counts

    def ov(self):
        return list(self.act.overlays.ob.items()) if getattr(self.act, "overlays", None) else []


def render(path, border=None, q=None):
    S = bpy.context.scene; w, h = S.render.resolution_x, S.render.resolution_y; S.render.use_border = S.render.use_crop_to_border = border is not None
    if border: S.render.border_min_x, S.render.border_max_x, S.render.border_min_y, S.render.border_max_y = (border[0] + .1) / w, (border[2] + .1) / w, (h - border[3] + .1) / h, (h - border[1] + .1) / h
    S.render.filepath = path[:-4] + ".tmp.exr"; bpy.ops.render.render(write_still=True); os.replace(S.render.filepath, path)


def hero(F, act, cam, q, pad=10):
    """Moving camera: the robot again with more samples, in its own rectangle."""
    if not q.get("hero") or act.s.get("explode") is not None: return []
    dg = bpy.context.evaluated_depsgraph_get(); P = []
    for o in act.parts.values(): e = o.evaluated_get(dg); P += [(e.matrix_world @ Vector(c))[:] for c in e.bound_box]
    px, z = FS.project(cam, F, np.array(P)); px = px * q["w"] / F["width"]
    if (z < .1).any(): return []
    a, b = np.clip(np.floor(px.min(0)).astype(int) - pad, 0, (q["w"], q["h"])), np.clip(np.ceil(px.max(0)).astype(int) + pad, 0, (q["w"], q["h"]))
    return [([*a, *b], q["hero"])] if (b - a).min() > 8 else []


def plate(F, s, S, act, q, path):
    """Background of a locked camera without the moving things, as an equirectangular window that holds every view of the shot."""
    C = [FS.camera(F, s, k) for k in np.arange(-1, s["n"] + 1, .5)]; w, h = F["width"], F["height"]; D = []
    for c in C:
        x, y = [np.linspace(-1, 1, 13) * a * 18 / c["lens"] for a in (1.0, h / w)]
        for a in x: D += [c["R"] @ np.array([a, y[0], -1]), c["R"] @ np.array([a, y[-1], -1])]
        for a in y: D += [c["R"] @ np.array([x[0], a, -1]), c["R"] @ np.array([x[-1], a, -1])]
    D = np.array(D); D /= np.linalg.norm(D, axis=1, keepdims=True); f0 = C[len(C) // 2]["R"][:, 2] * -1; yaw = math.atan2(f0[1], f0[0]); lon = (np.arctan2(D[:, 1], D[:, 0]) - yaw + math.pi) % (2 * math.pi) - math.pi; lat = np.arcsin(D[:, 2])
    m = math.radians(.6); lo0, lo1, la0, la1 = lon.min() - m, lon.max() + m, lat.min() - m, lat.max() + m; dens = 1.15 * max(c["lens"] for c in C) / 36 * q["w"]
    W, H = int(math.ceil((lo1 - lo0) * dens)), int(math.ceil((la1 - la0) * dens)); co, cam = S.camera, S.camera.data; ad = co.animation_data.action, co.animation_data.action_slot; co.animation_data.action = None
    # Cycles' equirect: longitude grows to the left of the picture; camera looks along -z with y up, turned to the yaw
    co.location = C[0]["pos"]; co.rotation_quaternion = Matrix(((math.sin(yaw), 0, -math.cos(yaw)), (-math.cos(yaw), 0, -math.sin(yaw)), (0, 1, 0))).to_quaternion()
    cam.type = "PANO"; cam.panorama_type = "EQUIRECTANGULAR"; cam.longitude_min, cam.longitude_max, cam.latitude_min, cam.latitude_max = -lo1, -lo0, la0, la1
    keep = S.render.resolution_x, S.render.resolution_y, S.cycles.samples, S.cycles.adaptive_threshold, S.render.use_motion_blur
    S.render.resolution_x, S.render.resolution_y, S.cycles.samples, S.cycles.adaptive_threshold, S.render.use_motion_blur = W, H, q["plate_spp"], q["noise"] / 2, False
    fo = [c["focus"] for c in C]; cam.dof.focus_distance = float(np.median(fo)); cam.dof.aperture_fstop = C[0]["fstop"]
    hid = [o for o in act.dynamic if not o.hide_render]
    for o in hid: o.hide_render = True
    render(path)
    for o in hid: o.hide_render = False
    S.render.resolution_x, S.render.resolution_y, S.cycles.samples, S.cycles.adaptive_threshold, S.render.use_motion_blur = keep; cam.type = "PERSP"; co.animation_data.action, co.animation_data.action_slot = ad
    json.dump(dict(yaw=yaw, lon=[lo0, lo1], lat=[la0, la1], size=[W, H], focus=cam.dof.focus_distance), open(path[:-4] + ".json", "w"))


# ------------------------------------------------------------------------------------------------- shots
_state = dict(scene=None)


# ------------------------------------------------------------------------------------------------- only what the shot needs
SHRINK = """
import json, sys
import numpy as np
from PIL import Image
Image.MAX_IMAGE_PIXELS = None
for src, dst, n in json.load(open(sys.argv[1])):
    im = Image.open(src); im.load(); k = n / max(im.size)
    if im.mode == "P": im = im.convert("RGBA" if "transparency" in im.info else "RGB")
    im.resize([max(1, round(c * k)) for c in im.size], Image.BOX if im.mode.startswith("I") else Image.LANCZOS).save(dst[:-4] + ".part.png", compress_level=1)
    import os; os.replace(dst[:-4] + ".part.png", dst)
"""


def _images(nt, seen):
    for n in nt.nodes:
        if n.type == "TEX_IMAGE" and n.image: yield n.image
        elif n.type == "GROUP" and n.node_tree and n.node_tree not in seen: seen.add(n.node_tree); yield from _images(n.node_tree, seen)


def diet(F, s, S, act, tile=2.5, over=3.0):
    """Memory and loading time: small things that this shot never sees are left out, and every texture gets the size that the picture can
    show at its nearest distance to the camera (over: texels per pixel, for a texture that covers `tile` metres)."""
    dyn = set(act.dynamic); C = [FS.camera(F, s, k) for k in range(0, s["n"], 6)] + [FS.camera(F, s, s["n"] - 1)]; pos = np.array([c["pos"] for c in C], float); aim = np.array([-c["R"][:, 2] for c in C])
    half = np.array([math.atan(math.hypot(18, 18 * F["height"] / F["width"]) / c["lens"]) for c in C]) + .06; pix = np.array([36 / c["lens"] / S.render.resolution_x for c in C])
    near = np.full(len(C), 1.0); need, gone = {}, 0                      # moving things: as if 1 m away
    for o in list(S.objects):
        if o.type not in ("MESH", "CURVE", "SURFACE", "FONT") or o.hide_render: continue
        if o in dyn: d, vis = near, np.ones(len(C), bool)
        else:
            bb = np.array([o.matrix_world @ Vector(c) for c in o.bound_box]); lo, hi = bb.min(0), bb.max(0); d = np.linalg.norm(np.maximum(np.maximum(lo - pos, pos - hi), 0), axis=1); c, r = (lo + hi) / 2, np.linalg.norm(hi - lo) / 2
            e = c - pos; l = np.linalg.norm(e, axis=1) + 1e-9; vis = (d < .5) | (np.arccos(np.clip((e * aim).sum(1) / l, -1, 1)) - np.arcsin(np.clip(r / l, 0, 1)) < half)
            if r < 1.0 and not vis.any() and d.min() > 5: o.hide_render = True; gone += 1; continue
        n = over * tile / (pix * np.maximum(d, .4)); n = float(n[vis].max()) if vis.any() else 128.0
        for m in {q.material for q in o.material_slots if q.material and q.material.node_tree}:
            for im in _images(m.node_tree, set()): need[im] = max(need.get(im, 0), n)
    d = os.path.join(FS.OUT, "tex"); os.makedirs(d, exist_ok=True); jobs, new, was, now = [], [], 0, 0
    for im in bpy.data.images:
        if im.source != "FILE" or im.filepath.lower().endswith((".hdr", ".exr")): continue
        if im not in need: continue
        pk = im.packed_file; src = bpy.path.abspath(im.filepath); w = max(im.size) if not pk else 0
        key = hashlib.sha1(pk.data if pk else f"{src} {os.path.getmtime(src)}".encode()).hexdigest()[:16]
        if pk: src = f"{d}/{key}.src"; os.path.exists(src) or open(src, "wb").write(pk.data)
        w = max(im.size); n = int(2 ** math.ceil(math.log2(min(max(need[im], 128), 8192)))); was += im.size[0] * im.size[1]; k = min(1, n / w) if w else 1; now += im.size[0] * im.size[1] * k * k
        if w and n < w: f = f"{d}/{key}_{n}.png"; os.path.exists(f) or jobs.append((src, f, n)); new.append((im, f))
        im.buffers_free()
    if jobs:
        j = f"{d}/jobs{os.getpid()}.json"; json.dump(jobs, open(j, "w")); subprocess.run([FPY, "-c", SHRINK, j], check=True); os.remove(j)
    for im, f in new:
        if im.packed_file: im.unpack(method="REMOVE")
        cs, al = im.colorspace_settings.name, im.alpha_mode; im.filepath = f; im.colorspace_settings.name = cs; im.alpha_mode = al
    print(f"left out {gone} things out of sight; textures {was * 4 / 2**20:.0f} -> {now * 4 / 2**20:.0f} MB", flush=True)


def load_shot(F, s, q, threads):
    """A fresh scene for every shot: the environment file loads in seconds and nothing of the last shot can leak into this one."""
    environment(FS.rec(s["rec"])["geoms"]); bpy.context.preferences.edit.use_global_undo = False
    choose_scene(s["scene"]); S = setup(q, threads); act = Actors(F, s, s["scene"] == "studio"); act.overlays = Overlays(F, s, act)
    for o in act.dynamic: o.cycles.use_motion_blur = True; o.cycles.motion_steps = 1; o.cycles.use_deform_motion = any(m.type == "ARMATURE" for m in o.modifiers); tag_dynamic(o)      # rigid parts: only their pose moves
    key_camera(F, s, S); act.goto(S, 0)
    act.rubber = touch.Rubber(act, touch.surroundings(act), (lambda x, y: 0 * x) if act.studio else None) if s.get("explode") is None else None; act.goto(S, 0)
    if DIET: diet(F, s, S, act)
    return S, act


def claim(path):
    """Lock a job against other workers; locks of dead processes are taken over."""
    try:
        fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY); os.write(fd, str(os.getpid()).encode()); os.close(fd); return True
    except FileExistsError:
        try:
            pid = int(open(path).read() or 0); os.kill(pid, 0); return False
        except (ProcessLookupError, ValueError):
            try: os.remove(path)
            except FileNotFoundError: pass
            return claim(path)
        except (FileNotFoundError, PermissionError): return False


def worker(F, ids, qn, threads, frames=None):
    for s in F["shots"]:
        if ids != "all" and s["id"] not in ids.split(","): continue
        d = os.path.join(RAW, qn, s["id"]); os.makedirs(d, exist_ok=True); todo = [k for k in (frames or range(s["n"])) if k < s["n"] and not os.path.exists(f"{d}/f{k:04d}.json")]
        st = FS.is_static(s) and not s.get("full") and s["scene"] != "studio"
        if not todo: continue
        q = Q[qn] if st else {**Q[qn], **Q[qn]["full"]}; now, f = FS.inputs(s), f"{d}/inputs.json"
        if not os.path.exists(f): json.dump(now, open(f + f".{os.getpid()}", "w")); os.replace(f + f".{os.getpid()}", f)
        elif json.load(open(f)) != now: print(f"inputs of {s['id']} changed during the render: {json.load(open(f))} -> {now}", flush=True); sys.exit(3)      # never mix two robots in one shot
        S, act = load_shot(F, s, q, threads); B = Bounds(F, S, act) if st else None; p = f"{d}/plate.exr"
        if st:
            while not os.path.exists(p[:-4] + ".json"):
                if claim(p + ".lock"):
                    t = time.time(); c = time.process_time(); act.goto(S, 0); plate(F, s, S, act, q, p); os.remove(p + ".lock"); print(f"{s['id']} plate {time.time() - t:.0f} s, {time.process_time() - c:.0f} core-s", flush=True)
                else: time.sleep(3)
        for k in todo:
            f = f"{d}/f{k:04d}"
            if os.path.exists(f + ".json") or not claim(f + ".lock"): continue
            if os.path.exists(f + ".json"): os.remove(f + ".lock"); continue
            t, c = time.time(), time.process_time(); act.overlays.update(k); [setattr(o.cycles, "use_motion_blur", False) for _, o in B.ov()] if B else None; act.goto(S, k); cam = lens(F, s, S, k); S.cycles.seed = 0
            work = B.boxes(k, q, cam) if st else [(None, q["spp"])] + hero(F, act, cam, q); boxes = [b for b, _ in work]
            for i, (b, n) in enumerate(work): S.cycles.samples = n; render(f"{f}_r{i}.exr", b)
            json.dump(dict(w=q["w"], h=q["h"], boxes=[b or [0, 0, q["w"], q["h"]] for b in boxes], wall=time.time() - t, cpu=time.process_time() - c), open(f + ".tmp", "w"), default=int); os.replace(f + ".tmp", f + ".json"); os.remove(f + ".lock")
            print(f"{s['id']} {k} {time.time() - t:.1f} s, {time.process_time() - c:.1f} core-s, {sum((b[2] - b[0]) * (b[3] - b[1]) / q['w'] / q['h'] * n if b else n for b, n in work):.1f} samples per pixel of the whole picture, {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 2**20:.1f} GB", flush=True)


def opt(name, default):
    a = sys.argv
    return type(default)(a[a.index("--" + name) + 1]) if "--" + name in a else default


def main():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]; F = FS.film(); th = opt("threads", 2)
    if a[0] == "worker":
        fr = opt("frames", ""); worker(F, a[1], opt("quality", "final"), th, range(*[int(x) if x else None for x in fr.split(":")]) if fr else None)
    elif a[0] in ("still", "save"):
        s = FS.shot(F, a[1]); k = int(a[2]) if len(a) > 2 and a[2].isdigit() else 0; q = dict(Q["best"]); sc = opt("scale", 1.0); q.update(w=int(q["w"] * sc), h=int(q["h"] * sc))
        S, act = load_shot(F, s, q, th); act.overlays.update(k); act.goto(S, k); lens(F, s, S, k); S.cycles.samples = opt("samples", 64)
        if a[0] == "save": p = os.path.join(FS.OUT, s["id"] + ".blend"); bpy.ops.wm.save_as_mainfile(filepath=p); print("wrote", p); return
        t, c = time.time(), time.process_time(); p = os.path.join(FS.OUT, f"still_{s['id']}_{k:04d}.exr"); render(p); print("wrote", p, f"{time.time() - t:.0f} s, {time.process_time() - c:.0f} core-s, {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 2**20:.1f} GB")


if __name__ == "__main__":
    main()
