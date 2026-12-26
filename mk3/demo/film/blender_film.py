"""
Photoreal renderer of the demo film: Blender Cycles plays the recordings of the physics simulation. Nothing here moves the
robot, the clutter or the people's paths: every pose comes from a recording (demo/record.py).

    $BPY blender_film.py -- worker <shot,shot|all> [--threads 2] [--quality q] [--frames a:b:step] [--seconds n]   render missing frames (render.py calls this)
    $BPY blender_film.py -- still  <shot> <frame> [--scale .5] [--samples 48]                         one full frame -> out/still_<shot>_<frame>.exr
    $BPY blender_film.py -- save   <shot> [frame]                                                     out/<shot>.blend, to look around in Blender

Scene: CAMPUS (the packed town), for home, inside and end WORKSHOP (world/workshop.py), both with the checksum in scenes.json; SCENE=any: another file, SCENE=boxes: a simple stand-in. Robot: mk3/out/robot.glb.
Output per shot in out/raw/<quality>/<shot>/: f####.exr (scene-linear RGB) + f####.json. FILM_DEVICE=GPU renders on the graphics card.
"""
import csv
import hashlib
import json
import math
import os
import resource
import subprocess
import sys
import time
import types

import bpy
import bmesh  # after bpy: it is there only then
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "world")]
import filmspec as FS  # noqa: E402
import people as PP  # noqa: E402
from paths import place  # noqa: E402
import robot_materials as RM  # noqa: E402
import touch  # noqa: E402

ROBOT = FS.ROBOT
RAW = os.path.join(FS.OUT, "raw")
FPY = place("FPY")
DIET = os.environ.get("FILM_DEVICE") != "GPU"                    # on the processor: small textures for what is far, nothing out of sight
MERGE = True                                                     # leave out the robot's hidden parts and join the rest per body and material
SUB = 4                                                          # keys per film frame for the robot and clutter
# every frame is rendered whole; spp: at most, noise: where a pixel stops earlier. measure: as final, for its time and noise, never in the film; check: every 12th frame before a shot is rendered (--frames ::12); draft: for a look on the processor
# noise .03 instead of .015: 54 s instead of 77 s a frame, and no further from the reference than a second reference with another seed (1.18 against 1.09 of 255).
# Tried and refused (tools/cost_find.py, J3, kerb): no light tree (a quarter faster, 2.4 times the noise), hiding things out of the picture (3 % brighter: they throw shade)
Q = dict(final=dict(w=1920, h=1080, spp=192, noise=.03), check=dict(w=1920, h=1080, spp=64, noise=.03), measure=dict(w=1920, h=1080, spp=192, noise=.03), preview=dict(w=960, h=540, spp=64, noise=.03), draft=dict(w=640, h=360, spp=24, noise=.05))


# ------------------------------------------------------------------------------------------------- small helpers
def channels(ob, name="film", kind="OBJECT"):
    """Fresh layered action on an object -> function(data_path, index, frames, values) that adds a linear curve."""
    ad = ob.animation_data_create(); act = bpy.data.actions.new(f"{ob.name}_{name}"); ad.action = act
    slot = act.slots.new(id_type=kind, name=ob.name); ad.action_slot = slot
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
def scene_file(s):
    """The scene file of a shot. Only the file named in scenes.json, else it stops: SCENE=any takes another one, SCENE=boxes none (a stand-in from the solids stored in the recording)."""
    which = os.environ.get("SCENE", ""); f = FS.world(s); why = None if which == "boxes" or which == "any" and os.path.exists(f) else FS.pinned(s)
    if why: raise SystemExit(f"NOT THE FILM'S SCENE: {why}. On purpose: SCENE=any, or SCENE=boxes for a stand-in")
    return None if which == "boxes" else f


def environment(geoms, s=None):
    """Open the scene file of a shot (default: the town), or build the stand-in."""
    scene = scene_file(s or dict(scene="campus"))
    if scene:
        bpy.ops.wm.open_mainfile(filepath=scene, use_scripts=False)
        world = os.path.realpath(os.path.join(HERE, "..", "world"))
        for im in bpy.data.images:                               # the file may have been saved somewhere else: find its textures again
            if im.source == "FILE" and not im.packed_file and not os.path.exists(bpy.path.abspath(im.filepath)):
                f = im.filepath.replace(os.sep, "/"); p = next((q for q in (os.path.join(world, f.split("/demo/world/")[-1]), os.path.normpath(os.path.join(world, "out", f.lstrip("/")))) if os.path.exists(q)), None)
                if p: im.filepath = os.path.normpath(p)
                else: raise FileNotFoundError(f"texture {im.filepath} of {scene}")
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



class Actors:
    """Everything that moves in a shot. `dynamic` lists the objects a locked-camera plate must not contain."""

    def __init__(self, F, s, studio):
        self.F, self.s, self.r, self.dynamic = F, s, FS.shot_rec(s), []
        self.col = collection("film_actors"); self.studio = studio
        self.rigid = [*self.r["B"], *self.r["D"]]                # finish.py finds the pose of a pixel's body by this number
        self.k = np.arange(-SUB, (s["n"] + 1) * SUB + 1) / SUB   # film frame of each key; Blender frame = film frame
        self.t = FS.rec_time(F, s, self.k)
        self.rubber = self.breeze = self.air = None; self.misty = []; self.robot(); self.clutter()
        self.people = [] if studio else self.crowd()

    def goto(self, S, k):
        """Everything as it is in film frame k."""
        t = [time.time()]; S.frame_set(int(k), subframe=k - int(k)); t.append(time.time())
        if self.rubber: self.rubber.press()
        t.append(time.time())
        if self.breeze: self.breeze(k)
        t.append(time.time())
        if self.air: self.air.pose(S, self.breeze.t0 + k / self.F["fps"] if self.breeze else self.s.get("wind", 0.0) + k / self.F["fps"])
        t.append(time.time()); self.took = dict(zip(("poses", "pads", "wind", "air"), np.diff(t).round(1).tolist()))

    def body_track(self, P, b=None): return FS.track(self.r, b, P, self.t)

    def robot(self):
        r = self.r; self.bodies = {}
        for b, P in r["B"].items():
            e = bpy.data.objects.new("B_" + b, None); self.col.objects.link(e); key_pose(e, self.k, *self.body_track(P)); self.bodies[b] = e
        m = bpy.data.objects.new("B_mast", None); self.col.objects.link(m); m.parent = self.bodies["base"]
        z = np.interp(self.t * r["hz"], np.arange(len(r["mast"])), r["mast"]); add = channels(m); add("location", 2, self.k, z); self.bodies["mast"] = m
        self.meta, self.parts = RM.load(ROBOT, self.col, film=MERGE and self.s.get("explode") is None, tips=[b[:-1] for b in self.bodies if b.startswith("tip") and b.endswith("i")] if self.s.get("explode") is None and not {"until", "hide"} & set(self.s.get("show") or ()) else ())
        if self.s.get("explode") is not None: self.single_screws()
        for name, o in self.parts.items():
            d = self.meta[name]; b = d["body"]; b = b + "i" if name.endswith("1") and "#" not in name and b.startswith("tip") and b + "i" in self.bodies else b; h = Vector(r["home"].get(b, (0, 0, 0))); o.parent = self.bodies.get(b, self.bodies["base"]); o.matrix_parent_inverse = Matrix(); self.meta[name] = d = dict(d, body=b)      # verify.py looks at pairs of different bodies
            o.matrix_basis = Matrix.Translation(-h) @ o.matrix_basis; o["rest"] = tuple(o.location)
            o.pass_index = 1 + self.rigid.index(b) if b in self.rigid and self.s.get("explode") is None else 0
            if self.s.get("explode") is not None:
                X = [float(FS.val(self.s["explode"], min(1, max(0, k / max(1, self.s["n"] - 1))))) for k in range(-1, self.s["n"] + 2)]
                off = np.array([FS.explode_offset(d, x, name) for x in X]) + np.array(o.location); add = channels(o)
                for i in range(3): add("location", i, np.arange(-1, self.s["n"] + 2), off[:, i])
            self.dynamic.append(o)
        self.detents(); self.pinion(z)

    def pinion(self, z):
        """The mast's pinion turns as its rack rises (z). It is hidden in most shots, but verify.py looks at every part."""
        o = self.parts.get("pinion")
        if o is None or self.s.get("explode") is not None: return
        N = json.load(open(os.path.join(ROBOT, "robot.json")))["nodes"]; side = 1 if N["rack"]["centre"][0] > N["pinion"]["centre"][0] else -1; q = np.empty(3 * len(o.data.vertices)); o.data.vertices.foreach_get("co", q); q = q.reshape(-1, 3)      # not o.bound_box: that one is still from before the axes were turned
        c = (q.min(0) + q.max(0)) / 2 + np.array(o.location)
        R = .00075 * round((np.ptp(q[:, 2]) / 2 - .0015) / .00075)      # pitch circle from the part itself: module 1.5, the tip 1.5 mm above it (robot.glb has 20 teeth, cad/body.py meanwhile 17)
        e = bpy.data.objects.new("pinion_axis", None); self.col.objects.link(e); e.parent, e.location = o.parent, c; o.parent = e; o.matrix_basis = Matrix.Translation(-Vector(c)) @ o.matrix_basis; self.meta["pinion"]["body"] = "pinion"; channels(e)("rotation_euler", 1, self.k, -side * z / R)

    def single_screws(self):
        """Drawn apart every screw goes its own way (ways.json); in robot.glb all the screws of a group are one mesh."""
        want = {}
        for n, x in FS.moves()["at"].items(): want.setdefault(n.split("#")[0], []).append((n, x))
        for name in [n for n in self.parts if n.startswith("fasteners")]:
            o, m = self.parts.pop(name), self.meta[name]; me = o.data; me.calc_loop_triangles(); M = np.array(o.matrix_basis); left = want[name]
            co = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
            n = len(me.loop_triangles); ti, tp = np.empty(3 * n, int), np.empty(n, int); me.loop_triangles.foreach_get("vertices", ti); me.loop_triangles.foreach_get("polygon_index", tp); P = FS.pieces(co[ti.reshape(-1, 3)])
            if len(P) != len(left): raise SystemExit(f"{name}: {len(P)} screws in the mesh, {len(left)} in ways.json: tools/draw_apart.py write")
            for _, tris in P:
                c = co[ti.reshape(-1, 3)[tris]].reshape(-1, 3); c = np.concatenate([c.min(0), c.max(0)]); j = min(range(len(left)), key=lambda j: np.abs(c - left[j][1]).max()); sn, at = left.pop(j)
                if np.abs(c - at).max() > 3e-4: raise SystemExit(f"{name}: no screw of ways.json at {c.round(4)}")
                keep = set(tp[tris].tolist()); b = bmesh.new(); b.from_mesh(me); bmesh.ops.delete(b, geom=[f for f in b.faces if f.index not in keep], context="FACES"); new = bpy.data.meshes.new(sn); b.to_mesh(new); b.free()
                q = o.copy(); q.name, q.data = sn, new; self.col.objects.link(q); self.parts[sn], self.meta[sn] = q, m
                for a in me.materials: a.name not in new.materials and new.materials.append(a)
            bpy.data.objects.remove(o)

    def detents(self):
        """The arm's sprung balls (Halder 22050: ball 6 mm, 2 mm proud) give way to the pins they snap behind, as far as they have to in every frame:
        the body of the plunger stands 0.4 mm before the pins, so that is 1.6 mm at most."""
        if "armF" not in self.r["B"]: return
        N = json.load(open(os.path.join(ROBOT, "robot.json")))["nodes"]; home, ball = self.r["home"], .003
        turn = lambda q, v: np.array([Quaternion(a).to_matrix() for a in q]) @ v
        pb, qb = self.body_track(self.r["B"]["base"]); hb = np.array(home.get("base", (0, 0, 0)), float)
        for name, o in self.parts.items():
            if not name.startswith("arm_detent_plunger") or name not in N: continue
            t = name[-2]; me = o.data; co = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3); c = np.array(N[name]["centre"], float)
            sg = np.sign(c[1]); y = sg * co[:, 1]; face = float(y[np.hypot(co[:, 0] - c[0], co[:, 2] - c[2]) > .004].max()); tip = float(y.max()); end = face + .0004
            pa, qa = self.body_track(self.r["B"]["arm" + t]); w = pa + turn(qa, np.array([c[0], sg * (tip - ball), c[2]]) - np.array(home["arm" + t], float))
            x = np.einsum("nji,nj->ni", np.array([Quaternion(a).to_matrix() for a in qb]), w - pb) + hb; d = np.zeros(len(x))
            for k in "01":
                p = np.array(N[f"arm_detent_pin_{t}{k}"]["centre"], float); e = np.maximum(np.hypot(x[:, 0] - p[0], x[:, 2] - p[2]) - .004, 0)
                d = np.maximum(d, np.where(e < ball, tip - ball + np.sqrt(np.maximum(ball ** 2 - e ** 2, 0)) - end, 0))
            if d.max() < 1e-6: continue
            o.shape_key_add(name="Basis"); kb = o.shape_key_add(name="in"); v = co.copy(); v[y > face + 1e-5, 1] -= sg * .001; kb.data.foreach_set("co", v.ravel()); kb.slider_max = 2.0
            channels(me.shape_keys, "detent", "KEY")('key_blocks["in"].value', 0, self.k, 1e3 * d); print(f"{name}: pressed in by {1e3 * d.max():.2f} mm at most", flush=True)

    def clutter(self):
        obj = self.r.get("dyn_obj", {}); self.moved, self.loose = [], []
        for b, P in self.r["D"].items():
            o = bpy.data.objects.get(obj.get(b, b))
            if o is None: print("no object for body", b); continue
            loc, q = self.body_track(P, b); moves = np.abs(loc - loc[0]).max() > 5e-4 or np.abs(np.abs((q * q[0]).sum(1)) - 1).max() > 1e-6
            key_pose(o, self.k, loc, q) if moves else self._rest(o, loc[0], q[0])
            if moves and b in self.r.get("dents", {}): self.dent(o, np.array(self.r["dents"][b], float), loc, q)
            self.loose.append(o)
            if moves:
                self.moved += [o]; L = [c for c in [o, *o.children_recursive] if c.type == "MESH"]; self.dynamic += L
                for c in L: c.pass_index = 1 + self.rigid.index(b)

    def dent(self, o, D, loc, q):
        """A football is flat where it hits: at every moment the picture is made of (self.k) in which the physics has it pressed in (record.py), what would reach beyond the plane of the
        contact lies in that plane, and the skin round it stands out by up to 0.3 of the depth, fading over 40 mm."""
        me = o.data; v = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", v); v = v.reshape(-1, 3); sc = np.array(o.scale); got = []
        for i, t in enumerate(self.t):
            C = D[np.abs(D[:, 0] - t) < .0021]
            if not len(C): continue
            R = np.array(Quaternion(q[i]).to_matrix()); w = v * sc @ R.T + loc[i]; was = w.copy()
            for p, n in {tuple(np.round(c[4:7], 1)): (c[1:4], c[4:7]) for c in C[np.argsort(-np.abs(C[:, 0] - t))]}.values():      # nearest in time counts, one plane for every direction
                s = (w - p) @ n; h = float(-s.min())
                if h < 1e-4: continue
                r_ = w - w.mean(0); r_ -= np.outer(r_ @ n, n); a = np.linalg.norm(r_, axis=1); edge = max(a[s < 0].max(), 1e-3); f = np.where(s < 0, (a / edge) ** 2, np.exp(-(np.maximum(s, 0) / .02) ** 2)) * (s < .04)
                w = w - np.outer(np.minimum(s, 0), n) + r_ / np.maximum(a, 1e-6)[:, None] * (.3 * h * f)[:, None]; got.append((float(self.k[i]), h))
            if (w != was).any():
                if not me.shape_keys: o.shape_key_add(name="Basis")
                kb = o.shape_key_add(name=f"dent{i}"); kb.data.foreach_set("co", (((w - loc[i]) @ R) / sc).ravel())
        if not got: return
        add = channels(me.shape_keys, "dent", "KEY"); o["dented"] = 1
        for kb in me.shape_keys.key_blocks:
            if kb.name.startswith("dent"): i = int(kb.name[4:]); add(f'key_blocks["{kb.name}"].value', 0, self.k[[i]] + np.array([-1, 0, 1]) / SUB, [0.0, 1.0, 0.0])
        print(f"{o.name}: flat where it hits at {len(got)} moments, up to {1e3 * max(h for _, h in got):.1f} mm: frames " + ", ".join(f"{k:.2f} ({1e3 * h:.1f} mm)" for k, h in got[:12]), flush=True)

    @staticmethod
    def _rest(o, p, q):
        o.animation_data_clear(); o.rotation_mode = "QUATERNION"; o.location, o.rotation_quaternion = p, q

    def crowd(self):
        r = self.r; n = max((len(p) for p in r["people"]), default=0)
        if not n: return []
        names = ["P_" + PP.CAST[i % len(PP.CAST)][0] for i in range(n)]; miss = [x for x in dict.fromkeys(names) if x not in bpy.data.collections]
        if miss:
            with bpy.data.libraries.load(PP.LIB) as (a, b): b.collections = list(miss)
            for x in miss: PP.rebuild(bpy.data.collections[x])
        data = np.load(PP.GAITS); out = []
        try:
            import layout as L; ground = L.ground
        except Exception: ground = None
        gone = FS.unseen_people(self.F, self.s)
        if gone: print("people: not on stage, never in the picture: " + ", ".join(f"{i} ({d:.0f} m away)" for i, d in gone.items()), flush=True)
        for i in range(n):
            if i in gone: continue
            tr = [p[i] for p in r["people"]]; src = bpy.data.collections[names[i]]; cast = PP.CAST[i % len(PP.CAST)]; mp = {}
            for o in src.objects: c = o.copy(); self.col.objects.link(c); mp[o] = c
            for o, c in mp.items():
                if o.parent in mp: c.parent = mp[o.parent]
                for md in c.modifiers:
                    if md.type == "ARMATURE" and md.object in mp: md.object = mp[md.object]
            arm = next(c for c in mp.values() if c.type == "ARMATURE"); bpy.context.view_layer.update(); rest = arm.matrix_world.copy(); strands = PP.hair(src, arm, next(c for o, c in mp.items() if o.name.startswith("M_")), i); w = PP.Walker(arm, cast, data, ground, seed=i); B_ = r["B"]["base"][:, :3]; A = w.solve(tr, r["hz"], B_[np.minimum(np.arange(len(tr)), len(B_) - 1)] + [0, 0, .1])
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
            ms = [c for c in mp.values() if c.type == "MESH"]; self.dynamic += ms + ([strands] if strands else []); out.append(dict(i=i, arm=arm, meshes=ms, walker=w, anim=A, rest_matrix=rest))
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
        if ob: self.ob[name] = ob; ob.visible_shadow = False

    def update(self, k):
        t = float(FS.rec_time(self.F, self.s, k)); i = t * self.r["hz"]; ov = self.s["overlays"]
        if "path" in ov:
            X = fa = None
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
            if not g:
                self.key.pop("goal_", None)
                self._set("goal", None, None)
            elif self.key.get("goal_") != g: self.key["goal_"] = g; self._set("goal", np.c_[g[0] + .18 * np.cos(a), g[1] + .18 * np.sin(a)], lambda X: self._ribbon("goal", X, .012))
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
    c.samples = q["spp"]; c.use_adaptive_sampling = True; c.adaptive_threshold = q["noise"]; c.adaptive_min_samples = min(32, q["spp"]); c.use_light_tree = True; c.sampling_pattern = "AUTOMATIC"
    c.max_bounces, c.diffuse_bounces, c.glossy_bounces, c.transmission_bounces, c.transparent_max_bounces, c.volume_bounces = 8, 4, 4, 8, 16, 0
    c.sample_clamp_direct, c.sample_clamp_indirect, c.blur_glossy, c.caustics_reflective, c.caustics_refractive = 0, 8, .5, False, False; c.use_fast_gi = False
    c.use_denoising = True; c.denoiser = "OPENIMAGEDENOISE"; c.denoising_input_passes = "RGB_ALBEDO_NORMAL"; c.denoising_prefilter = "ACCURATE"; c.denoising_quality = "HIGH"; c.denoising_use_gpu = c.device == "GPU"
    c.pixel_filter_type = "BLACKMAN_HARRIS"; c.filter_width = 1.5; c.use_animated_seed = False; c.tile_size = 4096; c.use_auto_tile = False
    S.render.use_motion_blur = True; S.render.motion_blur_position = "CENTER"
    for ob in S.objects:                                            # static things need no motion data
        if ob.type == "MESH": ob.cycles.use_motion_blur = False
    im = S.render.image_settings; im.media_type = "IMAGE"; im.file_format = "OPEN_EXR"; im.color_mode = "RGB"; im.color_depth = "16"; im.exr_codec = "DWAA"
    S.render.use_compositing = False; S.render.use_sequencer = False; S.render.resolution_percentage = 100
    S.render.resolution_x, S.render.resolution_y = q["w"], q["h"]
    if S.camera is None or S.camera.name != "film_cam":
        cam = bpy.data.cameras.new("film_cam"); co = bpy.data.objects.new("film_cam", cam); S.collection.objects.link(co); S.camera = co
    return S


def key_camera(F, s, S):
    co = S.camera; cam = co.data; cam.sensor_width = 36; cam.clip_start, cam.clip_end = .02, 500; k = np.arange(-2, 2 * s["n"] + 3) / 2
    C = [FS.camera(F, s, x) for x in k]; key_pose(co, k, np.array([c["pos"] for c in C]), np.array([Matrix(c["R"].tolist()).to_quaternion()[:] for c in C])); cam.dof.use_dof = True; cam.dof.aperture_blades = 7; cam.dof.aperture_rotation = .3
    S.render.motion_blur_shutter = s["camera"].get("shutter", .5)
    return C


def lens(F, s, S, k):
    c = FS.camera(F, s, k); d = S.camera.data; d.lens, d.dof.focus_distance, d.dof.aperture_fstop = c["lens"], c["focus"], c["fstop"]; return c


def render(path):
    """-> seconds: scene to the card (`sync`), rays (`trace`), denoiser and file (`end`)."""
    S = bpy.context.scene; S.render.filepath = path[:-4] + ".tmp.exr"; t, at, did, now = time.time(), {}, {}, ["start", time.time()]

    def note(text, *_):                                          # Blender reports what it does; the first and the last word about samples part the times
        x = str(text); z = time.time(); p = [q for q in x.split(" | ") if not q.startswith(("Mem", "Remaining", "Time", "Fra"))]; did[now[0]] = did.get(now[0], 0) + z - now[1]; now[:] = [" ".join(w for w in (p or ["?"])[0].split()[:3] if not any(c.isdigit() for c in w)), z]
        if "Sample " in x: at.setdefault("a", z); at["b"] = z
    bpy.app.handlers.render_stats.append(note)
    try: bpy.ops.render.render(write_still=True)
    finally: bpy.app.handlers.render_stats.remove(note)
    if os.environ.get("FILM_STATS"): note(""); print("   what Blender did:", ", ".join(f"{k} {v:.1f}" for k, v in sorted(did.items(), key=lambda x: -x[1]) if v > .15), flush=True)
    e = time.time(); a, b = at.get("a", e), at.get("b", e); os.replace(S.render.filepath, path); return dict(sync=round(a - t, 1), trace=round(b - a, 1), end=round(e - b, 1))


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


class Breeze:
    """The wind of demo/world/wind.py: plants, loose leaves and awnings as they are at the film's own time. What the shot shows moves in every frame; only
    what stands near the camera also gets motion blur (a twig at 0.3 m/s smears less than half a pixel beyond NEAR)."""
    NEAR, FAR = 14.0, 70.0                                       # m: 70 m away a pixel is 40 mm, as far as a treetop goes in a gust

    def __init__(self, F, s, S, C=None, blur=True):
        import wind
        wind._R.clear(); wind._out.clear(); t = time.time()          # never the plants of another scene
        self.w, self.S, self.t0, self.fps = wind, S, s.get("wind", 0.0), F["fps"]; C = C or [FS.camera(F, s, k) for k in {*range(0, s["n"], 6), s["n"] - 1}]; eye = np.array([c["pos"] for c in C], float)
        self.plants = [o for o in S.objects if "rig" in o and not o.hide_render]; self.flying = [o for o in S.objects if "fly" in o]; self.cloth = [o for o in S.objects if "cloth" in o]; self.at, self.air, self.flew = None, [], {}; self.shoots = set(); self.near = []
        for i in bpy.context.evaluated_depsgraph_get().object_instances:      # what the plants are made of
            if i.is_instance and i.parent and "rig" in i.parent.original: self.shoots.add(i.object.original.name)
        sun = next((np.array(o.matrix_world.to_3x3() @ Vector((0, 0, -1))) for o in S.objects if o.type == "LIGHT" and o.data.type == "SUN" and not o.hide_render), np.array([0, 0, -1.0])); self.moving = []

        def seen(P, far):
            """Any of the points in the picture (a margin of a tenth round it) and nearer than far, at any time of the shot?"""
            for c in C:
                q = (P - np.asarray(c["pos"])) @ np.asarray(c["R"]); d = -q[:, 2]; k = 18 / c["lens"] * 1.1
                if ((d > 0) & (d < far) & (np.abs(q[:, 0]) < k * d + .3) & (np.abs(q[:, 1]) < k * F["height"] / F["width"] * d + .3)).any(): return True
            return False
        for o in self.plants:                                    # what moves: plants in the picture as far as a leaf's way shows, and those whose shadow falls into it
            v = np.empty(3 * len(o.data.vertices), np.float32); o.data.vertices.foreach_get("co", v); M = np.array(o.matrix_world); v = v.reshape(-1, 3)[::7] @ M[:3, :3].T + M[:3, 3]
            if not len(v): continue
            if "R" not in C[0] or seen(v, self.FAR) or seen(v + sun * (np.maximum(v[:, 2:] - min(e[2] for e in eye) + .5, 0) / max(-sun[2], .05)), 25.0): self.moving.append(o)
            if o in self.moving and min(np.linalg.norm(v - e, axis=1).min() for e in eye) < self.NEAR: self.near.append(o)
        self.still = []; copies = {}                             # far plants: the state of the frame's middle. Their trees must not hang on the scene's time, or all are built again for every moment of the exposure
        for o in self.plants:
            for m in o.modifiers if o not in self.near else ():
                if m.type != "NODES" or not m.node_group: continue
                g = m.node_group, o in self.moving
                if g not in copies:
                    c = copies[g] = g[0].copy()
                    for x in [x for x in c.nodes if x.bl_idname == "GeometryNodeInputSceneTime"]:
                        v = c.nodes.new("ShaderNodeValue"); v.outputs[0].default_value = 0; g[1] and self.still.append(v.outputs[0]); [c.links.new(v.outputs[0], l.to_socket) for l in list(x.outputs["Frame"].links)]; c.nodes.remove(x)
                m.node_group = copies[g]
        self.blur(blur); print(f"wind: {len(self.plants)} plants of {len(self.shoots)} kinds of shoots, {len(self.moving)} move, {len(self.near)} of them with motion blur, {len(self.flying)} loose leaves; film time from {self.t0:.2f} s ({time.time() - t:.0f} s)", flush=True)

    def blur(self, on):
        for o in self.plants: o.cycles.use_motion_blur = on and o in self.near; o.cycles.use_deform_motion = False
        for n in self.shoots: bpy.data.objects[n].cycles.use_motion_blur = on; bpy.data.objects[n].cycles.use_deform_motion = False
        for o in self.flying: o.cycles.use_motion_blur = True; o.cycles.use_deform_motion = False

    def __call__(self, k):
        """wind.pose for what this shot shows. Everything else is posed once and then left alone: a plant that is touched is sent to the card again."""
        if k == self.at: return self.air
        w, t = self.w, self.t0 + k / self.fps; out = w.left_out(self.flying[0]["key"]) if self.flying else (); self.air = []
        for v in self.still: v.default_value = k
        if self.at is None:                                      # what rests in this shot rests as at its start, whichever frame a slice begins with
            for o in self.plants: o in self.moving or w.pose_tree(o, self.t0, w.KP, w.KA, 0)
        for o in self.moving: w.pose_tree(o, t, w.KP, w.KA, k)
        for o in self.cloth: w.pose_cloth(o, t)
        for o in self.flying:
            o.hide_render = o.name in out
            if o.hide_render: continue
            now = w._track(o, t)[2]
            # A worker can skip the entire flight. Both endpoints are still,
            # one on the tree and one on the ground.
            phase = 0 if now else -1 if t <= o["fly"][0] else 1
            if now or self.flew.get(o.name) != phase: w.pose_fly(o, t, k)
            self.flew[o.name] = phase; now and self.air.append(o)
        self.at = k; return self.air


def world_sign(S):
    """Signature of what stands in the scene: names, places and shapes (a file built twice differs in its bytes, not in this)."""
    h = hashlib.sha1()
    for o in sorted(S.objects, key=lambda o: o.name):
        h.update(f"{o.name} {o.type} {[round(x, 5) + 0.0 for r in o.matrix_world for x in r]}".encode())
        if o.type == "MESH": v = np.empty(3 * len(o.data.vertices), np.float32); o.data.vertices.foreach_get("co", v); h.update(f"{len(v)} {len(o.data.polygons)} {[round(float(x), 2) + 0.0 for x in (v.sum(dtype=np.float64), np.abs(v).sum(dtype=np.float64))]}".encode())
    return h.hexdigest()[:12]


def pose4(c):
    M = np.eye(4); M[:3, :3], M[:3, 3] = c["R"], c["pos"]; return M


def load_shot(F, s, q, threads):
    """A fresh scene for every shot: the environment file loads in seconds and nothing of the last shot can leak into this one."""
    environment(FS.rec(s["rec"])["geoms"], s); bpy.context.preferences.edit.use_global_undo = False
    choose_scene(s["scene"]); sign = world_sign(bpy.context.scene); S = setup(q, threads); P = FS.rec(s["rec"])["B"]["base"]; hz = FS.rec(s["rec"])["hz"]
    RM.LOOK["led"]["glow"] = RM.GLOW[s["scene"]] * float(s.get("led", 1))
    RM.BEVEL = s["scene"] == "studio" or any(.0005 * c["lens"] / 36 * q["w"] / max(.1, np.linalg.norm(c["pos"] - FS.pose(P, hz, FS.rec_time(F, s, k))[0]) - .33) > .6 for k in range(0, s["n"], 6) for c in [FS.camera(F, s, k)])      # 0.6 of a pixel
    act = Actors(F, s, s["scene"] == "studio"); act.world = sign; act.overlays = Overlays(F, s, act)
    for o in act.dynamic: o.cycles.use_motion_blur = True; o.cycles.motion_steps = 1; o.cycles.use_deform_motion = "dented" in o or any(m.type == "ARMATURE" for m in o.modifiers)      # three moments of 1/48 s are enough, five cost 2 s a frame; rigid parts: only their pose moves
    for i, l in enumerate(s.get("lamps", [])):                    # work lamps on stands beside the picture: a lit panel of `size` m at `at`, turned to `to`; world coordinates, W, linear colour
        d = bpy.data.lights.new(f"lamp{i}", "AREA"); d.shape = "RECTANGLE"; (d.size, d.size_y), d.energy, d.color = l["size"], l["power"], l["colour"]; o = bpy.data.objects.new(f"lamp{i}", d); S.collection.objects.link(o)
        o.location = l["at"]; o.rotation_euler = (Vector(l["to"]) - Vector(l["at"])).to_track_quat("-Z", "Y").to_euler()
    key_camera(F, s, S); act.goto(S, 0); n = 0 if act.studio else touch.sweep(act); n and print(f"grains under the wheels taken out: {n} triangles", flush=True)
    act.rubber = touch.Rubber(act, touch.surroundings(act), (lambda x, y: 0 * x) if act.studio else None) if s.get("explode") is None else None; act.goto(S, 0)
    if DIET: diet(F, s, S, act)
    if s["scene"] == "campus" and os.environ.get("FILM_WIND") != "0" and any("rig" in o for o in S.objects): act.breeze = Breeze(F, s, S)
    if s["scene"] == "campus" and os.environ.get("FILM_AIR") != "0" and s.get("air", {}) is not False:      # mist and motes of world/air.py; a shot may say "air": false; {"gain": .5} is for finish.py
        import air
        big = {}
        for n, o in act.parts.items(): b = act.meta[n]["body"]; big[b] = max(big.get(b, o), o, key=lambda x: x.dimensions.length)
        lens(F, s, S, 0); got = air.add(S, S.camera, t=s.get("wind", 0.0), off=[*big.values(), *[o for p in act.people for o in p["meshes"] if o.name.startswith("M_")]], **{a: b for a, b in s.get("air", {}).items() if a != "gain"}); act.air = air; act.goto(S, 0)
        act.misty = [air.rooms(types.SimpleNamespace(matrix_world=pose4(FS.camera(F, s, k)))) if FS.mist(s) else () for k in range(s["n"])]      # frame by frame; where a camera turns towards the sun, air.weight lets it fade in
        print("air:", ", ".join(got) or "motes only", "| mist:", ", ".join(f"{r} in {sum(r in m for m in act.misty)} of {s['n']} frames" for r in sorted({r for m in act.misty for r in m})) or "none (the sun is behind the camera)", flush=True)
    return S, act


def feed(d, patience=900):
    """Frames from the file `todo`, which render.py goes on writing while this runs, so that a shot is loaded once: numbers, "end" behind the last one.
    The first of several workers to put down the mark .busy has the frame."""
    t = time.time()
    while True:
        L = open(f"{d}/todo").read().split() if os.path.exists(f"{d}/todo") else []; k = None
        for x in filter(str.isdigit, L):
            if os.path.exists(f"{d}/f{int(x):04d}.json"): continue
            try: os.close(os.open(f"{d}/f{int(x):04d}.busy", os.O_CREAT | os.O_EXCL)); k = int(x); break
            except FileExistsError: continue
        if k is not None: yield k; t = time.time()
        elif "end" in L or time.time() - t > patience: return
        else: time.sleep(2)


def profile(scene, quality):
    """Actual Cycles configuration. A visible GPU alone cannot prove its use."""
    c, r = scene.cycles, scene.render
    api = bpy.context.preferences.addons["cycles"].preferences.compute_device_type if c.device == "GPU" else None
    return dict(quality=quality, engine=r.engine, device=c.device, backend=api, diet=bool(DIET),
                version=list(bpy.app.version), resolution=[r.resolution_x, r.resolution_y, r.resolution_percentage],
                spp=c.samples, adaptive=c.use_adaptive_sampling, noise=c.adaptive_threshold,
                minimum=c.adaptive_min_samples, sequence=c.sampling_pattern,
                lights=c.direct_light_sampling_type, tree=c.use_light_tree,
                denoising=c.use_denoising, denoiser=c.denoiser, prefilter=c.denoising_prefilter,
                quality_denoise=c.denoising_quality, passes=c.denoising_input_passes,
                gpu_denoise=c.denoising_use_gpu)


def worker(F, ids, qn, threads, frames=None, seconds=0, part=(0, 1)):
    """Missing frames of the shots, one after the other; stops by itself after `seconds` (a rented machine gives out time in slices)."""
    t0, last = time.time(), 0.0
    for s in F["shots"]:
        if ids != "all" and s["id"] not in ids.split(","): continue
        d = os.path.join(RAW, qn, s["id"]); os.makedirs(d, exist_ok=True); todo = [k for k in range(s["n"])[frames or slice(None)] if k % part[1] == part[0] and not os.path.exists(f"{d}/f{k:04d}.json")]
        if "--feed" in sys.argv: todo = feed(d)
        if not todo: continue
        scene_file(s); now, f = FS.inputs(s), f"{d}/inputs.json"
        if not os.path.exists(f): json.dump(now, open(f, "w"))
        elif json.load(open(f)) != now and "--keep" not in sys.argv: print(f"inputs of {s['id']} changed: {json.load(open(f))} -> {now}", flush=True); sys.exit(3)      # never mix two robots in one shot
        S = None
        for k in todo:
            if seconds and time.time() - t0 + 1.3 * last > seconds: print("time is up", flush=True); os.path.exists(f"{d}/f{k:04d}.busy") and os.remove(f"{d}/f{k:04d}.busy"); return
            t = time.time()
            if S is None: S, act = load_shot(F, s, Q[qn], threads); print(f"{s['id']} loaded in {time.time() - t:.0f} s", flush=True); t = time.time()
            if act.breeze and qn == "final" and not F.get("test"):
                why = FS.leaves(s, str(act.breeze.flying[0]["key"]) if act.breeze.flying else None)
                if why: sys.exit(f"{s['id']}: {why}")
            f = f"{d}/f{k:04d}"; act.overlays.update(k); act.goto(S, k); lens(F, s, S, k); S.cycles.seed = k
            settings = profile(S, qn)
            ready = time.time() - t; T = render(f + ".exr"); m = time.time(); T["mist_bytes"] = 0
            T["rooms"] = list(act.air.rooms(S.camera)) if act.air and FS.mist(s) else []
            if T["rooms"] and act.air.due(k, s["n"], S.camera): act.air.mist(S, S.camera, f + "_mist.exr", seed=k); T["mist_bytes"] = os.path.getsize(f + "_mist.exr")      # the light in the mist, mixed in by finish.py
            T["mist"] = round(time.time() - m, 1); last = time.time() - t
            if profile(S, qn) != settings or S.cycles.seed != k:
                sys.exit("render settings changed during frame, receipt withheld")
            memory, device = card_status()
            if qn == "final" and os.environ.get("FILM_DEVICE") == "GPU" and not (device and memory > 0):
                sys.exit("cannot identify the active GPU and its memory use, frame receipt withheld")
            # The queue matches the final word of the model name. The transfer
            # checks the complete model, including names with several spaces.
            T = dict(quality_profile=settings, shot=s["id"], frame=k, seed=S.cycles.seed,
                     wall=round(last, 1), prepare=round(ready, 1), **act.took, **T, card=memory,
                     gpu=device.split()[-1] if device else 0, gpu_name=device, world=act.world, scene=now["world"],
                     bytes=os.path.getsize(f + ".exr"), made_of={a: b for a, b in now.items() if a != "world"})
            with open(f + ".part", "w") as stream:
                json.dump(T, stream)
            os.replace(f + ".part", f + ".json")
            print(f"{s['id']} {k} {last:.1f} s = scene {ready:.1f} ({', '.join(f'{a} {b}' for a, b in act.took.items())}) + to the card {T['sync']} + rays {T['trace']} + denoiser and file {T['end']}; {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 2**20:.1f} GB, card {memory} MB", flush=True)


def card_status():
    """Single visible device. A sample taken after the frame is not its peak."""
    try:
        proc = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,name", "--format=csv,noheader,nounits"],
                              capture_output=True, text=True, timeout=10, check=True)
        (memory, name), = csv.reader(proc.stdout.strip().splitlines(), skipinitialspace=True, strict=True)
        memory, name = int(memory), name.strip()
        if memory >= 0 and name and name.upper() not in ("N/A", "[N/A]", "[NOT SUPPORTED]", "UNKNOWN"):
            return memory, name
    except (OSError, ValueError, csv.Error, subprocess.SubprocessError):
        pass
    return 0, ""


def card(what="memory.used"):
    """Compatibility helper for stand-alone wind and scene tests."""
    memory, name = card_status()
    return memory if what == "memory.used" else name.split()[-1] if name else 0


def opt(name, default):
    a = sys.argv
    return type(default)(a[a.index("--" + name) + 1]) if "--" + name in a else default


def main():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]; F = FS.film(); th = opt("threads", 2)
    if a[0] == "worker":
        fr = opt("frames", ""); worker(F, a[1], opt("quality", "final"), th, slice(*[int(x) if x else None for x in fr.split(":")]) if fr else None, opt("seconds", 0), tuple(map(int, opt("part", "0/1").split("/"))))
    elif a[0] in ("still", "save"):
        s = FS.shot(F, a[1]); k = int(a[2]) if len(a) > 2 and a[2].isdigit() else 0; q = dict(Q["final"]); sc = opt("scale", 1.0); q.update(w=int(q["w"] * sc), h=int(q["h"] * sc), spp=opt("samples", 192))
        S, act = load_shot(F, s, q, th); act.breeze = None if a[0] == "save" else act.breeze; act.overlays.update(k); act.goto(S, k); lens(F, s, S, k)      # a scene is never saved with the plants posed
        if a[0] == "save": p = os.path.join(FS.OUT, s["id"] + ".blend"); bpy.ops.wm.save_as_mainfile(filepath=p); print("wrote", p); return
        t, c = time.time(), time.process_time(); p = os.path.join(FS.OUT, f"still_{s['id']}_{k:04d}.exr"); render(p); print("wrote", p, f"{time.time() - t:.0f} s, {time.process_time() - c:.0f} core-s, {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 2**20:.1f} GB")


if __name__ == "__main__":
    main()
