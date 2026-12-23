"""The shots that show how the robot is built and how its parts work together (section "the robot", handoff/film_robot.md): laid out, put together, close views of its mechanisms, shell
turned clear, cut open. Everything is the CAD's own geometry (ROBOT: robot.glb, robot.json, parts.json); light, room, grade and camera are the film's (blender_film.py).

    FILM=tools/film_robot.json $BPY robot_shots.py -- still <shot> <frame> [--scale .667] [--samples 64]        as blender_film.py, for drafts      -> out/still_<shot>_<frame>.exr
    FILM=tools/film_robot.json $BPY robot_shots.py -- worker <shot> ...                                        as blender_film.py

A shot of this kind has "show" in film.json:
  hide     [pattern, ..]    parts that are left out (as on a robot that is open for service); patterns match the whole name
  bench    {wheelL, wheelR, armF, armR, mast: keys over the shot}    the mechanism is moved by its joints alone: rad for the wheels, deg from the stowed pose for the arms, m for the mast;
           "at": place of the axle's middle in the workshop (m from its middle), "yaw" (deg). Joints stay inside spec.py and below SPEED (checked)
  clear    keys 0 .. 1      the outer shell (SHELL) turns from what it is to clear sheet
  section  {n: normal, d: keys (m)}    everything beyond the plane n * x = d is cut away; bought parts stay whole, as in a drawing (WHOLE)
"""
import json
import math
import os
import re
import sys

import bpy
import bmesh
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.join(HERE, "..", "world"), os.path.join(HERE, "..", "..")]
import blender_film as BF  # noqa: E402
import filmspec as FS  # noqa: E402
import robot_materials as RM  # noqa: E402
import spec as SP  # noqa: E402
import touch  # noqa: E402

SPEED = dict(wheelL=8.0, wheelR=8.0, armF=2.6, armR=2.6, mast=.05)      # rad/s, m/s: what the recordings have at most in the shots (arms 2.4 rad/s, mast 0.049 m/s)
SHELL = r"(shell|web|side_pad|crown_pad|stop_strip|cap|plug|white_ring|edge_ring)\d*_[LR]"
WHOLE = r"drive_[LR]|arm_act_.|cells_.|cell_ends_.|lidar|servo|camera_.|bearing\d_.|contactor|router|speaker_.|estop|fasteners.*"
HZ = 96


# ------------------------------------------------------------------------------------------------- joints
def quat(ax, a): return np.array([math.cos(a / 2), *(math.sin(a / 2) * np.asarray(ax, float))])


def mul(a, b):
    w, x, y, z = a; W, X, Y, Z = b; return np.array([w * W - x * X - y * Y - z * Z, w * X + x * W + y * Z - z * Y, w * Y - x * Z + y * W + z * X, w * Z + x * Y - y * X + z * W])


def turn(q, v): u = q[1:]; return v + 2 * np.cross(u, np.cross(u, v) + q[0] * v)


def bench(F, s):
    """The recording of a mechanism that is moved by its joints: every body follows from the joints, nothing else is free."""
    b = s["show"]["bench"]; r = FS.rec(s["rec"]); T = s["dur"]; n = int(round((T + .2) * HZ)) + 1; t = np.arange(n) / HZ - .1; u = np.clip(t / T, 0, 1); val = lambda k: np.array([float(FS.val(b.get(k, 0.0), x)) for x in u])
    J = {k: val(k) for k in ("wheelL", "wheelR", "armF", "armR", "mast")}; J["armF"], J["armR"] = np.radians(J["armF"]), np.radians(J["armR"])
    for k, x in J.items():
        v = np.abs(np.gradient(x, 1 / HZ)).max()
        if v > SPEED[k]: raise SystemExit(f"{s['id']}: {k} moves at {v:.2f}, the robot does at most {SPEED[k]}")
        if k.startswith("arm") and (x.min() < -1e-6 or x.max() > math.radians(SP.STOW_DEG - SP.MIN_DEG)) or k == "mast" and (x.min() < 0 or x.max() > SP.MAST_TRAVEL / 1e3 + 1e-6): raise SystemExit(f"{s['id']}: {k} leaves its range")
    p0 = FS.STUDIO + np.array(b.get("at", [0, 0, SP.R / 1e3])); q0 = quat([0, 0, 1], math.radians(b.get("yaw", 180))); y = np.array([0, 1.0, 0]); B = {}; H = {k: np.array(v, float) for k, v in r["home"].items()}
    pose = lambda p, q: np.array([[*(p0 + turn(q0, a)), *mul(q0, c)] for a, c in zip(p, q)]); at = lambda v: np.repeat(np.asarray(v, float)[None], n, 0); still = at([1, 0, 0, 0])
    B["base"] = pose(at([0, 0, 0]), still)
    for w in ("wheelL", "wheelR"): B[w] = pose(at([0, 0, 0]), [quat(y, a) for a in J[w]])
    for e, sg in (("F", 1), ("R", -1)):
        Q = [quat(y, sg * a) for a in J["arm" + e]]; B["arm" + e] = pose(at(H["arm" + e]), Q); tips = [k for k in r["B"] if k.startswith("tip" + e)]
        for k in tips: B[k] = pose(np.array([H["arm" + e] + turn(q, H[k] - H["arm" + e]) for q in Q]), Q)
    N = dict(r, name=f"bench_{s['id']}", hz=HZ, t=(t + .1).tolist(), B=B, D={}, mast=J["mast"].tolist(), people=[[] for _ in t], way={}, fine={}, dents={}, v=[0.0] * n, w=[0.0] * n, pitch=[0.0] * n, tau=[[0.0]] * n, say=[], path=[], points=[], grid=[], goal=[], joints=J)
    N["info"] = dict(bench=s["id"]); s["_r"] = N; s["from"], s["speed"] = .1, 1.0; return N


def ready(F):
    """Gives every shot with "show" what blender_film expects of a shot. (blender_film asks only shot_rec(s) for poses; a bench has its own.)"""
    for s in F["shots"]:
        if "show" not in s: continue
        if "bench" in s["show"]: bench(F, s)
    return F


# ------------------------------------------------------------------------------------------------- the parts
class Actors(BF.Actors):
    def robot(self):
        show = self.s["show"]; BF.MERGE = False; ex = self.s.pop("explode", None); super().robot()
        if ex is not None: self.s["explode"] = ex
        for n in list(self.parts):
            if any(re.fullmatch(p, n) for p in show.get("hide", ())) or show.get("only") and not any(re.fullmatch(p, n) for p in show["only"]): self.drop(n)
        self.fade = clear([o for n, o in self.parts.items() if re.fullmatch(show.get("shell", SHELL), n)]) if "clear" in show else None
        self.whole = {n: o.data for n, o in self.parts.items()} if "section" in show else None
        self.pinion()

    def drop(self, n):
        o = self.parts.pop(n); self.meta.pop(n, None); o in self.dynamic and self.dynamic.remove(o); bpy.data.objects.remove(o)

    def pinion(self):
        """The mast's rack moves up, its pinion turns with it."""

    def goto(self, S, k):
        u = min(1, max(0, k / max(1, self.s["n"] - 1))); show = self.s["show"]
        if self.fade: self.fade(float(FS.val(show["clear"], u)))
        if self.whole: self.cut(np.array(show["section"]["n"], float), float(FS.val(show["section"]["d"], u)))
        super().goto(S, k)

    def cut(self, n, d):
        """Cuts every part that is not bought at the plane n * x = d (robot axes), takes away what is beyond it and closes the solid with a flat face."""
        for name, o in self.parts.items():
            me = self.whole[name]; v = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", v); x = v.reshape(-1, 3) @ n; whole = re.fullmatch(WHOLE, name); b_ = self.meta[name]["body"]
            o.hide_render = bool((x > d).all() if not whole else (x.min() + x.max()) / 2 > d + .001 and not re.fullmatch(r"drive_.", name))
            if whole or (x <= d).all(): o.data = me; continue
            if o.hide_render: continue
            b = bmesh.new(); b.from_mesh(me); bmesh.ops.remove_doubles(b, verts=b.verts, dist=2e-6)
            e = [g for g in bmesh.ops.bisect_plane(b, geom=[*b.verts, *b.edges, *b.faces], dist=1e-7, plane_co=n * d, plane_no=n, clear_outer=True)["geom_cut"] if isinstance(g, bmesh.types.BMEdge)]
            f = [g for g in bmesh.ops.triangle_fill(b, edges=e, use_beauty=True, use_dissolve=False, normal=n)["geom"] if isinstance(g, bmesh.types.BMFace)] if e else []
            new = bpy.data.meshes.new(name + "_cut"); own = me.materials[0]; new.materials.append(own); new.materials.append(face(self.meta[name]["look"]))
            for g in f:
                g.material_index = 1; g.smooth = False
                if g.normal.dot(Vector(n)) < 0: g.normal_flip()
            b.to_mesh(new); b.free(); new.set_sharp_from_angle(angle=math.radians(35)); old = o.data; o.data = new
            if old is not me: bpy.data.meshes.remove(old)


CUT = dict(rubber=(.055, .055, .058), tyre=(.05, .05, .052), nylon=(.085, .087, .092), foam=(.11, .11, .115), cap=(.05, .052, .056), alu_dark=(.80, .805, .81), alu=(.80, .805, .81), motor=(.80, .805, .81))


def face(look):
    """A freshly cut face: the colour of the material inside (an anodised sheet is bright there), sawn and smoothed, without dust or wear."""
    key = "CUT_" + look
    if key in bpy.data.materials: return bpy.data.materials[key]
    k = RM.LOOK.get(look, dict(c=(.35, .35, .36), m=0, r=.5)); m = bpy.data.materials.new(key); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"]; metal = look in ("alu", "alu_dark", "steel", "brass")
    b.inputs["Base Color"].default_value = (*CUT.get(look, k["c"]), 1); b.inputs["Metallic"].default_value = float(metal); b.inputs["Roughness"].default_value = .38 if metal else .55; b.inputs["Anisotropic"].default_value = .5 if metal else 0
    return m


def clear(obs):
    """-> function(x) that turns these parts from their own material (0) to clear sheet (1): thin, bright where one looks along it, a faint grey tint."""
    dials = []
    for m in {s.material for o in obs for s in o.material_slots}:
        c = m.copy(); c.name = m.name + "_clear"; nt = c.node_tree; N, L = nt.nodes, nt.links; out = next(n for n in N if n.type == "OUTPUT_MATERIAL" and n.is_active_output); own = out.inputs["Surface"].links[0].from_socket
        t, g, fr, a, b, v = (N.new("ShaderNode" + x) for x in ("BsdfTransparent", "BsdfGlossy", "LayerWeight", "MixShader", "MixShader", "Value")); t.inputs[0].default_value = (.93, .94, .95, 1); g.inputs["Color"].default_value = (1, 1, 1, 1); g.inputs["Roughness"].default_value = .12
        fr.inputs["Blend"].default_value = .22; q = N.new("ShaderNodeMath"); q.operation = "MULTIPLY"; q.inputs[1].default_value = .45; L.new(fr.outputs["Fresnel"], q.inputs[0])
        L.new(q.outputs[0], a.inputs[0]); L.new(t.outputs[0], a.inputs[1]); L.new(g.outputs[0], a.inputs[2]); L.new(v.outputs[0], b.inputs[0]); L.new(own, b.inputs[1]); L.new(a.outputs[0], b.inputs[2]); L.new(b.outputs[0], out.inputs["Surface"]); dials.append(v.outputs[0])
        for o in obs:
            for s in o.material_slots:
                if s.material == m: s.material = c

    def fade(x):
        for d in dials: d.default_value = x
    return fade


def main():
    a = sys.argv[sys.argv.index("--") + 1:]; film = FS.film; FS.film = lambda path=None: ready(film(path)); own, rub = BF.Actors, touch.Rubber
    BF.Actors = lambda F, s, studio: (Actors if "show" in s else own)(F, s, studio)
    touch.Rubber = lambda act, *x: None if "show" in act.s and "clear" not in act.s["show"] else rub(act, *x)
    if any("clear" in s.get("show", {}) for s in FS.film()["shots"] if a[1] in ("all", s["id"])):
        up = BF.setup

        def setup(q, threads): S = up(q, threads); S.cycles.transparent_max_bounces = 64; S.cycles.max_bounces = 16; return S
        BF.setup = setup
    BF.main()


if __name__ == "__main__": main()
