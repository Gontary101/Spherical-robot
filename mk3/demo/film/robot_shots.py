"""The shots that show how the robot is built and how its parts work together (section "the robot", handoff/film_robot.md): laid out, put together, close views of its mechanisms, shell
turned clear, cut open. Everything is the CAD's own geometry (ROBOT: robot.glb, robot.json, parts.json); light, room, grade and camera are the film's (blender_film.py).

    FILM=tools/film_robot.json $BPY robot_shots.py -- still <shot> <frame> [--scale .667] [--samples 64]        as blender_film.py, for drafts      -> out/still_<shot>_<frame>.exr
    FILM=tools/film_robot.json $BPY robot_shots.py -- worker <shot> ...                                        as blender_film.py

A shot of this kind has "show" in film.json:
  hide     [pattern, ..]    parts that are left out (as on a robot that is open for service); patterns match the whole name
  open     [[normal, d], ..]    parts that lie wholly beyond the plane normal * x = d (robot axes) are left out, but for "keep": [pattern, ..]
  until    name of a step of cad/sequence.py (unit "robot"): the robot as it stands on the bench when this step comes, before anything that is mounted later; parts the sequence does
           not list (cables, pads) are there with the part they are linked to. "way": keys (m): the step's own piece is that far out on its line; "bare": without that piece
  led      0 .. 1 (1)       the light lines; dark where nothing feeds them
  bench    {wheelL, wheelR, armF, armR, mast: keys over the shot}    the mechanism is moved by its joints alone: rad for the wheels, deg from the stowed pose for the arms, m for the mast;
           "at": place of the axle's middle in the workshop (m from its middle), "yaw" (deg). Joints stay inside spec.py and below SPEED (checked)
  clear    keys 0 .. 1      the outer shell (SHELL) turns from what it is to clear sheet
  layout   true             every part on the floor as tools/robot_layout.py puts it
  build    keys (s)         the parts come together as tools/robot_build.py has planned and proven it: seconds before the end of the plan, from "end" (everything on the floor) to 0 (closed ball)
  section  {n: normal, d: keys (m)}    everything beyond the plane n * x = d is cut away, also from what turns; bought parts stay whole, as in a drawing (WHOLE)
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
from mathutils.geometry import delaunay_2d_cdt

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.join(HERE, "..", "world"), os.path.join(HERE, "..", "..")]
import blender_film as BF  # noqa: E402
import filmspec as FS  # noqa: E402
import robot_materials as RM  # noqa: E402
import spec as SP  # noqa: E402
import touch  # noqa: E402

SPEED = dict(wheelL=8.0, wheelR=8.0, armF=2.6, armR=2.6, mast=.05)      # rad/s, m/s: what the recordings have at most in the shots (arms 2.4 rad/s, mast 0.049 m/s)
SHELL = r"(shell|web|side_pad|crown_pad|stop_strip|cap|plug|white_ring|edge_ring)\d*_[LR]"
WHOLE = r"drive_[LR]|arm_act_.|cells_.|cell_ends_.|lidar|servo|camera_.|bearing\d_.|contactor|router|speaker_.|estop|fasteners.*"
PINION = .01275                                                  # m, pitch circle of the mast's pinion (module 1.5, 17 teeth)
MANY = r"cells_.|cell_ends_.|fasteners.*"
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
def split(me, groups, names):
    """Single meshes out of one of triangles: groups of its polygons, one name for each."""
    n = len(me.polygons); vi = np.empty(3 * n, int); me.loops.foreach_get("vertex_index", vi); vi = vi.reshape(-1, 3); no = np.empty(9 * n); me.loops.foreach_get("normal", no); no = no.reshape(-1, 3, 3); v = corners(me); out = []
    for k, name in zip(groups, names):
        u, i = np.unique(vi[k], return_inverse=True); m = bpy.data.meshes.new(name); m.vertices.add(len(u)); m.vertices.foreach_set("co", v[u].ravel()); m.loops.add(3 * len(k)); m.loops.foreach_set("vertex_index", i.ravel().astype(np.int32))
        m.polygons.add(len(k)); m.polygons.foreach_set("loop_start", np.arange(0, 3 * len(k), 3, dtype=np.int32)); m.update(calc_edges=True); m.normals_split_custom_set(no[k].reshape(-1, 3).tolist())
        for a in me.materials: m.materials.append(a)
        out.append(m)
    return out


def stage(until, bare=False):
    """-> parts that are there when this step of the assembly comes, the step"""
    U = json.load(open(os.path.join(BF.ROBOT, "sequence.json")))["units"]; J = json.load(open(os.path.join(BF.ROBOT, "parts.json"))); P, there = J["parts"], set(); of = lambda m: m.get("parts") or [m["what"] + x for x in ("", "_washer", "_nut", "_nwasher") if m["what"] + x in P]
    listed = {n for L in U.values() for m in L for n in of(m)}; step = None
    for m in U["robot"]:
        if m["what"] == until: step = dict(m, parts=set(of(m))); break
        there |= set(of(m))
    if step is None: raise SystemExit(f"{until} is no step of sequence.json")
    if not bare: there |= step["parts"]
    near = {}
    for a, b, *_ in J["links"]: near.setdefault(a, set()).add(b); near.setdefault(b, set()).add(a)
    for n, p in P.items():
        if n in listed: continue
        h = [p[8]] if p[8] else [J["joints"][j]["members"][-1] for j in [re.sub("_(insert|pem)$", "", n)] if j in J["joints"]] or near.get(n, ())
        if h and all(x in there or x not in listed for x in h) and any(x in there for x in h): there.add(n)
        if h and all(x in step["parts"] or x not in listed for x in h) and any(x in step["parts"] for x in h): step["parts"].add(n)
    return there, step


class Actors(BF.Actors):
    slides = ()

    def robot(self):
        if "layout" in self.s["show"] or "build" in self.s["show"]: return self.singles()
        show = self.s["show"]; BF.MERGE = False; there, step = stage(show["until"], show.get("bare")) if "until" in show else (None, None); ex = self.s.pop("explode", None); super().robot()
        if ex is not None: self.s["explode"] = ex
        if there is not None: self.loosen(); self.slides = [dict(parts=step["parts"], dir=step["dir"], d=show["way"])] if "way" in show else []
        for n in list(self.parts):
            if there is not None and n.split("#")[0] not in there: self.drop(n); continue
            v = corners(self.parts[n].data) if "open" in show else None
            if v is not None and not any(re.fullmatch(p, n) for p in show.get("keep", ())) and any((v @ np.array(a, float)).min() > d - 1e-4 for a, d in show["open"]): self.drop(n); continue
            if any(re.fullmatch(p, n) for p in show.get("hide", ())) or show.get("only") and not any(re.fullmatch(p, n) for p in show["only"]): self.drop(n)
        self.fade = clear([o for n, o in self.parts.items() if re.fullmatch(show.get("shell", SHELL), n)]) if "clear" in show else None
        self.whole = {n: o.data for n, o in self.parts.items()} if "section" in show else None
        if show.get("led", 1) != 1: self.led(show["led"])
        self.pinion()

    def singles(self):
        """Every part an object of its own; it lies as robot_layout.json says."""
        self.fade = self.whole = None; self.bodies = {}; self.meta, self.parts = RM.load(BF.ROBOT, self.col); L = json.load(open(os.path.join(BF.ROBOT, "robot_layout.json"))); self.loosen(); self.glow = self.led(0)
        if "build" in self.s["show"]:
            sys.path.insert(0, os.path.join(HERE, "tools")); import robot_build as RB
            self.RB, self.plan, self.pieces, self.line = RB, json.load(open(os.path.join(BF.ROBOT, RB.OUT))), {k: x["parts"] for k, x in L["pieces"].items()}, json.load(open(os.path.join(BF.ROBOT, "parts.json")))["cables"]
            for o in self.parts.values(): o.rotation_mode = "QUATERNION"; self.dynamic.append(o)
            self.world = Matrix.Translation(FS.STUDIO) @ Matrix.Rotation(math.pi, 4, "Z"); self.stood = {}; return print(f"{len(self.parts)} parts, plan of {self.plan['end']:.1f} s", flush=True)
        mid = Matrix.Translation(FS.STUDIO + np.array(self.s["show"].get("mid", [0, 0, 0]), float))
        for piece, x in L["pieces"].items():
            for n in x["parts"]:
                o = self.parts[n]; self.dynamic.append(o)
                if "R" in x: o.matrix_world = mid @ Matrix.Translation(x["p"]) @ Matrix(x["R"]).to_4x4()
                else: self.straight(o, x); o.matrix_world = mid
        print(f"{len(self.parts)} parts laid out", flush=True)

    def led(self, x):
        out = []
        for m in {q.material for o in self.parts.values() for q in o.material_slots}:
            b = m.node_tree.nodes.get("Principled BSDF") if m else None; e = b and b.inputs["Emission Strength"]
            if e and e.default_value > 0: out.append((e, e.default_value)); e.default_value *= x
        return out

    def loosen(self):
        """Every screw and every cell an object of its own, under its name in the CAD."""
        L = json.load(open(os.path.join(BF.ROBOT, "robot_layout.json")))
        for node, want in L["bodies"].items():
            o, m = self.parts.pop(node), self.meta.pop(node); v = corners(o.data); vi = np.empty(3 * len(o.data.polygons), int); o.data.loops.foreach_get("vertex_index", vi); P = FS.pieces(v[vi.reshape(-1, 3)]); W = np.array(list(want.values())); names = list(want)
            D = np.abs(np.array([c for c, _ in P])[:, None] - W[None]).max(2); j = D.argmin(1)
            if len(P) != len(names) or len(set(j)) != len(j) or D.min(1).max() > 3e-4: raise SystemExit(f"{node}: its bodies are not those of robot_layout.json: tools/robot_layout.py")
            for me, k in zip(split(o.data, [k for _, k in P], [names[i] for i in j]), j): q = o.copy(); q.name, q.data = names[k], me; self.col.objects.link(q); self.dynamic.append(q); self.parts[names[k]], self.meta[names[k]] = q, m
            o in self.dynamic and self.dynamic.remove(o); bpy.data.objects.remove(o)

    def build(self, k):
        """Every piece where the plan has it at this frame, with its movement while the shutter is open."""
        kk = np.array([k - .5, k, k + .5]); r = np.array([float(FS.val(self.s["show"]["build"], min(1, max(0, x / max(1, self.s["n"] - 1))))) for x in kk]); far = FS.STUDIO; half = np.array([0, 0, 0, 1.0])
        for piece, parts in self.pieces.items():
            p, q, V = self.RB.pose(self.plan, piece, r); p = p * [-1, -1, 1] + far; q = self.RB.qmul(np.tile(half, (3, 1)), q)
            for i in (1, 2): q[i] *= 1 if q[i] @ q[i - 1] >= 0 else -1
            stands = np.ptp(p, axis=0).max() < 1e-6 and np.ptp(q, axis=0).max() < 1e-6; now = (*p[1].round(7), *q[1].round(7), stands)
            if self.stood.get(piece) == now: continue
            if piece in self.line: self.bend(self.parts[parts[0]], piece, float(V[1]))
            self.stood[piece] = now
            for n in parts:
                o = self.parts[n]; a = o.animation_data and o.animation_data.action; o.animation_data_clear(); a and bpy.data.actions.remove(a); o.location, o.rotation_quaternion = p[1], q[1]
                if not stands: BF.key_pose(o, kk, p, q)

    def bend(self, o, piece, V):
        """A cable on its way from its place in the robot (0) to lying straight (1)."""
        c, od = self.line[piece]; new = bpy.data.meshes.new(piece + "_way"); v, f = self.RB.tube(self.RB.bent(c, V, self.RB.chord(c)[0]), od / 2, 20); new.from_pydata(v.tolist(), [], f.tolist()); old = o.data
        for m in old.materials: new.materials.append(m)
        new.update(); new.polygons.foreach_set("use_smooth", [True] * len(f)); new.set_sharp_from_angle(angle=math.radians(35)); o.data = new; bpy.data.meshes.remove(old)

    def straight(self, o, x):
        """A cable that lies straight: a round rod of its length and thickness."""
        a = np.array([*x["along"], 0.0]); b = np.array([-a[1], a[0], 0]); r = x["od"] / 2; c = np.array([*x["mid"], r]); n = 20; w = np.arange(n) * 2 * np.pi / n; ring = r * (np.cos(w)[:, None] * b + np.sin(w)[:, None] * [0, 0, 1.0])
        v = np.concatenate([c + k * a * x["length"] / 2 + ring for k in (-1, 1)]); f = [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)] + [tuple(range(n))[::-1], tuple(range(n, 2 * n))]; m = bpy.data.meshes.new(o.name + "_straight"); m.from_pydata(v.tolist(), [], f)
        for q in o.data.materials: m.materials.append(q)
        m.update(); m.polygons.foreach_set("use_smooth", [True] * n + [False] * 2); o.data = m

    def drop(self, n):
        o = self.parts.pop(n); self.meta.pop(n, None); o in self.dynamic and self.dynamic.remove(o); bpy.data.objects.remove(o)

    def pinion(self):
        """The mast's rack moves up, its pinion turns with it (radius of the pitch circle: PINION); a group on its line in or out."""
        r, k = self.r, self.k; u = np.clip(k / max(1, self.s["n"] - 1), 0, 1)
        if "pinion" in self.parts and self.meta["pinion"]["body"] == "base":
            o = self.parts["pinion"]; c = corners(o.data); c = Vector((c.min(0) + c.max(0)) / 2); z = np.interp(self.t * r["hz"], np.arange(len(r["mast"])), r["mast"]); e = bpy.data.objects.new("pinion_axis", None); self.col.objects.link(e); e.parent, e.location = o.parent, c
            o.parent = e; o.matrix_basis = Matrix.Translation(-c) @ o.matrix_basis; ax = int(np.argmin(np.ptp(corners(o.data), axis=0))); rack = corners(self.parts["rack"].data).mean(0) - np.array(c); side = rack[1 - ax] if ax < 2 else 0
            BF.channels(e)("rotation_euler", ax, k, (1 if ax == 0 else -1) * np.sign(side) * z / PINION)
        for g in self.slides:
            d = np.array([float(FS.val(g["d"], x)) for x in u]); a = np.array(g["dir"], float); a /= np.linalg.norm(a)
            for n, o in self.parts.items():
                if n.split("#")[0] in g["parts"]: at = np.array(o.location); add = BF.channels(o); [add("location", i, k, at[i] + a[i] * d) for i in range(3)]

    def goto(self, S, k):
        u = min(1, max(0, k / max(1, self.s["n"] - 1))); show = self.s["show"]
        if "build" in show: self.build(k)
        if self.fade: self.fade(float(FS.val(show["clear"], u)))
        super().goto(S, k)
        if self.whole: self.cut(np.array(show["section"]["n"], float), float(FS.val(show["section"]["d"], u)))

    def cut(self, n, d):
        """Cuts every part that is not bought at the plane n * x = d (robot axes), takes away what is beyond it and closes the solid with a flat face. Of the screws (many in one mesh) and the
        cells those go whose middle is beyond the plane."""
        world = n
        for name, o in self.parts.items():
            b_ = self.meta[name]["body"]; me = self.whole[name]; n = world
            if b_ != "base" and b_ in self.bodies: n = np.array((self.bodies["base"].matrix_world.inverted() @ self.bodies[b_].matrix_world).to_3x3().inverted() @ Vector(world))      # turned back into the part's own axes (wheels turn about the origin)
            a = np.cross(n, [0, 1.0, 0]); a /= np.linalg.norm(a); up = np.cross(a, n); x = corners(me) @ n; whole = re.fullmatch(WHOLE, name); many = re.fullmatch(MANY, name); lo, hi = x.min(), x.max(); old = o.data
            o.hide_render = bool(lo >= d or whole and not many and (lo + hi) / 2 > d + .001 and hi - d > d - lo + .002)
            if o.hide_render or hi <= d or whole and not many: o.data = me; continue
            b = bmesh.new(); b.from_mesh(me)
            if many:
                i = islands(me); mid = np.array([(x[i == k].min() + x[i == k].max()) / 2 for k in range(i.max() + 1)]); b.verts.ensure_lookup_table(); bmesh.ops.delete(b, geom=[b.verts[j] for j in np.flatnonzero(mid[i] > d + 1e-4)], context="VERTS")
            else:
                bmesh.ops.remove_doubles(b, verts=b.verts, dist=2e-6); e = [g for g in bmesh.ops.bisect_plane(b, geom=[*b.verts, *b.edges, *b.faces], dist=1e-7, plane_co=n * d, plane_no=n, clear_outer=True)["geom_cut"] if isinstance(g, bmesh.types.BMEdge)]
                if e:
                    V = list({v for g in e for v in g.verts}); no = {v: i for i, v in enumerate(V)}; P = np.array([v.co[:] for v in V])
                    q, _, tri, *_ = delaunay_2d_cdt([Vector(p) for p in np.stack([P @ a, P @ up], 1)], [(no[g.verts[0]], no[g.verts[1]]) for g in e], [], 4, 2e-6); new = [b.verts.new(Vector(a * u.x + up * u.y + n * d)) for u in q]
                    for t in tri:
                        try: g = b.faces.new([new[i] for i in t])
                        except ValueError: continue
                        g.material_index = 1; g.normal_update()
                        if g.normal.dot(Vector(n)) < 0: g.normal_flip()
            new = bpy.data.meshes.new(name + "_cut")
            for m in me.materials: new.materials.append(m)
            if not many: new.materials.append(face(self.meta[name]["look"]))
            b.to_mesh(new); b.free(); new.set_sharp_from_angle(angle=math.radians(35)); o.data = new
            if old is not me: bpy.data.meshes.remove(old)


def corners(me): v = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", v); return v.reshape(-1, 3)


def islands(me):
    """Number of the body every corner of a mesh belongs to; corners at the same place count as one."""
    v = corners(me); _, w = np.unique(v.round(5), axis=0, return_inverse=True); w = w.ravel(); e = np.empty(2 * len(me.edges), int); me.edges.foreach_get("vertices", e); e = w[e.reshape(-1, 2)]; l = np.arange(w.max() + 1)
    while True:
        m = l.copy(); np.minimum.at(m, e.ravel(), np.repeat(l[e].min(1), 2)); m = m[m]
        if (m == l).all(): return np.unique(l, return_inverse=True)[1].ravel()[w]
        l = m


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
