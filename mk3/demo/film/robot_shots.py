"""The shots that show how the robot is built and how its parts work together (section "the robot", handoff/film_robot.md): laid out, put together, close views of its mechanisms, shell
turned clear, cut open. Everything is the CAD's own geometry (ROBOT: robot.glb, robot.json, parts.json); light, room, grade and camera are the film's (blender_film.py).

    FILM=tools/film_robot.json $BPY robot_shots.py -- still <shot> <frame> [--scale .667] [--samples 64]        as blender_film.py, for drafts      -> out/still_<shot>_<frame>.exr
    FILM=tools/film_robot.json $BPY robot_shots.py -- worker <shot> ...                                        as blender_film.py
    FILM=tools/film_robot.json $BPY robot_shots.py -- verify <shot> [--every 6]                                as verify.py: nothing goes through anything

A shot of this kind has "show" in film.json:
  hide     [pattern, ..]    parts that are left out (as on a robot that is open for service); patterns match the whole name
  open     [[normal, d], ..]    parts that lie wholly beyond the plane normal * x = d (robot axes) are left out, but for "keep": [pattern, ..]
  until    name of a step of cad/sequence.py (unit "robot"): the robot as it stands on the bench when this step comes, before anything that is mounted later; parts the sequence does
           not list (cables, pads) are there with the part they are linked to. "way": keys (m): the step's own piece is that far out on its line; "bare": without that piece
  led      keys 0 .. 1      the light lines; dark where nothing feeds them (the 12 V converter hangs on the battery bus: one pack is enough, cad/wiring.py)
  bench    {wheelL, wheelR, armF, armR, mast: keys over the shot}    the mechanism is moved by its joints alone: rad for the wheels, deg from the stowed pose for the arms, m for the mast;
           "at": place of the axle's middle in the workshop (m from its middle), "yaw" (deg), "stand": true: it rests on a black steel stand (class Actors, stand), LIFT higher than
           on its wheels, so that they turn freely. Joints stay inside spec.py and below SPEED (checked)
  backdrop paper behind the robot and nothing of the workshop (tools/robot_apart.py)
  clear    keys 0 .. 1      the outer shell (SHELL) turns from what it is to clear sheet; "glint" (.25): how much its edges and grazing faces mirror
  layout   true             every part on the floor as tools/robot_layout.py puts it
  build    keys (s)         the parts come together as tools/robot_build.py has planned and proven it: seconds before the end of the plan, from "end" (everything on the floor) to 0 (closed ball, a few mm above the floor); below 0 the recording
           of the shot goes on: the ball settles on its wheels
  section  {n: normal, d: keys (m)}    everything beyond the plane n * x = d is cut away, also from what turns; bought parts stay whole, as in a drawing (WHOLE)
"""
import json
import math
import os
import re
import sys
import types

import bpy
import bmesh
import numpy as np
from mathutils import Matrix, Quaternion, Vector
from mathutils.geometry import delaunay_2d_cdt

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.join(HERE, "tools"), os.path.join(HERE, "..", "world"), os.path.join(HERE, "..", "..")]
import blender_film as BF  # noqa: E402
import filmspec as FS  # noqa: E402
import robot_build as RB  # noqa: E402
import robot_materials as RM  # noqa: E402
import spec as SP  # noqa: E402
import touch  # noqa: E402

SPEED = dict(wheelL=8.0, wheelR=8.0, armF=2.6, armR=2.6, mast=.05)      # rad/s, m/s: what the recordings have at most in the shots (arms 2.4 rad/s, mast 0.049 m/s)
SHELL = r"(shell|web|side_pad|crown_pad|stop_strip|cap|plug|white_ring|edge_ring)\d*_[LR]"
WHOLE = r"drive_[LR]|arm_act_.|cells_.|cell_ends_.|lidar|servo|camera_.|bearing\d_.|contactor|router|speaker_.|estop|fasteners.*"
MANY = r"cells_.|cell_ends_.|fasteners.*"
HZ = 96
LIFT = .020                                                      # m: so much higher than on its wheels is the robot on the stand
SMALL = .07                                                      # m: parts below this size are "small" while the robot is put together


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
    p0 = FS.STUDIO + np.array(b.get("at", [0, 0, SP.R / 1e3 + (LIFT if b.get("stand") else 0)])); q0 = quat([0, 0, 1], math.radians(b.get("yaw", 180))); y = np.array([0, 1.0, 0]); B = {}; H = {k: np.array(v, float) for k, v in r["home"].items()}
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
    late = set(); plan = os.path.join(BF.ROBOT, RB.OUT)           # cables that are laid after this step in the assembly are not there yet
    if not os.path.exists(plan): raise SystemExit(f"NOT CHECKED: {plan} is missing: which cables are laid after this step is not known (tools/robot_build.py makes it)")
    Q = json.load(open(plan)); t = (Q["units"].get(until) or Q["pieces"].get(until) or {}).get("t", 0); late = {n for n, x in Q["pieces"].items() if x.get("lay") and x["in"] == "robot" and x["t"] < t}
    near = {}
    for a, b, *_ in J["links"]: near.setdefault(a, set()).add(b); near.setdefault(b, set()).add(a)
    for n, p in P.items():
        if n in listed or n in late: continue
        h = [p[8]] if p[8] else [J["joints"][j]["members"][-1] for j in [re.sub("_(insert|pem)$", "", n)] if j in J["joints"]] or near.get(n, ())
        if h and all(x in there or x not in listed for x in h) and any(x in there for x in h): there.add(n)
        if h and all(x in step["parts"] or x not in listed for x in h) and any(x in step["parts"] for x in h): step["parts"].add(n)
    return there, step


class AssemblyMotion:
    """Three poses per piece and frame. No Blender state is retained between calls."""
    def __init__(self, shot, plan, small, drop):
        self.shot, self.plan, self.small, self.drop = shot, plan, small, drop
        self.cache = {}
        # 216 frames of 1,038 pieces need 41 MiB. Keep larger cuts bounded.
        if 3 * shot["n"] * len(small) * 8 * 8 <= 64 * 2**20:
            clock = self.times(np.arange(shot["n"]))
            self.cache = {n: self.sample(n, clock) for n in small}

    def times(self, frames):
        def at(k):
            return float(FS.val(self.shot["show"]["build"], min(1, max(0, k / max(1, self.shot["n"] - 1)))))
        # Small parts travel only half as far while the shutter is open.
        return {small: np.array([at(x) for k in frames for x in (k - b, k, k + b)])
                for small, b in ((True, .25), (False, .5))}

    def sample(self, piece, clock):
        r = clock[self.small[piece]]
        p, q, v = RB.pose(self.plan, piece, r)
        p = p * [-1, -1, 1] + FS.STUDIO
        q = RB.qmul(np.tile([0, 0, 0, 1.0], (len(r), 1)), q)
        p[:, 2] += self.drop * (1 - RB.ease(r, *RB.RISE))
        return r, p, q, v

    def frame(self, k):
        if self.cache and 0 <= k < self.shot["n"] and k == int(k):
            span = slice(3 * int(k), 3 * int(k) + 3)
            for n, (r, p, q, v) in self.cache.items():
                yield n, r[span], p[span], q[span].copy(), v[span]
        else:
            clock = self.times([k])
            for n in self.small:
                yield (n, *self.sample(n, clock))


class Actors(BF.Actors):
    slides, glow = (), ()

    def robot(self):
        if "layout" in self.s["show"] or "build" in self.s["show"]: return self.singles()
        show = self.s["show"]; BF.MERGE = False; there, step = stage(show["until"], show.get("bare")) if "until" in show else (None, None); ex = self.s.pop("explode", None); super().robot()
        if ex is not None: self.s["explode"] = ex
        if there is not None: self.loosen(); self.slides = [dict(parts=step["parts"], dir=step["dir"], d=show["way"])] if "way" in show else []
        if show.get("hide"):                                     # a screw goes with what it holds
            if there is None: self.loosen()
            J = json.load(open(os.path.join(BF.ROBOT, "parts.json")))["joints"]; off = lambda m: any(re.fullmatch(p, m) for p in show["hide"])
            for n in [n for n in self.parts if off(n) or any(map(off, J.get(re.sub("_(washer|nut|nwasher|insert|pem)$", "", n), {}).get("members", ())))]: self.drop(n)
        for n in list(self.parts):
            if there is not None and n.split("#")[0] not in there: self.drop(n); continue
            v = corners(self.parts[n].data) if "open" in show else None
            if v is not None and not any(re.fullmatch(p, n) for p in show.get("keep", ())) and any((v @ np.array(a, float)).min() > d - 1e-4 for a, d in show["open"]): self.drop(n); continue
            if show.get("only") and not any(re.fullmatch(p, n) for p in show["only"]): self.drop(n)
        self.fade = clear([o for n, o in self.parts.items() if re.fullmatch(show.get("shell", SHELL), n)], show.get("glint", .25)) if "clear" in show else None
        self.whole = {n: o.data for n, o in self.parts.items()} if "section" in show else None
        self.glow = [(e, v, show["led"]) for e, v in self.led(1)] if "led" in show else []
        self.slide()
        if show.get("bench", {}).get("stand"): self.stand()

    def stand(self):
        """Two forks on feet, black steel: the lower edges of the two side plates lie on them, a tongue between the plates keeps them from sliding off sideways. Its place follows from the CAD; it is
        checked that both plates lie flat on both forks and that the weight stays between them in every pose of the shot."""
        from mathutils.bvhtree import BVHTree
        R = FS.shot_rec(self.s); home = {k: np.array(v, float) for k, v in FS.rec(self.s["rec"])["home"].items()}; J = json.load(open(os.path.join(BF.ROBOT, "parts.json")))["parts"]
        sides = [self.parts[f"plate_{t}"] for t in "LR"]
        plates = [BVHTree.FromObject(o, bpy.context.evaluated_depsgraph_get()) for o in sides]
        # An integral upper arch is wider than the bearing web at the foot.
        # Only the actual lower edge sets the widths of the fork and locator.
        spans = [foot_span(corners(o.data)) for o in sides]
        ys = [np.linspace(*h, 9)[1:-1] * (1 - 2 * i) for i, h in enumerate(spans)]
        edge = lambda x: [min(h[0].z if (h := b.ray_cast(Vector((x, y, -1)), Vector((0, 0, 1))))[0] else 9 for y in Y) for b, Y in zip(plates, ys)]; low = min(min(edge(x)) for x in np.linspace(-.25, .25, 101)); w = .015
        # Walk inwards from the rounded ends. A foot needs the full 30 mm
        # of horizontal edge on both sides, sampled every millimetre.
        X = next((x for x in np.arange(230, 99, -2) / 1000
                  if all(abs(z - low) < 1e-4 for sg in (1, -1)
                         for a in np.linspace(-w, w, 31) for z in edge(sg * x + a))), None)
        if X is None: raise SystemExit(f"{self.s['id']}: no place for the forks of the stand under the plates")
        z0 = -float(R["B"]["base"][0][2]); top = low - 2e-5
        # The pack floors extend below the outer faces of the plates.
        # Leave 0.6 mm at each outer face, and keep the locating tongue
        # below the belly pan (3 mm above the foot) with 1 mm clearance.
        outer = min(h[1] for h in spans) - .0006
        inner = min(h[0] for h in spans) - .001
        B = [(-X + .025, X - .025, -.02, .02, z0, z0 + .010)]
        for x in (-X, X): B += [(x - .025, x + .025, -.21, .21, z0, z0 + .010), (x - w, x + w, -w, w, z0 + .010, top - .010), (x - w, x + w, -outer, outer, top - .010, top), (x - w, x + w, -inner, inner, top, top + .002)]
        b = bmesh.new()
        for a in B:
            v = bmesh.ops.create_cube(b, size=1)["verts"]
            for q in v: q.co = [a[2 * i] if q.co[i] < 0 else a[2 * i + 1] for i in range(3)]
            bmesh.ops.bevel(b, geom=list({e for q in v for e in q.link_edges}), offset=.0008, segments=2, affect="EDGES", profile=.5)
        m = bpy.data.meshes.new("stand"); b.to_mesh(m); b.free(); RM.LOOK["stand"] = dict(c=(.011, .011, .0115), m=0, r=.78, grain=(.0003, .00001), spec=.22); m.materials.append(RM.material("stand", "stand")); o = bpy.data.objects.new("stand", m); self.col.objects.link(o); p, q = R["B"]["base"][0][:3], R["B"]["base"][0][3:7]; o.location = p; o.rotation_mode = "QUATERNION"; o.rotation_quaternion = q; self.parts["stand"] = o; self.meta["stand"] = dict(self.meta["plate_L"], body="stand", look="battery")
        P = [(J[n][6], np.array(J[n][7]), self.meta[n]["body"]) for n in self.parts if n in J and J[n][6]] + [(J[n][6], np.array(J[n][7]), J[n][1]) for n in {k.split("#")[0] for k in self.parts} if n in J and n not in self.parts and J[n][6]]; far = []
        for k in range(0, len(R["t"]), 8):
            c = np.zeros(3); u = np.array(R["B"]["base"][0][3:7]) * [1, -1, -1, -1]
            for g, x, body in P: e = body if body in R["B"] else "base"; c += g * turn(u, np.array(R["B"][e][k][:3]) + turn(np.array(R["B"][e][k][3:7]), x - (home.get(e, np.zeros(3)) if e != "base" and not e.startswith("wheel") else 0)) - np.array(p))
            far.append(c / sum(g for g, *_ in P))
        far = np.abs(far).max(0); print(f"stand: forks at x = {X:.3f} m, {sum(g for g, *_ in P):.1f} kg, its middle at most {1e3 * far[0]:.0f} mm along and {1e3 * far[1]:.0f} mm across from the middle of the forks (they reach {1e3 * X:.0f} and {1e3 * outer:.0f})", flush=True)
        if far[0] > X - .02 or far[1] > outer - .01: raise SystemExit(f"{self.s['id']}: this would tip off the stand")

    def singles(self):
        """Every part an object of its own; it lies as robot_layout.json says."""
        used = {k: dict(v) for k, v in RM.LOOK.items()}; [v.update(dust=.1 * v["dust"]) for v in RM.LOOK.values() if "dust" in v]; [v.pop("scuff", 0) for v in RM.LOOK.values()]      # new parts: no dust of the road, no scratches
        self.fade = self.whole = None; self.bodies = {}; self.meta, self.parts = RM.load(BF.ROBOT, self.col); RM.LOOK.update(used); L = json.load(open(os.path.join(BF.ROBOT, "robot_layout.json"))); self.loosen(); self.led(0)
        if "apart" in self.s["show"]:                            # every piece hangs where tools/robot_apart.py has put it (m from its place in the robot); the ways stand in the shot, their proof is for these very files
            a = self.s["show"]["apart"]; import robot_apart
            if a["key"] != robot_apart.key(): raise SystemExit(f"NOT CHECKED: {self.s['id']} was made for other files of the robot: run tools/robot_apart.py")
            at = Matrix.Translation(FS.STUDIO + np.array([0, 0, a["up"]])) @ Matrix.Rotation(math.radians(a["turn"]), 4, "Z")
            for piece, x in L["pieces"].items():
                for n in x["parts"]: self.dynamic.append(self.parts[n]); self.parts[n].matrix_world = at @ Matrix.Translation(a["ways"][piece])
            return print(f"{len(self.parts)} parts drawn apart", flush=True)
        if "build" in self.s["show"]:
            self.plan, self.pieces, self.line = json.load(open(os.path.join(BF.ROBOT, RB.OUT))), {k: x["parts"] for k, x in L["pieces"].items()}, json.load(open(os.path.join(BF.ROBOT, "parts.json")))["cables"]
            self.drop_ = float(FS.shot_rec(self.s)["B"]["base"][0][2]) - self.plan["z0"]                # m: height over the floor at which the recording begins
            for o in self.parts.values(): o.rotation_mode = "QUATERNION"; self.dynamic.append(o)
            self.stood, self.floor, self.own, self.rest = {}, {}, {}, L["pieces"]; big = lambda o: float(np.ptp(corners(o.data), axis=0).max()); self.small = {k: max(big(self.parts[n]) for n in parts) < SMALL for k, parts in self.pieces.items()}
            self.motion = AssemblyMotion(self.s, self.plan, self.small, self.drop_)
            return print(f"{len(self.parts)} parts, plan of {self.plan['end']:.1f} s", flush=True)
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
            o, m = self.parts.pop(node), self.meta.pop(node); v = corners(o.data); vi = np.empty(3 * len(o.data.polygons), int); o.data.loops.foreach_get("vertex_index", vi); K = RB.bodies(v[vi.reshape(-1, 3)], want)
            for n, me in zip(K, split(o.data, list(K.values()), list(K))): q = o.copy(); q.name, q.data = n, me; self.col.objects.link(q); self.dynamic.append(q); self.parts[n], self.meta[n] = q, m
            o in self.dynamic and self.dynamic.remove(o); bpy.data.objects.remove(o)

    def build(self, k):
        """Every piece where the plan has it at this frame, with its movement while the shutter is open."""
        old_actions = []
        kk = np.array([k - .5, k, k + .5])
        for piece, r, p, q, V in self.motion.frame(k):
            parts = self.pieces[piece]
            if r[-1] < 0: p, q = self.settle(self.plan["pieces"][piece]["body"], r, p, q)
            for i in (1, 2): q[i] *= 1 if q[i] @ q[i - 1] >= 0 else -1
            stands = np.ptp(p, axis=0).max() < 1e-6 and np.ptp(q, axis=0).max() < 1e-6
            # A moving part can pass twice through the same central pose.
            # Its animation keys belong to this frame's shutter alone.
            now = (*p[1], *q[1], float(V[1]) if piece in self.line else 0) if stands else None
            if stands and self.stood.get(piece) == now: continue
            if piece in self.line: self.lay(self.parts[parts[0]], piece, float(V[1]), self.rest[piece])
            self.stood[piece] = now
            for n in parts:
                o = self.parts[n]; a = o.animation_data and o.animation_data.action; o.animation_data_clear(); a and old_actions.append(a); o.location, o.rotation_quaternion = p[1], q[1]
                if not stands: BF.key_pose(o, kk, p, q)
        if old_actions: bpy.data.batch_remove(ids=old_actions)

    def settle(self, body, r, p, q):
        """After the last moment of the plan (r < 0) the closed ball is let go: every body moves as in the recording of the shot, from its first moment on, at which it stands a few mm above the floor."""
        R = FS.shot_rec(self.s); B = R["B"]["base" if body == "mast" else body]; a, u = FS.pose(B, R["hz"], 0.0); w = np.array([1, -1, -1, -1.0]); p, q = p.copy(), q.copy()
        for i in np.flatnonzero(r < 0): b, v = FS.pose(B, R["hz"], -r[i]); d = RB.qmul(v, u * w); p[i], q[i] = b + RB.qrot(d, p[i] - a), RB.qmul(d, q[i])
        return p, q

    def soles_(self, rub, *x):
        """The treads give way under the ball that has been put down, as in the shots that play a recording. -> None: blender_film.py itself has nothing to press"""
        wheels = {n: o for n, o in self.parts.items() if self.meta[n]["body"].startswith("wheel")}; axles = {b: bpy.data.objects.new(b + "_axle", None) for b in {self.meta[n]["body"] for n in wheels}}
        for o in axles.values(): self.col.objects.link(o)
        self.soles = rub(types.SimpleNamespace(parts=wheels, meta=self.meta, bodies=axles), *x)

    def tread(self, k):
        r = float(FS.val(self.s["show"]["build"], min(1, max(0, k / max(1, self.s["n"] - 1))))); R = FS.shot_rec(self.s)
        if r > 0 or not getattr(self, "soles", None): return
        for b, o in self.soles.act.bodies.items(): p, q = FS.pose(R["B"][b], R["hz"], -r); o.rotation_mode = "QUATERNION"; o.location, o.rotation_quaternion = p, q
        bpy.context.view_layer.update(); d = self.soles.press(); print(f"tread pressed in by {1e3 * d:.2f} mm", flush=True)

    def lay(self, o, piece, V, x):
        """A cable is laid along its way in the robot from one end to the other, already bent; the share V of its length still lies on the floor. o moves with the robot, its other bit stays."""
        if piece not in self.floor:
            q = self.floor[piece] = o.copy(); q.data = o.data.copy(); q.animation_data_clear(); self.col.objects.link(q); q.rotation_quaternion = (1, 0, 0, 0); q.location = FS.STUDIO; self.own[piece] = o.data; o.data = o.data.copy()
        q, c, od = self.floor[piece], *self.line[piece]; o.hide_render, q.hide_render = V >= 1, V <= 0; e = np.array([*x["along"], 0.0]); m = np.array([*x["mid"], od / 2]); bar = m + np.linspace(-.5, .5, 9)[:, None] * x["length"] * e
        for b, line in ((o, None if V >= 1 else RB.cut(c, 0, 1 - V)), (q, None if V <= 0 else RB.cut(bar, 1 - V, 1))):
            if line is None: continue
            old = b.data; new = bpy.data.meshes.new(b.name + "_way")
            if b is o and V <= 0: new = self.own[piece].copy()
            else: v, f = RB.tube(line, od / 2, 20); new.from_pydata(v.tolist(), [], f.tolist()); [new.materials.append(w) for w in old.materials]; new.update(); new.polygons.foreach_set("use_smooth", [True] * len(f)); new.set_sharp_from_angle(angle=math.radians(35))
            b.data = new; bpy.data.meshes.remove(old)

    def straight(self, o, x):
        """A cable that lies straight: a round rod of its length and thickness."""
        a = np.array([*x["along"], 0.0]); b = np.array([-a[1], a[0], 0]); r = x["od"] / 2; c = np.array([*x["mid"], r]); n = 20; w = np.arange(n) * 2 * np.pi / n; ring = r * (np.cos(w)[:, None] * b + np.sin(w)[:, None] * [0, 0, 1.0])
        v = np.concatenate([c + k * a * x["length"] / 2 + ring for k in (-1, 1)]); f = [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)] + [tuple(range(n))[::-1], tuple(range(n, 2 * n))]; m = bpy.data.meshes.new(o.name + "_straight"); m.from_pydata(v.tolist(), [], f)
        for q in o.data.materials: m.materials.append(q)
        m.update(); m.polygons.foreach_set("use_smooth", [True] * n + [False] * 2); o.data = m

    def drop(self, n):
        o = self.parts.pop(n); self.meta.pop(n, None); o in self.dynamic and self.dynamic.remove(o); bpy.data.objects.remove(o)

    def paper(self, b):
        """Not the workshop but a seamless sheet of paper that bends up behind the robot ("backdrop": linear colour, m to the bend, strength of the light from all around, deg from which the camera looks): for single pictures, not for the film."""
        mine = {o.name for o in self.col.all_objects}
        for n in [o.name for o in bpy.data.collections["studio"].all_objects]: bpy.data.objects[n].hide_render = n not in mine      # names first: the list is made anew with every change
        w, h, r = 14.0, 9.0, 3.0; P = [(9.0, 0), (-b["wall"], 0)] + [(-b["wall"] - r * math.sin(a), r - r * math.cos(a)) for a in np.linspace(.03, math.pi / 2, 48)] + [(-b["wall"] - r, h)]; m = bpy.data.materials.new("paper"); m.use_nodes = True; q = m.node_tree.nodes["Principled BSDF"]
        q.inputs["Base Color"].default_value = (*b["colour"], 1); q.inputs["Roughness"].default_value = .9; q.inputs["Specular IOR Level"].default_value = .2; o = BF.mesh_object("paper", [(x, y, z) for x, z in P for y in (-w, w)], [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(P) - 1)], m)
        o.data.polygons.foreach_set("use_smooth", [True] * len(o.data.polygons)); o.location = FS.STUDIO; o.rotation_euler = (0, 0, math.radians(b["facing"])); o.cycles.use_motion_blur = False; n = bpy.context.scene.world.node_tree.nodes["Background"]; n.inputs[0].default_value = (1, 1, 1, 1); n.inputs[1].default_value = b["sky"]
        for pat, (sat, val) in b.get("dull", {}).items():        # parts (pattern of names) whose colour is taken back: share of its saturation, share of its brightness
            for o in (o for n, o in self.parts.items() if re.fullmatch(pat, n)):
                for t in o.material_slots:
                    m = t.material.copy(); nt = m.node_tree; i = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED").inputs["Base Color"]; h = nt.nodes.new("ShaderNodeHueSaturation"); h.inputs["Saturation"].default_value, h.inputs["Value"].default_value = sat, val; h.inputs["Color"].default_value = i.default_value
                    if i.is_linked: nt.links.new(i.links[0].from_socket, h.inputs["Color"])
                    nt.links.new(h.outputs[0], i); t.material = m

    def slide(self):
        """A group on its line in or out ("way"). The mast's pinion turns by itself (blender_film.Actors.pinion)."""
        k = self.k; u = np.clip(k / max(1, self.s["n"] - 1), 0, 1)
        for g in self.slides:
            d = np.array([float(FS.val(g["d"], x)) for x in u]); a = np.array(g["dir"], float); a /= np.linalg.norm(a)
            for n, o in self.parts.items():
                if n.split("#")[0] in g["parts"]: self.meta[n] = dict(self.meta[n], body="out"); at = np.array(o.location); add = BF.channels(o); [add("location", i, k, at[i] + a[i] * d) for i in range(3)]

    def goto(self, S, k):
        u = min(1, max(0, k / max(1, self.s["n"] - 1))); show = self.s["show"]
        if "build" in show: self.build(k)
        if self.fade: self.fade(float(FS.val(show["clear"], u)))
        for e, v, x in self.glow: e.default_value = v * float(FS.val(x, u))
        for i, l in enumerate(self.s.get("lamps", [])):          # "dim": keys 0 .. 1, a hand on the dimmer of the lamp
            if "dim" in l and (d := bpy.data.lights.get(f"lamp{i}")): d.energy = l["power"] * float(FS.val(l["dim"], u))
        for n, v in self.s["show"].get("house", {}).items():     # a net before one of the workshop's own lights, out of the picture: share of its light that comes through
            d = bpy.data.objects[n].data; d["full"] = d.get("full", d.energy); d.energy = d["full"] * float(FS.val(v, u))
        if k == 0 and "backdrop" in show and not bpy.data.objects.get("paper"): self.paper(show["backdrop"])
        if k == 0:
            for i, l in enumerate(self.s.get("lamps", [])):                  # a honeycomb in front of the panel: the light stays off the floor beside the robot
                if "spread" in l and (d := bpy.data.lights.get(f"lamp{i}")): d.spread = float(np.radians(l["spread"]))
                if l.get("flag") and (o := bpy.data.objects.get(f"lamp{i}")):      # flags: this lamp reaches the robot, not the paper; "but": nor these parts (pattern of names): a small flag of their own
                    c = o.light_linking.receiver_collection = bpy.data.collections.new(f"lit{i}") if "but" in l else self.col
                    if "but" in l:
                        c.children.link(self.col)
                        for n, x in self.parts.items():
                            if re.fullmatch(l["but"], n): c.objects.link(x)
                        for x in c.collection_objects: x.light_linking.link_state = "EXCLUDE"
        super().goto(S, k)
        if "build" in show: self.tread(k)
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
            if not many: new.materials.append(face(self.meta[name]["look"], name))
            b.to_mesh(new); b.free(); new.set_sharp_from_angle(angle=math.radians(35)); o.data = new
            if old is not me: bpy.data.meshes.remove(old)


def foot_span(vertices):
    """Absolute y limits of the bottom 0.1 mm of a side plate, in the home axes."""
    z = vertices[:, 2]
    band = np.abs(vertices[z < z.min() + .0001, 1])
    return float(band.min()), float(band.max())


def corners(me): v = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", v); return v.reshape(-1, 3)


def islands(me):
    """Number of the body every corner of a mesh belongs to; corners at the same place count as one."""
    v = corners(me); _, w = np.unique(v.round(5), axis=0, return_inverse=True); w = w.ravel(); e = np.empty(2 * len(me.edges), int); me.edges.foreach_get("vertices", e); e = w[e.reshape(-1, 2)]; l = np.arange(w.max() + 1)
    while True:
        m = l.copy(); np.minimum.at(m, e.ravel(), np.repeat(l[e].min(1), 2)); m = m[m]
        if (m == l).all(): return np.unique(l, return_inverse=True)[1].ravel()[w]
        l = m


CUT = dict(rubber=(.055, .055, .058), tyre=(.05, .05, .052), nylon=(.085, .087, .092), foam=(.062, .063, .066), cap=(.05, .052, .056), alu_dark=(.55, .555, .56), alu=(.55, .555, .56), motor=(.55, .555, .56), red=(.27, .022, .018))


def face(look, name=""):
    """A freshly cut face: the colour of the material inside (an anodised sheet is bright there), sawn and smoothed, without dust or wear."""
    glued = name.startswith("plug_"); key = "CUT_" + look + "_glued" * glued
    if key in bpy.data.materials: return bpy.data.materials[key]
    k = RM.LOOK.get(look, dict(c=(.35, .35, .36), m=0, r=.5)); m = bpy.data.materials.new(key); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"]; metal = look in ("alu", "alu_dark", "steel", "brass")
    b.inputs["Base Color"].default_value = (*CUT.get(look, k["c"]), 1); b.inputs["Metallic"].default_value = float(metal); b.inputs["Roughness"].default_value = .48 if metal else .55; b.inputs["Anisotropic"].default_value = .5 if metal else 0
    if look == "foam": beads(m.node_tree, b, SHEETS if glued else ())
    return m


SHEETS = (.1899 + .050, .1899 + .100)                            # m from the robot's middle: the glued joints of the wheel's foam plug, three sheets of 50 mm from its flat inner face on (cad/wheel.py)


def beads(nt, b, joints):
    """The cut face of expanded polypropylene, 20 g/l, charcoal: beads of 3 to 5 mm pressed into polygons, each a little lighter or darker, small voids where three meet; joints: where the sheets
    are glued with contact adhesive, a brown film."""
    N, L = nt.nodes, nt.links; tc = N.new("ShaderNodeTexCoord").outputs["Object"]; c = CUT["foam"]

    def op(o, *a, clamp=False):
        n = N.new("ShaderNodeMath"); n.operation, n.use_clamp = o, clamp
        for i, v in enumerate(a):
            if isinstance(v, (int, float)): n.inputs[i].default_value = v
            else: L.new(v, n.inputs[i])
        return n.outputs[0]

    def vor(feature): n = N.new("ShaderNodeTexVoronoi"); n.feature = feature; n.inputs["Scale"].default_value = 1 / .0042; n.inputs["Randomness"].default_value = .85; L.new(tc, n.inputs["Vector"]); return n
    cell, edge = vor("F1"), vor("DISTANCE_TO_EDGE"); no = N.new("ShaderNodeTexNoise"); no.inputs["Scale"].default_value = 1 / .0031; no.inputs["Detail"].default_value = 1; L.new(tc, no.inputs["Vector"]); sp = N.new("ShaderNodeSeparateColor"); L.new(cell.outputs["Color"], sp.inputs[0])
    seam = op("SUBTRACT", 1.0, op("DIVIDE", edge.outputs["Distance"], op("MULTIPLY_ADD", no.outputs[0], .22, -.02)), clamp=True); tone = op("MULTIPLY", op("MULTIPLY_ADD", sp.outputs[0], .9, .55), op("MULTIPLY_ADD", seam, -.72, 1.0))
    mx = N.new("ShaderNodeMix"); mx.data_type = "RGBA"; mx.inputs[6].default_value, mx.inputs[7].default_value = (0, 0, 0, 1), (2 * c[0], 2 * c[1], 2 * c[2], 1); L.new(op("MULTIPLY", tone, .5), mx.inputs[0]); col = mx.outputs[2]
    h = op("ADD", op("MULTIPLY", seam, -.0005), op("MULTIPLY", sp.outputs[1], .00012)); bp = N.new("ShaderNodeBump"); bp.inputs["Strength"].default_value = 1; bp.inputs["Distance"].default_value = 1; L.new(h, bp.inputs["Height"]); L.new(bp.outputs[0], b.inputs["Normal"])
    if joints:
        xyz = N.new("ShaderNodeSeparateXYZ"); L.new(tc, xyz.inputs[0]); y = op("ABSOLUTE", xyz.outputs[1]); film = 0
        for j in joints: film = op("MAXIMUM", film, op("LESS_THAN", op("ABSOLUTE", op("SUBTRACT", y, j)), .0003))
        m2 = N.new("ShaderNodeMix"); m2.data_type = "RGBA"; L.new(film, m2.inputs[0]); L.new(col, m2.inputs[6]); m2.inputs[7].default_value = (.16, .10, .045, 1); col = m2.outputs[2]
    L.new(col, b.inputs["Base Color"]); b.inputs["Roughness"].default_value = .8; b.inputs["Sheen Weight"].default_value = .15


def clear(obs, glint=.25):
    """-> function(x) that turns these parts from their own material (0) to clear sheet (1): thin and coated against reflections (there are up to eight walls behind one another), bright only where one looks along it, a trace of grey."""
    dials = []
    for m in {s.material for o in obs for s in o.material_slots}:
        c = m.copy(); c.name = m.name + "_clear"; nt = c.node_tree; N, L = nt.nodes, nt.links; out = next(n for n in N if n.type == "OUTPUT_MATERIAL" and n.is_active_output); own = out.inputs["Surface"].links[0].from_socket
        t, g, fr, a, b, v = (N.new("ShaderNode" + x) for x in ("BsdfTransparent", "BsdfGlossy", "LayerWeight", "MixShader", "MixShader", "Value")); t.inputs[0].default_value = (.975, .98, .982, 1); g.inputs["Color"].default_value = (1, 1, 1, 1); g.inputs["Roughness"].default_value = .05
        fr.inputs["Blend"].default_value = .10; q = N.new("ShaderNodeMath"); q.operation = "MULTIPLY"; q.inputs[1].default_value = glint; L.new(fr.outputs["Fresnel"], q.inputs[0])
        L.new(q.outputs[0], a.inputs[0]); L.new(t.outputs[0], a.inputs[1]); L.new(g.outputs[0], a.inputs[2]); L.new(v.outputs[0], b.inputs[0]); L.new(own, b.inputs[1]); L.new(a.outputs[0], b.inputs[2]); L.new(b.outputs[0], out.inputs["Surface"]); dials.append(v.outputs[0])
        for o in obs:
            for s in o.material_slots:
                if s.material == m: s.material = c

    def fade(x):
        for d in dials: d.default_value = x
    return fade


def proof(s):
    """What tools/robot_layout.py (shots with "layout") and tools/robot_build.py check (with "build": the layout and all ways, in steps of 1.5 mm) have found: list of faults. Ends the program if there is no finished proof of these very files."""
    return [f"{k}: {x if isinstance(x, str) else f'{x[1]} / {x[2]} {x[0]:.2f} s before the end'}" for k in ("layout", *(["build"] if "build" in s["show"] else [])) for x in RB.proven(k)]


def main():
    """still, worker: as blender_film.py; verify <shot> [--every 6]: as verify.py (everything that moves against everything, for the shots with joints; "layout" and "build" have their own proof in tools/)"""
    a = sys.argv[sys.argv.index("--") + 1:]; film = FS.film; FS.film = lambda path=None: ready(film(path)); own, rub = BF.Actors, touch.Rubber
    BF.Actors = lambda F, s, studio: (Actors if "show" in s else own)(F, s, studio)
    touch.Rubber = lambda act, *x: act.soles_(rub, *x) if "build" in act.s.get("show", {}) else None if "show" in act.s and "clear" not in act.s["show"] else rub(act, *x)
    if any("clear" in s.get("show", {}) for s in FS.film()["shots"] if a[1] in ("all", s["id"])):
        up = BF.setup

        def setup(q, threads): S = up(q, threads); S.cycles.transparent_max_bounces = 64; S.cycles.max_bounces = 16; return S
        BF.setup = setup
    if big := next((s for s in FS.film()["shots"] if s["id"] == a[1] and "size" in s), None):       # a picture larger than the film's, with samples of its own when it is no draft
        plain = BF.setup; BF.setup = lambda q, threads: plain(dict(q, w=big["size"][0] * q["w"] // 1920, h=big["size"][1] * q["h"] // 1080, spp=big.get("spp", q["spp"]) if q["w"] >= 1920 else q["spp"]), threads)
    if a[0] == "verify": import verify; sys.argv = [sys.argv[0], "--", *a[1:]]; return verify.main()
    BF.main()


if __name__ == "__main__": FS.checked(main) if "verify" in sys.argv else main()
