"""
Is the picture physically possible? Takes the very meshes Cycles renders (robot parts, people, clutter, environment; modifiers and
motion evaluated, pads folded over what the wheel stands on) and measures penetration, foot slide, sinking and floating. Exit code 1 if anything fails.
Every frame: robot and all loose things within 1 m of it against the ground, the fixed world and each other; people who are within reach against the robot. Loose things that move also where the exposure
begins and ends. Every Nth frame: people, and the robot's moving parts against each other as they are rendered, bent rubber and all. At the end the steps of everything that moves against its speed (steps.py).
Between the frames: the robot's parts against each other every 4 mm of motion (joints.py), robot against the world at every step of the physics (record.py "touch", held to 1 mm by filmspec.fit).

    $BPY verify.py -- [shot,shot|all] [--every 6] [--json out/verify.json]
    $BPY verify.py -- <shot> --sink .02 --frames 2 --json /tmp/x.json         known-answer test: robot and people 20 mm too low must be reported

Depth of a pair: triangles of both meshes that cross (BVH overlap) give the candidates; the depth is the largest distance of a
vertex of one mesh behind the surface of the other. Limits (m) are in LIMIT. Pairs that touch by design in the stowed pose (press
fits, bearings, threads) count only what comes on top of that.
"""
import broke  # noqa: F401  first: no error reads like a verdict
import ctypes
import gc
import json
import os
import sys
import time

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ["FILM_AIR"] = "0"                                    # mist is no body
import blender_film as BF  # noqa: E402
import filmspec as FS  # noqa: E402
import apart  # noqa: E402
import steps  # noqa: E402
import unseen  # noqa: E402
import touch  # noqa: E402
from touch import RUBBER, Mesh, behind, depth, evaluated, forget, rigid, surroundings, top  # noqa: E402

BF.MERGE, BF.DIET = False, False                                  # every single part, everything there
NEAR, REACH = 1.0, 1.0                                            # m from the robot: loose things in this range are checked in every frame; people whose hips are nearer than this to its box
LIMIT = dict(default=.001, sole=.005, cloth=.012, slide=.04, float=.008, laid=.002, hull=1e-4)      # m: any two visible surfaces; shoe sole; forearm or hand in the own clothes; m/s; m; rubber moved beyond what the pad's calculation says
# drawn as one part although one half of it turns: (part, part, why). Listed in the report, not counted
JOINED = [("fasteners_wheel_", "drive_", "screws in the actuator's output flange; the CAD draws flange and stator as one body"), ("shaft_", "drive_", "same flange"),
          ("fasteners_arm_arm", "arm_act_", "same screws, same drawing"), ("arm_hub_", "arm_act_", "the arm is screwed to its actuator's output flange; same drawing"),
          ("fasteners_body_base_", "pinion", "its four screws turn with it; the CAD puts them with the body's"), ("pinion", "servo", "screwed to the servo's horn; the CAD draws servo and horn as one body")]


def joined(a, b):
    return any((a.startswith(p) and b.startswith(q)) or (b.startswith(p) and a.startswith(q)) for p, q, _ in JOINED)


WAYS = np.random.default_rng(5).normal(size=(9, 3)); WAYS /= np.linalg.norm(WAYS, axis=1)[:, None]


def inside_by_nine(o, p):
    """touch.inside_of() with nine rays that vote: one ray that runs along an edge of the mesh counts wrong."""
    n = 0
    for w in WAYS:
        w = Vector(w); q, k = Vector(p), 0
        while k < 60 and (h := o.tree.ray_cast(q, w))[0] is not None: k += 1; q = h[0] + w * 1e-5
        n += k % 2
    return n > 4


def sure(a, b):
    """depth() once more with nine rays: what looks too deep between two parts of the robot, whose surfaces are closed (not for the ground and other open surfaces: there rays sideways hit nothing)."""
    one = touch.inside_of; touch.inside_of = inside_by_nine
    try: return depth(a, b)
    finally: touch.inside_of = one


def uncounted(pad, need):
    """m: how much further something reaches into a pad than has been calculated for its kind of contact where it is deepest. touch.Pad.last is the end of the table for an edge (600 N) only; on flat ground the table goes to 2,200 N.
    Between the two kinds, as Pad.shape mixes them, the end is mixed too."""
    i, j, n = int(np.argmax(need)), 8, len(need); bend = 2 * need[i] - need[max(i - j, 0)] - need[min(i + j, n - 1)]; flat = 2 * pad.FREE * (1 / np.cos(j * pad.STEP) - 1) * (1 + 2 * np.tan(pad.a[i]) ** 2)
    phi = float(np.clip(1 - (bend - flat - .0005) / .004, 0, 1)); return float(need[i] - (1 - phi) * pad.edge[0][-1] - phi * pad.flat[0][-1])


def beyond(act):
    """act.rubber.beyond by the kind of contact (uncounted). bend() cuts the depths at 1.25 of the end of the table for an edge: where that has happened, what it says itself stays."""
    seen, shape, dg = [], touch.Pad.shape, bpy.context.evaluated_depsgraph_get()
    def ear(pad, need): seen.append((pad, need)); return shape(pad, need)
    touch.Pad.shape = ear
    try:
        for b in set(act.rubber.wheel.values()):
            c = np.array(act.bodies[b].evaluated_get(dg).matrix_world)[:3, 3]; act.rubber.bend(b, [e for e in act.rubber.env if (e.lo < c + .32).all() and (c - .32 < e.hi).all()])
    finally: touch.Pad.shape = shape
    return act.rubber.beyond if any(n.max() > 1.2499 * p.last for p, n in seen) else max([0.0] + [uncounted(p, n) for p, n in seen])


def wheel_support(treads, env, ground):
    """Find the smallest measured vertical gap per tyre on fixed terrain.

    At a nosing the loaded patch can be well above the lowest point of
    the wheel. Inspect all vertices that can reach the ground within the
    usual clearance limit. Never use a robot or loose mesh as a support.
    """
    limit = LIMIT["float"]
    best = {}
    for m in treads:
        if m.kind != "tread" or m.group not in ("wheelL", "wheelR"): continue
        for e in env:
            if e.kind != "world" or e.group != "world": continue
            if (m.lo[:2] > e.hi[:2]).any() or (m.hi[:2] < e.lo[:2]).any(): continue
            if m.lo[2] > e.hi[2] + limit or m.hi[2] < e.lo[2]: continue
            xy = ((m.v[:, :2] >= e.lo[:2]) & (m.v[:, :2] <= e.hi[:2])).all(1)
            for i in np.flatnonzero(xy & (m.v[:, 2] >= e.lo[2]) & (m.v[:, 2] <= e.hi[2] + limit)):
                x, y, z = m.v[i]
                hit, normal, face, _ = e.tree.ray_cast(Vector((x, y, z + .03)), Vector((0, 0, -1)), .28)
                if hit is None or normal.z < .5: continue        # upward-facing, within 60 degrees of vertical
                gap = float(z - hit.z)
                if not 0 <= gap <= limit or (m.group in best and gap >= best[m.group]["gap"]): continue
                # Require the visible top surface and agreement with the
                # terrain used by physics, excluding shelves and overhangs.
                if hit.z != top(env, x, y, z) or abs(hit.z - float(ground(x, y))) > limit: continue
                best[m.group] = dict(gap=gap, part=m.name, vertex=int(i), at=m.v[i].tolist(),
                                     surface=e.name, face=face, point=list(hit), normal=list(normal))
    return best


def test_support():
    """A circular tyre on a step. Only the raised tread reaches the wheel."""
    a = np.arange(256) * (2 * np.pi / 256)
    x, z = .3 * np.sin(a), .02 + .3 * (1 - np.cos(a))
    edge, height = x[12] - .0001, z[12] - .00005
    vertices = np.array([(u, y, h) for u, h in zip(x, z) for y in (-.01, .01)])
    tri = np.array([(i, i + 1, i + 2) for i in range(len(vertices) - 2)], np.int32)

    def floor(lo, hi, h, kind="world", down=False):
        v = np.array([(lo, -.1, h), (hi, -.1, h), (hi, .1, h), (lo, .1, h)])
        t = np.array([(0, 1, 2), (0, 2, 3)], np.int32)
        return Mesh("step", kind, v, t[:, ::-1] if down else t, kind)

    wrong = 0
    for name, lift, kind, down, level, expect in (
            ("nosing", 0., "world", False, height, True),
            ("floating tyre", .009, "world", False, height, False),
            ("robot as support", 0., "robot", False, height, False),
            ("underside", 0., "world", True, height, False),
            ("above terrain", 0., "world", False, 0., False)):
        tyre = Mesh("rubber", "wheelL", vertices + [0., 0., lift], tri, "tread")
        env = [floor(-1., edge, 0.), floor(edge, 1., height, kind, down)]
        ground = lambda x, y: level if x >= edge else 0.
        found = wheel_support([tyre], env, ground)
        ok = abs(found.get("wheelL", {}).get("gap", 1.) - .00005) < 1e-6 if expect else not found
        wrong += not ok
        print(f"{'ok   ' if ok else 'WRONG'} wheel support: {name}")
    return wrong


def test():
    """Known answers for sure(), after those for depth(): it finds what is there."""
    import pierce
    def M(name, tri): v, i = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True); return Mesh(name, name, v, i.reshape(-1, 3).astype(np.int32), "robot")
    box, rod = pierce.box, pierce.rod; ax = int(np.ptp(rod(.001, -.1, .1).reshape(-1, 3), axis=0).argmax()); wrong = 0
    def at(q, axis, *shift): return np.roll(q, axis - ax, axis=2) + np.array(shift or (0, 0, 0))      # a rod along x, y or z
    low = lambda q: -q[:, :, 2].min()
    for name, a, b, lo, hi in (                                    # mm
        ("one arm 1.5 mm in the other, crossed", M("a", at(rod(.01, -.1, .1), 0)), M("b", at(rod(.01, -.1, .1), 1, 0, 0, .0085)), 1, 2),
        ("a corner 3 mm in a floor", M("cube", box((0, 0, -.003), (.05, .05, .05))), M("floor", box((-1, -1, -.2), (1, 1, 0))), 2.9, 3.1),
        ("a round bar grazes a flat along 40 mm, 0.05 mm deep", M("bar", (q := at(rod(.0122, -.02, .02, n=24), 0))), M("flat", box((-.03, -.03, -.03), (.03, .03, -low(q) + .00005))), 0, .3),
        ("a peg through a plate of 10 mm", M("peg", at(rod(.002, -.05, .05), 2)), M("plate", box((-.04, -.04, -.005), (.04, .04, .005))), 4, 60)):
        d = 1e3 * sure(a, b)[0]; ok = lo <= d <= hi; wrong += not ok; print(f"{'ok   ' if ok else 'WRONG'} nine rays: {name}: {d:.2f} mm, has to be {lo} to {hi}")
    J = json.load(open(touch.PAD)); A = touch.Pad.a
    for name, pad in (("crown", touch.Pad(J)), ("rib", touch.Pad(J["rib"]))):
        e, f = pad.edge[0][-1], pad.flat[0][-1]; plane = lambda d: pad.FREE - (pad.FREE - d) / np.cos(A); nose = lambda d: np.where(np.abs(A) < .01, d, -.03)
        for what, need, has in ((f"flat ground at {1e3 * f - .5:.2f} mm", plane(f - .0005), -.5), (f"flat ground at {1e3 * f + .5:.2f} mm", plane(f + .0005), .5), (f"an edge at {1e3 * e + .5:.2f} mm", nose(e + .0005), .5)):
            d = 1e3 * uncounted(pad, need); ok = abs(d - has) < .05; wrong += not ok; print(f"{'ok   ' if ok else 'WRONG'} {name}, {what}: {d:.2f} mm beyond the calculation, has to be {has}")
    return wrong + test_support()


def displaced():
    """Materials that move the surface only while rendering: these meshes would not be what is checked here."""
    return sorted(m.name for m in bpy.data.materials if m.users and m.displacement_method != "BUMP" and m.node_tree and any(n.type == "OUTPUT_MATERIAL" and n.inputs["Displacement"].is_linked for n in m.node_tree.nodes))


def lighten(act):
    """What stands still is known now (surroundings()): out of Blender with it and with all pictures. Half the memory, and every frame is ready sooner."""
    dyn = set(act.dynamic) | {c for o in act.loose for c in [o, *o.children_recursive]}; keep = {o for o in bpy.data.objects if o.type != "MESH" or o in dyn or o.modifiers or o.animation_data or o.parent or o.children or o.data.shape_keys or any(k in o for k in ("rig", "fly", "cloth", "dented"))}
    bpy.data.batch_remove([o for o in bpy.data.objects if o not in keep]); bpy.data.batch_remove([m for m in bpy.data.meshes if not m.users]); bpy.data.batch_remove(list(bpy.data.images)); bpy.context.view_layer.update(); trim()


def within(pts, o):
    """How deep points are inside a body whose surface has holes (a trunk without its arms and head): only points round which the surface closes by more than half count; "behind" alone takes an
    elbow beside a shoulder hole for 0.15 m deep."""
    best = (0.0, None); A = o.v[o.tri]
    for p in pts[((pts > o.lo) & (pts < o.hi)).all(1)]:
        loc, nor, i, d = o.tree.find_nearest(Vector(p), .15)
        if loc is None or d <= best[0] or (Vector(p) - loc).dot(nor) >= 0: continue
        a, b, c = (A[:, k] - p for k in range(3)); x, y, z = (np.linalg.norm(k, axis=1) for k in (a, b, c))
        w = np.arctan2(np.einsum("ij,ij->i", a, np.cross(b, c)), x * y * z + (a * b).sum(1) * z + (b * c).sum(1) * x + (c * a).sum(1) * y).sum() / (2 * np.pi)
        if abs(w) > .5: best = (float(d), tuple(round(float(k), 3) for k in p))
    return best


def trim(libc=ctypes.CDLL("libc.so.6") if sys.platform == "linux" else None): gc.collect(); libc and libc.malloc_trim(0)      # what was freed goes back to the machine


def exposure_offsets(shot):
    """Keep the original half-frame guard and check the actual centred shutter as well."""
    shutter = shot["camera"].get("shutter", .5)
    if not 0 < shutter < 1:
        raise ValueError(f"unsupported shutter {shutter}")
    return tuple(sorted({-.25, .25, -shutter / 2, shutter / 2}))


def exposure_steps(F, shot, scene, actors):
    # steps.film expects one triplet per frame, even when two widths are
    # checked. Blender evaluates one shot on its main thread.
    saved = steps.AT
    checks = []
    try:
        for half in exposure_offsets(shot):
            if half > 0:
                steps.AT = (-half, 0., half)
                checks.extend(steps.film(F, shot, scene, actors))
    finally:
        steps.AT = saved
    return checks


def check(F, s, every, log):
    q = dict(BF.Q["draft"]); S, act = BF.load_shot(F, s, q, 1); r = act.r; log["world"] = act.world; bad = []; home = {}; worst = {}
    ways = [np.array(p["anim"]["loc"][:: max(1, len(p["anim"]["loc"]) // 200)]) + [0, 0, .9] for p in act.people]; env = surroundings(act, np.concatenate(ways) if ways else ())
    if s.get("explode") is not None:                             # drawn apart on purpose; but nothing may jump, and no part may go through another one
        L = exposure_steps(F, s, S, act) + apart.check(F, s) + apart.pairs(); bad = [dict(shot=s["id"], frame=k, pair=w, depth=round(float(d), 5), limit=lim, at=at) for w, d, lim, at, k in L if d > lim]
        log.setdefault("coverage", {})[s["id"]] = dict(method="exploded", frames=s["n"], shutter=s["camera"].get("shutter", .5))
        log["shots"][s["id"]] = dict(worst={w: dict(depth=round(float(d), 5), limit=lim, at=at, frame=k) for w, d, lim, at, k in sorted(L, key=lambda x: -x[1] / max(x[2], 1e-9))[:25]}); return bad
    if s["scene"] == "campus":
        for w, k, n, at in unseen.look(F, s, S, act): bad.append(dict(shot=s["id"], frame=k, pair=f"in the picture: {w}", depth=n, limit=0, at=at)); worst.setdefault(f"in the picture: {w}", dict(depth=n, limit=0, at=at, frame=k))
        for w, a, b in unseen.touches(s, r): bad.append(dict(shot=s["id"], frame=0, pair=f"{w}: an old wall, {a} to {b} s", depth=1, limit=0, at=None)); worst[f"{w}: an old wall"] = dict(depth=1, limit=0, at=None, frame=0)
        lighten(act)
    print(s["id"], len(env), "world meshes,", sum(len(m.tri) for m in env), "triangles", flush=True)

    def note(pair, d, lim, where, k):
        w = worst.get(pair)
        if w is None or d > w["depth"]: worst[pair] = dict(depth=round(float(d), 5), limit=lim, at=where, frame=k)
        if d > lim: bad.append(dict(shot=s["id"], frame=k, pair=pair, depth=round(float(d), 5), limit=lim, at=where)); print(f"  {s['id']} {k} FOUND {pair} {d:.5f} (limit {lim}) at {where}", flush=True)

    sink = BF.opt("sink", 0.0)                                   # known answer: press everything that moves this far into the ground
    if sink:
        for o in [*act.bodies.values(), *[p["arm"] for p in act.people]]:
            if not o.parent: o.delta_location = (0, 0, -sink)
        for o in act.loose: o.delta_location = (0, 0, -sink)

    def meshes(k, crowd=True):
        act.goto(S, k); dg = bpy.context.evaluated_depsgraph_get(); R, C, P = [], [], []
        for n, o in act.parts.items(): m = evaluated(o, dg, act.meta[n]["body"], "tread") if act.rubber and o in act.rubber.P else evaluated(o, dg, act.meta[n]["body"], "robot") if o.data.shape_keys else rigid(o, dg, act.meta[n]["body"], "robot"); m and R.append(m)
        lo, hi = np.min([m.lo for m in R], 0) - NEAR, np.max([m.hi for m in R], 0) + NEAR
        for o in act.loose:
            for c in [o, *o.children_recursive]:
                if c.type == "MESH" and not c.hide_render:
                    m = (evaluated if "dented" in c else rigid)(c, dg, o.name, "clutter")
                    if m and (m.lo < hi).all() and (lo < m.hi).all(): C.append(m)
        for i, p in enumerate(act.people):
            if not crowd and np.hypot(*(np.array(p["arm"].evaluated_get(dg).matrix_world.translation) - (lo + hi) / 2)[:2]) > (hi - lo)[:2].max() / 2 - NEAR + REACH: continue
            for o in p["meshes"]:
                if o.name.startswith("M_"): m = evaluated(o, dg, f"person{p.get('i', i)}", "person"); m.ob = o; P.append(m)
        return R, C, P

    def self_sets(p):
        """Vertex sets of a person's mesh (base mesh order is kept by the subdivision for the first n vertices)."""
        ob = next(o for o in p["meshes"] if o.name.startswith("M_")); n = len(ob.data.vertices); g = {v.index: v.name for v in ob.vertex_groups}; arm, trunk, foot = np.zeros(n, bool), np.zeros(n, bool), np.zeros(n, bool); z = np.array([(ob.matrix_world @ v.co).z for v in ob.data.vertices]) * 0
        for v in ob.data.vertices:
            if not v.groups: continue
            b = g[max(v.groups, key=lambda x: x.weight).group]
            arm[v.index] = any(w in b for w in ("Forearm", "Hand", "Finger")); trunk[v.index] = any(w in b for w in ("Pelvis", "Spine", "Thigh")); foot[v.index] = "Foot" in b or "Toe" in b
        co = np.empty(3 * n); ob.data.vertices.foreach_get("co", co); M = np.array(p["rest_world"]); rz = (co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3])[:, 2]
        ob.data.calc_loop_triangles(); t = np.empty(3 * len(ob.data.loop_triangles), np.int32); ob.data.loop_triangles.foreach_get("vertices", t); t = t.reshape(-1, 3)
        return dict(n=n, trunk_tri=t[trunk[t].all(1)], arm=arm, trunk=trunk, sole=foot & (rz < .012))
    for p in act.people:
        p["rest_world"] = p["rest_matrix"]; p["sets"] = self_sets(p)
    if act.parts:                                                # pairs of robot bodies that touch by design
        R, _, _ = meshes(0)
    dt = 1 / F["fps"] * s["speed"]; import layout as L
    ground = lambda p: float(min(L.ground(p[0] + a, p[1] + b) for a, b in ((0, 0), (.004, 0), (-.004, 0), (0, .004), (0, -.004))))      # lowest within 4 mm: risers are checked by the pair test
    still, tyre, skin, gap = {}, [], [], (9.0, "", 0)
    t0 = time.time()
    full_frames = 0
    for k in [int(x) for x in BF.opt("only", "").split(",") if x] or range(min(s["n"], BF.opt("frames", s["n"]))):      # --only 0,58: to look at single frames; frame 0 first, it says what the CAD draws into each other
        forget(env); k % every or trim(); full = k % every == 0; R, C, P = meshes(k, full); near = lambda m: [e for e in env if (e.lo < m.hi).all() and (m.lo < e.hi).all()]
        if s["scene"] == "campus":
            if act.rubber: tyre.append(act.rubber.crown); skin.append(act.rubber.skin); note("pad deeper than calculated", beyond(act) if act.rubber.beyond > 1e-4 else act.rubber.beyond, 1e-4, None, k); note("rubber laid on", act.rubber.laid, LIMIT["laid"], None, k)
            for i, m in enumerate(R + C):
                for e in near(m) if m.kind != "clutter" or not np.array_equal(still.get(m.name), m.v[::50]) else []: d, at = depth(m, e); note(f"{m.name} / {e.name}", d, LIMIT["hull" if m.kind != "clutter" and m.group in ("base", "mast") else "default"], at, k) if d else None      # the body and the mast touch nothing at all
                for o in C[: i - len(R)] if i >= len(R) else C:
                    if o.group != m.group: d, at = depth(m, o); note(f"{m.name} / {o.name}", d, LIMIT["default"], at, k) if d else None
                if m.kind == "clutter": still[m.name] = m.v[::50].copy()
            low = [(m, m.v[i], float(m.v[i, 2] - h)) for m in R for i in np.argpartition(m.v[:, 2], min(6, len(m.v) - 1))[:6] for h in [top(env, *m.v[i])] if h is not None]
            if low:
                m, at, h = min(low, key=lambda x: x[2])
                if h > LIMIT["float"] and act.rubber:
                    rubber = {o.name for n, o in act.parts.items() if act.meta[n]["look"] in RUBBER}
                    found = wheel_support((m for m in R if m.name in rubber), env, L.ground)
                    sample = dict(frame=k, initial=h, part=m.name, at=at.tolist(), supports=found)
                    log.setdefault("wheel_support", {}).setdefault(s["id"], []).append(sample)
                    if found:
                        closest = min(found.values(), key=lambda x: x["gap"])
                        at, h = closest["at"], closest["gap"]
                note("robot floats", max(0.0, h), LIMIT["float"], tuple(np.round(at, 3)), k)
            hull = min((x for x in low if x[0].group in ("base", "mast")), key=lambda x: x[2], default=None)
            if hull and hull[2] < gap[0]: gap = (hull[2], hull[0].name, k)
            for m, at, h in low: h < -5e-4 and note(f"{m.name} below the ground", -h, LIMIT["default"], tuple(np.round(at, 3)), k)
        for a in exposure_offsets(s) if s["scene"] == "campus" else ():   # moving clutter at the guard and actual shutter endpoints
            f = k + a; j = int(np.floor(f)); S.frame_set(j, subframe=f - j); dg = bpy.context.evaluated_depsgraph_get(); M = []
            for o in act.moved:
                for c in [o, *o.children_recursive]:
                    if c.type == "MESH" and not c.hide_render: m = (evaluated if "dented" in c else rigid)(c, dg, o.name, "clutter"); m and M.append(m)
            if not M: break
            b = np.array(act.bodies["base"].evaluated_get(dg).matrix_world.translation); R2 = []
            if any((m.lo - .5 < b).all() and (b < m.hi + .5).all() for m in M): R2 = [m for n, o in act.parts.items() for m in [evaluated(o, dg, act.meta[n]["body"], "robot") if o.data.shape_keys else rigid(o, dg, act.meta[n]["body"], "robot")] if m]
            for m in M:
                for e in near(m) + R2 + [x for x in C if x.group != m.group and x.group not in {y.group for y in M}]: d, at = depth(m, e); note(f"{m.name} / {e.name}", d, LIMIT["default"], at, f) if d else None
        if not full:                                              # nobody within reach: no mesh is made. Somebody is: exactly, in every frame
            for m in P:
                for b in R + C: d, at = depth(m, b) if b.group != m.group else (0, None); note(f"{m.group} / {b.name}", d, LIMIT["default"], at, k) if d else None
            continue
        for i, a in enumerate(R):                                 # moving parts of the robot against each other
            for b in R[:i]:
                if a.group == b.group or (a.lo > b.hi).any() or (b.lo > a.hi).any(): continue
                d, at = depth(a, b); key = (a.name, b.name)
                if d - home.get(key, 0.0) > LIMIT["default"] and not joined(*key): d, at = sure(a, b)
                if k == 0:                                        # the CAD draws threads and flanges into each other (JOINED): what is there at the start is not counted again later, and what is not there is not excused later
                    home[key] = d
                    if d > LIMIT["default"] and not joined(*key): note(f"{a.name} / {b.name}", d, LIMIT["default"], at, k)
                elif key not in home: home[key] = 0.0
                if d > home[key] + 1e-4 and joined(a.name, b.name): log.setdefault("joined", {})[f"{a.name} / {b.name}"] = round(float(d - home[key]), 5)
                elif d > home[key] + 1e-4: note(f"{a.name} / {b.name}", d - home[key], LIMIT["default"], at, k)
        if k == 0 and home: log.setdefault("at_the_start", {})[s["id"]] = {f"{a} / {b}": round(float(d), 5) for (a, b), d in sorted(home.items(), key=lambda x: -x[1]) if d > 1e-4}
        solid = R + C
        for i, m in enumerate(P):
            for b in solid + P[:i]:
                if b.group != m.group: d, at = depth(m, b); note(f"{m.group} / {b.name}", d, LIMIT["default"], at, k) if d else None
            for e in near(m): d, at = depth(m, e); note(f"{m.group} / {e.name}", d, LIMIT["sole"], at, k) if d else None
            q_ = act.people[i]["sets"]; v0 = m.v[:q_["n"]]
            own = Mesh("own", "", v0, q_["trunk_tri"], ""); d, at = within(v0[q_["arm"]], own); note(f"{m.group} arm / own body", d, LIMIT["cloth"], at, k)
            sole = v0[q_["sole"]]; g = L.ground(sole[:, 0], sole[:, 1]) if s["scene"] == "campus" else 0 * sole[:, 0]; h = sole[:, 2] - g
            if s["scene"] == "campus": below = np.array([ground(p) - p[2] for p in sole[np.argsort(h)[:12]]]); note(f"{m.group} sole below the ground", max(0.0, float(below.max())), LIMIT["sole"], tuple(np.round(sole[h.argmin()], 3)), k)
            note(f"{m.group} floats", max(0.0, float(h.min())), LIMIT["float"], tuple(np.round(sole[h.argmin()], 3)), k)
            A = act.people[i]["anim"]; hold = A["hold"][int(np.clip(round(FS.rec_time(F, s, k) * r["hz"]), 0, len(A["hold"]) - 1))]
            S.frame_set(k + 1); dg = bpy.context.evaluated_depsgraph_get(); n2 = evaluated(m.ob, dg, "", "").v[:q_["n"]][q_["sole"]]; g2 = L.ground(n2[:, 0], n2[:, 1]) if s["scene"] == "campus" else 0 * n2[:, 0]
            c = (h < .003) & (n2[:, 2] - g2 < .003)
            if c.any(): sl = np.hypot(*(n2 - sole)[c][:, :2].T) / max(dt, 1e-6); note(f"{m.group} foot slide (m/s)", float(np.median(sl)), LIMIT["slide"], tuple(np.round(sole[c][0], 3)), k)
        full_frames += int(full)
        print(f"  {s['id']} {k}: {len(bad)} violations so far; {int(open('/proc/self/statm').read().split()[1]) * 4096 / 1e9:.2f} GB, {time.time() - t0:.0f} s", flush=True)
    if s["n"] <= BF.opt("frames", s["n"]) and not sink and not BF.opt("only", ""):         # nothing jumps between the frames looked at: every object, at three moments of every exposure
        for w, d, lim, at, k in exposure_steps(F, s, S, act): note(w, d, lim, at, k)
        log.setdefault("coverage", {})[s["id"]] = dict(method="meshes", frames=full_frames, shutter=s["camera"].get("shutter", .5))
    if gap[1]: print(f"  the body comes down to {1e3 * gap[0]:.0f} mm above the ground ({gap[1]}, frame {gap[2]})")
    if tyre: print(f"  pads folded by {1e3 * min(tyre):.1f} to {1e3 * max(tyre):.1f} mm (out/pad_on_edge.json; on flat ground 2.3 mm at rest)")
    if skin: print(f"  under the rib of the side pads the printed shell gives by up to {1e3 * max(skin):.1f} mm (calculated)")
    log["shots"][s["id"]] = dict(tyre_mm=[round(1e3 * f(tyre), 2) for f in (min, max)] if tyre else None, shoulder_skin_mm=round(1e3 * max(skin, default=0), 2), body_above_ground_mm=round(1e3 * gap[0], 1), body_lowest=gap[1:], displaced=displaced(), worst=dict(sorted(worst.items(), key=lambda x: -x[1]["depth"] / max(x[1]["limit"], 1e-9))[:25])); return bad


def amend(s, new, log):
    """verify.py <shot> --only 0,58 --every 1 --amend: a whole run found something in these frames only, and a measure of this file has been corrected since. The same frames looked at again take the place of what that run says about
    them, all else of it stays. Refused when anything the picture is made of has changed, or when that run found something in other frames too."""
    f = os.path.join(FS.OUT, "verified.json"); V = json.load(open(f)); v = V[s["id"]]; old = json.load(open(os.path.join(FS.OUT, f"verify_{s['id']}.json"))); had = [x for x in old["violations"] if x["shot"] == s["id"]]; k = [int(x) for x in BF.opt("only", "").split(",")]
    now = {a: b for a, b in FS.inputs(s).items() if a != "world"}; odd = [a for a in now if now[a] != v["made_of"].get(a)]; left = [x for x in had if x["frame"] not in k]
    if odd or old["world"] != log["world"] or v.get("world") != log["world"] or len(had) != v["violations"] or v["every"] != 1 or left: sys.exit(f"not amended: changed since that run: {odd}; violations in other frames: {left[:3]}; worlds {old['world']}, {v.get('world')}, {log['world']}")
    v["violations"] = len(new); v["again"] = dict(frames=k, before=had, now=new); json.dump(V, open(f, "w"), indent=1, default=float); print(f"{s['id']}: {len(had)} violations of the whole run, frames {k} looked at again: {len(new)}")


def main():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]; ids = a[0] if a and not a[0].startswith("--") else "all"; F = FS.film(); log = dict(shots={}); bad = []
    diagnostic = any(flag in sys.argv for flag in ("--sink", "--frames", "--only"))
    if "--amend" in sys.argv and ("--sink" in sys.argv or "--frames" in sys.argv or
                                  not BF.opt("only", "") or BF.opt("every", 6) != 1):
        sys.exit("amend requires --only and --every 1, with no displacement or frame cap")
    if (n := touch.test() + test()): sys.exit(f"{n} known answers are wrong: nothing is checked with a check that does not see them (touch.test)")
    p = BF.opt("json", os.path.join(FS.OUT, "verify.json")); os.path.exists(p) and os.remove(p); FS.known(ids.split(",") if ids != "all" else [s["id"] for s in F["shots"]], [s["id"] for s in F["shots"]])      # the result of the last run is not the result of this one
    mine = [s for s in F["shots"] if ids == "all" or s["id"] in ids.split(",")]; R = sys.modules.get("robot_shots") or (sys.modules["__main__"] if "robot_shots" in getattr(sys.modules["__main__"], "__file__", "") else None)
    if any("show" in s for s in mine) and not R: sys.stdout.flush(); os.execv(sys.executable, [sys.executable, os.path.join(FS.HERE, "robot_shots.py"), "--", "verify", *a])      # the section about the robot has actors of its own
    for s in mine:
        log["world"] = None
        if {"layout", "build"} & set(s.get("show", ())):
            b = R.proof(s)
            log.setdefault("coverage", {})[s["id"]] = dict(method="pairs", frames=s["n"])
        else:
            b = check(F, s, BF.opt("every", 6), log)
        bad += b
        if "--amend" in sys.argv: amend(s, b, log)
        if diagnostic: continue
        f = os.path.join(FS.OUT, "verified.json")
        V = {}
        if os.path.exists(f):
            with open(f) as stream:
                V = json.load(stream)
        V[s["id"]] = dict(violations=len(b), steps=True, every=BF.opt("every", 6), world=log["world"],
                          coverage=log["coverage"][s["id"]], unseen=unseen.key(s) if s["scene"] == "campus" else None,
                          made_of={k: v for k, v in FS.inputs(s).items() if k != "world"})
        with open(f, "w") as stream:
            json.dump(V, stream, indent=1)
    log["violations"] = bad
    with open(p, "w") as stream:
        json.dump(log, stream, indent=1, default=float)
    for n, w in log["shots"].items():
        print(n)
        for k, v in list(w["worst"].items())[:12]: print(f"   {'FAIL' if v['depth'] > v['limit'] else 'ok  '} {k:48s} {v['depth']:.4f}  (limit {v['limit']})  frame {v['frame']}  at {v['at']}")
    for k, v in log.get("joined", {}).items(): print(f"   not counted: {k} {v:.4f} (see JOINED)")
    if diagnostic and not bad: sys.exit(f"0 violations in diagnostic run only; written {p}")
    print(f"{len(bad)} violations; written {p}"); sys.exit(1 if bad else 0)


if __name__ == "__main__":
    FS.checked(main)
