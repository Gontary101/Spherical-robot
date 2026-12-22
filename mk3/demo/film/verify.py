"""
Is the picture physically possible? Takes the very meshes Cycles renders (robot parts, people, clutter, environment; modifiers and
motion evaluated) at every Nth film frame and measures penetration, foot slide, sinking and floating. Exit code 1 if anything fails.

    $BPY verify.py -- [shot,shot|all] [--every 6] [--json out/verify.json]
    $BPY verify.py -- <shot> --sink .02 --json /tmp/x.json          known-answer test: robot and people 20 mm too low must be reported

Depth of a pair: triangles of both meshes that cross (BVH overlap) give the candidates; the depth is the largest distance of a
vertex of one mesh behind the surface of the other. Limits (m) are in LIMIT. Pairs that touch by design in the stowed pose (press
fits, bearings, threads) count only what comes on top of that.
"""
import json
import os
import sys

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import blender_film as BF  # noqa: E402
import filmspec as FS  # noqa: E402

BF.MERGE = False                                                  # every single part
LIMIT = dict(default=.002, tread=.004, sole=.005, cloth=.012, slide=.04, float=.008)
#            any pair      tread / tip tyre in the ground: the CAD tread is drawn undeformed: 2 mm compression (spec.R) + 2 mm; shoe sole; forearm or hand in the own clothes; m/s; m


# drawn as one part although one half of it turns: (part, part, why). Listed in the report, not counted
JOINED = [("fasteners_wheel_", "drive_", "screws in the actuator's output flange; the CAD draws flange and stator as one body"), ("shaft_", "drive_", "same flange")]


def joined(a, b):
    return any((a.startswith(p) and b.startswith(q)) or (b.startswith(p) and a.startswith(q)) for p, q, _ in JOINED)


class Mesh:
    def __init__(self, name, group, v, tri, kind):
        u, i = np.unique(tri, return_inverse=True) if kind == "world" else (None, None)
        if u is not None: v, tri = v[u], i.reshape(-1, 3).astype(np.int32)
        self.name, self.group, self.v, self.tri, self.kind = name, group, v, tri, kind; self.lo, self.hi = v.min(0), v.max(0); self._t = None

    @property
    def tree(self):
        if self._t is None: self._t = BVHTree.FromPolygons(self.v.tolist(), self.tri.tolist(), all_triangles=True)
        return self._t


def evaluated(o, dg, group, kind, M=None):
    e = o.evaluated_get(dg); me = e.to_mesh(); me.calc_loop_triangles(); n = len(me.vertices)
    if not n or not len(me.loop_triangles): e.to_mesh_clear(); return None
    v = np.empty(3 * n, np.float32); me.vertices.foreach_get("co", v); t = np.empty(3 * len(me.loop_triangles), np.int32); me.loop_triangles.foreach_get("vertices", t)
    e.to_mesh_clear(); M = np.array(M if M is not None else e.matrix_world); v = v.reshape(-1, 3).astype(float) @ M[:3, :3].T + M[:3, 3]
    return Mesh(o.name, group, v, t.reshape(-1, 3), kind)


def depth(a, b):
    """Largest penetration of two meshes and where."""
    if (a.lo > b.hi).any() or (b.lo > a.hi).any(): return 0.0, None
    ov = a.tree.overlap(b.tree)
    if not ov: return 0.0, None
    best = (0.0, None)
    for m, o, col in ((a, b, 0), (b, a, 1)):
        front = np.unique(m.tri[np.unique([p[col] for p in ov])]); seen = np.zeros(len(m.v), bool)
        for _ in range(12):                                       # from the crossing line inwards, as long as points lie inside
            ring = np.unique(m.tri[np.isin(m.tri, front).any(1)]); front = ring[~seen[ring]]; seen[front] = True; inside = []
            for i in front[:4000]:
                p = m.v[i]
                if (p < o.lo).any() or (p > o.hi).any(): continue
                loc, nor, _i, d = o.tree.find_nearest(Vector(p))
                if loc is None or d > .25 or (Vector(p) - loc).dot(nor) >= 0: continue
                hits, q = 0, Vector(p); r = Vector((.31, .17, .935)).normalized()      # behind the nearest face, and also by the parity of a ray
                for _j in range(12):
                    h = o.tree.ray_cast(q, r)
                    if h[0] is None: break
                    hits += 1; q = h[0] + r * 1e-5
                if hits % 2:
                    inside.append(i)
                    if d > best[0]: best = (d, tuple(round(float(x), 3) for x in p))
            front = np.array(inside, int)
            if not len(front): break
    return best


def behind(pts, o):
    """Largest distance of points behind an open surface."""
    best = (0.0, None)
    for p in pts[((pts > o.lo - .01) & (pts < o.hi + .01)).all(1)]:
        loc, nor, i, d = o.tree.find_nearest(Vector(p), .15)
        if loc is not None and d > best[0] and (Vector(p) - loc).dot(nor) < -.7 * d: best = (d, tuple(round(float(x), 3) for x in p))
    return best


def check(F, s, every, log):
    q = dict(BF.Q["draft"]); S, act = BF.load_shot(F, s, q, 1); r = act.r; bad = []; home = {}; worst = {}
    dyn = set(act.dynamic); dg = bpy.context.evaluated_depsgraph_get(); path = [np.array(FS.pose(r["B"]["base"], r["hz"], t)[0]) for t in act.t]
    for p in act.people: path += list(p["anim"]["loc"][:: max(1, len(p["anim"]["loc"]) // 200)] + [0, 0, .9])
    path = np.array(path); env = []
    for inst in dg.object_instances:                             # static world within reach of the actors
        o = inst.object
        if o.type != "MESH" or o.original in dyn or (inst.is_instance and inst.parent and inst.parent.original in dyn) or o.original.hide_render: continue
        M = np.array(inst.matrix_world); bb = np.array([c[:] for c in o.bound_box]) @ M[:3, :3].T + M[:3, 3]; lo, hi = bb.min(0) - 1.2, bb.max(0) + 1.2
        if not ((path > lo) & (path < hi)).all(1).any() or any(w in o.name.lower() for w in ("leaf", "leaves", "grass", "foliage")): continue
        m = evaluated(o, dg, "world", "world", M)
        if m:
            c = m.v[m.tri]; near_ = ((c.max(1) > path.min(0) - 1.5) & (c.min(1) < path.max(0) + 1.5)).all(1)
            if near_.any(): env.append(Mesh(m.name, "world", m.v, m.tri[near_], "world"))
    print(s["id"], len(env), "world meshes,", sum(len(m.tri) for m in env), "triangles", flush=True)

    def note(pair, d, lim, where, k):
        w = worst.get(pair)
        if w is None or d > w["depth"]: worst[pair] = dict(depth=round(float(d), 5), limit=lim, at=where, frame=k)
        if d > lim: bad.append(dict(shot=s["id"], frame=k, pair=pair, depth=round(float(d), 5), limit=lim, at=where))

    sink = BF.opt("sink", 0.0)                                   # known answer: press everything that moves this far into the ground
    if sink:
        for o in [*act.bodies.values(), *[p["arm"] for p in act.people]]:
            if not o.parent: o.delta_location = (0, 0, -sink)

    def meshes(k):
        S.frame_set(int(k), subframe=k - int(k)); dg = bpy.context.evaluated_depsgraph_get(); R, C, P = [], [], []
        for n, o in act.parts.items(): m = evaluated(o, dg, act.meta[n]["body"], "tread" if act.meta[n]["look"] in ("rubber", "tyre", "tpu") else "robot"); m and R.append(m)
        for o in act.moved:
            for c in [o, *o.children_recursive]:
                if c.type == "MESH": m = evaluated(c, dg, o.name, "clutter"); m and C.append(m)
        for i, p in enumerate(act.people):
            for o in p["meshes"]:
                if o.name.startswith("M_"): m = evaluated(o, dg, f"person{i}", "person"); m.ob = o; P.append(m)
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
    for k in range(0, s["n"], every):
        R, C, P = meshes(k); near = lambda m: [e for e in env if (e.lo < m.hi).all() and (m.lo < e.hi).all()]
        if s["scene"] == "campus":
            for m in R:
                for e in near(m): d, at = depth(m, e); note(f"{m.name} / {e.name}", d, LIMIT["tread" if m.kind == "tread" else "default"], at, k) if d else None
            low = [(m, m.v[i], float(m.v[i, 2] - ground(m.v[i]))) for m in R for i in np.argsort(m.v[:, 2])[:6]]
            if low: m, at, h = min(low, key=lambda x: x[2]); note("robot floats", max(0.0, h), LIMIT["float"], tuple(np.round(at, 3)), k)
            for m, at, h in low: h < -5e-4 and note(f"{m.name} below the ground", -h, LIMIT["tread" if m.kind == "tread" else "default"], tuple(np.round(at, 3)), k)
            for m in C:
                for e in near(m): d, at = depth(m, e); note(f"{m.name} / {e.name}", d, LIMIT["default"], at, k) if d else None
        for i, a in enumerate(R):                                 # moving parts of the robot against each other
            for b in R[:i]:
                if a.group == b.group or (a.lo > b.hi).any() or (b.lo > a.hi).any(): continue
                d, at = depth(a, b); key = (a.name, b.name)
                if key not in home: home[key] = d
                if d > home[key] + 1e-4 and joined(a.name, b.name): log.setdefault("joined", {})[f"{a.name} / {b.name}"] = round(float(d - home[key]), 5)
                elif d > home[key] + 1e-4: note(f"{a.name} / {b.name}", d - home[key], LIMIT["default"], at, k)
        solid = R + C
        for i, m in enumerate(P):
            for b in solid + P[:i]:
                if b.group != m.group: d, at = depth(m, b); note(f"{m.group} / {b.name}", d, LIMIT["default"], at, k) if d else None
            for e in near(m): d, at = depth(m, e); note(f"{m.group} / {e.name}", d, LIMIT["sole"], at, k) if d else None
            q_ = act.people[i]["sets"]; v0 = m.v[:q_["n"]]
            own = Mesh("own", "", v0, q_["trunk_tri"], ""); d, at = behind(v0[q_["arm"]], own); note(f"{m.group} arm / own body", d, LIMIT["cloth"], at, k)
            sole = v0[q_["sole"]]; g = L.ground(sole[:, 0], sole[:, 1]) if s["scene"] == "campus" else 0 * sole[:, 0]; h = sole[:, 2] - g
            if s["scene"] == "campus": below = np.array([ground(p) - p[2] for p in sole[np.argsort(h)[:12]]]); note(f"{m.group} sole below the ground", max(0.0, float(below.max())), LIMIT["sole"], tuple(np.round(sole[h.argmin()], 3)), k)
            note(f"{m.group} floats", max(0.0, float(h.min())), LIMIT["float"], tuple(np.round(sole[h.argmin()], 3)), k)
            A = act.people[i]["anim"]; hold = A["hold"][int(np.clip(round(FS.rec_time(F, s, k) * r["hz"]), 0, len(A["hold"]) - 1))]
            S.frame_set(k + 1); dg = bpy.context.evaluated_depsgraph_get(); n2 = evaluated(m.ob, dg, "", "").v[:q_["n"]][q_["sole"]]; g2 = L.ground(n2[:, 0], n2[:, 1]) if s["scene"] == "campus" else 0 * n2[:, 0]
            c = (h < .003) & (n2[:, 2] - g2 < .003)
            if c.any(): sl = np.hypot(*(n2 - sole)[c][:, :2].T) / max(dt, 1e-6); note(f"{m.group} foot slide (m/s)", float(np.median(sl)), LIMIT["slide"], tuple(np.round(sole[c][0], 3)), k)
        print(f"  {s['id']} {k}: {len(bad)} violations so far", flush=True)
    log["shots"][s["id"]] = dict(worst=dict(sorted(worst.items(), key=lambda x: -x[1]["depth"] / x[1]["limit"])[:25])); return bad


def main():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]; ids = a[0] if a and not a[0].startswith("--") else "all"; F = FS.film(); log = dict(shots={}); bad = []
    for s in F["shots"]:
        if ids == "all" or s["id"] in ids.split(","): bad += check(F, s, BF.opt("every", 6), log)
    log["violations"] = bad; p = BF.opt("json", os.path.join(FS.OUT, "verify.json")); json.dump(log, open(p, "w"), indent=1, default=float)
    for n, w in log["shots"].items():
        print(n)
        for k, v in list(w["worst"].items())[:12]: print(f"   {'FAIL' if v['depth'] > v['limit'] else 'ok  '} {k:48s} {v['depth']:.4f}  (limit {v['limit']})  frame {v['frame']}  at {v['at']}")
    for k, v in log.get("joined", {}).items(): print(f"   not counted: {k} {v:.4f} (see JOINED)")
    print(f"{len(bad)} violations; written {p}"); sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
