"""
Contact between the meshes that are rendered: penetration depth, and the flattening of rubber that carries load.

The simulation compresses a tyre by its load (sim/model.py, tyre law 2: 2.3 mm at rest on flat ground, 3.3 mm on an edge, up to 6 mm); the wheel then stands that much lower
and the undeformed CAD tread would reach into the ground. Rubber() bends the pads in every frame as the finite elements say (Pad) and lays
what is left onto the visible surface, so that the picture shows the contact of the recording. verify.py measures the very same meshes.
"""
import gc
import json
import math
import os

import bmesh
import bpy
import numpy as np
from mathutils import Quaternion, Vector
from mathutils.bvhtree import BVHTree

RUBBER = ("rubber", "tyre", "tpu")
PAD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "out", "pad_on_edge.json")
LOOSE_LEAVES = ("leaf", "leaves", "grass", "foliage")             # soft: the wheels press them flat


class Mesh:
    clock = 0                                                     # counts the frames looked at: forget() drops the trees that nobody has asked for some time

    def __init__(self, name, group, v, tri, kind):
        u, i = np.unique(tri, return_inverse=True) if kind == "world" else (None, None)
        if u is not None: v, tri = v[u], i.reshape(-1, 3).astype(np.int32)
        self.name, self.group, self.v, self.tri, self.kind = name, group, v, tri, kind; self.lo, self.hi = v.min(0), v.max(0); self._t = None

    @property
    def tree(self):
        if self._t is None:
            # Temporaries contain only lists and numbers. No cycle can be formed.
            active = gc.isenabled()
            if active: gc.disable()
            try: self._t = BVHTree.FromPolygons(self.v.tolist(), self.tri.tolist(), all_triangles=True)
            finally:
                if active: gc.enable()
        self.used = Mesh.clock; return self._t


def separate(m, e):
    """Can every triangle of the static world be proven disjoint from m's box?
    This answers ONLY the surface question. Containment still uses the original
    ray and nearest-point tests. An uncertain pair always takes the full test.
    """
    # Large meshes are better served by the full BVH. Bound peak temporary memory.
    if e.kind != "world" or len(e.tri) > 150000: return False
    e._box_clock = Mesh.clock
    if not hasattr(e, "_boxes"):
        v = e.v[e.tri]
        # Bound both original doubles and the single precision used by Blender.
        lo, hi = v.min(1), v.max(1)
        e._boxes = np.minimum(lo, lo.astype(np.float32)).T.copy(), np.maximum(hi, hi.astype(np.float32)).T.copy()
    lo, hi = e._boxes
    # Extra outward guard. Strictly disjoint only. Retain all unordered comparisons.
    a = np.minimum(m.lo, m.lo.astype(np.float32)) - 1e-4
    b = np.maximum(m.hi, m.hi.astype(np.float32)) + 1e-4
    return bool(((lo[0] > b[0]) | (hi[0] < a[0]) | (lo[1] > b[1]) | (hi[1] < a[1]) |
                 (lo[2] > b[2]) | (hi[2] < a[2])).all())


def forget(env, after=12):
    """The next frame. The world's trees along a long way are gigabytes together; those behind the robot are thrown away (and built again if somebody comes back)."""
    Mesh.clock += 1
    for e in env:
        if e._t is not None and Mesh.clock - e.used > after: e._t = None
        if hasattr(e, "_boxes") and Mesh.clock - e._box_clock > after: del e._boxes


def evaluated(o, dg, group, kind, M=None):
    e = o.evaluated_get(dg); me = e.to_mesh(); me.calc_loop_triangles(); n = len(me.vertices)
    if not n or not len(me.loop_triangles): e.to_mesh_clear(); return None
    v = np.empty(3 * n, np.float32); me.vertices.foreach_get("co", v); t = np.empty(3 * len(me.loop_triangles), np.int32); me.loop_triangles.foreach_get("vertices", t)
    e.to_mesh_clear(); M = np.array(M if M is not None else e.matrix_world); v = v.reshape(-1, 3).astype(float) @ M[:3, :3].T + M[:3, 3]
    return Mesh(o.name, group, v, t.reshape(-1, 3), kind)


RAY, ROUND = Vector((.31, .17, .935)).normalized(), [(math.cos(w), math.sin(w)) for w in np.linspace(0, 2 * math.pi, 16, endpoint=False)]


def inside_of(o, p):
    """Is the point in the body? By the parity of a ray."""
    hits, q = 0, Vector(p)
    for _ in range(12):
        h = o.tree.ray_cast(q, RAY)
        if h[0] is None: break
        hits += 1; q = h[0] + RAY * 1e-5
    return hits % 2 == 1


def pierced(m, o, i, j):
    """Edges of m that go in at one side of o and come out at another, with no corner inside: triangles m.tri[i] and o.tri[j] cross. Between the two places the edge lies as deep in o as the nearest surface is far; where
    it goes straight through a wall thinner than 2.4 mm that says nothing, there it counts how far the edge would have to move to be free: back out along its own direction, or sideways to the end of the wall."""
    n = np.cross(o.v[o.tri[:, 1]][j] - (q0 := o.v[o.tri[:, 0]][j]), o.v[o.tri[:, 2]][j] - q0); l = np.linalg.norm(n, axis=1); k = l > 1e-14; i, j, q0, n = i[k], j[k], q0[k], n[k] / l[k, None]; Q = o.v[o.tri[j]]; E, X, N = [], [], []
    for u, v in ((0, 1), (1, 2), (2, 0)):
        e = np.sort(m.tri[i][:, [u, v]], 1); a, b = m.v[e[:, 0]], m.v[e[:, 1]]; d0, d1 = ((a - q0) * n).sum(1), ((b - q0) * n).sum(1); k = d0 * d1 < 0
        if not k.any(): continue
        t = d0[k] / (d0[k] - d1[k]); x = a[k] + t[:, None] * (b[k] - a[k]); w = np.all([(np.cross(Q[k][:, (h + 1) % 3] - Q[k][:, h], x - Q[k][:, h]) * n[k]).sum(1) > -1e-10 for h in range(3)], 0)
        E.append(e[k][w]); X.append(t[w]); N.append(n[k][w])
    best = (0.0, None)
    if not E or not len(e := np.vstack(E)): return best
    t, n = np.concatenate(X), np.vstack(N); s = np.lexsort((t, e[:, 1], e[:, 0])); e, t, n = e[s], t[s], n[s]
    for h in np.flatnonzero((e[1:] == e[:-1]).all(1)):
        a, b = m.v[e[h, 0]], m.v[e[h, 1]]; L = np.linalg.norm(b - a)
        if (t[h + 1] - t[h]) * L < 1e-5: continue                  # one crossing, seen by two triangles that share a side
        mid = a + (t[h] + t[h + 1]) / 2 * (b - a)
        if not inside_of(o, mid): continue                        # out of one part of o and into the next
        d = max(o.tree.find_nearest(Vector(a + (t[h] + f * (t[h + 1] - t[h])) * (b - a)))[3] for f in (.25, .5, .75)); wall = abs(float((b - a) @ n[h])) * (t[h + 1] - t[h])
        if wall < .0024 and float(n[h] @ n[h + 1]) < -.5:
            free = min(t[h], 1 - t[h + 1]) * L; x = np.cross(n[h], (1, 0, 0) if abs(n[h][0]) < .7 else (0, 1, 0)); x /= np.linalg.norm(x); y = np.cross(n[h], x)
            lo = 0.0
            for r in (.0003, .0006, .0012, .0025, .005, .01, .02, .04):
                if all(inside_of(o, mid + min(r, free) * (c * x + s_ * y)) for c, s_ in ROUND):
                    if (lo := min(r, free)) == free: break
                    continue
                hi = min(r, free)
                for _ in range(4): lo, hi = ((lo + hi) / 2, hi) if all(inside_of(o, mid + (lo + hi) / 2 * (c * x + s_ * y)) for c, s_ in ROUND) else (lo, (lo + hi) / 2)
                free = hi; break
            d = max(d, free)
        if d > best[0]: best = (d, tuple(round(float(x), 3) for x in mid))
    return best


def depth(a, b):
    """Largest penetration of two meshes and where: corners of one inside the other, edges of one through the other, one wholly inside the other."""
    if (a.lo > b.hi).any() or (b.lo > a.hi).any(): return 0.0, None
    ov = [] if separate(a, b) else a.tree.overlap(b.tree)
    if not ov:
        for m, o in ((a, b), (b, a)):
            if (m.lo > o.lo).all() and (m.hi < o.hi).all() and inside_of(o, p := m.v[m.tri[0]].mean(0)) and (h := o.tree.find_nearest(Vector(p)))[0] is not None and (Vector(p) - h[0]).dot(h[1]) < 0: return max(h[3], .001 * (h[3] > 1e-4)), tuple(round(float(x), 3) for x in p)
        return 0.0, None
    ij = np.array(ov); best = max((pierced(a, b, ij[:, 0], ij[:, 1]), pierced(b, a, ij[:, 1], ij[:, 0])), key=lambda x: x[0])
    for m, o, col in ((a, b, 0), (b, a, 1)):
        front = np.unique(m.tri[np.unique([p[col] for p in ov])]); seen = np.zeros(len(m.v), bool)
        for _ in range(12):                                       # from the crossing line inwards, as long as points lie inside
            member = np.zeros(len(m.v), bool); member[front] = True
            ring = np.unique(m.tri[member[m.tri].any(1)]); front = ring[~seen[ring]]; seen[front] = True; inside = []
            for i in front[:4000]:
                p = m.v[i]
                if (p < o.lo).any() or (p > o.hi).any(): continue
                loc, nor, _i, d = o.tree.find_nearest(Vector(p))
                if loc is None or d > .25 or (Vector(p) - loc).dot(nor) >= 0: continue
                if inside_of(o, p):                               # behind the nearest face, and also by the parity of a ray
                    inside.append(i)
                    if d > best[0]: best = (d, tuple(round(float(x), 3) for x in p))
            front = np.array(inside, int)
            if not len(front): break
    return best


def test():
    """Known answers for depth(), asked by verify.py before each run: how many are wrong."""
    import pierce
    def M(name, tri, at=(0, 0, 0)): v, i = np.unique((tri + np.array(at)).reshape(-1, 3), axis=0, return_inverse=True); return Mesh(name, name, v, i.reshape(-1, 3).astype(np.int32), "robot")
    box, win, rod = pierce.box, pierce.window(.002, .04, .012), pierce.rod(.003, -.03, .03); wrong = 0
    for name, a, b, lo, hi in (                                    # by hand: the least way that frees them, mm
        ("3 mm lead through the web of a window in a 2 mm sheet", M("lead", rod, (0, 0, .013)), M("sheet", win), 3, 30),
        ("the lead in the open window", M("lead", rod), M("sheet", win), 0, 0),
        ("two 0.5 mm sheets crossed, edge on, 10 mm deep", M("a", box((0, -.02, -.02), (.0005, .02, .02))), M("b", box((-.02, -.0002, .01), (.02, .0003, .061))), 5, 12),
        ("a 10 mm beam through a 100 mm box", M("beam", box((-.2, -.005, -.005), (.2, .005, .005))), M("box", box((-.05,) * 3, (.05,) * 3)), 40, 55),
        ("a 5 mm cube wholly inside a box", M("cube", box((-.0025,) * 3, (.0025,) * 3)), M("box", box((-.05,) * 3, (.05,) * 3)), 40, 55),
        ("a corner 3 mm in a floor", M("cube", box((0, 0, -.003), (.05, .05, .05))), M("floor", box((-1, -1, -.2), (1, 1, 0))), 2.9, 3.1),
        ("a long edge lies 0.5 mm deep across a bar of 100 mm", M("bar", pierce.rod(.1, -.2, .2, n=200)), M("beam", box((-.02, -.5, .0495), (.02, .5, .08))), .3, .6),
        ("a cube stands on a floor", M("cube", box((0, 0, 0), (.05, .05, .05))), M("floor", box((-1, -1, -.2), (1, 1, 0))), 0, .001)):
        d = 1e3 * max(depth(a, b)[0], depth(b, a)[0]); ok = lo <= d <= hi; wrong += not ok; print(f"{'ok   ' if ok else 'WRONG'} {name}: {d:.2f} mm, has to be {lo} to {hi}")
    return wrong


def behind(pts, o):
    """Largest distance of points behind an open surface."""
    best = (0.0, None)
    for p in pts[((pts > o.lo - .01) & (pts < o.hi + .01)).all(1)]:
        loc, nor, i, d = o.tree.find_nearest(Vector(p), .15)
        if loc is not None and d > best[0] and (Vector(p) - loc).dot(nor) < -.7 * d: best = (d, tuple(round(float(x), 3) for x in p))
    return best


_rest = {}


def rigid(o, dg, group, kind):
    """Like evaluated(), for things that never change shape: only the pose is read again."""
    if o not in _rest: _rest[o] = evaluated(o, dg, group, kind, np.eye(4))
    m = _rest[o]
    if m is None: return None
    M = np.array(o.evaluated_get(dg).matrix_world); return Mesh(m.name, group, m.v @ M[:3, :3].T + M[:3, 3], m.tri, kind)


def surroundings(act, extra=(), reach=1.5):
    """Visible meshes of the fixed world that the actors can come close to; path: where the robot goes, extra: other points."""
    import filmspec as FS
    dg = bpy.context.evaluated_depsgraph_get(); dyn = set(act.dynamic) | {c for o in act.loose for c in [o, *o.children_recursive]}; path = np.array([np.array(FS.pose(act.r["B"]["base"], act.r["hz"], t)[0]) for t in act.t] + [np.array(p) for p in extra]); env = []
    for inst in dg.object_instances:
        o = inst.object
        if o.type != "MESH" or o.original in dyn or (inst.is_instance and inst.parent and inst.parent.original in dyn) or o.original.hide_render: continue
        M = np.array(inst.matrix_world); bb = np.array([c[:] for c in o.bound_box]) @ M[:3, :3].T + M[:3, 3]; lo, hi = bb.min(0) - reach, bb.max(0) + reach
        if not ((path > lo) & (path < hi)).all(1).any() or any(w in o.name.lower() for w in LOOSE_LEAVES): continue
        m = evaluated(o, dg, "world", "world", M)
        if m:
            c = m.v[m.tri]; near = ((c.max(1) > path.min(0) - reach) & (c.min(1) < path.max(0) + reach)).all(1)
            if near.any(): env.append(Mesh(m.name, "world", m.v, m.tri[near], "world"))
    return env


def refine(me, side, y=(0, 9)):
    """Split the triangles of a mesh that are long around the axle or towards it, so that it can bend (y: only where |y| is in this range)."""
    bm = bmesh.new(); bm.from_mesh(me)
    for _ in range(8):
        E = [e for e in bm.edges if math.hypot(*[(e.verts[0].co - e.verts[1].co)[i] for i in (0, 2)]) > side and all(y[0] < abs(v.co.y) < y[1] for v in e.verts)]
        if not E: break
        bmesh.ops.subdivide_edges(bm, edges=E, cuts=1, use_grid_fill=False); bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 3])
    bm.to_mesh(me); bm.free(); me.update()


def top(env, x, y, z, up=.03, down=.25):
    """Height of the visible surface under or just above a point (None: nothing there)."""
    best = None
    for e in env:
        if e.lo[0] <= x <= e.hi[0] and e.lo[1] <= y <= e.hi[1]:
            h = e.tree.ray_cast(Vector((x, y, z + up)), Vector((0, 0, -1)), up + down)
            if h[0] is not None and (best is None or h[0].z > best): best = h[0].z
    return best


def _spec(name, default=None):
    """A radius of spec.py in metres."""
    import sys
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
    import spec
    return (getattr(spec, name) / 1000) if hasattr(spec, name) or default is None else default


class Pad:
    """How a pad gives way (out/pad_on_edge.json, finite elements): the movement of its surface round an edge that has moved in by d, or round the
    middle of its contact with flat ground. Every place where the visible world lies inside the free outline of the wheel is a contact; whether
    it is an edge or flat shows in how the depth changes to both sides of it. The pad takes the envelope of all of them."""
    SEAT, FREE = _spec("SEAT", .275), _spec("R_FREE")              # m: the pad is fixed at the seat, its tread is at the free radius
    STEP, REACH, OPEN = math.radians(.5), math.radians(80), .03   # the world is followed this far outside the outline
    a = np.arange(-round(REACH / STEP), round(REACH / STEP) + 1) * STEP

    def __init__(self, J): self.edge, self.flat = self.table(J["shapes"]), self.table(J["flat"]); self.last = float(self.edge[0][-1])

    def table(self, S):
        """-> depths (m), movement along and inwards at every STEP (m), give of what lies under the rubber (m)"""
        D = sorted(S, key=float); half = max(np.abs(np.array(S[d]["tread"])[:, 0]).max() for d in D); n = int(math.radians(half + 5) / self.STEP + .5); x = np.degrees(np.arange(-n, n + 1) * self.STEP); T = [np.zeros((len(x), 2))]
        for d in D:
            q = np.array(S[d]["tread"]); f = np.stack([np.interp(x, q[:, 0], q[:, i]) for i in (1, 2)], 1); f = np.stack([f[:, 0] - f[::-1, 0], f[:, 1] + f[::-1, 1]], 1) / 2; T.append(f * np.clip((half + 5 - np.abs(x)) / 5, 0, 1)[:, None] / 1000)      # the mean of both sides, fading out within 5 deg beyond the end of the calculation
        return np.r_[0, [float(d) / 1000 for d in D]], np.array(T), np.r_[0, [S[d]["under"] / 1000 for d in D]]

    def under(self, depth): return np.interp(depth, self.edge[0], self.edge[2])

    def shape(self, need):
        """need: how deep the world reaches into the free outline at the angles self.a (m, negative: not at all) -> movement of the surface there: along, inwards."""
        n = len(self.a); out = np.zeros((n, 2)); w = np.zeros(n) + 1e-12; j = 8
        for i in np.flatnonzero(need > 1e-5):
            bend = 2 * need[i] - need[max(i - j, 0)] - need[min(i + j, n - 1)]; flat = 2 * self.FREE * (1 / math.cos(j * self.STEP) - 1) * (1 + 2 * math.tan(self.a[i]) ** 2); phi = float(np.clip(1 - (bend - flat - .0005) / .004, 0, 1)); f = 0      # a plane under a circle bends away by `flat`; an edge falls off far more
            for (D, T, _), part in ((self.edge, 1 - phi), (self.flat, phi)):
                if part <= 0: continue
                m = T.shape[1] // 2; q = int(np.clip(np.searchsorted(D, need[i]) - 1, 0, len(D) - 2)); g = T[q] + (need[i] - D[q]) / (D[q + 1] - D[q]) * (T[q + 1] - T[q]); g = g * need[i] / max(g[m, 1], 1e-9)
                h = np.zeros((97, 2)); c = len(h) // 2; h[c - m:c + m + 1] = g; f = f + part * h
            k = np.arange(-c, c + 1) + i; ok = (k >= 0) & (k < n); k, f = k[ok], f[ok]; g = np.maximum(f[:, 1], 0) ** 8 * 1e18
            out[k, 0] += g * f[:, 0]; w[k] += g; out[k, 1] = np.maximum(out[k, 1], f[:, 1])
        out[:, 0] /= w; return out


def sweep(act, names=("lit_grit",), HALF=.145, LONG=.075, EDGE=.004):
    """Grains of sand (2 mm, one mesh) that a wheel rolls over in this shot are taken out: in reality they press into the rubber or jump aside, and nobody sees either.
    -> how many triangles went"""
    n = 0
    for o in [bpy.data.objects[x] for x in names if x in bpy.data.objects]:
        me = o.data; v = np.empty(3 * len(me.vertices), np.float32); me.vertices.foreach_get("co", v); M = np.array(o.matrix_world); v = v.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]; hit = np.zeros(len(v), bool)
        for b in [b for b in act.r["B"] if b.startswith("wheel")]:
            for c, q in zip(*act.body_track(act.r["B"][b])):
                y = np.array(Quaternion(q) @ Vector((0, 1, 0))); d = v - c; near = np.flatnonzero((np.abs(d[:, 0]) < .35) & (np.abs(d[:, 1]) < .35) & (d[:, 2] < 0))
                if len(near): a = d[near] @ y; f = d[near] - a[:, None] * y; hit[near[(np.abs(a) < HALF) & (np.hypot(f[:, 0], f[:, 1]) < LONG) & (np.linalg.norm(f, axis=1) < .32 + EDGE)]] = True
        if not hit.any(): continue
        e = np.empty(2 * len(me.edges), np.int32); me.edges.foreach_get("vertices", e); e = e.reshape(-1, 2)
        for _ in range(64):                                      # whole grains only
            k = hit.sum(); hit[e[hit[e].any(1)]] = True
            if hit.sum() == k: break
        bm = bmesh.new(); bm.from_mesh(me); bm.verts.ensure_lookup_table(); f0 = len(bm.faces); bmesh.ops.delete(bm, geom=[bm.verts[i] for i in np.flatnonzero(hit)], context="VERTS"); n += f0 - len(bm.faces); bm.to_mesh(me); bm.free()
    return n


class Rubber:
    """What gives way on the robot, in every frame: first the pads of the wheels as they bend in reality, then whatever still lies below a
    visible surface is laid onto it (blocks of the tread between two stones, the balls of the arms).
    Beside the crown (|y| > 104 mm) stands the closed rib of the side pads on the printed shell; it has its own shapes, and the shell under it gives a
    little too (`skin`). `beyond`: how much further something reaches in than has been calculated."""
    SKIN = 5e-5                                                   # m, the flattened rubber stays this far above the surface
    SPAN, STEP = .006, .0015                                      # m, it bridges joints this wide if the stones differ by no more than this in height
    ROWS = np.array([.0725, .082, .0925, .1035, .107, .112, .118, .126])      # m, |y| where the world is measured: across the crown, then the shoulder
    FINE, SHOULDER, SKIN_R = .005, .104, _spec("R_SPHERE") - .0045  # m, longest side of a triangle that bends; where the crown ends; radius of the printed shell under the side pads (cad/wheel.py, RS)

    def __init__(self, act, env, ground=None):
        import layout
        self.act, self.ground, self.env, self.P, self.flat, self.pad, self.wheel = act, ground or layout.ground, env, {}, set(), None, {}; J = json.load(open(PAD)); self.pad, self.rib = Pad(J), Pad(J["rib"])
        free = np.zeros(len(self.ROWS))
        for n, o in act.parts.items():
            d = act.meta[n]; b = d["body"]; wheel = b.startswith("wheel") and d["look"] in RUBBER + ("nylon",)
            if not (d["look"] in RUBBER or wheel): continue
            if o.data.users > 1: o.data = o.data.copy()
            if wheel: refine(o.data, self.FINE, (.05, .140)); self.wheel[o] = b
            v = np.empty(3 * len(o.data.vertices), np.float32); o.data.vertices.foreach_get("co", v); v = self.P[o] = v.reshape(-1, 3).copy()
            if wheel and d["look"] in RUBBER:
                M = np.array(act.bodies[b].matrix_world.inverted() @ o.matrix_world); q = v @ M[:3, :3].T + M[:3, 3]; r = np.hypot(q[:, 0], q[:, 2])
                for i, y in enumerate(self.ROWS): free[i] = max(free[i], r[np.abs(np.abs(q[:, 1]) - y) < .0025].max(initial=0))
        self.free = np.where(self.ROWS < self.SHOULDER, Pad.FREE, free)              # outline of the tread, m

    def bend(self, b, near):
        """Function: points of a wheel (world) -> bent over what it stands on; and the largest movement of the crown's tread and of the shoulder's skin."""
        M = np.array(self.act.bodies[b].evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world); c, y = M[:3, 3], M[:3, 1] / np.linalg.norm(M[:3, 1])
        dn = np.array([0, 0, -1.0]); dn -= y * (dn @ y); dn /= np.linalg.norm(dn); fw = np.cross(dn, y); side = -1.0 if "R" in b[5:] else 1.0; F, beyond = [], 0.0
        for row, free in zip(self.ROWS, self.free):
            need = np.zeros(len(Pad.a)); p = Vector(c + y * row * side); pad = self.pad if row < self.SHOULDER else self.rib; far = free + Pad.OPEN
            for i, w in enumerate(Pad.a):
                need[i] = free - min((h[3] for h in (e.tree.ray_cast(p, Vector(dn * math.cos(w) + fw * math.sin(w)), far) for e in near) if h[0] is not None), default=far)
            beyond = max(beyond, need.max() - pad.last); F.append(pad.shape(np.minimum(need, 1.25 * pad.last)))
        F = np.array(F); crown = float(F[self.ROWS < self.SHOULDER, :, 1].max()); skin = float(self.rib.under(F[self.ROWS > self.SHOULDER, :, 1].max()))

        def f(v):
            q = v - c; s = np.abs(q @ y); X, Z = q @ fw, q @ dn; r, a = np.hypot(X, Z), np.arctan2(X, Z); out = v.copy(); m = (np.abs(a) < Pad.REACH) & (s > .06) & (s < .145) & (r > Pad.SEAT) & ((q @ y) * side > 0)
            if not m.any() or F[..., 1].max() < 1e-5: return out
            s, r, a, X, Z = s[m], r[m], a[m], X[m], Z[m]; i = np.clip((a + Pad.REACH) / Pad.STEP, 0, len(Pad.a) - 1.001); i0 = i.astype(int); u = (i - i0)[:, None]; j = np.interp(s, self.ROWS, np.arange(len(self.ROWS))); j0 = np.minimum(j.astype(int), len(self.ROWS) - 2); w = (j - j0)[:, None]
            g = (F[j0, i0] * (1 - u) + F[j0, i0 + 1] * u) * (1 - w) + (F[j0 + 1, i0] * (1 - u) + F[j0 + 1, i0 + 1] * u) * w; g *= np.clip((.145 - s) / .02, 0, 1)[:, None]
            up = np.clip((r - Pad.SEAT) / (Pad.FREE - Pad.SEAT), 0, 1); k = np.sqrt(np.maximum(self.SKIN_R ** 2 - s ** 2, 0)); thick = np.maximum(np.interp(s, self.ROWS, self.free) - k, .002)      # crown: from the seat up; shoulder: the shell (radius k) moves by its own share, the rib takes the rest
            t = np.clip((r - k) / thick, 0, 1); low = self.rib.under(g[:, 1]) / np.maximum(g[:, 1], 1e-9); sh = np.where(r > k, low + (1 - low) * t, low * np.clip((r - k + .008) / .006, 0, 1)); g *= np.where(s < self.SHOULDER, up, sh)[:, None]
            er = (X[:, None] * fw + Z[:, None] * dn) / r[:, None]; out[m] += g[:, :1] * np.cross(er, y) - g[:, 1:] * er; return out
        return f, crown, skin, float(beyond)

    def lay(self, p, near):
        """A point that is still below a visible surface -> on it, by the shortest way that leads into the open."""
        x, y, z = p; h = top(near, x, y, z, .012, .02); up = h + self.SKIN - z if h is not None else 0.0
        for e in near:
            c, nor, _, d = e.tree.find_nearest(Vector(p), .015)
            if c is None or (Vector(p) - c).dot(nor) > -.7 * d or (up > 0 and d > up) or nor.z < -.2: continue
            o = c + nor * .010; g = top(near, o.x, o.y, z, .012, .02)
            if g is None or g < z + 5e-4: return c + nor * self.SKIN                              # out of a riser; not into the joint between two stones
        if up <= 0 and (h is None or h < z - .001):               # over a joint, beside a stone that is a little higher: the rubber bridges it
            H = [h for h in (top(near, x + self.SPAN * r * math.cos(w), y + self.SPAN * r * math.sin(w), z, .012, .02) for r, n in ((.5, 4), (1, 8)) for w in np.arange(n) * 2 * np.pi / n) if h is not None and h < z + self.STEP]; up = max(H, default=-9) + self.SKIN - z
        return Vector((x, y, z + max(0.0, up)))

    def press(self):
        """For the present frame. Returns the largest compression (m)."""
        dg = bpy.context.evaluated_depsgraph_get(); self.crown = self.laid = self.skin = self.beyond = 0.0; bend = {}
        for o, rest in self.P.items():
            M = np.array(o.evaluated_get(dg).matrix_world); R, t = M[:3, :3], M[:3, 3]; v = rest @ R.T + t; lo, hi = v.min(0), v.max(0); new = None; near = [e for e in self.env if (e.lo < hi).all() and (lo < e.hi).all()]
            if near and o in self.wheel:
                b = self.wheel[o]
                if b not in bend:
                    c = np.array(self.act.bodies[b].evaluated_get(dg).matrix_world)[:3, 3]; bend[b] = self.bend(b, [e for e in self.env if (e.lo < c + .32).all() and (c - .32 < e.hi).all()]); self.crown, self.skin, self.beyond = max(self.crown, bend[b][1]), max(self.skin, bend[b][2]), max(self.beyond, bend[b][3])
                w = bend[b][0](v)
                if np.abs(w - v).max() > 1e-6: v, new = w, w.copy()
            if near and (o not in self.wheel or self.act.meta[o.name]["look"] in RUBBER):
                g = np.max([self.ground(v[:, 0] + a, v[:, 1] + b) for a, b in ((0, 0), (.008, 0), (-.008, 0), (0, .008), (0, -.008))], 0)
                for i in np.flatnonzero(v[:, 2] < g + .003):
                    q = self.lay(v[i], near); d = (q - Vector(v[i])).length
                    if d > 1e-7:
                        if new is None: new = v.copy()
                        new[i] = q; self.laid = max(self.laid, d)
            if new is not None or o in self.flat:
                c = rest if new is None else ((new - t) @ np.linalg.inv(R).T).astype(np.float32); o.data.vertices.foreach_set("co", c.ravel()); o.data.update(); self.flat.add(o) if new is not None else self.flat.discard(o)
        self.deepest = max(self.crown, self.laid); return self.deepest
