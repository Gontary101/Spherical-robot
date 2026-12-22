"""
Contact between the meshes that are rendered: penetration depth, and the flattening of rubber that carries load.

The simulation compresses a tyre by its load (sim/model.py, tyre_sink: 3 to 4 mm at rest); the wheel then stands that much lower and the
undeformed CAD tread would reach into the ground. Rubber() moves every tread vertex that lies below the visible surface onto it, in every frame,
so that the picture shows the flat contact patch of the recorded compression. verify.py measures the very same meshes.
"""
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

RUBBER = ("rubber", "tyre", "tpu")
LOOSE_LEAVES = ("leaf", "leaves", "grass", "foliage")             # soft: the wheels press them flat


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


def top(env, x, y, z, up=.03, down=.25):
    """Height of the visible surface under or just above a point (None: nothing there)."""
    best = None
    for e in env:
        if e.lo[0] <= x <= e.hi[0] and e.lo[1] <= y <= e.hi[1]:
            h = e.tree.ray_cast(Vector((x, y, z + up)), Vector((0, 0, -1)), up + down)
            if h[0] is not None and (best is None or h[0].z > best): best = h[0].z
    return best


class Rubber:
    SKIN = 5e-5                                                   # m, the flattened rubber stays this far above the surface
    SPAN = .006                                                   # m, it bridges joints and lies on edges this close by

    def __init__(self, act, env, ground=None):
        import layout
        self.ground, self.env, self.P, self.flat, self.deepest = ground or layout.ground, env, {}, set(), 0.0
        for n, o in act.parts.items():
            if act.meta[n]["look"] in RUBBER:
                if o.data.users > 1: o.data = o.data.copy()
                v = np.empty(3 * len(o.data.vertices), np.float32); o.data.vertices.foreach_get("co", v); self.P[o] = v.reshape(-1, 3).copy()

    def press(self):
        """For the present frame. Returns the largest compression (m)."""
        dg = bpy.context.evaluated_depsgraph_get(); self.deepest = 0.0
        for o, rest in self.P.items():
            M = np.array(o.evaluated_get(dg).matrix_world); R, t = M[:3, :3], M[:3, 3]; v = rest @ R.T + t; lo, hi = v.min(0), v.max(0); new = None
            if lo[2] < self.ground(np.linspace(lo[0], hi[0], 9)[:, None], np.linspace(lo[1], hi[1], 9)[None]).max() + .002:
                g = np.max([self.ground(v[:, 0] + a, v[:, 1] + b) for a, b in ((0, 0), (.008, 0), (-.008, 0), (0, .008), (0, -.008))], 0); near = [e for e in self.env if (e.lo < hi).all() and (lo < e.hi).all()]
                star = [(self.SPAN * r * np.cos(w), self.SPAN * r * np.sin(w)) for r, n in ((0, 1), (.5, 4), (1, 8)) for w in np.arange(n) * 2 * np.pi / n]
                for i in np.flatnonzero(v[:, 2] < g + .003):
                    p = v[i]; H = [h for h in (top(near, p[0] + a, p[1] + b, p[2], .012, .02) for a, b in star) if h is not None]; q = Vector((p[0], p[1], max(p[2], max(H, default=-9) + self.SKIN)))
                    for e in near:                                # out of what is left (risers, corners) by the nearest way
                        c, nor, _, d = e.tree.find_nearest(q, .03)
                        if c is not None and (q - c).dot(nor) < 0 and nor.z > -.2: q = c + nor * self.SKIN
                    d = (q - Vector(p)).length
                    if d > 1e-7:
                        if new is None: new = v.copy()
                        new[i] = q; self.deepest = max(self.deepest, d)
            if new is not None or o in self.flat:
                c = rest if new is None else ((new - t) @ np.linalg.inv(R).T).astype(np.float32); o.data.vertices.foreach_set("co", c.ravel()); o.data.update(); self.flat.add(o) if new is not None else self.flat.discard(o)
        return self.deepest
