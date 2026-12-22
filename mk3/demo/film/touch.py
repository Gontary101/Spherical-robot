"""
Contact between the meshes that are rendered: penetration depth, and the flattening of rubber that carries load.

The simulation compresses a tyre by its load (sim/model.py: 3 to 4 mm at rest, up to 11 mm on an edge); the wheel then stands that much lower
and the undeformed CAD tread would reach into the ground. Rubber() bends the pads in every frame as the finite elements say (Pad) and lays
what is left onto the visible surface, so that the picture shows the contact of the recording. verify.py measures the very same meshes.
"""
import json
import math
import os

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

RUBBER = ("rubber", "tyre", "tpu")
PAD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "out", "pad_on_edge.json")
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


def refine(me, side):
    """Split the long triangles of a mesh, so that it can bend."""
    bm = bmesh.new(); bm.from_mesh(me)
    for _ in range(8):
        E = [e for e in bm.edges if e.calc_length() > side]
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


class Pad:
    """How the crown pad gives way (out/pad_on_edge.json, finite elements): the movement of the tread around an edge that has moved in by d.
    Every place where the visible world lies inside the free outline of the wheel is such an edge; the pad takes the envelope of all of
    them. On flat ground that is the flat contact patch, on a kerb or a nosing the fold over it."""
    SEAT, FREE = .275, .297                                       # m: the pad is fixed at the seat, its tread is at the free radius
    STEP, REACH = math.radians(.5), math.radians(80)

    def __init__(self, path):
        S = json.load(open(path))["shapes"]; D = sorted(S, key=float); a = np.arange(-28, 29) * self.STEP; T = [np.zeros((len(a), 2))]
        for d in D:
            q = np.array(S[d]["tread"]); x = np.degrees(a); f = np.stack([np.interp(x, q[:, 0], q[:, i], left=0, right=0) for i in (1, 2)], 1)
            f = np.stack([f[:, 0] - f[::-1, 0], f[:, 1] + f[::-1, 1]], 1) / 2; T.append(f * np.clip((14 - np.abs(x)) / 3, 0, 1)[:, None] / 1000)      # the mean of both sides, fading out where the calculation ends
        self.d = np.r_[0, [float(d) / 1000 for d in D]]; self.T = np.array(T); self.a = np.arange(-round(self.REACH / self.STEP), round(self.REACH / self.STEP) + 1) * self.STEP

    def shape(self, need):
        """need: how deep the world reaches into the free outline at the angles self.a (m) -> movement of the tread there: along, inwards."""
        n, m = len(self.a), self.T.shape[1] // 2; out = np.zeros((n, 2)); w = np.zeros(n) + 1e-12
        for i in np.flatnonzero(need > 1e-5):
            j = int(np.clip(np.searchsorted(self.d, need[i]) - 1, 0, len(self.d) - 2)); u = (need[i] - self.d[j]) / (self.d[j + 1] - self.d[j]); f = self.T[j] + u * (self.T[j + 1] - self.T[j])
            f = f * need[i] / max(f[m, 1], 1e-9); k = np.arange(-m, m + 1) + i; ok = (k >= 0) & (k < n); k, f = k[ok], f[ok]; g = np.maximum(f[:, 1], 0) ** 8 * 1e18
            out[k, 0] += g * f[:, 0]; w[k] += g; out[k, 1] = np.maximum(out[k, 1], f[:, 1])
        out[:, 0] /= w; return out


class Rubber:
    """The rubber of the robot in every frame: first the pads as they bend in reality, then whatever still lies below a visible surface is
    laid onto it (blocks of the tread between two stones, the balls of the arms)."""
    SKIN = 5e-5                                                   # m, the flattened rubber stays this far above the surface
    SPAN = .006                                                   # m, it bridges joints and lies on edges this close by
    ROWS = np.array([.0725, .082, .0925, .1035])                  # m, |y| across the crown where the world is measured
    FINE = .004                                                   # m, longest side of a triangle of the pad

    def __init__(self, act, env, ground=None):
        import layout
        self.act, self.ground, self.env, self.P, self.flat, self.deepest, self.pad, self.crown = act, ground or layout.ground, env, {}, set(), 0.0, Pad(PAD), {}
        for n, o in act.parts.items():
            if act.meta[n]["look"] in RUBBER:
                if o.data.users > 1: o.data = o.data.copy()
                b = act.meta[n]["body"]
                if b.startswith("wheel") and "crown" in n: refine(o.data, self.FINE); self.crown[o] = b
                v = np.empty(3 * len(o.data.vertices), np.float32); o.data.vertices.foreach_get("co", v); self.P[o] = v.reshape(-1, 3).copy()

    def bend(self, o, v, near):
        """Tread points of a crown pad (world) -> bent over what the wheel stands on; and the largest movement of the tread."""
        M = np.array(self.act.bodies[self.crown[o]].evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world); c, y = M[:3, 3], M[:3, 1] / np.linalg.norm(M[:3, 1])
        dn = np.array([0, 0, -1.0]); dn -= y * (dn @ y); dn /= np.linalg.norm(dn); fw = np.cross(dn, y); q = v - c; s = q @ y; X, Z = q @ fw, q @ dn; r, a = np.hypot(X, Z), np.arctan2(X, Z)
        side = np.sign(np.median(s)); F = []
        for row in self.ROWS:
            need = np.zeros(len(self.pad.a)); p = Vector(c + y * row * side)
            for i, w in enumerate(self.pad.a):
                d = Vector(dn * math.cos(w) + fw * math.sin(w)); h = min((h[3] for h in (e.tree.ray_cast(p, d, Pad.FREE) for e in near) if h[0] is not None), default=Pad.FREE); need[i] = Pad.FREE - h
            F.append(self.pad.shape(np.minimum(need, .0135)))
        F = np.array(F); hit = float(F[..., 1].max())
        if hit < 1e-5: return v, 0.0
        i = np.clip((a + self.pad.REACH) / Pad.STEP, 0, len(self.pad.a) - 1.001); i0 = i.astype(int); u = (i - i0)[:, None]; j = np.interp(np.abs(s), self.ROWS, np.arange(len(self.ROWS))); j0 = np.minimum(j.astype(int), len(self.ROWS) - 2); w = (j - j0)[:, None]
        f = (F[j0, i0] * (1 - u) + F[j0, i0 + 1] * u) * (1 - w) + (F[j0 + 1, i0] * (1 - u) + F[j0 + 1, i0 + 1] * u) * w; f *= (np.clip((r - Pad.SEAT) / (Pad.FREE - Pad.SEAT), 0, 1) * (np.abs(a) < self.pad.REACH))[:, None]
        er = (X[:, None] * fw + Z[:, None] * dn) / np.maximum(r, 1e-6)[:, None]; et = np.cross(er, y); return v + f[:, :1] * et - f[:, 1:] * er, hit

    def press(self):
        """For the present frame. Returns the largest compression (m)."""
        dg = bpy.context.evaluated_depsgraph_get(); self.deepest = self.laid = 0.0
        for o, rest in self.P.items():
            M = np.array(o.evaluated_get(dg).matrix_world); R, t = M[:3, :3], M[:3, 3]; v0 = v = rest @ R.T + t; lo, hi = v.min(0), v.max(0); new = None; near = [e for e in self.env if (e.lo < hi).all() and (lo < e.hi).all()]
            if near and o in self.crown:
                v, hit = self.bend(o, v, near); self.deepest = max(self.deepest, hit)
                if hit: new = v.copy()
            if near:
                g = np.max([self.ground(v[:, 0] + a, v[:, 1] + b) for a, b in ((0, 0), (.008, 0), (-.008, 0), (0, .008), (0, -.008))], 0)
                star = [(self.SPAN * r * np.cos(w), self.SPAN * r * np.sin(w)) for r, n in ((0, 1), (.5, 4), (1, 8)) for w in np.arange(n) * 2 * np.pi / n]
                for i in np.flatnonzero(v[:, 2] < g + .003):
                    p = v[i]; H = [h for h in (top(near, p[0] + a, p[1] + b, p[2], .012, .02) for a, b in star) if h is not None]; q = Vector((p[0], p[1], max(p[2], max(H, default=-9) + self.SKIN)))
                    for e in near:                                # out of what is left (risers, corners) by the nearest way
                        c, nor, _, d = e.tree.find_nearest(q, .03)
                        if c is not None and (q - c).dot(nor) < 0 and nor.z > -.2: q = c + nor * self.SKIN
                    d = (q - Vector(p)).length
                    if d > 1e-7:
                        if new is None: new = v.copy()
                        new[i] = q; self.laid = max(self.laid, d)
            if new is not None or o in self.flat:
                c = rest if new is None else ((new - t) @ np.linalg.inv(R).T).astype(np.float32); o.data.vertices.foreach_set("co", c.ravel()); o.data.update(); self.flat.add(o) if new is not None else self.flat.discard(o)
        self.deepest = max(self.deepest, self.laid); return self.deepest
