"""
Contact between the meshes that are rendered: penetration depth, and the flattening of rubber that carries load.

The simulation compresses a tyre by its load (sim/model.py, tyre law 2: 2.3 mm at rest on flat ground, 3.3 mm on an edge, up to 6 mm); the wheel then stands that much lower
and the undeformed CAD tread would reach into the ground. Rubber() bends the pads in every frame as the finite elements say (Pad) and lays
what is left onto the visible surface, so that the picture shows the contact of the recording. verify.py measures the very same meshes.
"""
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
