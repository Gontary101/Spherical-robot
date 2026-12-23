"""How deep do things stand in one another?  Whole mesh against whole mesh, for everything that is new or was changed last (NEW).

    <bpy python> check_depth.py out/campus.blend [object ...]        exit code 1 if a pair is deeper than its limit

Every object is taken apart into its connected pieces (a leaf, a sheet of paper, a stone, a tyre). Two pieces whose triangles cross get a depth: the shortest
way, out of 26 directions, by which one of them must be moved until nothing crosses any more. A piece that lies wholly inside another one counts too. Pieces of
the same object are compared as well (tape on a post, a jacket and its loop, stone and coping). Limit: 1 mm. What is glued, set in or grown together on purpose
stands in PURPOSE with its reason and its own limit, and is printed one by one. Leaves among leaves give way and are only counted.
"""
import collections
import itertools
import os
import re
import sys

import bpy
import mathutils
import numpy as np
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bl  # noqa: E402

NEW = r"trace_|setts$|hung_jacket|desk_phone|undergrowth|ivy_terrace|terrace_wall|rampwall|south_wall|stair_cheek|car\d|stall\d_cloth|cone[13]$|stall\d_pumpkins|stall1_bananas0|bookshelf|street_name|prop_cushion|weed_packed|weed_rim|zebra_kerbs"
SOFT = re.compile(r"plant\d|weed|fallen_leaves|fly_|undergrowth|ivy_|tree\d|lit_|cigarette|planter_bed|prop_leaves|park_tree")
ROOMS = re.compile(r"lobby_shell|main_building|house|passage_inside|earth|far_")
# first thing, second thing ("object" or "object[material]", regular expressions), limit in mm, reason
PURPOSE = [
    (r"(wall\d?|cheek\d)\[wall_old_j", r"(wall\d?|cheek\d)\[(wall_old_|coping|wholly)", 99, "mortar: the stones are bedded in it"),
    (r"wall_joints|trace_joints|stairs_mortar", r"wall|cheek|stairs|joints|kerb|setts|square_|pavement_", 45, "mortar of the wide joints, it grips round the stones"),
    (r"trace_sand\[wholly", r"grit", 99, "grains buried in the sand, not to be seen"),
    (r"trace_sand", r"fallen_leaves|lit_twigs|cigarette", 3, "leaves lying in the loose sand and moss of a joint"),
    (r"setts\[", r"setts\[", 12, "stones standing in the sand of their own joints"),
    (r"trace_sand", r"setts|square_|pavement_|stairs|kerb|wall|cheek|joints|weed|bollard|planter|sign|lamp|lit_grit|drain|manhole", 45, "sand and moss in the joints: they lie against the stones, small stones, weeds and posts stand in them"),
    (r"hung_jacket", r"hung_jacket", 60, "loop, pockets, flaps, band and buttons are sewn on: patches that follow the folds, so parting them takes far (45 mm); measured point by point they reach at most 5.8 mm into the coat (collar, cuff, button shanks)"),
    (r"desk_phone", r"desk_phone", 5, "keys and glass set into the casting, the cord plugged in at both ends (4.2 mm)"),
    (r"zebra_kerbs", r"kerb_joints|pavement_bed|earth|zebra_kerbs", 99, "stones and sand of the lowered kerbs, laid in their bed"),
    (r"weed_rim", r"wall|cheek|stairs|joints", 45, "earth packed against the foot of the wall"),
    (r"weed_(rim|packed)", r"square_slabs|pavement_|ramp\[ramp|stairs|weed_packed", 5, "earth, grit and leaves trodden into the corner at the foot of the wall (as in J6)"),
    (r"weed_packed\[grit", r"ramp\[wholly", 99, "grains of the same rim under the surface of the ramp, not to be seen (as in J6)"),
    (r"bookshelf\[book", r"bookshelf\[pages", 5, "a book: its pages between its covers"),
    (r"stall1_bananas0", r"stall1_bananas0", 12, "bananas of one hand, grown together (one scan)"),
    (r"prop_cushion\d", r"prop_cushion\d", 3, "buttons and piping sewn into the cushion"),
    (r"weed\d+\[", r"wall|cheek|joints", 45, "a weed that grows out of the joint between wall and ground; its leaves give way"),
    (r"undergrowth", r"park_wall\[(lawn|earth|soil)|park_ground|earth", 99, "bushes, rooted in the soil"),
    (r"undergrowth", r"undergrowth", 60, "twigs of bushes, they give way"),
    (r"ivy_terrace_runners", r"ivy_terrace_runners", 5, "twigs of one plant"),
    (r"trace_bicycle", r"trace_bicycle", 60, "the bicycle's own parts, mounted in one another (the mesh of bike1)"),
    (r"stall2_pumpkins\[cork_stalk", r"stall2_pumpkins\[pumpkin", 20, "the stalk grows out of its pumpkin"),
    (r"car\d\[covered_car", r"car\d\[covered_car", 99, "wheels and floor of the car, one scan"),
]
LIMIT, MARGIN = 1.0, 0.065
DIRS = np.array([d for d in itertools.product((-1, 0, 1), repeat=3) if any(d)], float)
DIRS /= np.linalg.norm(DIRS, axis=1)[:, None]
STEPS = (0.3, 1, 2, 3, 5, 8, 12, 20, 30, 45, 60)


class Thing:
    def __init__(self, o):
        v, t = bl.arrays(o.data)
        M = np.array(o.matrix_world if o.parent else mathutils.Matrix.LocRotScale(o.location, o.rotation_quaternion if o.rotation_mode == "QUATERNION" else o.rotation_euler, o.scale))
        mi = np.empty(len(o.data.loop_triangles), np.int32)
        o.data.loop_triangles.foreach_get("material_index", mi)
        v = v.astype(float) @ M[:3, :3].T + M[:3, 3]
        _, i, j = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_index=True, return_inverse=True)
        t = j.reshape(-1)[t]
        ok = (t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])
        self.name, self.v, self.t, self.m = o.name, v[i], t[ok], mi[ok]
        self.mats = [m.name if m else "-" for m in o.data.materials] or ["-"]
        self.c = self.pieces()
        self.lo, self.hi = self.v.min(0), self.v.max(0)
        self._tree = None

    def pieces(self):
        """Number of the connected piece of every triangle."""
        p = np.arange(len(self.v))
        while True:                                           # the lowest number spreads through each piece
            q = p.copy()
            low = p[self.t].min(1)
            for k in range(3):
                np.minimum.at(q, self.t[:, k], low)
            q = q[q]
            if (q == p).all():
                break
            p = q
        return np.unique(p[self.t[:, 0]], return_inverse=True)[1].reshape(-1)

    @property
    def tree(self):
        if self._tree is None:
            self._tree = BVHTree.FromPolygons(self.v.tolist(), self.t.tolist(), all_triangles=True)
        return self._tree

    def boxes(self):
        n = self.c.max() + 1
        lo, hi = np.full((n, 3), 9e9), np.full((n, 3), -9e9)
        for k in range(3):
            np.minimum.at(lo, self.c, self.v[self.t[:, k]])
            np.maximum.at(hi, self.c, self.v[self.t[:, k]])
        return lo, hi

    def part(self, c, lo, hi):
        """Triangles of the piece c that reach into the box."""
        if not hasattr(self, "order"):
            self.order = np.argsort(self.c, kind="stable")
            self.start = np.searchsorted(self.c[self.order], np.arange(self.c.max() + 2))
        t = self.t[self.order[self.start[c]:self.start[c + 1]]]
        q = self.v[t]
        return self.v, t[((q.max(1) >= lo) & (q.min(1) <= hi)).all(1)]


def tree(v, t, shift=(0, 0, 0)):
    u, i = np.unique(t, return_inverse=True)
    return BVHTree.FromPolygons((v[u] + shift).tolist(), i.reshape(-1, 3).tolist(), all_triangles=True)


def depth(A, ca, B, cb, lo, hi):
    """Shortest way (mm) that parts the two pieces; lo, hi: box of where they cross."""
    a, b = A.part(ca, lo - MARGIN, hi + MARGIN), B.part(cb, lo - MARGIN, hi + MARGIN)
    if len(a[1]) > len(b[1]):
        a, b = b, a
    T = tree(*b)
    for s in STEPS:
        for d in DIRS:
            if not tree(*a, d * s * 1e-3).overlap(T):
                return s
    return 99.0


def within(p, T, dirs=((0.31, 0.52, 0.79), (-0.63, 0.44, 0.64), (0.27, -0.78, 0.56))):
    for d in dirs:
        d, q, n = mathutils.Vector(d).normalized(), mathutils.Vector(p), 0
        while n < 200:
            h = T.ray_cast(q, d)
            if h[0] is None:
                break
            n, q = n + 1, h[0] + d * 1e-6
        if n % 2 == 0:
            return False
    return True


def why(a, b):
    for p, q, limit, text in PURPOSE:
        if (re.search(p, a) and re.search(q, b)) or (re.search(p, b) and re.search(q, a)):
            return limit, text
    return LIMIT, ""


def compare(A, B, rows, deep):
    own = A is B
    C = collections.defaultdict(list)
    pairs = np.array(A.tree.overlap(B.tree), np.int64).reshape(-1, 2)
    if len(pairs):
        k = np.stack([A.c[pairs[:, 0]], B.c[pairs[:, 1]]], 1)
        w = k[:, 0] < k[:, 1] if own else np.ones(len(k), bool)
        pairs, k = pairs[w], k[w]
        for (ca, cb), p in zip(map(tuple, k), pairs):
            C[ca, cb].append(p)
    for (ca, cb), p in C.items():
        p = np.array(p)
        name = f"{A.name}[{A.mats[A.m[p[0, 0]]]}]", f"{B.name}[{B.mats[B.m[p[0, 1]]]}]"
        R = rows[name]
        R["n"] += 1
        if not own and SOFT.search(A.name) and SOFT.search(B.name):
            R["soft"] = True
            continue
        if R["n"] > deep:                                     # enough of the same kind: the rest is only counted (and named as such)
            R["more"] += 1
            continue
        qa, qb = A.v[A.t[p[:, 0]]], B.v[B.t[p[:, 1]]]
        lo, hi = np.maximum(qa.min((0, 1)), qb.min((0, 1))), np.minimum(qa.max((0, 1)), qb.max((0, 1)))
        d = depth(A, ca, B, cb, np.minimum(lo, hi), np.maximum(lo, hi))
        if d > R["d"]:
            R["d"], R["at"] = d, ((lo + hi) / 2).round(3).tolist()
    if (own or (SOFT.search(A.name) and SOFT.search(B.name))):
        return
    for X, Y in ((A, B), (B, A)):                             # a piece wholly inside a piece of the other
        if ROOMS.search(Y.name):
            continue
        (a0, a1), (b0, b1) = X.boxes(), Y.boxes()
        for cb in np.flatnonzero(((b0 <= X.hi) & (b1 >= X.lo)).all(1)):
            T = None
            for ca in np.flatnonzero(((a0 >= b0[cb]) & (a1 <= b1[cb])).all(1)):
                if ((ca, cb) if X is A else (cb, ca)) in C:
                    continue
                T = T or tree(*Y.part(cb, b0[cb], b1[cb]))
                i = X.order[X.start[ca]] if hasattr(X, "order") else np.flatnonzero(X.c == ca)[0]
                if within(X.v[X.t[i][0]], T):
                    R = rows[f"{X.name}[{X.mats[X.m[i]]}]", f"{Y.name}[wholly inside]"]
                    R["n"] += 1
                    R["d"], R["at"] = 99.0, X.v[X.t[i][0]].round(3).tolist()


def main(blend, *only):
    bpy.ops.wm.open_mainfile(filepath=blend, use_scripts=False, load_ui=False)
    bpy.context.view_layer.update()
    O = {}
    for o in bpy.data.collections["campus"].all_objects:
        if o.type == "MESH" and len(o.data.polygons):
            q = o.rotation_quaternion if o.rotation_mode == "QUATERNION" else o.rotation_euler
            M = np.array(o.matrix_world if o.parent else mathutils.Matrix.LocRotScale(o.location, q, o.scale))
            v = bl.arrays(o.data)[0].astype(float) @ M[:3, :3].T + M[:3, 3]
            O[o.name] = (o, v.min(0), v.max(0))
    new = [n for n in O if (n in only if only else re.match(NEW, n))]
    keep, done, rows = {}, set(), collections.defaultdict(lambda: dict(n=0, d=0.0, at=None, soft=False, more=0))
    thing = lambda n: keep.get(n) or keep.setdefault(n, Thing(O[n][0]))                         # noqa: E731
    for n in new:
        for k, (_, lo, hi) in O.items():
            if (k, n) in done or k.startswith("far_") or not ((lo <= O[n][2]) & (hi >= O[n][1])).all():
                continue
            done.add((n, k))
            compare(thing(n), thing(k), rows, 9999 if only else 400)      # with objects named: every pair of pieces is measured
        if len(keep) > 60:
            keep = {k: t for k, t in keep.items() if len(t.t) > 200000}
        print("  ", n, flush=True)
    bad = 0
    print(f"{len(new)} things, {len(done)} pairs whose boxes meet; pieces that cross, by kind (depth in mm: the first of {STEPS} that parts them):")
    for (a, b), R in sorted(rows.items(), key=lambda r: -r[1]["d"]):
        limit, text = why(a, b)
        word = "leaves" if R["soft"] else "ok" if R["d"] <= LIMIT else "purpose" if text and R["d"] <= limit else "DEEP"
        bad += word == "DEEP"
        print(f"{word:8s}{a:42s} x {b:42s} {R['n']:6d} pieces  {R['d']:5.1f} mm  {R['at'] or ''} {text}" + (f" ({R['more']} more not measured)" if R["more"] else ""))
    print("RESULT", "FAIL" if bad else "PASS", f"depth: {len(new)} new or changed things, {len(rows)} kinds of contact, {bad} deeper than allowed")
    return bad


if __name__ == "__main__":
    n = main(*sys.argv[1:])
    sys.stdout.flush()
    os._exit(1 if n else 0)
