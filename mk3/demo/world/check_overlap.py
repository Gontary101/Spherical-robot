"""
Proof on the visible meshes (out/visible.npz): no two objects of the picture run into each other, nothing hovers, and the collision shapes of
campus.py coincide with what the camera sees.

    python3 check_overlap.py [out/visible.npz [full]]        exit code 1 if anything fails; "full" lists every object

1 overlap    every pair of objects whose boxes touch goes through triangle against triangle tests (fcl), and pairs whose surfaces do not meet
             are tested for one being hidden inside the other. Allowed are only roots and stems in
             soil and the fixtures in EMBEDDED, which are built in on purpose.
2 support    every object that is not part of the ground must touch another one: gap below 1 mm.
3 physics    points on the visible surfaces near the route against the union of the collision shapes: how far the visible solid sticks out
             of them, and how far the collision surface lies in front of the visible one.
4 obstacles  the other way round: points on the free surface of the collision shapes to the nearest visible triangle.
"""
import json
import multiprocessing
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..")]
import fcl  # noqa: E402
import layout as L  # noqa: E402

EMBEDDED = [("tree", "planter"), ("plant", "planter"), ("plant", "tree"), ("plant", "plant"), ("weed", "*"), ("tree*_leaves", "tree"), ("church", "earth"), ("far", "earth"),
            # the quarter: posts, walls and bridge heads founded in the soil, water against its banks, a wall foot in the pavement
            ("fence", "park_ground"), ("fence", "yard_ground"), ("fence", "yard_bed"), ("garden_wall", "park_ground"), ("garden_wall", "earth"), ("gate_wall", "park_ground"), ("gate_wall", "yard_ground"),
            ("gate_wall", "yard_bed"), ("brook_water", "park_ground"), ("brook_water", "gate_wall"), ("bridge", "park_ground"), ("culvert", "park_ground"), ("yard_bed", "park_ground"), ("house_ln0", "pavement_far"), ("house_se0", "passage"),
            # the soil at the bottom of the kerb joints, 50 mm down: the stones of the crossing stand 48 mm deep in it
            ("kerb_joints", "zebra_kerbs"),
            # mortar in the wide joints beside the old stones: set into its neighbours. rampwall and terrace_wall are one wall, its stones go round the corner
            ("trace_joints", "stairs"), ("trace_joints", "stair_cheek"), ("trace_joints", "terrace_wall"), ("trace_joints", "south_wall"), ("trace_joints", "square"),
            ("trace_joints", "pavement"), ("wall_joints", "terrace_wall"), ("wall_joints", "rampwall"), ("wall_joints", "stair_cheek"), ("rampwall", "terrace_wall"),
            # sand and moss in the joints between slabs and setts, up to their edges: check_depth.py measures what stands or lies in it
            ("trace_sand", "*"),
            # bushes: rooted in the soil of the park, twigs among twigs
            ("undergrowth", "undergrowth"), ("undergrowth", "park_wall"),
            # glued on or lying on: check_depth.py measures that none of these goes deeper than 1 mm
            ("trace_posts", "sign"), ("trace_posts", "bollard"), ("trace_posts", "lamp"), ("stall1_cloth", "stall1_table"), ("stall2_cloth", "stall2_table"), ("stall3_cloth", "stall3_table")]
FLOOR = ("pavement_slabs", "square_slabs", "kerb", "setts", "street", "gutter", "drain", "lobby_floor", "lobby_mat", "street_patch", "manhole", "pavement_far", "pavement_bed", "square_bed", "kerb_opposite", "kerb_joints")
# Taken out with J7 (build_scene.GONE), because a shape without a picture is an obstacle that nobody sees: desk_bag (stood on the floor at the desk), desk_apple and
# desk_bell (on the desk), prop_scarf and prop_coat (on the pegs, where another jacket hangs now, with its own shape).
GHOST = dict(tubplant=180.0, armchair=60.0, coffeetable=65.0, wetsign=50.0, crate=35.0, bin=80.0, desk_=80.0, table_=50.0, lobby_=200.0, prop_=60.0, hung_=60.0, chair21=50.0, stall1_goods=355.0, stall2_goods=355.0, stall3_goods=355.0, stall=215.0, site_fence=235.0, site_heap_setts=235.0, site_heap_sand=185.0)
# how far (mm) a collision shape may stand off the visible surface; 25 for everything else. Foliage in tubs; the lounge corner of the lobby, 2 m off
# the route; the inner side of the folded sign; the jacket over chair21, two boxes round soft cloth, and the one on the peg, boxes round its folds; the grips of the crate; the mouth of the bin; hollow things on tables; outer faces of lobby walls;
# the open ends under the tables of the stalls, the air between the goods and the opening between the two boards of the fence, both too small for the robot;
# heaps behind that fence.
# how far (mm) something may stand out of its collision shape: 2 on the ground, 5 elsewhere, and this one, soft and above the robot
PROUD = dict(trace_papers=9.0)
JOB, PARTS = {}, 12                                         # what the parallel parts share
ROOMS = ("lobby_shell", "main_building", "house", "passage_inside")          # hollow: things may stand in them
# (church: a building with its foundations in the soil 180 m away; far_: photographs of the distance)
GROUNDLIKE = ("earth", "church", "far_", "street", "manhole", "gutter", "gully", "kerb", "setts", "pavement", "square", "stairs", "ramp", "drain", "terrace", "south_wall", "stair_cheek", "house", "main_building", "lobby", "park_wall", "wall_joints",
              "garden_wall", "gate_wall", "passage_inside", "zebra", "fence", "brook", "bridge", "culvert")


def match(n, p):
    if p == "*":
        return True
    if "*" in p:
        a, b = p.split("*")
        return n.startswith(a) and n.endswith(b)
    return n.startswith(p) and (len(n) == len(p) or not n[len(p)].isalpha()) and not n.endswith("_leaves")


def allowed(a, b):
    return any((match(a, p) and match(b, q)) or (match(b, p) and match(a, q)) for p, q in EMBEDDED)


def load(path):
    d = np.load(path)
    return [str(n) for n in d["names"]], {str(n): (d[f"{n}|v"].astype(float), d[f"{n}|f"]) for n in d["names"]}, [str(n) for n in d["dyn"]], [str(n) for n in d["soft"]]


def model(v, f):
    m = fcl.BVHModel()
    m.beginModel(len(v), len(f))
    m.addSubModel(v, f)
    m.endModel()
    return m


class World:
    def __init__(self, M):
        self.M = M
        self.box = {n: (v.min(0), v.max(0)) for n, (v, _) in M.items() if len(v)}
        self.b = {n: fcl.CollisionObject(model(*M[n]), fcl.Transform()) for n in self.box}

    def near(self, n, m=0.0):
        a, b = self.box[n]
        return [k for k, (c, d) in self.box.items() if k != n and (a - m <= d).all() and (c <= b + m).all()]

    def hit(self, a, b, shift=None):
        """Intersecting triangles of two objects: number and the points."""
        o = self.b[a]
        if shift is not None:
            o = fcl.CollisionObject(o.collision_geometry if hasattr(o, "collision_geometry") else model(*self.M[a]), fcl.Transform(np.asarray(shift, float)))
        q, r = fcl.CollisionRequest(num_max_contacts=400, enable_contact=True), fcl.CollisionResult()
        k = fcl.collide(o, self.b[b], q, r)
        return k, np.array([c.pos for c in r.contacts]) if k else np.zeros((0, 3))

    def gap(self, a, b):
        r = fcl.DistanceResult()
        return float(fcl.distance(self.b[a], self.b[b], fcl.DistanceRequest(), r))


def inside(p, t, dirs=((0.31, 0.52, 0.79), (-0.63, 0.44, 0.64), (0.27, -0.78, 0.56))):
    """Is p enclosed by the triangles t? Odd number of crossings along three rays (meshes that are open somewhere fail one of them)."""
    a, e, f = t[:, 0], t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
    for d in np.array(dirs):
        h = np.cross(d, f)
        k = np.einsum("ij,ij->i", e, h)
        with np.errstate(divide="ignore", invalid="ignore"):
            u = ((p - a) * h).sum(1) / k
            q = np.cross(p - a, e)
            v, r = (q @ d) / k, np.einsum("ij,ij->i", f, q) / k
        if ((u >= 0) & (v >= 0) & (u + v <= 1) & (r > 0)).sum() % 2 == 0:
            return False
    return True


def overlaps(W, names):
    bad, seen, ok = [], 0, 0
    for a in names:
        for b in W.near(a):
            if b <= a:
                continue
            seen += 1
            k, p = W.hit(a, b)
            if not k:                                        # surfaces apart: is one hidden inside the other?
                for x, y in ((a, b), (b, a)):
                    if not y.startswith(ROOMS) and (W.box[x][0] >= W.box[y][0]).all() and (W.box[x][1] <= W.box[y][1]).all() and not allowed(a, b) and inside(W.M[x][0][0], W.M[y][0][W.M[y][1]]):
                        bad.append((x, "inside " + y, 0, W.M[x][0][0].round(3).tolist(), [0, 0, 0]))
                continue
            if allowed(a, b):
                ok += 1
                continue
            e = p.max(0) - p.min(0)
            bad.append((a, b, k, p.mean(0).round(3).tolist(), (1e3 * e).round(1).tolist()))
    return bad, seen, ok


def support(W, names, soft):
    out = []
    for n in names:
        if n.startswith(GROUNDLIKE) or n in soft:
            continue
        g = min([W.gap(n, k) for k in W.near(n, 0.05) if k not in soft or n.startswith(("plant", "tree"))] or [9.0])
        out.append((g, n))
    return sorted(out, reverse=True)


def zones(M):
    """Places where picture and physics are compared: the square, and of the quarter (quarter.py) the market lane and the passage once they are built."""
    import campus as C
    x0, x1, (y0, y1) = -4, 26, L.CORRIDOR
    Z = [dict(name="square", top=1.6, G=[g for g in C.geoms() if g["solid"]], box=(x0, x1, y0, y1), floor=L.ground, skip=("house", "ceiling", "park", "pavement_far", "planter_bed", "prop_twigs"), hide=("house", "park", "ceiling", "earth"),
              ground=("street", "kerb", "gutter", "pavement", "square", "stair", "ramp", "paving", "patch", "setts", "sett", "pave"))]
    import quarter as Q
    S = {g["name"]: g for g in Q.solids()}                    # there up to 1.1 m: the robot is 0.64 m high
    H = [g for g in Z[0]["G"] if g["name"] not in S and g["name"].startswith("block_")]
    for g in S.values():                                      # nothing gets over a stall or the fence: what stands on them counts as part of them
        if g["name"].startswith(("stall", "site_")) and g["type"] == "box":
            H.append(dict(g, pos=[g["pos"][0], g["pos"][1], g["pos"][2] + 1.5], size=[g["size"][0], g["size"][1], g["size"][2] + 1.5], solid=True))
    for n, q in (("lane", Q.LANE), ("passage", Q.PASS)):
        if n in M:
            g = S[n]
            Z.append(dict(name=n, top=1.1, G=[dict(k, solid=True) for k in S.values()], over=H, box=(q["x0"] + 0.4, q["x1"] - 0.1, q["y0"] - 0.02, q["y1"] + 0.02), skip=("ceiling", "park", "earth"), hide=("park", "ceiling", "earth"),
                          ground=("lane", "passage", "cable_bridge", "yard"), floor=lambda x, y, g=g: g["pos"][2] + g["size"][2] / np.cos(g["pitch"]) - np.tan(g["pitch"]) * (np.asarray(x) - g["pos"][0])))
    if "zebra_kerbs" in M:                                    # the crossing: against the solids of the simulation in which the robot walks the quarter
        sys.path.append(os.path.join(HERE, "..", "..", "autonomy"))
        import quarterworld as QW
        a, b = Q.ZEBRA["y"] - Q.ZEBRA["w"] / 2, Q.ZEBRA["y"] + Q.ZEBRA["w"] / 2
        with open(os.path.join(HERE, "quarter.json")) as f:
            G = [g for g in QW.geometry(json.load(f), True)[0] if abs(g["pos"][1] - Q.ZEBRA["y"]) - max(g["size"]) < 4.0]

        def floor(x, y):
            t = np.maximum(np.asarray(x) - L.X_KERB, L.X_OPP - np.asarray(x))
            return np.where(t < 0, 0.0, np.where((y > a) & (y < b), np.minimum(L.Z1, Q.ZEBRA["drop"] + (L.Z1 - Q.ZEBRA["drop"]) * t / 0.8), L.Z1))
        Z.append(dict(name="crossing", top=1.1, G=G, box=(L.X_OPP - 1.6, L.X_KERB + 1.6, a - 0.6, b + 0.6), skip=("park", "earth", "house"), hide=("park", "earth"), floor=floor,
                      ground=("zebra", "street", "kerb", "gutter", "pavement", "pave", "sett", "opposite", "far")))
    return Z


def physics(M, soft, zone, part):
    """part 0 .. PARTS - 1: signed distance of the visible points of every PARTS-th object to the union of the collision shapes (positive: the visible point
    sticks out); part -1: the other way round."""
    import campus as C
    G, (x0, x1, y0, y1), floor = zone["G"], zone["box"], zone["floor"]
    own = len(G)
    G = G + zone.get("over", [])
    P, T = np.array([g["pos"] for g in G]), [g["type"] for g in G]
    R = np.array([L._mat(C.quat(g)) for g in G])
    rad = np.array([np.linalg.norm(g["size"]) if t == "box" else sum(g["size"]) for g, t in zip(G, T)])

    def sdf(X):
        best = np.full(len(X), 9.0)
        for i, g in enumerate(G):
            m = np.linalg.norm(X - P[i], axis=1) < rad[i] + 0.10
            if not m.any():
                continue
            q, s = (X[m] - P[i]) @ R[i], g["size"]
            if T[i] == "box":
                e = np.abs(q) - s
                d = np.linalg.norm(np.maximum(e, 0), axis=1) + np.minimum(e.max(1), 0)
            elif T[i] == "cylinder":
                e = np.stack([np.hypot(q[:, 0], q[:, 1]) - s[0], np.abs(q[:, 2]) - s[1]], 1)
                d = np.linalg.norm(np.maximum(e, 0), axis=1) + np.minimum(e.max(1), 0)
            elif T[i] == "capsule":
                z = np.clip(q[:, 2], -s[1], s[1])
                d = np.linalg.norm(q - np.stack([0 * z, 0 * z, z], 1), axis=1) - s[0]
            else:
                d = np.linalg.norm(q, axis=1) - s[0]
            best[m] = np.minimum(best[m], d)
        return best
    rows = []
    for n, (v, f) in list(M.items())[part::PARTS] if part >= 0 else ():
        r = np.random.default_rng(sum(map(ord, n)))
        # not compared: what gives way (leaves, loose soil and bark in the planters, dry twigs in the vase) and what the robot cannot get near
        if n in soft or n.endswith(("_bed", "_joints", "_mortar")) or n.startswith(zone["skip"]) and not n.startswith("passage"):
            continue
        t = v[f]
        c = t.mean(1)
        nn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        a = np.linalg.norm(nn, axis=1) / 2
        z0 = floor(c[:, 0], c[:, 1])
        k = (c[:, 1] > y0) & (c[:, 1] < y1) & (c[:, 0] > x0) & (c[:, 0] < x1) & (t[..., 2].min(1) < z0 + zone["top"]) & (c[:, 2] > z0 - 0.03) & (a > 0)
        if n in ("pavement_slabs", "square_slabs", "stairs", "ramp", "kerb", "setts", "street", "gutter", "drain", "lobby_floor", "lobby_mat", "street_patch", "manhole", "lane", "passage", "zebra_kerbs", "zebra_stripes", "kerb_opposite"):
            k &= nn[:, 2] / np.maximum(2 * a, 1e-12) > (0.5 if n not in ("stairs", "kerb") else -1)       # what a wheel can touch; the inside of the joints does not count
        if k.sum() == 0:
            continue
        i = r.choice(np.flatnonzero(k), 3000, p=a[k] / a[k].sum())
        w = r.dirichlet((1, 1, 1), len(i))
        X = (t[i] * w[..., None]).sum(1)
        X = X[X[:, 2] < floor(X[:, 0], X[:, 1]) + zone["top"]]
        if len(X) == 0:
            continue
        d = sdf(X) * 1e3
        rows.append((n, float(np.percentile(d, 99)), float(d.max()), float(np.percentile(d, 1)), float(np.median(np.abs(d))), X[d.argmax()].round(3).tolist()))
    # the other way round: no invisible obstacle. Points on the free surface of the collision shapes, distance to the visible surface.
    if part >= 0:
        return rows
    from scipy.spatial import cKDTree
    r, back = np.random.default_rng(0), []
    A, B, N = [], [], []
    for i, g in enumerate(G[:own]):
        s, c = np.array(g["size"]), P[i]
        if not (x0 < c[0] < x1 and y0 - 0.5 < c[1] < y1 + 0.5) or rad[i] > 4 or (g["name"].startswith(zone["ground"]) and not g["name"].startswith("stairside")):
            continue
        m = 260
        if T[i] == "box":
            a = np.array([s[1] * s[2], s[0] * s[2], s[0] * s[1]])
            ax = r.choice(3, m, p=a / a.sum())
            q = r.uniform(-1, 1, (m, 3)) * s
            e = np.where(r.random(m) < 0.5, -1.0, 1.0)
            q[np.arange(m), ax] = e * s[ax]
            nn = np.zeros((m, 3))
            nn[np.arange(m), ax] = e
        elif T[i] == "cylinder":
            th, top = r.uniform(0, 2 * np.pi, m), r.random(m) < s[0] / (s[0] + 2 * s[1])
            rr = np.where(top, s[0] * np.sqrt(r.random(m)), s[0])
            e = np.where(r.random(m) < 0.5, -1.0, 1.0)
            q = np.stack([rr * np.cos(th), rr * np.sin(th), np.where(top, e * s[1], r.uniform(-1, 1, m) * s[1])], 1)
            nn = np.where(top[:, None], np.stack([0 * e, 0 * e, e], 1), np.stack([np.cos(th), np.sin(th), 0 * th], 1))
        elif T[i] == "capsule":
            u = r.normal(0, 1, (m, 3))
            nn = u / np.linalg.norm(u, axis=1)[:, None]
            q = nn * s[0] + np.stack([0 * u[:, 0], 0 * u[:, 0], np.where(u[:, 2] > 0, 1, -1) * r.uniform(0, 1, m) * s[1]], 1)
        else:
            u = r.normal(0, 1, (m, 3))
            nn = u / np.linalg.norm(u, axis=1)[:, None]
            q = nn * s[0]
        A.append(q @ R[i].T + c)
        N.append(nn @ R[i].T)
        B.append(np.full(m, i))
    if not A:
        return back
    A, B, N = np.concatenate(A), np.concatenate(B), np.concatenate(N)
    under = (N[:, 2] < -0.9) & (A[:, 2] < floor(A[:, 0], A[:, 1]) + 0.08)                               # undersides that nothing can reach
    free = ~under & (sdf(A + 0.002 * N) > 0.0015) & (A[:, 2] > floor(A[:, 0], A[:, 1]) + 0.004) & (A[:, 2] < floor(A[:, 0], A[:, 1]) + 1.6)
    A, B = A[free], B[free]
    F, S, own, count, near = [], [], [], 0, cKDTree(A)
    for n, (v, f) in M.items():                              # object by object, and of the samples only those within 0.6 m of a point asked about: no limit is above 0.36 m
        if n in soft or n.startswith(zone["hide"]) or n in FLOOR:
            continue
        t = v[f].astype(np.float32)
        c = t.mean(1)
        k = (c[:, 1] > y0 - 1) & (c[:, 1] < y1 + 1) & (c[:, 0] > x0 - 1) & (c[:, 0] < x1 + 1) & (c[:, 2] < 3.2)
        k |= (t.max(1) - t.min(1)).max(1) > 0.8
        t = t[k]
        m = np.clip(np.ceil(np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) / 2 / 2.0e-4), 1, 30000).astype(int)       # one sample per two square centimetres
        for q in np.array_split(np.arange(len(t)), int(m.sum() // 4000000) + 1):
            o = np.repeat(q, m[q])
            x = np.einsum("nk,nkc->nc", r.dirichlet((1, 1, 1), len(o)).astype(np.float32), t[o]) if len(o) else np.zeros((0, 3), np.float32)
            e = np.isfinite(near.query(x, distance_upper_bound=0.6)[0]) if len(o) else np.zeros(0, bool)
            S.append(x[e])
            own.append(o[e] + count)
        F.append(t)
        count += len(t)
    F, S, own = np.concatenate(F), np.concatenate(S), np.concatenate(own)
    tree = cKDTree(S, balanced_tree=False)
    _, j = tree.query(A, k=12)
    best = np.full(len(A), 9.0)
    for q in range(j.shape[1]):
        best = np.minimum(best, tri_dist(A, F[own[j[:, q]]]))
    for g in sorted({G[i]["name"].rstrip("0123456789").rstrip("_") for i in set(B)}):
        m = np.array([G[i]["name"].rstrip("0123456789").rstrip("_") == g for i in B])
        back.append((g, float(np.percentile(best[m], 99) * 1e3), float(best[m].max() * 1e3), int(m.sum()), A[m][best[m].argmax()].round(3).tolist()))
    return back


CARRIED = dict(bridge="planks from bank to bank over the brook", culvert="slab from bank to bank over the brook")          # nothing below on purpose


def hollow():
    """Ground one can walk on with air under its edge: [(name, gap in m, place)]. Along the edge of every solid of the ground: is there free space
    under it, outside and inside, down to something lower? A LiDAR looks in there, a ball rolls in. All solids of square and quarter."""
    sys.path.append(os.path.join(HERE, "..", "..", "autonomy"))
    import quarterworld as QW
    import quarter as Q
    with open(os.path.join(HERE, "quarter.json")) as f:
        G, ground = QW.geometry(json.load(f), False)
    B = [g for g in G if g["type"] == "box"]
    P, S, R = np.array([g["pos"] for g in B]), np.array([g["size"] for g in B]), np.array([QW._axes(g) for g in B])
    lo, hi = P - np.einsum("nij,nj->ni", np.abs(R), S), P + np.einsum("nij,nj->ni", np.abs(R), S)

    def solid(X):                                             # inside any box, or in the soil of the park
        out = np.zeros(len(X), bool)
        for i in np.flatnonzero(((lo < X.max(0)) & (hi > X.min(0))).all(1)):
            out |= (np.abs((X - P[i]) @ R[i]) < S[i] - 1e-4).all(1)
        x, y, z = X.T
        return out | (z < np.where((x > Q.PARK["x0"]) & (x < Q.PARK["x1"]) & (y > Q.PARK["y0"]) & (y < Q.PARK["y1"]), Q.park_z(x, y), -0.02))
    out = []
    for i, g in enumerate(B):
        if g["name"] not in ground or min(S[i][:2]) < 0.1 or any(g["name"].startswith(k) for k in CARRIED):
            continue
        sx, sy, sz = S[i]
        for ax, sg in ((0, -1), (0, 1), (1, -1), (1, 1)):
            n = max(2, int(2 * S[i][1 - ax] / 0.2))
            q = np.zeros((n, 3))
            q[:, 1 - ax] = np.linspace(-1, 1, n) * (S[i][1 - ax] - 0.04)
            q[:, ax] = sg * S[i][ax]
            q[:, 2] = -sz * np.sign(R[i][2, 2])
            E, d = q @ R[i].T + P[i], R[i][:, ax] * sg * np.array([1, 1, 0]) * 0.05
            ok = np.ones(n, bool)
            for h in (0.01, 0.03, 0.05):                      # 50 mm of air under the edge, outside and inside
                ok &= ~solid(E + d - (0, 0, h)) & ~solid(E - d - (0, 0, h))
            if ok.any():
                k = int(np.flatnonzero(ok)[0])
                out.append((g["name"], int(ok.sum()), n, E[k].round(2).tolist()))
    return out


def tri_dist(p, t):
    """Distance of point p[i] to triangle t[i]."""
    a, ab, ac = t[:, 0], t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
    dot = lambda u, v: np.einsum("ij,ij->i", u, v)                                                         # noqa: E731
    n = np.cross(ab, ac)
    nn = np.maximum(dot(n, n), 1e-30)
    ap = p - a
    v = dot(np.cross(ap, ac), n) / nn
    w = dot(np.cross(ab, ap), n) / nn
    d = np.where((v >= 0) & (w >= 0) & (v + w <= 1), np.abs(dot(ap, n)) / np.sqrt(nn), 9.0)
    for i in range(3):                                       # edges
        q, e = t[:, i], t[:, (i + 1) % 3] - t[:, i]
        k = np.clip(dot(p - q, e) / np.maximum(dot(e, e), 1e-30), 0, 1)
        d = np.minimum(d, np.linalg.norm(p - q - e * k[:, None], axis=1))
    return d


def _part(k, i):
    return physics(JOB["M"], JOB["soft"], JOB["zones"][k], i)


def _pairs(i):
    return overlaps(JOB["W"], JOB["names"][i::PARTS])


def main(path=os.path.join(HERE, "out", "visible.npz"), full=""):
    t = time.time()
    was, now = json.loads(str(np.load(path)["state"])) if "state" in np.load(path).files else {}, L.stamp()
    old = [k for k in now if was.get(k) != now[k]]
    print("0 state     meshes and collision shapes from the same files:", ", ".join(f"{k} {v}" for k, v in now.items()) if not old else "NO")
    for k in old:
        print(f"    {k}: collision shapes from {now[k]}, meshes from {was.get(k, 'unknown')} <-- build and export again")
    if old:
        print("RESULT FAIL two different states, nothing compared")
        return True
    names, M, dyn, soft = load(path)
    Z, fork = zones(M), multiprocessing.get_context("fork")
    jobs = int(os.environ.get("JOBS", min(4, os.cpu_count())))                                            # the same points whatever the number of processes
    JOB.update(M=M, soft=soft, zones=Z)
    with fork.Pool(jobs) as pool:                            # before the trees of part 1 exist, which take 4 GB
        front = [pool.starmap(_part, [(k, i) for i in range(PARTS)], 1) for k in range(len(Z))]
    with fork.Pool(1, maxtasksperchild=1) as pool:
        back = [pool.apply(_part, (k, -1)) for k in range(len(Z))]
    W = World(M)
    names = [n for n in names if n in W.box]
    JOB.update(W=W, names=names)
    pool = fork.Pool(jobs)
    bad, seen, ok = [sum(q, type(q[0])()) for q in zip(*pool.map(_pairs, range(PARTS), 1))]
    print(f"1 overlap   {len(names)} objects, {seen} pairs tested, {ok} built-in fixtures (roots, stems), {len(bad)} overlaps   [{time.time() - t:.0f} s]")
    for a, b, k, p, e in bad:
        print(f"    {a} x {b}: {k} triangles at {p}, extent mm {e}")
    S = support(W, names, soft)
    loose = [(g, n) for g, n in S if g > 1e-3]
    print(f"2 support   {len(S)} standing, hanging or lying objects, largest gap {1e3 * S[0][0]:.2f} mm, {len(loose)} above 1 mm")
    for g, n in loose:
        print(f"    {n}: {1e3 * g:.1f} mm")
    sys.stdout.flush()
    out = ghost = 0
    for zone, back, rows in zip(Z, back, front):
        rows = sum(rows, [])
        print(f"3 physics   {zone['name']}: visible surface against collision shapes near the route, mm (+ sticks out, - lies behind)")
        for n, p99, mx, p1, med, at in sorted(rows, key=lambda q: -q[1]):
            ground = n in ("pavement_slabs", "square_slabs", "stairs", "ramp", "kerb", "street", "gutter", "lobby_floor", "street_patch", "manhole", "setts", "lane", "passage", "zebra_kerbs", "zebra_stripes", "kerb_opposite", "pavement_far")
            flag = p99 > (2.0 if ground else PROUD.get(n, 5.0))
            out += flag
            if flag or full or ground:
                print(f"    {n:18s} 99 % below {p99:6.1f}  largest {mx:6.1f}  median {med:5.1f}  1 % {p1:7.1f} {f'  largest at {at}' if mx > 5 else ''}{' <-- sticks out' if flag else ''}")
        print(f"4 invisible obstacles   {zone['name']}: free collision surface against the visible one, mm, {len(back)} kinds of shapes")
        for n, p99, mx, k, at in sorted(back, key=lambda q: -q[1]):
            flag = p99 > next((v for k, v in GHOST.items() if n.startswith(k) or (k == "table_" and n.startswith("table") and "_" in n)), 25.0)
            ghost += flag
            if flag or full:
                print(f"    {n:18s} 99 % below {p99:6.1f}  largest {mx:6.1f} at {at}{' <-- no visible counterpart' if flag else ''}")
        sys.stdout.flush()
    air = hollow()
    print(f"5 hollow    ground of square and quarter with air under its edge: {len(air)}; not meant: {', '.join(f'{k} ({v})' for k, v in CARRIED.items())}")
    for n, k, m, at in air:
        print(f"    {n}: free below at {k} of {m} places along one edge, first at {at} <-- hollow")
    print("RESULT", "PASS" if not bad and not loose and not out and not ghost and not air else "FAIL", f"{len(bad)} overlaps, {len(loose)} hovering, {out} surfaces outside their collision shape, {ghost} invisible obstacles, {len(air)} hollow slabs")
    print(f"{time.time() - t:.0f} s")
    return bool(bad or loose or out or ghost or air)


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
