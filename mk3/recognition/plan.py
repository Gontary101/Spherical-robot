"""
Which test pictures are taken: where the robot stands, what stands before it, how far, how lit. No Blender; one core, about a minute.

    python3 plan.py <poses.npz> <plan.json> [pictures for tuning] [pictures for the test]
    python3 plan.py drives <poses.npz> <plan.json> [number]            short drives with five views each
    python3 plan.py ways <poses.npz> <plan.json>                       four drives of 10 m along the way of the missions, the scene as it is, people walking in it

Tuning and test use different people, balls, bicycles and places drawn from different seeds. Everything stands on the ground of layout.py, inside nothing
else (5 cm cells of the physics' solids), and at least a quarter of the main thing is in free sight of the lens (rays in the physics world).
"""
import json
import math
import os
import re
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.join(HERE, "..", "demo")
sys.path[:0] = [HERE, DEMO, os.path.join(DEMO, "world")]
import camera as C  # noqa: E402
import campus  # noqa: E402
import layout as L  # noqa: E402

CAST = ["male-adult-07", "female-adult-14", "male-adult-12", "female-adult-05", "male-adult-02", "female-adult-09", "male-adult-08", "female-adult-13"]
POOL = dict(tune=dict(person=["P_" + c for c in CAST[4:]], ball=["x_ball_b"], bicycle=["bike1"], car=["car1"], suitcase=["x_suitcase"], chair=["chair50", "chair60"]),
            test=dict(person=["P_" + c for c in CAST[:4]], ball=["ball0", "x_ball_c"], bicycle=["bike0"], car=["car0"], suitcase=["x_suitcase"], chair=["chair40", "chair41", "armchair0"]))
COVER = ["crate0", "carton0", "cone0"]                      # further things that may stand in the way
MIX = [("person", .44), ("ball", .20), ("bicycle", .10), ("car", .12), ("suitcase", .08), ("chair", .06)]
ZONES = dict(street=(.16, (-3.4, 2.3), (-11.5, 17.5)), pave=(.32, (3.4, 7.2), (-10.0, 11.0)), square=(.36, (10.2, 18.8), (-11.8, 12.2)), lobby=(.16, (20.7, 25.5), (-4.6, 2.2)))
X0, X1, Y0, Y1, CELL = -9.0, 27.0, -13.5, 22.0, 0.05


GROUND = re.compile(r"^(street|kerb|gutter|patch|sett|pave|stair\d+(_t|_e)?$|square|ramp$)")           # as in autonomy/quarterworld.py


class World:
    def __init__(self, poses):
        self.G = campus.geoms()
        self.lib, self.vis = np.load(poses), np.load(os.path.join(DEMO, "world", "out", "visible.npz"))
        self.m = mujoco.MjModel.from_xml_string(f'<mujoco><worldbody>{campus.xml(self.G, part="all")}</worldbody></mujoco>')
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        xs, ys = np.arange(X0, X1, CELL) + CELL / 2, np.arange(Y0, Y1, CELL) + CELL / 2
        self.xs, self.ys = xs, ys
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        self.h = L.ground(gx, gy)
        self.occ, self.solid = np.zeros((2, *self.h.shape), bool)            # solid: what stands on the ground (not the ground itself: slabs, kerbs, ramp)
        for i in range(self.m.ngeom):                       # footprint of every solid that stands above the ground
            p, R, s, t = self.d.geom_xpos[i], self.d.geom_xmat[i].reshape(3, 3), self.m.geom_size[i], self.m.geom_type[i]
            s = {2: [s[0]] * 3, 3: [s[0], s[0], s[1] + s[0]], 5: [s[0], s[0], s[1]]}.get(int(t), list(s))
            if t not in (2, 3, 5, 6):
                continue
            e = np.abs(R) @ np.array(s)
            a, b = [slice(max(0, int((p[k] - e[k] - q0) / CELL)), max(0, int((p[k] + e[k] - q0) / CELL) + 1)) for k, q0 in ((0, X0), (1, Y0))]
            if e[0] * e[1] < 9:
                qx, qy = gx[a, b] - p[0], gy[a, b] - p[1]
                u = np.abs(qx * R[0, 0] + qy * R[1, 0]) <= s[0] + CELL if abs(R[2, 2]) > .98 else True
                v = np.abs(qx * R[0, 1] + qy * R[1, 1]) <= s[1] + CELL if abs(R[2, 2]) > .98 else True
                inside = np.logical_and(u, v)
            else:
                inside = True
            up = (p[2] + e[2] > self.h[a, b] + 0.04) & (p[2] - e[2] < self.h[a, b] + 2.0)
            self.occ[a, b] |= up & inside
            if not GROUND.match(self.m.geom(i).name):
                self.solid[a, b] |= up & inside
        gmax = np.max([np.roll(self.h, k, ax) for ax in (0, 1) for k in (-3, 3)], 0)
        gmin = np.min([np.roll(self.h, k, ax) for ax in (0, 1) for k in (-3, 3)], 0)
        self.occ |= gmax - gmin > 0.03                      # edges, stairs, ramp

    def mesh(self, name, pose=0):
        """Vertices of a thing or a person in the place it has in the files."""
        if name.startswith("P_"):
            return self.lib[f"{name}|{pose}|v"]
        return (self.lib if name.startswith("x_") else self.vis)[name + "|v"]

    def cells(self, P, grow=1):
        i, j = ((P[:, 0] - X0) / CELL).astype(int), ((P[:, 1] - Y0) / CELL).astype(int)
        if i.min() < 2 or j.min() < 2 or i.max() > len(self.xs) - 3 or j.max() > len(self.ys) - 3:
            return None
        q = np.unique(np.stack([i, j], 1), axis=0)
        return np.unique(np.concatenate([q + [a, b] for a in range(-grow, grow + 1) for b in range(-grow, grow + 1)]), axis=0)

    def place(self, name, x, y, turn, r, occ):
        """The thing at x, y turned by `turn`; None if it would stand in something."""
        pose = int(r.integers(0, 6)) if name.startswith("P_") else 0
        v = self.mesh(name, pose)
        if name.startswith(("P_", "x_")):
            c = np.zeros(3)
        else:
            c = np.r_[(v[:, :2].min(0) + v[:, :2].max(0)) / 2, v[:, 2].min()]
        z = float(L.ground(x, y))
        cs, sn = math.cos(turn), math.sin(turn)
        q = v - c
        P = np.stack([x + cs * q[:, 0] - sn * q[:, 1], y + sn * q[:, 0] + cs * q[:, 1], z + q[:, 2]], 1)
        k = self.cells(P[P[:, 2] < z + 1.9])
        if k is None or occ[k[:, 0], k[:, 1]].any():
            return None
        return dict(obj=name, pose=pose, centre=[round(float(a), 5) for a in c], at=[round(float(a), 4) for a in (x, y, z)], turn=round(turn, 4)), P, k

    def seen(self, o, P, r, n=40):
        """Share of points of a thing that no fixed solid hides from the lens."""
        q, ok = P[r.integers(0, len(P), n)], 0
        gid = np.zeros(1, np.int32)
        for p in q:
            v = p - o
            d = np.linalg.norm(v)
            t = mujoco.mj_ray(self.m, self.d, o, v / d, None, 1, -1, gid)
            ok += t < 0 or t > d - 0.12
        return ok / n


def picture(w, i, split, seed):
    r = np.random.default_rng([seed, i])
    pool = POOL[split]
    names = [m[0] for m in MIX]
    main = names[int(np.searchsorted(np.cumsum([m[1] for m in MIX]), (i * 0.6180339887 + seed * .1) % 1.0))]      # evenly spread
    for _ in range(4000):
        zs = list(ZONES)
        zone = zs[int(r.choice(len(zs), p=[ZONES[z][0] for z in zs]))]
        if zone == "lobby" and main in ("car", "bicycle"):
            continue
        if main == "car" and zone != "street":
            zone = "street" if r.random() < .8 else "pave"
        _, (xa, xb), (ya, yb) = ZONES[zone]
        x, y, yaw = r.uniform(xa, xb), r.uniform(ya, yb), r.uniform(-math.pi, math.pi)
        a = np.linspace(0, 2 * math.pi, 12, endpoint=False)
        k = w.cells(np.stack([x + .4 * np.cos(a), y + .4 * np.sin(a)], 1), 0)
        ij = (int((x - X0) / CELL), int((y - Y0) / CELL))
        if k is None or w.occ[k[:, 0], k[:, 1]].any() or w.occ[ij]:
            continue
        pitch = float(np.clip(r.normal(0, math.radians(1.2)), -.05, .05))
        ground = float(L.ground(x, y))
        R, o = C.pose(x, y, ground, yaw, pitch)
        occ, items = w.occ.copy(), []
        occ[k[:, 0], k[:, 1]] = True
        lo, hi = (2.6, 10) if main == "car" else (1.0, 10)
        u = r.random()
        d = lo * (hi / lo) ** u
        b = yaw + math.radians(r.uniform(-15, 15) * (1 if d > 2 else .5))
        used = set()

        def put(cls, name, d, b, tries=12):
            for _ in range(tries):
                turn = r.uniform(-math.pi, math.pi) if cls != "car" or r.random() < .3 else r.choice([0, math.pi]) + r.normal(0, .1)
                q = w.place(name, o[0] + d * math.cos(b), o[1] + d * math.sin(b), turn, r, occ)
                if q:
                    q[0].update(cls=cls, dist=round(d, 3))
                    occ[q[2][:, 0], q[2][:, 1]] = True
                    used.add(name)
                    return q
        q = put(main, str(r.choice(pool[main])), d, b)
        if not q or w.seen(o, q[1], r) < (.25 if r.random() < .4 else .7):
            continue
        items.append(q[0])
        if d > 1.8 and r.random() < .38:                    # something half in front of it
            c = str(r.choice(["person", "chair", "bicycle", "suitcase", "cover", "cover"]))
            n = str(r.choice(COVER)) if c == "cover" else str(r.choice(pool[c]))
            if n not in used and not (zone == "lobby" and c == "bicycle"):
                f = r.uniform(.4, .8)
                q = put(c, n, d * f, b + r.choice([-1, 1]) * r.uniform(.05, .35) / (d * f))
                if q:
                    items.append(q[0])
        for _ in range(int(r.integers(1, 4))):              # and others in the field of view
            c = str(r.choice(["person", "person", "ball", "suitcase", "bicycle", "chair"]))
            n = str(r.choice(pool[c]))
            if n in used or (zone == "lobby" and c == "bicycle"):
                continue
            q = put(c, n, math.exp(r.uniform(math.log(1.3), math.log(10))), yaw + math.radians(r.uniform(-19, 19)))
            if q:
                items.append(q[0])
        return dict(id=f"{split[:2]}{i:03d}", split=split, zone=zone, main=main, sun=bool(r.random() < .55), x=round(x, 4), y=round(y, 4), ground=round(ground, 4), yaw=round(yaw, 5), pitch=round(pitch, 5),
                    yaw_rate=round(float(r.normal(0, .25)), 4), pitch_rate=round(float(r.normal(0, .1)), 4), mount="built", items=items)
    raise RuntimeError("no place found")


def drives(poses, out, n=13, views=5, step=0.3, seed=37):
    """n short drives: the robot goes straight on, a picture every `step` m; people in a walking pose go on by a quarter of a stride each time."""
    w, D, i = World(poses), [], 0
    size = dict(person=.45, ball=.2, bicycle=1.0, car=2.4, suitcase=.45, chair=.5)
    while len(D) < n and i < 400:
        p, r = picture(w, i, "test", seed), np.random.default_rng([seed, i, 5])
        i += 1
        if p["zone"] == "lobby" or p["items"][0]["dist"] < 2.4 or sum(q["main"] == p["main"] for q, *_ in D) >= max(2, round(n * dict(MIX)[p["main"]])):
            continue
        V, yaw, x, y = [], p["yaw"], p["x"], p["y"]
        walk = {it["obj"]: it["cls"] == "person" and it["pose"] < 4 for it in p["items"]}
        for k in range(views):
            if k:
                x, y, yaw = x + step * math.cos(yaw), y + step * math.sin(yaw), yaw + float(r.normal(0, .03))
            c = w.cells(np.stack([x + .4 * np.cos(np.linspace(0, 6.28, 12)), y + .4 * np.sin(np.linspace(0, 6.28, 12))], 1), 0)
            I = []
            for it in p["items"]:
                it = dict(it, at=list(it["at"]))
                if k and walk[it["obj"]]:
                    was = next(q for q in V[-1]["items"] if q["obj"] == it["obj"])
                    a, b = was["at"][0] + step * math.cos(it["turn"]), was["at"][1] + step * math.sin(it["turn"])
                    e = w.cells(np.array([[a, b]]), 6)
                    if e is None or w.occ[e[:, 0], e[:, 1]].any() or any(math.hypot(a - o["at"][0], b - o["at"][1]) < .3 + size.get(o["cls"], .4) for o in p["items"] + I if o["obj"] != it["obj"]):
                        walk[it["obj"]] = False
                        it.update(at=was["at"], pose=was["pose"])
                    else:
                        it.update(at=[round(a, 4), round(b, 4), round(float(L.ground(a, b)), 4)], pose=(was["pose"] + 1) % 4)
                elif k:
                    was = next(q for q in V[-1]["items"] if q["obj"] == it["obj"])
                    it.update(at=was["at"], pose=was["pose"])
                I.append(it)
            if c is None or w.occ[c[:, 0], c[:, 1]].any() or any(math.hypot(x - o["at"][0], y - o["at"][1]) < .45 + size.get(o["cls"], .4) for o in I):
                break
            g = float(L.ground(x, y))
            for it in I:
                it["dist"] = round(math.hypot(it["at"][0] - x, it["at"][1] - y), 3)
            V.append(dict(p, id=f"dr{10 * len(D) + k:03d}", drive=len(D), view=k, x=round(x, 4), y=round(y, 4), ground=round(g, 4), yaw=round(yaw, 5), pitch=round(float(np.clip(p["pitch"] + r.normal(0, .006), -.05, .05)), 5),
                          yaw_rate=round(float(r.normal(0, .25)), 4), pitch_rate=round(float(r.normal(0, .1)), 4), items=I))
        if len(V) == views:
            D.append((p, V))
    json.dump([v for _, V in D for v in V], open(out, "w"))
    print(len(D), "drives from", i, "tries;", [(p["main"], p["zone"], "sun" if p["sun"] else "shade", round(p["items"][0]["dist"], 1), len(p["items"]), "walking " + str(sum(it["cls"] == "person" and V[0]["items"][j]["at"] != V[-1]["items"][j]["at"] for j, it in enumerate(p["items"])))) for p, V in D])


# corner points from the robot's own map planner (autonomy, planner.Atlas) for the missions daily_round, no_stairs, lost_ball; round the chairs, which its map does not hold
WAYS = [("bookshop to the ramp", True, [(6.9, 13.2), (8.25, 11.85), (8.45, 11.05), (8.45, 8.65), (8.55, 7.85), (8.55, 6.25), (8.25, 5.45), (8.05, 4.65), (8.85, 3.85), (9.65, 3.65), (12.05, 3.65)]),
        ("ramp to the library door", True, [(9.65, 3.65), (12.85, 3.65), (13.65, 3.45), (14.45, 3.35), (15.25, 2.65), (16.0, 2.4), (16.77, 1.75), (16.77, .9), (17.6, .45), (18.2, -.55), (18.85, -1.25), (19.65, -1.25), (21.25, -1.45)]),
        ("pavement from the crossing", False, [(4.35, -5.35), (4.35, -4.55), (4.45, -3.75), (4.45, 6.65)]),
        ("cafe to the pavement, dusk", False, [(15.1, 2.1), (14.95, 2.9), (14.55, 3.35), (13.75, 3.65), (9.75, 3.65), (8.95, 3.45), (8.15, 2.85), (7.35, 2.05), (6.65, 1.25), (6.65, -.35)])]


def ways(poses, out, length=10.0, step=0.3, seed=71):
    """The robot goes 10 m along the way at 1 m/s, a picture every 0.3 s. Two people walk on the lines of layout.PEOPLE, two stand together, one with a suitcase; a ball lies somewhere, each to be seen in at least 5 pictures;
    everything else is where the scene has it."""
    w, D = World(poses), []
    for n, (name, sun, Q) in enumerate(WAYS):
        r = np.random.default_rng([seed, n])
        Q = np.array(Q, float)
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(Q, axis=0).T))]
        at = lambda d: np.array([np.interp(d, s, Q[:, 0]), np.interp(d, s, Q[:, 1])])                 # noqa: E731
        S = np.arange(0, length + 1e-6, step)
        P = np.array([(at(max(d - .4, 0)) + at(d) + at(d + .4)) / 3 for d in S])                       # (corners rounded)
        way = np.array([math.atan2(*(at(min(d + .6, s[-1])) - at(max(d - .1, 0)))[::-1]) for d in S])
        yaw = np.unwrap(way)
        for _ in range(3):
            yaw[1:-1] = (yaw[:-2] + yaw[1:-1] + yaw[2:]) / 3
        for k, p in enumerate(P):
            c = w.cells(np.stack([p[0] + .33 * np.cos(np.linspace(0, 6.28, 16)), p[1] + .33 * np.sin(np.linspace(0, 6.28, 16))], 1), 0)
            if c is None or w.solid[c[:, 0], c[:, 1]].any():
                raise ValueError(f"{name}: the robot would touch something at {p}")
        occ, extra = w.occ.copy(), []
        gap = lambda q: float(np.min(np.hypot(*(P - q).T)))                                          # noqa: E731

        def shown(q, far=8.0, free=.6):
            """In how many pictures it lies well inside the field of view, less than `far` away and behind nothing."""
            d, a = np.hypot(*(q - P).T), np.arctan2(*(q - P).T[::-1])
            v = [k for k in np.flatnonzero((d > 1.0) & (d < far)) if abs(math.remainder(a[k] - yaw[k], 2 * math.pi)) < math.radians(17)]
            z, m = float(L.ground(*q)), 0
            for k in v:
                o = C.pose(*P[k], float(L.ground(*P[k])), yaw[k])[1]
                m += w.seen(o, np.array([[*q, z + h] for h in (.1, .2, .4, .6)]), r, 8) > free
            return m

        def stand(cls, obj, q, turn, pose=None):
            for _ in range(20 if cls == "person" else 1):
                e = w.place(obj, *q, turn, r, occ)
                if e and (pose is None or e[0]["pose"] in pose):
                    occ[e[2][:, 0], e[2][:, 1]] = True
                    return dict(e[0], cls=cls)
        cast = [f"P_{c}" for c in r.permutation(CAST[:4])]
        for _ in range(20000):                               # two who talk, 0.9 to 1.3 m apart, 0.9 to 4 m beside the way
            k = int(r.integers(8, len(S) - 6))
            c = P[k] + r.uniform(-4, 4, 2)
            a, d = r.uniform(0, math.pi), r.uniform(.9, 1.3) / 2
            u = d * np.array([math.cos(a), math.sin(a)])
            if not all(.9 < gap(q) < 4 for q in (c - u, c + u)) or min(shown(c - u), shown(c + u)) < 5:
                continue
            keep = occ.copy()
            A, B = stand("person", cast[0], c - u, a, (4, 5)), stand("person", cast[1], c + u, a + math.pi, (4, 5))
            if A and B:
                extra += [A, B]
                break
            occ = keep
        for _ in range(2000):
            q = np.array(extra[1]["at"][:2]) + .5 * np.array([math.cos(a := r.uniform(-math.pi, math.pi)), math.sin(a)])
            e = gap(q) > .8 and stand("suitcase", "x_suitcase", q, r.uniform(-math.pi, math.pi))
            if e:
                extra.append(e)
                break
        for _ in range(2000):
            q = P[int(r.integers(8, len(S)))] + r.uniform(-4, 4, 2)
            e = gap(q) > .6 and shown(q, 6.0) >= 5 and stand("ball", "x_ball_c", q, 0.0)
            if e:
                extra.append(e)
                break
        lines = []                                           # the two lines that come nearest to the way; who walks there passes the robot half way or so
        for q in L.PEOPLE:
            X = np.array(q["path"], float)
            t = np.r_[0, np.cumsum(np.hypot(*np.diff(X, axis=0).T))]
            z = np.arange(0, t[-1], .05)
            Y = np.c_[np.interp(z, t, X[:, 0]), np.interp(z, t, X[:, 1])]
            m = np.hypot(*(Y[:, None] - P[None, 6:]).transpose(2, 0, 1))
            lines.append((float(m.min()), q["v"], z, Y, np.unravel_index(np.argmin(m), m.shape)))
        walk = []
        for obj, (_, v, z, Y, (i, k)) in zip(cast[2:], sorted(lines, key=lambda q: q[0])[:2]):
            sg = 1 if r.random() < .5 else -1
            walk.append((obj, v, z, Y, sg, z[i] - sg * v * step * (k + 6 + r.integers(-3, 4))))      # position on the line at the first picture
        stopped = {}
        for k, p in enumerate(P):
            I = [dict(e) for e in extra]
            for obj, v, z, Y, sg, z0 in walk:
                q = z0 + sg * v * step * k
                if not 0 <= q < z[-1]:
                    continue
                i = int(q / .05)
                a = Y[i]
                h = Y[min(i + 4, len(Y) - 1)] - Y[max(i - 4, 0)]
                if np.hypot(*(a - p)) < .75 or any(math.dist(a, e["at"][:2]) < .6 for e in I):       # they stop for the robot
                    a, h = stopped.get(obj, (a, h))
                    if np.hypot(*(a - p)) < .6 or any(math.dist(a, e["at"][:2]) < .5 for e in I):
                        continue
                stopped[obj] = a, h
                turn = math.atan2(h[1], h[0]) + (0 if sg > 0 else math.pi)
                I.append(dict(obj=obj, cls="person", pose=k % 4, centre=[0.0, 0.0, 0.0], at=[round(float(a[0]), 4), round(float(a[1]), 4), round(float(L.ground(*a)), 4)], turn=round(math.remainder(turn, 2 * math.pi), 4)))
            for e in I:
                e["dist"] = round(math.dist(e["at"][:2], p), 3)
            D.append(dict(id=f"dr{200 + len(D)}", split="test", zone=name, main="way", sun=sun, x=round(float(p[0]), 4), y=round(float(p[1]), 4), ground=round(float(L.ground(*p)), 4), yaw=round(math.remainder(float(yaw[k]), 2 * math.pi), 5),
                          pitch=round(float(np.clip(r.normal(0, .012), -.05, .05)), 5), yaw_rate=round(float(r.normal(0, .25)), 4), pitch_rate=round(float(r.normal(0, .1)), 4), mount="built", items=I, drive=20 + n, view=k))
        V = [q for q in D if q["drive"] == 20 + n]
        print(name, len(V), "views,", "sun" if sun else "shade", "| walkers in", [sum(any(e["obj"] == o[0] for e in q["items"]) for q in V) for o in walk], "| standing", [(e["cls"], *e["at"][:2], "shown in", shown(np.array(e["at"][:2]))) for e in extra], flush=True)
    json.dump(D, open(out, "w"))


def main(poses, out, n_tune=48, n_test=156):
    w = World(poses)
    P = [picture(w, i, "tune", 11) for i in range(int(n_tune))] + [picture(w, i, "test", 23) for i in range(int(n_test))]
    near = [p for p in P if p["split"] == "test" and p["zone"] != "lobby" and p["main"] == "person" and p["items"][0]["dist"] < 3.6][:18]
    P += [dict(p, id=m[:2] + p["id"][2:], split="mount", mount=m) for m in ("level", "mast") for p in near]       # the same scenes seen from two other places
    json.dump(P, open(out, "w"))
    import collections
    for s in ("tune", "test"):
        Q = [p for p in P if p["split"] == s]
        print(s, len(Q), dict(collections.Counter(p["zone"] for p in Q)), "sun", sum(p["sun"] for p in Q))
        for c in [m[0] for m in MIX]:
            d = [i["dist"] for p in Q for i in p["items"] if i["cls"] == c]
            print("  ", c, len(d), np.histogram(d, [1, 2, 3.5, 6, 10.1])[0])


if __name__ == "__main__":
    f = dict(drives=drives, ways=ways).get(sys.argv[1])
    f(sys.argv[2], sys.argv[3], *map(int, sys.argv[4:])) if f else main(*sys.argv[1:])
