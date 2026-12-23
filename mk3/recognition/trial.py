"""
"Follow me" and "the lost ball" in the quarter, with recognition and without. The robot's own software from ../autonomy (nothing changed there), kinematic
surrogate, no pictures: what the camera would have reported comes from sensor.py.

    python3 trial.py follow <out.jsonl> <with | without | perfect | oracle> <light> <seeds a-b> [stops]
    python3 trial.py ball   <out.jsonl> <with | without | perfect> <light> <seeds a-b>
    python3 trial.py posts  <out.jsonl> <without | with | posts> night <seeds a-b>
    python3 trial.py table  <files>                                                        the table of "follow me"
    python3 trial.py <mission> <out.jsonl> <with | without> <light> <seeds a-b>             first_aid, no_stairs ...: what the caution costs

follow: the person walks 32 m along the pavement from the crossing to the bookshop (LEG=cafe: from the library past the cafe tables, as in missions.json) on the ways of the map. stops: three times on the way they stand still for 8 to 20 s (assumed: a
window, a talk, a telephone), while other people walk past. Counted in seconds from 4 s on: right (place followed < 0.7 m from the guide), wrong (somebody else's), thing (nobody's),
lost (nobody followed or not seen for 1 s), and the longest time with a wrong one. finished: the guide is there and the robot within 2.6 m (play.py).
ball: the ball lies at one of the places BALLS; the robot goes round as in missions.json. With recognition it goes to a ball it has found twice, and says where it lies.
"""
import glob
import json
import math
import os
import platform
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "autonomy")]
import mujoco  # noqa: E402
import play as Y  # noqa: E402
import stack  # noqa: E402
from mission import Mission  # noqa: E402

import belief  # noqa: E402
import clothes  # noqa: E402
import memory  # noqa: E402
import seen  # noqa: E402
import sensor  # noqa: E402

CLASS = (("person", "person"), ("guide", "person"), ("lane", "person"), ("ball", "ball"), ("lost", "ball"), ("dogball", "ball"), ("bike", "bicycle"), ("parked", "car"), ("car", "car"), ("chair", "chair"), ("armchair", "chair"))
FLAGS = np.array([1, 1, 0, 0, 0, 0], np.uint8)


class Seeing(stack.Autonomy):
    """Autonomy with seen.Seen between the tracker and the planner: where the few lines would go into stack.py."""

    def __init__(self, *a, on=True, **k):
        self.seen, self.on, self.obj, self.slowed = seen.Seen(self.fixed), on, (), 0
        self.v_cap, self.less = 9.0, []                      # less: what the planner did not get because of a name; has to stay empty
        super().__init__(*a, **k)
        self.v_own = self.local.v_max
        plan = self.local.plan

        def checked(x0, view, field, people=(), **q):
            self._compare(self.tracker.people(all=True), people, "plan")
            return plan(x0, view, field, people, **q)
        self.local.plan = checked

    def _compare(self, without, given, where):
        """Every call of the planner: whoever it would know without names is there, at the same place, as large, as fast and as uncertain; and it may not drive faster."""
        G = {tuple(float(v) for v in g[1:]) for g in given}
        for r in without:
            if tuple(float(v) for v in r[1:]) not in G:
                self.less.append((round(self.t, 1), where, [round(float(v), 2) for v in r]))
        if self.local.v_max > self.v_own:
            self.less.append((round(self.t, 1), "speed", self.local.v_max))

    def carry(self, fragile):
        super().carry(fragile)
        self.v_own = self.local.v_max

    def fixed(self, P, r=.15):
        """Does the map of the quarter have something solid within r of these places (odometry frame)?"""
        P, q = np.atleast_2d(P), self.prior
        if self.p2m is None or q is None:
            return np.zeros(len(P), bool)
        if not hasattr(self, "to_solid"):
            from scipy import ndimage as ndi
            self.to_solid = ndi.distance_transform_edt(~q["occ"]) * q["cell"]
        c, s, x, y = self.p2m
        j, i = [np.floor((v - o) / q["cell"]).astype(int) for v, o in zip((c * P[:, 0] - s * P[:, 1] + x, s * P[:, 0] + c * P[:, 1] + y), q["origin"])]
        h, w = q["occ"].shape
        return (i >= 0) & (j >= 0) & (i < h) & (j < w) & (self.to_solid[i.clip(0, h - 1), j.clip(0, w - 1)] <= r)

    def step(self, p):
        if self.on:
            P = p["lidar"] @ p["R"].T + p["pos"]
            h = P[:, 2] - (p["pos"][2] - .3145)              # (height over the ground under the robot)
            self.obj, self.cloud = p.get("objects", ()), np.c_[P[:, :2], h][(h > .3) & (h < 1.6)]
        return super().step(p)

    people = property(lambda s: s._people, lambda s, v: setattr(s, "_people", v))

    @property
    def movers(self):
        return self._movers

    @movers.setter
    def movers(self, tracks):                                # stack.step has just asked the tracker
        self._movers = tracks
        if not self.on or not hasattr(self, "tracker") or not hasattr(self, "t"):          # (set for the first time in __init__)
            return
        s = self.seen.step(self.t, self.pos[:2], self.yaw, self.obj, tracks, self.cloud)
        raw = self._people
        self._people, self._movers = s.rows(self._people), tracks + s.movers
        self._compare(raw, self._people, "people")
        self.local.v_max = min(self.v_own, s.v_max, self.v_cap)
        self.slowed += (s.v_max < self.v_own) * max(self.t - getattr(self, "t_was", self.t), 0.0)
        self.t_was = self.t
        f = self.field
        if not hasattr(f, "named"):
            f.named, far, near = True, f.far, f.near
            f.far = lambda xy, m, t, extra=(): far(xy, m, t, list(extra) + self.seen.closed)
            f.near = lambda xy, m, t, extra=(): near(xy, m, t, list(extra) + self.seen.closed)


class Following(Mission):
    """The mission of ../autonomy; whom it follows is decided by belief.py: begins with somebody the camera has called a person; who is out of sight makes the robot look for them, slowly."""
    KEY = 10 ** 7                                            # the numbers of belief.py among those of the tracker
    truth = None                                             # mode "oracle", for the test only: () -> the row of the true guide, always known; shows what following and driving alone can do

    def _free(self, P):
        """Ground that the robot has seen itself, and no road, whatever the reason (belief.Search)."""
        nav, P = self.nav, np.atleast_2d(P)
        i, j = nav.map.idx(P[:, 0], P[:, 1])
        n = nav.terrain.known.shape[0]
        if nav.p2m is None or (i < 0).any() or (j < 0).any() or (i >= n).any() or (j >= n).any() or nav.terrain.known[i, j].mean() < .9:
            return False
        c, s, x, y = nav.p2m
        return not any(r.on((c * a - s * b + x, s * a + c * b + y), .3) for r in self.roads for a, b in P)

    def _tall(self, P):
        """Where nobody can walk: something high stands there."""
        T = self.nav.terrain.tall
        i, j = self.nav.map.idx(P[:, 0], P[:, 1])
        n = T.shape[0]
        ok = (i >= 0) & (j >= 0) & (i < n) & (j < n)
        return ok & T[np.where(ok, i, 0), np.where(ok, j, 0)]

    def _follow(self, p, cmd):
        nav, q, k = self.nav, self.person, self.task
        if self.truth is not None:
            planner, nav._people = nav._people, [self.truth()]
            try:
                return super()._follow(p, cmd)
            finally:
                nav._people = planner
        if not nav.on:
            return super()._follow(p, cmd)
        B = k.get("belief")
        if B is None:                                        # the clothes are remembered for this one mission
            B = k["belief"] = belief.Belief(clothes.Like(), nav.light, nav.seed)
        B.step(self.t, nav.pos[:2], nav.yaw, nav.tracker.people(all=True), p.get("pictures", ()), nav.cloud, self._tall)
        row = lambda b: (self.KEY + b["id"], *map(float, b["x"]), *map(float, b["v"]), .1, .2, .25, self.t - b["seen"])          # noqa: E731
        planner = nav._people
        try:
            if q is None:
                nav._people = [row(b) for b in B.B.values() if b["cam"] and B.person(b) > .8]
                cmd = super()._follow(p, cmd)
                if self.person is not None:
                    B.begin(self.person["id"] - self.KEY)
                return cmd
            what, b = B.state()
            k["state"] = what
            if what == "search":
                S = k.get("search")
                if S is None:
                    S, k["n"] = belief.Search(B, self.t, nav.pos[:2]), None
                    k["search"] = S
                a = S.step(self.t, nav.pos[:2], self._free, [w[:2] for w in nav.field.path(nav.pos[0], nav.pos[1], nav.yaw, 20)] if S.phase == "go" and k["n"] is not None and nav.field.V is not None else (), nav.cloud)
                if a["state"] == "lost":
                    nav.v_cap = 9.0
                    self._finish("failed", "lost the person")
                    return cmd
                nav.v_cap = a["v"]
                if k["n"] != a["n"]:
                    k["n"] = a["n"]
                    nav.go_to(a["xy"], heading=a["heading"], frame="odom", r=.3)
                self._to("searching", "lost sight of the person: standing still and looking around" if a["state"] == "looking" else "lost sight of the person: going to where they were last")
                return cmd
            nav.v_cap = 9.0 if what == "follow" else belief.SLOW
            if what == "follow" and k.pop("search", None):
                nav.goal = None                              # (the heading of the search)
            q["id"] = self.KEY + b["id"]
            nav._people = [row(b)]
            return super()._follow(p, cmd)
        finally:
            nav._people = planner


def things(world):
    """What stands there and has a name for the network. The physics builds a bicycle from 35 pieces and a chair from 34: they are one thing."""
    P = {}
    for g in world.G:
        base = re.sub(r"_\d+$", "", g["name"])
        c = next((c for n, c in CLASS if re.fullmatch(n + r"\d*", base)), None)
        if c:
            P.setdefault((base, c), []).append(g["pos"])
    out = []
    for (base, c), L in P.items():
        x, y, _ = (np.min(L, 0) + np.max(L, 0)) / 2
        out.append(dict(id=base, cls=c, xy=(float(x), float(y)), z=float(L[0][2]) - .11 if c == "ball" else float(world.ground(x, y)), size=sensor.SIZE[c]))
    return out


class Eyes(sensor.Eyes):
    """sensor.Eyes with the truth of a running simulation."""

    def __init__(self, sim, world, actors, posts=False, **k):
        super().__init__(**k)
        self.sim, self.actors, self.m = sim, actors, memory.Memory()
        self.fixed, self.bollards = things(world), [tuple(float(v) for v in g["pos"][:2]) for g in world.G if re.fullmatch(r"bollard\d+", g["name"])]
        for g in world.G:
            if posts and g["name"].startswith("bollard") and "_" not in g["name"]:
                self.fixed.append(dict(id=g["name"], cls="person", always=True, xy=tuple(g["pos"][:2]), z=float(world.ground(*g["pos"][:2])), size=(.2, .2, 1.0)))
        self.world = world
        m = sim.r.m
        self.owner = [m.geom(i).name for i in range(m.ngeom)]

    def place(self, cls, o, a, r, b):
        """A measured place comes from LiDAR or depth points: a false name sits on something. At night a false person is a bollard if one is in sight (about 55 of 62 on the long drives);
        else whatever the ray hits, but no tall surface of the map (the check against the map refutes those before they get here)."""
        if self.light == "night" and cls == "person":
            V = [q for q in self.bollards if self._shows(q, o, a) and self.clear(np.asarray(o, float), np.array([[*q, float(self.world.ground(*q)) + .6]]), "bollard")[0]]
            if V:
                return V[self.rng.integers(len(V))]
        z = float(self.world.ground(o[0], o[1]))
        for b in (b, *self.rng.uniform(-.36, .36, 7)):
            e, d = np.array([math.cos(a + b), math.sin(a + b), 0.0]), []
            for h in (.5, 1.3):
                g = np.zeros(1, np.int32)
                d.append(mujoco.mj_ray(self.sim.r.m, self.sim.r.d, np.array([o[0], o[1], z + h]), e, FLAGS, 1, self.sim.r.bid["base"], g))
            if .5 < d[0] < 10.5:
                x, y = o[0] + (d[0] + .08) * e[0], o[1] + (d[0] + .08) * e[1]
                q = self.world.prior
                j, i = int((x - q["origin"][0]) / q["cell"]), int((y - q["origin"][1]) / q["cell"])
                known = q["occ"][max(i - 2, 0):i + 3, max(j - 2, 0):j + 3].any()
                if not (known and abs(d[1] - d[0]) < .3):
                    return x, y
        return None

    def clear(self, eye, P, i):
        D = P - eye
        n = np.linalg.norm(D, axis=1)
        D /= n[:, None]
        dist, gid = np.zeros(len(P)), np.zeros(len(P), np.int32)
        eye = eye + 0.0
        mujoco.mj_multiRay(self.sim.r.m, self.sim.r.d, eye, D.ravel(), FLAGS, 1, self.sim.r.bid["base"], gid, dist, None, len(P), 30.0)
        return np.array([g < 0 or d > r - .12 or self.sim.kind[g] == 3 or self.owner[g].startswith(i) for g, d, r in zip(gid, dist, n)])

    def objects(self, p):
        """p["objects"] of this tick, and p["pictures"], the single pictures (belief.py)."""
        s = self.sim.s
        T = list(self.fixed)
        for a, o in zip(self.actors.specs, self.actors.dyn):
            c = next((c for n, c in CLASS if a["name"].startswith(n)), None)
            if o["here"] and c:
                T.append(dict(id=a["name"], cls=c, xy=tuple(o["p"]), z=float(self.world.ground(*o["p"])), size=sensor.SIZE[c]))
        xy = s["pos"][:2]
        T = [q for q in T if math.dist(q["xy"], xy) < sensor.FAR]
        p["pictures"] = self.look(p["t"], xy, s["yaw"], float(self.world.ground(*xy)), T, self.clear, (p["pos"][0], p["pos"][1], p["yaw"]))
        memory.take(self.m, p["pictures"])
        return self.m.objects(p["t"], p["pos"][2] - .3145)


class Near:
    """How near the robot came to people, and who made the distance smaller. Free distance: from the robot's surface, arms included, to the person's."""
    LAST, CLOSE = 1.0, 1.0                                   # s before a touch that are judged; m between the centres below which the robot should not come nearer by itself

    def __init__(self, P):
        self.P, sim, m = P, P.sim, P.sim.r.m
        self.robot = [i for i in range(m.ngeom) if sim.kind[i] == 3]
        self.geom = {m.geom(i).name: i for i in range(m.ngeom) if sim.kind[i] == 2}
        self.H, self.least, self.crept, self.fastest, self.last, self.n = {}, None, 0.0, 0.0, {}, 0
        self.go = sim.advance
        sim.advance = self.advance

    def _state(self):
        A, sim = self.P.stage.actors, self.P.sim
        return sim.plane_xy().copy(), {a["name"]: o["p"].copy() for a, o in zip(A.specs, A.dyn) if o["here"] and a["name"] in self.geom}

    def advance(self, v, w, T, **k):
        sim, t0, (me0, P0) = self.P.sim, self.P.sim.t, self._state()
        out = self.go(v, w, T, **k)
        me, P1 = self._state()
        dt = max(sim.t - t0, 1e-6)
        for n, p in P1.items():
            d = float(np.linalg.norm(p - me))
            if n not in P0 or d > 2.5 or np.linalg.norm(p - P0[n]) > 1.0:
                self.H.pop(n, None)
                continue
            u = (p - me) / max(d, 1e-6)
            a, b = float((me - me0) @ u), float((P0[n] - p) @ u)                   # what each has taken off the distance
            L = self.H.setdefault(n, [])
            L.append((sim.t, a, b))
            del L[:-60]
            if d < self.CLOSE:
                self.crept += max(a, 0.0)
                self.fastest = max(self.fastest, a / dt)
            if d < 1.6:
                f = min(mujoco.mj_geomDistance(sim.r.m, sim.r.d, i, self.geom[n], 1.6, None) for i in self.robot)
                if self.least is None or f < self.least["free"] - 1e-4:
                    self.least = dict(free=round(float(f), 3), t=round(sim.t, 2), who=n, centres=round(d, 2), **self.share(n, sim.t), state=self.P.nav.why.get("state"))
        for q in sim.touches[self.n:]:
            e = self.share(q["thing"], sim.t)
            self.last.setdefault(q["thing"], {})[q["t"]] = dict(e, by="robot" if e["robot_m"] >= e["person_m"] else "both" if e["robot_m"] > .02 else "person", state=self.P.nav.why.get("state"))
        self.n = len(sim.touches)
        return out

    def share(self, n, t):
        L = [q for q in self.H.get(n, ()) if t - self.LAST - 1e-6 < q[0] <= t + .051]
        return dict(robot_m=round(sum(q[1] for q in L), 3), person_m=round(sum(q[2] for q in L), 3))

    def result(self, touches, people=None):
        """touches with the shares of the last second (by: who took off more; play.py's own word as "play"), the least free distance, and what the robot itself took off below 1 m."""
        T = []
        for q in touches:
            e = dict(t=q["t"], thing=q["thing"], part=q["part"], speed=q["speed"], play=q["by"])
            if q["thing"] in self.last:
                e.update(self.last[q["thing"]].get(q["t"]) or {})
            T.append(e)
        return dict(touches=T, people=people, near=self.least, crept=round(self.crept, 2), crept_fastest=round(self.fastest, 2))


class States:
    """KEEP=<folder>: the whole state every 10 s (play.Play.load goes on from it, with the same version of the code and this file in the path; 20 MB each). Only the last four stay, and
    the three from before the robot first finds everything closed for 5 s or stands for 25 s; of a drive that ends well only those three."""

    def __init__(self, P, name):
        self.P, self.dir = P, os.path.join(os.environ["KEEP"], name)
        self.shut, self.where, self.held = None, (0.0, P.sim.plane_xy()), []
        step = P.mis.step

        def go(p):
            c = step(p)
            if "KEEP" in os.environ:                         # (not when somebody goes on from a state)
                self.look()
            return c
        P.mis.step = go

    def files(self):
        return [q for q in sorted(glob.glob(os.path.join(self.dir, "*.state"))) if q not in self.held]

    def look(self):
        t, x = self.P.sim.t, self.P.sim.plane_xy()
        self.shut = (self.shut or t) if self.P.nav.no_way() else None
        if np.linalg.norm(x - self.where[1]) > .5:
            self.where = t, x
        if not self.held and (self.shut and t - self.shut > 5 or t - self.where[0] > 25):
            self.held = self.files()[-3:]
            print("STATES of before", round(t, 1), [os.path.basename(q) for q in self.held], flush=True)
        for q in self.files()[:-4]:
            os.remove(q)

    def run(self, until):
        R = self.P.run(until=until, keep=self.dir)
        if R["finished"]:
            for q in self.files():
                os.remove(q)
        return R


def run(P, until, *name):
    return States(P, "_".join(map(str, name))).run(until) if "KEEP" in os.environ else P.run(until=until)


def play(mid, steps, mode, light, seed, cast, search=False, moved=None, start=None):
    """A Y.Play with the parts above in it; cast(stage actors' specs) may change who and what is there."""
    old = Y.Autonomy
    Y.Autonomy = lambda **k: Seeing(on=mode not in ("without", "oracle"), **k)
    was = Y.Mission
    Y.Mission = Following
    stage = Y.Stage.__init__

    def begin(self, m, zones, full, **k):                   # k: the key by which play.py draws who does not look
        stage(self, dict(m, on=[]), zones, full, **k)
        cast(self.actors.specs)
        self.actors.__init__(self.actors.specs)
    Y.Stage.__init__ = begin

    load = json.load

    def missions(f):
        d = load(f)
        for m in d.get("missions", ()) if isinstance(d, dict) else ():
            if start and m["id"] == mid:
                m["start"] = start
        return d
    Y.json.load = missions
    try:
        P = Y.Play(mid, seed=seed, verbose=False, moved=moved)
    finally:
        Y.Autonomy, Y.Mission, Y.Stage.__init__ = old, was, stage
        Y.json.load = load
    P.m = dict(P.m, steps=steps)
    P.steps = steps
    P.near = Near(P)
    if os.environ.get("TRACE"):                             # what closes the way, the first time it is closed
        go, state = P.mis.step, dict(shut=None)

        def look(p):
            c, n = go(p), P.nav
            why = n.no_way()
            if why != state["shut"]:
                state["shut"], r2 = why, lambda L: [[round(float(v), 1) for v in q[:4]] for q in L]                     # noqa: E731
                print("SHUT", round(P.sim.t, 1), why, "me", r2([n.pos]), "map", P.sim.plane_xy().round(1), "goal", n.goal and [round(float(v), 1) for v in n.goal["xy"]], "far", round(float(n.field.far_at(n.pos[:2])), 1), "blocked", r2(n.field.blocked), "closed", r2(n.seen.closed),
                      "people", r2([q[1:5] for q in n.people]), "named", [(k["cls"], *r2([k["xy"]])[0], k["sure"], k["track"]) for k in n.seen.K.values()], flush=True)
            return c
        P.mis.step = look
    if mode not in ("without", "oracle"):
        P.nav.light, P.nav.seed = light, seed
        E = Eyes(P.sim, P.w, P.stage.actors, light=light, seed=seed, search=search, perfect=mode == "perfect", posts=mode == "posts")
        sense, P.eyes = P.sim.sense, E

        def with_objects():
            p = sense()
            p["objects"] = E.objects(p)
            return p
        P.sim.sense = with_objects
    return P


LEG = dict(street=("crossing_east", ["bookshop"]), cafe=("library_door", ["cafe", "bookshop"]))[os.environ.get("LEG", "street")]


def _say(B, r2):
    return B and (round(B.out, 2), "last", B.last and (*r2(B.last[0]), round(B.last[2], 1)), [(b["id"], b["track"], *r2(b["x"]), "share", round(b["b"], 2), "person", round(B.person(b), 2)) for b in sorted(B.B.values(), key=lambda b: -b["b"])[:5]])


def follow(mode, light, seed, stops):
    r = np.random.default_rng([seed, 99])

    def cast(specs):                                        # the walkers start elsewhere on their way with every seed, and at their own speed
        for a in specs:
            if a["name"].startswith("person"):
                a["wait"], a["v"] = float(r.uniform(0, 12)), a["v"] * float(r.uniform(.85, 1.1))
                if r.random() < .5:
                    a["path"] = a["path"][::-1]
    P = play("follow_me", [dict(do="follow", place=q) for q in LEG[1]], mode, light, seed, cast, start=LEG[0])
    A = P.stage.actors
    pause = sorted(r.uniform(3, 28, 3)) if stops else []     # m walked when they stop
    state = dict(walked=0.0, last=None, until=-1.0)
    log = dict(right=0.0, wrong=0.0, lost=0.0, thing=0.0, longest_wrong=0.0, wrong_name=[], losses=0, far=0.0, guide_there=None)       # seconds from 4 s after the start
    goal = json.load(open(os.path.join(Y.Q.DEMO, "world", "quarter.json")))["places"][LEG[1][-1]][:2]
    now = dict(t=None, wrong=0.0, lost=False)
    act = A.step

    def step(dt, robot):
        g = A.find("guide")
        t = P.sim.t
        if state["last"] is not None:
            state["walked"] += float(np.linalg.norm(g["p"] - state["last"]))
        state["last"] = g["p"].copy()
        if pause and state["walked"] > pause[0] and t > state["until"]:
            pause.pop(0)
            state["until"] = t + float(r.uniform(8, 20))
            g["wait"] = max(g["wait"], state["until"] - t)
        return act(dt, robot)
    A.step = step
    order = P.mis.step
    if mode == "oracle":
        old = []

        def truth():                                         # in the robot's own frame, as a track of the tracker
            g, e = A.find("guide")["p"], P.nav
            a = e.yaw - P.sim.s["yaw"]
            d, c, s = g - P.sim.plane_xy(), math.cos(a), math.sin(a)
            x = np.array([e.pos[0] + c * d[0] - s * d[1], e.pos[1] + s * d[0] + c * d[1]])
            old.append((P.sim.t, x))
            while len(old) > 2 and P.sim.t - old[1][0] > .5:
                old.pop(0)
            v = (x - old[0][1]) / max(P.sim.t - old[0][0], .1)
            return (Following.KEY, *map(float, x), *map(float, v), .05, .1, .25, 0.0)
        P.mis.truth = truth

    def tick(p):
        c = order(p)
        if P.mis.task is not None and P.mis.task["kind"] == "follow" and P.sim.t > 4:
            q, g = P.mis.person, A.find("guide")
            dt = P.sim.t - (now["t"] if now["t"] is not None else P.sim.t)
            now["t"], what = P.sim.t, "lost"
            if q is not None and p["t"] - q["t"] < 1.0:      # who is it really? (the estimate of the robot's own place is good to centimetres here)
                e = P.nav
                b = np.array([math.cos(P.sim.s["yaw"] - e.yaw), math.sin(P.sim.s["yaw"] - e.yaw)])
                d = np.array(q["x"]) - e.pos[:2]
                x = P.sim.plane_xy() + [b[0] * d[0] - b[1] * d[1], b[1] * d[0] + b[0] * d[1]]
                near, other = min(((float(np.linalg.norm(o["p"] - x)), a["name"]) for a, o in zip(A.specs, A.dyn) if o["here"] and a["name"].startswith("person")), default=(99.0, None))
                what = "right" if math.dist(x, g["p"]) < .7 else "wrong" if near < .7 else "thing"
                if what == "wrong" and now["wrong"] == 0.0:
                    log["wrong_name"].append((round(P.sim.t, 1), other))
            log[what] += dt
            log["losses"] += what == "lost" and not now["lost"]
            now["lost"] = what == "lost"
            now["wrong"] = now["wrong"] + dt if what == "wrong" else 0.0
            log["longest_wrong"] = max(log["longest_wrong"], now["wrong"])
            if log["guide_there"] is None and math.dist(g["p"], goal) < .6:
                log["guide_there"] = round(P.sim.t, 1)
            if os.environ.get("TRACE") and int(P.sim.t / .5) != state.get("k"):
                state["k"] = int(P.sim.t / .5)
                n, r2 = P.nav, lambda a: [round(float(b), 1) for b in a]         # noqa: E731
                print(round(P.sim.t, 1), "me", r2(n.pos[:2]), "guide", r2(g["p"]), "stands" if P.sim.t < state["until"] else "", "v", round(P.sim.s["v"], 2), "|", n.why.get("state"), n.why.get("why"), "|", P.mis.state, "follows", q and (q["id"], r2(q["x"]), round(p["t"] - q["t"], 1)),
                      "| belief", _say((P.mis.task or {}).get("belief"), r2), "| tracks", [(k[0], *r2(k[1:3])) for k in n._people], "| named", [(k["id"], k["cls"], k["track"], *r2(k["xy"]), "sure" if k["sure"] else "", round(P.sim.t - k["t"], 1)) for k in n.seen.K.values()], flush=True)
            log["far"] = max(log["far"], round(math.dist(g["p"], P.sim.plane_xy()), 1))
        return c
    P.mis.step = tick
    R = run(P, float(os.environ.get("UNTIL", 170)), "follow", mode, light, seed)
    return dict(finished=R["finished"], seconds=R["seconds"], driven=R["driven"], **P.near.result(R["touches"], R.get("people")), steps=[(e["ok"], e["took"], e["why"]) for e in R["steps"]],
                ended_far=round(math.dist(A.find("guide")["p"], P.sim.plane_xy()), 1), share=R["follow"], less=len(P.nav.less), slowed=round(P.nav.slowed, 1), **{k: round(v, 1) if isinstance(v, float) else v for k, v in log.items()})


def spot(w, r, places):
    """A place for the ball: 1.5 to 7 m from one of the places of the mission, on free ground that the robot can get to, 0.4 m from any wall."""
    from planner import Atlas
    from scipy import ndimage as ndi
    G, q = Atlas(w.prior), w.prior
    G.field(places["cafe"][:2], 0.0)
    free = (ndi.distance_transform_edt(~q["occ"]) * q["cell"] > .4) & (q["step"] == 0) & np.isfinite(G.G)
    i, j = np.nonzero(free)
    x, y = q["origin"][0] + (j + .5) * q["cell"], q["origin"][1] + (i + .5) * q["cell"]
    p = places[("stairs", "back_door", "bench")[r.integers(3)]]
    d = np.hypot(x - p[0], y - p[1])
    k = r.choice(np.flatnonzero((d > 1.5) & (d < 7)))
    return np.array([x[k], y[k]])


BALL_TIME = 45.0                                            # s to get to a ball that was seen


def ball(mode, light, seed):
    r = np.random.default_rng([seed, 41])
    places = json.load(open(os.path.join(Y.Q.DEMO, "world", "quarter.json")))["places"]

    def cast(specs):
        specs.append(dict(name="lost", type="sphere", size=(.11,), kind="thing", path=[np.array([60.0, -60.0])] * 2, v=0, wait=0.0))
    steps = [dict(do="look", place=q, seconds=2) for q in ("stairs", "back_door", "bench")] + [dict(do="goto", place="cafe")]
    P = play("lost_ball", steps, mode, light, seed, cast, search=True, moved=dict(ball0=[-200.0, 0.0]))          # (the football on the pavement is not the one)
    at = spot(P.w, r, places)
    o = P.stage.actors.find("lost")
    o["p"][:] = at
    log = dict(at=at.round(2).tolist(), found=None, false=[], looked_at=0, nearest=99.0, first=None)
    here, nav = dict(goal=None, no=[]), P.nav
    order = P.mis.step

    def tick(p):
        c = order(p)
        x = P.sim.plane_xy()
        log["nearest"] = min(log["nearest"], round(math.dist(x, at), 2))
        if not nav.on or nav.p2m is None or P.i >= len(P.steps):
            return c
        q = nav.p2m
        B = [(q[0] * b[0] - q[1] * b[1] + q[2], q[1] * b[0] + q[0] * b[1] + q[3]) for b in nav.seen.objects("ball")]
        g = here["goal"]
        if g is None:
            B = [b for b in B if all(math.dist(b, n) > .8 for n in here["no"])]
            if B and log["found"] is None:                  # go there and look again from close by
                b = min(B, key=lambda b: math.dist(b, x))
                d = math.dist(b, x)
                log["first"] = log["first"] or round(P.sim.t, 1)
                log["looked_at"] += 1
                here["goal"] = dict(at=b, t=P.sim.t)
                k = max(1 - 1.1 / d, 0.0) if d > 1.1 else 0.0
                P.places["_ball"] = [x[0] + k * (b[0] - x[0]), x[1] + k * (b[1] - x[1]), math.degrees(math.atan2(b[1] - x[1], b[0] - x[0]))]
                P.mis.cancel(), P.mis.results.clear()
                P.steps = P.steps[:P.i] + [dict(do="look", place="_ball", seconds=1.0)] + P.steps[P.i:]
                P.i -= 1
                P._begin()
        elif P.steps[P.i]["place"] == "_ball" and P.sim.t - g["t"] > BALL_TIME:
            P.mis.cancel(), P.mis.results.clear()           # not to be reached: goes on looking elsewhere
            P._end(False, f"ball not reached in {BALL_TIME:.0f} s")
        elif P.steps[P.i]["place"] != "_ball":               # it has been there (or could not get there)
            near = [b for b in B if math.dist(b, g["at"]) < 1.5]
            if near:
                b = min(near, key=lambda b: math.dist(b, x))
                e = math.dist(b, at)
                if e < 1.0:
                    log["found"] = dict(t=round(P.sim.t, 1), error=round(e, 2))
                else:
                    log["false"].append([round(v, 1) for v in b])
                P.mis.cancel(), P.mis.results.clear()       # reports it and goes back, right or wrong
                P.steps = P.steps[:P.i] + [dict(do="goto", place="cafe")]
                P.i -= 1
                P._begin()
                here["goal"] = dict(at=(1e3, 1e3))
                log["found"] = log["found"] or False
            else:
                here["no"].append(g["at"])
                here["goal"] = None
        return c
    P.mis.step = tick
    R = run(P, float(os.environ.get("UNTIL", 420)), "ball", mode, light, seed)
    return dict(finished=R["finished"], seconds=R["seconds"], driven=R["driven"], **P.near.result(R["touches"], R.get("people")), steps=[(e["place"], e["ok"], e["took"], e["why"]) for e in R["steps"]], less=len(nav.less), slowed=round(nav.slowed, 1), **log)


def plain(mid, mode, light, seed):
    """Any mission of missions.json as it is: what does the caution cost where no name is needed?"""
    data = json.load(open(os.path.join(Y.Q.DEMO, "world", "missions.json")))
    r = np.random.default_rng([seed, 99])

    def cast(specs):
        for a in specs:
            if a["name"].startswith("person"):
                a["wait"] = float(r.uniform(0, 12))
    P = play(mid, next(m for m in data["missions"] if m["id"] == mid)["steps"], mode, light, seed, cast)
    near = [9.0, 0.0]                                        # nearest anybody came, and the speed then
    order = P.mis.step

    def tick(p):
        x = P.sim.plane_xy()
        for a, o in zip(P.stage.actors.specs, P.stage.actors.dyn):
            if o["here"] and a["kind"] == "person":
                d = math.dist(o["p"], x) - .24 - .315
                if d < near[0]:
                    near[:] = round(d, 2), round(abs(P.sim.s["v"]), 2)
        return order(p)
    P.mis.step = tick
    say, said = P.say, []
    P.say = lambda text: (said.append([round(P.sim.t, 1), *P.sim.plane_xy().round(1).tolist(), str(text)[:90]]), say(text))[1]
    R = run(P, float(os.environ.get("UNTIL", 200)), mid, mode, light, seed)
    return dict(finished=R["finished"], seconds=R["seconds"], driven=R["driven"], **P.near.result(R["touches"], R.get("people")), said=said if os.environ.get("TRACE") else None, way=[q[:3] for q in P.track[::10]] if os.environ.get("TRACE") else None, steps=[(e["place"], e["ok"], e["took"], e["why"]) for e in R["steps"]], nearest_person=near[0], speed_then=near[1], less=len(P.nav.less), slowed=round(P.nav.slowed, 1))


def _walls(n):
    """The three nearest cells of the planner's obstacle map round the robot: (distance, direction seen from the robot in degrees)."""
    V = n.view
    if V is None:
        return []
    i, j = np.nonzero(V.D <= .01)
    P = np.c_[(i + .5) * stack.CELL + V.c[0], (j + .5) * stack.CELL + V.c[1]] - n.pos[:2]
    d = np.hypot(P[:, 0], P[:, 1])
    return [(round(float(d[k]), 2), round(math.degrees(math.remainder(math.atan2(P[k, 1], P[k, 0]) - n.yaw, 2 * math.pi)))) for k in np.argsort(d)[:3]]


def posts(mode, light, seed):
    """Along the row of twelve bollards and back (2 x 32 m, the row about 1 m to the side). mode posts: every bollard in sight is called a person in every picture, the worst that can happen at night."""
    r = np.random.default_rng([seed, 99])

    def cast(specs):
        for a in specs:
            if a["name"].startswith("person"):
                a["wait"] = float(r.uniform(0, 12))
    P = play("lost_ball", [dict(do="goto", place=q) for q in ("bookshop", "crossing_east")], mode, light, seed, cast, start="crossing_east")
    log = dict(stood=0.0, longest=0.0, now=0.0, named=0, t=0.0)
    order = P.mis.step

    def tick(p):
        dt, log["t"] = P.sim.t - log["t"], P.sim.t
        log["now"] = log["now"] + dt if abs(P.sim.s["v"]) < .05 else 0.0
        log["stood"] += dt * (abs(P.sim.s["v"]) < .05)
        log["longest"] = max(log["longest"], log["now"])
        if os.environ.get("TRACE") and P.nav.tracker is not None and int(P.sim.t) != log.get("s"):
            log["s"], n, S = int(P.sim.t), P.nav, P.nav.seen
            x = n.pos[:2]
            print(int(P.sim.t), "at", x.round(1).tolist(), "v", round(P.sim.s["v"], 2), "limit", round(n.local.v_max, 2), n.why.get("state"), "|", n.why.get("why"), "| tracks", len(n.tracker.people(all=True)), "movers", sorted((round(math.dist(q[1:3], x), 1), S.name(q[0])) for q in getattr(S, "movers", []))[:4],
                  "gate", n.stopped_by, n.walled, "cmd", [round(float(n.cmd.get(q, 0.0)), 2) for q in ("v", "w")], "yaw", round(math.degrees(n.yaw)), "walls", _walls(n),
                  "closed", len(getattr(S, "closed", [])), "near", sorted((round(math.dist(k["xy"], x), 1), k["cls"], "post" if k["cls"] == "person" and S._post(k) else "", round(float(np.hypot(*k["v"])), 1), str(k["track"])) for k in S.K.values())[:5], flush=True)
        if mode != "without":
            log["named"] = max(log["named"], sum(k["cls"] == "person" for k in P.nav.seen.K.values()))
        return order(p)
    P.mis.step = tick
    R = run(P, float(os.environ.get("UNTIL", 200)), "posts", mode, light, seed)
    return dict(finished=R["finished"], seconds=R["seconds"], driven=R["driven"], **P.near.result(R["touches"], R.get("people")), steps=[(e["place"], e["ok"], e["took"], e["why"]) for e in R["steps"]],
                stood=round(log["stood"], 1), longest_stand=round(log["longest"], 1), most_named=log["named"], less=len(P.nav.less), slowed=round(P.nav.slowed, 1))


def table(*files):
    """The table of "follow me" out of result files. Rule, fixed before the seeds 10 to 17 were driven: per seed the time of the longer of the runs counts for all of them; what a run
    that gave up earlier is short of counts as lost. So a robot that gives up early gains nothing by it. A run that arrived counts its own time (changed 23 December 05:30 UTC, before the table of seeds 0 to 5:
    a run with the true guide that stood still to the end would otherwise have made the others look worse). touches: all / by the robot while it moved (allowed: 0)."""
    L = {}
    for f in files:
        for q in open(f):
            q = json.loads(q) if q[0] == "{" else {}
            if q.get("what") == "follow":
                L.setdefault(q["seed"], {})[q["mode"]] = q
    S, modes = {}, sorted({m for q in L.values() for m in q}, reverse=True)
    full = {k: v for k, v in L.items() if len(v) == len(modes)}
    for s, v in sorted(L.items()):
        most = max(sum(q[k] for k in ("right", "wrong", "lost", "thing")) for q in v.values())
        for m, q in sorted(v.items(), reverse=True):
            T = sum(q[k] for k in ("right", "wrong", "lost", "thing")) if q["finished"] else most
            a = [q["right"] / T, (q["wrong"] + q["thing"]) / T, 1 - (q["right"] + q["wrong"] + q["thing"]) / T, q["longest_wrong"], q["finished"], len(q["touches"]), q["seconds"], (q.get("near") or {}).get("free")]
            print(f"seed {s:2d} {m:8s} right {a[0]:4.0%}  wrong {a[1]:4.0%}  lost {a[2]:4.0%}  longest wrong {a[3]:5.1f} s  {'arrived' if a[4] else 'not arrived':11s}  touches {a[5]}/{(q.get('people') or {}).get('robot_moved', '?')}  nearest {a[7]}  ended {a[6]:5.1f} s  {q['steps'][-1][-1] if q['steps'] else ''}")
            if s in full:
                S.setdefault(m, []).append(a[:7])
    for m in modes:
        a = np.array(S.get(m, []), float)
        if len(a):
            print(f"{m:8s} {len(a)} seeds: right {a[:, 0].mean():.0%} (worst {a[:, 0].min():.0%}), wrong {a[:, 1].mean():.0%}, lost {a[:, 2].mean():.0%}, longest wrong {a[:, 3].max():.1f} s, arrived {int(a[:, 4].sum())} of {len(a)}, touches {int(a[:, 5].sum())}")


CPU = next((q.split(":")[1].strip() for q in open("/proc/cpuinfo") if q.startswith("model name")), "") if os.path.exists("/proc/cpuinfo") else platform.processor()


def main(what, out, mode, light, seeds, *more):
    a, b = [int(q) for q in seeds.split("-")] if "-" in seeds else [int(seeds)] * 2
    for s in range(a, b + 1):
        t0 = time.time()
        r = dict(what=what, mode=mode, light=light, seed=s, more=more, **(follow(mode, light, s, "stops" in more) if what == "follow" else ball(mode, light, s) if what == "ball" else posts(mode, light, s) if what == "posts" else plain(what, mode, light, s)))
        r["machine"] = f"{platform.node()}, {CPU}"            # the last digits differ from one processor to the next, and after 30 s so does the drive
        r["wall"] = round(time.time() - t0, 1)
        with open(out, "a") as f:
            f.write(json.dumps(r) + "\n")
        print(json.dumps(r), flush=True)


if __name__ == "__main__":
    table(*sys.argv[2:]) if sys.argv[1] == "table" else main(*sys.argv[1:])
