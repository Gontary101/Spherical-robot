"""
Missions on top of the navigation stack: an explicit state machine that says what the robot is doing and why.

    m = Mission(Autonomy(prior=...), home=(0, 0))
    m.go_to((5, 2)); m.patrol([(1, 1), (5, 1)], rounds=2); m.follow(); m.return_home()       # queued; now=True goes first
    cmd = m.step(packet)                      # ten times a second, for LowLevel: dict(v, w, hold, request)
    m.explain()                               # {"state", "task", "why", "action", "reason", "data", "battery", "text"}
    m.events                                  # every change of mind: [{"t", "state", "why", ...}]

States: idle, going, waiting (at a patrol point), following, searching (person lost), returning, getting up, done, failed.
A state changes only in _to(), which records why. Movement itself, and what it does about people, edges and dead ends, is
stack.py; its present action and reason are part of the explanation.
"""
import math

import numpy as np

PACK_WH = 48.0 * 17.5
WH_PER_M = 0.016 * 1.3                        # until measured on this trip: 16 Wh/km at walking speed plus stops
STANDBY_W = 25.0
RESERVE = 0.10                                # of the pack, never planned with
KEEP = 1.75                                   # m between the axle and the person followed: 0.8 m of air, their radius and the arms, and a margin


class Road:
    """A road on the prior map that is crossed at one place only. Before the robot steps on it, it looks both ways with the LiDAR for as long as
    it takes: nothing in the lane that comes nearer, for SURE seconds. A car that has stopped is no reason to wait."""
    SURE, BEFORE, NEWS = 1.5, 1.1, 0.7       # s of quiet; m before the kerb where it stops (axle); s over which a speed is measured
    TIME = 9.0                               # s that crossing takes at most: what is farther away than that does not matter

    def __init__(self, spec):
        self.name, self.x, self.y, self.lane = spec["name"], spec["x"], spec["y"], spec["lane"]
        self.seen, self.quiet, self.go = [], None, False

    def on(self, q, m=0.0):
        return self.x[0] - m < q[0] < self.x[1] + m

    def _look(self, p, nav):
        """Distance to the nearest thing in the lane on either side of the crossing."""
        L = p["lidar"] @ p["R"].T + p["pos"]
        c, s, tx, ty = nav.p2m
        x, y, z = c * L[:, 0] - s * L[:, 1] + tx, s * L[:, 0] + c * L[:, 1] + ty, L[:, 2]
        k = (x > self.lane[0]) & (x < self.lane[1]) & (z > nav.pos[2] + 0.05) & (z < nav.pos[2] + 1.3)
        out = []
        for d in (y - self.y[1], self.y[0] - y):
            v = np.sort(d[k & (d > 0.5)])
            out.append(float(v[2]) if len(v) > 2 else math.inf)
        return out

    def step(self, p, nav):
        """The reason to wait here, or None."""
        q = nav.map_xy()
        if self.on(q, 0.3):
            return None
        if nav.p2m is None or nav.field.V is None:
            return None
        c, s, tx, ty = nav.p2m
        way, last, ahead = 0.0, None, False
        for a in nav.field.path(nav.pos[0], nav.pos[1], nav.yaw, 30):
            m = np.array([c * a[0] - s * a[1] + tx, s * a[0] + c * a[1] + ty])
            way += 0.0 if last is None else float(np.linalg.norm(m - last))
            last = m
            if way > self.BEFORE:
                break
            ahead |= self.on(m)
        if not ahead:
            self.go, self.quiet, self.seen = False, None, []
            return None
        if self.go:
            return None
        t = p["t"]
        self.seen = [a for a in self.seen if a[0] > t - 1.2] + [(t, self._look(p, nav))]
        old = [a for a in self.seen if a[0] <= t - self.NEWS]
        why = "looking both ways"
        if old:
            t0, d0 = old[-1]
            for a, b in zip(d0, self.seen[-1][1]):
                v = (a - b) / (t - t0) if math.isfinite(a) else math.inf
                if math.isfinite(b) and v > 0.4 and b / v < self.TIME:
                    why = "something comes along the road"
                    self.quiet = None
                    break
            else:
                self.quiet = t if self.quiet is None else self.quiet
                self.go = t - self.quiet > self.SURE
        return None if self.go else why


class Mission:
    LOST, GIVE_UP = 1.2, 25.0                 # s without seeing the person: searching; giving up
    NO_WAY = 12.0                             # s without any known way before a goal is given up
    DOWN = 25.0                               # s for getting up before help is called

    def __init__(self, nav, home=None, wait=2.0):
        self.nav, self.home, self.wait = nav, home, wait
        self.tasks, self.task = [], None
        self.state, self.events, self.results = "idle", [], []
        self.why, self.data = "nothing to do", {}
        self.t = 0.0
        self.soc = 1.0
        self.e_m, self.last = WH_PER_M, None
        self.t_way = self.t_down = None
        self.low = False
        self.person = None
        self.roads = [Road(r) for r in (nav.prior or {}).get("roads", [])]

    # ---------------------------------------------------------------- orders
    def _add(self, task, now):
        if now:
            self.tasks.insert(0, task)
            self._finish("interrupted", "a new order goes first")
        else:
            self.tasks.append(task)

    def go_to(self, xy, heading=None, frame="map", now=False):
        self._add(dict(kind="go to", points=[tuple(xy)], heading=heading, frame=frame, i=0, rounds=1), now)

    def patrol(self, points, rounds=1, frame="map", now=False):
        self._add(dict(kind="patrol", points=[tuple(p) for p in points], heading=None, frame=frame, i=0, rounds=rounds, skipped=[]), now)

    def follow(self, near=None, seconds=None, now=False, *, observations_only=False, fixed_map=False):
        """Follow the person closest to the point near (odometry frame), or to the robot.

        observations_only is an experiment. It fixes the age of an occluded
        guide but worsens crossing clearance in test_mission.py. See research.md.
        fixed_map additionally rejects guide centres in fixed obstacles on
        a registered prior. Use only a current survey of fixed obstacles.
        """
        if fixed_map and not observations_only:
            raise ValueError("fixed_map requires observations_only")
        task = dict(kind="follow", near=near, seconds=seconds, observations_only=observations_only)
        if fixed_map:
            task["fixed_map"] = True
        self._add(task, now)

    def return_home(self, now=False, why="asked to"):
        self._add(dict(kind="return home", points=[tuple(self.home)], heading=None, frame="map", i=0, rounds=1, why=why), now)

    def cancel(self):
        self.tasks.clear()
        self._finish("cancelled", "asked to stop")

    # ---------------------------------------------------------------- state
    def _to(self, state, why, **data):
        self.data = data
        if (state, why) != (self.state, self.why):
            self.state, self.why = state, why
            self.events.append(dict(t=round(self.t, 1), state=state, task=self.task and self.task["kind"], why=why, **data))

    def _finish(self, result, why, **data):
        if self.task is not None:
            self.results.append(dict(t=round(self.t, 1), task=self.task["kind"], result=result, why=why, **data))
            self._to("done" if result == "done" else "failed" if result == "failed" else "idle", why, **data)
        self.task = None
        self.nav.stop()

    def explain(self):
        """For the screen and the log. text is one plain sentence."""
        a = self.nav.explain() if self.task is not None and self.state not in ("idle", "waiting", "done", "failed") else {}
        act = a.get("why")
        head = {"going": f"{self.task['kind'].capitalize() if self.task else ''}", "following": "Following a person", "searching": "Looking for the person",
                "returning": "Going home", "waiting": "At the patrol point", "at the road": "At the road", "getting up": "Getting up"}.get(self.state, self.state.capitalize())
        return dict(t=round(self.t, 1), state=self.state, task=self.task and self.task["kind"], why=self.why, action=a.get("state"), reason=act,
                    data=self.data | {k: v for k, v in a.items() if k not in ("state", "why")}, battery=round(self.soc, 3), range_m=round(self.range_m()),
                    text=f"{head}: {act or self.why}")

    # ---------------------------------------------------------------- battery
    def _battery(self, p):
        """Energy per metre, learned on the way; standby taken out."""
        self.soc = p["soc"]
        xy = np.array(p["pos"][:2])
        if self.last is None:
            self.last = [xy, p["soc"], p["t"], 0.0]
        q = self.last
        q[3] += float(np.linalg.norm(xy - q[0]))
        q[0] = xy
        if q[3] > 10.0:
            e = ((q[1] - p["soc"]) * PACK_WH - STANDBY_W * (p["t"] - q[2]) / 3600.0) / q[3]
            self.e_m += 0.3 * (max(e, 0.004) - self.e_m)
            self.last = [xy, p["soc"], p["t"], 0.0]

    def need_m(self, m):
        """Share of the pack that m metres take, standby included, at 0.8 m/s."""
        return m * (self.e_m + STANDBY_W / 3600.0 / 0.8) / PACK_WH

    def range_m(self):
        return max(self.soc - RESERVE, 0.0) / self.need_m(1.0)

    def _home_dist(self):
        """Way home: known distance along the trail of the map frame, at least 1.4 times the straight line."""
        return 1.4 * float(np.linalg.norm(np.asarray(self.home) - self.nav.map_xy()))

    # ---------------------------------------------------------------- one tick
    def step(self, p):
        self.t = p["t"]
        self._battery(p)
        nav = self.nav
        if self.task is None and self.tasks:
            self.task = self.tasks.pop(0)
            self._start()
        if self.task is not None and self.roads:
            nav.wait = next((w for w in [r.step(p, nav) for r in self.roads] if w), None)
        cmd = nav.step(p)
        # the robot itself first: on its feet, and able to get home
        if nav.state == "fallen":
            self.tasks.clear()
            if self.state != "failed":
                self._finish("failed", "fallen: somebody has to stand it up")
            return cmd
        if nav.state == "getting up":
            self.t_down = self.t if self.t_down is None else self.t_down
            if self.t - self.t_down > self.DOWN:
                self.tasks.clear()
                self._finish("failed", "cannot get up: needs help")
            elif self.state != "getting up":
                self._to("getting up", "fell over" if nav.fell else "arms are being put down")
            return cmd
        if nav.state == "lost":
            self._to("lost", nav.why["why"])
            self.person = None                                     # where they were means nothing any more
            return cmd
        if nav.wait and self.task is not None:
            self._to("at the road", nav.wait)
            return cmd
        if self.state in ("getting up", "at the road", "lost") and self.task is not None:
            self._to(self._moving(), {"getting up": "on its feet again, going on", "lost": "knows where it is again"}.get(self.state, "the road is free"))
            if nav.goal is None and self.task["kind"] != "follow":
                self._finish("failed", "it was carried away, and the goal was a place beside it, not in the map")
                return cmd
        self.t_down = None
        if self.home is not None and not self.low and (nav.p2m is not None or nav.prior is None) and self.soc - RESERVE < 1.3 * self.need_m(self._home_dist()):
            self.low = True
            if self.task is None or self.task["kind"] != "return home":
                if self.task is not None:
                    self.results.append(dict(t=round(self.t, 1), task=self.task["kind"], result="given up", why="battery"))
                self.tasks.clear()
                self.task = None
                self.return_home(why=f"battery at {100 * self.soc:.0f} %: just enough to get back")
                return cmd
        if self.task is None:
            if self.state not in ("idle", "done", "failed"):
                self._to("idle", "nothing to do")
            return cmd
        return (self._follow if self.task["kind"] == "follow" else self._go)(p, cmd)

    def _moving(self):
        return {"return home": "returning", "follow": "following"}.get(self.task["kind"], "going")

    def _start(self):
        k = self.task
        self.t_way = None
        if k["kind"] == "follow":
            self.person, k["t0"] = None, self.t
            self._to("searching", "looking for somebody to follow")
            return
        self.nav.go_to(k["points"][k["i"]], heading=k["heading"], frame=k["frame"])
        n = len(k["points"])
        self._to(self._moving(), k.get("why") or (f"point {k['i'] + 1} of {n}" if n > 1 else "new goal"), goal=[round(float(c), 2) for c in k["points"][k["i"]]])

    # ---------------------------------------------------------------- go to, patrol, return home
    def _go(self, p, cmd):
        k, nav = self.task, self.nav
        if self.state == "waiting":
            if self.t - self.t_wait < self.wait:
                return cmd
            self._next()
            return cmd
        if nav.arrived:
            if k["kind"] == "patrol" and (k["i"] < len(k["points"]) - 1 or k["rounds"] > 1):
                self.t_wait = self.t
                self._to("waiting", f"point {k['i'] + 1} of {len(k['points'])} reached: looking around")
            else:
                self._finish("done", "at the goal" if k["kind"] != "patrol" else "patrol finished", skipped=len(k.get("skipped", [])))
            return cmd
        # a goal without any way to it
        if nav.no_way():
            self.t_way = self.t if self.t_way is None else self.t_way
            if self.t - self.t_way > self.NO_WAY:
                why = nav.no_way()
                if k["kind"] == "patrol":
                    k["skipped"].append(k["i"])
                    if k["i"] < len(k["points"]) - 1 or k["rounds"] > 1:
                        self.events.append(dict(t=round(self.t, 1), state=self.state, task="patrol", why=f"point {k['i'] + 1} skipped: {why}"))
                        self._next()
                        return cmd
                self._finish("failed", why)
        else:
            self.t_way = None
        return cmd

    def _next(self):
        k = self.task
        k["i"] += 1
        if k["i"] >= len(k["points"]):
            k["i"], k["rounds"] = 0, k["rounds"] - 1
        self._start()

    # ---------------------------------------------------------------- follow a person
    def _fenced(self, a, b):
        """Does something stand between the two places? One can see over a fence, but beyond it is not a step behind."""
        T, d = self.nav.terrain, float(np.linalg.norm(b - a))
        w = np.linspace(0.0, max(1.0 - 0.45 / max(d, 0.46), 0.0), int(d / 0.04) + 2)
        i, j = np.clip(np.array([T.m.idx(*(a + (b - a) * k)) for k in w]).T, 0, T.m.N - 1)
        return bool((T.tall[i, j] & T.known[i, j]).sum() > 2)

    @staticmethod
    def _trail(trail, back):
        """The place so far behind them on the way they have walked."""
        for a, b in zip(trail[::-1], trail[-2::-1]):
            d = float(np.linalg.norm(a - b))
            if d >= back:
                return a + (b - a) * back / d
            back -= d
        return trail[0]

    def _again(self, q, people):
        """The person followed under a new number. Somebody who walks past must not take their place: the robot does not know a face, so it accepts
        only who starts from the very place where they stood, or who is alone where they must have got to within the last 3 s. And nobody
        who was seen somewhere else at the same time."""
        dt, start = self.t - q["t"], {k.id: k.z0 for k in self.nav.tracker.tracks}
        there = [a for a in people if a[0] not in q["others"]]
        c = [a for a in there if a[0] in start and self._from(q["x"], start[a[0]], a)]
        if len(c) != 1 and dt < 3.0 and np.linalg.norm(q["v"]) >= 0.25:
            c = [a for a in there if np.linalg.norm(np.array(a[1:3]) - q["x"] - q["v"] * min(dt, 1.5)) < 0.5 + 0.6 * dt]
        return c if len(c) == 1 else []

    @staticmethod
    def _from(x, z0, a):
        """Does a track (first seen at z0, now a) start where somebody stood at x? Or, if they had gone a few steps unseen, does its line lead back there?"""
        d, u = z0 - x, np.array(a[1:3]) - z0
        n = np.linalg.norm(u)
        if np.linalg.norm(d) < 0.6:
            return True
        return n > 0.5 and 0.0 < d @ u / n < 2.0 and abs(d[0] * u[1] - d[1] * u[0]) / n < 0.4

    def _empty(self, q):
        """Has the place where they were seen last been seen empty since?"""
        m = self.nav.map
        i, j = m.idx(*q["x"])
        w = slice(max(i - 3, 0), i + 4), slice(max(j - 3, 0), j + 4)
        return bool((m.t_free[w] > q["t"] + 0.5).mean() > 0.7 and m.t_hit[w].max() < self.t - 1.0)

    def _fixed_obstacle(self, a):
        """Veto an impossible guide centre, never remove a collision track.
        An unavailable, provisional or out-of-bounds map provides no veto.
        """
        nav = self.nav
        prior = nav.prior
        if prior is None or nav.sure is not True or nav.p2m is None:
            return False
        c, s, tx, ty = nav.p2m
        x, y = a[1:3]
        j = math.floor((c * x - s * y + tx - prior["origin"][0]) / prior["cell"])
        i = math.floor((s * x + c * y + ty - prior["origin"][1]) / prior["cell"])
        occ = prior["occ"]
        return 0 <= i < occ.shape[0] and 0 <= j < occ.shape[1] and bool(occ[i, j])

    def _match(self, q, people, measured):
        """Continue a track, or attempt to identify a missing one."""
        nav = self.nav
        same = [a for a in nav.people if a[0] == q["id"]]
        # Keep coasted tracks in collision avoidance. A prediction cannot
        # refresh the guide's sighting, add trail points or justify a new ID.
        # Hold the ID while its track exists but lacks a usable measurement.
        if measured and same and not any(a[0] == q["id"] for a in people):
            same = []
        elif same:
            start = {k.id: k.z0 for k in nav.tracker.tracks}     # (whoever turned up right beside them may be them: the number can stay behind on a post)
            q["others"] |= {a[0] for a in people if math.hypot(a[1] - same[0][1], a[2] - same[0][2]) > 0.8
                            and np.linalg.norm(start.get(a[0], np.full(2, 1e3)) - q["x"]) > 1.5}
        else:
            same = self._again(q, people)
        return same

    def _initial_people(self, people):
        """Candidates for one order. The avoidance tracks are independent."""
        return people

    def _follow(self, p, cmd):
        k, nav = self.task, self.nav
        me = nav.pos[:2]
        if k["seconds"] is not None and self.t - k["t0"] > k["seconds"]:
            self._finish("done", "followed for as long as asked")
            return cmd
        measured = k.get("observations_only", False)
        people = [a for a in nav.people if a[8] == 0] if measured else nav.people
        if k.get("fixed_map", False):
            people = [a for a in people if not self._fixed_obstacle(a)]
        q = self.person
        if q is None:
            people = self._initial_people(people)
            ref = me if k["near"] is None else np.asarray(k["near"])
            c = [(float(np.hypot(a[1] - ref[0], a[2] - ref[1])), a) for a in people]
            if c and min(c)[0] < (3.0 if k["near"] is None else 1.5):  # who wants to be followed stands close by; somebody farther off is on their own way
                a = min(c, key=lambda x: x[0])[1]
                self.person = q = dict(id=a[0], x=np.array(a[1:3]), v=np.array(a[3:5]), t=self.t, others=set(), was=[], trail=[np.array(a[1:3])])
        else:
            same = self._match(q, people, measured)
            if same:
                a = same[0]
                q.update(id=a[0], x=np.array(a[1:3]), v=np.array(a[3:5]), t=self.t)
                if np.linalg.norm(q["x"] - q.setdefault("trail", [q["x"]])[-1]) > 0.25:
                    q["trail"] = q["trail"][-60:] + [q["x"]]
                q["was"] = [w for w in q["was"] if self.t - w[0] < 1.6] + [(self.t, q["x"])]
                if self.t - q["was"][0][0] > 0.9:                    # over the last second and a half: half hidden somebody who stands seems to walk
                    q["v"] = (q["x"] - q["was"][0][1]) / (self.t - q["was"][0][0])
        if q is None:
            if self.t - k["t0"] > self.GIVE_UP:
                self._finish("failed", "nobody here to follow")
            return cmd
        gone = self.t - q["t"]
        still = np.linalg.norm(q["v"]) < 0.25 and not self._empty(q)
        if gone > self.GIVE_UP and (measured or not still):
            self._finish("failed", "lost the person")
            return cmd
        if measured and gone > self.LOST and still:
            nav.stop()
            self._to("searching", "waiting for a fresh sighting of the stationary person", seconds=round(gone))
            return cmd
        if gone > self.LOST and not still:              # go and look where they were heading
            self._to("searching", "lost sight of the person: going where they were heading", seconds=round(gone))
            g = q["x"] + q["v"] * 1.5
        else:
            d = me - q["x"]
            r = float(np.linalg.norm(d))
            self._to("following", "keeping a step behind", distance=round(r, 2))
            back = -q["v"] / max(np.linalg.norm(q["v"]), 1e-6) if not still else d / max(r, 1e-6)
            u = d / max(r, 1e-6) + 0.6 * back                         # behind them rather than beside them
            g = q["x"] + (0.0 if still else 0.5) * q["v"] + KEEP * u / max(np.linalg.norm(u), 1e-6)
            if still and abs(r - KEEP) < 0.35:
                g = me
            if self._fenced(g, q["x"]):
                g = self._trail(q.get("trail", [q["x"]]), KEEP)
        nav.track(g)
        return cmd
