"""
The navigation stack for one goal: sensor packet in, command out, ten times a second. mission.py puts behaviours on top.

    a = Autonomy(prior=...); a.go_to(xy)
    cmd = a.step(packet)            # dict(v, w, hold, request)
    a.explain()                     # what it is doing and why, machine readable
"""
import json
import math
import os
import time

import numpy as np

import paths  # noqa: F401
import fast
import spec
from health import Health
from local_planner import A_STOP, FOOT, REACT, W_STOP, LocalPlanner, View
from match import Matcher
from perception import AXLE, CELL, ElevationMap, Tracker, holding
from planner import ARMS, BALL, RESERVE, Caps, GlobalPlanner, Terrain

UP = spec.MAST_TRAVEL * 1e-3                                       # the LiDAR's mast: up, except as a ball, unfolding and getting up
LIDAR_Z = spec.LIDAR_Z0 * 1e-3 + UP
UNSEEN = 0.10                                 # m before ground that has not been seen: where a rim may be
_ARMS = np.array(ARMS)
PARTS = np.array([(a, b) for a in (-FOOT, FOOT) for b in (-0.05, 0.05)] + [(0.0, -0.11), (0.0, 0.11)])       # corners of the feet, tyres, from the axle
LATENCY = 0.05                                # s from scan to command (measured compute time plus transport)
wrap = lambda a: math.remainder(a, 2 * math.pi)  # noqa: E731


def calibrated_packet(p):
    """Apply a ready LiDAR-to-IMU rotation about the optical centre to a private view of the scan."""
    if p.get("mount_applied", False) or p.get("mount") is None or not p.get("mount_ok", False):
        return p
    centre = np.array([0.0, 0.0, LIDAR_Z])
    return dict(p, lidar=(p["lidar"] - centre) @ np.asarray(p["mount"]).T + centre, mount_applied=True)


def mode_climb(p):
    return p.get("mode") == "climb"


class Autonomy:
    guard_split_clusters = False
    guard_merged_clusters = False
    shadow_search = False
    protect_sightline = False
    hold_merged = False
    STAND = 25          # ticks without driving after switching on: a drop beside it shows only after 6 looks, and the LiDAR odometry takes the vertical from a standstill

    def __init__(self, prior=None, odometry=None, seed=0):
        self.prior, self.odo = prior, odometry
        self.local = LocalPlanner(seed)
        self.map = self.tracker = None
        self.goal = None
        self.inspect_drops = False
        self.p2m = self.ramp_map = None
        self.adrift = False                                        # carried away: the next tick on firm ground starts anew
        self.learner = None                                        # slam/mapper.py's learn (planner.GlobalPlanner.learner)
        self.later = None                                          # a map that waits for the place in it (_take_map)
        self.shut, self.stands = None, os.environ.get("GYRA_STANDS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools", "log", "stands"))      # since when there is no way (_shut_in); folder or ""
        self.sure, self.number, self.news = True, 0, None          # does it know its place in the map; the map's number; one that waits to be taken
        self.k = 0
        self.log = []
        self.state, self.why = "idle", {}
        self.ms = {}
        self.t_far = self.t_near = -9.0
        self.cmd = self._stand_blind()
        self.people_seen = self.people_near = -1e9
        self.edge, self.escape, self.line = None, None, None
        self.no_edge_until = self.t_escape = -1e9
        self.trail, self.n_stuck, self.stuck_at, self.falls = [], 0, [], 0
        self.touch = None
        self.askew, self.start, self.careful = False, dict(), -1e9                    # the half turn before the first metre (_first_turn); time until which it drives slower
        self.stopped_by, self.gave, self.slowed, self.walled, self.busy = "", -1e9, 0.0, 0, False      # what _gate did; seconds slowed to less than half for people
        self.turned, self.far_was = [], math.inf                    # when the way became longer all at once; time to the goal a second ago
        self.guessing = 0                                          # ticks slowed down because the ground ahead was not measured closely
        self.loose = 2                                              # how badly the position is held here (perception.holding)
        self.no_go = self.kept = 0                                 # ticks: refused by the low level, stopped by _guard
        self.view, self.on_edge = None, False
        self.v = self.w = self.v_was = 0.0
        self.held_w, self.went = 0, 1                             # ticks it was told to turn and did not; the way it last drove
        self.look, self.looked, self.t_look = None, None, 0.0      # turning to see unseen ground (_look); the last such place
        self.at_rim, self.rim_at, self.way_out = 0, None, None          # ticks for which the drops have let nothing through, where, and the way out (_off_the_rim)
        self.since = None                                          # where and since when it has been standing (_stands_for_good)
        self.back = None                                           # going back because the robot did not follow (_touched)
        self.acc = (0.0, 0.0)                                      # how speed and turn rate changed since the last tick, per second
        self.held, self.touches = 0, []                            # ticks without moving although told to; where that was
        self.arrived = self.fell = False
        self.wait = self.max_step = None                           # a reason to stand still (a crossing); highest edge (m) that may be crossed on this trip
        self.health, self.deaf = Health(), []                      # sensors that do not deliver
        self.pos, self.yaw, self.people, self.movers = np.zeros(3), 0.0, [], []

    # ---------------------------------------------------------------- goals
    def go_to(self, xy, heading=None, frame="map", r=0.25):
        """Goal in the prior map's frame (the start frame when there is no prior map) or in the odometry frame."""
        self.goal = dict(xy=np.asarray(xy, float), h=heading, frame=frame, r=r)
        self.turned, self.far_was = [], math.inf
        if hasattr(self, "field"):
            self.field.inspection = None
        self.t_far = self.t_near = -9.0
        self.arrived = False
        self.edge = self.escape = self.look = None
        self.trail.clear()
        self.n_stuck = 0
        self._say("drive", "new goal", goal=[round(float(c), 2) for c in xy])

    def carry(self, fragile):
        """Fragile cargo: the feet come down softly if the speed changes by no more than 1 m/s^2 (control's measurement: 0.11 g instead of
        0.43 g for a stop in one tick). The planner knows, so it slows down in time."""
        self.local.rate, self.local.v_max = (1.0, 1.2) if fragile else (4.5, Caps.v_max)

    def track(self, xy):
        """A goal that moves (odometry frame): same task, new place."""
        if self.goal is None or self.goal["frame"] != "odom":
            self.go_to(xy, frame="odom", r=0.15)
        elif np.linalg.norm(self.goal["xy"] - xy) > 0.15:
            self.goal["xy"] = np.asarray(xy, float)
            self.arrived = False

    def stop(self):
        self.goal, self.edge, self.escape = None, None, None

    def map_xy(self):
        """Position in the prior map's (or start) frame."""
        if self.p2m is None:
            return self.pos[:2].copy()
        c, s, tx, ty = self.p2m
        return np.array([c * self.pos[0] - s * self.pos[1] + tx, s * self.pos[0] + c * self.pos[1] + ty])

    def _ramp_near(self):
        """Has the given map a small ramp within the window that is being worked on?"""
        P = self.prior
        if P is None or self.p2m is None or self.sure is not True or "ramp" not in P or not Caps.ramp_mm:
            return False
        if self.ramp_map is not P:
            i, j = np.nonzero(P["ramp"])
            self.ramp_map, self.ramp_at = P, np.c_[P["origin"][0] + (j + 0.5) * P["cell"], P["origin"][1] + (i + 0.5) * P["cell"]][::7]
        return bool((np.hypot(*(self.ramp_at - self.map_xy()).T) < 7.0).any())

    def _ramps(self, x, y):
        P, (c, s, tx, ty) = self.prior, self.p2m
        i, j = np.floor((s * x + c * y + ty - P["origin"][1]) / P["cell"]).astype(int), np.floor((c * x - s * y + tx - P["origin"][0]) / P["cell"]).astype(int)
        n, m = P["ramp"].shape
        k = (i >= 0) & (j >= 0) & (i < n) & (j < m)
        i, j = i.clip(0, n - 1), j.clip(0, m - 1)
        return k & P["ramp"][i, j], (P["ramp_way"][i, j] - math.atan2(s, c)).astype(np.float32)

    def _anew(self, pos):
        """Set down somewhere: what it knew lies elsewhere now. It looks round again and stands until it is told where this place is in the map."""
        self.adrift, self.map, self.k, self.start, self.p2m, self.tracker = False, None, 0, None, None, None
        self.edge = self.escape = self.look = self.looked = self.line = self.touch = self.back = self.way_out = self.since = None
        self.trail, self.n_stuck, self.stuck_at, self.turned, self.far_was, self.touches = [], 0, [], [], math.inf, []
        self.local.reset()
        if self.goal is not None and self.goal["frame"] == "odom":     # a place beside the robot, not in the map: it means nothing any more
            self.goal = None

    def new_map(self, prior, p2m, number, sure):
        """From slam/mapper.py: a new map (None: the same one), where the odometry frame lies in it (c, s, x, y) and whether it is sure of that: True;
        "provisional", found by one witness only: at most 0.5 m/s, and no edge or ramp crossed on purpose; False, also after a provisional one that was
        wrong: it stands. Taken at the next tick at which nothing is going on that must not change its mind."""
        old = self.news
        self.news = (prior if prior is not None or old is None else old[0]), p2m, number, sure

    def _take_map(self, t):
        prior, p2m, self.number, self.sure = self.news
        self.news = None
        if prior is not None:
            self.later = prior                                     # it may come while the place in it is not known yet
        if not self.sure or p2m is None:                           # also a place found and taken back: what was planned with it is wrong
            self.sure, self.p2m = False, None
            self.field.G = self.field.V = None
            return
        prior, self.later = self.later, None
        g = self._goal_odom()[0] if self.goal is not None and self.p2m is not None else None
        was, self.p2m = self.p2m, p2m
        if prior is not None:
            self.prior = prior
            self.field.new_map(prior, was, p2m, t)
        self.t_far = self.t_near = -9.0
        if g is not None:
            d = float(np.linalg.norm(self._goal_odom()[0] - g))
            if d > 0.5:
                self.log.append(dict(t=round(t, 1), state="map", why=f"map {self.number}: the goal is {d:.1f} m from where it was taken to be"))

    JAM, AGAIN = 600.0, 30.0                 # s for which a place where it did not get through counts as closed while there is another way (longer than
                                            # any way round, or it turns back half way); s after which it is tried again when there is none

    def no_way(self):
        """Why the goal looks out of reach, or None."""
        if self.goal is None or self.field.G is None:
            return None
        if not math.isfinite(self.field.far_at(self.pos[:2])):
            j = [q for q in self.field.atlas.jams if q[3] > self.t] if self.field.atlas is not None else []
            return f"the way is too narrow at ({j[-1][0]:.1f}, {j[-1][1]:.1f}), and there is no other" if j else "no way there: everything around it is closed"
        if self.given_up or self.state == "unsure" and self.t - self.there > 30.0:
            return self.given_up or self.UNSURE
        if self.n_stuck >= 8:
            return f"tried {self.n_stuck} times, did not get through"
        return None

    given_up, UNSURE = "", "I think I am there, but I am not sure of my place"

    def _stands_for_good(self, t, after=30.0):
        """It stands, has somewhere to go, waits for nobody: after 30 s it says so and why, instead of trying in silence."""
        x, y, a = *self.pos[:2], self.yaw
        s = self.since
        if (s is None or self.arrived or self.wait or self.on_edge or self.low or self.state == "unsure" or math.dist((x, y), s[1:3]) > 0.15 or abs(wrap(a - s[3])) > 0.6
                or any(math.dist((x, y), q[1:3]) < 1.5 for q in self.movers)):
            self.since, self.given_up = (t, x, y, a), ""
        elif t - s[0] > after:
            if not self.given_up:
                why = "the ground falls away beside me, and no motion leads away from it" if self.at_rim > 10 else {"wall": "something is in the way", "person": "somebody is in the way"}.get(self.stopped_by, self.why["why"])
                self.given_up = f"I cannot get out by myself at ({x:.1f}, {y:.1f}): {why}"
            self._say("stuck", self.given_up)

    def _shut_in(self, t, after=10.0):
        """There has been no way for 10 s: keeps, once in a run, everything that was decided on, so that the stand can be explained from the file
        (tools/standview.py) and need not be made again."""
        why = self.no_way()
        if why is None:
            self.shut = None
            return
        self.shut = self.shut or t
        if t - self.shut < after or not self.stands:
            return
        folder, self.stands = self.stands, ""
        try:
            said = f"{why}; what it was decided on: {self._keep_stand(folder, why, t)}"
        except Exception as e:                                     # a recorder never stops the robot
            said = f"{why}; not kept: {type(e).__name__} {e}"
        self.log.append(dict(t=round(t, 1), state="stand", why=said))

    def _keep_stand(self, folder, why, t):
        T, f, x, y = self.terrain, self.field, *self.pos[:2]
        si, sj, corner = self.map.window((x, y), 120)
        D = {k: getattr(T, k)[si, sj] for k in T.LAYERS} | {"h": self.map.h[si, sj], "t_seen": self.map.t_seen[si, sj], "Dl": self.view.Dl, "D": self.view.D, "view_at": self.view.c, "corner": corner}
        g, h = self._goal_odom()
        D |= dict(t=t, pose=[x, y, self.yaw], v=self.v, w=self.w, goal=g, p2m=self.p2m or np.zeros(0), movers=np.array([[float(u) for u in q[:8]] for q in self.movers]).reshape(len(self.movers), 8), arms=np.array(ARMS), ball=BALL,
                  blocked=np.array([q[:4] for q in f.blocked], float), jams=np.array([q[:4] for q in f.atlas.jams], float) if f.atlas is not None else np.zeros((0, 4)))
        D |= {"G": f.G} if f.G is not None else {}
        D["text"] = json.dumps(dict(why=why, since=self.shut, state=self.state, cmd={k: v for k, v in self.cmd.items() if isinstance(v, (int, float, str, bool))}, log=self.log[-40:], deaf=list(self.deaf), sure=self.sure,
                                    limits={k: v for k, v in vars(Caps).items() if isinstance(v, (int, float, bool)) and k[0] != "_"} | dict(reserve=RESERVE, unseen=UNSEEN, rim=T.RIM)), default=str)
        os.makedirs(folder, exist_ok=True)
        name = os.path.join(folder, f"stand_{os.getpid()}_{id(self) % 10 ** 6}_{t:.0f}s.npz")
        np.savez_compressed(name, **D)
        return name

    def _goal_odom(self):
        g = self.goal
        if g["frame"] == "map" and self.p2m is not None:
            c, s, tx, ty = self.p2m
            d = g["xy"] - [tx, ty]
            return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]]), None if g["h"] is None else g["h"] - math.atan2(s, c)
        return g["xy"], g["h"]

    # ---------------------------------------------------------------- explanation
    def _say(self, state, why, **data):
        """One decision: state, reason, numbers. Logged when it changes."""
        self.why = dict(state=state, why=why, **data)
        if state != self.state or not self.log or self.log[-1]["why"] != why:
            self.log.append(dict(t=round(getattr(self, "t", 0.0), 1), **self.why))
        self.state = state

    def explain(self):
        return self.why

    # ---------------------------------------------------------------- one tick
    def _stand_blind(self):
        """Without a trusted scan no clearance, route or reversal can be authorized."""
        return dict(v=0.0, w=0.0, hold=True, request=None, free=(0.0, 0.0),
                    arms_free=False, around=0.0, rooms=(0.0,) * 16, climb_to=self.ROLL)

    def step(self, p):
        t0 = time.process_time()
        self.t = t = p["t"]
        p = calibrated_packet(p)
        pos, yaw = p["pos"].copy(), p["yaw"]
        R = p["R"]
        if p.get("mast_suspect") or (p.get("lost") and self.map is not None):
            self.pos, self.yaw, self.v, self.w, self.sure, self.adrift, self.view = pos, yaw, 0.0, 0.0, False, True, None
            self.people, self.movers = [], []
            if p.get("mast_suspect"):
                # Active back-off, per-tick slew limits and rim recovery in
                # _out must not turn a latched refusal into a motion command.
                self._say("lost", "LiDAR mounting inconsistent: standing")
                self.cmd = self._stand_blind()
                return self.cmd
            self._say("lost", "carried, or nothing fits what it has seen: standing")
            self._out(0.0, 0.0, hold=True)
            return self.cmd
        if self.adrift:
            self._anew(pos)
        if self.map is None or self.askew:
            old = self.terrain if self.map is not None else None
            self.map, self.match = ElevationMap(pos[:2]), Matcher()
            self.map.before = None if old is None else old.plain
            if self.tracker is None:
                self.tracker = Tracker()
                self.tracker.guard_split_clusters = self.guard_split_clusters
                self.tracker.guard_merged_clusters = self.guard_merged_clusters
                self.tracker.shadow_search = self.shadow_search
                self.tracker.protect_sightline = self.protect_sightline
                self.tracker.hold_merged = self.hold_merged
            self.terrain, self.askew = Terrain(self.map), False
            self.field = GlobalPlanner(self.terrain, self.prior)
            self.field.learner = self.learner
        # LiDAR odometry lost: lay the scan on the map, to take out what the wheels have drifted since that part was drawn. Not otherwise: LiDAR
        # odometry matches against its own map already, and this one made it worse where little is in sight (a ledge, an open slope)
        if self.k > 0 and self.odo is not None and p["odom"] == "wheel":
            c = self.match(self.map, p["lidar"] @ R.T + pos, pos, self.tracker.tracks, t, p["odom"])
            if c is not None:
                self.odo.correct(*c, pos[:2])
                cz, sz = math.cos(c[2]), math.sin(c[2])
                R = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ R
                pos[:2] += c[:2]
                yaw += c[2]
        self.acc = tuple(min(max(10 * (a - b), -m), m) for a, b, m in ((p["v"], self.v, 4.0), (p["w"], self.w, 10.0)))
        self.pos, self.yaw, self.v, self.w = pos, yaw, p["v"], p["w"]
        self.low = p.get("mast", UP) < UP - 0.003                    # still on its way up: its scans are not used, and the robot stands
        # A retracted scanner contributes no visibility evidence, even where
        # a recent survey covered every azimuth. Its absence is commanded.
        self.map.lidar_exposed = not self.low
        if not self.low:
            self.map.level(pos, R, p["lidar"])
        self.map.update(t, pos, R, np.array([0, 0, LIDAR_Z]), p["lidar"][:0] if self.low else p["lidar"], np.concatenate(p["depth"]), self.tracker,
                        stands=p.get("stands", False) and bool(self.sure))
        if self.low or p.get("mode") in ("getup", "ball", "unfold"): # judged on its feet only
            self.health = Health()
        else:
            self.health.update(t, pos, R, p["lidar"], p["depth"])
        if self.health.bad != self.deaf:
            self.deaf = self.health.bad
            self.log.append(dict(t=round(t, 1), state="sensors", why="; ".join(f"{n} {self.health.state[n]}" for n in self.deaf) or "all deliver again"))
        t1 = time.process_time()
        self.terrain.line = self.line
        self.terrain.ramps = self._ramps if self._ramp_near() else None
        self.terrain.update(pos[:2], 96 if self.k % 4 == 0 else 56)
        if self.k % 10 == 0 and len(p["lidar"]) and not self.low:
            self.loose = holding(p["lidar"] @ R.T)
        self.terrain.loose = self.loose
        self.terrain.passes(t, self.v, self.w)
        self.view = View(self.terrain, self.map, pos[:2], t)
        t2 = time.process_time()
        if p["map_pose"] is not None:
            m = p["map_pose"]
            d = m[2] - yaw
            c, s = math.cos(d), math.sin(d)
            self.p2m = (c, s, m[0] - (c * pos[0] - s * pos[1]), m[1] - (s * pos[0] + c * pos[1]))
        self.k += 1
        self.busy = bool(p.get("busy")) and not mode_climb(p)
        self.on_edge = p.get("busy") or mode_climb(p) or (self.edge is not None and self.edge_phase == "climb")
        self.view.rims &= not self.on_edge
        if self.news is not None:
            i, j = self.map.idx(pos[0], pos[1])
            if not self.news[3] or not self.on_edge and math.hypot(self.terrain.sx[i, j], self.terrain.sy[i, j]) < fast.ACROSS[0]:
                self._take_map(t)
        self.people, self.movers = self.tracker.people(), self.tracker.people(all=True)
        if self.people:
            self.people_seen = t
            if any(math.hypot(q[1] - self.pos[0], q[2] - self.pos[1]) < 3.0 for q in self.people):
                self.people_near = t
        if p.get("blocked") == "fallen":                             # the low level does not get up by itself: nothing moves until somebody has stood it up (LowLevel.reset)
            self.falls += self.state != "fallen"
            self.fell, self.edge = True, None
            self._say("fallen", "fallen over: somebody has to stand it up")
            self._out(0, 0, hold=True)
            return self.cmd
        if self.goal is None:
            up = self.low or p.get("mode") in ("getup", "ball", "unfold")
            if up:
                self.fell = p["mode"] == "getup" or (self.fell and self.state == "getting up")
                self._say("getting up", "standing up")
            elif self.state != "idle":
                self._say("idle", "no goal")
            self._out(0.0, 0.0, hold=True)
            return self.cmd
        if "lidar" in self.deaf:                                   # blind: the depth cameras alone do not show where people come from
            self._say("blind", "LiDAR " + self.health.state["lidar"])
            self._out(0.0, 0.0, hold=True)
            return self.cmd
        if not self.sure and not self.on_edge:
            self._say("lost", "does not know where it is in the map: standing until it does")
            self._out(0.0, 0.0, hold=True)
            return self.cmd
        turning = self.start is not None and self._first_turn(p)
        if not turning:
            self._plan_field(t)
        t3 = time.process_time()
        if not turning:
            self._behave(p)
            self._stands_for_good(t)
        # the edge being crossed, or, until the robot is off it again, the one it has given up
        if self.edge is not None and self.edge_phase == "climb":
            self.line = (*self.edge["p"], *self.edge["n"])
        elif not mode_climb(p) and self.escape is None:
            self.line = None
        self.map.fine.hide(self.map, self.terrain.tall, self.terrain.edge, self.pos, self.line)
        t4 = time.process_time()
        for n, dt in (("map", t1 - t0), ("terrain", t2 - t1), ("field", t3 - t2), ("local", t4 - t3)):
            self.ms.setdefault(n, []).append(1e3 * dt)
        return self.cmd

    def _first_turn(self, p):
        """Half a turn on the spot after the first 2.5 s of standing, and only then a map and driving: it lets the LiDAR odometry tell the offset of
        its accelerometers from a tilt (1.19 -> 0.50 deg, SLAM agent). Without room for it: off without the turn, slower for 20 s."""
        s, (x, y) = self.start, self.pos[:2]
        if self.k <= self.STAND or p.get("mode") != "drive":
            return False
        i, j = self.map.idx(x, y)
        s["left"] = s.get("left", math.pi) - abs(wrap(self.yaw - s.get("yaw", self.yaw)))
        s["yaw"], s["t"] = self.yaw, s.get("t", self.t)
        room = (math.hypot(self.terrain.sx[i, j], self.terrain.sy[i, j]) < fast.ACROSS[0] and self.t - s["t"] < 6.0
                and min(self.view.clearance(x, y, a, edges=True) for a in np.arange(0.0, math.pi, 0.2)) > 0.10
                and self._circle() > RESERVE + self.DRIFT
                and all(math.hypot(q[1] - x, q[2] - y) > self.SWEEP + 0.75 for q in self.movers))
        if room and s["left"] > 0.05:
            self._say("start", "half a turn before the map begins", left=round(math.degrees(s["left"])))
            self._out(0.0, min(self.SPIN, math.sqrt(2 * 3.0 * s["left"])), hold=False)
            return True
        self.start, self.trail = None, []
        if room:
            self.k, self.askew = self.STAND - 10, True               # the old map is as askew as the position was: a new one with the next scan
        else:
            self.careful = self.t + 20.0
        self._say("start", "turned: the map begins" if room else "no room for the half turn: off without it, slower for 20 s")
        self._out(0.0, 0.0, hold=True)
        return True

    DRIFT = 0.03                                                   # m the axle wanders in a turn on the spot (control/: up to 26 mm)

    def _circle(self):
        """Room between the circle that the feet sweep in a turn on the spot and the nearest drop."""
        a = np.linspace(0.0, 2 * math.pi, 48, endpoint=False)
        return float(self.view.rim(self.pos[0] + FOOT * np.cos(a), self.pos[1] + FOOT * np.sin(a))[0].min())

    SWEEP, SPIN = 0.53, 1.5                                        # m from the axle to the tips of its arms; rad/s

    def _guard(self, v, w):
        """Last word on every command, whoever gave it: the robot can stop before its wheels come to ground that has not been seen, to a
        drop, or to an edge that is not being crossed on purpose, and before its front foot comes to ground that has not been seen: a rim
        shows as that first, and as a drop only when enough rays have gone over it."""
        if abs(v) < 0.02 or self.view is None:
            return v
        d = self.view.free_way(*self._x0()[:3], v, w, edges=not self.on_edge) - 0.20
        lim = math.sqrt(0.3 ** 2 + 2 * 2.5 * max(d, 0.0)) - 0.3    # 2.5 m/s^2 and 0.12 s until it brakes: 0.67 m from 2 m/s (it needs 0.57)
        x, y, th = self._x0()[:3]
        if not self.on_edge:
            d = self.view.unseen_foot(x, y, th, v, w) - UNSEEN
            stop = lambda d: max(math.sqrt((REACT * A_STOP) ** 2 + 2 * A_STOP * max(d, 0.0)) - REACT * A_STOP, 0.0)  # noqa: E731
            lim = min(lim, max(stop(d - RESERVE + UNSEEN), min(stop(d), Caps.v_dark)))       # what it is shows only close by: until then it may be a rim
        d = self.map.fine.guessed(x, y, math.cos(th), math.sin(th), v, w)
        slow = math.sqrt(Caps.v_guess ** 2 + 2 * 1.5 * max(d - 0.15, 0.0))
        self.guessing += slow < min(abs(v), lim)
        slow = min(slow, math.sqrt(0.3 ** 2 + 2 * 1.5 * max(self.view.doubtful(x, y, th, v, w) - 0.2, 0.0)))
        lim = min(lim, slow)
        if lim < 0.05:
            lim, self.kept = 0.0, self.kept + 1
        return float(np.clip(v, -lim, lim))

    def _feet(self, v, w):
        """One law for every foot and tyre, whoever gives the command: what it needs to stop, from its speed towards the nearest drop (or
        lower ground behind an edge, unless a confirmed one is being crossed), has to fit between it and the line RESERVE before the rim.
        Speed and turning are counted apart, each with the worst deceleration measured (tools/stoptest.py), because they never come in step.
        Nearer than the line nothing passes but moving away, and that also at a standstill. The largest share of the command that fits is taken;
        if that is little, driving or turning alone."""
        if self.view is None or self.on_edge:
            return v, w
        if self._into_the_dark(w):
            w = math.copysign(min(abs(w), Caps.v_dark / FOOT), w)
        if self.view.Dl.min() > 2.9:
            return v, w
        x, y, th, v0, w0 = self._x0()
        room, need = self._rims(x, y, th)
        room = room - RESERVE
        on = need(v0 + 0.1 * self.acc[0], w0 + 0.1 * self.acc[1], REACT)      # to stop from what it does now: the speed it takes up goes on for a moment
        best = (0.0, 0.0, 0.0)
        for a, b in ((v, w), (v, 0.0), (0.0, w)):
            for k in (1.0, 0.7, 0.45, 0.25, 0.1):
                q = need(k * a, k * b, REACT + 0.1)                    # a command holds for a tick before the next can correct it
                if np.all((q < 1e-6) | (np.maximum(q, on) <= room)):
                    share = k * (abs(a) / 2.0 + abs(b) / 4.0)
                    if share > best[0]:
                        best = (share, k * a, k * b)
                    break
            if best[0] > 0.3 * (abs(v) / 2.0 + abs(w) / 4.0):
                break
        self.kept += best[0] == 0.0 and abs(v) + abs(w) > 0.01
        return best[1:]

    def _into_the_dark(self, w):
        """Does this turn swing a foot over ground that nobody has seen, on a side on which the LiDAR is covered and could not tell of a drop?"""
        eyes, V = self.terrain.eyes, self.view
        if abs(w) < 0.05 or eyes.all():
            return False
        x, y, th = self._x0()[:3]
        a = np.add.outer((0.0, math.pi), math.copysign(1.0, w) * np.radians((10, 20, 30, 40, 50, 60)))
        dark = ~eyes[np.floor(a / (2 * math.pi) * len(eyes)).astype(int) % len(eyes)]
        i, j = [np.clip(((q - o) / CELL).astype(int), 0, V.n - 1) for q, o in ((y + FOOT * np.sin(th + a), V.c[1]), (x + FOOT * np.cos(th + a), V.c[0]))]
        return bool((dark & (V.unseen[i, j] < 0.06)).any())

    def _rims(self, x, y, th):
        """Room of each foot and tyre to the next drop, and what they need of it to stop from a speed and turn rate."""
        P = PARTS

        def towards(h):
            c, s = math.cos(h), math.sin(h)
            r = np.c_[c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]]
            d, g = self.view.rim(x + r[:, 0], y + r[:, 1])             # room, direction in which it grows
            return d, -(g[:, 0] * c + g[:, 1] * s), g[:, 0] * r[:, 1] - g[:, 1] * r[:, 0]
        d, A, B = towards(th)

        def need(v, w, react):
            a, b = A, B
            if abs(w) > 0.3:                                       # and with the heading it has when the turn has come to rest
                h = towards(th + math.copysign(min(abs(w) * react + w * w / 2 / W_STOP, 0.8), w))
                a, b = np.stack([A, h[1]]), np.stack([B, h[2]])
            p, q = np.maximum(a * v, 0.0), np.maximum(b * w, 0.0)
            s = p * (react + abs(v) / 2 / A_STOP) + q * (react + abs(w) / 2 / W_STOP)
            return s if s.ndim == 1 else s.max(0)
        return d, need

    CREEP, SAME = (0.2, 0.4), 0.02                                # m/s, rad/s on the way out from a rim; m by which the map differs from tick to tick
    OUT = [(math.radians(q), d, 0.0) for q in (0, 8, -8, 15, -15, 25, -25, 40, -40, 60, -60, 90, -90) for d in (0.8, -0.8)] + [
        (math.radians(q), d, k) for q in (0, 2, -2) for d in (2.4, -2.4) for k in (0.05, -0.05, 0.1, -0.1, 0.2, -0.2, 0.4, -0.4)]      # turn on the spot, then m, 1/m

    inspect_recovery_sweep = False

    def _sweep(self, xy):
        if self.inspect_recovery_sweep and self.map is not None:
            from rim_sweep import Sweep
            return Sweep.from_observations(self.map, xy)
        return None

    def _off_the_rim(self, v, w, a, b):
        """Nearer to a drop than the law of the feet allows (a map that has moved by some centimetres is enough), hardly any command passes it, and the planner
        does not know which. After 1.5 s there: a turn and a slow piece of an arc on which no part that is over the line comes nearer to the drop, or to
        ground that has not been seen, than it was, no other comes over it, and which ends farther away."""
        V = self.view
        if V is None or self.on_edge or not V.rims or self.goal is None or self.arrived or self.wait:
            self.at_rim, self.way_out = 0, None
            return a, b
        x0 = self._x0()[:3]
        near = self._parts(np.array([x0]), V.Dl)[0]
        if near.min() > RESERVE + (0.02 if self.way_out else -0.02):
            self.at_rim, self.way_out = 0, None
            return a, b
        self.at_rim += 1
        if self.way_out is None or (near >= self._parts(np.array([self.rim_at]), V.Dl)[0]).all():
            self.rim_at = x0
        if self.at_rim <= 15:
            return a, b
        sweep = self._sweep(x0[:2])
        way = self.way_out
        if way is None or self._frees(wrap(way[0] - x0[2]) if way[3] else 0.0, *way[1:3], sweep=sweep)[1] < 0.02:
            best = max((self._frees(*q, sweep=sweep)[0] - 0.02 * abs(q[0]) - 0.005 * abs(q[1]), q) for q in self.OUT)
            way = (wrap(x0[2] + best[1][0]), *best[1][1:], True) if best[0] > 0.005 else None
        self.way_out = way
        if way is None:
            return a, b
        self._say("recover", "too near to a drop: slowly away from it")
        q = wrap(way[0] - x0[2]) if way[3] else 0.0
        if abs(q) > 0.03:
            return 0.0, math.copysign(min(self.CREEP[1], max(3.0 * abs(q), 0.15)), q)
        self.way_out = (*way[:3], False)
        u = math.copysign(self.CREEP[0], way[1])
        return u, u * way[2]

    def _parts(self, poses, D):
        """What the map D says at each corner of the feet and tyre, for every pose (x, y, heading)."""
        c, s = np.cos(poses[:, 2:]), np.sin(poses[:, 2:])
        return self.view.rim(poses[:, :1] + c * PARTS[:, 0] - s * PARTS[:, 1], poses[:, 1:2] + s * PARTS[:, 0] + c * PARTS[:, 1], D)

    def _frees(self, turn, d, k=0.0, *, sweep=None):
        """A turn on the spot and then d m on an arc of curvature k (1/m): how much farther from the rim (m) that brings the nearest part, up to where the
        rule of _off_the_rim ends it: at the end and at the best."""
        V, D = self.view, np.minimum(self.view.Dl, self.view.unseen + RESERVE - UNSEEN)
        G, W = V.beside_rims(RESERVE - UNSEEN)
        x, y, th = self._x0()[:3]
        r, q = np.arange(0.05, abs(d) + 0.01, 0.05) * math.copysign(1.0, d), np.linspace(0.0, turn, 2 + int(abs(turn) / 0.08))
        h, l = th + turn + k * r, th + turn + 0.5 * k * r
        P = np.r_[[self.rim_at], np.c_[np.full(len(q), x), np.full(len(q), y), th + q], np.c_[x + r * np.cos(l), y + r * np.sin(l), h]]
        m = self._parts(P, G)
        ok = ((self._parts(P[1:], D) >= RESERVE) | (m[1:] >= np.maximum(m[0], m[1]) - self.SAME)).all(1)
        n = len(ok) if ok.all() else int(np.argmin(ok))
        if sweep is not None and n > len(q):
            n = min(n, sweep.count(P[1:n + 1]))
        if n <= len(q):                                             # the turn alone brings nothing
            return 0.0, 0.0
        g = m[1:n + 1].min(1) - m[1].min()
        if g[len(q):].max() < 0.02:
            return 0.0, 0.0
        free = np.array([V.clearance(*p, D=W) for p in P[1:n + 1]])
        ok = free >= min(free[0], 0.02) - self.SAME
        n = n if ok.all() else int(np.argmin(ok))
        return (float(min(g[len(q):n].max(), 0.4)), float(g[:n].max())) if n > len(q) else (0.0, 0.0)

    FREE, QUICK, SLOW = 0.45, 0.3, 0.25           # m of air to people for whatever part moves faster than QUICK (m/s), and at any speed

    SOON = (0.0, 0.25, 0.5, 0.75, 1.0)            # s

    def _crowd(self):
        """Everybody and everything that moves or has just moved: x, y, vx, vy, radius. Below 0.2 m/s the speed is the tracker's noise."""
        return np.array([(q[1], q[2], *((q[3], q[4]) if math.hypot(q[3], q[4]) > 0.2 else (0.0, 0.0)), q[7]) for q in self.movers], float).reshape(-1, 5)

    def _gate(self, v, w, way=None):
        """The last step before the controller, for every command of every behaviour: it knows people, map and drops, and it can only slow down, stop
        or refuse. way: what the planner means to do after this command; without it the command is taken to go on. The largest share of it
        that fast.apart lets pass is given, else turning alone, else nothing."""
        V, P, x0 = self.view, self._crowd(), self._x0()
        D = V.D if self.way_out is None else V.beside_rims(RESERVE - UNSEEN)[1]
        U = np.array([[v, w]]) if way is None else np.array(way[:20])
        if way is not None:                                        # as it goes on from what the drops and the ground have left of the command
            U *= [min(abs(v) / max(abs(U[0, 0]), 1e-6), 1.0), min(abs(w) / max(abs(U[0, 1]), 1e-6), 1.0)]
            U[0] = v, w
        ask = lambda U: fast.apart(x0, U, P, LATENCY, self.FREE, self.QUICK, self.SLOW, 0.06, D, V.c[0], V.c[1], CELL, V.n, BALL, _ARMS)  # noqa: E731
        sweep = self._sweep(x0[:2]) if self.way_out is not None or self.at_rim > 15 else None
        self.stopped_by = ""
        for a, b in [(k, k) for k in (1.0, 0.75, 0.5, 0.3, 0.15)] + [(0.0, 1.0), (0.0, 0.5)]:
            if a == 0.0 and abs(w) < 0.05:
                break
            why, _ = ask(U * [a, b])
            if not why and sweep is not None and not sweep.stop(x0, U * [a, b]):
                why = 2
            if not why:
                break
            self.stopped_by = self.stopped_by or ("person" if why == 1 else "wall")
        else:
            a = b = 0.0
        a, b = (0.0, 0.0) if why else (a, b)
        if abs(a * v) + abs(b * w) > 0.01 and self._air(ahead=self.SOON) < 0.02 and not self._escapes(a * v, b * w):
            a, b, self.stopped_by = 0.0, 0.0, "person"
        if self.stopped_by == "person":
            self.gave, self.slowed = self.t, self.slowed + 0.1 * (a < 0.5)
        elif self.stopped_by:
            self.walled += 1
        return a * v, b * w

    def _out(self, v, w, hold=False, request=None, way=None):
        w = min(max(w, -Caps.w_max), Caps.w_max)
        if self.local.rate < 2.0:
            u = self.cmd["v"]
            if all(math.hypot(q[1] - self.pos[0], q[2] - self.pos[1]) > 0.7 + 0.4 * abs(self.v) for q in self.people):        # else: whatever it takes
                v = min(max(v, u - 0.1 * self.local.rate), u + 0.1 * self.local.rate)
                hold = hold and abs(v) < 0.05
        if self.back is not None:                                  # it did not follow: no more pushing, the way it came
            if self.t - self.back["t"] > 1.5 or np.linalg.norm(self.pos[:2] - self.back["p"]) > 0.30:
                self.back = None
            else:
                v, w, hold, request, way = self.back["v"], self.back["w"], False, None, None
        if self.k <= self.STAND:
            v, w, hold = 0.0, 0.0, True
        if self.t < self.careful:
            v = min(max(v, -0.8), 0.8)
        if self.sure is not True:
            v = min(max(v, -0.5), 0.5)
        a, b = self._off_the_rim(v, w, *self._feet(self._guard(v, w), w))
        if self.way_out is not None:
            v, w, hold, request, way = a, b, False, None, None
        if self.view is not None:
            if abs(a) + abs(b) > 0.01:
                a, b = self._gate(a, b, way)
            near = self._air()
            if self.busy and near < 0.6 and self._gate(-0.25, 0.0) != (-0.25, 0.0):    # the low level backs off by itself, but not without a command
                a, b = 0.0, 0.0
            if near < self.SLOW:                                   # nobody's hand between the arms
                request = None
        self.stopped_by = self.stopped_by if abs(v) + abs(w) > 0.01 else ""
        hold = hold or (a == b == 0.0 and abs(v) + abs(w) > 0.01 and abs(self.v) < 0.15)      # speed 0 alone creeps on at 2 to 4 cm/s
        v, w = a, b
        self.cmd = dict(v=float(v), w=float(w), hold=hold, request=request, free=self._free(), arms_free=self._arms_free(), around=self._around(), rooms=self._rooms(), climb_to=self._climb_to())

    ROLL = 0.030                                                   # m: edges that may turn up on any way (control/); higher ones only when chosen

    def _climb_to(self):
        """The highest edge that the low level may climb now: that of the kerb which this way goes over on purpose, and what its measured height can be wrong by."""
        return self.ROLL if self.edge is None else max(self.ROLL, min(abs(float(self.edge["h"])) + 0.01, Caps.kerb))

    def _free(self, far=0.5):
        """(ahead, behind): how far (m) the low level may move by itself, straight on or back: to a wall, a rim, unseen ground, SLOW before people."""
        out, V, (x, y) = [], self.view, self.pos[:2]
        if V is None or self.k <= self.STAND:
            return 0.0, 0.0
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for sg in (1, -1):
            d, end = 0.0, min(far, max(V.unseen_foot(x, y, self.yaw, 0.1 * sg, 0.0) - UNSEEN, 0.0))
            while d + CELL <= end:
                q = x + sg * (d + CELL) * c, y + sg * (d + CELL) * s, self.yaw
                if V.clearance(*q) < 0.02 or V.feet(*q) < RESERVE or self._air(*q, ahead=(0.0, 0.5, 1.0)) < self.SLOW:
                    break
                d += CELL
            out.append(round(d, 2))
        return tuple(out)

    def _around(self, far=3.0):
        """Metres from the axle centre to whatever is nearest on any side: wall, thing, edge, drop, unseen ground, or 0.25 m before a person."""
        V, (x, y) = self.view, self.pos[:2]
        if V is None or self.k <= self.STAND:
            return 0.0
        i, j = [int(np.clip((q - o) / CELL, 0, V.n - 1)) for q, o in ((y, V.c[1]), (x, V.c[0]))]
        near = min((math.hypot(q[0] + t * q[2] - x, q[1] + t * q[3] - y) - q[4] for q in self._crowd() for t in (0.0, 0.5)), default=9.0) - self.SLOW
        return round(float(np.clip(min(V.Dw[i, j], V.Dl[i, j] + Terrain.BEYOND, V.unseen[i, j], near), 0.0, far)), 2)

    def _rooms(self, far=2.0, r=0.32):
        """Metres that the folded robot (a disc) can roll straight from here in the directions k * 22.5 deg of the odometry frame. Where it already is
        too close to something it may go on as long as that gets it away."""
        V = self.view
        if V is None or self.k <= self.STAND:
            return (0.0,) * 16
        d, a = np.arange(0.0, far + 1e-6, CELL), np.arange(16) * math.pi / 8
        X, Y = self.pos[0] + np.outer(np.cos(a), d), self.pos[1] + np.outer(np.sin(a), d)
        i, j = [np.clip(((q - o) / CELL).astype(int), 0, V.n - 1) for q, o in ((Y, V.c[1]), (X, V.c[0]))]
        room = np.minimum(np.minimum(V.Dw[i, j], V.Dl[i, j] + Terrain.BEYOND), V.unseen[i, j])
        for q in self._crowd():
            for t in (0.0, 0.5):
                room = np.minimum(room, np.hypot(X - q[0] - t * q[2], Y - q[1] - t * q[3]) - q[4] - self.SLOW)
        ok = np.c_[np.ones(16, bool), (room[:, 1:] >= r) | (room[:, 1:] > room[:, :-1] + 0.3 * CELL)]
        # (the grid's distances grow in steps: over two cells counts as well)
        ok[:, 2:] |= room[:, 2:] > room[:, :-2] + 0.6 * CELL
        return tuple(round(float(d[n - 1]), 2) for n in np.where(ok.all(1), len(d), ok.argmin(1)))

    def _arms_free(self):
        """Nobody within SLOW of the circle that the arms sweep whichever way they lie, and nothing where they come down."""
        near = min((math.hypot(q[0] + t * q[2] - self.pos[0], q[1] + t * q[3] - self.pos[1]) - q[4] for q in self._crowd() for t in (0.0, 0.5, 1.0)), default=9.0)
        return bool(self.view is not None and near > self.SWEEP + self.SLOW and self.view.clearance(self.pos[0], self.pos[1], self.yaw) > 0.0)

    def _escapes(self, v, w):
        """Does this command, kept up, get out of the way of whoever is about to walk into the robot? If not, it stands: a start or a turn that comes too
        late, or is taken back a moment later, gains centimetres, and who walks up to a robot, or steps round it, has to find it standing."""
        x, y, th = self._x0()[:3]
        for t in self.SOON[1:] + (1.25, 1.5):
            s = max(t - 0.3, 0.0)                                  # until it moves
            if self._air(x + v * s * math.cos(th + w * s / 2), y + v * s * math.sin(th + w * s / 2), th + w * s, ahead=(t,)) < 0.02:
                return False
        return True

    def _air(self, x=None, y=None, th=None, ahead=(0.0,)):
        """Air between the robot's outline at a pose (where it is) and whoever is nearest, now or in so many seconds."""
        x, y, th = (*self.pos[:2], self.yaw) if x is None else (x, y, th)
        return min((fast.gap(x, y, math.cos(th), math.sin(th), q[0] + t * q[2], q[1] + t * q[3], q[4], BALL, _ARMS)[0] for q in self._crowd() for t in ahead), default=9.0)

    def _plan_field(self, t):
        """Far field once a second, near field twice, in the background on the robot."""
        g, h = self._goal_odom()
        f = self.field
        f.max_step = min(Caps.highest, self.max_step or 1.0)
        turned = (h is None) != (f.goal_h is None) or h is not None and abs(math.remainder(h - f.goal_h, 2 * math.pi)) > 0.05
        if f.goal is None or np.linalg.norm(g - f.goal) > 0.05 or turned:       # (another heading at the same place is another goal)
            f.set_goal(g, h, self.goal["r"])
        # people standing still are in the way; walking ones are the local planner's business
        room = max(min(self._air(), self.SLOW) + 0.02, 0.0)           # (whoever has come nearer than that does not shut the robot in)
        still = [(q[1], q[2], q[7] + room, t + 1.0) for q in self.people if math.hypot(q[3], q[4]) < 0.2]
        stay = {k.id for k in self.tracker.tracks if k.still > self.tracker.FORGET}
        f.standing = [(q[1], q[2], q[7] + room, t + 1.0) for q in self.people if q[0] in stay]         # not going to move on: another way, if there is one
        if t - self.t_far >= 0.99 or f.G is None:
            before = getattr(f, "observation", None)
            aim = None
            if (getattr(self, "inspect_drops", False) and self.sure is True
                    and self.goal["frame"] == "map" and self.p2m is not None and f.atlas is not None
                    and not self.deaf and not self.low and not self.on_edge):
                from inspect_drop import select
                eta = self.far_was if self.t_far > 0 else 0.
                aim = select(f, self.pos[:2], eta, Caps.v_max, t)
            if aim is not None:
                f.far(self.pos[:2], self.p2m, t, still, observation=aim)
                if not math.isfinite(f.far_at(self.pos[:2])):
                    # A blocked vantage point cannot veto the mission goal.
                    f.inspection["done"] = True
                    aim = None
            if aim is None:
                f.far(self.pos[:2], self.p2m, t, still)
            if (before is None) != (aim is None):
                self.log.append(dict(t=round(t, 1), state="inspection",
                                     why="return to goal" if aim is None else "revisit suspected drop",
                                     aim=None if aim is None else np.round(aim, 2).tolist()))
                self.t_near = -9.
            self.t_far = t
            far = f.far_at(self.pos[:2])
            if far > self.far_was + 5.0:                            # turned round by what it found out. Again and again within a minute or two: a fault, to be seen in the log
                self.turned = [q for q in self.turned if t - q < 120.0] + [t]
                if len(self.turned) >= 4:
                    self.log.append(dict(t=round(t, 1), state="fault", why=f"goes to and fro between two ways: {len(self.turned)} turns in 2 min, {self.far_was:.0f} s or {far:.0f} s"))
            self.far_was = far
            self._shut_in(t)
            if not math.isfinite(f.far_at(self.pos[:2])):                 # shut in: the jams that are older may have cleared
                old = lambda q: q[2] == 0.3 and t < q[3] < t + self.JAM - self.AGAIN  # noqa: E731
                for J in [f.blocked] + ([f.atlas.jams] if f.atlas is not None else []):
                    J[:] = [q for q in J if not old(q)]
        if t - self.t_near >= 0.49 or f.V is None:
            f.near(self.pos[:2], self.p2m, t, still)
            f.keep(self.pos[0], self.pos[1], self.yaw)
            self.t_near = t

    def _x0(self):
        """State when this tick's command takes effect."""
        th = self.yaw + self.w * LATENCY
        return np.array([self.pos[0] + self.v * LATENCY * math.cos(th), self.pos[1] + self.v * LATENCY * math.sin(th), th, self.v, self.w])

    # ---------------------------------------------------------------- behaviours
    def _behave(self, p):
        g, h_goal = self.field.goal, self.field.goal_h
        d = float(np.linalg.norm(g - self.pos[:2]))
        mode = p.get("mode")
        if mode in ("getup", "ball", "unfold", "fold"):
            if self.state != "getting up":
                self.falls += mode == "getup"
            self.fell = mode == "getup" or (self.fell and self.state == "getting up")
            self._say("getting up", "fell over" if mode == "getup" else "standing up on the arms", mode=mode)
            self.edge = None
            self.local.reset()
            self._out(0, 0, hold=True, request="unfold" if mode == "ball" else None)
            return
        if self.low:
            self._say("getting up", "raising the mast", mode=mode)
            self._out(0, 0, hold=True)
            return
        if self.wait and mode != "climb":
            self._say("wait", self.wait)
            self._out(0, 0, hold=True)
            return
        if self.edge is not None:
            if self._cross(p):
                return
        if self.escape is not None and self._escape(p):
            return
        if mode == "climb":
            return self._carried()
        if d < self.goal["r"] + 0.05 and (h_goal is None or abs(wrap(h_goal - self.yaw)) < 0.12):
            if self.sure is not True:                              # by a provisional map it can be the same place in another street
                self.there = self.there if self.state == "unsure" else self.t
                self._say("unsure", self.UNSURE)
                self._out(0, 0, hold=True)
                return
            self.arrived = True
            self._say("arrived", "at the goal", error=round(d, 2))
            self._out(0, 0, hold=True)
            return
        if self.touch is not None and self.t - self.touch["t"] > 1.5:       # backed off and looked again: a step with a flat top?
            q, self.touch = self.touch, None
            n = np.array([math.cos(q["a"]), math.sin(q["a"])])
            m = self._measure_edge(q["q"], n, n)
            if m:
                self._trace_edge(m)
            self.log.append(dict(t=round(self.t, 1), state="touch", why=f"a {100 * m['h']:.0f} cm edge: can be crossed" if m else "no edge to be seen there: closed"))
            if m is None:
                self.field.blocked.append((float(q["q"][0]), float(q["q"][1]), 0.25, self.t + 60.0))
                self.t_far = self.t_near = -9.0
        if self._touched(p) or self._stuck(d, p):
            return
        now = self._refused(p)
        x0 = self._x0()
        watch = 1.0 if self.t - self.people_seen < 60 else 0.4
        v, w = self.local.plan(x0, self.view, self.field, self.movers, now=now, watch=watch)
        if self._edge_ahead():
            if self._cross(p):
                return
        if self._look(p, v, w):
            return
        self._narrate(v, w, d)
        self._out(v, w, way=self.local.U)

    CAMERA = math.radians(35)                                      # to either side of straight ahead: seen by the front depth camera from 0.45 m on

    def _look(self, p, v, w):
        """The ground its way leads over has never been seen, and it stands before it: turn until a part of the LiDAR that works, or the front camera,
        looks there. Waiting shows nothing new."""
        q, (x, y, th) = self.look, self._x0()[:3]
        if q is None:
            at = None
            if self.k > self.STAND and abs(self.v) < 0.08 and all(math.hypot(u[1] - x, u[2] - y) > 1.5 for u in self.people):
                d, *at = self.view.unseen_foot(x, y, th, v, w, where=True) if abs(v) > 0.05 else (9.0,)
                if d > UNSEEN + 0.05:
                    at = self.view.unseen_near(x, y, th, math.copysign(1.0, v)) if abs(v) > 0.05 and self.view.free_way(x, y, th, v, w) < 0.25 else None
                    at = at or (self.view.unseen_on(self.local.path) if abs(self.w) < 0.3 else None)
            if at is None or self.looked is not None and self.t - self.looked[2] < 20.0 and math.hypot(at[0] - self.looked[0], at[1] - self.looked[1]) < 0.3:
                self.t_look = self.t
                return False
            if self.t - self.t_look < 0.5:
                return False
            a, b = at
            eyes, n = self.terrain.eyes, len(self.terrain.eyes)
            to, far = wrap(math.atan2(b - y, a - x) - th), math.hypot(a - x, b - y)
            best = None
            for sg in (1, -1):
                for k in range(1, 31):
                    e = wrap(to - sg * k * math.pi / 30)
                    if self.view.clearance(x, y, th + sg * k * math.pi / 30, edges=True) < 0.02:
                        break
                    if abs(e) < self.CAMERA - 0.1 and far > 0.45 or far > 0.6 and eyes[[int((e / (2 * math.pi) + 1) * n + i) % n for i in (-2, -1, 0, 1, 2)]].all():
                        best = (k, sg) if best is None or k < best[0] else best
                        break
            self.looked = a, b, self.t
            if best is None:
                if far < 0.6:                                      # beside its wheels, where no sensor looks: from half a metre away it is in sight
                    self.escape = dict(t=self.t, d=0.5, why="ground beside it that it has never seen: making room to see it")
                    return self._escape(p)
                return False
            q = self.look = dict(p=(a, b), th=wrap(th + best[1] * best[0] * math.pi / 30), t=self.t)
        i, j = [int(np.clip((u - o) / CELL, 0, self.view.n - 1)) for u, o in ((q["p"][1], self.view.c[1]), (q["p"][0], self.view.c[0]))]
        e = wrap(q["th"] - self.yaw)
        if self.view.unseen[i, j] > 0.15 or self.t - q["t"] > 5.0 or abs(e) < 0.06:
            self.look, self.looked = None, (*q["p"], self.t)
            self.t_far = self.t_near = -9.0
            return False
        self._say("look", "has not seen the ground there yet: turns until it does", left=round(math.degrees(abs(e))))
        self._out(0.0, math.copysign(min(1.2, 0.3 + 2.0 * abs(e)), e))
        return True

    def _narrate(self, v, w, d):
        """Names what the trajectory optimiser is doing, from its own numbers."""
        L, eta = self.local, float(self.field.value(self.pos[0], self.pos[1], self.yaw))
        near = min(((math.hypot(q[1] - self.pos[0], q[2] - self.pos[1]), q) for q in self.people), default=None, key=lambda a: a[0])
        base = dict(eta=round(eta, 1), dist=round(d, 1), v=round(v, 2), w=round(w, 2))
        cl = self.view.clearance(self.pos[0], self.pos[1], self.yaw)
        if eta >= self.field.vmax - 1e-3:
            self._say("search", "no way known yet: looking for one", **base)
        elif near is not None and near[0] < 3.0 and abs(v) < 0.25:
            self._say("yield", "letting a person pass", person=round(near[0], 1), **base)
        elif near is not None and near[0] < 2.5:
            self._say("drive", "going round a person", person=round(near[0], 1), **base)
        elif cl < 0.12:
            self._say("drive", "narrow passage: slow and centred", room=round(cl, 2), **base)
        elif L.path and L.path[0][3] == 0 and abs(v) < 0.3:
            self._say("drive", "turning towards the way", **base)
        else:
            self._say("drive", "on the fastest way", **base)

    # ---------------------------------------------------------------- edges
    def _edge_ahead(self):
        """Does the way lead over an edge within reach? Then measure the edge and choose the line to cross it on."""
        if not self.view.edges or self.t < self.no_edge_until:
            return False
        V, far = self.view, 0.0
        P = [q[:2] for q in self.local.path]
        for i, q in enumerate(P):
            if i:
                far += math.hypot(q[0] - P[i - 1][0], q[1] - P[i - 1][1])
            if far > 1.5:
                return False
            if fast._near(V.E, q[0], q[1], V.c[0], V.c[1], CELL, V.n, 9.0) < 0.06:
                break
            # passing over the end of one, square on: the wheels are not on the axle's centre
            if i and fast._near(V.E, q[0], q[1], V.c[0], V.c[1], CELL, V.n, 9.0) < 0.20:
                a = math.atan2(q[1] - P[i - 1][1], q[0] - P[i - 1][0])
                if abs(math.cos(a - fast._near(V.Ephi, q[0], q[1], V.c[0], V.c[1], CELL, V.n, 0.0))) > 0.94:
                    break
        else:
            return False
        if self.sure is not True:                                   # on a place in the map that is not certain nothing is climbed
            return False
        j = min(i + 2, len(P) - 1)
        k = max(i - 3, 0)
        way = np.array(P[j]) - np.array(P[k] if k != j else self.pos[:2])
        e = self._measure_edge(np.array(q), way)
        if e is None:
            return False
        if abs(e["h"]) > self.field.max_step:                       # measured closely it is higher than what may be crossed: so it is for the planner from now on
            self.terrain.touched.append((float(e["p"][0]), float(e["p"][1]), math.atan2(e["n"][1], e["n"][0]), abs(e["h"])))
            self._trace_edge(e, abs(e["h"]))
            self.no_edge_until = self.t + 0.5
            return False
        self.edge = e
        e["what"] = f"squaring up to a {abs(e['h']) * 100:.0f} cm edge"
        self.edge_t, self.edge_phase, self.edge_try = self.t, "align", 0
        return True

    def _measure_edge(self, q, way, n0=None):
        """The straight edge near q: point on it, normal (along the way), step height (+ up), sideways room. The line is the one
        that best splits the heights around it into two levels: no threshold, and every cell counts."""
        T, m = self.terrain, self.map
        i, j = m.idx(*q)
        r = int(0.75 / CELL)
        s = (slice(i - r, i + r + 1), slice(j - r, j + r + 1))
        X, Y = np.meshgrid((np.arange(-r, r + 1)) * CELL, (np.arange(-r, r + 1)) * CELL)
        o = np.array([m.org[0] + (j + 0.5) * CELL, m.org[1] + (i + 0.5) * CELL])
        h, e = m.h[s], T.edge[s] > 0
        ok = np.isfinite(h) & ~T.tall[s]
        if n0 is None:
            k = e & (np.hypot(X, Y) < 0.45)
            if k.sum() < 6:
                return None
            c, sn = np.cos(2 * T.phi[s][k]).mean(), np.sin(2 * T.phi[s][k]).mean()
            if math.hypot(c, sn) < 0.6:
                return None
            n0 = np.array([math.cos(0.5 * math.atan2(sn, c)), math.sin(0.5 * math.atan2(sn, c))])
            if n0 @ way < 0:
                n0 = -n0
            u = X[k] * n0[0] + Y[k] * n0[1]
            c0 = float(np.median(u[np.argsort(np.abs(u))[:max(6, len(u) // 3)]]))
        else:
            c0 = float((q - o) @ n0)
        a0 = math.atan2(n0[1], n0[0])
        x, y, z = X[ok], Y[ok], h[ok].astype(float)
        for span, half in ((0.30, 0.16), (0.10, 0.13), (0.04, 0.13)):   # narrower than half a tread: one edge of a flight at a time
            u, v = x * math.cos(a0) + y * math.sin(a0) - c0, -x * math.sin(a0) + y * math.cos(a0)
            k = (np.abs(u) < half) & (np.abs(v) < 0.7)
            if k.sum() < 30:
                return None
            zk = z[k]
            A = a0 + np.linspace(-span, span, 25)
            U = x[k][:, None] * np.cos(A) + y[k][:, None] * np.sin(A)  # (cells, angles)
            I = np.argsort(U, 0)
            Z, U = zk[I], np.take_along_axis(U, I, 0)
            N = len(zk)
            c1, c2, w = np.cumsum(Z, 0)[4:-5], Z.sum(0), np.arange(5, N - 4)[:, None]
            gain = c1 ** 2 / w + (c2 - c1) ** 2 / (N - w)              # what a two-level split explains
            b = np.unravel_index(np.argmax(gain), gain.shape)
            # many angles split a grid the same way: take the mean of all, by likelihood
            i_, a_ = gain.argmax(0), np.arange(len(A))
            s2 = max(float((zk ** 2).sum() - gain[b]) / N, 0.008 ** 2)
            w_ = np.exp((gain[i_, a_] - gain[b]) / (2 * s2))
            w_ /= w_.sum()
            a0, c0 = float(w_ @ A), float(w_ @ (0.5 * (U[4 + i_, a_] + U[5 + i_, a_])))
            lo, hi = c1[b] / w[b[0], 0], (c2[b[1]] - c1[b]) / (N - w[b[0], 0])
            left = float((zk ** 2).sum() - gain[b]) / N                # unexplained variance
        dh = float(hi - lo)
        u, v = x * math.cos(a0) + y * math.sin(a0) - c0, -x * math.sin(a0) + y * math.cos(a0)
        k = (np.abs(u) < 0.21) & (np.abs(u) > 0.065) & (np.abs(v) < 0.5)                 # beyond the slope of the ground, its face left out
        _, grade, step = np.linalg.lstsq(np.c_[np.ones(k.sum()), u[k], u[k] > 0], z[k], rcond=None)[0] if k.sum() > 20 else (0.0, 0.0, 0.0)
        height = dh
        k = (np.abs(u) < 0.45) & (np.abs(u) > 0.20) & (np.abs(v) < 0.5)                  # its height: the levels on either side of where the sensors smear it
        if min((k & (u > 0)).sum(), (k & (u < 0)).sum()) > 20:
            far = np.linalg.lstsq(np.c_[np.ones(k.sum()), u[k], u[k] > 0], z[k], rcond=None)[0][2]
            if far * dh > 0:                                        # no more than what is seen to rise there: behind a ridge the ground falls again and tilts the fit
                a, bin_, near = u * math.copysign(1, dh), (np.abs(u) * 20).astype(int), np.abs(v) < 0.5
                top = [float(np.median(z[c])) for c in (near & (a > 0) & (bin_ == n) for n in range(1, 9)) if c.sum() > 5]
                c = near & (a < -0.10) & (a > -0.25)
                height = math.copysign(min(abs(far), max(max(top) - float(np.median(z[c])), abs(dh)) if top and c.sum() > 5 else 9.0), dh)
        felt = any(math.hypot(o[0] + c0 * math.cos(a0) - t[0], o[1] + c0 * math.sin(a0) - t[1]) < 0.4 for t in T.touched)
        if abs(step) < Caps.edge * (0.5 if felt else 1.0) or left > (0.25 * dh) ** 2 + 0.012 ** 2:
            return None
        nrm = np.array([math.cos(a0), math.sin(a0)])
        tang = np.array([-nrm[1], nrm[0]])
        p0 = o + c0 * nrm + tang * ((q - o) @ tang)
        sure = True
        if not Caps.stairs:                                         # behind it there has to be flat ground, seen, as long as the robot's stance
            u, v = np.meshgrid(np.arange(0.20, Caps.landing, CELL), np.arange(-0.2, 0.21, CELL))
            i, j = m.idx(p0[0] + u * nrm[0] - v * nrm[1], p0[1] + u * nrm[1] + v * nrm[0])
            z, seen = m.h[i, j], np.isfinite(m.h[i, j])
            n = seen.sum(0)
            z = np.where(n > 3, np.where(seen, z, 0).sum(0) / np.maximum(n, 1), np.nan) - u[0] * grade
            if T.tall[i, j].mean() > 0.05 or seen.mean() < 0.4 or np.nan_to_num(np.abs(z[4:] - z[:-4])).max() > Caps.second:
                return None
            sure = seen.mean() > 0.8
        # sideways to where there is most room on both sides of the edge
        room = lambda b: min(0.4, *(self.view.clearance(*(p0 + b * tang + d * nrm), a0) for d in (-0.8, -0.4, 0.4, 0.8)))  # noqa: E731
        best = max((room(b) - 0.15 * abs(b), -abs(b), b) for b in (0.0, -0.15, 0.15, -0.3, 0.3, -0.45, 0.45))
        return dict(p=p0 + best[2] * tang, n=nrm, h=height, room=best[0], sure=sure)

    def _trace_edge(self, m, h=Caps.roll_over, step=0.35, far=4.0):
        """A touched edge does not end where it was touched: follow it both ways for as long as the step goes on."""
        for sg in (1, -1):
            q, n = m["p"], m["n"]
            for _ in range(int(far / step)):
                e = self._measure_edge(q + sg * step * np.array([-n[1], n[0]]), n, n)
                if e is None or e["n"] @ n < 0.95 or e["h"] * m["h"] < 0:
                    break
                q, n = q + sg * step * np.array([-n[1], n[0]]), e["n"]
                q = q + n * float((e["p"] - q) @ n)
                self.terrain.touched.append((float(q[0]), float(q[1]), math.atan2(n[1], n[0]), h))

    def _h(self, x, y):
        i, j = self.map.idx(x, y)
        n = self.map.N - 1
        return self.map.h[np.clip(i, 0, n), np.clip(j, 0, n)]

    def _carried(self):
        """The low level climbs something small that was not planned as an edge (rubble): straight on or straight back, to where
        there is room."""
        sg = 1 if self.cmd["v"] >= 0 else -1
        if self._ahead(sg) < self.TOUCH:
            sg = -sg
        go = self._ahead(sg) >= self.TOUCH
        self._say("climb", "over uneven ground, " + ("forwards" if sg > 0 else "backwards") if go else "no room to go on or back: standing still", room=round(self._ahead(sg), 2))
        self._out(0.3 * sg if go else 0.0, 0.0, hold=not go)

    TOUCH = 0.01                                  # m of air below which nothing moves that way while climbing (it cannot steer)

    def _ahead(self, sg):
        """Least air around the robot's outline over the next 0.35 m straight on (sg 1) or back (-1), more than it needs to stop."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return min(self.view.clearance(self.pos[0] + sg * r * c, self.pos[1] + sg * r * s, self.yaw) for r in (0.05, 0.15, 0.25, 0.35))

    RUN_UP = 0.80                                 # from the edge to where the robot must stand square (axle)

    def _cross(self, p):
        """Square up, then straight over at the climbing speed. Stairs are one edge after another on the same line."""
        e = self.edge
        d = self.pos[:2] - e["p"]
        al, lat = float(d @ e["n"]), float(d @ [-e["n"][1], e["n"][0]])
        hd = wrap(self.yaw - math.atan2(e["n"][1], e["n"][0]))
        up = "up" if e["h"] > 0 else "down"
        on = p["busy"] or mode_climb(p)
        info = dict(height=round(e["h"], 2), distance=round(-al, 2), side=round(lat, 2), angle=round(math.degrees(hd), 1))
        if self.edge_phase == "align":
            if al > -0.25 and not on or self.t - self.edge_t > 15:
                self.edge = None                                     # the way went elsewhere
                self.no_edge_until = self.t + 1.0
                return False
            if al < -1.9:
                self.edge = None
                return False
            m = self._measure_edge(e["p"], e["n"], e["n"])            # better from close by: keep measuring
            if m is not None:
                k = 0.4
                n = (1 - k) * e["n"] + k * m["n"]
                e["n"] = n / np.linalg.norm(n)
                e["p"] = e["p"] + e["n"] * (k * float((m["p"] - e["p"]) @ e["n"]))
                e["h"] += k * (m["h"] - e["h"])
                e["seen"], e["sure"] = e.get("seen", 0) + 1, m["sure"]
            if -self.RUN_UP - 0.35 < al < -self.RUN_UP + 0.15 and abs(hd) < 0.04 and abs(self.w) < 0.25 and abs(lat) < 0.15 and e.get("seen", 0) >= 5 and e["sure"]:
                e["p"] = e["p"] + np.array([-e["n"][1], e["n"][0]]) * lat   # straight on from here, not back to the line
                self.edge_phase, self.edge_t, self.edge_best = "climb", self.t, al
            else:
                if -self.RUN_UP - 0.35 < al < -self.RUN_UP + 0.22 and abs(lat) < 0.12 and abs(self.v) < 0.3:   # there: turn on the spot
                    self._say("align", e["what"], **info)
                    self._out(float(np.clip(-0.5 * (al + self.RUN_UP), -0.15, 0.15)), float(np.clip(-2.5 * hd, -1.2, 1.2)))
                    return True
                return self._cross_drive(e, info, up)
        # over the edge
        if al > self.edge_best + 0.04 or self.t - self.gave < 0.15:
            self.edge_best, self.edge_t = max(al, self.edge_best), self.t
        ahead = self._next_edge(e, al)
        if al > 0.62 and not on and not ahead:
            self.edge, self.trail = None, []                         # the slow way over it is no sign of being stuck
            self.local.reset()
            self._say("drive", "over the edge", **info)
            return False
        stop = self._someone_on(e, al)
        if stop and not on and al < -0.45:
            e.setdefault("wait", self.t)
            if self.t - e["wait"] > 12.0:                            # they are staying: another way, or later again
                self.field.blocked.append((float(e["p"][0]), float(e["p"][1]), 0.6, self.t + 20))
                self.t_far = self.t_near = -9.0
                self.edge = None
                return False
            self._say("yield", "somebody is on the way over the edge: waiting", **info)
            self.edge_t = self.t
            self._out(0, 0, hold=True)
            return True
        shut = self._ahead(1) < self.TOUCH                            # an obstacle on the line: whatever was planned, not that way
        if shut or self.t - self.edge_t > 9.0 or (p.get("blocked") and self.t - self.edge_t > 2.0):       # back off, and go another way
            self.field.blocked.append((float(e["p"][0]), float(e["p"][1]), 0.5, self.t + 60))
            self.t_far = self.t_near = -9.0
            self.edge = None
            self.escape = dict(t=self.t, d=1.0, T=15.0, h=self.yaw + math.pi, why=f"this edge does not work ({'an obstacle behind it' if shut else p.get('blocked') or 'no progress'}): backing off")
            return False
        self._say("climb", ("climbing up " if up == "up" else "stepping down ") + (f"{abs(e['h']) * 100:.0f} cm"), **info)
        w = -2.0 * hd - 1.6 * math.atan(1.5 * lat)
        self._out(Caps.v_climb if up == "up" else 0.28, float(np.clip(w, -0.35, 0.35)))
        return True

    def _cross_drive(self, e, info, up):
        self._say("align", e["what"], **info)
        if e.get("t_field") != self.t_near or np.linalg.norm(e["p0"] - e["p"]) > 0.05:
            e["t_field"], e["p0"] = self.t_near, e["p"].copy()
            e["field"] = self.field.stand(e["p"], math.atan2(e["n"][1], e["n"][0]), (self.RUN_UP - 0.12, self.RUN_UP + 0.3))
        v, w = self.local.plan(self._x0(), self.view, e["field"], self.movers, lim=(-0.5, 1.0, 1.5))
        self._out(v, w, way=self.local.U)
        return True

    def _next_edge(self, e, al):
        """Another edge within the robot's length ahead on the same line?"""
        V = self.view
        for d in np.arange(max(al, 0.1) + 0.05, al + 0.65, CELL):
            q = e["p"] + d * e["n"]
            if fast._near(V.E, q[0], q[1], V.c[0], V.c[1], CELL, V.n, 9.0) < 0.04:
                return True
        return False

    def _someone_on(self, e, al):
        for q in self.movers:
            for t in (0.0, 1.0, 2.0):
                r = np.array([q[1] + q[3] * t, q[2] + q[4] * t]) - e["p"]
                if -1.2 < r @ e["n"] < 1.8 and abs(r @ [-e["n"][1], e["n"][0]]) < 0.9:
                    return True
        return False

    # ---------------------------------------------------------------- stuck
    def _touched(self, p):
        """The wheels are told to go and do not: something is in the way that the map does not hold (a low edge, glass). Not to
        be pushed or climbed: stop, remember the place, back off and look again from there."""
        if self.on_edge:                                            # climbing, or the low level is busy with something: it waits there on purpose
            self.held = self.held_w = 0
            return False
        lim = p.get("limits") or (-9.0, 9.0, 0.0)
        v = min(max(self.cmd["v"], lim[0]), lim[1])
        gain, self.v_was = (self.v - self.v_was) * (1 if v > 0 else -1), self.v
        slow = abs(v) > 0.15 and self.v * v < 0.4 * v * v and not self.cmd["hold"]    # (a robot with a wedged foot still creeps, on slipping wheels)
        self.held = 0 if not slow else self.held + (gain < 0.02)    # (who still gathers speed at 0.2 m/s2 or more is only starting)
        if abs(self.v) > 0.08:
            self.went = 1 if self.v > 0 else -1
        w = min(max(self.cmd["w"], -lim[2]), lim[2]) if len(lim) > 2 and p.get("limits") else self.cmd["w"]     # (on a steep slope it is not let turn)
        turn = abs(v) < 0.15 and abs(w) > 0.4 and self.w * w < 0.25 * w * w and self.back is None and not self.cmd["hold"]
        self.held_w = 0 if not turn else self.held_w + 1
        if self.held_w >= 6:                                        # told to turn and does not: held at a foot. Out of there the way it came
            self.held_w = 0
            self.touches.append((round(self.t, 1), *np.round(self.pos[:2], 2)))
            self.back = dict(t=self.t, p=self.pos[:2].copy(), v=-0.3 * self.went, w=0.0)
            self._say("recover", "told to turn and does not: held by something, going back the way it came")
            self._out(0.0, 0.0)
            return True
        if self.held < 5:
            return False
        self.held, s = 0, 1 if v > 0 else -1
        r = 0.20                                                    # wheels stand against 45 mm 0.16 m ahead of the axle, against a wall 0.3 m
        q = self.pos[:2] + s * r * np.array([math.cos(self.yaw), math.sin(self.yaw)])
        a = self.yaw if s > 0 else wrap(self.yaw + math.pi)
        self.touches.append((round(self.t, 1), *np.round(q, 2)))
        self.touch = dict(t=self.t, q=q, a=a)
        self.terrain.touched.append((float(q[0]), float(q[1]), a, Caps.roll_over))
        self.t_far = self.t_near = -9.0
        self.local.reset()
        self.back = dict(t=self.t, p=self.pos[:2].copy(), v=-0.3 * s, w=0.0)
        self.escape = dict(t=self.t, d=0.5, h=wrap(self.yaw + (math.pi if s > 0 else 0.0)), why="touched something the map does not show: backing off and looking again")
        return self._escape(p)

    def _refused(self, p):
        """Speed the low level allows now. It does not drive onto a side slope on which it could hardly stand, nor backwards over an edge:
        the other way is free, and after a second the place is closed for a while."""
        lim = p.get("limits")
        if p.get("blocked") not in ("side slope", "edge behind", "not passable") or lim is None:
            self.no_go = 0
            return lim
        s = 1 if self.cmd["v"] > 0 else -1
        self.no_go += 1
        if self.no_go == 10:
            q = self.pos[:2] + s * 0.45 * np.array([math.cos(self.yaw), math.sin(self.yaw)])
            self.field.blocked.append((float(q[0]), float(q[1]), 0.10, self.t + 30.0))
            self.t_far = self.t_near = -9.0
            self.local.reset()
            self.log.append(dict(t=round(self.t, 1), state="drive", why=f"the controller refuses to go on ({p['blocked']}): another way"))
        return (-0.35, max(lim[1], 0.0), lim[2]) if s > 0 else (min(lim[0], 0.0), 0.35, lim[2])

    def _stuck(self, d, p):
        """No progress in time-to-go for a while, and nobody to wait for: change something."""
        t, eta = self.t, float(self.field.value(self.pos[0], self.pos[1], self.yaw))
        self.trail.append((t, self.pos[0], self.pos[1], self.yaw, eta))
        while self.trail and t - self.trail[0][0] > 12.0:
            self.trail.pop(0)
        if t - self.trail[0][0] < 4.8 or t - self.t_escape < 5.0:
            return False
        L = np.array(self.trail)                                      # standing for 5 s, or back and forth for 12 s
        A = L[L[:, 0] > t - 5.05]
        moved = lambda q: max(np.ptp(q[:, 1]), np.ptp(q[:, 2]))  # noqa: E731
        if (moved(A) > 0.35 or A[0, 4] - A[-1, 4] > 0.6) and (t - L[0, 0] < 11.8 or moved(L) > 1.2 or L[0, 4] - L[-1, 4] > 1.0):
            return False
        if any(math.hypot(q[1] - self.pos[0], q[2] - self.pos[1]) < 1.5 for q in self.people) and t - self.t_escape < 12.0:
            return False
        self.n_stuck += 1
        self.stuck_at = [q for q in self.stuck_at if t - q[0] < 120.0] + [(t, self.pos[0], self.pos[1])]
        here = sum(math.hypot(q[1] - self.pos[0], q[2] - self.pos[1]) < 2.0 for q in self.stuck_at)
        self.t_escape = t
        self.trail.clear()
        self.local.reset()
        self.map.forget(self.pos[:2], 2.0, t - 1.0)                    # what is there will be seen again
        if here % 3 == 0 and self.local.path:                          # the way does not work: close it for a while, a short one if it may have been people
            jam = self.JAM if t - self.people_near > 15.0 else 60.0
            way = np.array([q[:2] for q in self.local.path])
            way = way[np.hypot(*(way - self.pos[:2]).T) < 2.0] if len(way) > 1 else way
            way = way if len(way) > 1 else np.array([self.pos[:2], self.local.path[-1][:2]])
            h = np.arctan2(*np.gradient(way, axis=0).T[::-1])
            q = way[np.argmin([self.view.clearance(x, y, a) for (x, y), a in zip(way, h)])]        # at its narrowest
            self.field.blocked.append((q[0], q[1], 0.3, t + jam))
            if self.field.atlas is not None and self.p2m is not None:
                c, s, tx, ty = self.p2m
                self.field.atlas.jams.append((c * q[0] - s * q[1] + tx, s * q[0] + c * q[1] + ty, 0.3, t + jam))
        self.escape = dict(t=t, d=0.5 + 0.2 * (self.n_stuck % 3), why="no progress: making room and looking again")
        self.t_far = self.t_near = -9.0
        return self._escape(p)

    def _escape(self, p):
        """Move to where there is more room, away from what is in front, for at most 3 s."""
        e = self.escape
        if self.t - e["t"] > e.get("T", 3.0) or ("p0" in e and np.linalg.norm(self.pos[:2] - e["p0"]) > e["d"]):
            self.escape = None
            self.t_escape = self.t
            return False
        if "p0" not in e:
            e["p0"] = self.pos[:2].copy()
            best = (-9.0, 0.0, None)
            for a in np.linspace(-math.pi, math.pi, 25)[:-1]:
                Q = [(self.pos[0] + r * math.cos(self.yaw + a), self.pos[1] + r * math.sin(self.yaw + a), self.yaw + a) for r in (0.25, 0.5, 0.75)]
                c = min(min(self.view.clearance(*q, edges=True), 0.5 * (self._air(*q, ahead=(0.0, 1.0)) - self.FREE)) for q in Q)
                q = c + 0.10 * math.cos(2 * a) - 0.10 * math.cos(a)            # straight back or ahead rather than sideways, back rather than ahead
                if q > best[0]:
                    best = (q, a, None)
            e.setdefault("h", wrap(self.yaw + best[1]))
        self._say("recover", e["why"])
        back = math.cos(e["h"] - self.yaw) < 0
        h = wrap(e["h"] + (math.pi if back else 0.0))
        if mode_climb(p) and back:                                   # off an edge again: straight, as slowly as it was climbed
            go = self._ahead(-1) >= self.TOUCH
            self._out(-0.3 if go else 0.0, 0.0, hold=not go)
            return True
        v, w = self.local.plan(self._x0(), self.view, self.field.along(e["p0"], h, -e["d"] if back else e["d"]), self.movers, lim=(-0.5, 0.5, 1.5))
        self._out(v, w, way=self.local.U)
        return True
