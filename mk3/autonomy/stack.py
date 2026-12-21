"""
The navigation stack for one goal: sensor packet in, command out, ten times a second. mission.py puts behaviours on top.

    a = Autonomy(prior=...); a.go_to(xy)
    cmd = a.step(packet)            # dict(v, w, hold, request)
    a.explain()                     # what it is doing and why, machine readable
"""
import math
import time

import numpy as np

from local_planner import LocalPlanner, View
from perception import ElevationMap, Tracker, register
from planner import Caps, GlobalPlanner, Terrain
from simworld import LIDAR_Z

LATENCY = 0.05                                # s from scan to command (measured compute time plus transport)
wrap = lambda a: math.remainder(a, 2 * math.pi)  # noqa: E731


class Autonomy:
    def __init__(self, prior=None, odometry=None, seed=0):
        self.prior, self.odo = prior, odometry
        self.local = LocalPlanner(seed)
        self.map = None
        self.goal = None
        self.p2m = None
        self.k = 0
        self.log = []
        self.state, self.why = "idle", {}
        self.ms = {}
        self.t_far = self.t_near = -9.0
        self.cmd = dict(v=0.0, w=0.0, hold=True, request=None)
        self.people_seen = -1e9
        self.hist = []

    # ---------------------------------------------------------------- goals
    def go_to(self, xy, heading=None, frame="map", r=0.25):
        """Goal in the prior map's frame (the start frame when there is no prior map) or in the odometry frame."""
        self.goal = dict(xy=np.asarray(xy, float), h=heading, frame=frame, r=r)
        self.t_far = self.t_near = -9.0
        self.arrived = False
        self._say("drive", "new goal", goal=[round(float(c), 2) for c in xy])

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
    def step(self, p):
        t0 = time.perf_counter()
        self.t = t = p["t"]
        pos, yaw = p["pos"].copy(), p["yaw"]
        R = p["R"]
        if self.map is None:
            self.map, self.tracker = ElevationMap(pos[:2]), Tracker()
            self.terrain = Terrain(self.map)
            self.field = GlobalPlanner(self.terrain, self.prior)
        if p["odom"] == "wheel" and self.k > 0:
            c = register(self.map, p["lidar"] @ R.T + pos, np.array([pos[0], pos[1]]), self.tracker.tracks)
            if c is not None:
                self.odo.correct(c[0], c[1], c[2], pos[:2])
                cz, sz = math.cos(c[2]), math.sin(c[2])
                R = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ R
                pos[:2] += c[:2]
                yaw += c[2]
        self.pos, self.yaw, self.v, self.w = pos, yaw, p["v"], p["w"]
        self.map.update(t, pos, R, np.array([0, 0, LIDAR_Z]), p["lidar"], np.concatenate(p["depth"]), self.tracker)
        t1 = time.perf_counter()
        self.terrain.update(pos[:2], 96 if self.k % 4 == 0 else 56)
        self.view = View(self.terrain, self.map, pos[:2], t)
        t2 = time.perf_counter()
        if p["map_pose"] is not None:
            m = p["map_pose"]
            d = m[2] - yaw
            c, s = math.cos(d), math.sin(d)
            self.p2m = (c, s, m[0] - (c * pos[0] - s * pos[1]), m[1] - (s * pos[0] + c * pos[1]))
        self.k += 1
        self.people = self.tracker.people()
        if self.people:
            self.people_seen = t
        if self.goal is None:
            self._out(0.0, 0.0, hold=True)
            return self.cmd
        self._plan_field(t)
        t3 = time.perf_counter()
        self._behave(p)
        t4 = time.perf_counter()
        for n, dt in (("map", t1 - t0), ("terrain", t2 - t1), ("field", t3 - t2), ("local", t4 - t3)):
            self.ms.setdefault(n, []).append(1e3 * dt)
        return self.cmd

    def _out(self, v, w, hold=False, request=None):
        self.cmd = dict(v=float(v), w=float(w), hold=hold, request=request)

    def _plan_field(self, t):
        """Far field once a second, near field twice, in the background on the robot."""
        g, h = self._goal_odom()
        f = self.field
        if f.goal is None or np.linalg.norm(g - f.goal) > 0.05:
            f.set_goal(g, h, self.goal["r"])
        # people standing still are in the way; walking ones are the local planner's business
        still = [(q[1], q[2], q[7] + 0.10, t + 1.0) for q in self.people if math.hypot(q[3], q[4]) < 0.2]
        if t - self.t_far >= 0.99 or f.G is None:
            f.far(self.pos[:2], self.p2m, t, still)
            self.t_far = t
        if t - self.t_near >= 0.49 or f.V is None:
            f.near(self.pos[:2], self.p2m, t, still)
            self.t_near = t

    def _x0(self):
        """State when this tick's command takes effect."""
        th = self.yaw + self.w * LATENCY
        return np.array([self.pos[0] + self.v * LATENCY * math.cos(th), self.pos[1] + self.v * LATENCY * math.sin(th), th, self.v, self.w])

    def _behave(self, p):
        g = self.field.goal
        d = float(np.linalg.norm(g - self.pos[:2]))
        if d < self.goal["r"] + 0.05 and self.goal["h"] is None:
            self.arrived = True
            self._say("arrived", "at the goal", error=round(d, 2))
            self._out(0, 0, hold=True)
            return
        v, w = self.local.plan(self._x0(), self.view, self.field, self.people, watch=1.0 if self.t - self.people_seen < 60 else 0.4)
        self._say("drive", "on the fastest way", eta=round(self.local.cost, 1), dist=round(d, 1))
        self._out(v, w)
