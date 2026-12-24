"""Optional, synthetic test_mission trials, separate from the robot and film.

The surveyed profile is restricted to the generator's verified, level plane.
"""

import math

import numpy as np

from follow_heading import set_heading
from follow_safe import CornerMission, PassingSpace
from mission import KEEP, Mission
from navworlds import World
from planner import Caps


def check_fixture(w):
    """The test generator certifies a level plane with vertical walls.

    Refuse to apply that certificate to any imported terrain or extra obstacle
    type. This is a construction check before simulation, never live perception.
    """
    if type(w) is not World or any(k in vars(w) for k in ("model", "ground", "xml")):
        raise ValueError("the generator must provide a standard test world")
    if w.name != "mission" or w.steps or w.hmap is not None or not np.array_equal(w.Rs, np.eye(3)):
        raise ValueError("outside the certified synthetic plane")
    for obj in w.statics:
        if not (obj.get("wall") and obj.get("kind") == "box"
                and np.array_equal(obj["quat"], [1., 0., 0., 0.])):
            raise ValueError("only vertical boundary walls and partitions allowed")
        vertices = np.asarray(obj["verts"]) + obj["pos"]
        if (vertices.shape != (8, 3) or not np.isfinite(vertices).all()
                or len(np.unique(vertices, axis=0)) != 8 or any(len(np.unique(v)) != 2 for v in vertices.T)):
            raise ValueError("expected a rectangular wall")
        z = vertices[:, 2]
        if not (z.min() <= 0. and z.max() >= 0.75):
            raise ValueError("a ledge or low obstacle cannot be certified as a wall")


def apply_floor_profile(ll, nav):
    """One tick of authorization for this test arena only."""
    active = nav.sure is True and nav.start is None and not nav.deaf
    ll.smooth = active
    nav.local.v_max = ll.V_KNOWN if active else ll.V_OWN


def project(goal, passage):
    """Project onto the committed side while preserving tangential progress."""
    n = passage.goal - passage.crossing
    return goal - min(float((goal - passage.goal) @ n / (n @ n)), 0.) * n


class ProjectedMission(CornerMission):
    """Carry the fresh guide objective along the safe side of another track."""

    def _waiting_place(self, passage, q):
        return passage.goal

    def _follow(self, p, cmd):
        if self.person is None:
            self.passing = PassingSpace()
        # No movement was attempted during a deliberate arrival. Start a
        # fresh window if a target update asks the robot to move again.
        if self.passing.active is not None and self.nav.state == "arrived":
            self.nav.trail.clear()
        out = Mission._follow(self, p, cmd)
        if self.task and self.task["observations_only"] and self.person and self.nav.goal is not None:
            passage = self.passing.choose(self.t, self.nav.pos[:2], self.nav.people)
            q = self.person
            if q["t"] == self.t and (not passage or passage.person != q["id"]):
                # If the person stops now, the lead term in Mission._follow
                # can put the goal too close. Retain the requested following
                # radius around the observation, preserving lateral progress.
                delta = self.nav.pos[:2] - q["x"]
                away = delta / max(np.linalg.norm(delta), 1.e-6)
                goal = self.nav.goal["xy"]
                self.nav.track(goal + max(KEEP - (goal - q["x"]) @ away, 0.) * away)
            if passage:
                g = self._waiting_place(passage, q)
                if self.person["id"] != passage.person and self.person["t"] == self.t:
                    g = project(self.nav.goal["xy"], passage)
                self.nav.track(g)
                self.data.update(yield_to=passage.person)
        return out


def update_waiting_place(passage, hits):
    """Keep the original side. A new measured strip can only push outward."""
    if len(hits) < 3:
        return
    n = passage.goal - passage.crossing
    n /= np.linalg.norm(n)
    # The median requires two supporting observations. Never add the same
    # displacement twice, even if the person stands beside the robot.
    gap = np.median([(passage.goal - x) @ n for _, x in hits[-3:]])
    passage.goal = passage.goal + max(0., KEEP + .20 - gap) * n


class RevalidatedMission(ProjectedMission):
    """Recheck a parked goal against fresh positions of the oncoming guide."""

    def _waiting_place(self, passage, q):
        if q["id"] == passage.person and q["t"] == self.t:
            update_waiting_place(passage, self.passing.history.get(passage.person, ()))
        return passage.goal


class ForwardMission(RevalidatedMission):
    """Give tracking an approach heading when backing cannot keep up."""

    def _follow(self, p, cmd):
        out = super()._follow(p, cmd)
        if self.task and self.task["observations_only"]:
            set_heading(self.nav, self.person, self.passing.active, self.t, Caps.v_back)
        return out


POLICIES = {
    "history": Mission,
    "corner": CornerMission,
    "projected": ProjectedMission,
    "revalidated": RevalidatedMission,
    "forward": ForwardMission,
}


class Trial:
    """One run. Only observation-derived targets and a floor permission go to control."""

    def __init__(self, floor, policy, seed, *, loads=False):
        self.measure_loads, self.loads = loads, None
        self.floor, self.policy, self.seed = floor, policy, seed
        self.controller = POLICIES[policy]
        self.d, self.gaps, self.speeds = [], [], []
        self.substep_air = math.inf
        self.heading_windows, self.heading_active = [], False
        self.counts = dict(fresh=0, stale=0, ambiguous=0, wrong=0)

    def arena(self, engine, w, air):
        if self.floor == "surveyed":
            check_fixture(w)
        w.seed = self.seed
        trial = self

        class Arena(engine):
            def _after(self, s0):
                super()._after(s0)
                if trial.loads is not None:
                    trial.loads.step(self.r, self.t, self.s["pos"][:2], self.ll.mode)
                if self.w.peds:
                    trial.substep_air = min(trial.substep_air, air(self))

        self.sim = Arena(w)
        if self.measure_loads:
            if not self.sim.physics:
                raise ValueError("loads require the full simulator")
            from play import Loads
            self.loads = Loads(self.sim.r)
        return self.sim

    def observe(self, sim, mission, air):
        nav = mission.nav
        if self.floor == "surveyed":
            apply_floor_profile(sim.ll, nav)
        # Truth below only scores decisions already made.
        self.speeds.append((sim.t, abs(sim.s["v"])))
        if not sim.w.peds:
            return
        if self.policy == "forward":
            goal = nav.goal
            active = goal is not None and goal["frame"] == "odom" and goal["h"] is not None
            if active:
                if not self.heading_active:
                    self.heading_windows.append([sim.t, sim.t])
                self.heading_windows[-1][1] = sim.t
            self.heading_active = active
        self.gaps.append(air(sim))
        xy = sim.plane_xy()
        self.d.append(float(np.linalg.norm(xy - sim.w.peds.dyn[0]["p"])))
        q = mission.person
        if not q or q["t"] != sim.t:
            return
        if not any(r[0] == q["id"] and r[8] == 0 for r in nav.people):
            self.counts["stale"] += 1
            return
        self.counts["fresh"] += 1
        angle = sim.s["yaw"] - nav.yaw
        c, s = math.cos(angle), math.sin(angle)
        x = xy + np.array([[c, -s], [s, c]]) @ (q["x"] - nav.pos[:2])
        close = [i for i, a in enumerate(sim.w.peds.dyn) if np.linalg.norm(x - a["p"]) < 0.5]
        if len(close) != 1:
            self.counts["ambiguous"] += 1
        elif close[0] != 0:
            self.counts["wrong"] += 1

    def report(self, name, full, passed):
        results = dict(case=name, seed=self.seed, floor=self.floor, policy=self.policy, passed=bool(passed),
                       engine="MuJoCo" if full else "KinSim", scans=len(self.speeds),
                       peak_m_s=max(v for _, v in self.speeds), contacts=len(self.sim.hits), falls=int(self.sim.falls))
        if self.loads is not None:
            results["loads"] = self.loads.result()
            results["mission_passed"] = results["passed"]
            results["passed"] &= not results["loads"]["beyond"]
        if self.d:
            if self.policy == "forward":
                results["heading_windows_s"] = self.heading_windows
            results.update(self.counts, air_m=min(self.gaps), substep_air_m=min(self.substep_air, min(self.gaps)),
                           mean_after_8s_m=float(np.mean(self.d[80:])) if self.d[80:] else None, final_m=self.d[-1])
        else:
            results.update(provisional_m_s=max((v for t, v in self.speeds if 7.5 < t < 11.9), default=None),
                           restored_m_s=max((v for t, v in self.speeds if t > 16.5), default=None))
        return results
