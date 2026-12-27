"""
Plays a mission of demo/world/missions.json in the quarter: the robot's own software on simulated sensors, people and cars, events, a recording and
the five scores.

    python mk3/autonomy/play.py no_stairs [--full] [--until 60] [--rec FILE] [--out FILE]
        # without --full: kinematic surrogate, to find mistakes of planning; energy and shocks mean something in full physics only

What the robot knows beforehand: the map of the quarter (quarterworld.prior) and the list of places. Not: loose things, stalls, fences, parked cars,
people, traffic, events. Steps with "stairs": false close every edge above 60 mm. Stairs are closed anyway while planner.Caps.stairs is off: the ramp.
Touches: every contact with a person or a thing counts once per second and thing, whoever is to blame ("by" says who moved).
"""
import argparse
from contextlib import contextmanager
import gzip
import json
import math
import os
import time
import zlib

import numpy as np

import fast
import paths
import quarterworld as Q
from mission import Mission
from perception import AXLE, Track
from planner import ARMS, BALL, Caps
from simworld import CAM_FINAL, DT, KinSim, Sim
from stack import LATENCY, Autonomy

PERSON = (0.24, 0.87)                                       # radius, half height
CAR = (0.90, 2.20, 0.66)
AWAY = -20.0                                                # parking place of what has not come on stage yet (z)


def person(name, path, v=1.1, start=0.0, loop=True):
    return dict(name=name, type="cylinder", size=PERSON, kind="person", path=[np.array(p, float) for p in path], v=v, wait=start, loop=loop)


class Actors:
    """People on foot, a car, a barrier: bodies that are moved, not pushed. People stop for the robot when it is right before them and walk round it
    after two seconds; the driver stops for whoever is on the crossing or waits at it.
    Since 23 Dec 05:10 UTC who looks keeps off what the robot really is, arms included: AXLE from the axle, ARM from an arm (from the middle of the person).
    One in ten does not look and knows, as all did before ("old walkers"), only the axle, whose 0.75 m end inside the reach of the arms. Who that is
    hangs on mission, seed and name alone (key)."""
    AXLE_OFF, ARM_OFF, PHONE = 0.75, 0.35, 10

    def __init__(self, specs, ground=None, key=None):
        self.specs, self.ground, self.on = specs, ground, set()
        self.key = key if key is not None else getattr(self, "key", "")
        self.body = 0.0, False
        self.phones = [a["name"] for a in specs if a["kind"] == "person" and a["name"] != "guide" and (zlib.crc32(f"{self.key} {a['name']}".encode()) % self.PHONE == 0 or "GYRA_OLD_WALKERS" in os.environ)]      # (the variable: to compare with old numbers only)
        self.dyn = []
        for a in specs:
            p = a["path"][0].copy()
            self.dyn.append(dict(p=p, v=np.zeros(2), z=a["size"][-1] if a["type"] != "sphere" else a["size"][0], attentive=True, i=1, here=a.get("wait") is not None, wait=a.get("wait") or 0.0, still=0.0))
            a["pos"] = (*p, self.dyn[-1]["z"] if self.dyn[-1]["here"] else AWAY)

    def find(self, name):
        return self.dyn[[a["name"] for a in self.specs].index(name)]

    def enter(self, name, **k):
        self.find(name).update(here=True, wait=0.0, **k)

    def leave(self, name):
        self.find(name)["here"] = False

    def step(self, dt, robot):
        out = []
        routes = getattr(self, "aisle_routes", None)
        if routes:
            # Both priority decisions see the beginning of the same time step.
            present = {a["name"]: o["p"].copy() for a, o in zip(self.specs, self.dyn) if o["here"]}
        for a, o in zip(self.specs, self.dyn):
            if o["here"]:
                if routes and a["name"] in routes:
                    self._aisle_step(routes[a["name"]], o, dt, robot, present)
                else:
                    {"person": self._walk, "car": self._drive, "ball": self._roll}.get(a["kind"], lambda *_: None)(a, o, dt, robot)
            z = AWAY if not o["here"] else o["z"] + (float(self.ground(*o["p"])) if self.ground else 0.0)
            out.append([*o["p"], z])
        return np.array(out)

    def _aisle_step(self, walker, o, dt, robot, present):
        """Only current scene observations. The same mocap geoms and contact checks remain active."""
        neighbour = "person4" if walker.name == "person2" else "person2"
        previous = walker.__dict__.copy()
        p = walker.step(dt, robot, present[neighbour])
        # A late arrival outside the scheduled priorities can still force
        # an emergency halt. Never move deeper into the robot or other actors.
        near = self._off(p, robot)
        if self._ball_obstructs(o["p"], p) or (near < 0 and near < self._off(o["p"], robot)) or any(
                math.dist(p, q) < min(.70, math.dist(o["p"], q))
                for name, q in present.items() if name != walker.name):
            walker.__dict__.update(previous)
            walker.speed = 0.
            self.aisle_halts[walker.name] += 1
            o["v"][:] = 0.
            return
        o["v"][:] = (p - o["p"]) / dt
        o["p"][:] = p
        o["wait"] = walker.pause

    def _ball_obstructs(self, p, q):
        """Aisle walkers stay on their route, even when a ball rolls onto it."""
        ball = getattr(self, "ground_ball", None)
        if ball is None or math.dist(q, ball) >= min(self.ball_off, math.dist(p, ball)):
            return False
        self.ball_event["holds"] += 1
        return True

    def _past_ball(self, o, u, robot, speed):
        """Choose the nearer walking tangent around a football now on the ground."""
        ball = getattr(self, "ground_ball", None)
        if ball is None:
            o.pop("ball_side", None)
            return u
        p = o["p"]
        d = math.dist(p, ball)
        if d > self.ball_off + .7 * speed or d == 0.:
            o.pop("ball_side", None)
            return u
        e = (ball - p) / d
        side = np.array([-e[1], e[0]])
        s = min(1., self.ball_off / d)
        c = math.sqrt(1. - s*s)
        mag = np.linalg.norm(u)
        if u @ e <= c * mag:
            return u
        # A tangent can swap sides on every 20 ms sample beside a queue.
        # Commit to the chosen side. If the desired transverse motion
        # reverses by more than 5% of walking speed, stop and reassess.
        chosen = o.get("ball_side")
        if chosen is not None and chosen * (u @ side) < -.05:
            o["wait"] = .30
            self.ball_event["holds"] += 1
            return np.zeros(2)
        first = -1. if u @ side < 0. else 1.
        for sign in ((chosen,) if chosen is not None else (first, -first)):
            w = c * e + sign * s * side
            # Keep the robot and other walkers clear while stepping aside.
            if any(self._off(p + ahead * w, robot) < min(0., self._off(p, robot))
                   for ahead in (.05, .15, .30)):
                continue
            if any(math.dist(p + .30 * w, other["p"]) < min(.70, math.dist(p, other["p"]))
                   for other in self.dyn if other is not o and other["here"]):
                continue
            self.ball_event["steers"] += 1
            o["ball_side"] = sign
            return w * min(1., mag)
        self.ball_event["holds"] += 1
        return np.zeros(2)

    def _occupied_corner(self, a, o, dt, r):
        """Guide only. A passing person may occupy an intermediate route point.

        Keep yielding to people. If the point itself stays unwalkable, aim
        toward the next one along a clear corridor. Never skip a destination.
        """
        i, way = o["i"], a["path"]
        if i+1 == len(way) or r > 2*PERSON[0]:
            o.pop("blocked_corner", None)
            return False
        for spec, other in zip(self.specs, self.dyn):
            if (other is o or not other["here"] or spec["kind"] != "person"
                    or math.dist(other["p"], way[i]) >= 2*PERSON[0]):
                continue
            who = (i, spec["name"])
            last, wait = o.get("blocked_corner", (None, 0.))
            wait = dt + (wait if last == who else 0.)
            o["blocked_corner"] = (who, wait)
            if wait >= 1. and self.guide_plan.corridor(o["p"], way[i+1]):
                self.guide_plan.passes.append(dict(other=spec["name"], at=way[i].tolist(),
                                                   after_s=round(wait, 3)))
                o.pop("blocked_corner")
                o["detour"] = i+1
                return True
            return False
        o.pop("blocked_corner", None)
        return False

    def _walk(self, a, o, dt, robot):
        if hasattr(self, "aisle_gate") and a["name"] == "person1":
            from lane_clearance import bookshop_queue
            if bookshop_queue(self, o, a, robot, dt):
                return
        steering = None
        if hasattr(self, "lane_plan") and a["name"].startswith("lane"):
            steering = self.lane_event
            if hasattr(self, "overtake"):
                from lane_clearance import wait_before_passing
                wait_before_passing(self, o, a, robot, dt)
        elif hasattr(self, "street_event") and a["name"].startswith("person"):
            steering = self.street_event
        if steering is not None:
            previous = o["v"].copy()
        o["v"][:] = 0
        if o["wait"] > 0:
            o["wait"] -= dt
            return
        d = a["path"][o["i"]] - o["p"]
        r = np.linalg.norm(d)
        guided = a["name"] == "guide" and hasattr(self, "guide_plan")
        # A waypoint may be skipped from 10 cm away only if the resulting
        # shortcut is clear, especially at a corner beside a chair.
        reached = r < .1
        if guided and reached and o["i"] + 1 < len(a["path"]):
            reached = self.guide_plan.segment(o["p"], a["path"][o["i"] + 1])
        if guided and not reached and hasattr(self.guide_plan, "passes"):
            reached = self._occupied_corner(a, o, dt, r)
        if reached:
            if o["i"] + 1 < len(a["path"]):
                o["i"] += 1
            elif a["loop"]:                                 # back the way they came
                a["path"] = a["path"][::-1]
                o["i"], o["wait"] = 1, 3.0
            return
        if r < 1.e-9:
            return
        u = d / r
        q = robot - o["p"]
        n = np.linalg.norm(q)
        if a["name"] == "guide":                            # looks round, and waits for the robot when it has fallen behind
            o["behind"] = n > (3.0 if o.get("behind") else 5.0)
            if o["behind"]:
                return
        if a["name"] not in self.phones:
            u = self._round(o, u, robot, dt)
            if u is None:
                return
        elif n < 1.35 and u @ q > 0.35 * n:                 # the robot is in the way
            o["still"] += dt
            if o["still"] < 2.0 or n < 0.75:
                return
            side = np.array([-u[1], u[0]])
            u = side * (-1.0 if side @ q > 0 else 1.0) * 0.9 + 0.3 * u
            u /= np.linalg.norm(u)
        else:
            o["still"] = max(o["still"] - 0.5 * dt, 0.0)
        for b in self.dyn:                                  # nor into each other
            e = b["p"] - o["p"]
            m = np.linalg.norm(e)
            if b is not o and b["here"] and 0 < m < 0.7 and u @ e > 0:
                u = u - 1.2 * e / m * (u @ e / m) + 0.4 * np.array([e[1], -e[0]]) / m
        u = self._past_ball(o, u, robot, a["v"])
        if steering is not None:
            from lane_clearance import steer
            u = steer(self, o, u, d / r, robot, street=a["name"].startswith("person"))
            # A side selected on one tick can be blocked on the next.
            # Stop and look again before reversing a moving stride.
            if previous @ (a["v"] * u) < -.1:
                o["wait"] = .30
                steering["holds"] += 1
                steering["reversals"] = steering.get("reversals", 0) + 1
                return
        if a["name"] not in self.phones:                    # nor, out of somebody's way, into the robot
            near = self._off(o["p"] + 0.05 * u, robot)
            if near < 0 and near < self._off(o["p"], robot):
                return
        v = u * a["v"]
        if guided:
            if o.get("detour") == o["i"]:
                u = u / max(1., np.linalg.norm(u))
                v = u * a["v"]
            if r < a["v"] * dt:
                v = u * (r / dt)
            # A cooperative guide eases off when walking away. Limit pace by
            # the remaining range divided by one stride's response time.
            # Only actor state is used. Turning back remains unrestricted.
            if getattr(self.guide_plan, "cooperative", False) and v @ q < 0.:
                speed = np.linalg.norm(v)
                cap = max(0., (3.32 - n) / .8)
                if speed > cap:
                    self.guide_plan.paced_seconds += dt
                    v *= cap / speed
                    if cap == 0.:
                        return
            # A cooperating guide looks back at corners. Wait until the
            # robot comes closer before leaving a body-wide clear corridor.
            if self._corner_hold(o, robot, n, v, dt):
                self.guide_plan.pauses += 1
                self.guide_plan.pause_seconds += dt
                return
            if not self.guide_plan.allow(o["p"], o["p"] + v * dt):
                return
        o["v"] = v
        o["p"] += o["v"] * dt

    def _corner_hold(self, o, robot, distance, velocity, dt):
        """A waiting guide can take another step if the robot also stops."""
        plan = self.guide_plan
        if (not getattr(plan, "cooperative", False)
                or distance <= getattr(plan, "corner_range", 2.6)
                or plan.segment(robot, o["p"] + velocity * dt)):
            o.pop("corner_stop", None)
            return False
        if distance > 2.6:
            o.pop("corner_stop", None)
            return True
        # A person's estimate of the gap and the robot's local estimate can
        # disagree by centimetres. Never force a long stand-off inside the
        # original waiting range. Observe only the motion of the axle.
        anchor, elapsed = o.get("corner_stop", (robot, 0.))
        if math.dist(anchor, robot) > .10:
            anchor, elapsed = robot, 0.
        elapsed += dt
        o["corner_stop"] = (anchor.copy(), elapsed)
        if elapsed < 2.:
            return True
        if elapsed - dt < 2. and hasattr(plan, "wait_event"):
            plan.wait_event["restarts"] += 1
        return False

    def _off(self, p, robot):
        """How much farther from the robot than they want to be somebody at p is."""
        yaw, arms = self.body
        d = float(np.linalg.norm(robot - p))
        return min(d - self.AXLE_OFF, fast.gap(robot[0], robot[1], math.cos(yaw), math.sin(yaw), p[0], p[1], 0.0, BALL, ARM if arms else ARM[:0])[0] - self.ARM_OFF)

    def _round(self, o, u, robot, dt):
        """The way of somebody who looks, or None: they stand. First they wait for two seconds, then they go round it on one side, until the way
        is free again."""
        q, here = robot - o["p"], self._off(o["p"], robot)
        see = lambda w, *S: min(self._off(o["p"] + k * w, robot) for k in S)                    # noqa: E731
        side = o.get("side", 0.0)
        if see(u, 0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4) > 0 or q @ u < 0 and see(u, 0.05, 0.1, 0.2, 0.4) > min(here, 0.0):      # free, or it lies behind them
            o["still"], o["side"] = max(o["still"] - 0.5 * dt, 0.0), 0.0
            return u
        if not side:
            if see(u, 0.05, 0.1, 0.2, 0.4, 0.6) > 0:
                return u
            o["still"] += dt
            if o["still"] < 2.0:
                return None
            side = o["side"] = 1.0 if u[0] * q[1] - u[1] * q[0] < 0 else -1.0                      # the robot on their right: past it on the left
        for sg in (side, -side):
            for deg in (0, 20, 40, 60, 80, 100, 120, 140):
                c, s = math.cos(math.radians(deg)), sg * math.sin(math.radians(deg))
                w = np.array([c * u[0] - s * u[1], s * u[0] + c * u[1]])
                f = see(w, 0.05, 0.1, 0.3)
                if f > 0 or f > here + 0.05:
                    o["side"] = sg
                    return w
        return None

    def _drive(self, a, o, dt, robot):
        """Along y at constant x to path[1], where it stays; stops 2 m before the crossing for the robot, never harder than 3 m/s^2."""
        y0, y1 = a["cross"]
        s = np.sign(a["path"][1][1] - a["path"][0][1])
        x, v = o["p"][0], abs(o["v"][1])
        line = (y1 + 2.0 + CAR[1]) if s < 0 else (y0 - 2.0 - CAR[1])
        gap = (line - o["p"][1]) * s
        busy = Q.L.X_OPP - 0.9 < robot[0] < Q.L.X_KERB + 1.6 and y0 - 1.0 < robot[1] < y1 + 1.0
        o["seen"] = o.get("seen", 0.0) + dt if busy else 0.0
        want = min(a["v"], math.sqrt(4.0 * max((a["path"][1][1] - o["p"][1]) * s - 0.01, 0.0)))
        if busy and gap > 0 and v * v / 6.0 < gap + 0.3:
            want = min(want, math.sqrt(max(5.0 * (gap - 0.1), 0.0)))
        v += float(np.clip(want - v, -3.0 * dt, 1.5 * dt))
        o["v"][:] = 0, s * v
        o["p"][1] += s * v * dt

    def _roll(self, a, o, dt, robot):
        v = np.linalg.norm(o["v"])
        if v < 0.05:
            o["v"][:] = 0
            return
        o["v"] *= max(1 - 0.35 * dt / v, 0.0)
        o["p"] += o["v"] * dt


class Stage:
    """Who is there, and what happens in which zone. Everything the data file names is done by a function here."""

    def __init__(self, mission, zones, full, key=""):
        self.m, self.full = mission, full
        self.zones = {z["id"]: z for z in zones}
        self.todo = [dict(e) for e in mission.get("on", [])]
        self.log, self.blocked = [], None
        P = [person(f"person{i}", q["path"], q["v"], 6.0 * q["start"]) for i, q in enumerate(Q.L.PEOPLE)]
        P += [person(f"lane{i}", [(x0, y), (x1, y)], v, i) for i, (x0, x1, y, v) in enumerate(((10.0, 16.0, 25.4, .8), (28.0, 15.0, 25.7, 1.0), (20.5, 29.0, 24.7, .7)))]
        P += [dict(name="car", type="box", size=CAR, kind="car", path=[np.array([-0.7, -46.0]), np.array([-0.7, -2.0])], v=6.0, cross=(-19.8, -16.2)),
              dict(name="barrier", type="box", size=(0.05, 1.5, 0.5), kind="thing", path=[np.array([14.9, 25.6])] * 2, v=0),
              dict(name="dogball", type="sphere", size=(0.08,), kind="ball", path=[np.array([48.5, 1.5])] * 2, v=0)]
        self.actors = Actors(P, key=key)

    def enable_actor_clearance(self, t=0.):
        """Opt into causal café traffic, including on an existing checkpoint."""
        sys_path_record()
        from world.actor_clearance import Walker
        actors = self.actors
        if hasattr(actors, "aisle_routes"):
            return actors.aisle_event
        specs = {a["name"]: a for a in actors.specs}
        routes = {}
        for i in (2, 3):
            name = f"person{i}"
            routes[name] = Walker.from_live(specs[name], actors.find(name), Q.L.PEOPLE[i]["path"])
        # Reposition only the future stopping line. A car already in the
        # scene keeps its previous destination, even if it is parked there.
        if not actors.find("car")["here"]:
            specs["car"]["path"][1][1] = -5.
        actors.aisle_routes = routes
        actors.aisle_halts = dict.fromkeys(routes, 0)
        actors.aisle_event = dict(event="actor clearance", t=round(float(t), 3),
                                  car_target_y=float(specs["car"]["path"][1][1]),
                                  walkers=list(routes), emergency_hold_steps=actors.aisle_halts)
        self.log.append(actors.aisle_event)
        return actors.aisle_event

    def step(self, sim, nav, t):
        p = sim.plane_xy()
        for e in list(self.todo):
            z = self.zones[e["zone"]]
            if z["x"][0] <= p[0] <= z["x"][1] and z["y"][0] <= p[1] <= z["y"][1]:
                if getattr(self, e["event"])(e, sim, nav, t):
                    self.todo.remove(e)
                    self.log.append(dict(t=round(t, 1), event=e["event"], zone=e["zone"], at=np.round(p, 1).tolist()))
        if self.blocked is not None:
            self.blocked(sim, nav, t)

    def car_passes(self, e, sim, nav, t):
        if p_near(sim, (4.6, -18.0), 4.0) or p_near(sim, (-5.3, -18.0), 4.0):
            o = self.actors.find("car")
            o["p"][:] = -0.7, -46.0                             # from the south up to the road works, where it waits: beside them it has no room
            self.actors.enter("car", v=np.array([0.0, 6.0]))
            return True

    def people_cross(self, e, sim, nav, t):                 # they are on their loops all the time (layout.PEOPLE)
        return True

    def _throw_obstruction(self, s, speed):
        """Check the lateral throw against pedestrian motion through its intended flight.

        A walker may move in any direction by at most vmax*(t+.02),
        including one full update of the 50 Hz actor clock. In the plane,
        |origin + t*velocity - walker|² minus the squared safety radius
        is quadratic. Check its minimum on the entire flight interval.
        """
        axis = np.array([math.cos(s["yaw"]), math.sin(s["yaw"])])
        left = np.array([-axis[1], axis[0]])
        origin = s["pos"][:2] + 4.*left
        velocity = s["v"]*axis - speed*left
        duration = 4./speed
        for spec, state in zip(self.actors.specs, self.actors.dyn, strict=True):
            if spec["kind"] != "person" or not state["here"]:
                continue
            r = origin - state["p"]
            vmax = max(spec["v"], math.hypot(*state["v"]))
            radius = self.actors.ball_off + vmax*.02
            a = velocity @ velocity - vmax*vmax
            b = r @ velocity - radius*vmax
            c = r @ r - radius*radius
            if (c <= 0. or (a*duration+2*b)*duration+c <= 0.
                    or (a > 0. and 0. < -b < duration*a and c*a <= b*b)):
                return spec["name"]
        return None

    def ball_hits(self, e, sim, nav, t):
        """A football comes flying at the robot: a free body in full physics only."""
        if not self.full:
            return True
        if sim.plane_xy()[0] < 10.5 or abs(sim.s["v"]) < 0.3:
            return False
        if hasattr(self, "throw_log"):
            who = self._throw_obstruction(sim.s, e["speed"])
            if who is not None:
                self.throw_log["delays"].append(dict(t=round(t, 3), pedestrian=who))
                return False
            from flight_clearance import obstruction
            obstacle = obstruction(sim, e["speed"], self.throw_log["geometry_margin_m"])
            if obstacle is not None:
                self.throw_log["delays"].append(dict(t=round(t, 3), **obstacle))
                return False
        return sim.throw("ball0", e["speed"])

    def door_swings(self, e, sim, nav, t):
        if not self.full:
            return True
        sim.push["door_leaf"] = (t + 1.5, -4.0)
        return True

    def dog_ball_rolls_by(self, e, sim, nav, t):
        p, yaw = sim.plane_xy(), sim.s["yaw"]
        if p[0] < 45.0:
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        o = self.actors.find("dogball")
        o["p"][:] = p + [3.0 * c - 3.0 * s, 3.0 * s + 3.0 * c]
        self.actors.enter("dogball", v=np.array([1.6 * s - 0.4 * c, -1.6 * c - 0.4 * s]))
        return True

    def way_blocked(self, e, sim, nav, t):
        """A barrier across the lane, taken away once the robot has turned to another way (or after 40 s)."""
        p = sim.plane_xy()
        if not 18.0 < p[0] < 21.6:
            return False
        self.actors.enter("barrier")

        def look(sim, nav, t, t0=t, x0=p[0]):
            if (sim.plane_xy()[0] > 22.5 and x0 < 22.0) or t - t0 > 40.0:
                self.actors.leave("barrier")
                self.blocked = None
                self.log.append(dict(t=round(t, 1), event="way free again", after=round(t - t0, 1)))
        self.blocked = look
        return True


ARM = np.array(ARMS)


def p_near(sim, q, r):
    return math.hypot(*(sim.plane_xy() - q)) < r


class Touching:
    """Contacts on a mission do not end it: they are counted, and what they were."""

    def start(self):
        self.touches, self.last_touch, self.push, self.clear = [], {}, {}, None

    def _contacts(self):
        d, s = self.r.d, self.s
        n = d.ncon
        found = {}
        if n:
            g = d.contact.geom[:n]
            k = self.kind[g]
            for i in np.flatnonzero(((k == 3).sum(1) == 1) & ((k == 1) | (k == 2)).any(1) & (d.contact.dist[:n] < 0)):
                og, rg = (int(g[i, 0]), int(g[i, 1])) if k[i, 1] == 3 else (int(g[i, 1]), int(g[i, 0]))
                found.setdefault(og, (rg, i))
        for og, (rg, i) in found.items():
            m = self.r.m
            name, p = m.geom(og).name, d.contact.pos[i]
            new = self.t - self.last_touch.get(name, -9.0) > 1.0
            self.last_touch[name] = self.t
            if new:
                u = p[:2] - s["pos"][:2]
                u = u / max(np.linalg.norm(u), 1e-6)
                toward = float(d.qvel[:2] @ u)
                self.touches.append(dict(t=round(self.t, 2), thing=name, part=m.geom(rg).name, kind="person" if self.kind[og] == 2 else "loose" if name in self.w.loose else "fixed",
                                         at=np.round(p, 2).tolist(), speed=round(float(np.hypot(*d.qvel[:2])), 2), turn=round(float(s["w"]), 2),
                                         by="robot" if toward > 0.05 or self.kind[og] == 1 or max(abs(s["v"]), 0.53 * abs(s["w"])) > 0.05 else "other"))
        return self._stop(bool(found))

    def _stop(self, hit):
        return False


FOLDED = "ball", "getup", "unfold", "fold", "weigh"


class Loads:
    """What the parts carry (N), each after a 15 Hz low-pass as the parts have been designed: tip along (in the arm's plane) and across, one main
    wheel on an edge (corner of a box, axle not yet behind it), body or arms on the ground. LIMIT: often, once."""
    LIMIT = dict(tip=(383.0, 515.0), side=(90.0, 90.0), edge=(600.0, 820.0))
    # Front and rear actuators have different allowable loads. The older
    # aggregate keys are kept for consumers of the mission score.
    SIDE = (80., 90.)
    TIP = (515., 383.)
    A = 1 - math.exp(-2 * math.pi * 15 * DT)

    def __init__(self, robot):
        r = robot
        name = [r.m.geom(g).name for g in range(r.m.ngeom)]
        self.of = np.array([-1 if r.part[g] < 0 else 0 if n in ("wheelL", "capL") else 1 if n in ("wheelR", "capR") else 2 if n in ("tipF", "tipFi")
                            else 3 if n in ("tipR", "tipRi") else 4 for g, n in enumerate(name)])
        self.y, self.top, self.n, self.on, self.when, self.body_s = np.zeros(7), np.zeros(7), dict(tip=0, side=0, edge=0), {}, {}, 0.0

    def step(self, r, t, where, mode):
        """y: front tip, rear tip, their sides, the main wheels on an edge, the body."""
        import mujoco
        d, f, F, E, body = r.d, np.zeros(6), np.zeros((4, 3)), np.zeros(2), 0.0
        if d.ncon:
            k = self.of[d.contact.geom]
            for i in np.flatnonzero((k.min(1) < 0) & (k.max(1) >= 0)):
                mujoco.mj_contactForce(r.m, d, i, f)
                w, B = int(k[i].max()), d.contact.frame[i].reshape(3, 3)
                if w == 4:
                    body += f[0]
                    continue
                F[w] += B.T @ f[:3] * (1.0 if k[i, 1] >= 0 else -1.0)
                o = int(d.contact.geom[i][int(k[i].argmin())])
                if w < 2 and not hasattr(r, "edge_loads") and r.m.geom_type[o] == mujoco.mjtGeom.mjGEOM_BOX and np.abs(d.geom_xmat[o].reshape(3, 3).T @ B[0]).max() < 0.999 \
                        and (d.xpos[r.bid["wheelL" if w == 0 else "wheelR"]][2] - d.contact.pos[i][2]) > 0:
                    E[w] += f[0]
        if hasattr(r, "edge_loads"):
            E = r.edge_loads()
        F = F @ d.xmat[r.bid["base"]].reshape(3, 3)
        x = np.array([math.hypot(F[2, 0], F[2, 2]), math.hypot(F[3, 0], F[3, 2]), abs(F[2, 1]), abs(F[3, 1]), *E, body])
        self.y += self.A * (x - self.y)
        self.body_s += DT * (body > 0 and mode not in FOLDED)
        if mode in FOLDED:                                          # as a ball it lies on its shell
            self.y[6] = 0.0
        self._peaks(t, where, mode)

    def _peaks(self, t, where, mode):
        for j, q in enumerate(("tip", "tip", "side", "side", "edge", "edge", "body")):
            if self.y[j] > self.top[j]:
                self.top[j] = self.y[j]
                at = dict(t=round(t, 2), at=np.round(where, 2).tolist(), mode=mode)
                self.when[("front", "rear", "sideF", "sideR", "edgeL", "edgeR", "body")[j]] = at
                if q in ("side", "edge") and self.top[j] >= self.top[j ^ 1]:
                    self.when[q] = at
            if q != "body":
                lim = self.SIDE[j-2] if q == "side" else self.LIMIT[q][0]
                was = self.on.get(j, False)
                self.on[j] = bool(self.y[j] > (0.8 if was else 1.0) * lim)
                self.n[q] += int(self.on[j] and not was)

    def result(self):
        t = self.top
        out = dict(front=t[0], rear=t[1], side=max(t[2:4]), edge=max(t[4:6]), body=t[6])
        out.update(sideF=t[2], sideR=t[3])
        why = []
        if any(t[:2] > self.TIP) or self.n["tip"] > 1:
            why.append("tip")
        if any(t[2:4] > self.SIDE) or self.n["side"]:
            why.append("side")
        if out["edge"] > self.LIMIT["edge"][1] or self.n["edge"] > 1:
            why.append("edge")
        return dict({k: round(float(v)) for k, v in out.items()}, over=self.n, body_s=round(self.body_s, 2), beyond=why + (["body"] if self.body_s > 0 else []), at=self.when)


class PlaySim(Touching, Sim):
    def _peds(self, dt):
        actors = self.w.peds
        if dt and hasattr(actors, "ball_geom"):
            p = self.w.to_plane(self.r.d.geom_xpos[actors.ball_geom])
            actors.ground_ball = p[:2].copy() if p[2] <= self.w.ground(*p[:2]) + .25 else None
        super()._peds(dt)

    def __init__(self, world, seed=0):
        super().__init__(world, seed)
        self.start()
        self.v0, self.shock, self.shocks = None, 0.0, []
        self.pay = self.r.m.body("payload").id
        self.cargo, self.loads = 0.0, Loads(self.r)
        self.tick = None

    def load(self, kg):
        """A parcel goes into the drawer, or out of it (while standing still)."""
        import mujoco
        m = self.r.m
        k = max(kg, 0.001) / max(m.body_mass[self.pay], 1e-9)
        m.body_mass[self.pay] *= k
        m.body_inertia[self.pay] *= k
        solref = m.geom_solref.copy()
        mujoco.mj_setConst(m, mujoco.MjData(m))             # (works on the data it is given: not on the run's)
        m.geom_solref[:] = solref
        self.cargo = kg
        self.v0 = None

    def throw(self, name, speed):
        """The football starts 4 m beside the robot, 0.3 m up, and flies to where the robot will be."""
        import mujoco
        m, d, s = self.r.m, self.r.d, self.s
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
        if j < 0:
            return True
        from flight_clearance import launch
        p, velocity, _ = launch(s, speed)
        q, v = m.jnt_qposadr[j], m.jnt_dofadr[j]
        d.qpos[q:q + 3], d.qpos[q + 3:q + 7] = p, [1, 0, 0, 0]
        d.qvel[v:v + 3] = velocity
        d.qvel[v + 3:v + 6] = 0
        return True

    def _after(self, s0):
        super()._after(s0)
        self.loads.step(self.r, self.t, self.s["pos"][:2], self.ll.mode)
        for b, (until, tau) in list(self.push.items()):
            self.r.d.qfrc_applied[self.r.m.jnt_dofadr[self.r.m.joint(b).id]] = tau if self.t < until else 0.0
            if self.t >= until:
                del self.push[b]
        if self.k % 5 == 0:                                 # mean acceleration of the parcel over 10 ms, gravity apart
            v = self.r.d.cvel[self.pay]
            c = self.r.d.xipos[self.pay] - self.r.d.subtree_com[self.r.m.body_rootid[self.pay]]
            v = v[3:] + np.cross(v[:3], c)
            if self.v0 is not None and self.cargo > 0:
                a = float(np.linalg.norm(v - self.v0)) / (5 * DT) / 9.81
                if a > self.shock:
                    self.shock = a
                    self.shocks.append(dict(t=round(self.t, 2), g=round(a, 2), at=np.round(self.s["pos"][:2], 2).tolist(), mode=self.ll.mode, v=round(self.s["v"], 2)))
            self.v0 = v.copy()
        if self.tick:
            self.tick()


class PlayKin(Touching, KinSim):
    def __init__(self, world, seed=0):
        super().__init__(world, seed)
        self.start()
        self.shock, self.shocks, self.cargo, self.tick = 0.0, [], 0.0, None

    def load(self, kg):
        self.cargo = kg

    def _after(self, s0):
        super()._after(s0)
        self.r.d.time = self.t
        if self.tick:
            self.tick()

    def _stop(self, hit):
        """The surrogate knows no forces: what it runs into stops it where it was."""
        d = self.r.d
        if hit and self.clear is not None:
            import mujoco
            d.qpos[:] = self.clear
            d.qvel[:] = 0
            self.v = self.om = self.a = 0.0
            mujoco.mj_forward(self.r.m, d)
            self.s = self.r.state()
        elif not hit:
            self.clear = d.qpos.copy()
        return False


class Play:
    TAKE = 3.0                                              # s for a person to put a parcel into the drawer, or to take it out

    def __init__(self, mid, full=False, seed=0, verbose=True, moved=None, leg=None, *, cooperative_guide=False):
        data = json.load(open(os.path.join(Q.DEMO, "world", "missions.json")))
        self.m = next(m for m in data["missions"] if m["id"] == mid)
        if cooperative_guide and (leg or self.m["kind"] != "follow"):
            raise ValueError("the cooperative guide requires a fresh follow mission")
        if leg:                                             # only from one place to others, to look into one thing
            self.m = dict(self.m, start=leg[0], steps=[dict(do="goto", place=q) for q in leg[1:]])
        q = json.load(open(os.path.join(Q.DEMO, "world", "quarter.json")))
        self.places, self.full, self.verbose = q["places"], full, verbose
        x, y, yaw = self.places[self.m["start"]]
        self.stage = Stage(self.m, q["zones"], full, key=f"{mid} {seed}")
        if self.m["kind"] == "follow":
            g = (x + 1.8 * math.cos(math.radians(yaw)), y + 1.8 * math.sin(math.radians(yaw)))
            if cooperative_guide:
                # Experimental actor-only placement. Keep the 1.8 m start
                # range, but start on the side of the first destination.
                goal = self.places[self.m["steps"][0]["place"]]
                u = np.asarray(goal[:2]) - [x, y]
                axis = np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw))])
                g = [x, y] + (1.8 if u @ axis >= 0. else -1.8) * axis
                self.stage.log.append(dict(event="guide at departure", t=0., xy=g.tolist()))
            self.stage.actors.specs.append(person("guide", [g, g], 0.9, 1e9, False))
            self.stage.actors.__init__(self.stage.actors.specs)
        self.w = Q.Quarter((x, y), math.radians(yaw), full, self.stage.actors, seed, moved=moved)
        self.stage.actors.ground = self.w.ground
        self.sim = (PlaySim if full else PlayKin)(self.w, seed)
        self.nav = Autonomy(prior=self.w.prior, odometry=self.sim.odo, seed=seed)
        self.mis = Mission(self.nav, home=self.places["home"][:2])
        self.scan, self.shown, self.with_ = np.zeros((0, 3)), -1, [0.0] * 5
        self.steps, self.i, self.phase, self.t0 = self.m["steps"], -1, None, 0.0
        self.cargo, self.done, self.failed, self.help = {}, [], [], 0
        self.track, self.text, self.loop = [], None, None
        if cooperative_guide:
            self.cooperative_guide = True
            self.enable_guide_clearance()

    # ---------------------------------------------------------------- the steps of the file
    def _begin(self):
        """Orders for the next step."""
        self.i += 1
        if self.i >= len(self.steps):
            return
        o, t = self.steps[self.i], self.sim.t
        self.phase, self.t0, self.p0 = "going", t, self.sim.path_len
        self.nav.max_step = 0.06 if o.get("stairs") is False or any(c.get("careful") for c in self.cargo.values()) else None
        x, y, h = self.places[o["place"]]
        if o["do"] == "follow":
            continuing = (getattr(self, "continuous_follow", False)
                          and self.i > 0 and self.done[-1]["ok"]
                          and self.steps[self.i - 1]["do"] == "follow"
                          and self.mis.task is not None and self.mis.task["kind"] == "follow")
            blocked = self._guide((x, y))
            if blocked:
                if continuing:
                    self.mis.cancel()
                    self.mis.results.clear()
                self.stage.log.append(dict(event="guide route blocked", t=round(t, 3), step=self.i, why=blocked))
                return self._end(False, blocked)
            if not continuing:
                self.mis.follow(near=None)
        elif p_near(self.sim, (x, y), 0.4) and o["do"] in ("take", "give", "wait"):
            self.phase, self.t1 = "there", t
        else:
            self.mis.go_to((x, y), heading=math.radians(h) if o["do"] in ("dock", "look") else None)

    def enable_split_guard(self):
        """Veto matching a neighbouring missed pedestrian to a split return."""
        if not self.nav.guard_split_clusters:
            self.nav.guard_split_clusters = True
            if self.nav.tracker is not None:
                self.nav.tracker.guard_split_clusters = True
            self.stage.log.append(dict(event="split guard enabled", t=round(float(self.sim.t), 3)))

    def enable_merge_guard(self):
        """Keep both recent tracks when one centroid is shared."""
        if not self.nav.guard_merged_clusters:
            self.nav.guard_merged_clusters = True
            if self.nav.tracker is not None:
                self.nav.tracker.guard_merged_clusters = True
            self.stage.log.append(dict(event="merge guard enabled", t=round(float(self.sim.t), 3)))

    def enable_turn_landing(self):
        """Shape normal landing speed using the measured lateral skate speed."""
        if not self.full or not hasattr(self.sim.ll.wbc.p, "turn_landing"):
            raise ValueError("a compatible WBC and full physics are required")
        p = self.sim.ll.wbc.p
        if not p.turn_landing:
            p.turn_landing = True
            self.stage.log.append(dict(event="turn landing", t=round(float(self.sim.t), 3)))

    def set_landing_slide(self, speed):
        """Experimental lateral speed target in m/s, full WBC only."""
        if not self.full or not math.isfinite(speed) or not 0. < speed <= 1.:
            raise ValueError("use full physics and a landing slide target in (0, 1] m/s")
        if not hasattr(self.sim.ll.wbc.p, "landing_slide"):
            raise ValueError("selected controller lacks landing slide support")
        self.sim.ll.wbc.p.landing_slide = speed
        self.stage.log.append(dict(event="landing slide target", t=round(float(self.sim.t), 3), m_s=speed))

    def enable_reverse_support(self):
        """Check a descending long-span return before retracting the rear tip."""
        if not self.full:
            raise ValueError("reverse support requires full physics")
        foot = self.sim.ll.foot
        if getattr(foot, "descent_guard", None) is None:
            foot.descent_guard = dict(event="reverse support", t=round(float(self.sim.t), 3),
                                      checks=0, veto_samples=0)
            self.stage.log.append(foot.descent_guard)

    def enable_drop_inspection(self):
        """Enable the experimental bounded viewpoint request on this run only."""
        if not getattr(self.nav, "inspect_drops", False):
            self.nav.inspect_drops = True
            self.stage.log.append(dict(event="drop inspection enabled", t=round(float(self.sim.t), 3)))

    def enable_ball_clearance(self):
        """Stage a pedestrian response, with no ball observation passed to autonomy."""
        if not self.full or not any(e["event"] == "ball_hits" for e in self.m.get("on", [])):
            raise ValueError("ground ball clearance requires a full football scenario")
        actors = self.stage.actors
        if not hasattr(actors, "ball_geom"):
            ball = self.sim.r.m.geom("ball0_0")
            actors.ball_geom = ball.id
            actors.ball_off = float(PERSON[0] + ball.size[0] + .10)
            actors.ball_event = dict(event="ground ball clearance", t=round(float(self.sim.t), 3),
                                     margin_m=.10, holds=0, steers=0)
            self.stage.log.append(actors.ball_event)

    def enable_throw_wait(self):
        """Only the human thrower waits. No state is reported to autonomy."""
        self.enable_ball_clearance()
        if not hasattr(self.stage, "throw_log"):
            self.stage.throw_log = dict(event="flight clearance", t=round(float(self.sim.t), 3),
                                        margin_m=.10, geometry_margin_m=.02, delays=[])
            self.stage.log.append(self.stage.throw_log)

    def enable_recovery_sweep(self):
        """Add a local range-return veto to prolonged rim recovery."""
        if not self.nav.inspect_recovery_sweep:
            self.nav.inspect_recovery_sweep = True
            self.stage.log.append(dict(event="recovery sweep enabled", t=round(float(self.sim.t), 3)))

    def enable_follow_policy(self, policy):
        """Experiment on a fresh campus run. Actors and scoring are unchanged."""
        from follow_association import MeasuredFollow, RegisteredFollow
        from follow_visibility import VisibleFollow
        from follow_confirmation import ConfirmedFollow
        policies = dict(measured=MeasuredFollow, registered=RegisteredFollow, visible=VisibleFollow, confirmed=ConfirmedFollow)
        if policy not in policies:
            raise ValueError(f"unknown follow policy {policy!r}")
        if (self.m["kind"] != "follow" or self.i != -1 or self.mis.task is not None
                or self.mis.tasks or any(o["do"] != "follow" for o in self.steps)):
            raise ValueError("follow policy requires a fresh follow mission")
        self.mis = policies[policy](self.nav, home=self.mis.home)
        self.stage.log.append(dict(event="follow policy", policy=policy, t=0.))

    def enable_continuous_follow(self):
        """One guide, one follow order across consecutive successful waypoints."""
        if self.m["kind"] != "follow" or self.i != -1:
            raise ValueError("continuous follow requires a fresh follow mission")
        self.continuous_follow = True
        self.stage.log.append(dict(event="continuous follow", t=0.))

    def enable_guide_clearance(self):
        """Use a separate furniture map to stage the guide from the start."""
        if self.m["kind"] != "follow" or self.i != -1:
            raise ValueError("guide clearance requires a fresh follow mission")
        from guide_clearance import GuidePlan
        plan = self.stage.actors.guide_plan = GuidePlan(self.w, PERSON[0])
        event = dict(event="guide clearance", t=0.)
        if getattr(self, "cooperative_guide", False):
            plan.cooperative = True
            plan.pauses = 0
            plan.paced_seconds = plan.pause_seconds = 0.
            event["cooperative"] = True
        self.stage.log.append(event)

    def enable_guide_pass(self):
        """Allow the staged cooperative guide to pass an occupied corner."""
        if self.i != -1 or not getattr(self, "cooperative_guide", False):
            raise ValueError("guide passing requires a fresh cooperative guide")
        plan = self.stage.actors.guide_plan
        plan.survey(self.w, full_height=True)
        plan.passes = []
        self.stage.log.append(dict(event="guide passing", t=0., full_height=True))

    def enable_lane_clearance(self):
        """Check the three marked market walks against the staged furniture map."""
        from guide_clearance import GuidePlan
        actors = self.stage.actors
        if self.i != -1 or hasattr(actors, "lane_plan"):
            raise ValueError("lane clearance requires a fresh trial")
        if hasattr(actors, "guide_plan") and hasattr(actors.guide_plan, "passes"):
            actors.lane_plan = actors.guide_plan
        else:
            actors.lane_plan = GuidePlan(self.w, PERSON[0], full_height=True)
        actors.lane_event = dict(event="lane clearance", t=0., steers=0, holds=0)
        self.stage.log.append(actors.lane_event)

    def enable_guide_wait(self):
        """Ask the guide to wait at blind corners for the usual following band."""
        from mission import KEEP
        if self.i != -1 or not getattr(self, "cooperative_guide", False):
            raise ValueError("guide waiting requires a fresh cooperative guide")
        plan = self.stage.actors.guide_plan
        plan.corner_range = KEEP + .35
        plan.wait_event = dict(event="guide corner wait", t=0., range_m=plan.corner_range,
                               stop_radius_m=.10, wait_s=2., restarts=0)
        self.stage.log.append(plan.wait_event)

    def enable_street_clearance(self):
        """Use the same furniture survey for walkers leaving the public footpath."""
        actors = self.stage.actors
        if self.i != -1 or not hasattr(actors, "lane_plan") or hasattr(actors, "street_event"):
            raise ValueError("use street clearance with a fresh lane clearance survey")
        actors.street_event = dict(event="street clearance", t=0., steers=0, holds=0)
        self.stage.log.append(actors.street_event)

    def enable_aisle_priority(self):
        """Staged bookshop walk. Only the original approach and turning point."""
        actors = self.stage.actors
        if (self.i != -1 or not getattr(self, "cooperative_guide", False)
                or not hasattr(actors, "street_event") or hasattr(actors, "aisle_gate")):
            raise ValueError("use aisle priority with fresh cooperative guide and street clearance")
        path = next(a["path"] for a in actors.specs if a["name"] == "person1")
        if not np.array_equal(path[:2], [[6.9, 8.1], [6.9, 1.]]):
            raise ValueError("bookshop path changed")
        actors.aisle_gate = dict(event="bookshop priority", t=0., reservations=0, holds=0)
        self.stage.log.append(actors.aisle_gate)

    def _guide(self, goal):
        """A person walks ahead to the place, on the ways that are open to the robot too, and waits when the robot falls behind."""
        A = self.stage.actors
        k = [a["name"] for a in A.specs].index("guide")
        o, a = A.dyn[k], A.specs[k]
        p = self.sim.plane_xy()
        if self.i == 0 and getattr(self, "cooperative_guide", False):
            if not A.guide_plan.segment(p, o["p"]):
                return "blocked start"
        elif not o["here"] or self.i == 0:
            o["p"][:] = p + 1.8 * np.array([math.cos(self.sim.s["yaw"]), math.sin(self.sim.s["yaw"])])
        if hasattr(A, "guide_plan"):
            from guide_clearance import BlockedGuide
            try:
                way = A.guide_plan.route(o["p"], goal, p)
            except BlockedGuide as exc:
                return str(exc)
        else:
            way = self.way(o["p"], goal)
        a["path"], o["i"] = [o["p"].copy(), *way], 1
        o.pop("blocked_corner", None)
        o.pop("detour", None)
        o.update(here=True, wait=2.0)

    def way(self, a, b):
        """Corner points of the shortest way on the robot's map."""
        from planner import Atlas
        G = Atlas(self.w.prior)
        G.field(b, 0.0)
        g, c, out = G.G, self.w.prior["cell"], []
        i, j, _ = [int(q[0]) for q in G.cells(np.array([a[0]]), np.array([a[1]]))]
        s = g[max(i - 5, 0):i + 6, max(j - 5, 0):j + 6]
        di, dj = np.unravel_index(np.argmin(np.where(np.isfinite(s), s, np.inf)), s.shape)
        i, j = max(i - 5, 0) + int(di), max(j - 5, 0) + int(dj)
        while g[i, j] > 0 and len(out) < 5000:
            s = g[i - 1:i + 2, j - 1:j + 2]
            di, dj = np.unravel_index(np.argmin(s), s.shape)
            if di == 1 and dj == 1:
                break
            i, j = i + int(di) - 1, j + int(dj) - 1
            out.append((G.p["origin"][0] + (j + 0.5) * c, G.p["origin"][1] + (i + 0.5) * c))
        return [np.array(q) for q in out[8::8] + out[-1:]]

    def length(self):
        """Shortest way through all places (m)."""
        at, s = self.places[self.m["start"]][:2], 0.0
        for o in self.steps:
            to = self.places[o["place"]][:2]
            if math.dist(at, to) > 0.5:
                w = [np.array(at), *self.way(at, to)]
                s += sum(float(np.linalg.norm(b - a)) for a, b in zip(w, w[1:]))
            at = to
        return s

    def _seen(self):
        """What the robot has in mind, for the film, in the world's frame: its way (whenever it has a new one), the LiDAR's points (every scan) and
        its height map (twice a second). Taken from the running stack as it is."""
        nav, out = self.nav, {}
        if nav.p2m is None or nav.k == self.shown:
            return out
        self.shown, (c, s, x, y) = nav.k, nav.p2m
        dz = float(self.sim.s["pos"][2] - nav.pos[2])
        to = lambda p, z: np.stack([c * p[:, 0] - s * p[:, 1] + x, s * p[:, 0] + c * p[:, 1] + y, z + dz], 1)  # noqa: E731
        m = nav.map
        if nav.goal is not None and nav.field.V is not None:
            q = np.array([k[:2] for k in nav.field.path(nav.pos[0], nav.pos[1], nav.yaw, 80)]).reshape(-1, 2)
            z = m.h[tuple(m.idx(q[:, 0], q[:, 1]))]
            out["path"] = to(q, np.where(np.isfinite(z), z, nav.pos[2] - AXLE))
        L = self.scan @ m.R.T + nav.pos
        out["points"] = to(L, L[:, 2])[np.hypot(*(L - nav.pos)[:, :2].T) < 12.0]
        if nav.k % 5 == 0:                                          # its cells laid out along the axes of the world
            d, r = 0.10, 6.0
            gx = np.floor((self.sim.plane_xy() - r) / d) * d
            a = np.arange(int(2 * r / d)) * d + d / 2
            X, Y = np.meshgrid(gx[0] + a - x, gx[1] + a - y)
            z = m.h[tuple(m.idx(c * X + s * Y, -s * X + c * Y))] + dz
            out["grid"] = dict(x0=gx[0], y0=gx[1], d=d, z=z)
        return out

    def _judge_follow(self, dt):
        """Is it the right person? right: the place it follows is less than 0.7 m from the guide; wrong: less than 0.7 m from somebody else; lost:
        nobody, or not seen for a second. From 4 s after the start of the step."""
        o, q, t = self.steps[min(self.i, len(self.steps) - 1)], self.mis.person, self.sim.t
        if o["do"] != "follow" or self.phase != "going" or t - self.t0 < 4.0 or self.nav.p2m is None:
            self.with_[4] = 0.0
            return
        w = self.with_
        w[0] += dt
        wrong = False
        if q is None or t - q["t"] > 1.0:
            w[2] += dt
        else:
            c, s, x, y = self.nav.p2m
            at = c * q["x"][0] - s * q["x"][1] + x, s * q["x"][0] + c * q["x"][1] + y
            near = {a["name"]: math.dist(at, b["p"]) for a, b in zip(self.stage.actors.specs, self.stage.actors.dyn) if b["here"]}
            if near.pop("guide", 9.0) < 0.7:
                w[1] += dt
            else:
                wrong = min(near.values(), default=9.0) < 0.7
        w[4] = w[4] + dt if wrong else 0.0
        w[3] = max(w[3], w[4])

    def _advance(self):
        """Looks whether the present step is finished."""
        o, t, sim = self.steps[self.i], self.sim.t, self.sim
        if self.nav.state == "fallen":
            self.mis.results.clear()
            return self._end(False, "fallen: somebody has to stand it up")
        if self.phase == "going":
            if o["do"] == "follow":
                g = self.stage.actors.find("guide")
                if math.dist(g["p"], self.places[o["place"]][:2]) < 0.6 and math.dist(g["p"], sim.plane_xy()) < 2.6:
                    # A waypoint in the same order does not identify a new
                    # person. Leave the tracker, observation age and safety
                    # state untouched. The usual score still applies per leg.
                    if not (getattr(self, "continuous_follow", False)
                            and self.i + 1 < len(self.steps)
                            and self.steps[self.i + 1]["do"] == "follow"):
                        self.mis.cancel()
                    self.mis.results.clear()
                    return self._end(True)
            r = self.mis.results
            if not r:
                return
            r = r.pop()
            if r["result"] != "done":
                return self._end(False, r["why"])
            self.phase, self.t1 = "there", t
        need = dict(take=self.TAKE, give=self.TAKE).get(o["do"], o.get("seconds", 0.0))
        if t - self.t1 < need:
            return
        if o["do"] == "take":
            self.cargo[o["item"]] = dict(kg=o["kg"], careful=o.get("stairs") is False)
        elif o["do"] == "give":
            self.cargo.pop(o["item"], None)
        if o["do"] in ("take", "give"):
            sim.load(sum(c["kg"] for c in self.cargo.values()))
            self.nav.carry(bool(self.cargo) and "limit_g" in self.m)
        self._end(True)

    def _end(self, ok, why=""):
        o = self.steps[self.i]
        x, y, h = self.places[o["place"]]
        e = dict(step=self.i, do=o["do"], place=o["place"], ok=ok, t=round(self.sim.t, 1), took=round(self.sim.t - self.t0, 1), path=round(self.sim.path_len - self.p0, 1),
                 off=round(math.dist(self.sim.plane_xy(), (x, y)), 2), why=why)
        if o["do"] == "dock":
            e["heading_off"] = round(math.degrees(math.remainder(self.sim.s["yaw"] - math.radians(h), 2 * math.pi)), 1)
        self.done.append(e)
        self.say(f"--- step {self.i + 1}/{len(self.steps)} {o['do']} {o['place']}: {'done' if ok else 'FAILED: ' + why}  ({e['took']} s, {e['path']} m, {e['off']} m off)")
        self.help += not ok
        if self.nav.state == "fallen":                              # the end of the mission: what is left has not been done either
            self.done += [dict(e, step=k, do=o["do"], place=o["place"], took=0.0, path=0.0) for k, o in enumerate(self.steps) if k > self.i]
            self.i = len(self.steps)
            return
        if not ok and o["do"] == "follow" and getattr(self, "continuous_follow", False):
            # One order authorizes one initial selection. Starting a new
            # order here would let the nearest passer-by replace the guide.
            if self.mis.task is not None or self.mis.tasks:
                self.mis.cancel()
            self.stage.log.append(dict(event="continuous follow stopped", t=e["t"], why=why,
                                       unattempted=len(self.steps)-len(self.done)))
            self.i = len(self.steps)
            return
        self._begin()

    def say(self, text):
        if self.verbose:
            print(f"  {self.sim.t:6.1f}  {self.sim.plane_xy().round(1)}  {text}", flush=True)

    # ---------------------------------------------------------------- run
    def _judge_hands(self):
        """People and cars do not push loose things (quarterworld.hands_off); where they run into one all the same, their way is wrong."""
        import mujoco
        m, d = self.sim.r.m, self.sim.r.d
        if not hasattr(self, "overlaps"):
            solid, b = (m.geom_contype | m.geom_conaffinity) > 0, m.geom_bodyid
            self.overlaps = {}
            self._hands = np.flatnonzero(solid & (m.body_mocapid[b] >= 0)), np.flatnonzero(solid & (m.body_treeid[b] >= 0) & (m.body_rootid[b] != m.body_rootid[self.sim.r.bid["base"]]))
        H, L = self._hands
        if len(L) == 0:
            return
        near = np.linalg.norm(d.geom_xpos[H][:, None] - d.geom_xpos[L][None], axis=2) < m.geom_rbound[H][:, None] + m.geom_rbound[L][None]
        for i, j in zip(*np.nonzero(near)):
            e = mujoco.mj_geomDistance(m, d, int(H[i]), int(L[j]), 0.0, None)
            if e < -0.002:
                k = tuple(m.body(int(m.geom_bodyid[q])).name for q in (H[i], L[j]))
                if k not in self.overlaps:
                    self.say(f"FAULT OF A WAY: {k[0]} runs into {k[1]}")
                self.overlaps[k] = max(self.overlaps.get(k, 0), round(-1000 * e))

    @contextmanager
    def _without_recorder(self):
        # Both callbacks hold the recorder, including every frame and LiDAR scan.
        # Restore the live take even if saving a checkpoint fails.
        sim = self.sim
        tick, sim.tick = sim.tick, None
        sample = getattr(sim.r, "sample_contacts", None)
        if sample is not None:
            sim.r.sample_contacts = None
        try:
            yield
        finally:
            sim.tick = tick
            if hasattr(sim.r, "sample_contacts"):
                sim.r.sample_contacts = sample

    def keep(self, path):
        """The whole state in a file: physics, controller, map, plan, people, random numbers. Play.load(path).run() goes on from there."""
        import cloudpickle
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with self._without_recorder(), gzip.open(path, "wb", 1) as f:
            cloudpickle.dump((self, Track.n_id), f)

    @staticmethod
    def load(path):
        import cloudpickle
        import sys
        # A fresh process has not loaded the alternate traffic yet. Old
        # checkpoints refer to actor_clearance, newer ones to world.actor_clearance.
        # Keep Mk2 terrain ahead of the unrelated Blender terrain module.
        old = sys.path[:]
        try:
            sys.path.extend((Q.DEMO, os.path.join(Q.DEMO, "world")))
            with gzip.open(path, "rb") as f:
                P, Track.n_id = cloudpickle.load(f)
        finally:
            sys.path[:] = old
        # Older checkpoints detached only tick. A resumed take samples from
        # its own origin, with a new Recorder and fresh load filters.
        if hasattr(P.sim.r, "sample_contacts"):
            P.sim.r.sample_contacts = None
        wake_lists(P.sim.r.m, P.sim.r.d)
        return P

    def run(self, until=1e9, rec=None, keep=None, every=10.0):
        """keep: folder for a state every so many seconds."""
        if rec and self.full:
            if not (hasattr(self.sim.r, "sample_contacts") and hasattr(self.sim.r, "refined_samples")):
                raise ValueError("this checkpoint cannot sample refined contacts, restart the full mission")
            with self._without_recorder():
                return self._run(until, rec, keep, every)
        # A caller such as campus_take can own the callbacks and audit its
        # own full recording. Only instrument unobserved physics here.
        sim = self.sim
        if (self.full and sim.tick is None and hasattr(sim.r, "refined_samples")
                and getattr(sim.r, "sample_contacts", False) is None):
            import contact_log
            with self._without_recorder():
                log = contact_log.PulseLog(sim)
                sim.r.sample_contacts, sim.tick = log.capture, log.tick
                result = self._run(until, rec, keep, every)
                contact_log.attach(result, sim, log)
                return result
        return self._run(until, rec, keep, every)

    def _run(self, until, rec, keep, every):
        sim, nav, mis = self.sim, self.nav, self.mis
        wall = time.time()
        if rec and self.full:
            sys_path_record()
            import record
            R = record.Recorder(sim.r, self.w.G, info=dict(mission=self.m["id"]))
            import contact_log
            contact_log.observe_legacy(sim, R)
            sim.tick = lambda: R.tick(mast=sim.mast, say=self.text, people=[(*o["p"], float(self.w.ground(*o["p"])), math.atan2(o["v"][1], o["v"][0]), float(np.hypot(*o["v"]))) if o["here"] else (0, 0, AWAY, 0, 0)
                                                             for o in self.stage.actors.dyn], s=sim.s, **(self._seen() if sim.r.d.time + 1e-9 >= R.next else {}))
        if self.loop is None:
            self.loop = dict(v=0.0, w=0.0, hold=True, request=None), 0.0, sim.plane_xy()
            self._begin()
        cmd, stand, where = self.loop
        due = sim.t + every
        while self.i < len(self.steps) and sim.t < until:
            if keep and sim.t >= due:
                due, self.loop = due + every, (cmd, stand, where)
                self.keep(os.path.join(keep, f"{self.m['id']}_{sim.t:04.0f}.state"))
            p = sim.sense()
            self.stage.step(sim, nav, sim.t)
            new = mis.step(p)
            sim.let(nav, new)
            self.scan = p["lidar"]
            self._judge_follow(0.1)
            self._judge_hands()
            self._advance()
            text = mis.explain()["text"]
            if text != self.text:
                self.text = text
                self.say(text)
            if len(self.track) < 5 * sim.t:
                self.track.append([round(sim.t, 1), *sim.plane_xy().round(2).tolist(), round(sim.s["yaw"], 2), round(sim.s["v"], 2)])
            for c, T in ((cmd, LATENCY), (new, 0.1 - LATENCY)):
                sim.advance(c["v"], c["w"], T, hold=c["hold"], request=c["request"])
            cmd = new
            sim.judge_ramp()
            if math.dist(where, sim.plane_xy()) > 0.5:
                stand, where = sim.t, sim.plane_xy()
            if sim.t - stand > 90.0 and self.i < len(self.steps):        # nobody watches this for longer than that
                stand = sim.t
                self.mis.cancel()
                self.mis.results.clear()
                self._end(False, f"no progress for 90 s: {self.text}")
        self.loop = cmd, stand, where
        if rec:
            if self.full:
                R.save(rec)
            else:
                json.dump(dict(mission=self.m["id"], physics="kinematic", hz=5, track=self.track), open(rec, "w"))
        result = self.result(time.time() - wall)
        if rec and self.full:
            check_recorded_loads(result, R.out)
            import contact_log
            contact_log.attach(result, sim, R)
        return result

    def result(self, wall=0.0):
        sim = self.sim
        way = self.length()
        km = max(sim.path_len, 1e-3) / 1000
        ok = self.i >= len(self.steps) and all(e["ok"] for e in self.done)
        loads = sim.loads.result() if self.full else None           # passed: everything done, and no part has carried more than it can
        if hasattr(self.stage.actors, "guide_plan"):
            for event in self.stage.log:
                if event["event"] == "guide passing":
                    event["passes"] = self.stage.actors.guide_plan.passes
                if event["event"] == "guide clearance":
                    event["holds"] = self.stage.actors.guide_plan.holds
                    if event.get("cooperative"):
                        plan = self.stage.actors.guide_plan
                        event.update(pause_ticks=plan.pauses, pause_seconds=round(plan.pause_seconds, 3),
                                     paced_seconds=round(plan.paced_seconds, 3), spacing_limit_m=3.32)
        return dict(mission=self.m["id"], physics="full" if self.full else "kinematic", camera="final" if CAM_FINAL else "provisional", finished=ok,
                    passed=ok and not loads["beyond"] and not sim.falls if self.full else None, loads=loads, kerb_mm=Caps.kerb_mm,
                    score=dict(time=round(sim.t / max(way, 1.0), 2), energy=round((sim.r.energy / 3600 + 25.0 * sim.t / 3600) / km, 1) if self.full else None, touches=len(sim.touches),
                               cargo=round(sim.shock, 2) if self.full else None, help=self.help),
                    seconds=round(sim.t, 1), shortest_way=round(way, 1), driven=round(sim.path_len, 1), v_max=round(sim.vmax, 2), falls=sim.falls, leans=sim.leans, lean_max=round(math.degrees(sim.max_tilt), 1),
                    ways_mm={" / ".join(k): v for k, v in getattr(self, "overlaps", {}).items()}, pen_mm=(1000 * sim.pen).round(1).tolist(), ramp={k: round(float(v), 1) for k, v in sim.ramp.items()},
                    people=dict(robot_moved=sum(q["kind"] == "person" and q["by"] == "robot" for q in sim.touches),        # allowed: 0
                                walked_into_it=sum(q["kind"] == "person" and q["by"] == "other" for q in sim.touches),     # shown beside it
                                phones=self.stage.actors.phones, walkers="old" if "GYRA_OLD_WALKERS" in os.environ else "look, 1 in 10 not (since 23 Dec 05:10)"),
                    follow=dict(zip(("right", "lost", "longest_wrong_s"), (round(self.with_[1] / self.with_[0], 3), round(self.with_[2] / self.with_[0], 3), round(self.with_[3], 1)))) if self.with_[0] else None, loose_mm=round(1000 * getattr(sim.r, "deepest", 0.0), 2), steps=self.done, touches=sim.touches, shocks=sim.shocks[-5:], events=self.stage.log,
                    edge_at_speed=[h for h in sim.hits], ms={k: [round(float(np.mean(v)), 1), round(float(np.percentile(v, 95)), 1)] for k, v in self.nav.ms.items()},
                    log=self.nav.log, wall=round(wall, 1))


def wake_lists(m, d):
    """MuJoCo's copy of its data takes along which things sleep, but not the lists it makes from that: it takes all for awake, and stops at the first
    contact between two that sleep. Bodies moved by hand (people, cars) are always awake."""
    if not hasattr(d, "tree_asleep") or not (d.tree_asleep >= 0).any():
        return
    tree, up = m.body_treeid, d.tree_asleep < 0
    b = np.where(m.body_mocapid >= 0, 1, np.where(tree < 0, -1, up[np.maximum(tree, 0)]))
    d.tree_awake[:], d.body_awake[:], d.ntree_awake = up, b, int(up.sum())
    for name, n, q in (("body_awake_ind", "nbody_awake", np.flatnonzero(b)), ("parent_awake_ind", "nparent_awake", np.flatnonzero(b[m.body_parentid])),
                       ("dof_awake_ind", "nv_awake", np.flatnonzero(up[m.dof_treeid]))):
        q = q[q > 0] if n == "nparent_awake" else q
        getattr(d, name)[:len(q)] = q
        setattr(d, n, len(q))


def check_recorded_loads(score, recording):
    """The recorded interval has refined substeps missing from the mission log.

    A resumed window can veto the score. It cannot certify the earlier
    trajectory or undo a failed mission, and cannot qualify a film shot.
    """
    sys_path_record()
    from film.filmspec import load_limits
    reason = load_limits(recording)
    score["recorded_load_error"] = reason
    if reason is not None:
        score["passed"] = False


def sys_path_record():
    import sys
    if Q.DEMO not in sys.path:
        sys.path.append(Q.DEMO)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mission", nargs="+")
    ap.add_argument("--full", action="store_true")
    ap.add_argument("--until", type=float, default=1e9)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rec")
    ap.add_argument("--moved", default="", help="things that stand elsewhere than on the map: name:dx,dy;...")
    ap.add_argument("--keep", help="folder for the whole state every 10 s")
    ap.add_argument("--go-on", help="state file from which to go on (mission, seed and world are in it)")
    ap.add_argument("--follow-policy", choices=("measured", "registered", "visible", "confirmed"),
                    help="experimental guide association on a fresh follow mission")
    ap.add_argument("--continuous-follow", action="store_true", help="keep the same follow order between adjacent guide waypoints")
    ap.add_argument("--guide-clearance", action="store_true", help="plan a fresh follow mission with a furniture map for the guide only")
    ap.add_argument("--cooperative-guide", action="store_true", help="separate scene with the guide starting towards the destination and waiting around corners")
    ap.add_argument("--kin-ride-limits", action="store_true", help="report the directional ride speed bound in fresh KinSim trials")
    ap.add_argument("--guard-merge", action="store_true", help="reject a centroid shared by two close tracks")
    ap.add_argument("--turn-landing", action="store_true", help="moderate normal approach in a slow turn")
    ap.add_argument("--guard-split", action="store_true", help="veto assigning split returns to a second, missed track")
    ap.add_argument("--landing-slide", type=float, help="front tip lateral speed target in m/s, full physics only")
    ap.add_argument("--inspect-drops", action="store_true", help="experimentally revisit contradictory ground measurements")
    ap.add_argument("--inspect-recovery-sweep", action="store_true", help="check the motion of each arm against local returns during rim recovery")
    ap.add_argument("--actor-clearance", action="store_true", help="try single-file café traffic and stop the incoming car 3 m earlier")
    ap.add_argument("--leg", help="only this part of the way: place,place,...")
    ap.add_argument("--out")
    a = ap.parse_args()
    if a.kin_ride_limits and (a.full or a.go_on):
        ap.error("--kin-ride-limits requires a fresh KinSim trial")
    if a.cooperative_guide and a.go_on:
        ap.error("--cooperative-guide requires a fresh trial")
    for mid in a.mission:
        print(mid, flush=True)
        r = Play(mid, a.full, a.seed, moved={q.split(':')[0]: [float(v) for v in q.split(':')[1].split(',')] for q in a.moved.split(';') if q}, leg=a.leg and a.leg.split(","), cooperative_guide=a.cooperative_guide) if not a.go_on else Play.load(a.go_on)
        if a.kin_ride_limits:
            r.sim.report_ride_limits = True
            r.stage.log.append(dict(event="kinematic ride limit reporting", t=0.))
        if a.guard_merge:
            r.enable_merge_guard()
        if a.turn_landing:
            r.enable_turn_landing()
        if a.guard_split:
            r.enable_split_guard()
        if a.landing_slide is not None:
            r.set_landing_slide(a.landing_slide)
        if a.inspect_drops:
            r.enable_drop_inspection()
        if a.inspect_recovery_sweep:
            r.enable_recovery_sweep()
        if a.follow_policy:
            r.enable_follow_policy(a.follow_policy)
        if a.continuous_follow:
            r.enable_continuous_follow()
        if a.guide_clearance and not a.cooperative_guide:
            r.enable_guide_clearance()
        if a.actor_clearance:
            print(r.stage.enable_actor_clearance(r.sim.t), flush=True)
        r = r.run(a.until, a.rec, a.keep)
        print(json.dumps({k: v for k, v in r.items() if k not in ("log", "steps", "touches", "edge_at_speed")}))
        for e in r["touches"] + r["edge_at_speed"]:
            print("   TOUCH", e)
        json.dump(r, open(a.out or os.path.join(paths.OUT, f"play_{mid}{'' if a.full else '_kin'}.json"), "w"), indent=1)


if __name__ == "__main__":
    import play                                                     # so that saved states name the class play.Play, not __main__.Play
    play.main()
