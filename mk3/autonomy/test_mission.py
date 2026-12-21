"""
Missions end to end: patrol, follow a person, unreachable goal, low battery, fall. Prints every change of mind.

    python mk3/autonomy/test_mission.py [patrol follow closed battery fall] [--full]      # default: kinematic surrogate
"""
import math
import sys
import time

import numpy as np

import paths  # noqa: F401
import navworlds
from mission import Mission
from simworld import KinSim, Sim
from stack import LATENCY, Autonomy


class Walker:
    """One person who walks along the given points, waits at each, and does not care about the robot."""

    def __init__(self, path, v=0.8, pause=2.0):
        self.path, self.v, self.pause, self.i, self.t = [np.array(p, float) for p in path], v, pause, 1, 0.0
        a = [(0.24 * math.cos(q), 0.24 * math.sin(q), z) for z in (-0.85, 0.85) for q in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
        self.dyn = [dict(p=self.path[0].copy(), v=np.zeros(2), z=0.87, attentive=False)]
        self.specs = [dict(name="ped0", verts=np.array(a), pos=(*self.path[0], 0.87))]

    def step(self, dt, robot_xy):
        o = self.dyn[0]
        d = self.path[self.i] - o["p"]
        r = np.linalg.norm(d)
        if self.t > 0:
            self.t -= dt
            o["v"][:] = 0
        elif r < 0.05:
            if self.i < len(self.path) - 1:
                self.i, self.t = self.i + 1, self.pause
            o["v"][:] = 0
        else:
            o["v"] = d / r * self.v
        o["p"] += o["v"] * dt
        return np.array([[*o["p"], 0.87]])


def world(statics=(), peds=None, start=(-5, 0), goal=(5, 0), prior=None):
    B = [(x, y, hx, hy, 1.5, 0.0) for x, y, hx, hy in statics]
    return navworlds.World("mission", navworlds._wall_specs(B), np.array(start, float), 0.0, np.array(goal, float), peds=peds, prior=prior, mu=0.8, seed=5)


def run(w, orders, T, full=False, hook=None):
    sim = (Sim if full else KinSim)(w)
    nav = Autonomy(prior=w.prior, odometry=sim.odo)
    m = Mission(nav, home=tuple(w.start))
    orders(m)
    cmd, end, text, t0 = dict(v=0.0, w=0.0, hold=True, request=None), False, None, time.time()
    while sim.t < T and not end:
        p = sim.sense()
        if hook:
            hook(sim, p, m)
        new = m.step(p)
        sim.height = nav.map.height
        e = m.explain()
        if e["text"] != text:
            text = e["text"]
            print(f"  {sim.t:5.1f}  {sim.plane_xy().round(1)}  {e['state']:10s} {text}   [{e['why']}]", flush=True)
        end = sim.advance(cmd["v"], cmd["w"], LATENCY, hold=cmd["hold"], request=cmd["request"])
        cmd = new
        end = end or sim.advance(cmd["v"], cmd["w"], 0.1 - LATENCY, hold=cmd["hold"], request=cmd["request"])
        if m.task is None and not m.tasks and m.state in ("done", "failed", "idle"):
            break
    print("  results", m.results, "contact", sim.hits, f"wall {time.time() - t0:.0f} s")
    return sim, m


def patrol(full):
    P = [(-2, 3), (4, 3), (4, -3)]
    sim, m = run(world([(0, 0, 0.1, 2), (2, -4, 0.4, 0.4)]), lambda m: m.patrol(P, rounds=1) or m.return_home(), 90, full)
    return [r["result"] for r in m.results] == ["done", "done"] and not sim.hits and np.linalg.norm(sim.plane_xy() - [-5, 0]) < 0.5


def follow(full):
    """Down a corridor, round a corner out of sight, stops, goes on. Good: never closer than 0.75 m, on average within 2.5 m."""
    w = world([(0, 1.6, 3, 0.1), (3.1, -1.0, 0.1, 2.7)], Walker([(-3.2, 0), (1.5, 0), (1.5, -5), (5, -5), (5, 3)]), start=(-5, 0))
    D = []
    sim, m = run(w, lambda m: m.follow(seconds=32), 40, full, lambda sim, p, m: D.append(float(np.linalg.norm(sim.plane_xy() - w.peds.dyn[0]["p"]))))
    print(f"  distance mean {np.mean(D):.2f} min {min(D):.2f} max {max(D):.2f}, at the end {D[-1]:.2f}")
    return not sim.hits and min(D) > 0.75 and np.mean(D) < 2.5 and D[-1] < 2.5


def closed(full):
    """The first goal is walled in: has to be given up, with the reason; then the second one is reached."""
    b = [(4, 1.1, 1.2, 0.1), (4, -1.1, 1.2, 0.1), (5.1, 0, 0.1, 1.2), (2.9, 0, 0.1, 1.2)]
    sim, m = run(world(b), lambda m: m.go_to((4, 0)) or m.go_to((-2, 4)), 120, full)
    return [r["result"] for r in m.results] == ["failed", "done"] and not sim.hits


def battery(full):
    """The pack runs down on patrol: home in time, by its own decision."""
    def drain(sim, p, m):
        p["soc"] = 0.104 + 0.00012 * max(0.0, 25.0 - sim.t)
    sim, m = run(world(), lambda m: m.patrol([(3, 3), (3, -3)], rounds=20), 80, full, drain)
    return m.results[-1]["task"] == "return home" and m.results[-1]["result"] == "done"


def fall(full):
    """Knocked over on the way (full physics only): gets up and finishes."""
    def push(sim, p, m):
        sim.r.d.xfrc_applied[sim.r.bid["base"]][:3] = [0, 420, 0] if 4.0 < sim.t < 4.3 else 0
    sim, m = run(world(), lambda m: m.go_to((3, 0)), 60, True, push)
    print("  falls", sim.falls, "lean max", round(math.degrees(sim.max_tilt)))
    return m.results and m.results[-1]["result"] == "done"


if __name__ == "__main__":
    A = [a for a in sys.argv[1:] if not a.startswith("-")] or ["patrol", "follow", "closed", "battery"]
    for a in A:
        print(a)
        print("  ->", "ok" if globals()[a]("--full" in sys.argv) else "FAILED", flush=True)
