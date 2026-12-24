"""
Missions end to end: patrol, follow a person, unreachable goal, low battery, fall. Prints every change of mind.

    python mk3/autonomy/test_mission.py [patrol follow turn cross closed battery fall] [--full]      # default: kinematic surrogate
    python mk3/autonomy/test_mission.py --floor surveyed --policy projected --seeds 5 6 7
"""
import argparse
import contextlib
import json
import math
import sys
import time

import numpy as np

import paths  # noqa: F401
import navworlds
from mission import Mission
from planner import ARMS, BALL
from simworld import KinSim, Sim
from stack import LATENCY, Autonomy


class Walker:
    """People who walk along the given points, wait at each, and do not care about the robot."""

    def __init__(self, *paths, v=0.8, pause=2.0, wait=()):
        self.path, self.v, self.pause = [[np.array(p, float) for p in q] for q in paths], v, pause
        self.i, self.t = [1] * len(paths), [*wait] + [0.0] * (len(paths) - len(wait))
        a = [(0.24 * math.cos(q), 0.24 * math.sin(q), z) for z in (-0.85, 0.85) for q in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
        self.dyn = [dict(p=q[0].copy(), v=np.zeros(2), z=0.87, attentive=False) for q in self.path]
        self.specs = [dict(name=f"ped{k}", verts=np.array(a), pos=(*q[0], 0.87)) for k, q in enumerate(self.path)]

    def step(self, dt, robot_xy):
        for k, o in enumerate(self.dyn):
            d = self.path[k][self.i[k]] - o["p"]
            r = np.linalg.norm(d)
            o["v"][:] = 0
            if self.t[k] > 0:
                self.t[k] -= dt
            elif r < 0.05:
                if self.i[k] < len(self.path[k]) - 1:
                    self.i[k], self.t[k] = self.i[k] + 1, self.pause
            else:
                o["v"] = d / r * self.v
            o["p"] += o["v"] * dt
        return np.array([[*o["p"], 0.87] for o in self.dyn])


def air(sim):
    """Free air between the robot's outline (ball and arms) and the nearest person."""
    q, c, s = sim.plane_xy(), math.cos(sim.s["yaw"]), math.sin(sim.s["yaw"])
    return min(math.hypot(q[0] + a * c - o["p"][0], q[1] + a * s - o["p"][1]) - r - 0.24 for a, r in ((0.0, BALL), *ARMS) for o in sim.w.peds.dyn)


def world(statics=(), peds=None, start=(-5, 0), goal=(5, 0), prior=None):
    B = [(x, y, hx, hy, 1.5, 0.0) for x, y, hx, hy in statics]
    return navworlds.World("mission", navworlds._wall_specs(B), np.array(start, float), 0.0, np.array(goal, float), peds=peds, prior=prior, mu=0.8, seed=5)


def run(w, orders, T, full=False, hook=None, *, trial=None):
    engine = Sim if full else KinSim
    sim = trial.arena(engine, w, air) if trial else engine(w)
    nav = Autonomy(prior=w.prior, odometry=sim.odo)
    m = (trial.controller if trial else Mission)(nav, home=tuple(w.start))
    orders(m)
    cmd, end, text, t0 = dict(v=0.0, w=0.0, hold=True, request=None), False, None, time.time()
    while sim.t < T and not end:
        p = sim.sense()
        if hook:
            hook(sim, p, m)
        new = m.step(p)
        sim.let(nav, new)
        if trial:
            trial.observe(sim, m, air)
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


def carried(full):
    """Picked up on patrol: stands until it is told where it is, and finishes the round (what the frame of the odometry does: tools/carrytest.py)."""
    held = []

    def hook(sim, p, m):
        t, n = sim.t, m.nav
        if 9.95 < t < 10.05:
            hook.p2m = n.p2m
            n.new_map(None, None, 1, False)
        p["lost"] = 9.95 < t < 13.0
        if t > 9.95:
            p["map_pose"] = None
        if 17.95 < t < 18.05:
            n.new_map(None, hook.p2m or (1.0, 0.0, 0.0, 0.0), 1, True)
        if 10.1 < t < 17.9:
            held.append(n.cmd["hold"] and n.cmd["v"] == 0.0 and m.state == "lost")
    sim, m = run(world([(0, 0, 0.1, 2), (2, -4, 0.4, 0.4)]), lambda m: m.patrol([(-2, 3), (4, 3)], rounds=1), 90, full, hook)
    return [r["result"] for r in m.results] == ["done"] and not sim.hits and all(held)


def provisional(full, *, trial=None):
    """Its place in the map is found by one witness only: at most 0.5 m/s. Then that is taken back: it stands and forgets the place, until it is found for good."""
    seen = dict(slow=[], stood=[], late=[])

    def hook(sim, p, m):
        t, n = sim.t, m.nav
        if 5.95 < t < 6.05:
            hook.p2m = n.p2m or (1.0, 0.0, 0.0, 0.0)
            n.new_map(None, hook.p2m, 1, "provisional")
        if t > 5.95:
            p["map_pose"] = None
        if 11.95 < t < 12.05:
            n.new_map(None, None, 2, False)
        if 15.95 < t < 16.05:
            n.new_map(None, hook.p2m, 3, True)
        if 7.5 < t < 11.9:
            seen["slow"].append(abs(sim.s["v"]))
        if 12.3 < t < 15.9:
            seen["stood"].append(n.cmd["hold"] and n.cmd["v"] == 0.0 and n.p2m is None and n.field.G is None)
        if t > 16.5:
            seen["late"].append(abs(sim.s["v"]))
    sim, m = run(world([(0, 0, 0.1, 2), (2, -4, 0.4, 0.4)]), lambda m: m.patrol([(-2, 3), (4, 3)], rounds=1), 90, full, hook, trial=trial)
    print(f"  fastest while provisional {max(seen['slow']):.2f} m/s, afterwards {max(seen['late']):.2f}; stood while unknown {all(seen['stood'])}")
    return [r["result"] for r in m.results] == ["done"] and not sim.hits and 0.2 < max(seen["slow"]) < 0.56 and all(seen["stood"]) and max(seen["late"]) > 0.7


def _follow(full, paths, statics=(), T=32, *, trial=None, **k):
    """Good: always 0.8 m of air to everybody, on average within 3 m of the right person, and still with them at the end."""
    w = world(statics, Walker(*paths, **k), start=(-5, 0))
    D, G = [], []

    def look(sim, p, m):
        D.append(float(np.linalg.norm(sim.plane_xy() - w.peds.dyn[0]["p"])))
        G.append(air(sim))
    measured = trial is not None and trial.policy != "history"
    sim, m = run(w, lambda m: m.follow(seconds=T, observations_only=measured), T + 8, full, look, trial=trial)
    print(f"  distance mean {np.mean(D):.2f} max {max(D):.2f}, at the end {D[-1]:.2f}; air least {min(G):.2f} m, below 0.8 m for {0.1 * sum(g < 0.8 for g in G):.1f} s")
    return not sim.hits and min(G) >= 0.8 and np.mean(D[80:]) < 3.0 and D[-1] < 3.0           # (the first 8 s it stands and turns once)


def follow(full, **options):
    """Down a corridor, round a corner out of sight, stops, goes on."""
    return _follow(full, [[(-2.8, 0), (1.5, 0), (1.5, -5), (5, -5), (5, 3)]], [(0, 1.6, 3, 0.1), (3.1, -1.0, 0.1, 2.7)], **options)


def turn(full, **options):
    """The person stops, turns round and walks straight at the robot and past it, then back again."""
    return _follow(full, [[(-2.8, 0), (1.0, 0), (-5.5, 0), (2.0, 0.5)]], **options)


def cross(full, **options):
    """A second person cuts through between robot and person, comes back and walks a while beside them."""
    return _follow(full, [[(-2.8, 0), (2.0, 0), (2.0, 4.5), (-3, 4.5)], [(-1.5, 3.5), (-1.5, -3.0), (1.0, -0.6), (3.0, 4.0), (3, -5)]], T=34, wait=(0, 0.5), **options)


def closed(full):
    """The first goal is walled in: has to be given up, with the reason; then the second one is reached."""
    b = [(4, 1.1, 1.2, 0.1), (4, -1.1, 1.2, 0.1), (5.1, 0, 0.1, 1.2), (2.9, 0, 0.1, 1.2)]
    sim, m = run(world(b), lambda m: m.go_to((4, 0)) or m.go_to((-2, 4)), 120, full)
    return [r["result"] for r in m.results] == ["failed", "done"] and not sim.hits


def battery(full):
    """The pack runs down on patrol: home in time, by its own decision."""
    def drain(sim, p, m):
        p["soc"] = 0.110 - 0.0003 * sim.t
    sim, m = run(world(), lambda m: m.patrol([(3, 3), (3, -3)], rounds=20), 80, full, drain)
    return m.results[-1]["task"] == "return home" and m.results[-1]["result"] == "done"


def fall(full):
    """Knocked over on the way (full physics only): gets up and finishes."""
    def push(sim, p, m):
        sim.r.d.xfrc_applied[sim.r.bid["base"]][:3] = [0, 420, 0] if 4.0 < sim.t < 4.3 else 0
    sim, m = run(world(), lambda m: m.go_to((3, 0)), 60, True, push)
    print("  falls", sim.falls, "lean max", round(math.degrees(sim.max_tilt)))
    return m.results and m.results[-1]["result"] == "done"


DEFAULT = ("patrol", "follow", "turn", "cross", "closed", "battery", "carried", "provisional")
EXPERIMENTS = ("follow", "turn", "cross", "provisional")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="*", metavar="CASE")
    parser.add_argument("--full", action="store_true", help="MuJoCo instead of KinSim")
    parser.add_argument("--floor", choices=("unknown", "surveyed"), help="synthetic motion experiments only")
    parser.add_argument("--policy", choices=("history", "corner", "projected", "revalidated", "forward"))
    parser.add_argument("--seeds", nargs="+", type=int)
    parser.add_argument("--loads", action="store_true", help="also check mechanical loads in a --full experiment")
    args = parser.parse_args()
    if args.loads and not args.full:
        parser.error("--loads requires --full")
    if args.floor is None and args.policy is None and args.seeds is None and not args.loads:
        for name in args.cases or DEFAULT:
            if name not in (*DEFAULT, "fall"):
                parser.error(f"unknown mission {name}")
            print(name)
            print("  ->", "ok" if globals()[name](args.full) else "FAILED", flush=True)
        return 0

    from mission_floor import Trial

    if any(name not in EXPERIMENTS for name in args.cases):
        parser.error(f"these experiments support {', '.join(EXPERIMENTS)}")
    if args.seeds and min(args.seeds) < 0:
        parser.error("use nonnegative seeds")
    ok = True
    for name in args.cases or EXPERIMENTS:
        for seed in args.seeds or [5]:
            trial = Trial(args.floor or "unknown", args.policy or "history", seed, loads=args.loads)
            with contextlib.redirect_stdout(sys.stderr):
                passed = globals()[name](args.full, trial=trial)
            result = trial.report(name, args.full, passed)
            print(json.dumps(result), flush=True)
            ok &= result["passed"]
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
