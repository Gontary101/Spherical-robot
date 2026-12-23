"""Does scan matching ever make the position worse than odometry alone? Same worlds, same drives, with and without it (kinematic, all sensor
faults). Compared is what the map suffers from: how far the position error moves within 10 s (largest and median).
    matchtest.py [seeds] ["scenario;scenario"]     "ledge": standing and creeping on a 1 m platform, one straight wall in sight"""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import bench, match, navworlds, simworld
from stack import Autonomy

N = int(sys.argv[1]) if len(sys.argv) > 1 else 10
SC = sys.argv[2].split(";") if len(sys.argv) > 2 else ["ledge", "rooms, 1.0 m doors", "maze", "forest (thin poles)", "mixed"]
T = 40.0


class Stop(Exception):
    pass


def ledge(k):
    r = np.random.default_rng(900 + k)
    x, a = r.uniform(2.9, 3.4), r.uniform(-0.6, 0.6)
    w = navworlds.World("ledge", navworlds._wall_specs([]), np.array([x, 0.0]), a, np.array([x - 4.0, 0.0]), steps=[(0.0, 0.0, 4.0, 6.0, 0.0, 1.0)], seed=k)
    sim = simworld.KinSim(w)
    au, E = Autonomy(prior=None, odometry=sim.odo), []
    au.go_to(np.array([x - 4.0, 0.0]), frame="odom")
    while sim.t < 20:
        au.step(sim.sense())
        E.append((sim.t, *sim.odo.e[:2]))
        sim.advance(0.15 * math.sin(0.9 * sim.t), 0.3 * math.sin(0.5 * sim.t), bench.TICK)
    return np.array(E), 0.0


def drive(sc, k):
    E, L = [], [0.0, None]

    def hook(w, sim, au):
        o, p = sim.odo, np.array(sim.plane_xy())
        L[0] += 0 if L[1] is None else float(np.hypot(*(p - L[1])))
        L[1] = p
        E.append((sim.t, *((o.p - o.truth) if o.mode == "wheel" else o.e)[:2]))
        if sim.t > T:
            raise Stop
    try:
        bench.episode(sc, k, 500, True, hook)
    except Stop:
        pass
    return np.array(E), L[0]


def moved(E):
    """How far the error moved from its place 10 s ago."""
    d = [np.hypot(*(E[i:, 1:3] - E[: len(E) - i, 1:3]).T) for i in (min(100, len(E) - 1),)][0]
    return float(d.max()), float(np.median(d))


if "OLD" in os.environ or "NOENDS" in os.environ:                                         # as it was: every lone hit counts as a post
    match.Matcher._posts = staticmethod(lambda k, *a: k)
real, bad = match.Matcher._match, 0
print("scenario/seed    path  | largest move of the error in 10 s, m: odometry alone, with matching | median")
for sc in SC:
    S = []
    for k in range(N):
        match.Matcher._match = lambda *a, **q: None
        a, _ = ledge(k) if sc == "ledge" else drive(sc, k)
        match.Matcher._match = real
        b, l = ledge(k) if sc == "ledge" else drive(sc, k)
        if min(len(a), len(b)) < 20:
            continue
        p, q = moved(a), moved(b)
        S.append((*p, *q))
        worse = q[0] > p[0] + 0.03
        bad += worse
        print(f"{sc[:18]:>18}/{k:<3} {l:6.1f} m | {p[0]:.3f} {q[0]:.3f} | {p[1]:.3f} {q[1]:.3f} {'  WORSE' if worse else ''}", flush=True)
    S = np.array(S)
    print(f"{sc[:18]:>18} all: largest {S[:, 0].max():.3f} {S[:, 2].max():.3f} | median {np.median(S[:, 1]):.3f} {np.median(S[:, 3]):.3f}", flush=True)
print("all fine" if not bad else f"{bad} WORSE than odometry alone")
