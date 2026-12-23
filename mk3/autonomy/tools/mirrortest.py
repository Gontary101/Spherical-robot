"""Wet or polished floor: part of the LiDAR's rays come back mirrored, from below the floor. Is the robot shut in by holes that are not there?
Kinematic, real stack; the mirror is made in simworld._mirror. A hall 16 x 7 m, ceiling 3.2 m, a wall with a door 1.4 m wide between start and goal; puddle of 1 x 2 m
across the straight way, or the whole floor.    mirrortest.py [case,..] [share,..] [seeds]     cases: dry puddle water hall hallwater hallblind
puddle, hall: the other rays come back from the floor.  water, hallwater: they do not come back at all, only the depth cameras see the floor.  hallblind: neither do they."""
import math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import navworlds
from simworld import KinSim
from stack import Autonomy, LATENCY

arg = lambda k, d: sys.argv[k].split(",") if len(sys.argv) > k else d  # noqa: E731
BOX = (-1.8, 0.0, 0.5, 1.0)


def trial(case, share, seed):
    walls = [(0, 3.6, 8, .1, 3.2, 0), (0, -3.6, 8, .1, 3.2, 0), (1.0, 2.6, .1, 0.9, 3.2, 0), (1.0, -1.7, .1, 1.8, 3.2, 0), (-1.8, 2.9, .2, .2, 3.2, 0)]
    q = None if case == "dry" else dict(box=None if case.startswith("hall") else BOX, share=share, rest=case in ("puddle", "hall"), ceiling=3.2, camera=case != "hallblind")
    w = navworlds.World("mirror", navworlds._wall_specs(walls), np.array([-4.5, 0.0]), 0.0, np.array([4.5, 0.0]), mu=0.8, seed=seed, tmax=90.0, faults=dict(mirror=q))
    sim = KinSim(w)
    nav = Autonomy(prior=None, odometry=sim.odo)
    nav.go_to(np.asarray(w.goal), frame="odom")
    cmd, still, closed, in_it = dict(v=0.0, w=0.0, hold=True, request=None), 0.0, 0, 0.0
    while sim.t < w.tmax and not nav.arrived:
        new = nav.step(sim.sense())
        sim.let(nav, new)
        for c, T in ((cmd, LATENCY), (new, 0.1 - LATENCY)):
            sim.advance(c["v"], c["w"], T, hold=c["hold"], request=c["request"])
        cmd = new
        x, y = sim.plane_xy()
        still += 0.1 * (abs(sim.s["v"]) < 0.03 and abs(sim.s["w"]) < 0.05)
        in_it += 0.1 * (abs(x - BOX[0]) < BOX[2] and abs(y - BOX[1]) < BOX[3])
        if int(sim.t * 10 + 0.5) % 5 == 0:
            T = nav.terrain
            i, j = T.m.idx(np.array([nav.pos[0]]), np.array([nav.pos[1]]))
            closed = max(closed, int(T.drop[max(i[0] - 40, 0):i[0] + 41, max(j[0] - 40, 0):j[0] + 41].sum()))   # there is no drop anywhere: every one is false
    return nav.arrived, sim.t, still, closed, in_it, len(sim.hits), sorted({q["state"] for q in nav.log}), nav.state


if __name__ == "__main__":
    print("case        mirrored  seed   there     time   stood   false drop cells within 2 m, most   in the puddle  touched")
    for case in arg(1, "dry puddle water hall hallwater".split()):
        for share in ([0.0] if case == "dry" else [float(v) for v in arg(2, ["0.1", "0.3"])]):
            for seed in range(int(arg(3, ["1"])[0])):
                ok, t, still, closed, in_it, hit, st, last = trial(case, share, seed)
                print("%-10s  %5.0f %%  %4d   %-5s %6.1f s %6.1f s  %6d %28.1f s %6d   %s" % (case, 100 * share, seed, "yes" if ok else "NO", t, still, closed, in_it, hit, "" if ok else last), flush=True)
