"""Does a person stay a person, and a thing a thing? Somebody walks past a cabinet, or stops, creeps, shifts right beside it, while the robot stands or drives by.
NOT PASSED: a cabinet that still counts as somebody 3 s after that person has gone (night drive, 23 Dec: it waited half a minute for one to pass), or somebody
in view beside it who is no track for more than 0.6 s.   tracktest.py [seeds] [ways]"""
import math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import navworlds
from simworld import KinSim
from stack import Autonomy

BOX = (2.6, 1.2, .22, .45, 1.2, 0)                                     # middle, half sides, height: its front at x 2.38
FRONT = BOX[0] - BOX[2] - 0.24                                         # where somebody stands who nearly touches it
# (seconds, x, y) of the ways; between them a straight line
WAYS = dict(passes=[(0, FRONT, -5), (6, FRONT, 0.8), (6.8, FRONT + .05, 1.7), (12, 3.6, 6.5)],
            behind=[(0, FRONT - .1, -5), (5.6, FRONT - .05, 0.2), (7, 3.1, 0.4), (9, 3.2, 1.9), (14, 6.0, 6.5)],
            stops=[(0, FRONT, -5), (6, FRONT, 1.2), (40, FRONT, 1.2)],
            creeps=[(0, FRONT, -5), (5, FRONT, 0.7), (9, FRONT, 0.7), (19, FRONT, 1.7), (40, FRONT, 1.7)],
            shifts=[(0, FRONT, -5), (5, FRONT, 0.9), (12, FRONT, 0.9), (13, FRONT, 1.35), (20, FRONT, 1.35), (24, FRONT, 0.8), (40, FRONT, 0.8)])

_a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
VERTS = np.concatenate([np.c_[.24 * np.cos(_a), .24 * np.sin(_a), np.full(24, z)] for z in (-.87, .87)]).ravel()


class Way:
    def __init__(s, way):
        s.w, s.t = np.array(way, float), 0.0
        s.dyn = [dict(p=s.at(0.0), z=.87, v=np.zeros(2), attentive=True)]
        s.specs = [dict(name="ped0", verts=VERTS, quat=(1, 0, 0, 0), pos=(*s.at(0.0), .87))]

    def at(s, t):
        return np.array([np.interp(t, s.w[:, 0], s.w[:, k]) for k in (1, 2)])

    def step(s, dt, xy):
        s.t += dt
        q = s.at(s.t)
        s.dyn[0]["v"] = (q - s.dyn[0]["p"]) / max(dt, 1e-6)
        s.dyn[0]["p"][:] = q
        return np.array([[*q, .87]])


bad = 0
for what in (sys.argv[2].split(",") if len(sys.argv) > 2 else WAYS):
    way = WAYS[what]
    for v in (0.0, 0.35):
        for seed in range(int(sys.argv[1]) if len(sys.argv) > 1 else 2):
            w = navworlds.World("t", navworlds._wall_specs([(0, 9, 9, .1, 3.2, 0), (0, -9, 9, .1, 3.2, 0), BOX, (2.6, -3.0, .2, .2, 1.1, .4)]), np.array([-2.0 if v else 0.0, 0.0]), 0.0, np.array([5.0, 0.0]),
                                steps=[], peds=Way(way), mu=.8, seed=seed, tmax=60.0)
            sim = KinSim(w, seed)
            nav = Autonomy(prior=None, odometry=sim.odo, seed=seed)
            nav.start = None
            ghost = lost = worst = 0.0
            while sim.t < (18 if what in ("passes", "behind") else 30):
                nav.step(sim.sense())
                p, me = w.peds.dyn[0]["p"], sim.plane_xy()
                T = [(k[1], k[2]) for k in nav.tracker.people()]
                if what in ("passes", "behind"):
                    ghost += 0.1 * (sim.t > 10.5 and any(math.hypot(x - BOX[0], y - BOX[1]) < 0.9 for x, y in T))
                else:
                    on = any(math.hypot(x - p[0], y - p[1]) < 0.45 for x, y in T)
                    lost = 0.0 if on or sim.t < 5.0 or math.hypot(*(p - me)) < 0.5 else lost + 0.1
                    worst = max(worst, lost)
                if os.environ.get("TRACE") and int(sim.t * 10) % 5 == 0:
                    print(round(sim.t, 1), "somebody at", p.round(2), "tracks", [(k.id, *k.x.round(2).tolist(), k.person, round(k.still, 1), round(t0 - k.seen, 1)) for k in nav.tracker.tracks for t0 in [nav.t]])
                sim.advance(v if sim.t > 1.0 and me[0] < 1.1 else 0.0, 0.0, 0.1)
            ok = ghost < 0.15 and worst < 0.65
            bad += not ok
            print(f"{what:7s} robot {v:.2f} m/s seed {seed}: the cabinet counted as somebody for {ghost:.1f} s, somebody beside it no track for {worst:.1f} s at most", "" if ok else "NOT PASSED", flush=True)
print("tracktest:", "PASS" if not bad else f"{bad} NOT PASSED")
sys.exit(bad > 0)
