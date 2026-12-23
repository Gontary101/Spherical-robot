"""How long does it take until somebody who walks counts as somebody? Four ways: out from behind a parked thing (the one that matters most), towards the robot, away from it,
across; 0.5 to 1.5 m/s, the robot standing or driving at up to 1 m/s. In sight: 5 or more LiDAR returns from them (true position) in a scan. Counted from the first scan in which
they are in sight and walk to the first with a track that is a person within 0.5 m of them; `gap`: the air between them and the robot at that moment.
    walktest.py <n> [first] [out,toward,away,across]        AUT=<folder> for another version: same cases"""
import math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import navworlds
from simworld import KinSim
from stack import Autonomy

KINDS = sys.argv[3].split(",") if len(sys.argv) > 3 else ["out", "toward", "away", "across"]
_a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
VERTS = np.concatenate([np.c_[.24 * np.cos(_a), .24 * np.sin(_a), np.full(24, z)] for z in (-.87, .87)]).ravel()


class Walker:
    def __init__(s, a, b, v, t0):
        s.a, s.u, s.L, s.v, s.t0, s.t = np.array(a, float), (np.array(b) - a) / np.linalg.norm(np.array(b) - a), float(np.linalg.norm(np.array(b) - a)), v, t0, 0.0
        s.dyn = [dict(p=s.a.copy(), z=.87, v=np.zeros(2), attentive=True)]
        s.specs = [dict(name="ped0", verts=VERTS, quat=(1, 0, 0, 0), pos=(*a, .87))]

    def step(s, dt, xy):
        s.t += dt
        d = min(max(s.t - s.t0, 0.0) * s.v, s.L)
        s.dyn[0]["v"] = s.u * s.v * (0 < d < s.L)
        s.dyn[0]["p"][:] = s.a + s.u * d
        return np.array([[*s.dyn[0]["p"], .87]])


R = []
for k in range(int(sys.argv[2]) if len(sys.argv) > 2 else 0, (int(sys.argv[2]) if len(sys.argv) > 2 else 0) + int(sys.argv[1])):
    r, what = np.random.default_rng(4100 + k), KINDS[k % len(KINDS)]
    v, go, th = float(r.uniform(.5, 1.5)), float(r.choice([0.0, r.uniform(.3, 1.0)])), float(r.uniform(-1.2, 1.2))
    u, w = np.array([math.cos(th), math.sin(th)]), np.array([-math.sin(th), math.cos(th)]) * r.choice([-1, 1])
    d, t0, me = float(r.uniform(2.0, 5.0)), 3.0 if go == 0 else 2.0, np.zeros(2)
    W, B = [(-9.7, 0, .1, 9.7, 3.2, 0), (9.7, 0, .1, 9.7, 3.2, 0), (0, 9.7, 9.7, .1, 3.2, 0), (0, -9.7, 9.7, .1, 3.2, 0)], None
    if what == "out":                                                  # a van (2.0 m), a car (1.5), a cabinet (1.2): right behind it, then out at its end
        hx, hy, h = [(.9, 2.2, 2.0), (.9, 2.0, 1.5), (.25, .5, 1.25)][r.integers(3)]
        c = u * (d + hx) + w * (hy + .1)                                # its end lies on the line of sight
        W.append((*c, hx, hy, h, th))
        a = u * (d + 2 * hx + .5) + w * min(hy, 1.2)
        b = a - w * 4.0
    elif what == "toward":
        a, b = u * (d + 2.5), u * .55
    elif what == "away":
        a, b = u * min(d, 3.0), u * 8.0
    else:
        a, b = u * d + w * 3.0, u * d - w * 3.0
    for _ in range(4):
        q = r.uniform(-7, 7, 2)
        s = np.clip((q - a) @ (b - a) / max((b - a) @ (b - a), 1e-6), 0, 1)
        if q[0] < -1 and abs(q[1]) > 1 and np.hypot(*(q - a - s * (b - a))) > .8:
            W.append((*q, .2, .2, 1.5, r.uniform(0, 3)))
    ped = Walker(a, b, v, t0)
    sim = KinSim(navworlds.World("w", navworlds._wall_specs(W), me - [go * 1.5, 0], 0.0, np.array([5.0, 0.0]), steps=[], peds=ped, mu=.8, seed=k, tmax=60.0), k)
    nav = Autonomy(prior=None, odometry=sim.odo, seed=k)
    nav.start = None
    seen = known = gap = None
    while sim.t < t0 + 7 and known is None:
        p = sim.sense()
        nav.step(p)
        x, yaw, q = sim.plane_xy(), sim.s["yaw"], ped.dyn[0]["p"]
        L = p["lidar"]
        X = x[0] + L[:, 0] * math.cos(yaw) - L[:, 1] * math.sin(yaw), x[1] + L[:, 0] * math.sin(yaw) + L[:, 1] * math.cos(yaw)
        n = ((np.hypot(X[0] - q[0], X[1] - q[1]) < .34) & (L[:, 2] > 0.05)).sum()
        if seen is None and n >= 5 and sim.t > t0:
            seen = sim.t
        e = nav.pos[:2] - x                                            # what the odometry is off
        if seen is not None and any(math.hypot(j[1] - e[0] - q[0], j[2] - e[1] - q[1]) < .5 for j in nav.tracker.people()):
            known, gap = sim.t, math.dist(x, q) - .24 - .30
        if np.hypot(*(q - x)) < .8 or np.linalg.norm(ped.a + ped.u * ped.L - q) < 1e-6 and sim.t > t0 + 1:
            break
        sim.advance(go if x[0] < 1.0 else 0.0, 0.0, 0.1)
    if seen is None:
        print(k, what, "never in sight", flush=True)
        continue
    R.append((what, known - seen if known else np.nan, gap if known else math.dist(sim.plane_xy(), ped.dyn[0]["p"]) - .54))
    print(f"{k} {what:7s} {v:.2f} m/s robot {go:.2f} in sight at {seen:.1f} s, somebody after {R[-1][1]:.1f} s, gap {R[-1][2]:.2f} m", flush=True)
for w in [*KINDS, "all"]:
    q = np.array([a[1] for a in R if w in (a[0], "all")])
    if len(q):
        z = np.where(np.isnan(q), 9.9, q)
        print(f"{w:7s} {len(q)} walkers: median {np.median(z):.1f} s, 95 % {np.percentile(z, 95, method='higher'):.1f} s, never {int(np.isnan(q).sum())}; smallest gap when known {min(a[2] for a in R if w in (a[0], 'all')):.2f} m")
