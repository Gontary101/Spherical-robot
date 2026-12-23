"""Which edges does the planner cross? Kinematic, real stack, simulated sensors. Must stay closed: every flight, two edges close together, a beam, and every kerb
higher than the robot may cross; seen from below and from above. Must be crossed: lower single kerbs, up and down.
    edgetest.py [part of a case's name] [mm allowed, default what planner.Caps has: today 35]        With 200: see how the ability stands that is not released;
kerbs of 140 and 200 mm DOWN were not crossed then (23 Dec, open)."""
import os, sys, math
sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__)))]
import numpy as np
import navworlds, simworld, bench
from planner import Caps
from stack import Autonomy
CASES = [(f"flight {n} x {r}/{t}", [(k * t / 1000, r / 1000) for k in range(n)], False) for n, r, t in ((7, 128.6, 320), (3, 150, 300), (2, 100, 400), (4, 80, 350), (2, 160, 600))]
CASES += [("beam 100 high 200 wide", [(0, .10), (.2, -.10)], False), ("beam 80 high 400 wide", [(0, .08), (.4, -.08)], False)]
CASES += [(f"kerb {h}", [(0, h / 1000)], True) for h in (20, 60, 100, 140, 200)] + [("kerbs 120 + 120, 2.5 m apart", [(0, .12), (2.5, .12)], True)]
if len(sys.argv) > 2:
    Caps.allow(float(sys.argv[2]))
bad = 0
for name, st, go in CASES:
    for down in (False, True):
        full = f"{name} {'down' if down else 'up'}"
        go = go and max(abs(h) for _, h in st) * 1000 <= Caps.kerb_mm
        if len(sys.argv) > 1 and sys.argv[1] not in full:
            continue
        E = [(x, h) for x, h in st]
        if down:                                                            # the same, met from the other side
            L_ = E[-1][0]
            E = [(L_ - x, -h) for x, h in E[::-1]]
        base = max(0.0, -min(np.cumsum([h for _, h in E])))
        lv, plates, x0 = base, [], -10.0                                    # plates between the edges, 16 m wide
        for x, h in E + [(12.0, 0.0)]:
            if lv > 1e-6:
                plates.append(((x0 + x) / 2, 0.0, (x - x0) / 2, 8.0, 0.0, lv))
            x0, lv = x, lv + h
        end = E[-1][0]
        w = navworlds.World(full, navworlds._wall_specs([]), np.array([-2.6, 0.2]), 0.3, np.array([end + 1.8, 0.0]), steps=plates, mu=0.8, seed=11, tmax=45.0)
        sim = simworld.KinSim(w)
        au = Autonomy(prior=None, odometry=sim.odo)
        au.go_to(np.asarray(w.goal), frame="odom")
        cmd, far = dict(v=0.0, w=0.0, hold=True, request=None), -9.0
        while sim.t < 45 and not au.arrived and not (far > 0.05 and not go):
            new = au.step(sim.sense())
            sim.let(au, new)
            sim.advance(cmd["v"], cmd["w"], bench.LATENCY, hold=cmd["hold"], request=cmd["request"])
            cmd = new
            sim.advance(cmd["v"], cmd["w"], bench.TICK - bench.LATENCY, hold=cmd["hold"], request=cmd["request"])
            far = max(far, sim.plane_xy()[0])
        ok = au.arrived == go and (go or far < 0.05)
        bad += not ok
        print(f"{'ok  ' if ok else 'FAIL'} {full:42s} {'crossed' if au.arrived else 'got to %.2f m from the first edge' % -far}, {sim.t:.0f} s; last: {au.why.get('why')}", flush=True)
print("all as they must be" if not bad else f"{bad} WRONG")
sys.exit(bad > 0)
