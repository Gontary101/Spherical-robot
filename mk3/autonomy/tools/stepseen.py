"""Is a low step under one tyre in the height map in time? The robot drives over a long edge (ground lost, or a rise) at a shallow angle, so that one tyre
meets it well before the other; simulated sensors with all their faults, the map of the real stack, no planner. For every tyre 0.6, 0.4, 0.2 m before it
reaches the edge: height difference across the edge on the raw fine map and on the one handed to the controller, and whether the planner's map holds an edge there.
    stepseen.py <runs per case> [heights in mm, comma] [speeds, comma]"""
import os, sys, math
sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__)))]
import numpy as np
import navworlds, simworld, bench
from stack import Autonomy
n = int(sys.argv[1])
if os.environ.get("OLD"):                                                                                          # low edges hidden from the controller too
    import perception
    perception.FineMap.LOW = 0.0
HS = [float(q) for q in (sys.argv[2] if len(sys.argv) > 2 else "20,25,30,40").split(",")]
VS = [float(q) for q in (sys.argv[3] if len(sys.argv) > 3 else "0.5,1.0,1.5").split(",")]
AT = (0.6, 0.4, 0.2)
for h in HS:
    for v in VS:
        rec = {a: [] for a in AT}
        for k in range(n):
            r = np.random.default_rng([k, int(h), int(10 * v)])
            down, ang, yaw = k % 4 != 3, math.radians(r.uniform(8, 25)) * r.choice([-1, 1]), r.uniform(-math.pi, math.pi)
            u, t = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])          # way of the robot
            m = np.array([math.cos(yaw + ang), math.sin(yaw + ang)])                                               # the edge, 2.5 m ahead
            c = np.array([-m[1], m[0]])
            c = c if c @ u > 0 else -c                                                                            # its normal, in driving direction
            P0 = u * 2.5
            q = P0 + c * (-4.0 if down else 4.0)                                                                  # plate 40 x 8 m, before or behind the edge
            w = navworlds.World("step", navworlds._wall_specs([]), np.zeros(2), yaw, u * 9, steps=[(*q, 20.0, 4.0, yaw + ang, h / 1000)], seed=1000 * k + int(h))
            sim = simworld.KinSim(w)
            au = Autonomy(prior=None, odometry=sim.odo)
            au.go_to(u * 9, frame="odom")
            seen = set()
            while sim.t < 9 / v + 3:
                au.step(sim.sense())
                sim.height = None                                                                                 # the speed stays as asked for
                x, y = sim.plane_xy()
                th, off = sim.s["yaw"], au.pos[:2] - np.array([x, y])
                f = np.array([math.cos(th), math.sin(th)])
                for side in (-1, 1):
                    p = np.array([x, y]) + side * 0.16 * np.array([-f[1], f[0]])
                    way = ((P0 - p) @ c) / (f @ c)                                                                # to where this tyre meets the edge
                    for a in AT:
                        if way < a + 0.05 * v and (side, a) not in seen:
                            seen.add((side, a))
                            if way < a - 0.25:
                                continue
                            e = p + f * way + off
                            z = []
                            for M in (au.map.fine.out, au.map.fine.shown):
                                keep, au.map.fine.shown = au.map.fine.shown, M
                                d = np.array([0.06, 0.08, 0.10])
                                z.append(abs(float(np.median(au.map.fine.height(e[0] + c[0] * d, e[1] + c[1] * d)) - np.median(au.map.fine.height(e[0] - c[0] * d, e[1] - c[1] * d)))))
                                au.map.fine.shown = keep
                            i, j = au.map.idx(e[0], e[1])
                            rec[a].append((*z, float(au.terrain.edge[i - 2:i + 3, j - 2:j + 3].max()) > 0, down))
                if len(seen) == 6 or way < -1:
                    break
                sim.advance(v, 0.0, bench.TICK)
        for a in AT:
            R = np.array(rec[a], float)
            if len(R):
                s = R[:, :2] * 1000
                print(f"{h:3.0f} mm, {v:.1f} m/s, {a:.1f} m before it ({len(R)} tyres): raw map median {np.median(s[:, 0]):3.0f} mm, at least 2/3 of it in {100 * np.mean(s[:, 0] > h / 1.5):3.0f} %; "
                      f"given to the controller median {np.median(s[:, 1]):3.0f} mm, in {100 * np.mean(s[:, 1] > h / 1.5):3.0f} %; planner knows an edge {100 * R[:, 2].mean():3.0f} %; neither {100 * np.mean((s[:, 1] <= h / 1.5) & (R[:, 2] == 0)):3.0f} %", flush=True)
