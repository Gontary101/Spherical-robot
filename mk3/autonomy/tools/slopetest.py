"""A slope of 8 deg on fresh seeds: does it get there, how long does it take, how much of the way does it stand across the slope (simworld.judge_ramp), and how near to tipping over?
sideways: slope and turning together, m/s^2 (from about 3.4 on it tips over).   slopetest.py <first> <n> [scenario]     AUT=<folder>: another version"""
import math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import bench

sc, T = sys.argv[3] if len(sys.argv) > 3 else "slope 8 deg", []
for ep in range(int(sys.argv[1]), int(sys.argv[1]) + int(sys.argv[2])):
    K = dict(m=0.0, a=0.0, v=0.0, tip=0.0, stand=0.0, still=0.0, last=None)

    def hook(w, sim, au):
        x, v, th, up = sim.plane_xy(), sim.s["v"], sim.s["yaw"], w.Rs[2, :2]
        d, K["last"] = 0.0 if K["last"] is None else float(np.hypot(*(x - K["last"]))), x.copy()
        side = -up[0] * math.sin(th) + up[1] * math.cos(th)
        K["m"] += d
        if abs(side) > math.sin(math.radians(5)):
            K["a"], K["v"] = K["a"] + d, max(K["v"], abs(v))
        K["tip"] = max(K["tip"], abs(v * sim.s["w"] + 9.81 * side))
        K["still"] = K["still"] + .1 if abs(v) < .05 and abs(sim.s["w"]) < .1 else 0.0
        K["stand"] = max(K["stand"], K["still"])
    r = bench.episode(sc, ep, 500, True, hook)
    T.append((r["failure"] is None, r["time"], K["a"], K["v"], K["tip"], K["stand"], K["m"]))
    print(f"{sc}/{ep} {r['failure'] or 'ok'} {r['time']:.1f} s, {K['m']:.1f} m, more than 5 deg across {K['a']:.1f} m at up to {K['v']:.2f} m/s, sideways {K['tip']:.2f}, longest stand {K['stand']:.1f} s  {r['ramp']}", flush=True)
Q = np.array(T, float)
print(f"{sc}: {int(Q[:, 0].sum())} of {len(Q)}, time median {np.median(Q[:, 1]):.1f}, all {Q[:, 1].sum():.0f} s, across {Q[:, 2].sum():.1f} of {Q[:, 6].sum():.1f} m, fastest there {Q[:, 3].max():.2f}, sideways {Q[:, 4].max():.2f}, longest stand {Q[:, 5].max():.1f} s")
