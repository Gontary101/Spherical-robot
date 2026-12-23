"""Falls: drop the stowed robot in a random orientation from 0.3 m. Motors off: does the shape alone bring it upright, and when?
Motors on: GetUp works until it reports that it is done, then the motors are off and the robot must stay up. "Upright" is a lean
under 5 deg that lasts to the end of the 20 s, or until it lies still.

    python mk3/bench/righting.py [--n 100] [--procs 2]     # writes mk3/out/score_righting.json
"""
import json
import math
import multiprocessing as mp
import os
import sys

import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(H, ".."), os.path.join(H, "..", "sim"), os.path.join(H, "..", "control")]
import model as M  # noqa: E402
import recover as RC  # noqa: E402

DT, T_END = 0.002, 20.0


def go(a):
    """-> time (s) at which it was upright, or None; final lean and swing (deg)."""
    seed, mu, passive = a
    rng = np.random.default_rng(seed)
    r = M.Robot(M.build_xml(pos=(0, 0, 0.597), mu=mu))
    q = rng.normal(size=4)
    r.d.qpos[3:7] = q / np.linalg.norm(q)
    r.d.qvel[:2] = rng.uniform(-1, 1, 2)
    g, last, off = RC.GetUp(), 0.0, passive                      # off: torque-free, from the start or after GetUp has finished
    for k in range(int(T_END / DT)):
        s = r.state()
        if abs(math.degrees(s["lean"])) >= 5.0:
            last = k * DT
        if off or k < 250:
            r.apply(np.zeros(4))
            if off and k * DT > last + 5.0 and np.linalg.norm(r.d.qvel[:6]) < 0.02:                      # at rest: nothing more will happen
                break
        else:
            T, off = g.step(s, DT)
            r.apply(T)
        r.step()
    s = r.state()
    lean = math.degrees(s["lean"])
    return (last if abs(lean) < 5.0 and off else None), round(lean), round(math.degrees(s["swing"]))


def main():
    opt = lambda n, d: int(sys.argv[sys.argv.index(n) + 1]) if n in sys.argv else d
    n, out = opt("--n", 100), {}
    with mp.Pool(opt("--procs", 2)) as p:
        for name, mu, passive in (("motors off, mu 0.9", .9, True), ("motors off, mu 0.4", .4, True), ("motors on, mu 0.9", .9, False), ("motors on, mu 0.4", .4, False)):
            X = p.map(go, [(s, mu, passive) for s in range(n)], chunksize=4)
            t = sorted(x[0] for x in X if x[0] is not None)
            print(f"{name}: upright {len(t)}/{n}; time median {np.median(t):.1f} s, 95 % {t[int(.95 * (len(t) - 1))]:.1f} s, longest {t[-1]:.1f} s"
                  + ("" if len(t) == n else f"; not upright (seed, lean, swing): {[(i, *x[1:]) for i, x in enumerate(X) if x[0] is None]}"), flush=True)
            if passive:
                out["righting"] = min(out.get("righting", 100.0), 100.0 * len(t) / n)
                out["righting_longest_s"] = max(out.get("righting_longest_s", 0), round(t[-1], 1))
    if n >= 100:
        json.dump(out, open(os.path.join(H, "..", "out", "score_righting.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
