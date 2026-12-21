"""
Navigation benchmark of GYRA Mk3 in full physics: Mk2's 13 scenarios on the same seeds, and new ones (kerbs, stairs, slopes,
rubble, crowds). Writes mk3/out/bench_nav.json.

    python mk3/autonomy/bench.py --sets mk2 new --episodes 16 --procs 2
    python mk3/autonomy/bench.py --only "maze" --kin --episodes 4            # kinematic surrogate, for tuning only
"""
import argparse
import json
import math
import multiprocessing as mp
import os
import sys
import time
import traceback

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paths  # noqa: E402, F401
import navworlds  # noqa: E402
from simworld import KinSim, Sim  # noqa: E402
from stack import LATENCY, Autonomy  # noqa: E402

TICK = 0.1
MK2 = ["clutter", "forest (thin poles)", "rooms, 1.0 m doors", "maze", "mixed", "maze, no map", "mixed, 40 % stale map", "6 pedestrians to 1.4 m/s",
       "LiDAR 60 deg blind sector", "depth camera dead", "dust: spurious returns 3 %", "LiDAR odometry lost (wheel+gyro)", "everything at once"]
SLOPES = ["slope 8 deg", "slope 12 deg"]
NEW = ["kerbs", "stairs", "slope 20 deg", "rubble", "crowd of 12"]


def make_run(scenario, ep, seed0, kin=False, trace=False, prior=True):
    w = navworlds.make(scenario, ep, seed0)
    if not prior:
        w.prior = None
    sim = (KinSim if kin else Sim)(w, trace=trace)
    au = Autonomy(prior=w.prior, odometry=sim.odo, seed=ep)
    au.go_to(w.to_world([*w.goal, 0.0])[:2])
    return w, sim, au


def episode(scenario, ep, seed0=0, kin=False, hook=None, prior=True):
    w, sim, au = make_run(scenario, ep, seed0, kin, prior=prior)
    cmd = dict(v=0.0, w=0.0, hold=True, request=None)
    res, t_wall = None, time.time()
    while res is None:
        new = au.step(sim.sense())
        sim.height = au.map.height
        if hook:
            hook(w, sim, au)
        end = sim.advance(cmd["v"], cmd["w"], LATENCY, hold=cmd["hold"], request=cmd["request"])
        cmd = new
        end = end or sim.advance(cmd["v"], cmd["w"], TICK - LATENCY, hold=cmd["hold"], request=cmd["request"])
        q = sim.plane_xy()
        if end:
            res = "collision"
        elif np.linalg.norm(q - w.goal) < w.goal_r:
            res = "success"
        elif sim.t >= w.tmax - 1e-6:
            res = "timeout"
    rec = dict(scenario=scenario, world=w.name, ep=ep, seed0=seed0, success=res == "success", failure=None if res == "success" else res, time=round(sim.t, 1),
               path=round(sim.path_len, 2), v_mean=round(sim.path_len / max(sim.t, 1e-6), 2), v_max=round(sim.vmax, 2),
               geo0=None if w.geo0 is None else round(w.geo0, 2), start=w.start.round(2).tolist(), goal=w.goal.round(2).tolist(), left=round(float(np.linalg.norm(q - w.goal)), 2),
               lean=round(math.degrees(sim.max_tilt), 1), falls=sim.falls, pen_mm=round(1000 * max(sim.pen.values()), 1), wall=round(time.time() - t_wall, 1),
               ms={k: [round(float(np.mean(v)), 1), round(float(np.percentile(v, 95)), 1)] for k, v in au.ms.items()}, log=au.log[-40:])
    if w.geo0:
        rec["spl"] = float(rec["success"]) * w.geo0 / max(sim.path_len, w.geo0)
    if res == "collision":
        rec["hit"] = sim.hits[-1]
        rec["at_fault"] = sim.hits[-1]["at_fault"]
    return rec


def job(a):
    try:
        return episode(*a)
    except Exception:
        return dict(scenario=a[0], ep=a[1], seed0=a[2], success=False, failure="error", error=traceback.format_exc()[-1500:], time=0.0)


def summary(E):
    n = max(len(E), 1)
    ok = [e for e in E if e["success"]]
    f = [e["failure"] for e in E]
    spl = [e["spl"] for e in E if "spl" in e]
    return dict(n=len(E), success=round(len(ok) / n, 4), collisions=f.count("collision"), at_fault=sum(bool(e.get("at_fault")) for e in E), timeouts=f.count("timeout"),
                errors=f.count("error"), falls=sum(e.get("falls", 0) for e in E), time=round(float(np.mean([e["time"] for e in ok])), 1) if ok else None,
                v_mean=round(float(np.mean([e["v_mean"] for e in ok])), 2) if ok else None, spl=round(float(np.mean(spl)), 3) if spl else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sets", nargs="+", default=["mk2"], help="mk2, slopes, new")
    ap.add_argument("--only", nargs="*", help="scenario names")
    ap.add_argument("--seed0", nargs="+", type=int, default=[100, 0], help="100: held-out, 0: standard")
    ap.add_argument("--episodes", type=int, default=16)
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--procs", type=int, default=2)
    ap.add_argument("--kin", action="store_true", help="kinematic surrogate (tuning only)")
    ap.add_argument("--no-prior", action="store_true", help="never give the planner a prior map")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    S = a.only or sum([dict(mk2=MK2, slopes=SLOPES, new=NEW)[s] for s in a.sets], [])
    jobs = [(s, e, s0, a.kin, None, not a.no_prior) for s in S for s0 in a.seed0 for e in range(a.first, a.first + a.episodes)]
    E = []
    with mp.get_context("fork").Pool(a.procs, maxtasksperchild=8) as pool:
        for r in pool.imap_unordered(job, jobs):
            E.append(r)
            print(f"{r['scenario'][:26]:26s} {r['seed0']:3d}/{r['ep']:2d} {'ok  ' if r['success'] else r['failure']:9s} t {r['time']:5.1f} path {r.get('path', 0):5.1f}/{r.get('geo0') or 0:4.1f} "
                  f"v {r.get('v_mean', 0):4.2f} max {r.get('v_max', 0):4.2f} lean {r.get('lean', 0):4.1f} wall {r.get('wall', 0):5.1f} {r.get('hit', '') or r.get('error', '')}", flush=True)
            if a.out:
                json.dump(E, open(a.out, "w"))
    for s0 in a.seed0:
        print(f"seed0 {s0}:", summary([e for e in E if e["seed0"] == s0]))
    for s in S:
        print(f"{s:36s}", summary([e for e in E if e["scenario"] == s]))
    ms = {k: [round(float(np.mean([e["ms"][k][i] for e in E if "ms" in e])), 1) for i in (0, 1)] for k in ("map", "terrain", "field", "local")}
    print("ms (mean, p95):", ms)


if __name__ == "__main__":
    main()
