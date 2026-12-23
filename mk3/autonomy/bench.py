"""
Navigation benchmark of GYRA Mk3 in full physics: Mk2's 13 scenarios on the same seeds, and new ones (kerbs, stairs, slopes,
rubble, crowds). Every episode goes to --out; --report turns such files into mk3/out/bench_nav.json and
mk3/out/score_nav.json. It takes full physics only, and only episodes of one and the same code (their hash).

The score comes from a block of seeds that nobody has looked at before the code was frozen: seed0 7000, 32 episodes per
scenario, 416 in all. TUNED lists the blocks that development has seen.

    python mk3/autonomy/bench.py --sets mk2 --seed0 7000 --episodes 32 --procs 1 --out mk3/out/nav_final.json
    python mk3/autonomy/bench.py --report mk3/out/nav_final.json --mk2 <Mk2's episodes on the same seeds, from rl/diagnose_nav.py>
    python mk3/autonomy/bench.py --only "maze" --kin --episodes 4            # kinematic surrogate, for tuning only
"""
import argparse, platform
import hashlib
import json
import math
import multiprocessing as mp
import os
import sys
import time
import traceback

import numpy as np
from scipy.stats import beta

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "--norules" in sys.argv:                                       # read by planner.Caps when it is imported
    os.environ["GYRA_NORULES"] = "1"
import paths  # noqa: E402, F401
import navworlds  # noqa: E402
from planner import Caps  # noqa: E402
from simworld import CAM_FINAL, KinSim, Sim  # noqa: E402
from stack import LATENCY, Autonomy  # noqa: E402

TICK = 0.1
FINAL = 7000
TUNED = {100: "episodes 0-9, kinematic model", 500: "all", 700: "all"}
MK2 = ["clutter", "forest (thin poles)", "rooms, 1.0 m doors", "maze", "mixed", "maze, no map", "mixed, 40 % stale map", "6 pedestrians to 1.4 m/s",
       "LiDAR 60 deg blind sector", "depth camera dead", "dust: spurious returns 3 %", "LiDAR odometry lost (wheel+gyro)", "everything at once"]
SLOPES = ["slope 8 deg", "slope 12 deg"]
NEW = ["kerbs", "stairs", "slope 20 deg", "rubble", "crowd of 12"]


def code_id():
    """Hash of everything an episode depends on."""
    H = hashlib.sha1()
    for d in (paths.HERE, os.path.join(paths.CTL, "control"), os.path.join(paths.CTL, "sim"), paths.CTL):
        for f in sorted(os.listdir(d)):
            if f.endswith(".py") and (d != paths.CTL or f == "spec.py") and f not in ("bench.py", "test_mission.py"):
                H.update(f.encode() + open(os.path.join(d, f), "rb").read())
    return H.hexdigest()[:10]


CODE = code_id()
# a seed repeats to the last digit only on the same kind of processor (tools/repeattest.py), so every result says where it was made
CPU = next((l.split(":")[1].strip() for l in open("/proc/cpuinfo") if l.startswith("model name")), platform.machine()) if os.path.exists("/proc/cpuinfo") else platform.machine()
KERB_MM = Caps.kerb_mm                                             # what missions may cross; the worlds made of kerbs ask for more


def make_run(scenario, ep, seed0, kin=False, trace=False, prior=True):
    Caps.allow(200 if scenario == "kerbs" else KERB_MM)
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
    res, t_wall, track = None, time.time(), []
    while res is None:
        if sim.t >= len(track):
            track.append(sim.plane_xy().round(2).tolist())
        new = au.step(sim.sense())
        sim.let(au, new)
        if hook:
            hook(w, sim, au)
        dead = {"depth front", "depth rear"} if w.faults["depth_blackout"] else set()
        if sim.t > 2.05 and set(au.health.bad) != dead:            # a sensor that the scenario did not switch off: the result would mean nothing
            raise SelfTest(f"{scenario} {ep} at {sim.t:.1f} s: {au.health.state}")
        end = sim.advance(cmd["v"], cmd["w"], LATENCY, hold=cmd["hold"], request=cmd["request"])
        cmd = new
        end = end or sim.advance(cmd["v"], cmd["w"], TICK - LATENCY, hold=cmd["hold"], request=cmd["request"])
        sim.judge_ramp()
        q = sim.plane_xy()
        if end:
            res = "collision"
        elif np.linalg.norm(q - w.goal) < w.goal_r:
            res = "success"
        elif getattr(sim.ll, "blocked", None) == "fallen":          # it does not get up by itself
            res = "fall"
        elif sim.t >= w.tmax - 1e-6:
            res = "timeout"
    rec = dict(scenario=scenario, code=CODE, cpu=CPU, kerb_mm=Caps.kerb_mm, ramp_rules="GYRA_NORULES" not in os.environ, camera="final" if CAM_FINAL else "provisional", physics="kinematic" if kin else "full", prior=prior, world=w.name, ep=ep, seed0=seed0, success=res == "success", failure=None if res == "success" else res, time=round(sim.t, 1),
               path=round(sim.path_len, 2), shoulder=round(sim.shoulder, 2), v_mean=round(sim.path_len / max(sim.t, 1e-6), 2), v_max=round(sim.vmax, 2),
               geo0=None if w.geo0 is None else round(w.geo0, 2), start=w.start.round(2).tolist(), goal=w.goal.round(2).tolist(), left=round(float(np.linalg.norm(q - w.goal)), 2),
               track=track, ramp={k: round(float(v), 1) for k, v in sim.ramp.items()}, touches=len(au.touches), lean=round(math.degrees(sim.max_tilt), 1), falls=sim.falls, leans=sim.leans, t_lean=round(sim.t_lean, 1), pen_mm=(1000 * sim.pen).round(1).tolist(), wall=round(time.time() - t_wall, 1),
               ms={k: [round(float(np.mean(v)), 1), round(float(np.percentile(v, 95)), 1)] for k, v in au.ms.items()}, log=au.log[-40:])
    if w.geo0:
        rec["spl"] = float(rec["success"]) * w.geo0 / max(sim.path_len, w.geo0)
    if res == "collision":
        rec["hit"] = sim.hits[-1]
        rec["at_fault"] = sim.hits[-1]["at_fault"]
        rec["ran_into_it"] = sim.hits[-1]["kind"] == "pedestrian" and not sim.hits[-1]["moving"]      # it stood or gave way; a collision all the same
    return rec


class SelfTest(RuntimeError):
    pass


def job(a):
    try:
        return episode(*a)
    except SelfTest:
        raise
    except Exception:
        return dict(scenario=a[0], ep=a[1], seed0=a[2], success=False, failure="error", error=traceback.format_exc()[-1500:], time=0.0)


def summary(E):
    n = max(len(E), 1)
    ok = [e for e in E if e["success"]]
    low = float(beta.ppf(0.05, len(ok), n - len(ok) + 1)) if ok else 0.0        # one-sided, exact: what the number of episodes proves
    f = [e["failure"] for e in E]
    spl = [e["spl"] for e in E if "spl" in e]
    return dict(n=len(E), success=round(len(ok) / n, 4), success_95=round(low, 4), collisions=f.count("collision"), at_fault=sum(bool(e.get("at_fault")) for e in E), ran_into_it=sum(bool(e.get("ran_into_it")) for e in E), timeouts=f.count("timeout"),
                errors=f.count("error"), falls=sum(e.get("falls", 0) for e in E), leans=sum(e.get("leans", 0) for e in E), t_lean=round(sum(e.get("t_lean", 0) for e in E), 1), shoulder_m_per_km=round(1000 * sum(e.get("shoulder", 0) for e in E) / max(sum(e.get("path", 0) for e in E), 1e-3), 1), time=round(float(np.mean([e["time"] for e in ok])), 1) if ok else None,
                v_mean=round(float(np.mean([e["v_mean"] for e in ok])), 2) if ok else None, spl=round(float(np.mean(spl)), 3) if spl else None)


def twins(E):
    """Episodes that are the same run under another scenario's name (same seed, same track): they count once."""
    seen, out = {}, []
    for e in E:
        k = (e["seed0"], e["ep"], json.dumps(e.get("track")))
        if e.get("track") and k in seen:
            out.append((seen[k], e["scenario"], e["ep"]))
        else:
            seen[k] = e["scenario"]
    return out


def mk2_results(final=None):
    """Mk2's episodes on the same scenarios and seeds: the published ones, and those of the final block."""
    E = {}
    B = os.path.join(paths.ROOT, "rl", "runs", "nav2", "bench")
    for s0, f in ((100, os.path.join(B, "pipe_loco31m_heldout.json")), (0, os.path.join(B, "pipe_loco31m_standard.json")), (FINAL, final)):
        for e in json.load(open(f)) if f else []:
            E[e["scenario"], s0, e["ep"]] = e
    return E


def report(files, mk2=None):
    E = {}
    for f in files:
        for e in json.load(open(f)):
            if e.get("physics") != "full" and e["failure"] != "error":
                sys.exit(f"{f}: contains kinematic episodes, not reportable")
            E[e["scenario"], e["seed0"], e["ep"], e.get("prior", True)] = e
    E = list(E.values())
    code = {e["code"] for e in E if "code" in e}
    if len(code) > 1:
        sys.exit(f"episodes of different code {sorted(code)}: not one benchmark")
    A = [e for e in E if e.get("prior", True)]
    M2 = mk2_results(mk2)
    same = [e for e in A if (e["scenario"], e["seed0"], e["ep"]) in M2]
    final = [e for e in A if e["seed0"] == FINAL and e["scenario"] in MK2]
    pair = [(M2[e["scenario"], e["seed0"], e["ep"]], e) for e in same]
    both = [(a["time"], b["time"]) for a, b in pair if a["success"] and b["success"]]
    provisional = any(e.get("camera") != "final" for e in E)
    R = dict(physics="full", camera="provisional position" if provisional else "final position", code=sorted(code), missions=len(E), tuned_on={str(k): v for k, v in TUNED.items()},
             final=summary(final), final_independent=len(final) - len(twins(final)), same_runs=twins(final), blocks={str(s0): summary([e for e in A if e["seed0"] == s0 and e["scenario"] in MK2]) for s0 in sorted({e["seed0"] for e in A})},
             paired=dict(n=len(pair), mk2_success=sum(a["success"] for a, _ in pair), mk3_success=sum(b["success"] for _, b in pair),
                         only_mk2=sum(a["success"] and not b["success"] for a, b in pair), only_mk3=sum(b["success"] and not a["success"] for a, b in pair),
                         mean_time_where_both=[round(float(np.mean(x)), 2) for x in zip(*both)] if both else None),
             scenarios={s: summary([e for e in A if e["scenario"] == s]) for s in dict.fromkeys(e["scenario"] for e in A)},
             no_prior_map=summary([e for e in E if not e.get("prior", True)]),
             pen_mm=dict(zip(("tyres", "tips", "body"), np.max([e["pen_mm"] for e in E if "pen_mm" in e], 0).tolist())) | dict(over_6=sum(max(e.get("pen_mm", [0])) > 6 for e in E)),
             ms={k: [round(float(np.mean([e["ms"][k][i] for e in E if k in e.get("ms", {})])), 1) for i in (0, 1)] for k in ("map", "terrain", "field", "local")},
             failures=[{k: e[k] for k in ("scenario", "world", "seed0", "ep", "failure", "time", "left", "falls", "lean", "hit", "error") if k in e}
                       | dict(last=[f"{q['t']} {q['state']}: {q['why']}" for q in e.get("log", [])[-4:]]) for e in E if not e["success"]],
             episodes=[{k: v for k, v in e.items() if k not in ("log", "ms")} for e in E])
    json.dump(R, open(os.path.join(paths.OUT, "bench_nav.json"), "w"), indent=1)
    if final and not provisional:
        f, q = 416 / len(final), R["final"]
        json.dump(dict(nav_ok=round(100 * q["success"], 1), nav_collisions=round(f * q["collisions"], 1), nav_timeouts=round(f * q["timeouts"], 1)),
                  open(os.path.join(paths.OUT, "score_nav.json"), "w"))
    print(json.dumps({k: v for k, v in R.items() if k not in ("episodes", "failures")}, indent=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sets", nargs="+", default=["mk2"], help="mk2, slopes, new")
    ap.add_argument("--only", nargs="*", help="scenario names")
    ap.add_argument("--seed0", nargs="+", type=int, default=[100, 0], help="block of seeds; 100, 0: Mk2's held-out and standard sets")
    ap.add_argument("--episodes", type=int, default=16)
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--procs", type=int, default=2)
    ap.add_argument("--kin", action="store_true", help="kinematic surrogate (tuning only)")
    ap.add_argument("--norules", action="store_true", help="slope rules off: what the robot can do, not what it is allowed to")
    ap.add_argument("--no-prior", action="store_true", help="never give the planner a prior map")
    ap.add_argument("--out", default=None)
    ap.add_argument("--report", nargs="+", help="merge full-physics result files")
    ap.add_argument("--mk2", help="with --report: Mk2's episodes on the final block")
    a = ap.parse_args()
    if a.report:
        return report(a.report, a.mk2)
    S = a.only or sum([dict(mk2=MK2, slopes=SLOPES, new=NEW)[s] for s in a.sets], [])
    jobs = [(s, e, s0, a.kin, None, not a.no_prior) for s in S for s0 in a.seed0 for e in range(a.first, a.first + a.episodes)]
    E = []
    with mp.get_context("fork").Pool(a.procs, maxtasksperchild=8) as pool:
        for r in pool.imap_unordered(job, jobs):
            E.append(r)
            print(f"{r['scenario'][:26]:26s} {r['seed0']:3d}/{r['ep']:2d} {'ok  ' if r['success'] else r['failure']:9s} t {r['time']:5.1f} path {r.get('path', 0):5.1f}/{r.get('geo0') or 0:4.1f} "
                  f"v {r.get('v_mean', 0):4.2f} max {r.get('v_max', 0):4.2f} lean {r.get('lean', 0):4.1f} wall {r.get('wall', 0):5.1f} {r.get('hit', '') or r.get('error', '')}", flush=True)
            if a.out:
                json.dump(E, open(a.out + ".tmp", "w"))
                os.replace(a.out + ".tmp", a.out)
    for s0 in a.seed0:
        print(f"seed0 {s0}:", summary([e for e in E if e["seed0"] == s0]))
    for s in S:
        print(f"{s:36s}", summary([e for e in E if e["scenario"] == s]))
    ms = {k: [round(float(np.mean([e["ms"][k][i] for e in E if "ms" in e])), 1) for i in (0, 1)] for k in ("map", "terrain", "field", "local")}
    print("ms (mean, p95):", ms)


if __name__ == "__main__":
    main()
