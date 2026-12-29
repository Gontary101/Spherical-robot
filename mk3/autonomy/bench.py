"""Mk3 navigation benchmark. See BENCHMARK.md for sampling and reporting.

    python mk3/current.py bench --sets standard --seed0 7000 --episodes 32 --procs 1 --out mk3/out/nav_final.json
    python mk3/current.py bench --report mk3/out/nav_final.json
    python mk3/current.py bench --only maze --kin --episodes 4
"""
import argparse
import hashlib
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import platform
import sys
import time
import traceback

import numpy as np
from scipy.stats import beta

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if "--norules" in sys.argv:                                       # read by planner.Caps when it is imported
    os.environ["GYRA_NORULES"] = "1"
import paths  # noqa: E402, F401
import navcases  # noqa: E402
import navworlds  # noqa: E402
from planner import Caps  # noqa: E402
from simworld import CAM_FINAL, CAM_OFF, M, MOUNT, KinSim, Sim  # noqa: E402
from stack import LATENCY, Autonomy  # noqa: E402

TICK = 0.1
FINAL = 7000
TUNED = {100: "episodes 0-9, kinematic model", 500: "all", 700: "all"}
STANDARD = list(navcases.SCEN)
SLOPES = ["slope 8 deg", "slope 12 deg"]
NEW = ["kerbs", "stairs", "slope 20 deg", "rubble", "crowd of 12"]
SETS = dict(standard=STANDARD, slopes=SLOPES, new=NEW)


KERB_MM = Caps.kerb_mm  # Only the dedicated kerbs scenario overrides this (200 mm).
# Verified simulator produced by current.py using stair_take/compare_inertias.py.
CAD_MODEL = "a683341e212f987e529eb481706e756afd0b1c0e5a29be448ff77d30ae83febd"
SETTINGS = dict(model=hashlib.sha256(Path(M.__file__).read_bytes()).hexdigest(),
                tread=M.TREAD, cam_off=CAM_OFF, mount=MOUNT, kerb_mm=KERB_MM,
                ramp_rules=Caps.ramp_rules, camera="final" if CAM_FINAL else "provisional")
DEFAULTS = dict(model=CAD_MODEL, tread="best", cam_off=0.3, mount=[0.354, 0.08],
                kerb_mm=35, ramp_rules=True, camera="final")


def code_id():
    """Identify sources, simulation assets and effective settings across temporary snapshots."""
    H = hashlib.sha256(json.dumps(SETTINGS, sort_keys=True, allow_nan=False).encode())
    for d in (paths.HERE, os.path.join(paths.CTL, "control"), os.path.join(paths.CTL, "sim"), paths.CTL):
        for f in sorted(os.listdir(d)):
            if f.endswith(".py") and (d != paths.CTL or f == "spec.py") and not f.startswith("test_"):
                H.update(f.encode() + Path(d, f).read_bytes())
    H.update(Path(paths.ROOT, "sim", "terrain.py").read_bytes())
    for asset in ("control/arm_air.npz", "sim/arm_shapes.json"):
        H.update(hashlib.sha256(Path(paths.CTL, asset).read_bytes()).digest())
    return H.hexdigest()[:16]


CODE = code_id()
# a seed repeats to the last digit only on the same kind of processor (tools/repeattest.py), so every result says where it was made
CPU = next((l.split(":")[1].strip() for l in open("/proc/cpuinfo") if l.startswith("model name")), platform.machine()) if os.path.exists("/proc/cpuinfo") else platform.machine()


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
    rec = dict(scenario=scenario, code=CODE, settings=SETTINGS, cpu=CPU, kerb_mm=Caps.kerb_mm, ramp_rules=Caps.ramp_rules, camera=SETTINGS["camera"], physics="kinematic" if kin else "full", prior=prior, world=w.name, ep=ep, seed0=seed0, success=res == "success", failure=None if res == "success" else res, time=round(sim.t, 1),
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
        return dict(scenario=a[0], ep=a[1], seed0=a[2], code=CODE, settings=SETTINGS, physics="kinematic" if a[3] else "full",
                    prior=a[5], success=False, failure="error", error=traceback.format_exc()[-1500:], time=0.0)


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


def timings(episodes):
    result = {}
    for key in ("map", "terrain", "field", "local"):
        samples = [e["ms"][key] for e in episodes if key in e.get("ms", {})]
        if samples:
            result[key] = np.mean(samples, axis=0).round(1).tolist()
    return result


def report(files):
    records = {}
    for f in files:
        for e in json.loads(Path(f).read_text()):
            if e.get("physics") != "full" or not e.get("code"):
                sys.exit(f"{f}: only full-physics episodes with a source ID are reportable")
            key = e["scenario"], e["seed0"], e["ep"], e.get("prior", True)
            if key in records and records[key] != e:
                sys.exit(f"{f}: conflicting episodes for {key}")
            records[key] = e
    E = list(records.values())
    if not E:
        sys.exit("No episodes to report")
    code = {e["code"] for e in E}
    if code != {CODE} or any(e.get("settings") != SETTINGS for e in E):
        sys.exit(f"Run ID or settings mismatch (input {sorted(code)}, expected {CODE}). "
                 "Use the same sources, assets and options for --report. Output files unchanged.")
    A = [e for e in E if e.get("prior", True)]
    standard = [e for e in A if e["scenario"] in STANDARD]
    final = [e for e in standard if e["seed0"] == FINAL]
    provisional = any(e.get("camera") != "final" for e in E)
    penetration = [e["pen_mm"] for e in E if "pen_mm" in e]
    maxima = dict(zip(("tyres", "tips", "body"), np.max(penetration, axis=0).tolist())) if penetration else {}
    R = dict(physics="full", camera="provisional position" if provisional else "final position",
             code=sorted(code), settings=SETTINGS, missions=len(E), tuned_on={str(k): v for k, v in TUNED.items()},
             final=summary(final), final_independent=len(final) - len(twins(final)), same_runs=twins(final),
             blocks={str(s0): summary([e for e in standard if e["seed0"] == s0]) for s0 in sorted({e["seed0"] for e in standard})},
             scenarios={s: summary([e for e in A if e["scenario"] == s]) for s in dict.fromkeys(e["scenario"] for e in A)},
             no_prior_map=summary([e for e in E if not e.get("prior", True)]),
             pen_mm=maxima | dict(over_6=sum(max(v) > 6 for v in penetration)), ms=timings(E),
             failures=[{k: e[k] for k in ("scenario", "world", "seed0", "ep", "failure", "time", "left", "falls", "lean", "hit", "error") if k in e}
                       | dict(last=[f"{q['t']} {q['state']}: {q['why']}" for q in e.get("log", [])[-4:]]) for e in E if not e["success"]],
             episodes=[{k: v for k, v in e.items() if k not in ("log", "ms")} for e in E])
    expected = {(s, ep) for s in STANDARD for ep in range(32)}
    complete = {(e["scenario"], e["ep"]) for e in final} == expected
    reasons = []
    if not complete:
        reasons.append("incomplete or unexpected final block")
    if SETTINGS != DEFAULTS:
        reasons.append("nonstandard model or settings")
    if provisional or any(e.get("kerb_mm") != 35 or e.get("ramp_rules") is not True
                          or e.get("prior") is not True or e["failure"] == "error" for e in final):
        reasons.append("nonstandard episode or execution error")
    R["score_eligible"] = not reasons
    R["score_status"] = "unchanged" if reasons else "written"
    R["score_exclusions"] = reasons
    out = Path(paths.OUT)
    out.mkdir(parents=True, exist_ok=True)
    body = json.dumps(R, indent=1, allow_nan=False)
    if reasons:
        print("Warning: no score written (" + ", ".join(reasons) +
              "). Any existing score_nav.json belongs to an earlier report.", file=sys.stderr)
    else:
        q = R["final"]
        score = dict(code=CODE, nav_ok=round(100 * q["success"], 1), nav_collisions=q["collisions"], nav_timeouts=q["timeouts"])
        (out / "score_nav.json").write_text(json.dumps(score))
    (out / "bench_nav.json").write_text(body)
    print(json.dumps({k: v for k, v in R.items() if k not in ("episodes", "failures")}, indent=1))


def main():
    ap = argparse.ArgumentParser(allow_abbrev=False)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--sets", nargs="+", choices=SETS, default=["standard"])
    group.add_argument("--only", nargs="+", choices=STANDARD + SLOPES + NEW, metavar="SCENARIO", help="scenario names (see navcases.py)")
    ap.add_argument("--seed0", nargs="+", type=int, default=[100, 0], help="seed block offsets")
    ap.add_argument("--episodes", type=int, default=16)
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--procs", type=int, default=2)
    ap.add_argument("--kin", action="store_true", help="kinematic surrogate (tuning only)")
    ap.add_argument("--norules", action="store_true", help="slope rules off: what the robot can do, not what it is allowed to")
    ap.add_argument("--no-prior", action="store_true", help="never give the planner a prior map")
    ap.add_argument("--out", default=None)
    ap.add_argument("--report", nargs="+", help="merge full-physics result files")
    a = ap.parse_args()
    if a.report:
        return report(a.report)
    if a.first < 0 or a.episodes < 1 or a.procs < 1:
        ap.error("require --first >= 0, --episodes >= 1 and --procs >= 1")
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    S = a.only or [s for group_name in a.sets for s in SETS[group_name]]
    if len(set(S)) != len(S) or len(set(a.seed0)) != len(a.seed0):
        ap.error("duplicate scenarios or seed blocks")
    jobs = [(s, e, s0, a.kin, None, not a.no_prior) for s in S for s0 in a.seed0 for e in range(a.first, a.first + a.episodes)]
    E = []
    with mp.get_context("fork").Pool(a.procs, maxtasksperchild=8) as pool:
        for r in pool.imap_unordered(job, jobs):
            E.append(r)
            print(f"{r['scenario'][:26]:26s} {r['seed0']:3d}/{r['ep']:2d} {'ok  ' if r['success'] else r['failure']:9s} t {r['time']:5.1f} path {r.get('path', 0):5.1f}/{r.get('geo0') or 0:4.1f} "
                  f"v {r.get('v_mean', 0):4.2f} max {r.get('v_max', 0):4.2f} lean {r.get('lean', 0):4.1f} wall {r.get('wall', 0):5.1f} {r.get('hit', '') or r.get('error', '')}", flush=True)
            if a.out:
                Path(a.out + ".tmp").write_text(json.dumps(E, allow_nan=False))
                os.replace(a.out + ".tmp", a.out)
    for s0 in a.seed0:
        print(f"seed0 {s0}:", summary([e for e in E if e["seed0"] == s0]))
    for s in S:
        print(f"{s:36s}", summary([e for e in E if e["scenario"] == s]))
    print("ms (mean, p95):", timings(E))
    if any(e["failure"] == "error" for e in E):
        sys.exit("one or more episodes failed to execute")


if __name__ == "__main__":
    main()
