"""Reproduce the opt-in follow experiments with the existing KinSim fixtures."""

import argparse
import json
import math
from functools import partial
from unittest.mock import patch

import numpy as np

import test_mission as cases
from follow_safe import CornerMission, GuardedMission
from mission import Mission

POLICIES = {"history": Mission, "age": Mission, "pass": GuardedMission, "corner": CornerMission}


def drive(policy, seed, full, paths, statics=(), T=32, skate_speed=None, **kwargs):
    """Match test_mission.run, then observe through T even on early abandonment."""
    w = cases.world(statics, cases.Walker(*paths, **kwargs))
    w.seed = seed
    sim = (cases.Sim if full else cases.KinSim)(w)
    nav = cases.Autonomy(prior=w.prior, odometry=sim.odo)
    if skate_speed is not None:
        if not hasattr(nav.local, "skate_speed"):
            raise RuntimeError("The skate speed experiment is unavailable in this planner")
        nav.local.skate_speed = skate_speed
    m = POLICIES[policy](nav, home=tuple(w.start))
    m.follow(seconds=T, observations_only=policy != "history")
    cmd = dict(v=0., w=0., hold=True, request=None)
    d, gap = [], []
    renewals = hits = ambiguous = wrong = 0
    end = None
    previous = None
    rejoined = []
    while sim.t < T + 8:
        p = sim.sense()
        new = m.step(p)
        sim.let(nav, new)

        # Ground truth is available only for scoring, never sent to the policy.
        d.append(float(np.linalg.norm(sim.plane_xy() - w.peds.dyn[0]["p"])))
        gap.append(cases.air(sim))
        if m.person and m.person["t"] == p["t"]:
            seen = any(r[0] == m.person["id"] and r[8] == 0 for r in nav.people)
            if not seen:
                renewals += 1
            else:
                hits += 1
                if previous is not None and p["t"] - previous > m.LOST:
                    rejoined.append(round(p["t"], 1))
                previous = p["t"]
                # Align frames at the robot before comparing a fresh estimate
                # with the simulated centres. Two near it means ambiguous.
                angle = sim.s["yaw"] - nav.yaw
                c, s = math.cos(angle), math.sin(angle)
                x = sim.plane_xy() + np.array([[c, -s], [s, c]]) @ (m.person["x"] - nav.pos[:2])
                distances = [np.linalg.norm(x - a["p"]) for a in w.peds.dyn]
                if sum(r < 0.5 for r in distances) != 1:
                    ambiguous += 1
                elif np.argmin(distances) != 0:
                    wrong += 1
        if m.task is None and end is None:
            end = len(d)
        done = False
        for u, dt in ((cmd, cases.LATENCY), (new, 0.1 - cases.LATENCY)):
            done = sim.advance(u["v"], u["w"], dt, hold=u["hold"], request=u["request"])
            if done:
                break
        cmd = new
        if done or (p["t"] > T and m.task is None):
            break

    mean = float(np.mean(d[80:end])) if d[80:end] else None
    good = not sim.hits and min(gap[:end]) >= 0.8 and mean is not None and mean < 3 and d[:end][-1] < 3
    return dict(
        passed=good, rejoined_s=rejoined, skate_speed=skate_speed,
        policy=policy, seed=seed, status=m.results[-1]["result"] if m.results else "interrupted",
        contacts=len(sim.hits), samples=len(d), task_samples=end,
        min_air_m=round(min(gap[:end]), 4), air_through_T_m=round(min(gap), 4),
        min_at_s=round(0.1 * np.argmin(gap[:end]), 1),
        below_s=round(0.1 * sum(g < 0.8 for g in gap[:end]), 1),
        mean_m=round(float(np.mean(d[:end])), 4), mean_after_8s_m=round(mean, 4) if mean is not None else None,
        final_m=round(d[:end][-1], 4), fresh=hits, stale=renewals,
        ambiguous=ambiguous, wrong=wrong,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cases", nargs="+", choices=("cross", "turn", "follow"), default=["cross", "turn"])
    parser.add_argument("--policies", nargs="+", choices=POLICIES, default=["age", "pass", "corner"])
    parser.add_argument("--seeds", nargs="+", type=int, default=[5])
    parser.add_argument("--skate-speed", type=float, help="Experimental local planner limit in m/s")
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    if args.skate_speed is not None and (not math.isfinite(args.skate_speed) or args.skate_speed <= 0):
        parser.error("--skate-speed must be finite and positive")
    for case in args.cases:
        for seed in args.seeds:
            for policy in args.policies:
                # Take the paths and timing directly from test_mission.
                with patch.object(cases, "_follow", partial(drive, policy, seed, skate_speed=args.skate_speed)):
                    result = getattr(cases, case)(args.full)
                print(json.dumps(dict(case=case, **result)), flush=True)
