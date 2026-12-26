"""Reproduce the two market closure diagnostics from the 811 s checkpoint.

Kinematic walkers only. Neither the measured robot path nor the fixed
axle in the phase sweep is a new closed-loop trajectory. No load or
mission verdict is produced. Run on the original trusted package only.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from campus_barrier import gap
from campus_cadence import columns, inspect


STATE = "06f3261fd16021217fccf70b529c77e9785a057610d5d730fe11aa51663fb212"
SOURCE = "cfbfbcad9d17d5b7693197945adf3f41711543863dab2c5e06001b9757500ae7"
INDEX = "90ef70c1e125752cb519b6c27ae5f9e24ff9bac55ffb5207b42649891994e57b"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fork(stage):
    """Clone moving states and paths. Keep the same immutable furniture survey."""
    p = copy.copy(stage)
    p.log = []
    p.actors = copy.copy(stage.actors)
    for attr in ("specs", "dyn", "lane_event"):
        setattr(p.actors, attr, copy.deepcopy(getattr(stage.actors, attr)))
    return p


def compare(state, source):
    if digest(state) != STATE or digest(source) != SOURCE or digest(Path("SHA256SUMS")) != INDEX:
        raise ValueError("use the trusted package, checkpoint and reference observation")
    import play
    from barrier_clearance import BarrierGuard
    stage = play.Play.load(state).stage
    names, t, people, base, _ = columns(source)
    inspect(names, t, people, base)
    if names != [s["name"] for s in stage.actors.specs]:
        raise ValueError("unexpected actors")
    slots = [j for j, name in enumerate(names) if name.startswith("lane")]
    poses = np.array(json.loads(source.read_bytes())["bodies"]["base"]).reshape(-1, 7)
    yaw = Rotation.from_quat(np.roll(poses[:, 3:], -1, axis=1)).as_euler("ZYX")[:, 0]
    steps = np.arange(0., 68., .02)
    xy = np.array([np.interp(steps, t, base[:, j]) for j in range(2)]).T
    angle = np.interp(steps, t, np.unwrap(yaw))

    def stride(p, position, heading):
        a = p.actors
        a.body = heading, True
        for j in slots:
            a._walk(a.specs[j], a.dyn[j], .02, position)

    def simulate(initial, positions, headings, enabled=True, stop_when_clear=True):
        p = fork(initial)
        guard = BarrierGuard(p) if enabled else None
        a = p.actors
        box = a.find("barrier")
        b = np.r_[box["p"], 0.]
        points = []
        minimum, walkers = np.inf, np.inf
        appeared = None
        for k, (robot, heading) in enumerate(zip(positions, headings)):
            sim = SimpleNamespace(plane_xy=lambda: robot)
            if k % 5 == 0:
                if appeared is None and p.way_blocked(None, sim, None, .02*k):
                    appeared = .02*k
                if p.blocked:
                    p.blocked(sim, None, .02*k)
            stride(p, robot, heading)
            if not stop_when_clear:
                points.append(a.dyn[slots[0]]["p"].copy())
            if box["here"]:
                x = np.array([np.r_[a.dyn[j]["p"], 0.] for j in slots])
                minimum = min(minimum, float(gap(x, b).min()))
                walkers = min(walkers, *(float(np.linalg.norm(x[i]-x[j])-.48)
                                         for i in range(len(x)) for j in range(i)))
            elif appeared is not None and stop_when_clear:
                break
        if appeared is None:
            raise ValueError("closure absent")
        result = dict(enabled=enabled, appeared_s=appeared, barrier_gap_m=minimum, walker_gap_m=walkers,
                      removed=not box["here"], event=guard.event if guard else None)
        if points:
            index = np.ceil(t*50-1.e-7).astype(int)
            valid = (index > 0) & (index <= len(points))
            error = np.array(points)[index[valid]-1]-people[valid, slots[0], :2]
            result["reference_lane0_max_error_m"] = float(np.linalg.norm(error, axis=1).max())
        return result

    historical = [simulate(stage, xy, angle, enabled, False) for enabled in (False, True)]
    states = fork(stage)
    fixed = np.array([21., 25.7])
    phases = []
    for shift in range(22):
        result = simulate(states, [fixed]*2400, [0.]*2400)
        phases.append(dict(shift_s=shift, **result))
        for _ in range(50):
            stride(states, fixed, 0.)
    return dict(state_sha256=STATE, source_sha256=SOURCE, index_sha256=INDEX,
                note="pedestrian kinematics only, no closed-loop or load assertion",
                historical=historical, phases=phases)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    report = compare(opt.checkpoint, opt.recording)
    with opt.out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
    initial, guarded = report["historical"]
    phases = report["phases"]
    print("historical", initial, "guarded", guarded, "phases", len(phases))
    if (initial["reference_lane0_max_error_m"] > .00071 or initial["barrier_gap_m"] >= 0.
            or guarded["appeared_s"] != initial["appeared_s"] or any(not r["removed"] for r in phases)
            or any(min(r["barrier_gap_m"], r["walker_gap_m"]) <= 0. for r in [guarded, *phases])):
        raise SystemExit("inspect closure diagnostics")


if __name__ == "__main__":
    main()
