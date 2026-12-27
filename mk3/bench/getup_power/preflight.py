"""Check the two lateral release directions, without advancing the fall."""
import argparse
import gc
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np


def probe(mk3, source, seed, reverse):
    sys.path.insert(0, str(mk3 / "bench/getup"))
    import take
    import audit

    home = source / "snapshot"
    survey = source / "survey.npz"
    evidence = json.loads((source / "evidence.json").read_text())
    if (take.digest(home / "manifest.json") != evidence["manifest"]
            or take.digest(survey) != evidence["files"]["survey.npz"]):
        raise ValueError("unverified survey")
    t, mapped = take.bootstrap(home)
    import recovery_sensor

    prior, features, history, _ = audit.replay(t, survey, 0, 0)
    if history["max_command_error"] or history["command_count"] != take.SURVEY:
        raise ValueError("survey does not replay")
    pack = take.pack_model()
    cfg = t.TAKES["getup"]
    x, y, yaw = cfg["at"]
    if reverse:
        yaw += math.pi
    geoms = t.C.geoms()
    height = t.C.height(geoms)
    for roll in (-101, -100, -99, 99, 100, 101):
        r = t.C.robot(geoms, pos=(x, y, .4), masses=t.model.load_masses())
        t.worlds.place(r, height, x, y, yaw, standing=False)
        a = math.radians(roll) / 2.
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        r.d.qpos[3:7] = [cy*math.cos(a), cy*math.sin(a), sy*math.sin(a), sy*math.cos(a)]
        level = t.side_release(r.m, r.d, float(height(x, y)))
        c = take.Capture(t, mapped, r, seed, pack)
        imu, frame = c.read(take.SURVEY, r.state())
        report = dict(roll=roll, seed=seed, fixture_reversed=reverse, height=level, survey=evidence["files"]["survey.npz"],
                      packet_sha256=hashlib.sha256(b"".join(np.asarray(x).tobytes() for x in (imu, *frame))).hexdigest())
        try:
            _, result = recovery_sensor.preflight(prior.nav, imu, frame, features)
        except ValueError as exc:
            report.update(authorized=False, reason=str(exc))
        else:
            report.update(authorized=True, result=result)
        print(json.dumps(report, allow_nan=False), flush=True)
        del c, r
        gc.collect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mk3", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("source", type=Path)
    parser.add_argument("--reverse", action="store_true")
    args = parser.parse_args()
    probe(args.mk3.resolve(), args.source.resolve(), args.seed, args.reverse)
