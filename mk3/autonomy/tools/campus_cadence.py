"""Screen 50 Hz pedestrian turns on a campus recording or aligned clip.

Inspect the actor velocities before film interpolation. The robot's
trajectory and all original positions are read-only. Report abrupt
changes separately from reversals, including off-camera traffic.
"""
import argparse
import hashlib
import json
import mmap
from pathlib import Path
import sys

import numpy as np


def columns(path):
    """Read the three numeric columns without parsing sensor clouds."""
    with path.open("rb") as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as raw:
        if not raw[:24].startswith(b'{"hz":60,'):
            raise ValueError("compact 60 Hz campus recorder required")
        def index(key, start=0):
            found = raw.find(key, start)
            if found < 0:
                raise ValueError(f"missing column boundary {key!r}")
            return found

        p = index(b',"info":') + len(b',"info":')
        q = index(b',"law":', p)
        info = json.loads(raw[p:q])
        names = [f"person{i}" for i in range(5)] + [f"lane{i}" for i in range(3)]
        names += ["car", "barrier", "dogball"]
        if info["mission"] == "follow_me":
            names.append("guide")
        elif info["mission"] != "daily_round":
            raise ValueError("not a campus recording")
        if info.get("actors", names) != names:
            raise ValueError("unexpected actor order")

        def numbers(key, end=b"]"):
            nonlocal q
            start = index(key, q) + len(key)
            q = index(end, start)
            x = np.fromstring(raw[start:q].translate(None, b"[]"), sep=",")
            if not np.isfinite(x).all():
                raise ValueError("nonfinite telemetry")
            return x

        base = numbers(b'"bodies":{"base":[').reshape(-1, 7)
        t = numbers(b'"t":[')
        people = numbers(b'"people":[[[', b']]]').reshape(-1, len(names), 5)
        return names, t, people, base[:, :2], hashlib.sha256(raw).hexdigest()


def inspect(names, t, people, base):
    if (len(t) < 4 or base.shape != (len(t), 2) or people.shape != (len(t), len(names), 5)
            or np.max(np.abs(t - np.arange(len(t))/60)) > .00201):
        raise ValueError("unexpected recording clock")
    # Actors move on the first physics tick after each multiple of 20 ms.
    ticks = np.ceil(t*50-1.e-7).astype(int)
    delta = np.diff(ticks)
    if np.any((delta != 1) & (delta != 0)) or np.any(np.diff(people, axis=0)[delta == 0]):
        raise ValueError("inconsistent 50 Hz actor rows")
    first = np.r_[True, delta == 1]
    clock = ticks[first]/50
    result = {}
    for j, name in enumerate(names):
        if not name.startswith(("person", "lane", "guide")):
            continue
        p = people[first, j]
        if np.any(p[:, 2] < -5.):
            raise ValueError("pedestrian off stage")
        v = p[:, 4:] * np.stack((np.cos(p[:, 3]), np.sin(p[:, 3])), axis=1)
        error = np.linalg.norm(np.diff(p[:, :2], axis=0) - .02*v[1:], axis=1)
        # 1 mm rounding per axis across the endpoints plus velocity rounding.
        if error.max() > .0015:
            raise ValueError(f"{name} speed and position disagree at {clock[1+error.argmax()]} s")
        changes = np.linalg.norm(np.diff(v, axis=0), axis=1)
        reverse = np.flatnonzero((v[:-1]*v[1:]).sum(axis=1) < -.1) + 1
        times = clock[reverse]
        near = np.linalg.norm(base[first][reverse]-p[reverse, :2], axis=1) < 4.
        counts = np.searchsorted(times, times+.500001) - np.arange(len(times))
        result[name] = dict(peak_speed_m_s=float(p[:, 4].max()),
                            peak_delta_v_m_s=round(float(changes.max()), 4),
                            changes_over_065=int((changes > .65).sum()),
                            reversals=len(reverse), within_4m=int(near.sum()),
                            peak_in_half_s=int(counts.max(initial=0)),
                            first_reversals_s=times[:20].tolist(),
                            near_reversals_s=times[near][:20].tolist(),
                            peak_position_residual_mm=round(1000*float(error.max()), 4))
    return dict(frames=len(t), actor_ticks=len(clock), pedestrians=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recordings", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    output = {}
    review = False
    for path in args.recordings:
        names, t, people, base, sha = columns(path)
        result = inspect(names, t, people, base)
        result["sha256"] = sha
        output[str(path)] = result
        found = {who: p["reversals"] for who, p in result["pedestrians"].items() if p["reversals"]}
        review |= bool(found)
        print(path, "reversals", found)
    args.out.write_text(json.dumps(output, indent=2))
    return int(review)


if __name__ == "__main__":
    sys.exit(main())
