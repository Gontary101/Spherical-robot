"""Between-frame clearance screen for the pedestrian cylinders and fixed decor.

Use the original campus package as PYTHONPATH. A screen on the recorded
straight interpolants leaves contacts with moving objects, robot parts
and the actual drawn surfaces to their separate checks.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

from campus_cadence import columns, inspect

ROUND_M = math.sqrt(3.) * .0005     # positions are rounded to 1 mm on all axes
MARGIN_M = .010                     # cull intervals already clear by this much


def bound_interval(distance, length, left, right, rounding=ROUND_M):
    """Minimum gap bound, closest evaluated gap, fraction, new samples.

    Translating one body along a segment of length L changes its separation
    from a stationary body by at most L. At fraction u, use both endpoint
    distances minus their respective travelled lengths. The mean is a
    lower bound at every u. Subdivide only uncertain intervals. Any
    unresolved case at 20 micrometre resolution still requires review.
    """
    def check(a, b, d0, d1):
        closest, fraction = min((d0, a), (d1, b))
        span = length*(b-a)
        lower = .5*(d0+d1-span)-rounding
        if lower > 0. or span <= .00002 or closest <= rounding:
            return lower, closest, fraction, 0
        mid = .5*(a+b)
        q = distance(mid)
        lo, x, u, i = check(a, mid, d0, q)
        hi, y, v, j = check(mid, b, q, d1)
        gap, at = min((x, u), (y, v))
        return min(lo, hi), gap, at, i+j+1
    return check(0., 1., left, right)


def inspect_static(path):
    import mujoco as mj
    from campus_contacts import CollisionReplay
    names, t, people, base, digest = columns(path)
    clock = inspect(names, t, people, base)
    ticks = np.ceil(t*50-1.e-7).astype(int)
    first = np.r_[True, np.diff(ticks) == 1]
    times = ticks[first]/50
    mission = "follow_me" if "guide" in names else "daily_round"
    replay = CollisionReplay(mission)
    if names != [s["name"] for s in replay.specs]:
        raise ValueError("the measured actor order differs from the simulator")
    m, d = replay.model, replay.data
    fixed = replay.kept[m.geom_bodyid[replay.kept] == 0]
    rot = d.geom_xmat[fixed].reshape(-1, 3, 3)
    centres = d.geom_xpos[fixed] + (rot @ m.geom_aabb[fixed, :3, None]).squeeze(-1)
    extents = (np.abs(rot) @ m.geom_aabb[fixed, 3:, None]).squeeze(-1)
    checks, intervals, closest, concerns, lower = 0, 0, {}, {}, MARGIN_M
    for slot, actor in enumerate(replay.specs):
        if actor["kind"] != "person":
            continue
        name = actor["name"]
        i = replay.names.index(name)
        if i not in replay.kept or m.geom_type[i] != mj.mjtGeom.mjGEOM_CYLINDER:
            raise ValueError("expected an upright pedestrian cylinder")
        p = people[first, slot, :3].copy() + m.geom_pos[i]
        p[:, 2] += actor["size"][-1]
        d.geom_xmat[i] = replay.alpha[i].reshape(9)
        c = p + replay.alpha[i] @ m.geom_aabb[i, :3]
        r = np.abs(replay.alpha[i]) @ m.geom_aabb[i, 3:]
        lo = np.minimum(c[1:], c[:-1]) - r - MARGIN_M - ROUND_M
        hi = np.maximum(c[1:], c[:-1]) + r + MARGIN_M + ROUND_M
        lengths = np.linalg.norm(np.diff(p, axis=0), axis=1)
        mask = ((lo.min(0) <= centres+extents) & (hi.max(0) >= centres-extents)).all(1)
        for j, centre, extent in zip(fixed[mask], centres[mask], extents[mask]):
            pair = name + " / " + replay.names[j]
            cache = {}

            def sample(point):
                nonlocal checks
                d.geom_xpos[i] = point
                gap = mj.mj_geomDistance(m, d, int(i), int(j), .20, None)
                if not math.isfinite(gap):
                    raise ValueError("invalid distance")
                checks += 1
                return float(gap)

            for k in np.flatnonzero(((lo <= centre+extent) & (hi >= centre-extent)).all(1)):
                intervals += 1
                for index in (k, k+1):
                    if index not in cache:
                        cache[index] = sample(p[index])
                a, b = p[k], p[k+1]
                estimate, gap, u, _ = bound_interval(lambda s: sample((1-s)*a+s*b), lengths[k],
                                                      cache[k], cache[k+1])
                lower = min(estimate, lower)
                if gap < closest.get("gap_m", math.inf):
                    closest = dict(pair=pair, gap_m=gap, t_s=float(times[k]+.02*u))
                if estimate <= 0. and estimate < concerns.get(pair, {}).get("lower_m", math.inf):
                    concerns[pair] = dict(lower_m=estimate, gap_m=gap, interval_s=times[k:k+2].tolist())
    return dict(source_sha256=digest, model_index_sha256=hashlib.sha256(Path("SHA256SUMS").read_bytes()).hexdigest(),
                mission=mission, frames=len(t), ticks=clock["actor_ticks"], rounding_m=ROUND_M,
                margin_m=MARGIN_M, solids=len(fixed), checked_intervals=intervals, distance_queries=checks,
                lower_m=lower, closest_sample=closest, concerns=concerns)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    result = inspect_static(opt.recording)
    with opt.out.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print(result)
    return int(bool(result["concerns"]))


if __name__ == "__main__":
    sys.exit(main())
