"""Check upright campus pedestrians against the whole deployed market barrier.

The dimensions below are from play.Stage at the pinned revision. Recorded
positions are bottom centres in metres, rounded to millimetres. Validate
the native 50 Hz clock and account for motion along each 20 ms segment,
including the strokes on which the barrier enters and leaves the stage.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

from campus_cadence import columns, inspect
from campus_sweep import bound_interval

PLAY = "6ab00e5e1de4335683f8bd0ca2c1f7c4deaeba387ffd5b8567eb18b25b24eaa7"
ROUND_M = math.sqrt(3.) * .001  # two independently rounded three-coordinate positions


def gap(p, barrier):
    """Signed surface distance. Combine the two extrusions as a product."""
    q = np.abs(p[..., :2]-barrier[..., :2]) - (.05, 1.50)
    xy = np.linalg.norm(np.maximum(q, 0.), axis=-1) + np.minimum(np.max(q, axis=-1), 0.) - .24
    z = np.abs(p[..., 2]+.87-barrier[..., 2]-.50) - 1.37
    return np.hypot(np.maximum(xy, 0.), np.maximum(z, 0.)) + np.minimum(np.maximum(xy, z), 0.)


def deployment(names, t, people, base, window=False):
    cadence = inspect(names, t, people, base)
    ticks = np.ceil(t*50-1.e-7).astype(int)
    first = np.r_[True, np.diff(ticks) == 1]
    times = ticks[first]/50
    rows = people[first]
    barrier = rows[:, names.index("barrier")]
    active = np.flatnonzero(barrier[:, 2] > -5.)
    if not len(active):
        raise ValueError("barrier was never deployed")
    i, j = int(active[0]), int(active[-1])
    if not window and (i == 0 or j+1 == len(rows)):
        raise ValueError("incomplete appearance and removal")
    block = barrier[i, :3]
    if (len(active) != j-i+1 or not np.all(barrier[active, :3] == block)
            or np.any(block[:2] != [14.9, 25.6]) or np.any(barrier[active, 3:] != 0.)):
        raise ValueError("expected one stationary axis-aligned barrier at the surveyed location")

    # The precise instant of mocap appearance can be anywhere during a tick.
    # Check the adjacent segments also, using the deployed transform throughout.
    a, b = max(i-1, 0), min(j+2, len(rows))
    results = {}
    for idx, name in enumerate(names):
        if not name.startswith(("person", "lane", "guide")):
            continue
        p = rows[a:b, idx, :3]
        d = gap(p, block)
        lengths = np.linalg.norm(np.diff(p, axis=0), axis=1)
        lower = .5*(d[1:]+d[:-1]-lengths)-ROUND_M
        queries = 0
        for k in np.flatnonzero(lower <= 0.):
            lower[k], _, _, n = bound_interval(
                lambda u: gap((1-u)*p[k]+u*p[k+1], block), lengths[k], d[k], d[k+1], ROUND_M)
            queries += n
        current = d[i-a:j-a+1]
        first_hit = np.flatnonzero(current <= 0.)
        results[name] = dict(min_tick_gap_m=float(current.min()), at_s=float(times[i+current.argmin()]),
                             overlapped_ticks=len(first_hit), lower_m=float(lower.min()), refinements=queries,
                             first_overlap_s=float(times[i+first_hit[0]]) if len(first_hit) else None)
    return dict(frames=len(t), ticks=cadence["actor_ticks"], window=window, deployed_ticks=len(active),
                first_s=float(times[i]), last_s=float(times[j]), position=block.tolist(), rounding_m=ROUND_M,
                pedestrians=results, review=[name for name, row in results.items() if row["lower_m"] <= 0.])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--play", type=Path, default=Path("mk3/autonomy/play.py"))
    parser.add_argument("--window", action="store_true", help="diagnostics on a partial deployment only")
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    if hashlib.sha256(opt.play.read_bytes()).hexdigest() != PLAY:
        raise ValueError("unrecognized play.py, review pedestrian and barrier dimensions")
    names, t, people, base, digest = columns(opt.recording)
    report = deployment(names, t, people, base, opt.window)
    report.update(source_sha256=digest, play_sha256=PLAY)
    with opt.out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(report)
    return int(bool(report["review"]))


if __name__ == "__main__":
    sys.exit(main())
