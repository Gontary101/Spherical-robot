"""Paired reverse-support decisions after traversing rough paving.

The fine map shows either a step with variable width and skew or a
descending shoulder. The separate planner map can identify the step,
return no measurements or report only 0.1 mm even at the edge.
These are idealized look decisions. Loads require a dynamic replay.
"""
import argparse
from collections import Counter
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import sys

import numpy as np

from campus_descent import climb, wbc


def plane(grade, offset, rise, width, skew, evidence, noise, flatten):
    lip = climb.Footing.STAND + offset

    def field(x, y):
        dx = -x - lip - skew*y
        share = np.clip(.5 + dx/width, 0., 1.) if width else dx > 0.
        ramp = grade*(x + np.maximum(0., dx) if flatten else x)
        return ramp + rise*share + noise*np.sin(91*x + 7*y)

    def coarse(x, y):
        if evidence == "blind":
            return np.zeros_like(x)
        if evidence == "weak":
            return np.full_like(x, .0001)
        if evidence != "observed":
            raise ValueError("unexpected planner evidence")
        x, y = (np.round(z/.05)*.05 for z in (x, y))
        return np.where(np.abs(-x - lip - skew*y) <= .025, abs(rise), 0.)

    field.steps = coarse
    return field


def observe(field, grade, active, speed=.25, direction=-1, felt=False, paved=True):
    foot = climb.Footing()
    foot.paved = paved
    foot.felt[1] = float(felt)
    foot.descent_guard = dict(checks=0, veto_samples=0)
    if active:
        foot.descent_guard["paved_vetoes"] = 0
    q = wbc.q_for_height(wbc.TR-wbc.R)
    state = dict(yaw=0., pitch=-math.atan(grade), qF=q, qR=q, v=direction*speed,
                 pos=np.array([0., 0., wbc.R*math.hypot(1., grade)]))
    foot.look(state, field, direction)
    return foot


def survey():
    counts = Counter()
    changed = []
    for args in product((.10, .20, .25, .30), (.0, .04, .08),
                        (-.04, -.012, 0., .0075, .009, .011, .012, .013, .015, .020, .030),
                        (0., .04, .08, .12), (-.45, 0., .45), ("observed", "blind", "weak"),
                        (0., .0015), (False, True)):
        grade, offset, rise, width, skew, evidence, noise, flatten = args
        if flatten and rise > 0:
            continue
        field = plane(*args)
        a, b = [observe(field, grade, k) for k in (False, True)]
        if (a.dist, a.low, a.edge, a.zt, a.up[0]) != (b.dist, b.low, b.edge, b.zt, b.up[0]):
            raise RuntimeError("an independent detector changed")
        key = evidence + ("_rise" if rise > 0 else "_drop_or_level")
        counts[key] += 1
        counts[key+"_original_lift"] += int(a.up[1])
        counts[key+"_guarded_lift"] += int(b.up[1])
        if a.up[1] != b.up[1]:
            changed.append(dict(grade=grade, offset=offset, rise=rise, width=width, skew=skew, evidence=evidence,
                                noise=noise, flatten=flatten, before=a.up[1], after=b.up[1]))
    return dict(controller_sha256=hashlib.sha256(Path(climb.__file__).read_bytes()).hexdigest(),
                counts=counts, changed=changed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    result = survey()
    opt.out.write_text(json.dumps(result, indent=2))
    print(result["counts"])
    sys.exit(int(bool(result["changed"])))
