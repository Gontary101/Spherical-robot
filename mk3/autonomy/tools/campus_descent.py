"""Paired synthetic height-map survey for the reverse-support option.

All observations use the same axle pose, wheel planes and noiseless geometry.
Separate the physically sharp rise from its apparent width on a coarse map.
These are decisions of the perception layer, not load or mission evidence.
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

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import play  # noqa: E402,F401   initialise the selected Mk3 controller
import climb  # noqa: E402
import wbc  # noqa: E402


def profile(grade, offset, change, spread=0., flatten=False, blind=False):
    """Travel is toward -x. Positive change is a rise seen in reverse."""
    def field(x, y):
        past = -x-offset
        weight = (past > 0) if not spread else np.clip(past/spread+.5, 0., 1.)
        return grade*(x + np.maximum(past, 0.) if flatten else x) + change*weight
    if blind:
        # Simulate no corroboration in the separate 5 cm planner map.
        field.steps = lambda x, y: np.zeros_like(x)
    return field


def observe(field, grade, guard, direction=-1, speed=.25):
    """Standing posture on a plane tangent to the tyres and support tips."""
    foot = climb.Footing()
    q = wbc.q_for_height(wbc.TR-wbc.R)
    state = dict(yaw=0., pitch=-math.atan(grade), qF=q, qR=q, v=direction*speed,
                 pos=np.array([0., 0., wbc.R*math.hypot(1., grade)]))
    if guard:
        foot.descent_guard = dict(checks=0, veto_samples=0)
    foot.look(state, field, direction)
    return foot


def survey():
    grades = (0., .10, .15, .161, .18, .20, .25, .30, .40)
    widths = (0., .02, .04, .06, .08)
    changes = (0., .005, .009, .011, .012, .013, .014, .015, .016, .018, .020, .030, .040, -.010, -.020, -.040)
    counts, differences = Counter(), []
    for grade, span, x, blind, h in product(grades, widths, (.43, .47, .51), (False, True), changes):
        field = profile(grade, x, h, spread=span, blind=blind)
        pair = [observe(field, grade, active) for active in (False, True)]
        same = compare(pair, counts, 'rise' if h > 0 else 'descent')
        if not same:
            differences.append(dict(grade=grade, span=span, offset=x, blind=blind, rise=h,
                                    before=pair[0].up, after=pair[1].up))
    for grade, x, blind, h in product(grades, (.43, .47, .51, .55), (False, True),
                                      (0., -.005, -.012, -.025, -.045, -.050, -.070, -.10)):
        field = profile(grade, x, h, flatten=True, blind=blind)
        pair = [observe(field, grade, active) for active in (False, True)]
        same = compare(pair, counts, 'flatter_below')
        if not same:
            differences.append(dict(grade=grade, flatten=True, offset=x, blind=blind, rise=h,
                                    before=pair[0].up, after=pair[1].up))
    return dict(controller_sha256=hashlib.sha256(Path(climb.__file__).read_bytes()).hexdigest(),
                counts=counts, changed=differences)


def compare(pair, counts, case):
    a, b = pair
    counts[case] += 1
    counts[case+'_original_lift'] += int(a.up[1])
    counts[case+'_guarded_lift'] += int(b.up[1])
    if a.dist != b.dist or a.low != b.low or a.up[0] != b.up[0] or a.zt != b.zt:
        raise RuntimeError("an independent edge detector changed")
    if a.up[1] == b.up[1]:
        return True
    counts[case+'_changed'] += 1
    return False


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    result = survey()
    opt.out.write_text(json.dumps(result, indent=2))
    print(result["counts"])
    sys.exit(int(bool(result["changed"])))
