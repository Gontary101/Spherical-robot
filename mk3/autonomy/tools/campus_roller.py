"""Pair front roller lift decisions on idealized low-level and planner maps.

The reference sees the same map as the candidate. A low-level step can
appear broad or oblique. The planner records the absolute height change
in a coarser cell. The trial controls direction, sign, slope and occlusion
of this second observation independently. This is a decision test only.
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


def field_for(grade, offset, rise, width, skew, blind=False, noise=0., flatten=False):
    """Offset is measured along x from the resting front tip at y=0."""
    lip = climb.Footing.STAND + offset

    def field(x, y):
        dx = x - lip - skew*y
        share = np.clip(.5 + dx/width, 0., 1.) if width else dx > 0.
        ramp = grade*(x - np.maximum(0., dx) if flatten else x)
        return ramp + rise*share + noise*np.sin(91*x + 7*y)

    def edges(x, y):
        x, y = (np.round(row/.05)*.05 for row in (x, y))
        return np.zeros_like(x) if blind else np.where(np.abs(x - lip - skew*y) <= .025, abs(rise), 0.)

    field.steps = edges
    return field


def observe(field, grade, guard, speed=.25, direction=1, fast=False, felt=False):
    foot = climb.Footing()
    q = wbc.q_for_height(wbc.TR-wbc.R)
    state = dict(yaw=0., pitch=-math.atan(grade), qF=q, qR=q, v=direction*speed,
                 pos=np.array([0., 0., wbc.R*math.hypot(1., grade)]))
    if guard:
        foot.roller_guard = dict(checks=0, lift_samples=0)
    foot.fast = fast
    foot.felt[1] = float(felt)
    foot.look(state, field, direction)
    return foot


def survey():
    counts = Counter()
    changes = []
    for grade, offset, rise, width, skew, blind, noise in product(
            (-.15, 0., .15), (0., .04, .08), (-.06, -.022, -.01, 0., .008, .015, .018, .023, .030, .045),
            (0., .08, .12, .16), (-.45, 0., .45), (False, True), (0., .0015)):
        field = field_for(grade, offset, rise, width, skew, blind, noise)
        category = 'blind' if blind else 'rise' if rise > 0. else 'drop_or_level'
        pair = [observe(field, grade, option) for option in (False, True)]
        if compare(pair, category, counts):
            changes.append(dict(grade=grade, offset=offset, rise=rise, width=width, skew=skew, noise=noise))
    for grade, rise, skew, width in product((-.15, -.08, .08, .15), (-.06, -.022, -.01, 0.),
                                            (-.45, 0., .45), (0., .08, .12)):
        field = field_for(grade, .04, rise, width, skew, flatten=True, noise=.0015)
        compare([observe(field, grade, option) for option in (False, True)], 'flatter_drop', counts)
    return dict(controller_sha256=hashlib.sha256(Path(climb.__file__).read_bytes()).hexdigest(),
                stand_m=climb.Footing.STAND, counts=counts, changed=changes)


def compare(pair, category, counts):
    a, b = pair
    counts[category] += 1
    counts[category+'_original_lift'] += int(a.up[0])
    counts[category+'_guarded_lift'] += int(b.up[0])
    if (a.dist, a.low, a.edge, a.zt, a.up[1]) != (b.dist, b.low, b.edge, b.zt, b.up[1]):
        raise RuntimeError('independent detector or rear lift changed')
    if a.up[0] == b.up[0]:
        return False
    if category != 'rise' or a.up[0] or b.roller_guard != dict(checks=1, lift_samples=1):
        raise RuntimeError('lost an original lift or triggered without a corroborated rise')
    counts[category+'_added'] += 1
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    result = survey()
    opt.out.write_text(json.dumps(result, indent=2))
    print(result["counts"])
    sys.exit(int(not result["changed"]))
