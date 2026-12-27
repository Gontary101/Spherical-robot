"""Pair front lift decisions, varying yaw, speed and the corroborating map.

The 2 cm and 5 cm maps are synthetic observations of one surface. They
are not independent samples. This test measures additional lifts and
missed low rises, not contact forces or full-mission performance.
"""
import argparse
from collections import Counter
import hashlib
from itertools import product
import json
import math
from pathlib import Path

import numpy as np

from campus_roller import climb, field_for, wbc


def observe(field, grade, active, *, speed=.25, yaw_rate=.4, direction=1,
            fast=False, high=False, felt=False):
    foot = climb.Footing()
    q = wbc.q_for_height(wbc.TR-wbc.R)
    state = dict(yaw=0., pitch=-math.atan(grade), qF=q, qR=q, v=direction*speed,
                 w=yaw_rate, pos=np.array([0., 0., wbc.R*math.hypot(1., grade)]))
    if active:
        foot.approach_guard = dict(checks=0, lift_samples=0)
    foot.fast, foot.high = fast, high
    foot.felt[1] = float(felt)
    foot.look(state, field, direction)
    return foot


def survey():
    totals = Counter()
    groups = {}
    changed = []
    for grade, offset, rise, width, skew, blind, noise, speed, yaw in product(
            (-.1, 0., .1), (0., .04), (-.015, 0., .005, .008, .010, .012, .015, .023),
            (0., .08, .14), (-.45, 0., .45), (False, True), (0., .0015), (.12, .25, .30), (0., .5)):
        field = field_for(grade, offset, rise, width, skew, blind, noise)
        a, b = [observe(field, grade, enabled, speed=speed, yaw_rate=yaw) for enabled in (False, True)]
        category = 'blind' if blind else 'drop_or_level' if rise <= 0. else 'rise'
        key = (category, rise, speed, yaw)
        counts = groups.setdefault(key, Counter())
        for summary in (counts, totals):
            summary['pairs'] += 1
            summary['base_lift'] += int(a.up[0])
            summary['candidate_lift'] += int(b.up[0])
            summary['unlifted_rises'] += int(rise > 0. and not b.up[0])
        if (a.dist, a.low, a.edge, a.zt, a.up[1]) != (b.dist, b.low, b.edge, b.zt, b.up[1]):
            raise RuntimeError('independent detector or rear lift changed')
        if a.up[0] != b.up[0]:
            if a.up[0] or b.approach_guard != dict(checks=1, lift_samples=1):
                raise RuntimeError('lost an original lift or uncounted change')
            counts['added'] += 1
            totals[category + '_added'] += 1
            changed.append(dict(grade=grade, offset=offset, rise=rise, width=width, skew=skew, blind=blind,
                                noise=noise, speed=speed, yaw_rate=yaw))
    return dict(controller_sha256=hashlib.sha256(Path(climb.__file__).read_bytes()).hexdigest(),
                radius_m=wbc.TR, stand_m=climb.Footing.STAND, counts=totals, changed=changed,
                groups=[dict(category=k, rise=h, speed=v, yaw_rate=w, **counts)
                        for (k, h, v, w), counts in groups.items()])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    result = survey()
    opt.out.write_text(json.dumps(result, indent=2))
    print(result["counts"])
    raise SystemExit(int(not result["changed"] or result["counts"]["blind_added"]
                         or result["counts"]["drop_or_level_added"]))
