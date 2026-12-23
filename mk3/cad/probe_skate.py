"""Compare the outer front skate candidate with the original moulded profile.

Use --baseline DIR with the original f92753b torus-loads.json and torus-contact.log.
Use --coupled on a machine that can solve the frame (about 40 GB). This repeats
the 480 coupled landings with the current arm mass and checks the free slack
at each tread station, before any skate reaction. This is a geometry screen.
It does not qualify the revised tyre, its bond, its mass or the robot.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import arm as A
import calc_room as C
import wheel as W
from tri import tri


relieved = A.outer_tread


def footprint(tread, stations, tree=None):
    """Match solids() and behind() for the positive-y stationary front skate."""
    q, angles, _ = C.fine(*tri(tread.moved(A.at(1)), .1), .6, tree)
    angles = np.round(angles / 3) * 3
    r, y = (np.round(q / .2) * .2).T
    out = {}
    for i, (p, t, ang, h) in enumerate(stations):
        mask = ((r > p - 1) & (r < t + 1) & (r > C.calc_ring.R_PLATE)
                & (y > 48) & (y < 60.2)
                & (abs((angles - math.degrees(ang) + 180) % 360 - 180)
                   <= math.degrees(h) + 1.5))
        if mask.any():
            out[i] = float(60 - y[mask].max())
    if not out:
        raise RuntimeError("no stations at the tread")
    return out


def compare(stations):
    core, stock, _, _ = A.skate_parts()
    new, housing = relieved(), A.tip_housing()
    if (not new.isValid() or len(new.Solids()) != 1
            or new.cut(stock).Volume() > 1e-5 or new.intersect(core).Volume() > 1e-5):
        raise RuntimeError("invalid profile, added volume or interference with core")
    print(f"stock / relieved volume {stock.Volume():.2f} / {new.Volume():.2f} mm3")
    print(f"stock / relieved housing distance {stock.distance(housing):.4f} / {new.distance(housing):.4f} mm")
    print(f"stock moved inward 1 mm, housing distance {stock.translate((0, -1, 0)).distance(housing):.4f} mm")
    # solids() prunes triangles far from the wheel. The single stop strip
    # is a subset of its search tree. Keeping only those neighbours can
    # only INCREASE stock gaps. Omitting pruning can only REDUCE new gaps.
    strip = W.stop_strip().rotate(A.Vector(0, 0, 0), A.Vector(0, 1, 0), W.PHASE)
    subset = cKDTree(C.grid(C.fine(*tri(strip, .1), 3.)[0], 1.))
    old = footprint(stock, stations, subset)
    new_g = footprint(new, stations)
    if not new_g.keys() <= old.keys():
        raise ValueError("cannot bound every new station from the reference")
    print("station     stock <= mm    relieved >= mm    gain >= mm")
    for i in sorted(new_g):
        print(f"{i:7d} {old[i]:15.2f} {new_g[i]:17.2f} {new_g[i] - old[i]:13.2f}")
    return old, new_g


def baseline(directory):
    files = {"torus-loads.json": "0f4131cbf639812b6b77c7c686788cb1787623f72b550cf426c567d28ec3f667",
             "torus-contact.log": "ec8b81a6057eeb0df4039403f4fde108a6e079657cf887e6b6b47c744768902a"}
    for f, h in files.items():
        if hashlib.sha256((directory / f).read_bytes()).hexdigest() != h:
            raise ValueError(f"{f} differs from the f92753b reference")
    data = json.loads((directory / "torus-loads.json").read_text())
    old, new = compare(data["stations"])
    # The reference log reports max(bend - old_gap) rounded to 2.635 mm.
    # Increase by half the last digit to bound the unrounded value.
    lower = min(new[i] - old[i] for i in new) - 2.6355
    print(f"f92753b selected loads only, lower bound on new tread slack {lower:.4f} mm")
    return int(lower <= 0)


def coupled(pl=None):
    if pl is None:
        pl = C.Frame().flex(C.STN)
    _, gaps = compare(pl.st)
    idx = np.array(sorted(gaps))
    free = np.array([gaps[k] for k in idx])
    count, minimum = 0, (float("inf"),)
    for H in C.wheels():
        H.G = C.rim(H, pl)
        for y in (107.5, 130., 142., 155., 190.):
            o = H.load(y, tuple(1500 * f for f in C.C.normal(y)), 0.)
            o = dict(o, U=H.m.U.copy(), pk=H.m.pk.copy())
            for turn in range(0, 360, 15):
                for M, h in ((C.I.M_ROBOT, C.C.DROP), (C.C.M_FULL, C.C.DROP_FULL)):
                    r = C.stop(H, pl, y, M, h, math.radians(turn), o)
                    slack = free - r["bend"][idx]
                    if not np.isfinite(slack).all():
                        raise ArithmeticError("nonfinite slack")
                    j = int(slack.argmin())
                    minimum = min(minimum, (float(slack[j]), int(idx[j]), turn, y, H.lab, M, h))
                    count += 1
    if count != 480:
        raise RuntimeError(f"expected 480 landings, got {count}")
    print("480 nominal load cases, minimum slack mm, station, pitch, |y|, shell, mass, height", minimum)
    return int(minimum[0] <= 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--baseline", type=Path)
    mode.add_argument("--coupled", action="store_true")
    args = parser.parse_args()
    raise SystemExit(baseline(args.baseline) if args.baseline else coupled())
