"""Simultaneous wheel and metal contacts. A diagnostic with the original 280 mm arm.

    python mk3/cad/probe_support.py --output loads.json [--relief]
    python mk3/cad/probe_rim.py --retain --sweep loads.json --focus 248 198 ...

The nut and wheel responses share one grid. The second command replays
the forces on a separate mesh. Neither command certifies loaded clearance.
"""
import argparse
import json
import math
from pathlib import Path
from unittest.mock import patch

import numpy as np

import body as B
import calc_body
import calc_room as C
import calc_ring as R
from flange_contact import Mixed
from plate_trim import Trim


def sweep(pl, loose, wheels, relief):
    np.testing.assert_allclose(loose.st, pl.st, rtol=0., atol=1e-5)
    np.testing.assert_allclose(loose.face, pl.face, rtol=0., atol=1e-5)
    # The reference flange grid extends over the old plate outline. Flag
    # any reaction in a bin that may include a removed patch of metal.
    angle = -np.degrees(np.arcsin(np.sin(loose.a)))
    possible = (loose.r >= 243. - 1e-6) & (angle >= 27. - 1e-6)
    suspect = np.array([relief and bool(possible[idx].any()) for idx in loose.metal], bool)
    sources, cases = [], []
    for H in wheels:
        H.G = C.rim(H, pl)
        support = Mixed(H.G, pl.ring.S, loose.W, loose.gap)
        for y in (107.5, 130., 142., 155., 190.):
            o = H.load(y, tuple(1500 * f for f in C.C.normal(y)), 0.)
            sources.append((H, y, dict(o, U=H.m.U.copy(), pk=H.m.pk.copy()), support))

    worst = 0.
    for turn in range(0, 360, 15):
        for H, y, o, support in sources:
            for M, h in ((C.I.M_ROBOT, C.C.DROP), (C.C.M_FULL, C.C.DROP_FULL)):
                q = C.stop(H, pl, y, M, h, math.radians(turn), o, support=support)
                worst = max(worst, float(q["support_N"][suspect].sum()))
                cases.append(dict(turn=turn, shell=H.lab, M=float(M), h=float(h), y=y, N=q["N"].tolist()))
        print(f"{turn} degrees, maximum {max(sum(c['N']) for c in cases[-20:]):.6f} N", flush=True)

    labels = {(c["turn"], c["shell"], c["M"], c["h"], c["y"]) for c in cases}
    if len(cases) != 480 or len(labels) != 480 or len(pl.st) != 87:
        raise RuntimeError("incomplete stock-layout sweep")
    return dict(stations=np.asarray(pl.st).tolist(), cases=cases, diagnostic=dict(
        support="simultaneous", arm_mm=C.R_EDGE, relief=relief, possible_trim_overlap_max_N=worst))


def run(output, relief):
    if output.exists():
        raise FileExistsError(output)
    draw = B.side_plate
    trim = Trim(B.R_PLATE) if relief else None
    with patch.object(B, "side_plate", lambda: draw(trim)):
        pl = C.Frame().flex(C.STN)
        joints = calc_body.built(("wheel", "arm", "body"))[1]
        loose = R.Ring(R.segments(), screws=R.screws(joints)).places(C.STN)
        data = sweep(pl, loose, C.wheels(), relief)
    text = json.dumps(data, allow_nan=False)
    with output.open("x") as f:
        f.write(text + "\n")
    print("Maximum force on potentially removed support", data["diagnostic"]["possible_trim_overlap_max_N"], "N")
    return int(data["diagnostic"]["possible_trim_overlap_max_N"] > 1e-7)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relief", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(run(args.output, args.relief))
