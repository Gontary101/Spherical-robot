"""Fixed-load comparison only. Recompute the coupled landings with calc_room.

Without a file, replay the four rounded loads printed for pitch 255 at b7a5db0.
With a room log, use the complete critical vector. Transfer by angular and
radial station, never by finite-element node number.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

import body as B
import calc_ring as R
import calc_room as C


def transfer(st, source):
    out = np.zeros(len(st))
    if source:
        data, = [json.loads(s.removeprefix("critical rim load ")) for s in Path(source).read_text().splitlines()
                 if s.startswith("critical rim load ")]
        for row, f in zip(data["stations"], data["inward_N"], strict=True):
            if f:
                # The actual min and max radius of the sampled nodes depend on the mesh.
                i, = [j for j, s in enumerate(st) if abs(row[2]-s[2]) < 1e-8 and
                      max(row[0], s[0]) < min(row[1], s[1])]
                out[i] += f
        np.testing.assert_allclose(out.sum(), sum(data["inward_N"]), atol=1e-8)
    else:
        for a, f in [(149, 18.), (161, 13.), (184, 10.), (172, 2.)]:
            i, = [j for j, s in enumerate(st) if round(math.degrees(s[2])) == a and s[0] >= 279]
            out[i] = f
    if not np.isfinite(out).all() or out.min() < 0 or out.sum() <= 0:
        raise ValueError("invalid load")
    return out


def main(args):
    screws = [B.pxz(B.R_RIM_NUT, a) for a in B.RIM_AT_ARCH] + [B.pxz(B.R_SCREW, a) for a in B.RIM_AT_PLATE]
    fine = []
    for r, a in args.focus:
        x, z = B.pxz(r, a)
        fine.append(((x, B.YP + B.T_WEB, z), args.local))
    ring = R.Ring(R.segments(), screws=screws, h=args.h, fine=fine).places(C.STN)
    print(f"local mesh targets {fine}")
    print(f"nut radius {B.R_RIM_NUT}, h {args.h}, {len(ring.X)} nodes, {len(ring.st)} stations")
    N = transfer(ring.st, args.log)
    peak, where = ring.strain(ring.bent(N))
    if not np.isfinite(peak) or peak <= 0:
        raise ArithmeticError("invalid strain")
    print(f"{'full vector' if args.log else 'rounded example'}, {N.sum():.4f} N, peak {peak:.5f}% at r {where[0]}, {where[1]} deg, allowed {R.ALLOW}%")
    return int(peak > R.ALLOW)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--h", type=float, default=4.)
    p.add_argument("--log")
    p.add_argument("--focus", type=float, nargs=2, action="append", default=[], metavar=("R_MM", "DEG"))
    p.add_argument("--local", type=float, default=.75)
    raise SystemExit(main(p.parse_args()))
