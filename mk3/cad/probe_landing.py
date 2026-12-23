"""Recompute the wheel/frame contact sweep and recover PA12 strain, without the separate clearance and cold checks.
The optional JSON records every clamped force vector for independent mesh studies of the flexible ring.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import calc_room as C


def main(output, interfaces=False, clearance=False, combined=False):
    pl = C.Frame().flex(C.STN)
    print(f"frame {len(pl.X)} nodes, {len(pl.st)} stations", flush=True)
    wheels = C.wheels()
    bad, extreme, loads = C.landings(pl, wheels)
    if len(loads) != 480:
        raise RuntimeError(f"expected 480 landings, got {len(loads)}")
    if output:
        data = dict(stations=np.asarray(pl.st).tolist(), cases=[dict(r, N=r["N"].tolist()) for r in loads])
        Path(output).write_text(json.dumps(data, allow_nan=False, default=lambda x: x.item()))
    if combined:
        bad += C.strained(pl, loads)
        print(f"landing sweep and strain, {bad} below minimum", flush=True)
        clearance = True
    if interfaces or clearance:
        import calc_body
        parts = list(calc_body.built(("wheel", "arm", "body"))[0].values())
        sol = C.solids(parts, behind_only=not clearance)
        bad += C.behind(pl, extreme, sol)
        if clearance:
            other, plate = C.landed_room(extreme, pl, sol)
            bad += C.report("landing, other parts", other, where="deg on the body")
            bad += C.report("landing, rim and plate versus wheel", plate, C.METAL, where="deg on the body")
            print(f"including loaded clearance, {bad} below minimum")
            return int(bool(bad))
        print(f"landing sweep and rear contact, {bad} below minimum", flush=True)
        bad += C.hardest(pl, wheels[0])
        print(f"including cold transfer to the frame, {bad} below minimum")
        return int(bool(bad))
    bad += C.strained(pl, loads)
    print(f"landing sweep and strain only, {bad} below minimum")
    return int(bool(bad))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output")
    check = p.add_mutually_exclusive_group()
    check.add_argument("--combined", action="store_true", help="check nominal strain and loaded clearance in the same landing solution")
    check.add_argument("--clearance", action="store_true", help="check rear contact and loaded clearances instead of nominal strain")
    check.add_argument("--interfaces", action="store_true", help="check rear contact and cold force instead of nominal strain")
    args = p.parse_args()
    raise SystemExit(main(args.output, args.interfaces, args.clearance, args.combined))
