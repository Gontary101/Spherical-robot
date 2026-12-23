"""Recompute the wheel/frame contact sweep and recover PA12 strain, without the separate clearance and cold checks.
The optional JSON records every clamped force vector for independent mesh studies of the flexible ring.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import calc_room as C


def main(output, interfaces=False):
    pl = C.Frame().flex(C.STN)
    print(f"frame {len(pl.X)} nodes, {len(pl.st)} stations", flush=True)
    wheels = C.wheels()
    bad, extreme, loads = C.landings(pl, wheels)
    if len(loads) != 480:
        raise RuntimeError(f"expected 480 landings, got {len(loads)}")
    if output:
        data = dict(stations=np.asarray(pl.st).tolist(), cases=[dict(r, N=r["N"].tolist()) for r in loads])
        Path(output).write_text(json.dumps(data, allow_nan=False, default=lambda x: x.item()))
    if interfaces:
        import calc_body
        parts = list(calc_body.built(("wheel", "arm", "body"))[0].values())
        bad += C.behind(pl, extreme, C.solids(parts, behind_only=True))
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
    p.add_argument("--interfaces", action="store_true", help="check rear contact and cold force instead of nominal strain")
    args = p.parse_args()
    raise SystemExit(main(args.output, args.interfaces))
