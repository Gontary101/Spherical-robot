"""Recompute the wheel/frame contact sweep and recover PA12 strain, without the separate clearance and cold checks.
The optional JSON records every clamped force vector for independent mesh studies of the flexible ring.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import calc_room as C


def main(output):
    pl = C.Frame().flex(C.STN)
    print(f"frame {len(pl.X)} nodes, {len(pl.st)} stations", flush=True)
    wheels = C.wheels()
    bad, _, loads = C.landings(pl, wheels)
    if len(loads) != 480:
        raise RuntimeError(f"expected 480 landings, got {len(loads)}")
    if output:
        data = dict(stations=np.asarray(pl.st).tolist(), cases=[dict(r, N=r["N"].tolist()) for r in loads])
        Path(output).write_text(json.dumps(data, allow_nan=False, default=lambda x: x.item()))
    bad += C.strained(pl, loads)
    print(f"landing sweep and strain only, {bad} below minimum")
    return int(bool(bad))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output")
    raise SystemExit(main(p.parse_args().output))
