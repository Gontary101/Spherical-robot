"""Export paired station fields and check assembly clearances for extreme loads."""
import argparse
import json
from pathlib import Path

import numpy as np

import calc_body
import calc_room as C


def main(output):
    pl = C.Frame().flex(C.STN)
    print("frame", len(pl.X), len(pl.st), flush=True)
    bad, extreme, loads = C.landings(pl, C.wheels(), keep_fields=True)
    if len(loads) != 480:
        raise ValueError("incomplete landing sweep")
    data = dict(stations=np.asarray(pl.st), rr=pl.rr, cases=loads)
    output.write_text(json.dumps(data, allow_nan=False, default=lambda a: a.tolist()))
    print("landing", bad, "extremes", len(extreme), flush=True)
    parts = list(calc_body.built(("wheel", "arm", "body"))[0].values())
    sol = C.solids(parts)
    bad += C.behind(pl, extreme, sol)
    other, plate = C.landed_room(extreme, pl, sol)
    bad += C.report("landing, other parts", other, where="deg on the body")
    bad += C.report("landing, rim and plate versus wheel", plate, C.METAL, where="deg on the body")
    print("total flagged", bad)
    return int(bool(bad))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    raise SystemExit(main(parser.parse_args().output))
