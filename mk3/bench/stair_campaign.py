"""Reproduce the surveyed seven-step bench. Linux, pinned project Python.

    python mk3/bench/stair_campaign.py /tmp/new-flight --panel targets
    python mk3/bench/stair_campaign.py /tmp/new-suite --panel paired --workers 4

Create an isolated controller and save a JSON line per draw in results.jsonl.
The bench uses C6 collision geometry and a development inertia table.
"""
import argparse
from hashlib import sha256
import json
import multiprocessing
import os
from pathlib import Path
import sys

import stair_transfer

MASS = Path(__file__).with_name("stair_guided_mass.json").resolve()
MASS_DIGEST = "5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b"
PAIRED = ((33000, 123), (33200, 127), (33400, 127), (33600, 108), (33800, 143))
PANELS = {
    "targets": (33027, 33277, 33504, 30387),
    "paired": tuple(k for start, count in PAIRED for k in range(start, start + count)),
    "holdout": tuple(range(35000, 35200)),
}


def simulate(seed):
    if any(start <= seed < start + 200 for start in (30300, 33200, 33600)):
        os.environ["LOAD"] = "4"
    else:
        os.environ.pop("LOAD", None)
    os.environ["MUR"] = ".6,.9" if 33800 <= seed < 34000 else ".66,.75"
    flight = roll.Flight(.1286, .320, n=7, jitter=.005, seed=seed)
    flight.sample(np.random.default_rng(seed), 1.)
    params = flight.par.copy()
    cargo = params.pop("cargo")
    flight.set(**dict(params, mass=flight.mass0 + params["load"], zc=flight.zc0, xc=0.))
    flight.par["cargo"] = cargo
    result, _ = flight.run(table, T=80.)
    if not np.isfinite(result).all():
        raise ValueError(f"non-finite output for {seed}")
    peaks, issues = cl.judge(result)
    return dict(seed=seed, mass=flight.par["mass"], load=flight.par["load"], mu=flight.par["mu"],
                reason=int(result[10]), time=result[1], steps=int(result[0]), tries=int(result[11]),
                rollback=int(result[69]), issues=issues, **peaks)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--datum", action="store_true", help="run the previous controller as a control")
    parser.add_argument("--panel", choices=PANELS, default="targets")
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("workers must be positive")
    if sha256(MASS.read_bytes()).hexdigest() != MASS_DIGEST:
        raise ValueError("unexpected guided mass table")
    folder = stair_transfer.build(args.directory, datum=args.datum, support=not args.datum)
    os.chdir(folder)
    sys.path.insert(0, str(folder))
    os.environ.update(TREAD="best", N="7", NUMBA_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
                      OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    import numpy as np
    import mujoco
    import numba
    import roll
    import cl

    if (mujoco.__version__, numba.__version__, np.__version__) != ("4.2.0", "0.68.1", "2.5.3"):
        raise RuntimeError("expected mujoco 4.2.0, numba 0.68.1 and numpy 2.5.3")
    roll.M.MASS = roll.M.load_masses(str(MASS))
    table = np.load("tables/cma1.npy")
    seeds = PANELS[args.panel]
    simulate(seeds[0])  # compile once before forking
    with multiprocessing.get_context("fork").Pool(args.workers) as pool, open("results.jsonl", "x") as stream:
        for record in pool.imap(simulate, seeds):
            print(json.dumps(record, allow_nan=False), file=stream, flush=True)
