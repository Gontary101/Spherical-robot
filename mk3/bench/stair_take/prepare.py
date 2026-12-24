"""Materialize one isolated stair driver and screen it before a new campus take."""

import argparse
import hashlib
import json
import os
import re
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BENCH = HERE.parent
MK3 = BENCH.parent
sys.path.insert(0, str(BENCH))
import stair_transfer

PILOT = ("ctl.py", "ctlb.py", "grip.py", "stairs.py", "params.json")
MODEL = ("spec.py", "sim/model.py", "sim/arm_shapes.json", "sim/worlds.py")
AUX = ("cl.py", "fast.py", "roll.py", "ctld.py", "tables/cma1.npy", "tables/back.npy")
SCENE = (
    "demo/campus.py",
    "demo/record.py",
    "demo/world/layout.py",
    "demo/world/quarter.py",
    "demo/world/quarter.json",
    "demo/world/shapes.json",
    "demo/world/settled.json",
    "autonomy/play.py",
)
DT = 0.002


def need(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
    with path.open("x") as out:
        json.dump(data, out, sort_keys=True, allow_nan=False, indent=2)
        out.write("\n")


def inputs(driver):
    return {
        **{"driver/" + n: sha(driver / n) for n in PILOT + AUX},
        **{"mk3/" + n: sha(MK3 / n) for n in MODEL + SCENE},
    }


def resize(driver, mem):
    need(mem >= 110, "reserve 96:110 for the original estimator")
    for name in ("stairs.py", "roll.py"):
        path = driver / name
        text = path.read_text()
        need(
            text.count("np.zeros(110)") == 1 and "mem[96:110]" in text,
            "unexpected estimator layout",
        )
        path.write_text(text.replace("np.zeros(110)", f"np.zeros({mem})"))


def align_mast(driver):
    """The constructor already lifted the mast in the captured reference inertias."""
    path = driver / "roll.py"
    source = path.read_text()
    edits = [
        (
            "        if MAST>0.: m.body_ipos[b,2]+=.51*.12/m.body_mass[b]; m.body_inertia[b][:2]+=.51*(.37**2-.25**2)      # the mast is up",
            "        # Sim.base already includes the raised mast of Robot.__init__.",
        ),
        (
            "want[2]+=(.51*.12 if MAST>0. else 0.)-.14*p['load']",
            "want[2]-=.14*p['load']",
        ),
        ("        if MAST>0.: I[b,:2]+=.51*(.37**2-.25**2)", ""),
        ("-np.array([0.,0.,.51*.12/mb if MAST>0. else 0.])", ""),
    ]
    for old, new in edits:
        need(source.count(old) == 1, "unexpected mast code")
        source = source.replace(old, new)
    path.write_text(source)


def install(directory, ctl, ctlb, mem):
    need(bool(ctl) == bool(ctlb), "specify both controller files")
    directory.mkdir(parents=True)
    driver = stair_transfer.build(directory / "driver", support=True)
    if ctl:
        for src, name in ((ctl, "ctl.py"), (ctlb, "ctlb.py")):
            shutil.copyfile(src, driver / name)
    resize(driver, mem)
    align_mast(driver)
    for name in MODEL:
        shutil.copyfile(MK3 / name, driver / "mk3" / name)
    for name in ("ctl.py", "ctlb.py", "grip.py", "stairs.py"):
        # Literal out-of-range Numba writes can otherwise silently corrupt the estimator.
        text = (driver / name).read_text()
        indices = [int(i) for i in re.findall(r"\bmem\[\s*(\d+)\s*\]", text)]
        need(all(i < mem for i in indices), f"increase --mem for {name}")
    write(
        directory / "manifest.json",
        {
            "mem": mem,
            "variant": "custom" if ctl else "support",
            "sources": inputs(driver),
        },
    )
    return driver


def activate(directory):
    driver = directory / "driver"
    manifest = json.loads((directory / "manifest.json").read_text())
    need(
        inputs(driver) == manifest["sources"],
        "changed pilot, simulator, scene or load code",
    )
    need(
        all(sha(driver / "mk3" / n) == sha(MK3 / n) for n in MODEL), "stale simulation"
    )
    for key in [
        "GYRA_MK3_MASSES",
        "LOAD",
        "SKEW",
        "MU",
        "START",
        "RAW",
        "WEIGH",
        "VIEW",
        "TYREC",
        "CLUTCH",
        "BIAS",
        "BLIND",
        "GRIP",
        "STAY",
        "RECK",
        "JX",
        "JY",
        "JW",
        "JK",
        "JC",
        "STALE",
        "JS",
        "CX",
        "CY",
        "NOGO",
        "HOLDAT",
        "HOLD",
        "JUMP",
        "STIFF",
        "EDGE",
        "FLAT",
        "MAST",
        "SMALL",
        "SUB",
        "TIPC",
    ]:
        need(not os.environ.get(key), f"remove environment override {key}")
    os.environ.update(
        TREAD="best",
        N="7",
        NUMBA_NUM_THREADS="1",
        OPENBLAS_NUM_THREADS="1",
        MKL_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
        NUMBA_BOUNDSCHECK="1",
    )
    sys.path[:0] = [
        str(p)
        for p in (
            driver,
            MK3,
            MK3 / "sim",
            MK3 / "demo",
            MK3 / "demo/world",
            MK3 / "demo/film",
        )
    ]
    import layout
    import model
    import mujoco
    import numba
    import numpy
    import spec
    import worlds

    need(
        (mujoco.__version__, numba.__version__, numpy.__version__)
        == ("4.2.0", "0.68.1", "2.5.3"),
        "unexpected numerical libraries",
    )
    for module, path in (
        (model, "sim/model.py"),
        (spec, "spec.py"),
        (worlds, "sim/worlds.py"),
        (layout, "demo/world/layout.py"),
    ):
        need(Path(module.__file__).resolve() == MK3 / path, f"unexpected {path}")
    need(
        (layout.NSTEP, layout.RUN, layout.RISE, layout.STEP_R)
        == (7, 0.32, 0.9 / 7, 0.009),
        "unsurveyed stair dimensions",
    )
    return manifest


def screen(directory, seeds):
    activate(directory)
    import cl
    import layout as L
    import numpy as np
    import roll
    import stairs

    driver = directory / "driver"
    table = np.load(driver / "tables/cma1.npy")
    params = np.hstack(
        [roll.C.grow(table)[:, : roll.C.NP], np.repeat(roll.BACK[:1], 3, 0)]
    )
    need(
        np.array_equal(params, np.tile(stairs.parameters(), (3, 1))),
        "compiled and Python controller tables differ",
    )
    for seed in seeds:
        os.environ["MUR"] = ".6,.9" if 33800 <= seed < 34000 else ".66,.75"
        flight = roll.Flight(L.RISE, L.RUN, n=L.NSTEP, jitter=0.0, seed=seed)
        flight.sample(np.random.default_rng(seed), 1.0)
        params = flight.par.copy()
        flight.set(
            mass=flight.mass0,
            zc=flight.zc0,
            xc=0.0,
            mu=params["mu"],
            x=params["x"],
            y=params["y"],
            yaw=params["yaw"],
            load=0.0,
        )
        flight.par["cargo"] = 0.0
        b = flight.r.bid["base"]
        need(
            flight.m.body_ipos[b, 2]
            == flight.r.mast0[0] + flight.r.mast0[2] * roll.M.MAST["UP"],
            "mast applied more than once",
        )
        need(
            np.array_equal(flight.base[1], flight.m.body_inertia),
            "unexpected lift inertia",
        )
        result, _ = flight.run(table, T=80.0)
        need(np.isfinite(result).all(), "nonfinite compiled result")
        peaks, issues = cl.judge(result)
        data = {
            "seed": seed,
            "params": flight.par,
            "errors": flight.nb.tolist(),
            "peaks": peaks,
            "issues": issues,
            "X": flight.Xr.tolist(),
            "H": flight.Hr.tolist(),
            "compiled_base_ipos": flight.m.body_ipos[b].tolist(),
            "compiled_base_inertia": flight.m.body_inertia[b].tolist(),
            "result": result.tolist(),
            "manifest_sha256": sha(directory / "manifest.json"),
        }
        write(directory / f"screen-{seed}.json", data)
        print(
            seed,
            int(result[10]),
            issues,
            "friction",
            params["mu"],
            "duration",
            result[1],
            "s",
            flush=True,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("seeds", type=int, nargs="+")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--support", action="store_true")
    mode.add_argument("--ctl", type=Path)
    mode.add_argument("--existing", action="store_true")
    parser.add_argument("--ctlb", type=Path)
    parser.add_argument("--mem", type=int, default=110)
    args = parser.parse_args()
    folder = args.directory.resolve()
    if not args.existing:
        install(folder, args.ctl, args.ctlb, args.mem)
    elif args.ctlb or args.mem != 110:
        parser.error("--existing uses the fixed snapshot")
    screen(folder, args.seeds)
