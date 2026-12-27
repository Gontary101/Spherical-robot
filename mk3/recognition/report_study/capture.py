"""Log the unmodified kinematic trial on previously inspected daytime development seeds only.

Run with PYTHONPATH pointing at mk3/recognition and GYRA_MK3_SNAPSHOT at
mk3/autonomy/tools/c6. No route changes and no access to the reserved seeds.
"""

import argparse
import hashlib
import json
import os
import platform
from pathlib import Path

DEV_SEEDS = (0, 1, 2, 3, 4, 5)
HORIZON = 120.0


def observations(p):
    """Whitelist the fields accessible to a real report decision. No simulator tags."""
    return [
        {
            "t": float(r["t"]),
            "xy": list(map(float, r["xy"])),
            "yaw": float(r["yaw"]),
            "side": int(r["side"]),
            "finds": [
                {
                    "cls": "ball",
                    "at": list(map(float, f["at"])),
                    "conf": float(f["conf"]),
                    "sd": float(f["sd"]),
                    "fit": f["fit"],
                }
                for f in r["finds"]
                if f["cls"] == "ball"
            ],
        }
        for r in p.get("pictures", ())
    ]


def transform(nav):
    if nav.p2m is not None and nav.sure is True:
        return list(map(float, nav.p2m))
    return None


def instrument(game, windows):
    """Tap only the original presentation, look and arrival callbacks."""
    begin, end, order = game._begin, game._end, game.mis.step
    active = None
    local_map = None
    history = []

    def step(p):
        nonlocal history
        now = float(p["t"])
        history = [f for f in history if f["t"] >= now - 8.0] + observations(p)
        cmd = order(p)
        if active is not None:
            current = transform(game.nav)
            active["continuous"] &= current is not None and game.nav.map is local_map
        return cmd

    def begin_step():
        nonlocal active, local_map
        result = begin()
        if game.i < len(game.steps) and game.steps[game.i]["place"] == "_ball":
            candidates = game.nav.seen.objects("ball")
            local_map = game.nav.map
            source = transform(game.nav)
            active = {
                "start": float(game.sim.t),
                "anchors": [[float(c[0]), float(c[1])] for c in candidates],
                "source": source,
                "continuous": source is not None and local_map is not None,
            }
        return result

    def end_step(ok, why=""):
        nonlocal active
        if active is not None:
            if game.steps[game.i]["place"] != "_ball":
                raise RuntimeError("look boundary mismatch")
            active.update(
                done=bool(ok),
                arrival=float(game.t1) if game.phase == "there" else None,
                now=float(game.sim.t),
                pictures=history,
                final=transform(game.nav),
            )
            windows.append(active)
            active = None
        return end(ok, why)

    game._begin, game._end, game.mis.step = begin_step, end_step, step


def provenance(trial):
    root = Path(trial.__file__).resolve().parents[1]
    names = [
        *(root / "recognition").glob("*.py"),
        root / "recognition/sensor.json",
        root / "recognition/clothes.json",
        *(root / "autonomy").glob("*.py"),
        *(root / "autonomy/tools/c6").rglob("*.py"),
        root / "demo/world/quarter.json",
        root / "demo/world/missions.json",
        root / "demo/campus.py",
        root / "demo/world/layout.py",
    ]
    return {
        str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(names)
    }


def run(seed):
    if type(seed) is not int or seed not in DEV_SEEDS:
        raise ValueError("development seeds 0 to 5 only")
    for flag in ("KEEP", "TRACE", "GYRA_OLD_WALKERS"):
        if flag in os.environ:
            raise ValueError(f"unset {flag}")
    import trial  # noqa: I001  Load the historical module with its original path setup first.
    import scipy
    import numba

    root = Path(trial.__file__).resolve().parents[1]
    if Path(os.environ["GYRA_MK3_SNAPSHOT"]).resolve() != root / "autonomy/tools/c6":
        raise ValueError("use the c6 snapshot")
    baseline, position = trial.run, trial.spot
    truth, windows = [], []

    def intercept(game, until, *args):
        instrument(game, windows)
        return baseline(game, HORIZON, *args)

    def label(*args):
        target = position(*args)
        truth.append(target.tolist())
        return target

    files = provenance(trial)
    trial.run, trial.spot = intercept, label
    try:
        outcome = trial.ball("with", "day", seed)
    finally:
        trial.run, trial.spot = baseline, position
    if len(truth) != 1 or files != provenance(trial):
        raise RuntimeError("source inputs changed or label missing")
    return {
        "scope": "daytime development prefix, unchanged policy",
        "seed": seed,
        "horizon": HORIZON,
        "windows": windows,
        "evaluation_only": {"at": truth[0], "baseline": outcome},
        "source": files,
        "versions": {
            "python": platform.python_version(),
            "numpy": trial.np.__version__,
            "scipy": scipy.__version__,
            "numba": numba.__version__,
            "mujoco": trial.mujoco.__version__,
            "machine": platform.machine(),
        },
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("seed", type=int, choices=DEV_SEEDS)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if args.output.exists():
        p.error("output already exists")
    data = run(args.seed)
    with args.output.open("x") as f:
        json.dump(data, f, allow_nan=False)
    print(
        "seed",
        args.seed,
        "completed look attempts",
        len(data["windows"]),
        "legacy",
        data["evaluation_only"]["baseline"]["found"],
        flush=True,
    )
