"""Optional single-stop experiment on the isolated level street. Never selected by the filmed driver."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from envelope import CASES, DT, R, campus, drive, run, sources
from take import digest, require, write

CUT = 0.4  # m/s, before the final acceleration shoulder
TRIGGER = 0.02  # m/s mean excess speed during the plateau
LEAK = 0.8  # per second at zero reference
CASES_LOADED = {name: CASES[name] for name in ("nominal", "half", "heavy")}
for load in ("half", "heavy"):
    for seed in (42, 7):
        CASES_LOADED[f"{load}{seed}"] = {
            **CASES[load],
            "seed": seed,
            "mu": 0.5,
            "delay": 0.009,
        }


def forecast(distance, bias):
    """Remaining linear deceleration, then a two-second ramp to zero acceleration."""
    b, shoulder = drive.BRAKE, 2.0
    tail = CUT / b + shoulder / 2
    ideal = CUT**2 / (2 * b) + b * shoulder**2 / 24
    return distance + ideal + bias * tail


class Brake:
    """One brake event. The pilot observes wheel and pitch rates, never mass or motion truth."""

    def __init__(self, regulator):
        self.regulator = regulator
        self.area = self.duration = self.travel = 0.0
        self.forecast = None
        self.active = False

    def step(self, s, v, a, w):
        r = self.regulator
        if self.forecast is None:
            measured = R * (0.5 * (s["wl"] + s["wr"]) + s["pitch_rate"])
            if a <= -drive.BRAKE and v >= CUT:
                self.area += DT * (measured - v)
                self.duration += DT
            if v < CUT and self.duration > 0.0:
                self.forecast = forecast(self.travel, self.area / self.duration)
                self.active = bool(self.area > TRIGGER * self.duration)
            elif a < 0:
                self.travel += DT * measured
        if not self.active:
            return r.step(s, v, a, w)
        taper = max(0.0, 1.0 - max(v, 0.0) / CUT)
        r.distance_error *= math.exp(-LEAK * DT * taper)
        u = r.step(s, v, a, w)
        rates = np.array([s["wl"], s["wr"]])
        # Return the natural friction progressively at low speed. The plant stays unchanged.
        u[:2] -= taper**2 * r.friction[:2] * np.tanh(rates / 0.2)
        return u

    def summary(self):
        return {
            "active": self.active,
            "forecast_m": self.forecast,
            "mean_error_mps": self.area / self.duration if self.duration else None,
        }


def experimental_driver():
    pilot = drive.Driver()
    pilot.drive = Brake(pilot.drive)
    return pilot


def replay(folder):
    """Require the optional controller to reproduce every command of the unloaded take."""
    raw, rec = folder / "raw.npz", folder / "rolling.json"
    hashes = json.loads((folder / "checksums.json").read_text())
    require(
        hashes == {p.name: digest(p) for p in (raw, rec)},
        "recording or packet mismatch",
    )
    info = json.loads(rec.read_text())["info"]
    require(
        info["raw_sha256"] == hashes[raw.name] and info["source_sha256"] == sources(),
        "different take inputs",
    )
    pilot = experimental_driver()
    with np.load(raw, allow_pickle=False) as data:
        commands = np.array([pilot.step(packet) for packet in data["imu"]])
        require(commands.shape == (round(drive.DURATION / DT), 4), "incomplete replay")
        require(
            np.array_equal(commands, data["command"]),
            "changed empty controller command",
        )
    require(
        pilot.drive.forecast is not None and not pilot.drive.active, "empty brake gate"
    )
    return {"count": len(commands), "max_change_Nm": 0.0, **pilot.drive.summary()}


def study(out, cases):
    out.mkdir(exist_ok=True, parents=True)
    sources()
    street = campus.xml(
        [g for g in campus.geoms() if g["name"] == "street"], part="fixed"
    )
    results = {}
    for case in cases:
        pilot = experimental_driver()
        run(street, out, case, driver_factory=lambda p=pilot: p, **CASES_LOADED[case])
        report = json.loads((out / (case + ".json")).read_text())
        results[case] = {**pilot.drive.summary(), "failed": report["failed"]}
    write(out / "brakes.json", results)
    require(
        not any(r["failed"] for r in results.values()),
        "diagnostic failure, see brakes.json",
    )
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    modes.add_parser("replay").add_argument("folder", type=Path)
    sweep = modes.add_parser("study")
    sweep.add_argument("out", type=Path)
    sweep.add_argument("cases", nargs="+", choices=CASES_LOADED)
    args = parser.parse_args()
    print(replay(args.folder) if args.mode == "replay" else study(args.out, args.cases))
