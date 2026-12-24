"""Recheck planar hold, IMU error and steady reserves using the retained campus and diagnostic histories."""

import argparse
import json
from pathlib import Path

import numpy as np
from envelope import DT, Limits, R, drive
from scipy.spatial.transform import Rotation
from take import digest, require, write


def compare(t, xy, pitch, observed, acceleration, margins):
    # The final second spans 500 intervals of the stored positions.
    require(len(t) >= 501 and np.isfinite(margins).all(), "incomplete samples")
    free = t >= 4
    planar = np.linalg.norm(np.diff(xy, axis=0), axis=1) / DT
    active = np.flatnonzero(planar >= 0.02)
    hold = float(t[active[-1] + 1]) if len(active) else 0.0
    report = {
        "last_second_planar_mps": float(planar[-500:].max()),
        "last_motion_s": hold,
        "pitch_error_deg": float(np.degrees(abs(pitch[free] - observed[free]).max())),
        "peak_estimate_deg": float(np.degrees(abs(observed[free]).max())),
    }
    for sign, phase in [(1, "accel"), (-1, "brake")]:
        mask = free & (acceleration * sign > 0.001)
        if mask.any():
            report[f"min_{phase}_equiv_N"] = float(
                margins[mask, int(sign > 0)].min() / R
            )
    return report


def recorded(folder):
    raw = folder / "raw.npz"
    require(
        digest(raw) == json.loads((folder / "checksums.json").read_text())[raw.name],
        "trace mismatch",
    )
    with np.load(raw) as z:
        p = z["position"]
        v = z["velocity"]
        a = z["reference"][:, 1]
        estimate = z["observed"][:, 1]
    require(len(p) == round(drive.DURATION / DT), "length")
    _, pitch, yaw = Rotation.from_quat(np.roll(p[:, 3:7], -1, axis=1)).as_euler("xyz").T
    speed = np.cos(yaw) * v[:, 0] + np.sin(yaw) * v[:, 1]
    bounds = Limits(drive.Driver().drive)
    margins = np.array([bounds.margin(u, f, s) for u, f, s in zip(pitch, a, speed)])
    return compare(DT * np.arange(len(p)), p[:, :2], pitch, estimate, a, margins)


def diagnostic(path):
    report = json.loads(path.with_suffix(".json").read_text())
    with np.load(path) as z:
        a = z["samples"]
        names = str(z["fields"]).split()
    require(
        names[16:] == ["slo", "shi", "observed_pitch"] and np.isfinite(a).all(),
        "trace format",
    )
    require(np.array_equal(a[:, 0], np.arange(len(a)) * DT), "clock discontinuity")
    result = compare(a[:, 0] + DT, a[:, 1:3], a[:, 4], a[:, 18], a[:, 14], a[:, 16:18])
    for key in ("min_accel_equiv_N", "min_brake_equiv_N"):
        if key in report:
            require(abs(result[key] - report[key]) < 1e-10, "reserve mismatch")
    result["failed"] = report["failed"]
    if not result["failed"]:
        require(
            len(a) == round(drive.DURATION / DT) and report["stop"] is not None,
            "unfinished profile",
        )
        require(abs(a[:, 12]).max() == 0.0, "clipping")
        if result["last_second_planar_mps"] >= 0.02:
            result["failed"] = "planar hold"
    return result


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("take", type=Path)
    args.add_argument("out", type=Path)
    args.add_argument("study", nargs="+", type=Path)
    opt = args.parse_args()
    reports = {"recorded": recorded(opt.take)}
    for directory in opt.study:
        traces = sorted(directory.glob("*.npz"))
        require(traces, "missing diagnostic records")
        for path in traces:
            require(path.stem not in reports, "duplicate case")
            reports[path.stem] = diagnostic(path)
    write(opt.out, reports)
