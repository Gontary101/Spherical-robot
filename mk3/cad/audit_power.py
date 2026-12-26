"""Offline screen of archived motor demands. No CAD or simulator needed."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys
import zipfile

import numpy as np

import branch_power
import supply
import wiring

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import spec  # noqa: E402

DT = .002


def trace(z):
    """Applied torques, speeds before/after, missing final speed flag."""
    if "motors" in z:  # bench/getup/take.py records pre-step speeds only.
        m = z["motors"]
        if m.ndim != 2 or m.shape[1] != 14:
            raise ValueError("unexpected recovery schema")
        u, w = m[:, 4:8], m[:, :4]
        return u, w, np.vstack((w[1:], w[-1:])), True
    if "applied" in z:  # bench/rolling/take.py
        u, w, v = z["applied"], z["velocity"][:, 6:], z["post_speed"]
        energy = z["checks"][:, 0]
    else:  # bench/stair_take/capture.py, with a passive joint between arm roots
        if float(z["dt"]) != DT:
            raise ValueError("unexpected step")
        indices = [6, 7, 8, 10]
        u, w = z["torque"], z["qvel"][:, indices]
        v = np.vstack((w[1:], z["final_qvel"][indices]))
        energy = z["energy"]
    if not np.array_equal(v[:-1], w[1:]):
        raise ValueError("speed discontinuity")
    watts = supply.copper(u, spec.RS04) + np.maximum(0., u * v)
    if energy.shape != (len(u),) or not np.allclose(energy, np.cumsum(watts.sum(axis=1) * DT), rtol=0, atol=1e-8):
        raise ValueError("energy mismatch, check channel order and step")
    return u, w, v, False


def screen(u, w, v, missing_last, packs=2):
    if (u.ndim != 2 or not len(u) or u.shape[1] != 4
            or any(x.shape != u.shape or not np.isfinite(x).all() for x in (u, w, v))):
        raise ValueError("expected finite rows of four motor channels")
    # Use the larger positive power at either end for each motor separately.
    motor_w = supply.copper(u, spec.RS04) + np.maximum(0., np.maximum(u * w, u * v))
    total_w = motor_w.sum(axis=1) + supply.auxiliary()[0]
    peak = supply.discharge(float(total_w.max()), packs)
    voltage = np.array([supply.discharge(p, packs).voltage_v for p in total_w])
    # Actuator electronics are already in the auxiliary total.
    branch = (motor_w + supply.DRIVER_IDLE_W) / voltage[:, None]
    over = (branch > wiring.MOTOR_PEAK_A).any(axis=1)
    # Match the pre-step test in Robot.apply. A single pack adds an 80 Nm ceiling.
    limit = 80. if packs == 1 else spec.RS04["T_peak"]
    bad_torque = np.abs(u) > limit + 1.e-9
    for i, j in zip(*np.where(u * w > 0)):
        available = spec.torque_limit(w[i, j] * 30 / math.pi, voltage[i])
        bad_torque[i, j] |= abs(u[i, j]) > available + 1.e-9
    return dict(samples=len(u), final_post_speed_missing=missing_last, packs=packs,
                requested_W=peak.demand_w, aggregate_ceiling_W=peak.ceiling_w,
                reserve_W=peak.reserve_w, minimum_V=peak.voltage_v, peak_A=peak.current_a,
                branch_peak_A=branch.max(axis=0).tolist(), branch_budget_A=wiring.MOTOR_PEAK_A,
                steps_over_branch=int(over.sum()), steps_over_torque=int(bad_torque.any(axis=1).sum()),
                violation=bool(peak.reserve_w < 0 or over.any() or bad_torque.any()),
                **branch_power.diagnostics(branch, total_w / voltage / packs, u, w, v, spec.RS04, packs, DT))


def campaign(archive, host, packs):
    """The campaign summaries expose simultaneous source power only."""
    best = None
    n = 0
    with archive.open(host + "/results.out.gz") as raw, gzip.GzipFile(fileobj=raw) as stream:
        for line in stream:
            row = json.loads(line)
            power = row["audit"]["source_peak_W"]
            if not math.isfinite(power) or power < 0:
                raise ValueError("invalid campaign peak")
            n += 1
            if best is None or power > best[0]:
                best = (power, row["label"], row["seed"])
    if not best:
        raise ValueError("empty campaign")
    peak = supply.discharge(best[0] + supply.auxiliary()[0], packs)
    return dict(host=host, records=n, packs=packs, label=best[1], seed=best[2],
                requested_W=peak.demand_w, aggregate_ceiling_W=peak.ceiling_w, reserve_W=peak.reserve_w,
                aggregate_only=True, violation=peak.reserve_w < 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--packs", type=int, choices=(1, 2), default=2)
    parser.add_argument("files", nargs="+", type=Path, help="raw.npz, recovery.npz or crest35 campaign zip")
    args = parser.parse_args()
    failed = False
    for path in args.files:
        with path.open("rb") as f:
            digest = hashlib.file_digest(f, "sha256").hexdigest()
        if path.suffix == ".zip":
            with zipfile.ZipFile(path) as a:
                rows = [campaign(a, host, args.packs) for host in "BC"]
        else:
            with np.load(path, allow_pickle=False) as z:
                rows = [screen(*trace(z), packs=args.packs)]
        for row in rows:
            print(json.dumps(dict(file=path.name, sha256=digest, **row), allow_nan=False))
            failed |= row["violation"]
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
