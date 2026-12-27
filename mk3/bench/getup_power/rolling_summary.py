"""Condense an audited 500 Hz run to 20 ms bins. Keep a digest of every full-rate input."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def summary(plant, run, output):
    # For the reserve calculation always use the physical inertias, including
    # when the recorded controller had a different private design table.
    sys.path.insert(0, str(plant / "bench/rolling"))
    import compare
    import take
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "cad"))
    import audit_power
    import supply

    audit = json.loads((run / "audit.json").read_text())
    checksums = json.loads((run / "checksums.json").read_text())
    rec = json.loads((run / "rolling.json").read_text())
    info = rec["info"]
    take.require(checksums == audit["files"] and info["raw_sha256"] == checksums["raw.npz"], "source changed")
    for name in ("rolling.json", "raw.npz"):
        take.require(digest(run / name) == checksums[name], "measurement digest")
    take.require(info["source_sha256"]["sim/model.py"] == digest(plant / "sim/model.py"), "physical model")
    take.require(not (plant / "sim/design.py").exists(), "use the physical model for reserve")
    take.require(audit["commands"]["count"] == 26000 and audit["commands"]["command_error"] == 0,
                 "missing 500 Hz replay")
    with np.load(run / "raw.npz", allow_pickle=False) as archive:
        z = {k: archive[k] for k in archive.files}
    dt = take.drive.DT
    take.require(dt == .002 and np.array_equal(z["applied"], z["command"]), "step or clipping")
    u, w, v, missing = audit_power.trace(z)
    check = audit_power.screen(u, w, v, missing)
    motor_w = supply.copper(u, take.model.S.RS04) + np.maximum(0., np.maximum(u*w, u*v))
    demand = motor_w.sum(axis=1) + supply.auxiliary()[0]
    voltage = np.array([supply.discharge(p).voltage_v for p in demand])
    current = (motor_w + supply.DRIVER_IDLE_W) / voltage[:, None]
    take.require(np.array_equal(current.max(axis=0), check["branch_peak_A"]), "branch reconstruction")
    p, rate = z["position"], z["velocity"]
    roll, pitch, yaw = Rotation.from_quat(np.roll(p[:, 3:7], -1, axis=1)).as_euler("xyz").T
    planar = np.linalg.norm(rate[:, :2], axis=1)
    longitudinal = np.cos(yaw)*rate[:, 0] + np.sin(yaw)*rate[:, 1]
    normal = z["force"][:, :2, 3]
    aux = z["force"][:, 2:, 3]
    moment = compare.recorded(run)
    output.mkdir(parents=True, exist_ok=False)
    history = output / "history.csv"
    with history.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("start_s x_m y_m reference_mps accel_mps2 longitudinal_mps planar_peak_mps "
                        "pitch_abs_deg roll_abs_deg min_L_N min_R_N max_tip_N min_gap_m "
                        "driver_L_A driver_R_A driver_F_A driver_B_A bus_min_V peak_W".split())
        for i in range(0, len(u), 10):
            j = slice(i, i + 10)
            row = [i*dt, *p[i, :2], *z["reference"][i, :2], longitudinal[i], planar[j].max(),
                   np.degrees(abs(pitch[j]).max()), np.degrees(abs(roll[j]).max()),
                   *normal[j].min(axis=0), aux[j].max(), z["tip_gap"][j].min(), *current[j].max(axis=0),
                   voltage[j].min(), demand[j].max()]
            writer.writerow([f"{x:.8f}" for x in row])
    take.write(output / "summary.json", dict(audit=audit, source=info, physical_masses=rec["masses"],
               history_sha256=digest(history), electrical=check, physical_reserves=moment))
    return int(check["violation"] or check["envelope_changed_steps"] > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plant", type=Path, required=True, help="ordinary physical model with matching mass table")
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.exit(summary(args.plant.resolve(), args.run.resolve(), args.output.resolve()))
