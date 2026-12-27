"""Check the released profile against its service variant on identical initial conditions."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

import brake
import rolling


def load(take, folder, driver):
    report = json.loads((folder / "audit.json").read_text())
    for name in ("raw.npz", "rolling.json"):
        take.require(take.digest(folder / name) == report["files"][name], "changed take")
    info = json.loads((folder / "rolling.json").read_text())["info"]
    take.require(info["raw_sha256"] == report["files"]["raw.npz"], "source mismatch")
    take.require(info["source_sha256"]["bench/rolling/control/rolling_driver.py"] == driver, "wrong pilot")
    take.require(report["commands"]["count"] == 26000 and report["commands"]["command_error"] == 0,
                 "missing replay")
    with np.load(folder / "raw.npz", allow_pickle=False) as archive:
        data = {k: archive[k] for k in archive.files}
    return info, report, data


def comparison(mk3, reference, service, output):
    sys.path.insert(0, str(mk3 / "bench/rolling"))
    import take
    import envelope

    take.snapshot(service / "candidate")
    need = take.require
    a, old, baseline = load(take, reference, rolling.DRIVER)
    b, new, trial = load(take, service, brake.DRIVER)
    need(b["source_sha256"] == take.sources(), "trial source")
    need(a["seed"] == b["seed"] and a["kg"] == b["kg"] == 35.686, "different launch")
    key = "bench/rolling/control/rolling_driver.py"
    need({**a["source_sha256"], key: brake.DRIVER} == b["source_sha256"], "other source changes")
    d = take.drive
    j = round(d.SLOW / d.DT)
    need(trial.keys() == baseline.keys(), "measurement fields differ")
    for k in trial:
        length = len(trial[k]) if k in ("boxes", "names") else j+1
        need(np.array_equal(baseline[k][:length], trial[k][:length]), "trial diverged before braking: " + k)

    # Reuse the optional reference governor's design allowance on the measured
    # pitch and speed. Report the resulting reserve as a sensitivity, not a proof.
    checks = envelope.Limits(d.Driver().drive)
    rows = []
    for z, report in ((baseline, old), (trial, new)):
        motion = report["motion"]
        p = z["position"]
        v = np.linalg.norm(z["velocity"][:, :2], axis=1)
        active = np.flatnonzero(z["reference"][:, 1] < -.001)
        minimum = float("inf")
        for i in active:
            speed, acc = z["reference"][i, :2]
            s = z["observed"][i]
            uncertainty = envelope.BIAS + .012*abs(s[5])
            lower = max(0., min(speed, s[0]) - .025)
            for theta in (0., s[4]-uncertainty, s[4]+uncertainty):
                minimum = min(minimum, checks.margin(theta, acc, lower)[0])
        distance = np.linalg.norm(p[j:, :2] - p[j, :2], axis=1)
        need(abs(distance.max()-motion["brake_farthest_m"]) < 1e-10, "excursion mismatch")
        peak_index = j+int(v[j:].argmax())
        # No regenerative credit. Count all negative shaft work separately.
        # The peak is the sum of adverse endpoint powers per axis at each tick.
        tau = z["applied"][j:]
        w0 = z["velocity"][j:, 6:]
        w1 = z["post_speed"][j:]
        negative_peak = np.maximum(0., np.maximum(-tau*w0, -tau*w1)).sum(axis=1)
        negative_work = d.DT*np.maximum(0., -.5*tau*(w0+w1)).sum(axis=0)
        rows.append(dict(files=report["files"], excursion_m=distance.max(),
            negative_shaft_peak_W=negative_peak.max(), negative_shaft_abs_J=negative_work.tolist(),
            peak_after_request_mps=v[peak_index], peak_after_s=(peak_index-j)*d.DT,
            distance_at_peak_m=distance[peak_index-j], brake_time_s=motion["below_0_02_until_end_s"]-d.SLOW,
            reverse_m=motion["brake_reverse_m"], steady_allowance_probe_Nm=minimum,
            driver_radius_m=take.RADIUS, axle_plus_radius_m=distance.max()+take.RADIUS))
    take.write(output, dict(seed=a["seed"], identical_through_s=j*d.DT, identical_rows=j+1,
        reference=rows[0], service=rows[1], excursion_reduction_m=rows[0]["excursion_m"]-rows[1]["excursion_m"],
        time_reduction_s=rows[0]["brake_time_s"]-rows[1]["brake_time_s"]))
    need(rows[1]["steady_allowance_probe_Nm"] >= envelope.MIN_MOMENT, "governor brake reserve")
    need(rows[1]["excursion_m"] < rows[0]["excursion_m"] and rows[1]["brake_time_s"] < rows[0]["brake_time_s"],
         "no shorter service stop")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mk3", type=Path)
    p.add_argument("reference", type=Path)
    p.add_argument("service", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    comparison(a.mk3.resolve(), a.reference, a.service, a.output)
