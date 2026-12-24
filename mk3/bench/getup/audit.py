"""Reproduce the observed commands from sensor packets, then audit the unedited recording."""

import argparse
import json
import math
from pathlib import Path
import time
import tempfile

import numpy as np

from snapshot import MK3, build, check, digest
from take import DT, SURVEY, bootstrap, write


def require(test, reason):
    if not test:
        raise ValueError(reason)


def replay(t, path, start, lag, prior=None, features=None):
    """Use only the emitted IMU/encoder and LiDAR/stereo fields to regenerate commands."""
    import getup_match
    from recovery_sensor import Driver, preflight

    with np.load(path, allow_pickle=False) as z:
        packets = z["imu"]
        count = round(t.TAKES["getup"]["T"] / DT) if prior is not None else SURVEY
        require(packets.shape == (count, 17), "incomplete IMU history")
        frames = {k + str(i): z[k + str(i)] for i in range(start, start + count, 50) for k in "LFB"}

        def frame(i):
            return tuple(frames[k + str(i)] for k in "LFB") if i % 50 == 0 else None

        match = None
        if prior is not None:
            pose, match = preflight(prior, packets[0], frame(start), features)
            driver = Driver(t.LL.LowLevel(), prior, pose, lag)
        else:
            driver = Driver(t.LL.LowLevel())
        predictions = []
        commands = []
        costs = []
        for i, sample in enumerate(packets, start):
            before = time.process_time_ns()
            demand = driver.step(i, sample, frame(i))
            costs.append((time.process_time_ns() - before) * 1e-6)
            commands.append([*demand, driver.ll.mast])
            s = driver.s
            predictions.append([*s["pos"], s["yaw"], s["v"], s["vz"]])
        commands = np.asarray(commands)
        predictions = np.asarray(predictions)
        # Motor targets and estimated states are compared only after reconstruction.
        require(np.array_equal(commands, z["tau"]), "commands differ from packet replay")
        require(np.array_equal(predictions, z["estimated"]), "odometry differs from packet replay")
        verify_electrical(t, z["motors"], commands)
        if prior is None:
            features = getup_match.survey_cloud(dict(imu=packets, estimated=predictions, **frames))
        scan = (np.arange(count) >= driver.lag) & ((np.arange(count) - driver.lag) % 50 == 0)
        times = np.asarray(costs)
        report = dict(
            command_count=count,
            max_command_error=0.0,
            min_bus_V=float(z["motors"][:, 12].min()),
            max_drop_V=float(t.model.S.VBUS - z["motors"][:, 12].min()),
            peak_current_A=float(z["motors"][:, 13].max()),
            cpu_ms_p50_p95_map=np.percentile(times[scan], [50, 95]).tolist(),
            cpu_ms_p50_p95_control=np.percentile(times[~scan], [50, 95]).tolist(),
        )
    return driver, features, report, match


def verify_electrical(t, motors, commands):
    from types import SimpleNamespace
    from take import JOINTS, pack_model

    apply, limits = pack_model()
    require(motors.shape == (len(commands), 14) and np.isfinite(motors).all(), "invalid motor samples")
    pack = SimpleNamespace(
        vbus=t.model.S.VBUS,
        voc=t.model.S.VBUS,
        rpack=limits,
        tau=np.zeros(4),
        amps_max=0.0,
        aid={k: i for i, k in enumerate(JOINTS)},
        d=SimpleNamespace(ctrl=np.zeros(4)),
    )
    for row, cmd in zip(motors, commands):
        pack.qd = dict(zip(JOINTS, row[:4])).__getitem__
        apply(pack, cmd[:4], cmd[4])
        require(
            np.array_equal(row[4:8], pack.tau)
            and np.array_equal(row[8:12], pack.tau)
            and pack.vbus == row[12]
            and pack.amps == row[13],
            "C7 bus or output differs",
        )


def envelope(t, r, out):
    """Conservative swept discs over the complete sample, processing and holding interval."""
    from stack import CELL

    info = r["info"]
    survey = info["survey"]
    truth = np.load(out / "actual.npy", allow_pickle=False)
    with np.load(out / "recovery.npz", allow_pickle=False) as z:
        estimates = z["estimated"]
    require(truth.shape == estimates.shape and np.isfinite(truth).all(), "incomplete scoring history")
    require(len(truth) == r["forces"]["samples"], "physics history length")
    az = math.radians(survey["heading_deg"])
    c, s = math.cos(az), math.sin(az)
    xy = (truth[:, :2] - t.TAKES["getup"]["at"][:2]) @ np.array([[c, -s], [s, c]])
    unfold = next(a for a, m in info["modes"] if m == "unfold")
    delay = survey["lag_ms"] * 0.001
    maps = info["mapped"]
    require(len(maps) == len(range(round(delay / DT), len(truth), 50)), "missing map delivery")
    intervals = []
    if delay:
        intervals.append((0.0, delay, survey["match"]["pose"][:2], survey["match"]["around"]))
    for i, packet in enumerate(maps):
        start = i * 0.1
        require(
            abs(packet["t"] - SURVEY * DT - start) < 1e-8 and abs(packet["delivery"] - packet["t"] - delay) < 1e-8,
            "wrong scan age or cadence",
        )
        intervals.append((start, start + delay + 0.1, packet["xy"], packet["around"]))
    minimum = {"folded": math.inf, "extended": math.inf}
    for start, end, center, around in intervals:
        segment = xy[round(start / DT) : round(end / DT) + 1]
        reach = float(np.linalg.norm(segment - center, axis=1).max())
        extended = end >= unfold - 0.005
        radius = 0.630 if extended else 0.316
        kind = "extended" if extended else "folded"
        minimum[kind] = min(minimum[kind], around - radius - reach - 0.005 - CELL * math.sqrt(2))
    require(all(0 <= v < math.inf for v in minimum.values()), f"insufficient mapped clearance {minimum}")
    return dict(
        margin_m=minimum,
        max_error_m=float(np.linalg.norm(xy - estimates[:, :2], axis=1).max()),
        max_yaw_error_deg=float(
            np.rad2deg(abs(np.angle(np.exp(1j * (truth[:, 3] - az - estimates[:, 3]))))).max()
        ),
    )


def recording(t, out, home):
    import unseen

    fs = t.FS
    fs.REC = str(out)
    r = fs.rec("getup")
    fs_plan = fs.film()
    shot = next(s for s in fs_plan["shots"] if s["id"] == "getup")
    require(shot["rec"] == "getup", "wrong recording selected")
    require(
        not r["info"].get("assumed_recovery_clearance") and not r["info"].get("candidate_mass_file"),
        "assumed clearance or external masses",
    )
    active = fs._released(str(MK3), ())
    candidate = fs._released(str(home), ())
    for k in ("masses", "table", "law"):
        require(candidate[k] == active[k], f"candidate vs active {k}")
    for k in ("masses", "law"):
        require(candidate[k] == r[k], f"recording {k}")
    require(
        {"lowlevel.py", "recover.py", "capture_filter.py", "getup_match.py", "recovery_sensor.py"}
        <= r["control"].keys(),
        "missing driver fingerprints",
    )
    require(all(candidate["control"].get(k) == v for k, v in r["control"].items()), "controller fingerprint")
    require(
        fs.solids(r["geoms"]) in json.loads(Path(fs.SCENES).read_text())["campus"]["solids"],
        "different campus solids",
    )
    require(
        not r["scrapes"] and r["touch"] and all(k.endswith(" / pavement_s") for k in r["touch"]),
        "off-pavement contact",
    )
    require(
        all(
            depth <= (fs.TIP_GIVES if k.startswith("tip") else 0.001)
            for k, (_, _, depth) in r["touch"].items()
            if not k.startswith(("wheel", "cap"))
        ),
        "excessive contact depth",
    )
    require(not unseen.touches(shot, r), "old wall contact")
    require(not any(a > b for _, a, b, _ in t.steps.recording(r)), "trajectory exceeds recorded speed")
    for why in (fs.load_limits(r), fs.claims(shot, r), fs.hasty(shot, r)):
        require(not why, why)
    Q = fs.quantities(shot, r)
    times = fs.rec_time(fs_plan, shot, np.arange(shot["n"]))
    require(times[0] >= 0 and times[-1] <= r["t"][-1], "shot overrun")
    require(r["info"]["modes"][-1][1] == "drive" and np.all(Q["stands"][-12:]), "not standing")
    return r, dict(
        modes=r["info"]["modes"],
        pressure=r["press"],
        peaks=r["forces"]["peaks"],
        over=r["forces"]["over"],
        frames=shot["n"],
        time_s=times[[0, -1]].tolist(),
        lean_deg=Q["lean"][[0, -1]].tolist(),
        pitch_deg=[Q["pitch"].min(), Q["pitch"].max()],
        fit=fs.fit(shot),
        storyboard_controller=shot["controller"],
    )


def verify(out):
    home = out / "snapshot"
    signature = check(home)
    # Verify a clean build before importing anything from the recording.
    with tempfile.TemporaryDirectory() as tmp:
        require(build(Path(tmp) / "snapshot") == signature, "snapshot differs from clean build")
    evidence = json.loads((out / "evidence.json").read_text())
    require(evidence["manifest"] == signature, "incorrect candidate manifest")
    for k in ("getup.json", "actual.npy", "survey.npz", "recovery.npz"):
        require(evidence["files"][k] == digest(out / k), f"changed {k}")
    t, _ = bootstrap(home)
    r, checks = recording(t, out, home)
    survey = r["info"]["survey"]
    require(
        survey["manifest"] == signature
        and survey["prior_sha256"] == digest(out / "survey.npz")
        and survey["recovery_sha256"] == digest(out / "recovery.npz"),
        "wrong source or packets",
    )
    lag = survey["lag_ms"] // 2
    require(lag * 2 == survey["lag_ms"], "fractional delay")
    clearance = envelope(t, r, out)
    print("motion", checks, "clearance", clearance, flush=True)
    prior, p, first, _ = replay(t, out / "survey.npz", 0, 0)
    driver, _, second, match = replay(t, out / "recovery.npz", SURVEY, lag, prior.nav, p)
    require(json.loads(json.dumps(driver.logs)) == r["info"]["mapped"], "map history differs")
    require(all(survey["match"][k] == v for k, v in match.items()), "registration differs")
    require(check(home) == signature, "candidate changed during audit")
    report = dict(
        manifest=signature,
        measurement_hashes=evidence["files"],
        motion=checks,
        clearance=clearance,
        survey=first,
        recovery=second,
        preflight=match,
    )
    write(out / "audit.json", report)
    print("verified simulation", second, flush=True)


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path)
    verify(args.parse_args().out.resolve())
