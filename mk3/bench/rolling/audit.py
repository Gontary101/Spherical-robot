"""Reissue every command from the packets. Score the separate motion and load history."""

import argparse
import json
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace
import time

import numpy as np
from scipy.spatial.transform import Rotation

from take import HERE, MK3, MOTORS, RADIUS, X, Y, digest, drive, model, require, snapshot, sources, write
import arms
import filmspec as fs
import steps
import unseen

DT = drive.DT


def replay(z):
    driver = drive.Driver()
    estimates, targets, commands, cpu = [], [], [], []
    for packet in z["imu"]:
        before = time.process_time_ns()
        commands.append(driver.step(packet))
        cpu.append((time.process_time_ns() - before) / 1e6)
        estimates.append(driver.observed)
        targets.append(driver.reference)
    for k, data in (("command", commands), ("reference", targets), ("observed", estimates)):
        require(np.array_equal(z[k], data), f"{k} differs on sensor replay")
    require(np.array_equal(z["command"], z["applied"]), "torque clipping")
    return dict(
        count=len(commands),
        command_error=0.0,
        sensor_age_ms=float(1000 * (DT * np.arange(len(commands)) - z["imu"][:, 0]).max()),
        cpu_ms_p50_p95_p99=np.percentile(cpu, [50, 95, 99]).tolist(),
    )


def electrical(z):
    # Reconstruct the active model's per-step energy with post-step shaft speeds.
    tau = z["applied"]
    speed = z["post_speed"]
    require(np.array_equal(speed[:-1], z["velocity"][1:, 6:]), "motor speed discontinuity")
    motor = model.S.RS04
    copper = 1.5 * motor["R_line"] * (tau / motor["kt"]) ** 2
    work = tau * speed
    forward = np.maximum(work, 0.0)
    heat = np.maximum(-work, 0.0)
    power = (copper + forward).sum(axis=1)
    energy = np.cumsum(power * DT)
    require(np.allclose(energy, z["checks"][:, 0], rtol=0, atol=1e-8), "energy integration")
    # Apply C7's pack model from scratch. It uses pre-step speed for voltage and current limits.
    old = sys.path.copy()
    try:
        archived = runpy.run_path(str(MK3 / "autonomy/tools/c7/sim/model.py"))
    finally:
        sys.path[:] = old
    pack = SimpleNamespace(
        vbus=model.S.VBUS,
        voc=model.S.VBUS,
        rpack=archived["BATTERY"][2],
        tau=np.zeros(4),
        amps_max=0.0,
        aid=dict(zip(MOTORS, range(4))),
        d=SimpleNamespace(ctrl=np.zeros(4)),
    )
    min_v = pack.vbus
    for cmd, v, applied in zip(z["command"], z["velocity"][:, 6:], tau):
        pack.qd = dict(zip(MOTORS, v)).__getitem__
        archived["Robot"].apply(pack, cmd, 1.0)
        require(np.array_equal(pack.tau, applied), "C7 voltage affects motor torques")
        min_v = min(min_v, pack.vbus)
    return dict(
        energy_J=float(energy[-1]),
        energy_Wh=float(energy[-1] / 3600),
        copper_J=float(copper.sum() * DT),
        positive_work_J=float(forward.sum() * DT),
        negative_work_abs_J=float(heat.sum() * DT),
        peak_W=float(power.max()),
        min_bus_V=min_v,
        peak_current_A=pack.amps_max,
        identical_torques=True,
        peak_Nm=np.abs(tau).max(axis=0).tolist(),
        rms_Nm=np.sqrt((tau**2).mean(axis=0)).tolist(),
        peak_rpm=(np.abs(speed).max(axis=0) * 30 / np.pi).tolist(),
    )


def measure(z, info):
    p = z["position"]
    v = z["velocity"]
    n = len(p)
    t = np.arange(n) * DT
    require(
        n == round(drive.DURATION / DT) and all(np.isfinite(a).all() for k, a in z.items() if k != "names"),
        "incomplete trace",
    )
    require(
        np.array_equal(p[0, :3], [X, Y, 0.001 * model.S.R_FREE]) and not v[0].any(), "unexpected release state"
    )
    free = t >= 4.0
    cruise = (t >= drive.CRUISE) & (t < drive.SLOW)
    brake = t >= drive.SLOW
    end = t >= drive.DURATION - 1.0
    roll, pitch, yaw = Rotation.from_quat(np.roll(p[:, 3:7], -1, axis=1)).as_euler("xyz").T
    longitudinal = np.cos(yaw) * v[:, 0] + np.sin(yaw) * v[:, 1]
    planar = np.linalg.norm(v[:, :2], axis=1)
    excursion = np.unwrap(yaw) - yaw[0]
    gap = z["tip_gap"][free].min(axis=0)
    joint = p[:, -2:]
    air = float(arms.air(*joint.T).min())
    checks = z["checks"]
    require(
        air > 0 and not checks[:, 1].any() and np.all(checks[:, 3] == model.MAST["UP"]), "mast or arm clearance"
    )
    require(joint.min() >= arms.WAIT_OUT and joint.max() <= drive.wbc.QMAX, "arm travel")
    force = z["force"]
    normal = force[free, :2, 3]
    aux = force[:, 2:, 3]
    require(np.all(force[250, :, 3] > 0), "no initial wheel and tip support")
    require(normal.min() > 0 and not force[free, 2:].any() and gap.min() > 0, "lost two-wheel support")
    require(
        abs(longitudinal[cruise].mean() - drive.SPEED) < 0.05 and planar[end].max() < 0.02, "speed or final hold"
    )
    require(np.degrees(np.abs(excursion).max()) < np.degrees(0.05), "heading error")
    require(max(abs(pitch).max(), abs(roll).max()) < np.radians(3.0), "attitude")
    drift = float(checks[:, 2].max())
    half = info["street_lane"][3]
    side = float(np.abs(p[:, 0] - X).max())
    # Room to every initial solid. Expand for observed rigid displacement of loose objects.
    margin = min(half - side, p[:, 1].min() - (Y - 1.0), -p[:, 1].max()) - RADIUS - drift
    require(margin > 0, "lane boundary")
    friction = np.linalg.norm(force[free, :2, :2], axis=2) / force[free, :2, 2]
    require(np.isfinite(friction).all() and friction.max() < info["mu"], "required tangential support")
    settle = t[np.flatnonzero(planar >= 0.02)[-1] + 1]
    brake_idx = np.flatnonzero(brake)[0]
    xy = p[brake, :2]
    from_brake = xy - xy[0]
    return dict(
        cruise_mps=[float(fn(longitudinal[cruise])) for fn in (min, np.mean, max)],
        peak_mps=float(planar.max()),
        peak_pitch_deg=float(np.degrees(abs(pitch).max())),
        peak_roll_deg=float(np.degrees(abs(roll).max())),
        heading_excursion_deg=float(np.degrees(abs(excursion).max())),
        max_lateral_m=side,
        path_m=float(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum()),
        first_to_1_95_s=float(t[np.flatnonzero(longitudinal >= 1.95)[0]]),
        brake_command_s=drive.SLOW,
        at_brake_mps=float(longitudinal[brake_idx]),
        brake_forward_m=float(DT * np.maximum(longitudinal[brake], 0.0).sum()),
        brake_farthest_m=float(np.linalg.norm(from_brake, axis=1).max()),
        brake_reverse_m=float(-DT * np.minimum(longitudinal[brake], 0.0).sum()),
        below_0_02_until_end_s=float(settle),
        last_second_peak_mps=float(planar[end].max()),
        last_second_peak_pitch_deg=float(np.degrees(abs(pitch[end]).max())),
        initial_support_N=force[250, :, 3].tolist(),
        last_tip_support_s=float(t[aux.any(axis=1)][-1]),
        min_normal_N=normal.min(axis=0).tolist(),
        peak_normal_N=normal.max(axis=0).tolist(),
        lighter_share=float((normal.min(axis=1) / normal.sum(axis=1)).min()),
        peak_tangent_normal_ratio=float(friction.max()),
        min_tip_m=gap.tolist(),
        joint_range_rad=[float(joint.min()), float(joint.max())],
        arm_air_m=air,
        free_steps=int(free.sum()),
        drift_of_loose_solids_m=drift,
        lane_margin_m=float(margin),
        speed_estimate_rmse=float(np.sqrt(np.mean((longitudinal[free] - z["observed"][free, 0]) ** 2))),
        pitch_estimate_max_deg=float(np.degrees(abs(pitch - z["observed"][:, 1]).max())),
    )


def shot(out):
    fs.REC = str(out)
    fs.OUT = str(out / "film")
    F = fs.film(HERE / "shot.json")
    require(not F["missing"] and len(F["shots"]) == 1, "missing shot")
    s = F["shots"][0]
    require(s["speed"] == 1.0 and s["rec"] == "rolling" and s["scene"] == "campus", "wrong take")
    return F, s, fs.rec(s["rec"])


def recording(out, n):
    F, s, r = shot(out)
    require(
        not r["scrapes"] and r["touch"] and all(k.endswith(" / street") for k in r["touch"]), "unexpected touch"
    )
    require(not unseen.touches(s, r), "wall contact")
    require(r["forces"]["samples"] == n and len(r["t"]) == round(drive.DURATION * r["hz"]) + 1, "missing samples")
    require(not any(r["forces"]["over"].values()), "load excursion")
    require(all(v[2] <= fs.TIP_GIVES for k, v in r["touch"].items() if k.startswith("tip")), "tip penetration")
    require(not any(a > b for _, a, b, _ in steps.recording(r)), "trajectory jumps")
    for why in (fs.load_limits(r), fs.hasty(s, r), fs.claims(s, r)):
        require(not why, why)
    active = fs._released(str(MK3), ())
    candidate = fs._released(str(out / "candidate"), ())
    for k in ("law", "table", "masses"):
        require(candidate[k] == active[k], f"compiled model {k}")
    for k in ("law", "control", "masses"):
        require(candidate[k] == r[k], f"recorded {k}")
    solids = fs.solids(r["geoms"])
    require(solids in json.loads(Path(fs.SCENES).read_text())["campus"]["solids"], "campus solids")
    Q = fs.quantities(s, r)
    return dict(
        pressure=r["press"],
        forces=r["forces"],
        solids=solids,
        controller=r["control"],
        sample_count=len(r["t"]),
        selected_frames=s["n"],
        selected_speed_first_mps=float(Q["speed"][0]),
        selected_speed_end_max_mps=float(Q["speed"][-12:].max()),
        fit=fs.fit(s),
        storyboard_sha256=digest(HERE / "shot.json"),
    )


def audit(out):
    sig = json.loads((out / "checksums.json").read_text())
    for k in ("rolling.json", "raw.npz"):
        require(sig[k] == digest(out / k), f"changed {k}")
    snapshot(out / "candidate")
    info = json.loads((out / "rolling.json").read_text())["info"]
    require(
        info["raw_sha256"] == sig["raw.npz"] and info["source_sha256"] == sources(), "source or raw trace changed"
    )
    with np.load(out / "raw.npz", allow_pickle=False) as raw:
        data = {k: raw[k] for k in raw.files}
    motion = measure(data, info)
    print("motion", motion, flush=True)
    stats = recording(out, len(data["imu"]))
    print("recording", stats, flush=True)
    measured = replay(data)
    power = electrical(data)
    print("replay", measured, "motors", power, flush=True)
    write(
        out / "audit.json",
        dict(files=sig, rate_hz=1 / DT, motion=motion, recording=stats, commands=measured, motors=power),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    audit(p.parse_args().out.resolve())
