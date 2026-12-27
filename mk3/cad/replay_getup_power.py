"""Re-integrate the surveyed release at the lowest loaded voltage of its trace.

Run after the separate sensor replay in bench/getup/audit.py. Uses the pinned
guided harness supplied by --mk3, never the truth history for control.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np


def require(ok, why):
    if not ok:
        raise ValueError(why)


def replay(mk3, source, dest):
    sys.path.insert(0, str(mk3 / "bench/getup"))
    import take
    from snapshot import digest

    home = source / "snapshot"
    evidence = json.loads((source / "evidence.json").read_text())
    for name in ("getup.json", "survey.npz", "recovery.npz", "actual.npy"):
        require(digest(source / name) == evidence["files"][name], "source changed: " + name)
    require(digest(home / "manifest.json") == evidence["manifest"], "driver changed")
    t, _ = take.bootstrap(home)
    import audit_power
    import supply

    recording = json.loads((source / "getup.json").read_text())
    with np.load(source / "recovery.npz", allow_pickle=False) as z:
        u, w, v, missing = audit_power.trace(z)
        cmd = z["tau"]
    actual = np.load(source / "actual.npy", allow_pickle=False)
    require(len(u) == 4000 and actual.shape == (4000, 6) and cmd.shape == (4000, 5), "wrong sample count")
    require(np.isfinite(cmd).all(), "non-finite actuator request")
    require(np.array_equal(cmd[:, :4], u), "actuator saturates before current check")
    cfg = t.TAKES["getup"]
    require(not cfg.get("people") and not cfg.get("kick") and cfg["stowed"], "invalid setup")
    x, y, yaw = cfg["at"]
    reverse = recording["info"].get("fixture_reversed") is True
    if reverse:
        yaw += math.pi
    geoms = t.C.geoms()
    height = t.C.height(geoms)
    r = t.C.robot(geoms, pos=(x, y, .4), masses=t.model.load_masses())
    t.worlds.place(r, height, x, y, yaw, standing=False)
    angle = math.radians(recording["info"]["release_roll_deg"]) / 2
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    d = r.d
    d.qpos[3:7] = [cy*math.cos(angle), cy*math.sin(angle), sy*math.sin(angle), sy*math.cos(angle)]
    z0 = t.side_release(r.m, d, float(height(x, y)))
    require(z0 == recording["info"]["release_height_m"], "release height changed")
    require(not d.qvel[:6].any() and r.m.opt.timestep == take.DT == .002, "release is not from rest")
    rec = t.Recorder(r, geoms)
    # A single pessimistic voltage rules out any use of future measurements
    # to adapt the commands. Recheck this bound with the actual final speed.
    first = audit_power.screen(u, w, v, missing)
    r.vbus = first["minimum_V"]
    raw_wheels, filtered, tips, edges, arm_pos = [], [], [], [], []
    for i, request in enumerate(cmd):
        s = r.state()
        require(np.array_equal(actual[i], [*s["pos"], s["yaw"], s["v"], s["vz"]]), f"state mismatch at {i}")
        require(np.array_equal(w[i], [r.qd(n) for n in take.JOINTS]), f"speed mismatch at {i}")
        require(not d.xfrc_applied.any() and not d.qfrc_applied.any(), "external intervention")
        r.apply(request[:4], request[4])
        require(np.array_equal(r.tau, u[i]), f"low voltage changes torque at {i}")
        r.step()
        require(not r.refined_samples, "unexpected subdivision")
        _, _, wheels, forces, _, edge = rec._sample_contacts()
        rec.tick(mast=r.mast, s=s)
        raw_wheels.append(wheels)
        filtered.append(rec._load.copy())
        tips.append(forces)
        edges.append(edge)
        arm_pos.append([r.q("armF"), r.q("armR")])
    v[-1] = [r.qd(n) for n in take.JOINTS]
    check = audit_power.screen(u, w, v, False)
    require(check["minimum_V"] >= r.vbus, "final sample invalidates voltage bound")
    for field in ("press", "touch", "scrapes", "forces", "bodies", "t", "tau"):
        require(json.loads(json.dumps(rec.out[field])) == recording[field], "replay differs: " + field)
    require(not rec.out["scrapes"] and not t.FS.load_limits(rec.out), "load or contact criterion")
    shaft = np.maximum(0., np.maximum(u*w, u*v))
    power = supply.copper(u, t.model.S.RS04) + shaft
    total = supply.auxiliary()[0] + power.sum(axis=1)
    voltage = np.array([supply.discharge(p).voltage_v for p in total])
    current = (power + supply.DRIVER_IDLE_W) / voltage[:, None]
    dest.mkdir(parents=True, exist_ok=False)
    path = dest / "forces500.npz"
    np.savez_compressed(path, end_s=take.DT * (1 + np.arange(len(u))), wheel_N=raw_wheels,
                        wheel100_N=filtered, tips_N=tips, edge_N=edges, arm_rad=arm_pos,
                        torque_Nm=u, pre_rad_s=w, post_rad_s=v, bus_V=voltage, branch_A=current)
    report = dict(fixture_reversed=reverse, recording=evidence["files"]["getup.json"], manifest=evidence["manifest"],
                  raw_sha256=digest(path), minimum_voltage_replay=r.vbus, samples=len(u),
                  wheel_N=np.max(raw_wheels, axis=0).tolist(), wheel100_N=np.max(filtered, axis=0).tolist(),
                  arms_min_rad=np.min(arm_pos, axis=0).tolist(), arms_max_rad=np.max(arm_pos, axis=0).tolist(),
                  contacts=recording["touch"], electrical=check)
    (dest / "replay.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print("replayed", len(u), "steps at", r.vbus, "V, electrical violation", check["violation"])
    return int(check["violation"] or check["envelope_changed_steps"] > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mk3", type=Path, required=True)
    parser.add_argument("source", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    sys.exit(replay(args.mk3.resolve(), args.source.resolve(), args.dest))
