"""One continuous 52 s campus take from rest, with a sealed full-rate trace."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import sys

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
MK3 = HERE.parents[1]
sys.path[:0] = [
    str(p) for p in (HERE / "control", MK3, MK3 / "control", MK3 / "sim", MK3 / "demo", MK3 / "demo/film")
]
import campus
import model
import record
import rolling_driver as drive
import wbc

X, Y = -1.05, -45.5
RADIUS = 0.630
WHEELS = ("wheelL", "wheelR")
TIPS = ("tipF", "tipFi", "tipR", "tipRi")
MOTORS = (*WHEELS, "armF", "armR")
PACKAGE = "spec.py control/arms.py control/arm_air.npz control/wbc.py control/free_roll.py control/estimator.py sim/model.py sim/worlds.py sim/arm_shapes.json".split()
OTHER = "demo/campus.py demo/record.py demo/world/layout.py demo/world/quarter.py demo/world/quarter.json demo/world/shapes.json demo/world/settled.json autonomy/tools/c7/spec.py autonomy/tools/c7/sim/model.py".split()


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def write(p, obj):
    p.write_text(json.dumps(obj, indent=2, allow_nan=False, sort_keys=True) + "\n")


def require(ok, why):
    if not ok:
        raise ValueError(why)


def sources():
    files = {k: digest(MK3 / k) for k in PACKAGE + OTHER}
    files["bench/rolling/take.py"] = digest(HERE / "take.py")
    files["bench/rolling/control/rolling_driver.py"] = digest(HERE / "control/rolling_driver.py")
    require(
        files["sim/model.py"] == "976d8630e31e06911fccfe7f4522036804fa685550e297dc1772b928aa375459",
        "guided plant differs",
    )
    require(files["spec.py"] == files["autonomy/tools/c7/spec.py"], "different motor specification")
    require(not os.environ.get("GYRA_MK3_MASSES"), "external mass table")
    return files


def snapshot(folder, copy=False):
    for k in PACKAGE + ["control/rolling_driver.py"]:
        p = (HERE if k == "control/rolling_driver.py" else MK3) / k
        dest = folder / k
        if copy:
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(p, dest)
        require(digest(dest) == digest(p), f"changed candidate file {k}")


def obstacles(r):
    """World axis-aligned bounds of every collision solid except the robot and asphalt."""
    m, d = r.m, r.d
    ids = np.flatnonzero(
        (m.body_rootid[m.geom_bodyid] != r.bid["base"]) & (np.arange(m.ngeom) != m.geom("street").id)
    )
    R = d.geom_xmat[ids].reshape(-1, 3, 3)
    boxes = m.geom_aabb[ids]
    center = d.geom_xpos[ids] + (R @ boxes[:, :3, None]).squeeze(-1)
    ext = (np.abs(R) @ boxes[:, 3:, None]).squeeze(-1)
    return np.c_[center - ext, center + ext], [m.geom(i).name for i in ids]


def scene():
    G = campus.geoms()
    r = campus.robot(G, pos=(X, Y, 0.001 * model.S.R_FREE), masses=model.load_masses())
    m, d = r.m, r.d
    d.qpos[3:7] = [math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)]
    for arm in MOTORS[2:]:
        d.qpos[r.jq[arm]] = wbc.STOW + math.asin((wbc.R - wbc.TR) / wbc.L)
    mj.mj_forward(m, d)
    require(m.opt.timestep == drive.DT and r.mast == model.MAST["UP"], "unexpected model")
    boxes, names = obstacles(r)
    relevant = boxes[(boxes[:, 5] >= 0.0) & (boxes[:, 2] <= 1.1) & (boxes[:, 4] >= Y - 1) & (boxes[:, 1] <= 0.0)]
    free = float(np.maximum(relevant[:, 0] - X, X - relevant[:, 3]).min())
    require(free > RADIUS and Y - RADIUS > -48, "blocked reserved lane")
    return G, r, boxes, names, free


def contacts(r, index, street, root):
    d, m = r.d, r.m
    # Contact forces in world axes, plus the sum of compressive normals.
    loads = np.zeros((6, 4))
    f = np.empty(6)
    for j in np.flatnonzero(root[d.contact.geom].any(axis=1)):
        a, b = d.contact.geom[j]
        robot, wall = (a, b) if root[a] else (b, a)
        if d.contact.exclude[j] or d.contact.efc_address[j] < 0:
            continue
        require(wall == street and robot in index, f"unexpected contact {m.geom(a).name} {m.geom(b).name}")
        mj.mj_contactForce(m, d, j, f)
        loads[index[robot], :3] += (1 if robot == b else -1) * (d.contact.frame[j].reshape(3, 3).T @ f[:3])
        loads[index[robot], 3] += f[0]
    return loads


def run(out, seed):
    out.mkdir(parents=True)
    inputs = sources()
    snapshot(out / "candidate", True)
    G, r, boxes, names, free = scene()
    m, d = r.m, r.d
    index = {r.gid[g]: i for i, g in enumerate(WHEELS + TIPS)}
    root = m.body_rootid[m.geom_bodyid] == r.bid["base"]
    tips = [r.gid[g] for g in TIPS]
    street = m.geom("street").id
    shaft = [r.jv[g] for g in MOTORS]
    joint = [r.jq[g] for g in MOTORS]
    bodies = np.asarray(sorted({m.body(g["body"]).id for g in G if g.get("dyn")}))
    anchor = d.xpos[bodies].copy()
    axes = d.xmat[bodies].copy()
    radius = np.array(
        [
            max(np.linalg.norm(m.geom_pos[i]) + m.geom_rbound[i] for i in np.flatnonzero(m.geom_bodyid == b))
            for b in bodies
        ]
    )
    info = dict(
        take="rolling",
        seed=seed,
        modes=drive.MODES,
        street_lane=[X, Y, 0.0, free],
        heading_deg=90.0,
        fixed_mast_m=r.mast,
        kg=r.mass,
        mu=float(m.geom_friction[r.gid["wheelL"], 0]),
        observations=drive.FIELDS,
        source_sha256=inputs,
    )
    rec = record.Recorder(r, G, info=info)
    rec.tick(mast=r.mast)
    sensor = model.Sensors(r, seed)
    controller = drive.Driver()
    n = round(drive.DURATION / drive.DT)
    data = {
        name: np.zeros((n, k))
        for name, k in dict(
            imu=17,
            observed=7,
            reference=3,
            command=4,
            applied=4,
            position=11,
            velocity=10,
            post_speed=4,
            tip_gap=4,
            checks=4,
        ).items()
    }
    data["force"] = np.zeros((n, 6, 4))
    print("ready", info["kg"], info["mu"], free, n, flush=True)
    for i in range(n):
        sample = drive.packet(sensor.read())
        tau = controller.step(sample)
        data["imu"][i] = sample
        data["observed"][i] = controller.observed
        data["reference"][i] = controller.reference
        data["command"][i] = tau
        data["position"][i] = np.r_[d.qpos[:7], d.qpos[joint]]
        data["velocity"][i] = np.r_[d.qvel[:6], d.qvel[shaft]]
        r.apply(tau)
        r.step()
        data["applied"][i] = r.tau
        data["post_speed"][i] = d.qvel[shaft]
        data["force"][i] = contacts(r, index, street, root)
        data["tip_gap"][i] = d.geom_xpos[tips, 2] - m.geom_size[tips, 0]
        drift = (
            np.linalg.norm(d.xpos[bodies] - anchor, axis=1)
            + np.linalg.norm(d.xmat[bodies] - axes, axis=1) * radius
        )
        data["checks"][i] = [r.energy, r.arms_meet(), float(drift.max()), r.mast]
        rec.tick(mast=r.mast)
        if (i + 1) % 2500 == 0:
            print("step", i + 1, "xy", d.qpos[:2], "m/s", d.qvel[1], "J", r.energy, flush=True)
    require(not any(w.number for w in d.warning) and not r.refined, "warnings or subdivisions")
    require(inputs == sources(), "inputs changed during take")
    np.savez_compressed(out / "raw.npz", **data, boxes=boxes, names=np.array(names))
    info["raw_sha256"] = digest(out / "raw.npz")
    rec.save(str(out / "rolling.json"))
    write(out / "checksums.json", {k: digest(out / k) for k in ("raw.npz", "rolling.json")})
    print("recorded", rec.out["press"], rec.out["forces"], flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seed", type=int, default=1)
    args = p.parse_args()
    run(args.out.resolve(), args.seed)
