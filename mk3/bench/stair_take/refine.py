"""Refine short contact events at fixed, previously applied motor commands.

A local numerical sensitivity test. Never substitutes for closed-loop capture.
Start every branch from an exact, *advanced* MuJoCo state, including warm
start and sleep state. Recheck the reference along the way and check every
original force sample in the native branch. Only for the empty stair lane.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from capture import contacts, geometry
from prepare import DT, activate, need, sha


GROUPS = (("wheelL", "wheelR"), ("tipF", "tipFi"), ("tipR", "tipRi"))
# Seconds of the b30959c experiment, chosen from the 500 Hz history.
WINDOWS = {
    "four_long": (17.09, 17.25),
    "four": (17.15, 17.25),
    "four_short": (17.18, 17.25),
    "seven_long": (26.56, 26.78),
    "seven": (26.64, 26.78),
    "seven_short": (26.68, 26.78),
}
SPLITS = (1, 2, 4, 8, 16, 32)


def setup(screen):
    import campus
    import layout
    import mujoco as mj
    import worlds

    p = screen["params"]
    geoms = campus.geoms()
    r = campus.robot(geoms, mu=p["mu"])
    origin, _ = geometry(layout, r, screen)
    need(p["load"] == 0 and abs(p["mass"] - r.mass) < 1e-9, "empty robot required")
    worlds.place(
        r, campus.height(geoms), origin[0] + p["x"], origin[1] + p["y"], p["yaw"]
    )
    for group, pair in enumerate(GROUPS):
        for name in pair:
            r.m.geom_friction[r.gid[name], 0] = min(p["mu"], 0.85) if group else p["mu"]
    mj.mj_forward(r.m, r.d)
    return r


def checked_tick(r, k, raw):
    import mujoco as mj

    m, d = r.m, r.d
    need(np.array_equal(d.qpos, raw["qpos"][k]), f"position diverged at {k}")
    need(np.array_equal(d.qvel, raw["qvel"][k]), f"velocity diverged at {k}")
    if k:
        mj.mj_kinematics(m, d)
    r.apply(raw["delayed"][k], 1.0)
    need(np.array_equal(r.tau, raw["torque"][k]), f"torque diverged at {k}")
    r.step()
    need(not r.refined_samples, "unexpected moving object")


def interval_stats(t, y, h):
    edges = np.diff(np.r_[False, y, False].astype(int))
    starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    return {
        "total_ms": float(y.sum() * h * 1000),
        "longest_ms": float((ends - starts).max(initial=0) * h * 1000),
        "spans_s": [[float(t[i]), float(t[j-1] + h)] for i, j in zip(starts, ends)],
    }


def branch(screen, initial, raw, start, end, split):
    import mujoco as mj

    r = setup(screen)
    m, d = r.m, r.d
    need(initial.mast == r.mast and not initial._near, "unexpected mast or loose object")
    mj.mj_copyData(d, m, initial.d)
    r.steps = initial.steps
    r._near = initial._near
    r.energy = initial.energy
    h = DT / split
    m.opt.timestep = h
    base = r.bid["base"]
    root = m.body_rootid[m.geom_bodyid] == base
    groups = {r.gid[name]: j for j, pair in enumerate(GROUPS) for name in pair}
    need(np.array_equal(raw["names"], [m.geom(i).name for i in range(m.ngeom)]), "IDs")
    forces = np.zeros(((end-start)*split, len(GROUPS)))
    trace = []
    actual = []
    for k in range(start, end):
        for sub in range(split):
            row = (k - start) * split + sub
            if split == 1:
                checked_tick(r, k, raw)
            else:
                mj.mj_kinematics(m, d)
                r.apply(raw["delayed"][k], 1.0)
                need(np.array_equal(r.tau, raw["torque"][k]), f"torque clipped at {k}")
                r.step()
            need(not r.refined_samples and not r._near, "unexpected loose object")
            points = list(contacts(r, k, root))
            for point in points:
                need(point[1] in groups, "unexpected non-wheel contact")
                forces[row, groups[point[1]]] += point[12]
            if split == 1:
                actual.extend(points)
            trace.append([k*DT + sub*h, len(points), *forces[row], *d.qpos[:3], *d.qvel[:3]])
    if split == 1:
        points = raw["contact"]
        expected = points[(points[:, 0] >= start) & (points[:, 0] < end)]
        need(np.array_equal(np.asarray(actual).reshape(expected.shape), expected), "forces")
    data = np.asarray(trace)
    t = data[:, 0]
    net = forces.sum(axis=1)
    missing = (forces <= 0).all(axis=1)
    return {
        "h_ms": h*1000,
        "no_upward": interval_stats(t, missing, h),
        "no_contact": interval_stats(t, data[:, 1] == 0, h),
        "under_10_N": interval_stats(t, net < 10, h),
        "min_total_N": float(net.min()),
        "impulse_Ns": (h*forces.sum(axis=0)).tolist(),
        "impulse_total_Ns": float(h*net.sum()),
        "base_end_z_m": float(d.qpos[2]),
        "base_end_vz_m_s": float(d.qvel[2]),
        "min_vz_unloaded_m_s": float(data[missing, -1].min()) if missing.any() else None,
    }, data


def run(folder, dest):
    import mujoco as mj

    manifest = activate(folder / "work")
    path = folder / "take/raw.npz"
    screen = json.loads((folder / "work/screen-33001.json").read_text())
    need(screen["manifest_sha256"] == sha(folder / "work/manifest.json"), "manifest")
    names = ("qpos", "qvel", "names", "torque", "delayed", "contact")
    with np.load(path) as archive:
        raw = {name: archive[name] for name in names}
    dest.mkdir(parents=True, exist_ok=False)
    report = {
        "raw_sha256": sha(path),
        "model_sha256": manifest["sources"]["mk3/sim/model.py"],
        "mujoco": mj.__version__,
        "note": "Time, forces and active contacts at interval start, base state at end. Held commands, no feedback update.",
        "columns": ["t_s", "contacts", "wheels_N", "front_N", "rear_N",
                    "base_x_m", "base_y_m", "base_z_m", "vx_m_s", "vy_m_s", "vz_m_s"],
        "windows": {},
    }
    r = setup(screen)
    reached = 0
    data = {}
    for name, window in sorted(WINDOWS.items(), key=lambda item: item[1][0]):
        start, end = [int(round(x / DT)) for x in window]
        for k in range(reached, start):
            checked_tick(r, k, raw)
        reached = start
        runs = []
        for split in SPLITS:
            summary, data[f"{name}_{split}"] = branch(screen, r, raw, start, end, split)
            runs.append(summary)
            print(name, split, summary["no_upward"]["longest_ms"],
                  summary["min_total_N"], summary["impulse_total_Ns"], flush=True)
        report["windows"][name] = {"seconds": list(window), "trials": runs}
    np.savez_compressed(dest / "trace.npz", **data)
    report["trace_sha256"] = sha(dest / "trace.npz")
    (dest / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("experiment", type=Path)
    ap.add_argument("dest", type=Path)
    args = ap.parse_args()
    run(args.experiment.resolve(), args.dest.resolve())
