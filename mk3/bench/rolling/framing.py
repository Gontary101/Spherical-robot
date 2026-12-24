"""Evaluate the real-time proposal at open, centre and close of every exposure. No rendering."""

import argparse
from pathlib import Path
import json

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from audit import DT, fs, shot, steps
from take import digest, require, write, RADIUS
import apart


def hulls(r):
    geo = Path(fs.ROBOT)
    index = json.loads((geo / "robot.json").read_text())["nodes"]
    mesh = apart.meshes(geo / "robot.glb")
    require(mesh.keys() == index.keys(), "CAD metadata mismatch")
    groups = {}
    for name, p in mesh.items():
        b = index[name]["body"]
        if b.startswith("tip") and b + "i" in r["B"]:
            if name.startswith("fasteners"):
                y, side = fs.inner(index, b)
                inner = (p[:, 1] - y) * side > 0
                groups.setdefault(b + "i", []).append(p[inner])
                p = p[~inner]
            elif name.endswith("1"):
                b += "i"
        groups.setdefault(b, []).append(p)
    for k, g in groups.items():
        p = np.concatenate(g)
        cloud = p[ConvexHull(p).vertices]
        if k == "mast":
            require(min(r["mast"]) == max(r["mast"]) == 0.12, "mast must stay up")
            cloud = cloud + [0.0, 0.0, 0.12]
        yield k, cloud - r["home"]["base" if k == "mast" else k]


def frame(out):
    F, s, r = shot(out)
    require(not fs.claims(s, r) and not fs.hasty(s, r) and not fs.load_limits(r), "shot checks")
    directory = Path(fs.OUT)
    baked = fs.bake(F)["shots"][0]
    k = (np.arange(s["n"])[:, None] + np.array(steps.AT)).ravel()
    time = fs.rec_time(F, s, k)
    require(time[0] > 0 and time[-1] < r["t"][-1], "exposure outside recording")
    cameras = [fs.camera(F, s, x) for x in k]
    eye = np.array([c["pos"] for c in cameras])
    target = np.array([c["pos"] - 3 * c["R"][:, 2] for c in cameras])
    require(np.allclose(eye[1::3], np.array(baked["cams"])[:, :3], atol=5.1e-6, rtol=0), "baked camera differs")
    jump = steps.alone(np.stack([eye, target], axis=1), time)[0]
    require(jump <= steps.SMALL, "camera jump")
    # Keep a time-resolved camera table and the minimum normal force and clearance
    # across all physical samples overlapping each shutter interval.
    with np.load(out / "raw.npz", allow_pickle=False) as z:
        require(digest(out / "raw.npz") == r["info"]["raw_sha256"], "different measurements")
        boxes = z["boxes"]
        drift = z["checks"][:, 2].max()
        forces = z["force"]
        gap = z["tip_gap"]
        speed = z["velocity"][:, 1]
    timeline = []
    for i, (start, center, end) in enumerate(time.reshape(-1, 3)):
        samples = slice(int(np.floor(start / DT)), int(np.ceil(end / DT)))
        require(not forces[samples, 2:].any(), "tip contact in exposure")
        timeline.append(
            [
                i,
                start,
                center,
                end,
                speed[round(center / DT)],
                *forces[samples, :2, 3].min(axis=0),
                *gap[samples].min(axis=0),
            ]
        )
    np.savetxt(
        directory / "exposures.csv",
        timeline,
        delimiter=",",
        fmt="%.9f",
        header="frame,open_s,center_s,close_s,vy_mps,minL_N,minR_N,minF_m,minFi_m,minR_m,minRi_m",
    )
    np.savetxt(
        directory / "cameras.csv",
        [
            [x, t, *c["pos"], *c["R"].T.ravel(), c["lens"], c["focus"], c["fstop"]]
            for x, t, c in zip(k, time, cameras)
        ],
        delimiter=",",
        fmt="%.9f",
        header="frame,rec_s,x,y,z,rightX,rightY,rightZ,upX,upY,upZ,backX,backY,backZ,lens,focus,fstop",
    )
    axle, _ = fs.track(r, "base", r["B"]["base"], time)
    # One box enclosing camera, robot and every line of sight between the two.
    lo = np.minimum(eye.min(0), axle.min(0) - RADIUS)
    hi = np.maximum(eye.max(0), axle.max(0) + RADIUS)
    vis = np.linalg.norm(np.maximum(np.maximum(lo - boxes[:, 3:], boxes[:, :3] - hi), 0.0), axis=1).min() - drift
    require(eye[:, 2].min() > 0 and vis > 0, "camera or line of sight intersects the collision world")
    margins = np.full(4, np.inf)
    floors = {}
    far = 0.0
    depth = np.inf
    # Project each tip against both tyre silhouettes along a separating axis
    # chosen anew from the measured axle and roller locations at each instant.
    axes = {}
    for part in r["B"]:
        if part.startswith("tip"):
            X, _ = fs.track(r, part, r["B"][part], time)
            A = np.array(
                [np.diff(fs.project(c, F, np.stack([a, x]))[0], axis=0)[0] for c, a, x in zip(cameras, axle, X)]
            )
            axes[part] = A / np.linalg.norm(A, axis=1)[:, None]
    outside = {part: np.full(len(time), -np.inf) for part in axes}
    inside = {part: np.full(len(time), np.inf) for part in axes}
    for part, cloud in hulls(r):
        b = "base" if part == "mast" else part
        X, Q = fs.track(r, b, r["B"][b], time)
        (miss, _), (spin, _) = steps.follows(X, Q, fs.ways(r, b, time), not b.startswith("tip"))
        require(miss <= steps.FIT and spin <= steps.SPIN, f"discontinuous {b}")
        mats = Rotation.from_quat(np.roll(Q, -1, axis=1)).as_matrix()
        floor = np.inf
        for i, (x, M, c) in enumerate(zip(X, mats, cameras)):
            world = cloud @ M.T + x
            floor = min(floor, world[:, 2].min())
            far = max(far, np.linalg.norm(world - axle[i], axis=1).max())
            screen, d = fs.project(c, F, world)
            depth = min(depth, d.min())
            a, bottom = screen.min(0), screen.max(0)
            margins = np.minimum(margins, [*a, F["width"] - bottom[0], F["height"] - bottom[1]])
            if part.startswith("wheel"):
                for key, direction in axes.items():
                    outside[key][i] = max(outside[key][i], (screen @ direction[i]).max())
            elif part in axes:
                inside[part][i] = (screen @ axes[part][i]).min()
        floors[part] = float(floor)
    clear = np.array([inside[key] - outside[key] for key in axes])
    result = dict(
        frames=s["n"],
        first_to_last_exposure_s=time[[0, -1]].tolist(),
        camera_jump_m=jump,
        ground_to_camera_m=float(eye[:, 2].min()),
        world_margin_m=float(vis),
        body_radius_m=float(far),
        minimum_depth_m=float(depth),
        floors_m=floors,
        pixel_margins_ltrb=margins.tolist(),
        tip_vs_tyre_separation_bound_px=float(clear.min()),
        samples_without_proven_separation=int((clear.min(axis=0) < 0).sum()),
        input_hashes=fs.inputs(s),
        fit=fs.fit(s),
        proven=fs.proven(s),
        campus=fs.pinned(s) if Path(fs.WORLD).exists() else "Campus blend unavailable",
    )
    print("screen", result, flush=True)
    require(depth > 0 and margins.min() > 50 and far < RADIUS, "insufficient framing or radius")
    require(min(v for k, v in floors.items() if not k.startswith("wheel")) > 0, "rigid floor interference")
    write(directory / "framing.json", result)


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path)
    frame(args.parse_args().out.resolve())
