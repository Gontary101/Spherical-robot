"""Measure the 16 s campus travelling shot from Recorder motion and rigid CAD. No rendering."""

import argparse
import json
from pathlib import Path

import numpy as np
from audit import fs, steps, unseen
from framing import hulls
from scipy.spatial.transform import Rotation
from take import RADIUS, digest, require, write


def proposal():
    """Retain the audited timing and speed caption. Only change the camera."""
    F = json.loads(Path(__file__).with_name("shot.json").read_text())
    F["shots"][0]["camera"] = {
        "orbit": {
            "az": {"k": [[0, 26], [0.78, -21], [1, -24]]},
            "el": {"k": [[0, 5], [0.85, 15], [1, 15]]},
            "dist": {"k": [[0, 2.38], [0.65, 2.22], [1, 2.08]]},
        },
        "off": [0, 0, 0.065],
        "lag": 0.22,
        "lens": 35,
        "fstop": 7.1,
        "hand": 0,
        "shutter": 0.3,
        "frame": {
            "k": [[0, [-0.135, 0.145]], [0.62, [-0.035, 0.145]], [1, [0.01, 0.145]]]
        },
    }
    return F


def interpolate(q0, q1, w):
    """Linear quaternion channels, signs chosen by Blender's key_pose."""
    q1 = np.where((q0 * q1).sum(axis=-1, keepdims=True) < 0, -q1, q1)
    q = q0 * (1.0 - w) + q1 * w
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def at_keys(x, q, frames, factor):
    # Input keys begin at frame -1, with factor keys per frame.
    f = (frames + 1) * factor
    i = np.floor(f).astype(int)
    w = (f - i)[:, None]
    return (1 - w) * x[i] + w * x[i + 1], interpolate(q[i], q[i + 1], w)


def optics(focal_mm, fstop, focus_m, depth_m, width_px):
    """Thin-lens circle of confusion in pixels on a 36 mm sensor."""
    f = focal_mm * 0.001
    return (
        width_px
        / 0.036
        * f
        * f
        / fstop
        * abs(depth_m - focus_m)
        / depth_m
        / (focus_m - f)
    )


def keys(F, s, frames):
    k = np.arange(-2, 2 * s["n"] + 3) / 2
    poses = [fs.camera(F, s, v) for v in k]
    p = np.array([c["pos"] for c in poses])
    q = Rotation.from_matrix([c["R"] for c in poses]).as_quat()
    x, q = at_keys(p, q, frames, 2)
    cameras = []
    for j, (eye, R) in enumerate(zip(x, Rotation.from_quat(q).as_matrix())):
        # Blender keys position and rotation at half frames. Optics use one value per frame.
        c = poses[2 + 2 * (j // 5)]
        cameras.append({**c, "pos": eye, "R": R})
    return cameras


def trajectory(F, s, r, b, frames):
    times = fs.rec_time(F, s, np.arange(-4, 4 * (s["n"] + 1) + 1) / 4)
    x, q = fs.track(r, b, r["B"][b], times)
    X, Q = at_keys(x, q, frames, 4)
    (miss, _), (spin, _) = steps.follows(
        X, Q, fs.ways(r, b, fs.rec_time(F, s, frames)), not b.startswith("tip")
    )
    require(
        miss <= steps.FIT and spin <= steps.SPIN, f"trajectory discontinuity in {b}"
    )
    return X, Rotation.from_quat(np.roll(Q, -1, axis=1)).as_matrix()


def paths(F, s, r, frames):
    cameras = keys(F, s, frames)
    eyes = np.array([c["pos"] for c in cameras])
    target = np.array([c["pos"] - 3 * c["R"][:, 2] for c in cameras])
    t = fs.rec_time(F, s, frames)
    jump = steps.alone(np.stack([eyes, target], axis=1), t)[0]
    require(
        jump <= steps.SMALL and t[0] > 0 and t[-1] < r["t"][-1],
        "camera timing or trajectory",
    )
    forbidden = {}
    for place in unseen.places():
        points = unseen.points(place)
        forbidden[place["what"]] = sum(
            int(unseen.inside(c, points).sum()) for c in cameras
        )
    require(
        not any(forbidden.values()),
        f"restricted projections require a visibility proof {forbidden}",
    )
    v = np.diff(eyes[2::5], axis=0) * F["fps"]
    a = np.diff(v, axis=0) * F["fps"]
    rot = Rotation.from_matrix([c["R"] for c in cameras[2::5]])
    rates = (rot[:-1].inv() * rot[1:]).magnitude() * F["fps"]
    summary = {
        "peak_camera_speed_mps": float(np.linalg.norm(v, axis=1).max()),
        "peak_acceleration_mps2": float(np.linalg.norm(a, axis=1).max()),
        "peak_angular_speed_deg_s": float(np.degrees(rates.max())),
        "step_excess_m": float(jump),
        "restricted_screen_samples": forbidden,
        "camera_height_m": [float(eyes[:, 2].min()), float(eyes[:, 2].max())],
    }
    return cameras, eyes, summary


def geometry(F, s, r, cameras, frames, parts):
    n = len(frames)
    X = {b: trajectory(F, s, r, b, frames) for b in r["B"]}
    axle = X["base"][0]
    edges = np.full((n, 4), np.inf)
    # Pixel separating axes pointing from axle to each roller group.
    axes = {}
    for b, (xyz, _) in X.items():
        if b.startswith("tip"):
            diff = np.array(
                [
                    np.diff(fs.project(c, F, np.stack([a, x]))[0], axis=0)[0]
                    for c, a, x in zip(cameras, axle, xyz)
                ]
            )
            axes[b] = diff / np.linalg.norm(diff, axis=1, keepdims=True)
    wheels = {b: np.full(n, -np.inf) for b in axes}
    tips = {b: np.full(n, np.inf) for b in axes}
    ray = {}
    sweep = {}
    blur = {}
    radius = 0.0
    bounds = np.zeros((n, 8, 3))
    directions = np.array(
        [[1, 0], [1, 1], [0, 1], [-1, 1], [-1, 0], [-1, -1], [0, -1], [1, -1]]
    )
    best = np.full((n, 8), -np.inf)
    for name, cloud in parts:
        xyz, rots = X["base" if name == "mast" else name]
        ray[name] = xyz + rots @ cloud.mean(axis=0)
        sweep[name] = np.zeros(s["n"])
        blur[name] = 0.0
        for j, (x, M, c) in enumerate(zip(xyz, rots, cameras)):
            points = cloud @ M.T + x
            pixels, depth = fs.project(c, F, points)
            require(depth.min() > 0.02, "near plane")
            nearest, farthest = depth.min(), depth.max()
            blur[name] = max(
                blur[name],
                float(
                    optics(
                        c["lens"],
                        c["fstop"],
                        c["focus"],
                        np.array([nearest, farthest]),
                        F["width"],
                    ).max()
                ),
            )
            lo, hi = pixels.min(0), pixels.max(0)
            edges[j] = np.minimum(
                edges[j], [*lo, F["width"] - hi[0], F["height"] - hi[1]]
            )
            radius = max(radius, float(np.linalg.norm(points - axle[j], axis=1).max()))
            for i, axis in enumerate(directions):
                val = pixels @ axis
                ix = val.argmax()
                if val[ix] > best[j, i]:
                    best[j, i] = val[ix]
                    bounds[j, i] = 0.93 * points[ix] + 0.07 * axle[j]
            if j % 5 == 1:
                previous = pixels
            elif j % 5 in (2, 3):
                sweep[name][j // 5] += np.linalg.norm(pixels - previous, axis=1).max()
                previous = pixels
            if name.startswith("wheel"):
                for k, d in axes.items():
                    wheels[k][j] = max(wheels[k][j], (pixels @ d[j]).max())
            elif name in axes:
                tips[name][j] = (pixels @ axes[name][j]).min()
    separation = np.min([tips[b] - wheels[b] for b in axes], axis=0)
    scale = np.c_[
        F["width"] - edges[:, 0] - edges[:, 2], F["height"] - edges[:, 1] - edges[:, 3]
    ]
    for i in range(8):
        ray[f"outline{i}"] = bounds[:, i]
    report = {
        "minimum_margins_ltrb_px": edges.min(axis=0).tolist(),
        "extent_min_px": scale.min(axis=0).tolist(),
        "extent_max_px": scale.max(axis=0).tolist(),
        "minimum_tip_wheel_px": float(separation.min()),
        "max_radius_m": radius,
        "peak_defocus_px": blur,
        "peak_shutter_sweep_px": {k: float(v.max()) for k, v in sweep.items()},
    }
    return report, ray, axle, np.c_[edges, scale, separation]


def inspect(take, proposal, directory):
    directory.mkdir(exist_ok=True, parents=True)
    fs.REC = str(take)
    fs.OUT = str(directory)
    F = fs.film(proposal)
    require(len(F["shots"]) == 1 and not F["missing"], "one available shot required")
    s = F["shots"][0]
    require(
        (s["scene"], s["rec"], s["controller"]) == ("campus", "rolling", "rolling"),
        "wrong controller or scene",
    )
    require(
        (F["width"], F["height"], F["fps"], s["n"], s["from"], s["speed"])
        == (1920, 1080, 24, 384, 33.5, 1.0),
        "wrong timing or scale",
    )
    r = fs.rec("rolling")
    checks = json.loads((take / "checksums.json").read_text())
    require(
        checks == {k: digest(take / k) for k in ("rolling.json", "raw.npz")}
        and checks["raw.npz"] == r["info"]["raw_sha256"],
        "different recording",
    )
    campus = json.loads(Path(fs.SCENES).read_text())["campus"]
    require(
        fs.solids(r["geoms"]) in campus["solids"] and not unseen.touches(s, r),
        "campus solids",
    )
    require(
        not (fs.claims(s, r) or fs.hasty(s, r) or fs.load_limits(r)),
        "recording criteria",
    )
    require(
        not any(x > limit for _, x, limit, _ in steps.recording(r)), "recording jumps"
    )
    half = s["camera"]["shutter"] / 2
    require(0 < half < 0.25, "use a shutter below half a frame")
    frames = (np.arange(s["n"])[:, None] + [-0.25, -half, 0.0, half, 0.25]).ravel()
    cameras, eyes, track = paths(F, s, r, frames)
    baked = fs.bake(F)["shots"][0]
    require(
        np.allclose(eyes[2::5], np.array(baked["cams"])[:, :3], atol=5.1e-6, rtol=0),
        "baked camera differs",
    )
    geo, rays, axle, comp = geometry(F, s, r, cameras, frames, hulls(r))
    with np.load(take / "raw.npz", allow_pickle=False) as raw:
        lo = np.minimum(eyes.min(0), axle.min(0) - RADIUS)
        hi = np.maximum(eyes.max(0), axle.max(0) + RADIUS)
        boxes = raw["boxes"]
        vis = (
            np.linalg.norm(
                np.maximum(np.maximum(lo - boxes[:, 3:], boxes[:, :3] - hi), 0.0),
                axis=1,
            ).min()
            - raw["checks"][:, 2].max()
        )
    proof = {
        "recording_sha256": checks["rolling.json"],
        "plan_sha256": digest(proposal),
        "glb_sha256": digest(Path(fs.ROBOT) / "robot.glb"),
        "meta_sha256": digest(Path(fs.ROBOT) / "robot.json"),
        "solids": fs.solids(r["geoms"]),
        "shutter_s": 2 * half / F["fps"],
        "collision_world_margin_m": float(vis),
        **track,
        **geo,
    }
    print(json.dumps(proof, indent=2), flush=True)
    require(vis > 0 and geo["max_radius_m"] < RADIUS, "visibility volume")
    require(min(comp.min(0)[:4]) > 50 and geo["minimum_tip_wheel_px"] > 0, "framing")
    require(
        comp[:, 3].min() > 200 and comp[:, 5].min() >= 540, "caption clearance or scale"
    )
    require(max(geo["peak_defocus_px"].values()) < 1.0, "focus")
    for body, amount in geo["peak_shutter_sweep_px"].items():
        cap = (
            24.0
            if body.startswith("wheel")
            else 1.0
            if body in ("base", "mast")
            else 3.0
        )
        require(amount < cap, f"shutter sweep on {body}")
    write(directory / "camera.json", proof)
    np.savez_compressed(
        directory / "rays.npz",
        eyes=eyes,
        frames=frames,
        shutter_half=half,
        targets=np.stack(list(rays.values()), axis=1),
        names=list(rays),
        campus=campus["sha1"][0],
        recording=checks["rolling.json"],
        plan=digest(proposal),
    )
    np.savetxt(
        directory / "composition.csv",
        np.c_[frames, fs.rec_time(F, s, frames), eyes, comp],
        fmt="%.7f",
        delimiter=",",
        header="frame,rec_s,x,y,z,left,top,right,bottom,width,height,tip_wheel",
    )
    write(directory / "insert.json", json.loads(proposal.read_text())["shots"][0])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("take", "proposal", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument(
        "--make-plan",
        action="store_true",
        help="create a fresh proposal from the audited bench shot before checking it",
    )
    args = parser.parse_args()
    if args.make_plan:
        with args.proposal.open("x") as f:
            f.write(json.dumps(proposal(), indent=2) + "\n")
    inspect(args.take, args.proposal, args.output)
