"""Interrogate the guided CAD at all 500 Hz samples, including the actual roll and pitch."""

import argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

from framing import hulls
from audit import DT, fs, shot
from take import RADIUS, digest, require, write


def minimum(points, directions):
    return np.concatenate([(group @ points.T).min(axis=1) for group in np.array_split(directions, 96)])


def clearance(out):
    _, _, r = shot(out)
    require(digest(out / "raw.npz") == r["info"]["raw_sha256"], "unexpected source")
    with np.load(out / "raw.npz", allow_pickle=False) as z:
        p = z["position"][round(4 / DT) :]
        tips = z["tip_gap"][round(4 / DT) :]
    vertical = Rotation.from_quat(np.roll(p[:, 3:7], -1, axis=1)).as_matrix()[:, 2, :]
    x, y, z = vertical.T
    pivot = r["home"]
    floor = {}
    foreaft = {}
    radius = {}
    cloud = dict(hulls(r))
    # Every support function on a convex hull is attained at a mesh vertex.
    for k, P in cloud.items():
        if k.startswith(("arm", "tip")):
            side = 1 if k.endswith("F") else -1
            if k.startswith("tip"):
                side = 1 if "F" in k else -1
            arm = "arm" + ("F" if side == 1 else "R")
            a = side * p[:, 9 if side == 1 else 10]
            c, s = np.cos(a), np.sin(a)
            along = np.c_[x * c - z * s, y, x * s + z * c]
            base = np.asarray(pivot[arm])
            h = p[:, 2] + vertical @ base
            if k.startswith("arm"):
                floor[k] = float((h + minimum(P, along)).min())
                foreaft[k] = float(abs(base[0]) + minimum(P, side * np.c_[c, 0 * s, s]).min())
                radial = abs(base[0]) + np.hypot(P[:, 0], P[:, 2])
            else:
                # The skate and omni-wheel visual axles rotate about local y. Bound every spin.
                centre = np.asarray(pivot[k]) - base
                h = h + along @ centre
                radial_part = np.hypot(P[:, 0], P[:, 2])
                floor[k] = float((h + minimum(np.c_[radial_part, P[:, 1]], np.c_[-np.hypot(x, z), y])).min())
                foreaft[k] = float(
                    abs(base[0]) + np.min(side * (c * centre[0] + s * centre[2])) - radial_part.max()
                )
                radial = abs(base[0]) + np.hypot(centre[0], centre[2]) + radial_part
                if k in ("tipF", "tipR"):
                    col = 0 if k == "tipF" else 2
                    require(
                        np.allclose(h - 0.040, tips[:, col], rtol=0, atol=1e-8),
                        "projected contact height mismatch",
                    )
            radius[k] = float(np.hypot(radial, P[:, 1] + pivot[k][1]).max())
        else:
            radius[k] = float(np.linalg.norm(P, axis=1).max())
            if k in ("base", "mast"):
                floor[k] = float((p[:, 2] + minimum(P, vertical)).min())
    mast = min(foreaft.values()) - float(abs(cloud["mast"][:, 0]).max())
    report = dict(
        mesh_sha256=digest(Path(fs.ROBOT) / "robot.glb"),
        metadata_sha256=digest(Path(fs.ROBOT) / "robot.json"),
        envelope_radius_m=radius,
        free_floor_lower_bound_m=floor,
        signed_horizontal_m=foreaft,
        mast_longitudinal_margin_m=mast,
        samples=len(p),
    )
    print(report, flush=True)
    require(mast > 0 and max(radius.values()) < RADIUS and min(floor.values()) > 0, "CAD envelope failure")
    write(out / "clearance.json", report)


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path)
    clearance(args.parse_args().out.resolve())
