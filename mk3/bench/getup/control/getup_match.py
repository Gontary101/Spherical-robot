"""Sensor-only trial of scan registration using stationary survey and first post-release stereo frame."""

import math

import numpy as np
import spec
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def level(g, yaw=0.0):
    g = np.asarray(g) / np.linalg.norm(g)
    return Rotation.from_euler("xyz", [math.atan2(g[1], g[2]), math.asin(-g[0]), yaw]).as_matrix()


def sparse(a, size=0.035):
    idx = np.unique(np.floor(a / size).astype(int), axis=0, return_index=True)[1]
    return a[idx]


def crop(a):
    return a[(a[:, 2] > 0.115) & (a[:, 2] < 1.4) & (np.linalg.norm(a[:, :2], axis=1) < 3.3)]


def survey_cloud(z):
    Q = []
    imu = z["imu"]
    p = z["estimated"]
    for i in range(500, 1500, 50):
        a = np.concatenate([z[k + str(i)] for k in "LFB"])
        Q.append(crop(a @ level(imu[i, 1:4], p[i, 3]).T + p[i, :3]))
    return sparse(np.concatenate(Q), 0.025)


def scene_cloud(z):
    pts = np.concatenate([z[k + "1500"] for k in "FB"])
    return sparse(crop(pts @ level(z["imu"][0, 1:4]).T + [0, 0, 0.001 * spec.R_SPHERE]))


def fit(p, q):
    out = dict(prior=len(p), scan=len(q), accept=False)
    if min(len(p), len(q)) < 60 or not np.isfinite(q).all() or not np.isfinite(p).all():
        return None, dict(out, veto="invalid or sparse scan")
    span = np.linalg.eigvalsh(np.cov(q[:, :2].T))
    if span[0] < 0.02 or span[-1] < 0.36:
        return None, dict(out, veto="poor geometric constraints")
    tree = cKDTree(p)

    def move(u):
        dx, dy, a = u
        return q @ Rotation.from_euler("z", a).as_matrix().T + [dx, dy, 0.0]

    def score(u):
        d, _ = tree.query(move(u), distance_upper_bound=0.18)
        return np.mean(np.minimum(d, 0.18) ** 2) ** 0.5

    scores = sorted((score([0, 0, a]), a) for a in np.deg2rad(np.arange(-180, 180, 4)))
    chosen = []
    for cost, az in scores:
        if any(abs(math.remainder(az - x[2], 2 * math.pi)) < 0.32 for x in chosen):
            continue
        u = np.array([0.0, 0.0, az])
        for k in range(16):
            e = move(u)
            d, j = tree.query(e, distance_upper_bound=0.18)
            hit = np.isfinite(d)
            if sum(hit) < 10:
                break
            a = e[hit]
            D = (p[j[hit]] - a)[:, :2].ravel()
            W = np.repeat(1 / np.hypot(0.045, d[hit]), 2)
            A = np.c_[np.tile(np.eye(2), (len(a), 1)), np.c_[-a[:, 1] + u[1], a[:, 0] - u[0]].ravel()]
            u += np.linalg.lstsq(A * W[:, None], D * W, rcond=None)[0]
            u[:2] = np.clip(u[:2], -0.2, 0.2)
        chosen.append(u)
        if len(chosen) == 4:
            break
    best, *others = sorted(chosen, key=score)
    inliers = float(np.mean(tree.query(move(best), distance_upper_bound=0.12)[0] < 0.12))
    runner = min([score(u) for u in others if abs(math.remainder(u[2] - best[2], 2 * math.pi)) > 0.20] or [0.0])
    gap = runner - score(best)
    out.update(pose=best.tolist(), inliers=inliers, rmse=float(score(best)), runner=float(runner))
    if inliers < 0.75 or score(best) > 0.055 or gap < 0.04 or np.linalg.norm(best[:2]) > 0.16:
        return None, dict(out, veto="weak, ambiguous, or outside local region")
    return best, dict(out, accept=True)
