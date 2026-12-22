"""python test_slam.py <folder with scans>      quick checks (about a minute on one core)
1. the estimator opens no truth: every file opened while it runs is watched    2. same poses in a folder that holds no truth at all
3. the IMU part of the filter alone follows a known motion"""
import json
import os
import sys
import tempfile

import numpy as np

opened = []
sys.addaudithook(lambda e, a: opened.append(str(a[0])) if e == "open" else None)
import lio as L  # noqa: E402
import odom  # noqa: E402
from data import Log  # noqa: E402

N = 60


def run(folder):
    log = Log(folder)
    log.files = log.files[:N]
    return np.array(odom.lio(log)[1])


def test_blind(folder):
    opened.clear()
    A = run(folder)
    assert opened and not [f for f in opened if "truth" in os.path.basename(f)], "the estimator opened the truth"
    with tempfile.TemporaryDirectory() as d:
        os.symlink(os.path.abspath(os.path.join(folder, "lidar")), os.path.join(d, "lidar"))
        os.symlink(os.path.abspath(os.path.join(folder, "imu.csv")), os.path.join(d, "imu.csv"))
        m = json.load(open(os.path.join(folder, "meta.json")))
        json.dump({k: m[k] for k in ("T_body_lidar", "T_body_imu")}, open(os.path.join(d, "meta.json"), "w"))
        assert np.array_equal(A, run(d)), "other poses without the truth"
    print(f"ok  {N} scans: no truth opened, the same poses without it")


def test_propagate():
    """A circle of 1 m radius at 1 rad/s while the body rolls: position and attitude after 2 s."""
    n, dt = 2000, 0.001
    t = dt * np.arange(n + 1)
    R = [np.eye(3)]
    w = np.array([0.3, 0.0, 1.0])
    for _ in range(n):
        R.append(R[-1] @ L.exp3(w * dt))
    tm = t[1:] - dt / 2
    a = np.stack([-np.cos(tm), -np.sin(tm), 0 * tm], 1) + [0, 0, L.G]
    f = np.array([(R[i] @ L.exp3(w * dt / 2)).T @ a[i] for i in range(n)])
    I = np.column_stack([t[1:], np.tile(w, (n, 1)), f])
    z = np.zeros(3)
    _, p, v, Q, P, *_ = L.propagate(I, 0.0, np.array([1.0, 0, 0]), np.array([0.0, 1, 0]), np.eye(3), z, z, np.array([0, 0, -L.G]), np.eye(18) * 1e-6, np.array([0.05, 0.004, 3e-4, 5e-5]), z)
    e, r = np.linalg.norm(p - [np.cos(2), np.sin(2), 0]), np.linalg.norm(L.log3(Q.T @ R[-1]))
    assert e < 1e-3 and r < 1e-6 and np.linalg.eigvalsh((P + P.T) / 2).min() > 0, (e, r)
    print(f"ok  IMU alone, 2 s on a circle: {1e3 * e:.3f} mm, {np.degrees(r):.1e} deg")


if __name__ == "__main__":
    test_propagate()
    test_blind(sys.argv[1])
