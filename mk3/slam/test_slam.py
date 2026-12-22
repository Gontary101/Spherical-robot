"""python test_slam.py [folder with scans]      quick checks (about a minute on one core). Without a folder only 3 and 5, which need no recorded drive; run.sh makes one.
1. the estimator opens no truth: every file opened while it runs is watched    2. same poses in a folder that holds no truth at all
3. the IMU part of the filter alone follows a known motion    4. a late scan leaves the filter in step with time
5. loops: in a street of equal houses (alike.py) the same place is found again, driven in the opposite direction, and with a copy of that street in the map as well
   it says that it is not sure. (With ONLY the copy in the map it takes the copy: nothing in the scan speaks against it. Only the odometry can.)"""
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
        for n in ("imu.csv", "wheels.csv"):
            if os.path.exists(os.path.join(folder, n)):
                os.symlink(os.path.abspath(os.path.join(folder, n)), os.path.join(d, n))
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
    _, p, v, Q, P, *_ = L.propagate(I, 0.0, np.array([1.0, 0, 0]), np.array([0.0, 1, 0]), np.eye(3), z, z, np.array([0, 0, -L.G]), np.eye(21) * 1e-6, np.array([0.05, 0.004, 3e-4, 5e-5, 0.005]), z)
    e, r = np.linalg.norm(p - [np.cos(2), np.sin(2), 0]), np.linalg.norm(L.log3(Q.T @ R[-1]))
    assert e < 1e-3 and r < 1e-6 and np.linalg.eigvalsh((P + P.T) / 2).min() > 0, (e, r)
    print(f"ok  IMU alone, 2 s on a circle: {1e3 * e:.3f} mm, {np.degrees(r):.1e} deg")


def test_late(folder):
    log = Log(folder)
    log.files = log.files[:N]
    t, T, _, _ = odom.lio(log)
    u, U, _, x = odom.lio(log, skip=0.3)
    e = np.linalg.norm((np.linalg.inv(T[-1]) @ U[-1])[:3, 3])
    assert t == u and e < 0.1 and not any(x["lost"]), e
    print(f"ok  30 % of the scans left out: same stamps, {100 * e:.1f} cm apart after {N} scans")


def test_loops():
    import alike
    import loops
    import slam
    eye, r, rays = np.array([0, 0, 0.376]), np.random.default_rng(1), []
    for k in range(10):                                            # ten scans of the Mid-360 (upside down) as autonomy/tools/scans.py models it
        i = np.arange(k * 100000, k * 100000 + 20000)
        az, el = 2 * np.pi * 10.31 * i / 200000, np.radians(-7 + 59 * ((i * 0.6180339887498949) % 1))
        rays.append(np.stack([np.cos(el) * np.cos(az), -np.cos(el) * np.sin(az), -np.sin(el)], 1))
    B, C = alike.town(1.0, 3)

    def piece(x, y, a, back=0.0):
        T, X = [], []
        for s in np.arange(-4, 4, 0.5):
            G = slam.turn(a)
            G[:3, 3] = x + s * np.cos(a), y + s * np.sin(a), 0.3145
            d = rays[len(T) % len(rays)]
            t = alike.cast(G[:3, :3] @ eye + G[:3, 3], d @ G[:3, :3].T, B, C) + r.normal(0, 0.02, len(d))
            T.append(G), X.append((d * t[:, None] + eye)[t < 39].astype(np.float32))
        return loops.Piece(T, X, len(T) // 2, 0.0), T[len(T) // 2]
    (a, A), (b, B1), (c, C1) = piece(0, -1, np.pi / 2), piece(0.5, 2, -np.pi / 2), piece(alike.APART, 2, np.pi / 2)
    for p, k in ((a, 0), (b, 1), (c, 2)):
        p.key = k
    look = lambda q, *t: slam.look(q, list(t), lambda p: {0: slam.turn(0), 1: slam.turn(0), 2: slam.turn(0) + np.pad([[50.0]], ((0, 3), (3, 0)))}[p.key], lambda p: None)  # noqa: E731
    one, both = look(b, a), look(b, a, c)
    e = np.linalg.norm((np.linalg.inv(A) @ B1 @ np.linalg.inv(one["D"]))[:3, 3])
    assert one["ok"] and e < 0.1 and not both["ok"], (one, both, e)
    print(f"ok  the same place from the other direction: {100 * e:.1f} cm off; with a copy of the street in the map too: refused (lead {both['lead']:.2f})")


if __name__ == "__main__":
    test_propagate()
    test_loops()
    if len(sys.argv) > 1:
        test_late(sys.argv[1])
        test_blind(sys.argv[1])
    else:
        print("left out: two checks that need the scans of a drive (late scans; no look at the truth). Make one: bash mk3/slam/run.sh round 1; then test_slam.py mk3/slam/run/data/round_1")
