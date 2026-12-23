"""Checks a folder of scans.py against the truth: points put to their true place must lie on the ground of the world; the same without de-skewing shows what the
motion does; IMU without noise offsets integrated must give the true turn and speed.   scancheck.py <folder> [every nth frame]"""
import json, math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
from scipy.spatial.transform import Rotation as Ro, Slerp
import quarterworld as Q
F, N = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 5
meta, T = json.load(open(F + "/meta.json")), np.load(F + "/truth_body.npy")
rot, w = Slerp(T[:, 0], Ro.from_quat(T[:, [5, 6, 7, 4]])), Q.Quarter((32.6, -43.2), 0.0)
ext, up = Ro.from_euler("x", math.pi), np.array(meta["T_body_lidar"]["xyz"])
B = [g for g in w.G if g["type"] == "box" and not g.get("dyn")]
G, WALL = {True: [], False: []}, {True: [], False: []}
files = sorted(os.listdir(F + "/lidar"))[::N]
for f in files:
    b = open(f"{F}/lidar/{f}", "rb").read()
    P = np.frombuffer(b[b.index(b"end_header\n") + 11:], dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("t", "<f8")])
    X = np.stack([P["x"], P["y"], P["z"]], 1).astype(float)
    for deskew in (True, False):
        t = np.clip(P["t"] if deskew else np.full(len(P), P["t"][0]), T[0, 0], T[-1, 0])
        p = np.stack([np.interp(t, T[:, 0], T[:, i]) for i in (1, 2, 3)], 1) + rot(t).apply(ext.apply(X) + up)
        h = p[:, 2] - w.ground(p[:, 0], p[:, 1])
        k = (np.abs(h) < 0.15) & (np.linalg.norm(X, axis=1) < 8)
        w_ = (h > 0.3) & (h < 1.8) & (np.linalg.norm(X, axis=1) < 15)
        WALL[deskew].append(p[w_])
        G[deskew].append((k.sum(), np.median(h[k]), np.sqrt(np.mean(np.clip(h[k], -0.1, 0.1) ** 2))))
for k, n in ((True, "with the pose at each point's time"), (False, "as one rigid frame")):
    g = np.array(G[k])
    print(f"{n}: {g[:, 0].mean():.0f} ground points per frame, median height {1e3 * np.median(g[:, 1]):+.1f} mm, rms {1e3 * np.median(g[:, 2]):.1f} mm")
for deskew in (True, False):                                      # what stands upright: distance of the points to the nearest surface of the world
    q = np.concatenate(WALL[deskew])
    q = q[np.random.default_rng(0).permutation(len(q))[:4000]]
    d = np.full(len(q), 9.0)
    for b in B:
        k = np.flatnonzero((np.abs(q - b["pos"]) < np.linalg.norm(b["size"]) + 0.5).all(1))
        if len(k):
            e = np.abs((q[k] - b["pos"]) @ Q._axes(b)) - b["size"]
            d[k] = np.minimum(d[k], np.abs(np.linalg.norm(np.maximum(e, 0), axis=1) + np.minimum(e.max(1), 0)))
    d = d[d < 0.5]
    print(f"upright things {'with the pose at each point time' if deskew else 'as rigid frames'}: distance to the surface median {1e3 * np.median(d):.1f} mm, 90 % below {1e3 * np.percentile(d, 90):.0f} mm")
I = np.loadtxt(F + "/imu.csv", delimiter=",", skiprows=1)
g, a = I[:, 1:4] - meta["true_imu_offsets"]["gyro"], I[:, 4:] - meta["true_imu_offsets"]["acc"]
n = min(len(I) - 400, 2000)
g, a, I = g[400:], a[400:], I[400:]                             # (it drops onto its wheels at first)
R = rot(I[0, 0])
v, x = np.zeros(3), np.zeros(3)
at = np.array(meta["T_body_imu"]["xyz"])
pi = lambda t: np.array([np.interp(t, T[:, 0], T[:, i]) for i in (1, 2, 3)]) + rot(t).apply(at)  # noqa: E731
v = (pi(I[0, 0] + 0.004) - pi(I[0, 0])) / 0.004
for k in range(1, n):
    R0, R = R, R * Ro.from_rotvec(g[k] / 200)
    f = (R0 * Ro.from_rotvec(g[k] / 400)).apply(a[k]) - [0, 0, 9.81]
    x, v = x + v / 200 + f / 80000, v + f / 200
print(f"IMU integrated over {n / 200:.0f} s: turn off by {math.degrees((R.inv() * rot(I[n - 1, 0])).magnitude()):.2f} deg, place off by {np.linalg.norm(x - pi(I[n - 1, 0]) + pi(I[0, 0])):.3f} m")
print(f"{meta['frames']} frames, {meta['points_mean']:.0f} points, imu {len(I)} rows")
