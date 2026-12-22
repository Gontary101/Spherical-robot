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
        WALL[deskew].append(np.floor(p[w_] / 0.05).astype(int))
        G[deskew].append((k.sum(), np.median(h[k]), np.sqrt(np.mean(np.clip(h[k], -0.1, 0.1) ** 2))))
for k, n in ((True, "with the pose at each point's time"), (False, "as one rigid frame")):
    g = np.array(G[k])
    print(f"{n}: {g[:, 0].mean():.0f} ground points per frame, median height {1e3 * np.median(g[:, 1]):+.1f} mm, rms {1e3 * np.median(g[:, 2]):.1f} mm")
for deskew in (True, False):                                      # sharp walls fill few cells
    q = WALL[deskew]
    print(f"walls {'at each point its time' if deskew else 'as rigid frames'}: {np.mean([len(np.unique(np.concatenate(q[i:i + 5]), axis=0)) for i in range(0, len(q) - 4, 5)]):.0f} cells of 5 cm filled by five frames")
I = np.loadtxt(F + "/imu.csv", delimiter=",", skiprows=1)
g, a = I[:, 1:4] - meta["true_imu_offsets"]["gyro"], I[:, 4:] - meta["true_imu_offsets"]["acc"]
n = min(len(I), 2000)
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
