"""What the estimator gets: LiDAR frames, IMU, mounting positions. Nothing else of a recording is opened here: truth_*.txt/.npy and the true IMU offsets in meta.json
are for score.py alone.  Folder as written by autonomy/tools/scans.py (or cast.py)."""
import json
import os

import numpy as np

PLY = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("time", "<f8")])


def se3(xyz, rpy_deg):
    from scipy.spatial.transform import Rotation
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = Rotation.from_euler("xyz", rpy_deg, degrees=True).as_matrix(), xyz
    return T


class Log:
    def __init__(self, folder):
        self.dir = folder
        with open(os.path.join(folder, "meta.json")) as f:
            m = json.load(f)
        self.T_bl, self.T_bi = [se3(m[k]["xyz"], m[k]["rpy_deg"]) for k in ("T_body_lidar", "T_body_imu")]
        self.files = sorted(f for f in os.listdir(os.path.join(folder, "lidar")) if f.endswith(".ply"))
        self.imu = np.loadtxt(os.path.join(folder, "imu.csv"), delimiter=",", skiprows=1)      # t, gyro, specific force; IMU axes = body axes

    def disturb(self, lag=0.0, turn=0.0, shift=0.0, gain=0.0):
        """What a real robot has and the recording does not: IMU stamps late by lag (s), LiDAR mounted otherwise than believed by turn (deg, about each axis) and shift (m, along
        each axis), gyro scale wrong by gain."""
        self.imu[:, 0] += lag
        self.imu[:, 1:4] *= 1 + gain
        self.T_bl = self.T_bl @ se3([shift] * 3, [turn] * 3)

    def __len__(self):
        return len(self.files)

    def scan(self, k):
        """Points in the sensor frame (n, 3) and the time of each (s)."""
        with open(os.path.join(self.dir, "lidar", self.files[k]), "rb") as f:
            b = f.read()
        a = np.frombuffer(b[b.index(b"end_header\n") + 11:], dtype=PLY)
        return np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64), a["time"].copy()

    def body(self, k):
        """The same in the body frame, each point still at its own time."""
        x, t = self.scan(k)
        return x @ self.T_bl[:3, :3].T + self.T_bl[:3, 3], t
