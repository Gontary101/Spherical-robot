"""What the estimator gets: LiDAR frames, IMU, mounting positions. Nothing else of a recording is opened here: truth_*.txt/.npy and the true IMU offsets in meta.json
are for score.py alone.  Folder as written by autonomy/tools/scans.py (or cast.py)."""
import json
import os

import numpy as np

FOOT = 0.25                                                        # m, from the LiDAR down to the middle of the two bushings (assumed)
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
        self.rock = None
        self.files = sorted(f for f in os.listdir(os.path.join(folder, "lidar")) if f.endswith(".ply"))
        self.imu = np.loadtxt(os.path.join(folder, "imu.csv"), delimiter=",", skiprows=1)      # t, gyro, specific force; IMU axes = body axes
        self.t0 = self.imu[0, 0]
        w = os.path.join(folder, "wheels.csv")
        self.wheels = np.loadtxt(w, delimiter=",", skiprows=1) if os.path.exists(w) else None                       # t, angle left, angle right (cast.py wheels)
        w = os.path.join(folder, "load.csv")
        self.load = np.loadtxt(w, delimiter=",", skiprows=1) if os.path.exists(w) else None                         # t, N on the left and right tyre (drives.py with LIFT)

    def disturb(self, lag=0.0, turn=0.0, shift=0.0, gain=0.0, mast=0.0, height=0.0, shake=0.0, tread=0.0, still=None, seed=0):
        """What a real robot has and the recording does not:
        lag     IMU stamps late by so many s
        turn, shift   LiDAR mounted otherwise than believed: deg about each axis, m along each axis
        gain    gyro scale wrong by this share
        mast    play in the bushings of the mast, deg each way (body agent, from the tolerances: 0.1 typical, 0.2 at most; no spring): the LiDAR leans to one side and jumps to
                the other when the body is pushed the other way (more than 0.3 m/s2, assumed), ahead and sideways, then rings at 30 Hz (guess: 25 to 40)
        height  the mast stands higher than believed by so many m
        shake   motors and gears shake the IMU: white noise, m/s2 rms on each axis; on the gyro 0.01 rad/s for each m/s2. (The knocks of the slabs are in the recording.)
        still   the same shaking while the wheels hold still; left out: as `shake`. 0 is what the simulation gives: the robot stands on its feet with the motors holding, and the recording then
                shows 0.017 m/s2 rms, which is the sensor's own noise (data sheet: 175 ug/sqrt(Hz)) and nothing else
        tread   the wheels are bigger or smaller than believed by this share (worn, pumped, warm)
        What the rays see moves with the sensor: a point x of the undisturbed sensor is seen at inv(D) x by one that stands at D."""
        n, r = len(self.imu), np.random.default_rng((seed, 77))
        push = self.imu[:, 4:7] - np.median(self.imu[:, 4:7], 0)
        self.imu[:, 0] += lag
        if self.wheels is not None:
            self.wheels[:, 0] += lag                               # the same clock as the IMU
            self.wheels[:, 1:] *= 1 + tread
        self.imu[:, 1:4] *= 1 + gain
        a = np.full((n, 1), shake)
        if still is not None:
            t, w = self.wheels[:, 0], self.wheels[:, 1:]
            q = np.abs(np.stack([np.interp(self.imu[:, 0] + 0.05, t, w[:, i]) - np.interp(self.imu[:, 0] - 0.05, t, w[:, i]) for i in (0, 1)], 1)).max(1) > 0.005      # 0.05 rad/s
            a = np.where(q[:, None], shake, still)
        self.imu[:, 1:4] += 0.01 * a * r.normal(size=(n, 3))
        self.imu[:, 4:7] += a * r.normal(size=(n, 3))
        self.T_bl = self.T_bl @ se3([shift] * 3, [turn] * 3)
        if mast or height:
            t, w = self.imu[:, 0] - lag, np.zeros((2, n))
            for i, f in enumerate((-push[:, 1], push[:, 0])):      # leans away from the push: turn about x from the side, about y from ahead (body axes)
                f = np.convolve(f, np.ones(4) / 4, "same")
                side = np.where(np.abs(f) > 0.3, np.sign(f), 0.0)
                k = np.maximum.accumulate(np.where(side != 0, np.arange(n), 0))
                side = np.where(side[k] == 0, 1.0, side[k])
                j = np.maximum.accumulate(np.where(np.r_[False, np.diff(side) != 0], np.arange(n), 0))
                u = t - t[j]
                w[i] = np.clip(side * (1 - np.where(j > 0, 2 * np.exp(-0.1 * 188 * u) * np.cos(188 * u), 0.0)), -1.25, 1.25)    # (the stops give a little)
                self.jumps = getattr(self, "jumps", 0) + int((np.diff(side) != 0).sum())
            w *= np.radians(mast)
            w[1] *= -1                                             # sensor axes: x as the body, y and z turned round
            self.rock = t, w, height

    def _rocked(self, x, s):
        """Sensor at D(t): tilted about the foot of the mast, FOOT m below it (sensor axes: z down), and higher by the height."""
        t, w, h = self.rock
        a, b = np.interp(s, t, w[0]), np.interp(s, t, w[1])
        y = x - np.array([0.0, 0.0, FOOT])                         # from the foot
        y[:, 2] += h
        y = y - np.stack([b * y[:, 2], -a * y[:, 2], a * y[:, 1] - b * y[:, 0]], 1)     # inverse small turn (a, b, 0)
        return y + np.array([0.0, 0.0, FOOT])

    def __len__(self):
        return len(self.files)

    def scan(self, k):
        """Points in the sensor frame (n, 3) and the time of each (s)."""
        with open(os.path.join(self.dir, "lidar", self.files[k]), "rb") as f:
            b = f.read()
        a = np.frombuffer(b[b.index(b"end_header\n") + 11:], dtype=PLY)
        x, s = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64), a["time"].copy()
        return (x if self.rock is None else self._rocked(x, s)), s

    def body(self, k):
        """The same in the body frame, each point still at its own time."""
        x, t = self.scan(k)
        return x @ self.T_bl[:3, :3].T + self.T_bl[:3, 3], t
