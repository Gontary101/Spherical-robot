"""LiDAR-inertial odometry: an error-state Kalman filter carried on by the IMU at 200 Hz, corrected ten times a second by the registration of the de-skewed scan
against a local voxel map (small_gicp, planes against planes). KISS-ICP and RKO-LIO match point to point; this sensor looks down, three quarters of its points lie on
the ground 1 to 3 m away, and there that slides (README, table).

State: p, v (map frame), R (body to map), accelerometer offset, gyro offset, gravity vector; 18 error states [dp, dv, dth (body), dba, dbg, dg].
The registration comes with its 6 x 6 information matrix: along a direction the scene does not fix (a long wall) it has none, and the IMU carries on alone."""
import math

import numba as nb
import numpy as np
import small_gicp

G = 9.81


@nb.njit(cache=True)
def skew(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


@nb.njit(cache=True)
def exp3(w):
    a = math.sqrt(w[0] ** 2 + w[1] ** 2 + w[2] ** 2)
    K = skew(w)
    if a < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + math.sin(a) / a * K + (1 - math.cos(a)) / a ** 2 * (K @ K)


@nb.njit(cache=True)
def log3(R):
    c = min(1.0, max(-1.0, (R[0, 0] + R[1, 1] + R[2, 2] - 1) / 2))
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    s = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    return v if s < 1e-9 else v * (math.atan2(s, c) / s)


@nb.njit(cache=True)
def propagate(I, t, p, v, R, ba, bg, g, P, q, at):
    """IMU rows I (mean rates over the time before each stamp) from time t on. Poses of the body at the stamps come back for the de-skewing.
    at: place of the IMU in the body; the state is the pose of the IMU point, axes as the body."""
    n = len(I)
    T, X, Q = np.empty(n + 1), np.empty((n + 1, 3)), np.empty((n + 1, 3, 3))
    T[0], X[0], Q[0] = t, p, R
    for k in range(n):
        dt = I[k, 0] - t
        w, f = I[k, 1:4] - bg, I[k, 4:7] - ba
        H = exp3(w * dt / 2)
        a = R @ (H @ f) + g
        F = np.eye(18)
        for i in range(3):
            F[i, 3 + i], F[3 + i, 15 + i], F[6 + i, 12 + i] = dt, dt, -dt
        F[3:6, 6:9], F[3:6, 9:12], F[6:9, 6:9] = -(R @ skew(f)) * dt, -R * dt, exp3(-w * dt)
        P = F @ P @ F.T
        for i in range(3):
            P[3 + i, 3 + i] += q[0] ** 2 * dt
            P[6 + i, 6 + i] += q[1] ** 2 * dt
            P[9 + i, 9 + i] += q[2] ** 2 * dt
            P[12 + i, 12 + i] += q[3] ** 2 * dt
        p = p + v * dt + 0.5 * a * dt * dt
        v = v + a * dt
        R = R @ H @ H
        t = I[k, 0]
        T[k + 1], X[k + 1], Q[k + 1] = t, p, R
    return t, p, v, R, P, T, X, Q


@nb.njit(cache=True)
def deskew(x, s, T, X, Q, p, R):
    """Points x (IMU-centred, body axes) at times s, put into the frame of pose (p, R)."""
    y = np.empty_like(x)
    n = len(T)
    W = np.empty((n - 1, 3))
    for k in range(n - 1):
        W[k] = log3(Q[k].T @ Q[k + 1])
    for i in range(len(x)):
        k = min(max(np.searchsorted(T, s[i]) - 1, 0), n - 2)
        u = (s[i] - T[k]) / (T[k + 1] - T[k])
        z = Q[k] @ (exp3(W[k] * u) @ x[i]) + X[k] + u * (X[k + 1] - X[k])
        y[i] = R.T @ (z - p)
    return y


class LIO:
    def __init__(self, T_bi=None, voxel=0.3, down=0.15, neighbours=10, corr=0.4, horizon=300, min_range=0.35, max_range=40.0, scale=0.05, floor_t=0.003, floor_r=0.03, threads=1,
                 q=(0.05, 0.004, 3e-4, 5e-5), move=0.05, **_):
        self.o = dict(voxel=voxel, down=down, k=int(neighbours), corr=corr, rmin=min_range, rmax=max_range, scale=scale, threads=int(threads), move=move)
        self.floor = np.diag([math.radians(floor_r) ** 2] * 3 + [floor_t ** 2] * 3)
        self.at = np.zeros(3) if T_bi is None else np.asarray(T_bi)[:3, 3].copy()
        self.q = np.array(q)
        self.map = small_gicp.GaussianVoxelMap(voxel)
        self.map.set_lru(int(horizon), 10)
        self.t, self.info, self.key = None, {}, None

    def _start(self, I):
        """Attitude from the mean specific force; not standing still only costs accuracy, the filter corrects it."""
        f = I[:, 4:7].mean(0)
        z = f / np.linalg.norm(f)
        x = np.array([1.0, 0, 0]) - z[0] * z
        x /= np.linalg.norm(x)
        self.R = np.stack([x, np.cross(z, x), z])
        self.p, self.v, self.ba, self.bg, self.g = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3), np.array([0, 0, -G])
        self.P = np.diag([1e-8] * 3 + [1.0] * 3 + [1e-8] * 3 + [0.2 ** 2] * 3 + [math.radians(1.0) ** 2] * 3 + [0.3 ** 2, 0.3 ** 2, 0.02 ** 2])
        self.t = I[0, 0] - 0.005

    def pose(self):
        """Body in the map frame, 4 x 4."""
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.R, self.p - self.R @ self.at
        return T

    def __call__(self, x, s, I):
        """One scan (points in the body frame, their times) and the IMU rows since the last one. Returns the pose at self.t (the last IMU stamp)."""
        if self.t is None:
            self._start(I)
        self.t, self.p, self.v, self.R, self.P, T, X, Q = propagate(I, self.t, self.p, self.v, self.R, self.ba, self.bg, self.g, self.P, self.q, self.at)
        r = np.einsum("ij,ij->i", x, x)
        k = (r > self.o["rmin"] ** 2) & (r < self.o["rmax"] ** 2)
        y = deskew(x[k] - self.at, s[k], T, X, Q, self.p, self.R)
        c, _ = small_gicp.preprocess_points(y, self.o["down"], self.o["k"], self.o["threads"])
        self.cloud = y
        if self.key is not None:
            T0 = np.eye(4)
            T0[:3, :3], T0[:3, 3] = self.R, self.p
            m = small_gicp.align(self.map, c, T0, max_correspondence_distance=self.o["corr"], num_threads=self.o["threads"], max_iterations=20)
            self._update(m.T_target_source, m.H)
            self.info = dict(n=c.size(), inliers=m.num_inliers, it=m.iterations, err=m.error)
        T1 = np.eye(4)
        T1[:3, :3], T1[:3, 3] = self.R, self.p
        if self.key is None or np.linalg.norm(self.p - self.key[0]) > self.o["move"] or np.linalg.norm(log3(self.key[1].T @ self.R)) > 0.05 or self.t - self.key[2] > 1.0:
            self.map.insert(c, T1)
            self.key = (self.p.copy(), self.R.copy(), self.t)
        return self.pose()

    def _update(self, M, H):
        """Registration M with information H (order rotation, translation, both in the body)."""
        l, U = np.linalg.eigh((H + H.T) / 2 * self.o["scale"])
        l = np.maximum(l, 1e-6)
        S = (U / l) @ U.T + self.floor                             # covariance; no information: huge
        z = np.r_[log3(self.R.T @ M[:3, :3]), self.R.T @ (M[:3, 3] - self.p)]
        J = np.zeros((6, 18))
        J[:3, 6:9], J[3:, :3] = np.eye(3), self.R.T
        K = np.linalg.solve(J @ self.P @ J.T + S, J @ self.P).T
        d = K @ z
        A = np.eye(18) - K @ J
        self.P = A @ self.P @ A.T + K @ S @ K.T
        self.p, self.v, self.R = self.p + d[:3], self.v + d[3:6], self.R @ exp3(d[6:9])
        self.ba, self.bg, self.g = self.ba + d[9:12], self.bg + d[12:15], self.g + d[15:]
        u, _, w = np.linalg.svd(self.R)
        self.R = u @ w
