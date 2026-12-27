"""LiDAR-inertial odometry: an error-state Kalman filter carried on by the IMU at 200 Hz, corrected ten times a second by the registration of the de-skewed scan
against a local voxel map (small_gicp, planes against planes). Comparison with ready-made odometries: README.

State: p, v (map frame), R (body to map), accelerometer offset, gyro offset, gravity vector g, the turn C of the LiDAR against its believed mounting,
and k, by how much the wheels roll further than their radius says; 22 error states [dp, dv, dth (body), dba, dbg, dg, de, dk]. The registration comes with its 6 x 6 information matrix: along a direction the scene does not fix (a long wall) it has
none, and the IMU carries on alone.
Vertical: the first attitude comes from the mean specific force, wrong by 10 deg and more when the robot is speeding up. The map is therefore levelled by g whenever g shows a lean
that is clearly larger than its own uncertainty: map, state and in the first 30 s (through `levelled`, for whoever keeps them) all poses so far are turned about the place where the robot is.
Mounting: which angles show. Every turn on the spot has the IMU's axis and the LiDAR's axis for the same turn: that gives the turns about x and y (sideways and ahead). The turn about z shows only
when the body pitches or rolls, or in the direction of the push when speeding up: weakly. The place of the LiDAR is not estimated.
Wheels (optional): their speed holds the pose along the way where the scene does not (a long smooth wall, open ground, no scan at all). A reading that does not fit (slip, a step) is left out.
A scan that comes too late is left out: call with x = None, the IMU carries on, nothing is queued."""
import collections
import math

import numba as nb
import numpy as np
import small_gicp

import faces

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
        F = np.eye(len(P))
        for i in range(3):
            F[i, 3 + i], F[3 + i, 15 + i], F[6 + i, 12 + i] = dt, dt, -dt
        F[3:6, 6:9], F[3:6, 9:12], F[6:9, 6:9] = -(R @ skew(f)) * dt, -R * dt, exp3(-w * dt)
        P = F @ P @ F.T
        for i in range(3):
            P[3 + i, 3 + i] += q[0] ** 2 * dt
            P[6 + i, 6 + i] += q[1] ** 2 * dt
            P[9 + i, 9 + i] += q[2] ** 2 * dt
            P[12 + i, 12 + i] += q[3] ** 2 * dt
            P[15 + i, 15 + i] += q[4] ** 2 * dt
        p = p + v * dt + 0.5 * a * dt * dt
        v = v + a * dt
        R = R @ H @ H
        t = I[k, 0]
        T[k + 1], X[k + 1], Q[k + 1] = t, p, R
    return t, p, v, R, P, T, X, Q


@nb.njit(cache=True, parallel=True)
def deskew(x, s, T, X, Q, p, R):
    """Points x (IMU-centred, body axes) at times s, put into the frame of pose (p, R)."""
    y, n = np.empty_like(x), len(T)
    W, S, A, B = np.empty((n - 1, 3)), np.empty(n - 1), np.empty((n - 1, 3, 3)), np.empty((n - 1, 2, 3))
    for k in range(n - 1):                                         # between two stamps: a turn about one axis and a straight way
        w = log3(Q[k].T @ Q[k + 1])
        S[k] = math.sqrt(w[0] ** 2 + w[1] ** 2 + w[2] ** 2)
        W[k], A[k], B[k, 0], B[k, 1] = w / max(S[k], 1e-12), R.T @ Q[k], R.T @ (X[k] - p), R.T @ (X[k + 1] - X[k])
    for i in nb.prange(len(x)):
        k = min(max(np.searchsorted(T, s[i]) - 1, 0), n - 2)
        u = (s[i] - T[k]) / (T[k + 1] - T[k])
        a, b, c, x0, x1, x2 = W[k, 0], W[k, 1], W[k, 2], x[i, 0], x[i, 1], x[i, 2]
        g, h = math.sin(S[k] * u), 1 - math.cos(S[k] * u)
        c0, c1, c2 = b * x2 - c * x1, c * x0 - a * x2, a * x1 - b * x0
        v0, v1, v2 = x0 + g * c0 + h * (b * c2 - c * c1), x1 + g * c1 + h * (c * c0 - a * c2), x2 + g * c2 + h * (a * c1 - b * c0)
        for j in range(3):
            y[i, j] = A[k, j, 0] * v0 + A[k, j, 1] * v1 + A[k, j, 2] * v2 + B[k, 0, j] + u * B[k, 1, j]
    return y


FAST = 2.0                                                         # m/s: nobody carries it faster (assumed)
NS, ROLL = 22, 0.295                                               # states; rolling radius of the main wheels (m): measured on the tuning drive (the ball is 0.3145, it stands on its two crowns)


class LIO:
    def __init__(self, T_bi=None, T_bl=None, voxel=0.3, down=0.2, neighbours=10, corr=0.4, span=15.0, min_range=0.35, max_range=40.0, scale=0.05, floor_t=0.003, floor_r=0.1, threads=1,
                 q=(0.05, 0.004, 3e-4, 5e-5), bend=0.005, move=0.05, level=1, mount=0.5, cal=None, faces=1, **_):
        """faces: the two sides of a wall are kept apart in the map (faces.py). mount: how far (deg, 1 sigma) the LiDAR may be turned against its believed mounting; 0: not estimated.
        cal: what `calibration` gave at the end of an earlier drive: mounting angles, offsets of the IMU, rolling radius.
        bend: the map bends as it grows, so its vertical may walk (m/s2 per root second)."""
        self.o = dict(voxel=voxel, down=down, k=int(neighbours), corr=corr, rmin=min_range, rmax=max_range, scale=scale, threads=int(threads), move=move, level=level, span=span, faces=faces)
        self.floor = np.diag([math.radians(floor_r) ** 2] * 3 + [floor_t ** 2] * 3)
        self.at = np.zeros(3) if T_bi is None else np.asarray(T_bi)[:3, 3].copy()
        self.l = (np.zeros(3) if T_bl is None else np.asarray(T_bl)[:3, 3]) - self.at        # the LiDAR seen from the IMU
        self.cal, self.C, self.mount = cal, np.eye(3) if cal is None else exp3(np.array(cal["mount"], float)), math.radians(mount if cal is None else min(mount, 0.1))
        self.q, self.k, self.slips, self.refused = np.r_[q, bend], 0.0, 0, 0
        self.map, self.next, self.gone, self.n_kept, self.older = self._new_map(), self._new_map(), 0.0, 0, collections.deque(maxlen=int(span / 0.25))
        self.t, self.info, self.key, self.kept, self.levelled, self.level_at, self.bad, self.anew = None, {}, None, collections.deque(maxlen=20), None, None, 0, []
        self.pulls, self.air, self.agree, self.up_, self.sound = [], False, 0, False, None
        self.felt, self.rise, self.pull, self.share = np.zeros((0, 3)), [], np.zeros(2), collections.deque([1.0], maxlen=10)

    def _new_map(self):
        return faces.Map(self.o["voxel"], bool(self.o["faces"]))   # nothing is forgotten by time; see _insert

    def _insert(self, c, T):
        """The map holds the last `span` to 2 * `span` metres of way and no more: every scan goes into two maps, and when the younger one has `span` metres in it, it takes over. Kept longer, the
        first map of a place comes back into sight after a round with the drift of the round in it, and pulls the pose over by 0.1 to 0.2 m within a second or two (measured)."""
        faces.insert((self.map, self.next), c, T)
        if self.key is not None:
            self.gone += np.linalg.norm(self.p - self.key[0])
        if self.gone > self.o["span"]:
            self.map, self.next, self.gone = self.next, self._new_map(), 0.0
        if len(self.kept) == self.kept.maxlen:                     # for building it anew: the last scans all, older ones every fifth
            self.n_kept += 1
            if self.n_kept % 5 == 0:
                self.older.append(self.kept[0])
        self.kept.append((c, T))

    def _start(self, I):
        f = I[:, 4:7].mean(0) - (0 if self.cal is None else self.cal["ba"])
        z = f / np.linalg.norm(f)
        x = np.array([1.0, 0, 0]) - z[0] * z
        x /= np.linalg.norm(x)
        self.R = np.stack([x, np.cross(z, x), z])
        self.p, self.v, self.ba, self.bg, self.g = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3), np.array([0, 0, -G])
        a, w, r = 0.2, math.radians(1.0), 0.02                     # 1 sigma of the offsets (m/s2, rad/s) and of the rolling radius
        if self.cal is not None:                                   # (they wander with temperature and age: assumed)
            self.ba, self.bg, self.k, a, w, r = np.array(self.cal["ba"], float), np.array(self.cal["bg"], float), float(self.cal["roll"]), 0.03, math.radians(0.1), 0.005
        P = np.diag([1e-8] * 3 + [1.0] * 3 + [1e-8] * 3 + [a ** 2] * 3 + [w ** 2] * 3 + [2.0 ** 2] * 3 + [max(self.mount, 1e-7) ** 2] * 3 + [r ** 2])
        A = np.eye(NS)                                             # the first scan makes the map frame, with the mounting error in it: dth = -de, dp = -R [l] de
        A[6:9, 18:21], A[:3, 18:21] = -np.eye(3), -self.R @ skew(self.l)
        self.P = A @ P @ A.T
        self._flat()
        self.t = self.t0 = I[0, 0] - 0.005

    def pose(self):
        """Body in the map frame, 4 x 4."""
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.R, self.p - self.R @ self.at
        return T

    def calibration(self):
        return dict(mount=log3(self.C), ba=self.ba, bg=self.bg, roll=self.k)

    def up(self):
        """The vertical in the body, now."""
        return -self.R.T @ self.g / G

    def sure(self):
        """1 sigma of the place, level, along the direction known worst (m), by the filter's own reckoning. NOT how far the pose is off: the map it is held against rolls along with the robot. Its 95 % radius stays at 2 cm
        and covers the true drift in 9 to 10 % of all pieces of 100 m (9 drives). For that take slam.LIKELY. Good only for this: does the scene hold the pose at the moment, or not?"""
        return math.sqrt(max(np.linalg.eigvalsh(self.P[:2, :2])[-1], 0.0))

    def lost(self):
        """No scan has fitted the map lately (after a second of that the track is cut, see `anew`), or it is in somebody's hands or falling."""
        return self.bad >= 3 or self.air or self.up_

    def cut(self, why):
        """The track ends here and a new one begins, with a map of its own: nobody may conclude from what was before where it is now. By itself when no scan fits for a second, when the scans pull it more
        than 0.8 m (0.5 m if meanwhile a tenth of a scan has not fitted) or 10 deg away from IMU and wheels within a second (only what the scan itself fixes to 5 cm counts in full: along a smooth street front it wanders;
        ordinary drives: at most 0.47 m and 4.8 deg), when it moves while the wheels stand, when it falls, and when it goes up or down
        without driving (`_lifted`). All that needs nothing but LiDAR, IMU and wheel angles. The low level could say it better, see `hands`.
        Kept in `anew`: time, why, the last moment when everything was sound, and how far (m) it can have got since then at most."""
        self.map, self.next, self.gone, self.key, self.bad, self.pulls = self._new_map(), self._new_map(), 0.0, None, 0, []
        self.kept.clear(), self.older.clear()
        self.P[3:6, 3:6] += np.eye(3)                              # its speed has to be found anew
        self.anew.append((self.t, why, self.sound, FAST * (self.t - self.sound) + 1.5 if self.sound is not None else math.inf))
        self.air, self.agree = False, 0

    def _lifted(self, I, p0):
        """Falls: less than 2.5 m/s2 felt over 0.12 s (ordinary drives: 1600 s, least 2.7 over 0.1 s). Lifted or set down: within a second 0.12 m more up or down than a slope of 0.35 gives for that way."""
        f = np.r_[self.felt, I[:, 4:7] - self.ba]
        self.felt, c, n = f[-24:], np.cumsum(np.r_[np.zeros((1, 3)), f], 0), max(int(round(0.12 / np.median(np.diff(I[:, 0])))), 1)
        falls = len(c) > n and np.linalg.norm(c[n:] - c[:-n], axis=1).min() / n < 2.5
        u, d = -self.g / G, self.p - p0
        self.rise = [q for q in self.rise if q[0] > self.t - 1.0] + [(self.t, u @ d, np.linalg.norm(d - (u @ d) * u))]
        z, h = np.array(self.rise)[:, 1:].sum(0)
        why = "falls" if falls else "goes up or down without driving" if abs(z) - 0.35 * h > 0.12 else None
        if why:
            self.rise, self.felt = [], np.zeros((0, 3))
            if not self.air and not self.up_ and self.key is not None and self._calm():
                self.cut(why)
                self.air = True
            self.agree = 0

    def _calm(self):
        """Its speed is not known at first, neither after switching on nor after a cut: for a second the signs of a jump mean nothing."""
        return self.t - max([self.t0] + [q[0] for q in self.anew[-1:]]) > 1.0

    def hands(self, up):
        """To be told by the low level with every scan: have the wheels carried nothing for 0.3 s or more? The way in the air belongs to no map, and the wheels say nothing about it."""
        if up != self.up_:
            self.cut("wheels carry nothing" if up else "wheels carry again")
        self.up_ = up

    def vertical(self):
        """How far the map leans by the filter's own knowledge, and how well that is known (deg)."""
        u = -self.g / np.linalg.norm(self.g)
        N = np.eye(3) - np.outer(u, u)
        s = math.sqrt(max(np.linalg.eigvalsh(N @ self.P[15:18, 15:18] @ N)[-1], 0)) / G
        return math.degrees(math.atan2(math.hypot(u[0], u[1]), u[2])), math.degrees(s)

    def __call__(self, x, s, I, W=None, *, save_motion=False):
        """One scan (points in the body frame as the mounting is believed, their times; or None) and the IMU rows since the last one. W: angles of the main
        wheels since the last scan (time, left, right). Returns the pose at self.t (the last IMU stamp)."""
        self.levelled = None
        nb.set_num_threads(min(max(self.o["threads"], 1), nb.config.NUMBA_NUM_THREADS))
        if self.t is None:
            self._start(I)
        p0 = self.p
        self.t, self.p, self.v, self.R, self.P, T, X, Q = propagate(I, self.t, self.p, self.v, self.R, self.ba, self.bg, self.g, self.P, self.q, self.at)
        if W is not None and not self.up_:
            self._wheels(W, I)
        # Save only the linearisation used to de-skew this sweep. Never
        # hand a previous point cloud to a reader when this scan was lost.
        self.sweep_motion = self.innovation = self.cloud = None
        if save_motion:
            from timed_sweep import SweepMotion
            self.sweep_motion = SweepMotion(T, X, Q, self.p.copy(), self.R.copy())
        if x is None or len(x) < 500:
            self.bad += x is not None
            self._lifted(I, p0)
            return self.pose()
        r = np.einsum("ij,ij->i", x, x)
        k = (r > self.o["rmin"] ** 2) & (r < self.o["rmax"] ** 2)
        y = deskew((x[k] - self.at - self.l) @ self.C.T + self.l, s[k], T, X, Q, self.p, self.R)
        c, _ = small_gicp.preprocess_points(y, self.o["down"], self.o["k"], self.o["threads"])
        self.cloud = y
        T1, ok = self._T(), True
        if self.key is not None:
            sp = math.sqrt(max(np.linalg.eigvalsh(self.P[:3, :3])[-1], 0))
            m = faces.align(self.map, c, T1, float(np.clip(3 * sp, self.o["corr"], 1.5)))
            ok = self._update(m.T_target_source, m.H, m.num_inliers / max(c.size(), 1))
            self.info = dict(n=c.size(), inliers=m.num_inliers, it=m.iterations, err=m.error, ok=ok)
            self.bad = 0 if ok else self.bad + 1
            T1 = self._T() @ self._turn
            self.pulls = [q for q in self.pulls if q[0] > self.t - 1.0]
            self.share.append(m.num_inliers / max(c.size(), 1))    # of the last second
            *self.pull, tug = np.linalg.norm(sum((np.array(q[1:]) for q in self.pulls), np.zeros((3, 3))), axis=1)
            if self.bad >= 10:                                     # it does not come back to the old map: driven on without sight, or carried with its eyes shut
                self.cut("no scan fits")
            elif self._calm() and (tug > (0.8 if min(self.share) > 0.9 else 0.5) or self.pull[1] > math.radians(10)):
                self.cut("scans pull it away")
            self._lifted(I, p0)
            if ok and self.bad == 0 and self.key is not None and not self.air and not self.up_ and self.pull[0] < 0.3 and self.pull[1] < 0.1 and self.t - max([-math.inf] + [q[0] for q in self.anew[-1:]]) > 3.0:
                self.sound = self.t
            ok |= self.key is None                                 # a new map from here, where IMU and wheels say it is
        if ok and (self.key is None or np.linalg.norm(self.p - self.key[0]) > self.o["move"] or np.linalg.norm(log3(self.key[1].T @ self.R)) > 0.05 or self.t - self.key[2] > 1.0):
            self._insert(c, T1)
            self.key = (self.p.copy(), self.R.copy(), self.t)
            if self.o["level"]:
                self._level()
        return self.pose()

    def _wheels(self, W, I, last=0.05):
        """Speed of the axle ahead from the last 50 ms; none sideways and none away from the ground (loosely: kerbs, and the body does not stand quite upright on it)."""
        a = W[np.searchsorted(W[:, 0], W[-1, 0] - last - 1e-4)]
        dt = W[-1, 0] - a[0]
        if dt < 0.5 * last:
            return
        w = I[I[:, 0] > self.t - last, 1:4].mean(0) - self.bg
        v = ROLL * ((W[-1, 1:] - a[1:]).mean() / dt + w[1])        # the wheels turn against the body, and the body turns too
        u = self.R.T @ self.v - np.cross(w, self.at)
        z = np.array([(1 + self.k) * v, 0, 0]) - u
        if self.air:                                               # in somebody's hands, or falling: the wheels say nothing, until they agree with the scans again for half a second
            self.agree = self.agree + 1 if np.abs(z).max() < 0.15 + 0.05 * abs(v) else 0
            if self.agree >= 5:
                self.cut("wheels carry again")
            return
        J = np.zeros((3, NS))
        J[:, 3:6], J[:, 6:9], J[0, 21] = self.R.T, skew(self.R.T @ self.v), -v
        S = np.diag([0.03 ** 2 + (0.02 * v) ** 2 + (0.03 * w[2]) ** 2, 0.05 ** 2 + (0.05 * v) ** 2 + (0.03 * w[2]) ** 2, 0.05 ** 2 + (0.1 * v) ** 2])
        if z @ np.linalg.solve(J @ self.P @ J.T + S, z) > 14:
            self.slips, self.refused = self.slips + 1, self.refused + 1
            if self.refused == 3 and abs(v) < 0.05 and self.key is not None:
                self.cut("moves while the wheels stand")
                self.air = True
                return
            if self.refused < 5:
                return
            S = S * 100                                            # half a second: rather the filter is wrong than the wheels
        else:
            self.refused = 0
        self._correct(z, J, S)

    def _T(self):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.R, self.p
        return T

    def _level(self):
        lean, known = self.vertical()
        if lean < max(1.5 * known, 0.1 if self.t - self.t0 < 30 else 0.25):
            return
        u = -self.g / np.linalg.norm(self.g)
        L = exp3(np.cross(u, [0, 0, 1.0]) / max(math.hypot(u[0], u[1]), 1e-12) * math.radians(lean))
        A = np.eye(4)
        A[:3, :3], A[:3, 3] = L, self.p - L @ self.p               # about the robot: its place does not jump
        B = np.eye(NS)
        B[:3, :3], B[3:6, 3:6], B[15:18, 15:18] = L, L, L
        self.P, self.R, self.v, self.g = B @ self.P @ B.T, L @ self.R, L @ self.v, L @ self.g
        self.map, self.next, self.gone = self._new_map(), self._new_map(), 0.0
        self.kept, self.older = [collections.deque([(c, A @ T) for c, T in k], maxlen=k.maxlen) for k in (self.kept, self.older)]
        for c, T in [*self.older, *self.kept]:
            self.map.insert(c, T)
        self.key = (self.p.copy(), self.R.copy(), self.t)
        self.levelled, self.level_at = A, self.t
        self.whole = self.t - self.t0 < 30                         # at the start the whole map leans; later it has bent, and what lies behind keeps its place

    def _flat(self):
        B, u = np.eye(NS), self.g / G
        B[15:18, 15:18] -= np.outer(u, u)
        self.P = B @ self.P @ B.T

    def _correct(self, z, J, S):
        K = np.linalg.solve(J @ self.P @ J.T + S, J @ self.P).T
        d = K @ z
        A = np.eye(NS) - K @ J
        self.P = A @ self.P @ A.T + K @ S @ K.T
        self.p, self.v, self.R = self.p + d[:3], self.v + d[3:6], self.R @ exp3(d[6:9])
        self.ba, self.bg, self.g = self.ba + d[9:12], self.bg + d[12:15], self.g + d[15:18]
        u, _, w = np.linalg.svd(self.R)
        self.R = u @ w
        self.g *= G / np.linalg.norm(self.g)                       # a direction only: its length is known, so nothing may move or be uncertain along it
        self._flat()
        self.k += d[21]
        E = exp3(d[18:21])
        self.C = E @ self.C
        return E

    def _update(self, M, H, share):
        """Registration M with information H (order rotation, translation, both in the body). False: it does not fit, nothing is changed."""
        self._turn = np.eye(4)
        w, U = np.linalg.eigh((H + H.T) / 2 * self.o["scale"])
        S = (U / np.maximum(w, 1e-6)) @ U.T + self.floor           # covariance; no information: huge
        z = np.r_[log3(self.R.T @ M[:3, :3]), self.R.T @ (M[:3, 3] - self.p)]
        J = np.zeros((6, NS))
        J[:3, 6:9], J[3:, :3] = np.eye(3), self.R.T
        J[:3, 18:21], J[3:, 18:21] = np.eye(3), skew(self.l)
        V = J @ self.P @ J.T + S
        if getattr(self, "sweep_motion", None) is not None:
            # Record the pre-fit residual and covariance. The independent
            # monitor must see rejected innovations too, before any reset.
            self.innovation = (z, V, J[:, 18:20].copy(), share)
        if share < 0.3 or z @ np.linalg.solve(V + np.diag([1e-4] * 3 + [1e-3] * 3), z) > 60:
            return False
        self.pulls.append((self.t, self.R @ z[3:], z[:3], self.R @ np.linalg.solve(np.eye(3) + S[3:, 3:] / 0.05 ** 2, z[3:])))
        E = self._correct(z, J, S)
        self._turn[:3, :3], self._turn[:3, 3] = E, self.l - E @ self.l      # this scan was de-skewed with the mounting as believed before
        return True
