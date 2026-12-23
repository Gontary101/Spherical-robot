"""
Scan-to-map matching, fused with odometry instead of applied to it.

Reference points are the mean hit positions of the map's object cells (ElevationMap.mx, my), seen from the same side as now and
not drawn a moment ago. A flat piece of surface tells the distance to it only, so directions the scene does not determine
(along a corridor) stay with odometry. What a match finds is weighted by its information against what odometry may have drifted
since the last one.
"""
import math

import numpy as np
from scipy import ndimage as ndi

from perception import CELL, HEAD, TALL, near_mask


def normals(obj, x, y, r=4):
    """For each object cell the normal of the line that the object cells around it (0.45 m) form, and whether they form one."""
    f = obj.astype(np.float64)
    U = lambda a: ndi.uniform_filter(a * f, 2 * r + 1, mode="constant")  # noqa: E731
    m = np.maximum(U(1.0), 1e-9)
    mx, my = U(x) / m, U(y) / m
    A, B, C = U(x * x) / m - mx * mx, U(x * y) / m - mx * my, U(y * y) / m - my * my
    s = np.hypot(A - C, 2 * B)
    phi = 0.5 * np.arctan2(2 * B, A - C) + math.pi / 2             # across the longest extent
    return np.cos(phi), np.sin(phi), (s > 0.8 * (A + C)) & (A + C > 0.05 ** 2)


class Matcher:
    SIGMA, FLOOR = 0.03, 0.008    # m: scatter of a return about its surface; error that all returns of a match share
    DRIFT = dict(lio=(0.012, 0.0, 0.0), wheel=(0.03, 0.01, 0.02))   # odometry: m per sqrt(m), rad per sqrt(m), rad per sqrt(s)
    CELLS = 8                                                       # so many must agree on a direction; one lone hit is off by 2 to 5 cm itself
    AGE = dict(lio=3.0, wheel=1.0)                                  # s: younger parts of the map are not matched against

    def __init__(self):
        self.P, self.last, self.t = np.diag([1e-4, 1e-4, 1e-6]), None, 0.0
        self.info = None

    def __call__(self, emap, pts, pose, tracks, t, mode):
        """Correction (dx, dy, dyaw about the robot) for the predicted pose, or None. pts: the scan at that pose."""
        q = self.DRIFT[mode]
        if self.last is not None:
            ds = float(np.hypot(*(pose[:2] - self.last)))
            self.P += np.diag([q[0] ** 2 * ds] * 2 + [q[1] ** 2 * ds + q[2] ** 2 * (t - self.t)])
        self.last, self.t = np.array(pose[:2], float), t
        m = self._match(emap, pts, np.asarray(pose[:2], float), tracks, self.AGE[mode], mode == "wheel")
        self.info = m
        if m is None:
            return None
        x, A = m
        S = np.diag([1, 1, 1 / 3.0])                               # yaw in metres at 3 m
        l, Q = np.linalg.eigh(S @ A @ S)
        l = np.maximum(l, 0) / (1 + self.FLOOR ** 2 * np.maximum(l, 0))
        A = np.linalg.inv(S) @ (Q * l) @ Q.T @ np.linalg.inv(S)
        Pi = np.linalg.inv(self.P)
        N = np.linalg.inv(Pi + A)
        d = N @ (A @ x)
        g = x @ A @ x - d @ (Pi + A) @ d                           # innovation in units of its covariance
        if g > 16.0:                                               # not the same place, or something moved
            return None
        self.P = N
        self.last = self.last + d[:2]
        return d

    @staticmethod
    def _posts(k, h, g, free, thru, rx, ry, at=0.20):
        """Which of the cells k, that form no line, are proven to be posts and so tell the position in every direction. A wall through the cell,
        however it runs, has one end in the half that faces the robot: so in that half rays must have gone past all round, lower than what was
        hit. A wall far away is hit here and there only; such lone hits belong to the pattern of the rays, travel with the robot and would drag
        the position along the wall, a little with every scan."""
        n, w = k.shape
        i, j = np.nonzero(k)
        a, ok = np.arctan2(-ry[i, j], -rx[i, j]), np.ones(len(i), bool)
        lo, hi = np.floor(g[i, j] * 10).astype(np.int64) + 1, np.floor(h[i, j] * 10).astype(np.int64)          # heights between ground and hit, as bits (fast.march)
        m, r = (1 << np.clip(hi - lo, 0, 16)) - 1, lo & 15
        m = (m << r | m >> 16 - r) & 0xFFFF
        for q in np.radians((-90, -45, 0, 45, 90)):
            y = np.clip(np.rint(i + at / CELL * np.sin(a + q)).astype(int), 0, n - 1)
            x = np.clip(np.rint(j + at / CELL * np.cos(a + q)).astype(int), 0, w - 1)
            ok &= (free[y, x] > 0) & ((thru[y, x] | thru[y, x] >> 16) & m != 0)
        out = np.zeros_like(k)
        out[i[ok], j[ok]] = True
        return out

    def _match(self, emap, pts, pose, tracks, age, turn, it=6):
        """Least squares over the reference points: (shift, information matrix), directions without information left at 0."""
        if not hasattr(emap, "g"):
            return None
        si, sj = emap.g_slices
        h, b, a = emap.h[si, sj], emap.born[si, sj], emap.side[si, sj]
        n = h.shape[0]
        x0, y0 = emap.org[0] + sj.start * CELL - pose[0], emap.org[1] + si.start * CELL - pose[1]      # relative to the robot
        g = emap.g
        with np.errstate(invalid="ignore"):
            obj = (h - g > TALL) & (b >= 0) & (b < emap.t - age) & (emap.mn[si, sj] > 0)
        if obj.sum() < 15:
            return None
        rx, ry = emap.mx[si, sj] - pose[0], emap.my[si, sj] - pose[1]
        nx, ny, line = normals(obj, np.where(obj, rx, 0.0), np.where(obj, ry, 0.0))
        then, now = np.cos(a) * nx + np.sin(a) * ny, rx * nx + ry * ny
        obj &= np.where(line, then * now > 0, np.cos(a) * rx + np.sin(a) * ry > 0)        # a thin wall has two faces
        obj &= line | self._posts(obj & ~line, h, g, emap.t_free[si, sj], emap.thru[si, sj], rx, ry)
        if obj.sum() < 15:
            return None
        ni, nj = ndi.distance_transform_edt(~obj, return_distances=False, return_indices=True)
        q = pts[:, :2] - pose
        ix, iy = ((q[:, 0] - x0) / CELL).astype(np.int64), ((q[:, 1] - y0) / CELL).astype(np.int64)
        ok = (ix > 0) & (iy > 0) & (ix < n - 1) & (iy < n - 1)
        ok[ok] &= (pts[ok, 2] - g[iy[ok], ix[ok]] > TALL) & (pts[ok, 2] - g[iy[ok], ix[ok]] < HEAD)
        ok[ok] &= ~near_mask(pts[ok], tracks)
        q = q[ok]
        if len(q) < 40:
            return None
        q = q[:: max(1, len(q) // 900)]
        x = np.zeros(3)
        for k in range(it):
            c, s = math.cos(x[2]), math.sin(x[2])
            r = np.c_[c * q[:, 0] - s * q[:, 1], s * q[:, 0] + c * q[:, 1]]
            w = r + x[:2]
            j, i = [np.clip(((w[:, u] - o) / CELL).astype(np.int64), 0, n - 1) for u, o in ((0, x0), (1, y0))]
            i, j = ni[i, j], nj[i, j]
            dx, dy, u, v, L = w[:, 0] - rx[i, j], w[:, 1] - ry[i, j], nx[i, j], ny[i, j], line[i, j]
            e, f = dx * u + dy * v, -dx * v + dy * u               # across and along the surface
            gate = max(0.30 - 0.05 * k, 0.12)
            near = (np.abs(e) < gate) & (np.abs(f) < np.where(L, 0.10, gate))     # past the end of what the map holds of a wall: no match
            share = np.unique(i[near] * n + j[near]).size / max(near.sum(), 1)    # returns on one cell share its error
            W = near / (1 + (e / 0.05) ** 2) ** 2 * share / self.SIGMA ** 2
            V = near / (1 + (f / 0.05) ** 2) ** 2 * share / self.SIGMA ** 2 * ~L
            J, K = np.c_[u, v, (u * -r[:, 1] + v * r[:, 0]) * turn], np.c_[-v, u, (v * r[:, 1] + u * r[:, 0]) * turn]
            A = (J * W[:, None]).T @ J + (K * V[:, None]).T @ K
            b_ = (J * W[:, None]).T @ e + (K * V[:, None]).T @ f
            S = np.array([1, 1, 1 / 3.0])
            l, Q = np.linalg.eigh(A * np.outer(S, S))
            Q, l = Q[:, l > self.CELLS / self.SIGMA ** 2], l[l > self.CELLS / self.SIGMA ** 2]      # a direction that few cells speak for: not known
            if len(l) == 0:
                return None
            d = S * (Q @ ((Q.T @ (S * b_)) / l))
            x -= d
            if np.abs(d).max() < 5e-4:
                break
        if np.hypot(x[0], x[1]) > 0.4 or abs(x[2]) > 0.2:
            return None
        Si = 1 / S
        return x, (Si[:, None] * Q * l) @ (Q.T * Si)
