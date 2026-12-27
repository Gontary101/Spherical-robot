"""One acquisition for odometry and local planning, with per-return timing."""
from dataclasses import dataclass

import math

import numpy as np


@dataclass(frozen=True)
class SweepMotion:
    """IMU trajectory used by registration, before the final scan correction.

    Expressing all measurements in the same scan-end frame lets a global
    correction of that frame move the whole scan rigidly. Calibration still
    belongs at ray time. A delayed rotation of the de-skewed points generally
    does not commute with the intervening body motions.
    """
    t: np.ndarray
    positions: np.ndarray
    rotations: np.ndarray
    p: np.ndarray
    R: np.ndarray

    def project(self, points, stamps, imu, eye, mounting):
        from lio import deskew
        points, stamps = np.asarray(points, dtype=float), np.asarray(stamps, dtype=float)
        if (stamps.ndim != 1 or points.shape != (len(stamps), 3) or
                self.t.ndim != 1 or len(self.t) < 2 or not np.all(np.diff(self.t) > 0) or
                self.positions.shape != (len(self.t), 3) or self.rotations.shape != (len(self.t), 3, 3) or
                self.R.shape != (3, 3) or self.p.shape != (3,) or np.shape(mounting) != (3, 3) or
                np.shape(eye) != (3,) or np.shape(imu) != (3,) or
                not all(np.isfinite(a).all() for a in (points, stamps, self.t, self.positions, self.rotations,
                                                       self.p, self.R, imu, eye, mounting))):
            raise ValueError('invalid sweep or inertial clock')
        if not len(stamps):
            return np.empty((0, 3))
        if stamps.min() < self.t[0] - 1e-9 or stamps.max() > self.t[-1] + 1e-9:
            raise ValueError('ray outside the IMU interval')
        rays = (points - eye) @ np.asarray(mounting).T + (np.asarray(eye) - imu)
        return deskew(rays, stamps, self.t, self.positions, self.rotations, self.p, self.R) + imu


def sample_mask(count, budget):
    """Thin emitted indices rather than echo indices, independently of visibility."""
    if not all(isinstance(a, (int, np.integer)) for a in (count, budget)) or not 0 < budget <= count:
        raise ValueError('invalid sample count')
    return np.diff(np.arange(count + 1, dtype=np.int64) * budget // count).astype(bool)


def ray_frame(q):
    """Normalize each interpolated quaternion, not just the first one."""
    q = np.asarray(q, dtype=float)
    if q.ndim != 2 or q.shape[1] != 4 or not np.isfinite(q).all():
        raise ValueError('invalid quaternion array')
    n = np.linalg.norm(q, axis=1)
    if not np.all(np.isfinite(n) & (n > 1e-12)):
        raise ValueError('degenerate quaternion')
    w, x, y, z = (q / n[:, None]).T
    return np.stack((1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y),
                     2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x),
                     2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)), axis=1).reshape(-1, 3, 3)


def tilt_innovation(residual, covariance, columns):
    """Least squares residual explained by a tilt at the optical centre.

    Pre-whiten the six scan residuals, keeping cross-covariances. The
    singular values of L^-1 A have units of inverse radians. The squared
    length of the projection is dimensionless. A singular view does not
    distinguish both tilt axes and is refused.
    """
    if np.shape(residual) != (6,) or np.shape(covariance) != (6, 6) or np.shape(columns) != (6, 2):
        raise ValueError('expected a 6D innovation and two tilt columns')
    if not all(np.isfinite(a).all() for a in (residual, covariance, columns)):
        raise ValueError('non-finite innovation')
    L = np.linalg.cholesky((covariance + covariance.T) * 0.5)
    y = np.linalg.solve(L, residual)
    U, s, Vh = np.linalg.svd(np.linalg.solve(L, columns), full_matrices=False)
    if s[-1] <= np.finfo(float).eps * 6 * s[0]:
        raise ValueError('rank-deficient tilt observation')
    u = U.T @ y
    return Vh.T @ (u / s), s, float(u @ u), float(y @ y)


def common_slope(first, second):
    """Largest vertical change per horizontal metre common to two tilts.

    For a unit horizontal ray, its height change under a tilt d is the
    dot product with sinc(|d|)*(-dy,dx). For vectors x,y so obtained, the
    maximum over ray directions of min(x.u, y.u) is the distance from the
    origin to the line segment [x,y]. Indeed the closest point p supports
    the convex hull in direction p/|p|. For opposite tilts a perpendicular
    ray gives zero.
    """
    def slope(d):
        x, y = d
        a = math.hypot(x, y)
        if not math.isfinite(a):
            raise ValueError('non-finite tilt')
        return (math.sin(a)/a if a else 1.) * np.array([-y, x])
    x, y = slope(first), slope(second)
    v = y - x
    den = v @ v
    t = np.clip(-(x @ v) / den, 0., 1.) if den else 0.
    return float(np.linalg.norm(x + t*v))


class MastWatch:
    """Scan conflict indicator, not a sensor diagnosis or a bias estimator.

    The reference line under the *nominal* bivariate Gaussian innovation
    model is P(chi2(2) >= limit) = 1e-4 per eligible scan. No assertion
    of calibrated tails or independence at mission scale. The standard
    registration overlap test is retained. The latch cannot clear itself
    just because the odometry has absorbed a step as an apparent movement.
    """
    limit = -2 * math.log(1.e-4)

    def __init__(self, *, distance=None, height=None):
        if distance is not None or height is not None:
            if (distance is None or height is None or
                    not np.isfinite([distance, height]).all() or not 0 < height < distance):
                raise ValueError('expected 0 < vertical allowance < observation distance')
        self.rows = []
        self.geometry = []
        self.distance, self.height = distance, height
        self.last = self.tripped = self.reason = None

    def observe(self, t, innovation, ready):
        previous, self.last = self.last, None
        if innovation is None:
            return
        z, V, A, share = innovation
        d, s, chi, total = tilt_innovation(z, V, A)
        eligible = ready and share >= .30
        persistent = False
        if self.distance is not None:
            # 1/s_min is the largest nominal standard deviation of d.
            # Refuse the geometric comparison if even that uncertainty
            # alone would use the full height allocation.
            resolved = eligible and self.distance / s[-1] <= self.height
            common = 0.
            paired = resolved and previous is not None and abs(t - previous[0] - .1) <= 1e-6
            if resolved:
                self.last = (t, d)
                if paired:
                    common = self.distance * common_slope(previous[1], d)
                    persistent = common >= self.height
            self.geometry.append((t, int(resolved), int(paired), common))
        if eligible and (chi >= self.limit or persistent) and self.tripped is None:
            self.tripped = t
            self.reason = 'innovation' if chi >= self.limit else 'height'
        # Columns: time, overlap, gate, estimated tilt change x and y [deg],
        # min/max whitened information amplitudes [/rad], projected and
        # full squared residual, latch status.
        self.rows.append((t, share, int(eligible), *np.degrees(d), s[-1], s[0],
                          chi, total, int(self.tripped is not None)))
