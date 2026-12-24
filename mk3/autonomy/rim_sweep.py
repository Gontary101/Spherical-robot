"""Optional additional check on recovery motion against mapped obstacles.

Use only the odometry-frame rolling map of range returns. Unknown cells
do not count as positive evidence. This module can only veto an existing
candidate. The original checks on unknown terrain, drops and movers stay.
"""

import math
import numpy as np
from scipy import ndimage

import fast
from perception import CELL
from planner import BALL, ARMS


class Sweep:
    shape = np.array(((0.0, BALL), *ARMS))
    radius = np.max(np.abs(shape[:, 0]))

    @classmethod
    def from_observations(cls, m, xy):
        # The low sixteen bits record direct returns > 0.15 m over the
        # sensor-derived ground estimate (perception.ElevationMap._fuse).
        # Free rays subtract evidence. Guessed elevations lack these bits.
        # Cover the full 0.8 m manoeuvre and each disc, plus interpolation.
        si, sj, corner = m.window(xy, 48)
        crop = si, sj
        occ = np.isfinite(m.h[crop]) & (m.t_hit[crop] >= 0) & ((m.hb[crop] & 0xFFFF) != 0) & (m.ev[crop] > 0)
        return cls(occ, corner, CELL)

    def __init__(self, occ, corner, cell):
        self.cell = cell
        self.corner = np.asarray(corner)
        self.distance = None
        if occ.size and not occ.all():
            if occ.any():
                d = ndimage.distance_transform_edt(~occ) - ndimage.distance_transform_edt(occ)
                self.distance = (d - 0.5 * np.sign(d)) * self.cell
            else:
                self.distance = np.full(occ.shape, 9.0)

    def clearances(self, poses):
        a = poses[:, 2]
        centres = poses[:, :2] - self.corner
        axis = np.column_stack((np.cos(a), np.sin(a)))
        points = centres[:, None, :] + axis[:, None, :] * self.shape[None, :, 0, None]
        ij = points / self.cell - 0.5
        d = ndimage.map_coordinates(self.distance, [ij[:, :, 1], ij[:, :, 0]], order=1, cval=-np.inf)
        return d - self.shape[:, 1]

    def count(self, poses):
        """Longest prefix that never deepens an initial overlap. Interpolate
        prescribed paths with less than 10 mm of disc motion between tests.
        """
        if self.distance is None or not np.isfinite(poses).all():
            return 0
        if len(poses) < 2:
            return len(poses)
        delta = np.diff(poses, axis=0)
        delta[:, 2] = (delta[:, 2] + np.pi) % (2 * np.pi) - np.pi
        span = np.hypot(*delta[:, :2].T) + self.radius * np.abs(delta[:, 2])
        n = max(1, int(np.ceil(span.max() / 0.01)))
        f = (np.arange(1, n + 1, dtype=float) / n)[None, :, None]
        samples = poses[:-1, None, :] + delta[:, None, :] * f
        gaps = self.clearances(np.vstack((poses[0], samples.reshape(-1, 3))))
        if not np.isfinite(gaps[0]).all():
            return 0
        ok = (gaps[1:] >= np.minimum(gaps[0], 0.02) - 1.0e-8).all(axis=1)
        return len(poses) if ok.all() else 1 + int(np.argmin(ok)) // n

    def stop(self, x0, commands):
        # Same delayed state and brake continuation as fast.apart.
        x = np.empty((40, 5))
        fast._roll(x0, commands, 0.05, 0.2, x)
        poses = np.vstack((x0[:3], x[:, :3]))
        if self.count(poses) != len(poses):
            return False
        # A stopped axle can report a few cm/s of sensor noise. Do not rely
        # on that apparent retreat to allow a turn against an obstacle.
        if abs(commands[0, 0]) < 1.0e-8 and abs(commands[0, 1]) > 1.0e-8:
            still = x0.copy()
            still[3:] = 0.0
            fast._roll(still, commands, 0.05, 0.2, x)
            poses = np.vstack((still[:3], x[:, :3]))
            return self.count(poses) == len(poses)
        return True
