"""
Do the sensors see what they must? The robot stands on ground, so each sensor has to return a plausible number of points from
it, at the right height. Judged over the last 2 s, all the time: a dead or displaced sensor is reported, not worked around in silence.

    h = Health(); h.update(t, pos, R, lidar, [front, rear]); h.state      # {"lidar": "ok", "depth front": "dead: ...", ...}
"""
import collections

import numpy as np

from perception import AXLE

NAMES = ("lidar", "depth front", "depth rear")
# returns per frame from flat ground 0.5 - 2.5 m from the axle, by the sensors' data sheets and mounting; a tenth has to be there
# (somebody standing close, a wall, a blind sector, every third image lost: all of it leaves more)
EXPECT = dict(zip(NAMES, (3000, 1700, 1700)))
SHARE, WINDOW = 0.10, 2.0


class Health:
    def __init__(self, expect=EXPECT):
        self.expect, self.Q, self.t0 = expect, {n: collections.deque() for n in NAMES}, None
        self.state = dict.fromkeys(NAMES, "starting")
        self.n = dict.fromkeys(NAMES, 0)

    def update(self, t, pos, R, lidar, depth):
        self.t0 = t if self.t0 is None else self.t0
        for n, P in zip(NAMES, (lidar, *depth)):
            q = self.Q[n]
            z, k = np.zeros(0), 0
            if len(P):
                P = P[::4] @ R.T
                r = np.hypot(P[:, 0], P[:, 1])
                ring = (r > 0.5) & (r < 2.5)
                g = np.abs(P[:, 2] + AXLE) < 0.12 + 0.47 * r            # ground up to 25 deg steep, and kerbs
                k = 4 * int((ring & g).sum())
                z = P[ring & g & (r < 1.3), 2] + AXLE
            q.append((t, k, float(np.median(z)) if len(z) > 10 else np.nan))
            while t - q[0][0] > WINDOW:
                q.popleft()
            self.n[n] = float(np.mean([a[1] for a in q]))
            if t - self.t0 < WINDOW - 0.05:
                continue
            h = [a[2] for a in q if np.isfinite(a[2])]
            off = float(np.median(h)) if len(h) >= 5 else 0.0
            if self.n[n] < SHARE * self.expect[n]:
                self.state[n] = f"dead: {self.n[n]:.0f} returns per frame from the ground, {self.expect[n]} are normal"
            elif abs(off) > 0.15:
                self.state[n] = f"displaced: sees the ground {100 * off:+.0f} cm off"
            else:
                self.state[n] = "ok"

    @property
    def bad(self):
        return [n for n in NAMES if self.state[n] not in ("ok", "starting")]
