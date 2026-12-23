"""
Do the sensors see what they must? The robot stands on ground, so each sensor has to return a plausible number of points from
it, at the right height. Judged over the last 2 s, all the time: a dead or displaced sensor is reported, not worked around in silence.

    h = Health(); h.update(t, pos, R, lidar, [front, rear]); h.state      # {"lidar": "ok", "depth front": "dead: ...", ...}
"""
import collections
import math

import numpy as np

from perception import AXLE

NAMES = ("lidar", "depth front", "depth rear")
# returns per frame from flat ground 0.5 - 2.5 m from the axle, by the sensors' data sheets and mounting; a tenth has to be there
# (somebody standing close, a wall, a blind sector, every third image lost: all of it leaves more)
EXPECT = dict(zip(NAMES, (2100, 850, 650)))
SHARE, WINDOW = 0.10, 2.0


class Health:
    def __init__(self, expect=EXPECT):
        self.expect, self.Q, self.t0 = expect, {n: collections.deque() for n in NAMES}, None
        self.state = dict.fromkeys(NAMES, "starting")
        self.n = dict.fromkeys(NAMES, 0)

    def update(self, t, pos, R, lidar, depth):
        self.t0 = t if self.t0 is None else self.t0
        plane = None
        for n, P in zip(NAMES, (lidar, *depth)):
            q = self.Q[n]
            off, k = np.nan, 0
            if len(P):
                P = P[::4] @ R.T
                r = np.hypot(P[:, 0], P[:, 1])
                g = (r > 0.5) & (r < 2.5) & (np.abs(P[:, 2] + AXLE) < 0.12 + 0.47 * r)            # ground up to 25 deg steep, and kerbs
                k = 4 * int(g.sum())
                P = P[g & (r < 1.5)]
                A = np.c_[P[:, :2], np.ones(len(P))]
                if n == "lidar" and len(P) > 40:                    # the ground's plane, objects and steps left out; it has to pass under the wheels
                    w = np.ones(len(P), bool)
                    for _ in range(3):
                        plane = np.linalg.lstsq(A[w], P[w, 2], rcond=None)[0]
                        d = np.abs(P[:, 2] - A @ plane)
                        w = d <= max(np.median(d) * 2, 0.02)
                    if np.mean(np.abs(P[:, 2] - A @ plane) < 0.03) < 0.7:                          # no flat ground here: nothing to compare with
                        plane = None
                    else:
                        off = float(plane[2]) + AXLE * math.sqrt(1 + plane[0] ** 2 + plane[1] ** 2)
                elif plane is not None and len(P) > 40:             # the cameras have to see the same plane
                    d = P[:, 2] - A @ plane
                    off = float(np.median(d))
                    off = off if np.mean(np.abs(d - off) < 0.03) > 0.7 else np.nan
            q.append((t, k, off))
            while t - q[0][0] > WINDOW:
                q.popleft()
            self.n[n] = float(np.mean([a[1] for a in q]))
            if t - self.t0 < WINDOW - 0.05:
                continue
            h = [a[2] for a in q if np.isfinite(a[2])]
            off = float(np.median(h)) if len(h) >= 10 else 0.0
            if self.n[n] < SHARE * self.expect[n]:
                self.state[n] = f"dead: {self.n[n]:.0f} returns per frame from the ground, {self.expect[n]} are normal"
            elif abs(off) > 0.15:
                self.state[n] = f"displaced: sees the ground {100 * off:+.0f} cm off"
            else:
                self.state[n] = "ok"

    @property
    def bad(self):
        return [n for n in NAMES if self.state[n] not in ("ok", "starting")]
