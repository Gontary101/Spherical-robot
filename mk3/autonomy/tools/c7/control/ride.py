"""
Uneven ground. The robot stands on two crowns 2 HO apart with its centre of mass higher than that is wide, so between two bumps it
rocks from one crown to the other, and hard tyres take little of that energy away (22 % of the speed per touchdown). Two things
keep it upright:
  speed    a bump that turns the axle by dphi/ds rad per metre throws the robot up with v dphi/ds rad/s: the map sets the speed;
           what the map does not show is felt as rocking and lowers it too;
  tips     while the raised crown comes down, both tips push: they stand near the middle and take the energy out.
(Beyond 19 deg the ball's shoulder carries and it comes back by itself, however far it leans.)
"""
import math

import numpy as np

import wbc as W
from wbc import G, HO, clamp

LEVER = 0.07                               # m, a tip's lower wheel to the crown the robot leans on
YL, YR = np.array([W.S.WHEEL_IN * 1e-3 + 0.004, HO]), np.array([-W.S.WHEEL_IN * 1e-3 - 0.004, -HO])

BESIDE = HO + 0.06

GATE, GATE_KNOWN = 0.012, 0.020            # m, steps up to this both maps show on smooth ground now and then (they slow it on 8 % of its way); the same on a floor known to be smooth
AGREE = 0.5                                # the two maps speak of the same edge when the lower one shows at least this share of the higher one
# m/s at which the worst of the runs stays within 90 % of what tread, tips and arms take again and again, up to 30 deg askew (bench/tools/edgespeed.py)
ONE = np.array([[0.012, 0.015, 0.030], [0.50, 0.40, 0.40]])                # height of one edge (m): m/s
ROW = np.array([[0.012, 0.018, 0.024, 0.030], [0.40, 0.35, 0.30, 0.25]])     # one after the other, 0.3 to 0.6 m apart


def v_edge(e, gate=GATE, table=ONE):
    """The speed (m/s) at which the parts take an edge of height e (m) again and again; 9: such a low one is not told from the maps' noise."""
    e = np.asarray(e, float)
    v = np.where(e > table[0, -1], table[1, -1] * np.sqrt(table[0, -1] / np.maximum(e, 1e-3)), np.interp(e, *table))
    return np.where(e > gate, v, 9.0)


def steps(h, m=4, k=1, n=31):
    """Edges under each tyre: (2, x), m. h: (4, x), rows from left to right, two to a tyre, a sample every 2 cm. The mean of 8 cm behind each place against that of 8 cm
    before it, 2 cm to each side left out (the map smears an edge over 8 to 10 cm: without the gap it reads three quarters of it), less the slope there (the median
    over 0.6 m: an edge is short, a slope is not; 8 deg would be 14 mm)."""
    p = np.pad((h[[0, 2]] + h[[1, 3]]) / 2, ((0, 0), (m + k, m + k)), "edge")
    c = np.concatenate([np.zeros((2, 1)), np.cumsum(p, 1)], 1)
    i = np.arange(h.shape[1]) + m + k
    q = (c[:, i + k + m] - c[:, i + k] - c[:, i - k] + c[:, i - k - m]) / m
    s = np.pad(q, ((0, 0), (n // 2, n // 2)), "edge")
    return q - np.median(np.lib.stride_tricks.sliding_window_view(s, n, 1), 2)


def seen(h, height, x, y):
    """Edges under each tyre (2, x), m, out of both maps: the one the low level places its feet by (2 cm cells: what steps() reads in it) and the planner's
    (height.steps, the mean of all looks at an edge, 5 cm cells), if there is one: their mean where they agree, else the lower. Each alone invents an edge every
    3 to 5 m in the town; their errors have little in common. At the same number of invented ones this misses fewer than the lower one of the two alone
    (18 mm: 28 of 100 instead of 41; 24 mm: none)."""
    q = np.abs(steps(h[:4]))
    if hasattr(height, "steps"):
        t = height.steps(x[:4], y[:4])
        t = np.pad(np.maximum(t[[0, 2]], t[[1, 3]]), ((0, 0), (4, 4)), "edge")               # (within 8 cm: one of them is 5 cm coarse and may have slipped)
        t = np.lib.stride_tricks.sliding_window_view(t, 9, 1).max(2)
        lo = np.minimum(q, t)
        q = np.where(lo > AGREE * np.maximum(q, t), (q + t) / 2, lo)
    return q


def calm(h, q, w, gate=GATE):
    """The ground without the map's noise: rows averaged over w samples to each side, but not across an edge."""
    keep = np.array([np.convolve(x, np.ones(2 * w), "full")[w:w + len(x)] > 0 for x in q > gate])
    c = np.cumsum(np.pad(h, ((0, 0), (w + 1, w)), "edge"), 1)
    return np.where(np.concatenate([keep[[0, 0, 1, 1]], np.repeat(keep.any(0)[None], len(h) - 4, 0)]), h, (c[:, 2 * w + 1:] - c[:, :-2 * w - 1]) / (2 * w + 1))


class Ride:
    KICK = 0.8                             # rad/s the ground may throw the robot with on level ground: 15 % of the energy that tips it over
    KICK_E = 0.5                           # the same where an edge does it: the raised tyre comes down on the next edge, which stands little
    W_ROLL = 16.0                          # rad/s, rolling on the springs of its treads
    BRAKE, LAG = 1.5, 0.08                 # m/s^2 to slow down for them, s until it does
    SOFT = 0.035                           # rad it leans in a turn just by the compression of the treads
    ACROSS = 0.66                          # side slope of the axle it does not enter, share of the one that tips it over
    EDGE = 0.025                           # m it falls away there, from its inner edge to 6 cm outside
    OFF = 0.12                             # m it stops before such a slope (a wheel that slips off an edge beside it falls sideways)
    V_SIDE = 1.5                           # m/s, see look()
    BLOW, V_BLOW, M_BLOW = 6.0, 0.35, 1.0  # m/s^2 up or down at 1 m/s that no smooth ground gives (3), an edge of 6 mm does (7 to 13): it takes the next 1 m at 0.35 m/s
    E_FREE, E_MAX, V_CALM, T_CALM = 0.10, 0.40, 0.9, 0.6     # rocking energy without / with full slow-down, m/s, s of memory
    XF = np.arange(-0.10, 1.69, 0.02)
    XS = XF[::2]
    U = np.arange(-7, 8) * 0.04
    CAP = np.sqrt(W.R ** 2 - U ** 2) - W.R

    LEVEL, LONG = 0.105, 12                # side slope (6 deg on the map: 5 are allowed) it drives onto, mean over 0.48 m
    NO_BRAKE = 0.9                         # share of the braking it loses with the front tip up
    V_LEAN = 0.08                          # m/s while it leans or rocks hard
    P_MAX = 105.0                          # N of a tip's push: the ground gives 0.7 of it sideways, and the tip stands 80 N
    VZ = -0.05                             # m/s, the tips push only while the robot comes down faster than this

    def __init__(self, body):
        h = W.R - body.zc
        self.I = 0.034 * body.M + body.M * (HO ** 2 + h ** 2)         # rolling about a crown
        self.m, self.h, self.lean_out, self.lean_in = body.M * G, h, math.atan(HO / h), math.atan(YL[0] / h)       # tips over at lean
        self.PUSH = body.M * G * HO / (2 * LEVER) / 1.0                  # N per rad/s, the crown comes down at 1 rad/s at most
        self.reset()

    def reset(self):
        self.k, self.rate, self.acc, self.w1, self.down, self.side, self.t_up = 0, 0.0, 0.0, 0.0, False, 1.0, 0.0
        self.v_near, self.v_far, self.v_feel, self.E = 9.0, 9.0, 9.0, 0.0
        self.askew = 9.0                                       # m to ground that leans to the side more than allowed
        self.lean, self.az, self.vz1, self.lost, self.t_hit = self.lean_out, 0.0, 0.0, 0.0, 0.0
        self.side_slope, self.lim, self.out, self.wall, self.hit, self.gate = 0.0, 9.0, False, False, 0.0, GATE

    def look(self, s, height, v):
        """Speed limit from the map: the next 1.7 m every 10th step, the 1.7 m after that in between when it goes fast."""
        self.k += 1
        far = self.k % 10 == 6 and abs(s["v"]) > 1.4
        if self.k % 10 != 1 and not far:
            return
        d = 1 if v >= 0 else -1
        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        X, Y = d * (self.XF[None, :] + 1.7 * far), np.concatenate([YL, YR, [BESIDE, -BESIDE]])[:, None]
        X, Y = s["pos"][0] + c * X - sn * Y, s["pos"][1] + sn * X + c * Y
        h = height(X, Y)
        q = seen(h, height, X, Y)
        h, q = h[:, ::2], np.maximum(q[:, ::2], q[:, 1::2])
        h = calm(h, q, 5, self.gate)
        p = np.concatenate([np.repeat(h[:, :1], 7, 1), h, np.repeat(h[:, -1:], 7, 1)], 1)
        z = (np.lib.stride_tricks.sliding_window_view(p, 15, 1) + self.CAP).max(2)             # each tyre's inner and outer edge
        phi = (np.maximum(z[0], z[1]) - np.maximum(z[2], z[3])) / (2 * W.HW)
        # where the ground falls away under the lower tyre it stands on its inner edge and tips over that much earlier
        drop = np.where(phi > 0, z[2] - z[3], z[0] - z[1])
        drop = (np.concatenate([drop[:1], drop[:-1]]) + drop + np.concatenate([drop[1:], drop[-1:]])) / 3
        tips = np.where(drop > 0.007, self.lean_in, self.lean_out)
        step = np.abs(phi[3:] - phi[:-3])                      # change of the axle's side slope over 12 cm
        dist = np.maximum(self.XS[1:-2] - 0.05 - self.LAG * abs(s["v"]) + 1.7 * far, 0.0)
        left = np.clip(1 - np.abs(np.arctan(phi[1:-2])) / tips[1:-2], 0.05, 1.0)      # (squared: share of the tipping energy the side slope leaves)
        ok = self.KICK * left                                  # rad/s it may be thrown with
        # an undulation turns it with v dphi/ds; an edge of height h with the slope sqrt(2 h / R) at which a wheel starts to climb it,
        # but never faster than the treads' springs do
        v0 = ok * 0.12 / np.maximum(step, 1e-3)
        edge = min(self.KICK_E, self.KICK) * left * 2 * W.HW / np.sqrt(2 * np.maximum(step, 1e-4) * 2 * W.HW / W.R)
        v0 = np.where(self.W_ROLL * step > ok * min(self.KICK_E / self.KICK, 1.0), np.minimum(v0, edge), v0)
        # on uneven ground also what the side slope leaves of the energy that tips the robot over
        v0 = np.where(step > 0.03, np.minimum(v0, self.V_SIDE * left ** 2), v0)
        v0 = np.minimum(v0, v_edge(q.max(0)[2:-1], self.gate))    # an edge under one tyre or both: what tread, tips and arms take
        # before an edge up the front tip is in the air, and without it the robot can hardly brake: such stretches do not count
        rise = self.XS[1:-2][np.diff(h[:4], axis=1).max(0)[1:-1] > 0.008]
        x = self.XS[1:-2, None]
        free = 1.0 - self.NO_BRAKE * ((x > rise - 0.64 - 0.14 * abs(s["v"])) & (x < rise - 0.2)).any(1)
        lost = np.cumsum((1.0 - free) * (self.XS[1:-2] > 0)) * 0.04
        dist = np.maximum(dist - lost - self.lost * far, 0.0)
        if not far:
            self.lost = float(lost[-1])
        # not onto a side slope on which it could hardly stand (out of one it may always go)
        wall = (np.abs(phi[1:-2]) > self.ACROSS * tips[1:-2]) & (np.abs(phi[1:-2]) > abs(phi[2]) + 0.03)
        # nor where a tyre already hangs over an edge beside it: it slips off sideways
        slip = ((z[0] - z[1] > 0.008) & (z[0] - z[4] > self.EDGE) | (z[2] - z[3] > 0.008) & (z[2] - z[5] > self.EDGE))
        wall |= slip[1:-2] & ~slip[2]
        v = float(np.sqrt(np.where(wall, 0.0, np.maximum(v0, 0.08)) ** 2 + 2 * self.BRAKE * np.maximum(dist - self.OFF * wall, 0.0)).min())
        if not far:
            self.wall = bool((wall & ((self.XS[1:-2] < 0.5) | (dist < self.OFF + 0.03))).any())             # (there it stops, and says so)
        if far:
            self.v_far = v
        else:
            self.lean = float(tips[2])
            m = np.abs(np.convolve(phi[1:-2], np.ones(self.LONG) / self.LONG, "valid"))
            i = np.flatnonzero((m > self.LEVEL) & (m > abs(phi[2]) + 0.03))
            self.askew = float(self.XS[1 + i[0]]) if len(i) else 9.0
            self.v_near, self.side_slope = v, float(phi[2] + (phi[3] - phi[2]) * 0.5)
            self.v_far = self.v_far if abs(s["v"]) > 1.4 else 9.0

    def feel(self, s, dt, most=None):
        """Rocking from the gyro; returns the push of each tip (N). On one crown gravity turns the robot back at about 10 rad/s^2: first
        it brakes the way up, then it speeds up the way down. Only an acceleration that has been seen braking counts (a bump
        accelerates too, and pushing then would throw the robot over)."""
        w = s["roll_rate"]
        a = min(dt / 0.010, 1.0)
        self.acc += a * ((w - self.w1) / dt - self.acc)
        self.w1 = w
        self.rate += a * (w - self.rate)
        self.az += a * ((s["vz"] - self.vz1) / dt - self.az)
        self.vz1 = s["vz"]
        # an edge nobody saw: the next one in the row has to come slower. By its blow, which grows with the speed
        self.hit = self.M_BLOW if abs(self.az) > self.BLOW * max(abs(s["v"]), 0.5) and self.t_hit > 0.5 else max(self.hit - abs(s["v"]) * dt, 0.0)
        self.t_hit += dt
        # energy of the rocking (turning and raised) as a share of what it takes from this slope over the crown; its last peak counts
        top = self.m * self.h / math.cos(self.lean)
        up = lambda x: top * math.cos(self.lean - min(x, self.lean))
        rest = up(abs(self.side_slope))
        E = 0.5 * self.I * self.rate ** 2 + max(up(abs(s["roll"]) - self.SOFT) - rest, 0.0)
        self.E = max(E / max(top - rest, 0.3), self.E * (1 - dt / self.T_CALM))
        lim = max(self.V_CALM * (1 - self.E / self.E_MAX), self.V_LEAN) if self.E > self.E_FREE else 9.0
        self.v_feel = lim if lim < self.v_feel else min(self.v_feel + 0.8 * dt, 9.0) if self.v_feel < 2 else 9.0
        g = 1.0 if self.acc > 0 else -1.0
        if abs(self.acc) > 3.0 and self.rate * g < -0.05:
            self.t_up = self.t_up + dt if g == self.side else 0.0
            self.side = g
        elif self.acc * self.side < 1.0:                       # touchdown
            self.t_up = 0.0
        # (not while the whole robot goes up or falls freely: after a hop the push would lift it further each time)
        self.down = self.t_up > 0.02 and s["vz"] < self.VZ and self.az > -4.0 and g == self.side and self.rate * g > 0.06 and (self.side_slope - s["roll"]) * g > -0.05
        x = s["roll"] - self.side_slope
        self.out = self.E > 0.12 and abs(x) > self.SOFT and x * self.rate > 0                      # leaning onto one crown and still going
        lim = min(self.v_near, self.v_far, self.v_feel, self.V_BLOW if self.hit else 9.0)
        self.lim = min(lim, self.lim + 1.0 * dt) if lim < 3.0 else lim
        return clamp(self.PUSH * abs(self.rate), 0.0, most or self.P_MAX) if self.down else 0.0

    def limit(self):
        return self.lim
