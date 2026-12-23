"""
Terrain under and ahead of the robot: small edges are rolled over with the tips lifted (Footing); anything the wheels cannot
grip is climbed, up or down, by following the contact plan of gait.py (Climber).

Climber turns the plan's policy into references for the force control, step by step: where the axle goes next, how the body
pitches, which tip stands, which one swings and where it lands. It stops for a swing that needs the robot to stand, holds the
wheels where they are and moves on when the tip carries; before a stretch without static support it gathers just the speed that
carries it across. A new plan is prepared in the background all the time from the newest map, so nothing depends on how the last
edge went.
"""
import math

import numpy as np

import gait as P
import wbc as W
from wbc import clamp

ROLL = math.radians(27)                    # contact angle a tyre rolls over without help (an edge of 32 mm)


def _over(z, k):
    """z[i + k/2] - z[i - k/2], as long as z."""
    p = np.concatenate([np.full(k // 2, z[0]), z, np.full(k - k // 2, z[-1])])
    return p[k:k + len(z)] - p[:len(z)]


def _smooth(z):
    p = np.concatenate([np.full(3, z[0]), z, np.full(3, z[-1])])
    return np.convolve(p, np.full(7, 1 / 7), "valid")


def _rise(z, k=0):
    """Height change over 40 mm (k = 1: 80 mm) between the means of two samples on either side."""
    p = np.concatenate([np.full(1 + k, z[0]), z, np.full(2 + k, z[-1])])
    n = len(z)
    return 0.5 * (p[2 + 2 * k:][:n] + p[3 + 2 * k:][:n] - p[1:][:n] - p[:n])


def _slope(z):
    """What a steady slope adds to _rise: the smaller one of the height changes over 180 mm to either side, 0 where they differ in sign
    (at an edge down the ground before it is not a slope)."""
    p = _smooth(np.concatenate([np.full(9, z[0]), z, np.full(9, z[-1])]))
    a, b = p[9:-9] - p[:-18], p[18:] - p[9:-9]
    return np.where(a * b > 0, np.sign(a) * np.minimum(np.abs(a), np.abs(b)), 0.0) * (2 / 9)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Footing:
    """Driving over small edges: a tip is lifted before an edge its little wheel cannot roll over. Also looks out for the edges
    that need the climber."""
    AHEAD = 1.5
    XS = np.arange(-0.70, 1.55, 0.02)
    AXLE = int(np.abs(XS).argmin())
    YS = np.array([W.HO, 0.078, -0.078, -W.HO, P.S.TIP_Y[0] * 1e-3, P.S.TIP_Y[1] * 1e-3, -P.S.TIP_Y[0] * 1e-3, -P.S.TIP_Y[1] * 1e-3])
    BESIDE = 0.007                         # m, higher ground beside a wheel of the tip ahead: it does not roll over that, it is pushed aside by it
    YB = np.concatenate([YS[4:6] + 0.022, YS[4:6] - 0.022])          # (the wheel's flank and 1 cm)
    U = np.arange(-14, 15) * 0.02
    CAP = np.sqrt(W.R ** 2 - U ** 2)
    EARLY = 0.14                           # s before an edge the tip starts to rise
    LOW_TIP = 0.007                        # m, the same as TIP from 0.6 m/s on
    TIP, TRAIL = 0.012, 0.030              # step the tip ahead, the tip behind (its arm trails: it is pulled up) roll over by themselves (m)

    STEEP, DROP = 0.045, 0.10              # m, an edge down that is climbed; it counts as this much nearer than it is
    STAND = W.tip_xz(W.q_for_height(W.TR - W.R), True)[0]     # m, a tip on level ground from the axle
    LOW = 0.027                            # m, lowest edge that is taken square
    ROUGH, OVER = 0.025, 0.25              # m, lower ones the front tip has to stand when it is needed to brake: so much faster than it should be (m/s)
    STUCK = 45.0                           # N the wheels push without moving the robot: the tip ahead stands against an edge the map does not show
    JOINT = 0.010                          # m, edges that are counted: two of them are rough paving
    FEEL, PAST = 0.9, 0.16                 # it is lifted for so many s at most, or so many m

    def __init__(self):
        self.reset()

    def reset(self):
        self.k, self.up, self.raw, self.fast = 0, [False, False], [None, None], False
        self.joints = 0
        self.most, self.wall, self.sure = 9.0, 9.0, 0.0        # m: highest edge it may climb, distance of one that is higher; how sure it is of that
        self.paved = False                                     # one edge after the other: the tip rises for the lower ones, too
        self.under, self.floor = [0.0, 0.0], [-9.0, -9.0]      # ground under each tip above that under the axle, above the axle
        self.zt, self.dist, self.low, self.edge_yaw = [None, None], None, None, 0.0
        self.felt, self.against, self.past, self.v1 = [0.0, 0.0], 0.0, 0.0, 0.0
        self.ramp = 0.0                                        # steepest way up of the axle just here, says the map
        self.tries, self.t_try, self.stop = 0, 9.0, 0          # attempts at the same place, s since the last, direction in which it gave up

    def look(self, s, height, d):
        """Sample the ground (every 5th step); d: direction of travel."""
        self.k += 1
        if self.k % 5 != 1 and self.zt[0] is not None:
            return
        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        X, Y = self.XS[None, :], self.YS[:, None]
        h = height(s["pos"][0] + c * X - sn * Y, s["pos"][1] + sn * X + c * Y)
        w = h[:4].max(0)
        n = len(w)
        pad = np.concatenate([np.full(14, w[0]), w, np.full(14, w[-1])])
        win = np.lib.stride_tricks.sliding_window_view(pad, 29) + self.CAP
        z = win.max(1)                                        # axle height along the line, and its steepest places ahead
        i = self.AXLE
        self.ramp = float(max((z[i - 2:i + 4] - z[i - 3:i + 3]).max(), 0.0) if d > 0 else min((z[i - 2:i + 4] - z[i - 3:i + 3]).min(), 0.0)) / 0.02
        gap = np.abs(np.diff(z)) / 0.02                       # (over 40 mm as well: a noisy map is steep everywhere)
        steep = (gap > math.tan(ROLL)) & (np.abs(_over(z, 2))[:-1] / 0.04 > 0.65 * math.tan(ROLL))
        ahead = (self.XS[:-1] * d > -0.02) & (self.XS[:-1] * d < self.AHEAD - 0.3)
        i = np.flatnonzero(steep & ahead)
        # a steady slope is not an edge
        if len(i):
            i = i[[abs(z[min(j + 8, n - 1)] - z[max(j - 8, 0)] - (z[j + 1] - z[j]) * (min(j + 8, n - 1) - max(j - 8, 0))) > 0.02 for j in i]]
        self.dist = float(np.abs(self.XS[i]).min()) if len(i) else None
        row = h[4:6] if d > 0 else h[6:8]                      # an edge down: the tip ahead must not run over it
        i = np.flatnonzero(((row[:, 2:] - row[:, :-2]) * d < -self.STEEP).any(0) & (self.XS[:-2] * d > 0.4) & (self.XS[:-2] * d < self.AHEAD - 0.2))
        if len(i):
            x = float(np.abs(self.XS[i]).min()) - self.DROP
            self.dist = x if self.dist is None else min(self.dist, x)
        self.low = self._low(h, d) if self.dist is None else None
        # edges above 10 mm from 0.6 m behind to 1.5 m ahead: a tyre's 8 cm behind each place against the same before it (5 mm of noise make 2.5 of it)
        q = np.cumsum((h[[0, 2]] + h[[1, 3]]) / 2, 1)
        q = np.abs(q[:, 8:] - 2 * q[:, 4:-4] + q[:, :-8]).max(0) / 4                           # (between cells 4 and 5 after its start)
        j = np.flatnonzero(q > self.JOINT)
        self.joints = int((np.diff(j) > 2).sum()) + (len(j) > 0)
        x = (self.XS[4:-4] + 0.01) * d
        x = x[(q > self.most) & (x > 0.15)]
        self.sure += 0.08 * ((len(x) > 0) - self.sure)         # (over a tenth of a second: the samples move over the map's noise)
        self.wall = float(x.min()) if len(x) else self.wall if self.sure > 0.3 else 9.0
        if self.dist is not None or self.low is not None:
            self.edge_yaw = self._square(h, d)
        for k, (rows, (qk, fr)) in enumerate(((h[4:6], ("qF", True)), (h[6:8], ("qR", False)))):
            x, zb = W.tip_xz(s[qk], fr)
            cp, sp = math.cos(s["pitch"]), math.sin(s["pitch"])
            xt = cp * x + sp * zb
            a, row = 0.06 + self.EARLY * abs(s["v"]), rows.mean(0)
            # (a lifted tip has moved out: what lies between it and the place where it stands counts as well, or it would come down again)
            x0, x1 = sorted((xt, self.STAND if fr else -self.STAND)) if self.up[k] else (xt, xt)
            near = (self.XS > x0 - 0.03 + min(d * a, 0.0)) & (self.XS < x1 + 0.03 + max(d * a, 0.0))
            # a step up in the direction of travel, against the slope around it
            # (the two wheels of a tip meet a slanted edge one after the other: in their mean it stretches over 80 mm)
            g = _slope(row)
            step = np.maximum(d * (_rise(row) - g), d * (_rise(row, 1) - 2 * g))
            for one in rows:                                   # (an edge under one of its wheels only; a single row is noisier)
                step = np.maximum(step, d * (_rise(one) - _slope(one)) / 1.3)
            step, high = float(step[near].max()), 0.0
            if fr or d < 0:                                    # an edge it meets at a slant or comes to sideways in a turn (the front tip behind, too)
                Yb = self.YB[:, None] if fr else -self.YB[:, None]
                Xb = self.XS[near][None, :]
                hb = height(s["pos"][0] + c * Xb - sn * Yb, s["pos"][1] + sn * Xb + c * Yb)
                a, b = hb[:2] - rows[:, near], hb[2:] - rows[:, near]
                up = np.maximum(a, b) + np.minimum(np.minimum(a, b), 0.0)         # (a side slope is higher on one side and as much lower on the other)
                up = (up[:, 2:] + up[:, 1:-1] + up[:, :-2]) / 3                   # (over 60 mm: the map is noisy)
                if up.max() > (self.ROUGH if self.fast else self.BESIDE * (0.6 if self.up[k] else 1.0)):
                    step, high = 1.0, float(hb.max())
            # (the tip ahead hits a sharp edge of 10 mm with 300 N at 0.6 m/s and 450 N at 1.0 m/s, one of 5 mm with 110 and 150 N)
            tip = self.LOW_TIP if self.paved else clamp(self.TIP - (abs(s["v"]) - 0.3) * (self.TIP - self.LOW_TIP) / 0.3, self.LOW_TIP, self.TIP)
            self.up[k] = step > (tip if fr == (d > 0) else self.TRAIL) * (0.6 if self.up[k] else 1.0)
            if self.fast and fr:
                self.up[k] = step > self.ROUGH
            self.raw[k] = rows.max(0)
            here = float(self.raw[k][np.abs(self.XS - xt) < 0.06].max())
            self.under[k], self.floor[k] = here - w[self.AXLE], here - z[self.AXLE]
            self.zt[k] = max(float(self.raw[k][near].max()), high if step == 1.0 else -9.0) + W.TR + 0.03
        if self.up[0] and self.up[1]:                          # the body needs one of them: the tip ahead goes first
            self.up[1 if d > 0 else 0] = False

    def _low(self, h, d):
        """Distance of a lower edge that both tyres meet one after the other: taken square it costs no lean and no hard landing."""
        x = []
        for row in (h[0], h[3]):
            s = np.diff(row)
            j = np.flatnonzero((np.abs(s) > self.LOW) & (self.XS[:-1] * d > 0.10) & (self.XS[:-1] * d < 0.8))
            if len(j) == 0:
                return None
            j = j[0 if d > 0 else -1]
            x.append((abs(self.XS[j]), s[j]))
        if abs(x[0][1] - x[1][1]) > 0.012 or abs(x[0][0] - x[1][0]) > 0.17:
            return None
        return float(min(x[0][0], x[1][0])) - math.sqrt(2 * W.R * abs(x[0][1]))

    def _square(self, h, d):
        """Angle between the heading and the normal of the next edge, from where the outer lines meet it."""
        x = []
        for row in (h[0], h[3]):
            j = np.flatnonzero((np.abs(np.diff(row)) > self.LOW) & (self.XS[:-1] * d > 0.10))
            if len(j) == 0:
                return 0.0
            x.append(self.XS[j[0 if d > 0 else -1]])
        a = math.atan2(x[1] - x[0], 2 * W.HO)                  # left line meets it first: turn left ... the normal lies there
        return a if abs(a) < 0.6 else 0.0

    def feel(self, s, v, push, m, touch, dt):
        """v: speed it should have, push: force of the wheels (N), m: mass. An edge that is not in the map stops
        the tip ahead; pushing on only tilts the body over it. (The speed does not show it: the wheels slip, and they measure it.)
        Returns True in the moment it feels one."""
        k = 0 if v > 0 else 1
        self.felt = [max(t - dt, 0.0) for t in self.felt]
        self.past += abs(s["v"]) * dt
        if self.past > self.PAST:
            self.felt = [0.0, 0.0]
        push -= m * (W.G * math.sin(math.atan(self.ramp)) + (s["v"] - self.v1) / dt)
        self.against += dt / 0.10 * (push * (1 - 2 * k) - self.against)
        self.v1 = s["v"]
        self.t_try += dt
        if self.t_try > 2.5:
            self.tries, self.stop = 0, 0
        if self.against > self.STUCK and touch[k] and 0.12 < abs(v) and abs(s["v"]) < 0.35 + 0.5 * abs(v) and not self.felt[k]:      # (it does not get on)
            if self.tries < 2:
                self.tries, self.felt[k] = self.tries + 1, self.FEEL
            else:
                self.stop = 1 - 2 * k
            self.against, self.past, self.t_try = 0.0, 0.0, 0.0
            return True
        return False

    def lifts(self, s, th):
        """Arm angles of the tips that have to be off the ground now. th: pitch the body should have."""
        out = [None, None]
        for k, fr in enumerate((True, False)):
            if (self.up[k] or self.felt[k]) and abs(s["pitch"] - th) < (0.10 if abs(s["v"]) > 0.6 else 0.25):     # (the body goes over: it needs both tips now)
                q = self._q_for_world_z(s, self.zt[k] + (0.0 if self.up[k] else 0.025 * self.tries), fr)
                for _ in range(12):                            # the arm behind the tip has to clear the edge, too
                    if P.link_clear(self.raw[k], self.XS[0], 0.02, 0.0, s["pos"][2], -s["pitch"], 1.0 if fr else -1.0, W.STOW - q):
                        break
                    q -= 0.05
                out[k] = q
        return out

    @staticmethod
    def _q_for_world_z(s, z, front):
        lo, hi = math.radians(100), W.QMAX
        c, sn = math.cos(s["pitch"]), math.sin(s["pitch"])
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            x, zb = W.tip_xz(mid, front)
            if s["pos"][2] - sn * x + c * zb > z:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)


class Climber:
    V = 0.32                               # m/s along the wheels' path
    LIFT = 0.17                            # rad above the first touch while a tip is in the air (70 mm)
    T_MIN, SWING = 0.12, 4.5               # s in the air at least, rad/s
    EARLY, MAP = 0.10, 0.035               # m/s, m: the wheels stand against an edge the map shows further on: its place moves towards them
    NEAR = tuple(0.005 * i * j for i in range(9) for j in (1, -1))[1:]         # m, nearest first
    STILL, BACK, TRIES = 1.5, 0.25, 4      # s without getting on until it backs up, how far (m), how often
    HANG = 3.0                             # s without getting on, whatever it stands on: both tips down, then the same
    FACE = 0.015                           # m between the raised tip and the face of a step it is not above yet (a map may be wrong by that much)
    TOUCH = 0.20                           # m/s at which the tyres meet the edge
    RUN = 0.20                             # m before a stretch without support where the robot starts to speed up

    def __init__(self, mass):
        self.mass = mass
        self.tries, self.off, self.at = 0, 0.0, None           # tries at one place; where its edges are against the map (m), says the front tip
        self.best, self.t_hang = None, 0.0                     # where it got on last (x, y in the world), s since then: outlive a new start at the same place
        self.reset()

    def reset(self):
        self.plan = self.next = self.work = None
        self.line, self.d = None, 1
        self.on = [True, True]                                 # tips standing
        self.t_sw, self.t_on = [0.0, 0.0], [1.0, 1.0]
        self.touch, self.t_land = [True, True], [0.0, 0.0]     # does the tip that should stand touch the ground (WBC); time spent landing
        self.q_ref = [None, None]
        self.ride, self.dride = [None, None], [0.0, 0.0]
        self.phi = 0.0
        self.v = 0.0
        self.x_hold = self.stand = None                        # held while it steps (along the line in the map); while it is told to stand (way, heading)
        self.dz = self.dzt = 0.0
        self.blocked = False
        self.why = ""
        self.gap = False
        self.t_lost = self.t_clear = self.t_stall = self.dx = 0.0
        self.far, self.t_still, self.t_low, self.again, self.given_up = None, 0.0, 0.0, False, False
        self.hang, self.lean = False, None
        self.al = 0.0
        self.f_wheel = 1.0

    # ---------------------------------------------------------------- start, planning in the background
    def start(self, s, d, edge_yaw):
        self.reset()
        if self.at is None or math.hypot(s["pos"][0] - self.at[0], s["pos"][1] - self.at[1]) > 0.7:
            self.tries, self.off, self.at = 0, 0.0, None
        self.d = d
        self.line = (float(s["pos"][0]), float(s["pos"][1]), s["yaw"] + clamp(edge_yaw, -0.5, 0.5))
        self.phi = -s["pitch"]
        self.v = abs(s["v"])

    def along(self, s):
        dx, dy, c, sn = s["pos"][0] - self.line[0], s["pos"][1] - self.line[1], math.cos(self.line[2]), math.sin(self.line[2])
        return c * dx + sn * dy, -sn * dx + c * dy

    def _background(self, x, height):
        if self.work is None:
            self.next = P.Plan(self.line, x, self.d, self.mass)
            self.work = self.next.build(height)
        try:
            next(self.work)
        except StopIteration:
            self.work = None
            if self.next.d == self.d:
                self.plan = self.next

    # ---------------------------------------------------------------- one control step
    def update(self, s, v_cmd, dt, height):
        """References (wbc.Ref) for this step."""
        x, y = self.along(s)
        self.again = self._stuck(s, x, v_cmd, dt)              # (LowLevel backs up then, and comes again)
        if v_cmd * self.d < -0.01 and not self.gap and self.on[0] and self.on[1]:
            self.d = -self.d
            self.plan = self.work = None
        self._early(s, x, v_cmd, dt)
        x += self.d * self.dx + self.off
        self._background(x, height)
        pl = self.plan
        r = W.Ref()
        r.climbing = True
        r.yaw = self.line[2] - clamp(1.5 * y * self.d, -0.12, 0.12)
        if abs(v_cmd) > 0.01:
            self.stand = None
        elif self.stand is None and abs(s["v"]) < 0.05:
            self.stand = s["way"], r.yaw - s["yaw"] + s["turned"]
        if self.stand is not None:                             # told to stand: on the ground, whatever the map says now
            r.yaw = self.stand[1] - s["turned"] + s["yaw"]
        if pl is None or not (pl.X0 + 0.02 < x < pl.X0 + (pl.N - 3) * P.H):
            return self._stand(s, r, x, dt, height)
        fi = (x - pl.X0) / P.H
        i = int(clamp(round(fi), 0, pl.N - 1))
        path = self._rollout(pl, i, s)
        return self._follow(s, r, pl, x, fi, path, v_cmd, dt)

    def _stuck(self, s, x, v_cmd, dt):
        """Does it not get on, or did the front tip slide down the face of a step it should stand on? Notes where the edge really is.
        (x is not what the wheels turned: slipping, they are outvoted by the IMU and the LiDAR, see estimator.py.)"""
        go, pl = 1 if v_cmd > 0 else -1, self.plan
        if abs(v_cmd) < 0.01 or pl is None or go != self.d:
            self.far, self.t_low, self.given_up, self.hang, self.lean = None, 0.0, False, False, None
            if abs(v_cmd) < 0.01 or go != self.d:
                self.best = None
            elif self.best is not None:
                self.t_hang += dt
            return False
        if self.best is None or not -0.05 < (x - self.along(dict(pos=self.best))[0]) * go < 0.005:
            self.best, self.t_hang = (s["pos"][0], s["pos"][1]), 0.0
        self.t_hang += dt
        if self.hang:
            if not (self.on[0] and self.on[1]):
                return False
            self.hang, self.best, self.far = False, None, None
            self.given_up = self.tries >= self.TRIES
            if not self.given_up:
                self.tries, self.at, self.dx = self.tries + 1, (s["pos"][0], s["pos"][1]), 0.0
            return not self.given_up
        self.hang = self.t_hang > self.HANG and not self.given_up
        if self.gap or not self.on[0 if go < 0 else 1]:
            self.far, self.t_low = None, 0.0
            return False
        if self.far is None or (x - self.far) * go > 0.005:
            self.far, self.t_still, self.given_up = x, 0.0, False
        self.t_still += dt
        ahead = ()
        if self.on[0] and go > 0:
            a, b = W.tip_xz(s["qF"], True)
            z = s["pos"][2] - math.sin(s["pitch"]) * a + math.cos(s["pitch"]) * b - W.TR
            xt = x + self.dx + self.off + self.tip_x(s, True)
            i = int((xt - pl.x0) / P.DX)
            ahead = np.flatnonzero(pl.rf[i:i + 16] > z + 0.03)       # a step within 80 mm that the tip stands in front of
        self.t_low = self.t_low + dt if len(ahead) and self.t_on[0] > 0.1 else 0.0
        if self.t_still < self.STILL and self.t_low < 0.3:
            return False
        if self.tries >= self.TRIES:
            self.given_up = True
            return False
        if len(ahead):                                         # its front touches the face
            self.off = clamp(self.dx + self.off + pl.x0 + (i + ahead[0]) * P.DX - xt - W.TR, -0.04, 0.04)
        self.tries, self.at, self.dx, self.far = self.tries + 1, (s["pos"][0], s["pos"][1]), 0.0, None
        return True

    def _early(self, s, x, v_cmd, dt):
        """The wheels stand against an edge that the map shows further on: from now on they are where it goes up. (Or they are lower than
        the map says there: then it is further on.)
        Or the front tip came down short of an edge that is further on than the map shows it."""
        now = self.d * (s["v"] * math.cos(self.al) + s["vz"] * math.sin(self.al))
        up = self.d > 0 and not self.on[0] and self.t_sw[0] > 0.3                # (the front tip waits in the air for just this)
        stuck = abs(v_cmd) > 0.01 and self.v > 0.08 and (now < 0.05 or self.t_still > 0.4) and (self.on[0] and self.on[1] or up)
        self.t_stall = self.t_stall + dt if stuck else 0.0
        if self.t_stall > 0.06:
            pl, x0 = self.plan, x + self.d * max(self.dx, 0.0)
            wheels = pl is None or P.at(pl.zw, pl.x0, P.DX, x0 + self.d * 0.07) - P.at(pl.zw, pl.x0, P.DX, x0) > 0.012
            self.dx = clamp(self.dx + (1 if wheels and self.dz > -0.01 else -1) * self.EARLY * dt, -self.MAP, self.MAP)
        self.dx *= math.exp(-abs(now) * dt / 0.20)
        pl = self.plan
        if pl is not None and self.f_wheel > 0.15:
            # how high the wheels stand on an edge says where the edge is (measured from the tips: 3 mm; from the localisation: 15 mm)
            X = x + self.d * self.dx + self.off
            h = lambda q: P.at(pl.zw, pl.x0, P.DX, q)
            z, n = 0.0, 0
            for k, (q, zz) in enumerate(((s["qF"], pl.zf), (s["qR"], pl.zr))):
                xt = X + self.tip_x(s, k == 0)
                g = [P.at(zz, pl.x0, P.DX, xt + u) for u in (-0.05, -0.025, 0.0, 0.025, 0.05)]
                if self.on[k] and self.touch[k] and self.t_on[k] > 0.1 and max(g) - min(g) < 0.02:
                    a, b = W.tip_xz(q, k == 0)
                    z, n = z + sum(g) / 5 + math.sin(s["pitch"]) * a - math.cos(s["pitch"]) * b, n + 1
            if n == 0:
                return
            z /= n
            if abs(self.al) < 0.05 and abs(h(X + 0.05) - h(X - 0.05)) < 0.012:
                self.dzt += clamp(z - h(X) - self.dzt, -0.06 * dt, 0.06 * dt)
            z -= self.dzt
            e, k, q = z - h(X), (h(X + 0.01) - h(X - 0.01)) / 0.02, 0.0
            if abs(k) > 0.25:
                q = clamp(e / k, -0.04, 0.04)
            elif abs(e) > 0.006:                               # level here, says the map, but it goes up or down: where is the nearest place as high?
                a = np.array([h(X + q) for q in self.NEAR]) - z
                n = np.flatnonzero(np.abs(a) < 0.004)
                q = self.NEAR[n[0]] if len(n) else 0.0
            self.dx = clamp(self.dx + self.d * q * min(dt / 0.08, 1.0), -self.MAP, self.MAP)

    def _stand(self, s, r, x, dt, height):
        """No plan yet: stay."""
        if self.x_hold is None:
            self.x_hold, self.v = x + 0.5 * s["v"] * abs(s["v"]), max(abs(s["v"]), 0.1)
        r.v = clamp(3.0 * (self.x_hold - x if self.stand is None else self.stand[0] - s["way"]), -self.v, self.v)
        r.th = -self.phi
        r.lift = [None if self.on[k] else self.q_ref[k] for k in (0, 1)]
        self.v = max(self.v - 1.0 * dt, 0.1)
        return r

    def _state(self, pl, i, s):
        """The robot's posture as a state of the plan: (front tip stands, index, rear tip stands)."""
        r = 1 if self.on[1] else 0
        if self.on[0]:
            k0 = int(round((self.tip_x(s, True) - P.KA) / P.H))
            best = None
            for dk in (0, 1, -1, 2, -2, 3, -3, 5, -5):
                k = k0 + dk
                if 0 <= k < P.KN and pl.VA[i, k, r] < P.BAD:
                    best = k
                    break
            if best is not None:
                return True, best, r
        j = int(clamp(round((self.phi - P.PHI0) / P.DPHI), 0, P.PN - 1))
        for dj in (0, 1, -1, 2, -2, 3, -3, 4, -4):
            if 0 <= j + dj < P.PN and pl.VB[i, j + dj, r] < P.BAD:
                return False, j + dj, r
        return None

    def _rollout(self, pl, i, s, n=26):
        """What the policy does from here: list of (slice, front stands, index, rear stands, cost, action)."""
        st = self._state(pl, i, s)
        if st is None:
            return []
        f, a, r = st
        out = []
        for _ in range(n):
            act, arg = (pl.PA if f else pl.PB)[i, a, r]
            c = pl.CA[i, a, r].min() if f else pl.CB[i, a, r]
            out.append((i, f, a, r, c, int(act)))
            if act == P.END:
                break
            if act in (P.MOVE_A, P.MOVE_B):
                i, f, r, a = i + pl.d, act == P.MOVE_A, int(arg >= 100), arg % 100
            elif act == P.LIFT_F:
                f, a = False, arg
            elif act == P.LAND_F:
                f, a = True, arg
            elif act in (P.LIFT_R, P.LAND_R):
                r = 1 - r
            else:
                a = arg
        return out

    @staticmethod
    def phi_of(pl, n):
        return pl.FA[n[0], n[2]] if n[1] else P.PHI0 + n[2] * P.DPHI

    def tip_x(self, s, front):
        x, z = W.tip_xz(s["qF" if front else "qR"], front)
        return math.cos(s["pitch"]) * x + math.sin(s["pitch"]) * z

    def _touch(self, pl, x, z, phi, front, top=75.0):
        zz, raw = (pl.zf, pl.rf) if front else (pl.zr, pl.rr)
        return P.touch(zz, raw, pl.x0, P.DX, x, z, phi, front, math.radians(top), P.A_MIN, 40)

    def _follow(self, s, r, pl, x, fi, path, v_cmd, dt):
        d = self.d
        go = abs(v_cmd) > 0.01
        self.t_lost = 0.0 if path else self.t_lost + dt
        self.blocked, self.why = (True, "no posture") if self.t_lost > 1.0 else (self.given_up, "stuck" if self.given_up else "")
        if not path:                                          # a posture the plan has no answer for: stand on all fours
            path = [(int(clamp(round(fi), 0, pl.N - 1)), self.on[0], 0, int(self.on[1]), 0.0, P.END)]
            phi_t = self.phi
        else:
            phi_t = None
        now = d * (s["v"] * math.cos(self.al) + s["vz"] * math.sin(self.al))
        z_here = P.at(pl.zw, pl.x0, P.DX, x)
        # ---- pitch: a little ahead on the policy's path
        if phi_t is None:
            n = next((q for q in path if abs(q[0] - path[0][0]) >= 2), path[-1])
            phi_t = self.phi_of(pl, n)
        # ---- events: the first changes of contact and the first stretch without support on this path
        ev = [None, None]                                     # per arm: distance to the next change, slice, new state, on the spot
        gap, stop = None, None
        for a, b in zip(path, path[1:]):
            dist = max((a[0] - fi) * d * P.H, 0.0)
            for k, was, new in ((0, a[1], b[1]), (1, a[3], b[3])):
                if was != new and ev[k] is None:
                    ev[k] = (dist, b, bool(new), a[0] == b[0])
            if a[0] == b[0] and stop is None and a[5] in (P.LIFT_F, P.LAND_F, P.LIFT_R, P.LAND_R):
                stop = dist
            if b[4] >= P.GAP and gap is None:
                gap = [b[0], b[0]]
            if b[4] >= P.GAP and gap is not None and abs(b[0] - gap[1]) <= 3:
                gap[1] = b[0]
        if self.t_lost > 0.2 or self.hang or not go and not self.gap:           # (told to stand: with a tip in the air it cannot hold still)
            ev = [None if on else (0.0, path[0], True, True) for on in self.on]
        elif d > 0 and self.on[0] and self.on[1] and not P.arm_clear(pl.rr, pl.x0, P.DX, x, s["pos"][2], -s["pitch"], -1.0, W.STOW - s["qR"], 0.012):
            ev[1] = (0.0, path[0], False, True)                # the body leans otherwise than planned: the rear arm comes close to the edge
        if self.t_clear > 0 and stop is not None:             # all but done, see clear(): both tips stay where they are
            ev, stop = [None, None], None
        self.gap = gap is not None and (gap[0] - fi) * d * P.H < 0.10
        # ---- swings
        busy = False
        for k, front in enumerate((True, False)):
            e = ev[k]
            if self.t_land[k] > 0 or e is not None and e[0] < 0.012 and self.on[k] != e[2] and (go or self.t_sw[k] > 0):
                if self.on[k]:                                 # lift off, never both at once
                    if self.on[1 - k] and self.t_on[1 - k] > 0.08 or self.gap:
                        self.on[k], self.t_sw[k] = False, 0.0
                elif self.t_sw[k] > self.T_MIN:                # touch down: the arm lowers the tip until it feels the ground
                    self.t_land[k] += dt
                    if not self.touch[k] and self.t_land[k] < 0.8:
                        self.t_sw[k] += dt
                        busy = True
                        continue
                    self.on[k], self.t_sw[k], self.t_on[k], self.t_land[k] = True, 0.0, 0.0, 0.0
            self.t_on[k] += dt
            if not self.on[k]:
                self.t_sw[k] += dt
                if not busy or self.on[1 - k] is False and k == 1:
                    r.lift[k], r.dq[k] = self._hover(s, pl, x, z_here, phi_t, k, e, dt)
                else:
                    r.lift[k], r.dq[k] = self.q_ref[k], 0.0
                if self.t_sw[k] < 0.16 or self.t_sw[k] < 0.5 and s["qF" if front else "qR"] - self.q_ref[k] > 0.15:
                    busy = busy or (e is not None and e[3])
        # ---- speed along the wheels' path
        v = min(self.V, abs(v_cmd)) if go else 0.0
        if stop is not None:
            v = min(v, math.sqrt(2 * 0.5 * max(stop - 0.004, 0.0)))
        for k in (0, 1):                                      # a swing takes time: arrive when it is over
            if not self.on[k] and ev[k] is not None and ev[k][2] and not ev[k][3]:
                v = min(v, max(ev[k][0], 0.0) / max(0.40 - self.t_sw[k], 0.05) + 0.02)
        room = self._face(s, pl, x) if d > 0 and not self.on[0] and not self.gap else 1.0
        v = min(v, math.sqrt(2 * 0.8 * max(room, 0.0)))
        near = [q for q in path if abs(q[0] - path[0][0]) <= 3]
        turn = abs(self.phi_of(pl, near[-1]) - self.phi) / max(abs(near[-1][0] - fi) * P.H, 0.01)
        run = gap is not None and (gap[0] - fi) * d * P.H < self.RUN
        v = min(v, max((4.0 if run else 1.5) / max(turn, 0.1), 0.08))        # no faster than the body can pitch
        boost = 0.0
        if gap is not None and go or self.gap:
            z0, z1 = pl.zi[int(clamp(gap[0] - d, 0, pl.N - 1))], pl.zi[int(clamp(gap[1] + d, 0, pl.N - 1))]
            rise = max(pl.zi[min(gap):max(gap) + 1].max() - z0, 0.0) if z1 > z0 else 0.0
            if rise > 0.05:
                self.blocked, self.why = True, "no support for %.0f mm" % (1e3 * rise)
            z_now = s["pos"][2] - self.dz
            need = 1.25 * 2 * W.G * 0.85 * max(rise - max(z_now - z0, 0.0), 0.0) + 0.16 ** 2
            boost = math.sqrt(need)
            da = (gap[0] - fi) * d * P.H
            if not busy and (stop is None or stop > da):
                v = max(min(v, 10.0), min(boost, boost if run else 0.0))
        if d > 0 and not self.on[0] and abs(self.al) < 0.12:
            boost, run, v = 0.0, False, min(v, self.TOUCH)     # on to the edge: with the front tip in the air it can hardly brake
        if busy or self.hang or self.blocked and (self.given_up or not self.gap):
            v = 0.0
        acc = 4.0 if boost > self.V else 1.2
        brake = -2.5 if self.on[0] else -0.8                   # it is the front tip that holds the body up
        dv = clamp(v - self.v, brake * dt, acc * dt)
        dv = min(dv, max(now + (0.30 if run else 0.15) - self.v, -0.02))          # the reference waits for the robot
        dv = max(dv, -self.v)
        self.v += dv
        if v == 0.0 and self.v < 0.03:
            self.x_hold = x if self.x_hold is None else self.x_hold
            r.v = clamp(3.0 * (self.x_hold - x if self.stand is None else self.stand[0] - s["way"]), -0.1, 0.1)
        else:
            self.x_hold = None
            r.v, r.a = d * self.v, d * max(dv / dt, -2.5)
        if room < -0.004 and go and not self.on[0]:            # too close to it: a little back, then up
            self.v, r.v, r.a = 0.0, -0.12, 0.0
        # ---- where the tyres touch
        xa, eps = (x + 0.004 * d, 0.003) if self.x_hold is None else (x, 0.006)
        a1, a2 = P.wheel_contacts(pl.hw, pl.x0, P.DX, xa, P.at(pl.zw, pl.x0, P.DX, xa), eps)
        if math.isnan(a2):
            r.alpha = a1
        else:
            if self.x_hold is None:                            # leaving the notch: only what lies ahead will still be there
                r.alpha = a2 if d > 0 else a1
            else:                                              # standing in it: along the tread, both carry
                r.alpha, r.alpha2 = (a1, a2) if abs(a1) < abs(a2) else (a2, a1)
        # ---- posture
        self.phi += clamp(phi_t - self.phi, -1.6 * dt, 1.6 * dt)
        r.th = -self.phi
        if self.f_wheel > 0.3 and abs(r.alpha) < 0.12:         # (on an edge what is wrong is the place, see _early)
            self.dz += clamp(s["pos"][2] - z_here - self.dz, -0.06 * dt, 0.06 * dt)
        look = x + (0.004 * d if self.x_hold is None else 0.0)
        zl = P.at(pl.zw, pl.x0, P.DX, look) + self.dz + 0.002
        for k, front in enumerate((True, False)):
            if r.lift[k] is not None:
                self.ride[k], self.dride[k] = None, 0.0
                continue
            t = self._touch(pl, look, zl, self.phi, front, math.degrees(W.STOW - s["qF" if front else "qR"]) + 14.0)
            if not math.isnan(t[0]):
                r.ride[k], r.tip_alpha[k] = W.STOW - t[0], t[3]
                if self.ride[k] is not None and abs(r.ride[k] - self.ride[k]) < 0.03:
                    self.dride[k] += 0.08 * ((r.ride[k] - self.ride[k]) / dt - self.dride[k])
                r.dq[k] = self.dride[k]
            else:
                self.dride[k] = 0.0
            self.ride[k] = r.ride[k]
            q = s["qF" if front else "qR"]
            t = self._touch(pl, x, s["pos"][2], -s["pitch"], front, math.degrees(W.STOW - q) + 14.0)
            r.gap[k] = 0.0 if math.isnan(t[0]) else W.STOW - t[0] - q
        # the front tip stays put and pulls, or rolls along and only carries
        mv = 0
        for a, b in zip(path, path[1:]):
            if a[1] and b[1] and b[0] != a[0]:
                mv = b[2] - a[2] + d
                if pl.CA[b[0], b[2], b[3], 0] >= P.GAP > pl.CA[b[0], b[2], b[3], 1]:
                    mv = 0                                     # only a pull carries it
                break
        if self.gap and path[0][1] and abs(W.STOW - s["qF"]) > 0.3 and self.phi < 0.9:
            mv = 0                                             # across a gap the pull helps, whatever the pitch does
        r.planted = self.on[0] and mv == 0
        r.pull = W.Params.mu_t if self.on[0] and (mv == 0 or d < 0) else 0.0
        self.al = r.alpha
        r.n0 = 12.0
        if self.on[0] != self.on[1] and abs(r.alpha) < 0.12:
            # one tip holds against the other: alone, a front one that presses or pulls drives the wheels backwards, a rear one forwards. The body
            # hangs, and its lean sets the speed: nose up for more, nose down for less
            r.planted, r.pull, r.n0, r.hover = False, 0.0, 2.0, 0.012
            self.lean = -s["pitch"] if self.lean is None else self.lean
            self.lean += clamp(clamp(1.2 * (r.v - d * now), -0.17, 0.17) - self.lean, -0.8 * dt, 0.8 * dt)
            self.phi, r.th = self.lean, -self.lean
        else:
            self.lean = None
        r.boost = run
        self.info = dict(path=path[:3], ev=ev, stop=stop, gap=gap, v=v, busy=busy)
        return r

    def _face(self, s, pl, x):
        """The front tip is in the air: how far the axle may still go before the tip, on its arc up, meets the face of the step in front of it (m)."""
        c, sn, (a, b) = math.cos(s["pitch"]), math.sin(s["pitch"]), W.tip_xz(s["qF"], True)
        xt, zt = x + c * a + sn * b, s["pos"][2] - sn * a + c * b - W.TR
        i = int((xt - pl.x0) / P.DX)
        z = pl.rf[max(i, 0):i + int(0.20 / P.DX)]
        j = np.flatnonzero(z > zt - 0.005)                     # what it is not above yet
        if len(j) == 0 or z[j].max() < zt - W.TR:
            return 1.0
        face, top = pl.x0 + (max(i, 0) + j[0]) * P.DX, float(z[j[0]:j[0] + 12].max()) + W.TR + 0.01
        px, pz = c * W.PX, s["pos"][2] - sn * W.PX             # the pivot; the tip leaves its arc at the height top
        h = clamp((pz - top) / W.L, -1.0, 1.0)
        return face - W.TR - self.FACE - (x + px + W.L * math.sqrt(1 - h * h))

    def _hover(self, s, pl, x, z, phi, k, e, dt):
        """Arm angle of a tip in the air: over what lies under its arc from here to where it lands."""
        front = k == 0
        top = -10.0
        land = e is not None and e[2]
        far = 0.05 if not land else min(max(e[0], 0.0) + 0.01, 0.08)
        early = front and self.d > 0 and not (land and e[0] < 0.03)            # up at once, long before the edge: the map may be wrong
        for f in ((0.0, 0.04, 0.08, 0.12, 0.16, 0.20) if early else (0.0, 0.5 * far, far)):
            X = x + self.d * f
            t = self._touch(pl, X, P.at(pl.zw, pl.x0, P.DX, X) + self.dz, self.phi, front)
            if not math.isnan(t[0]):
                top = max(top, t[0])
        a = max(top + self.LIFT, math.radians(-62)) if top > -10 else math.radians(-45)
        if e is not None and e[2] and e[0] < 0.03 and self.t_sw[k] > 0.2:
            a = min(a, top + 0.06) if top > -10 else a          # about to land: just above the ground
        else:                                                  # the link clears the edge as well
            raw, ph = pl.rf if front else pl.rr, -s["pitch"]
            for _ in range(16):
                if P.arm_clear(raw, pl.x0, P.DX, x, s["pos"][2], ph, 1.0 if front else -1.0, a):
                    break
                a += 0.04
        q0, q = s["qF" if front else "qR"] if self.q_ref[k] is None or self.t_sw[k] <= dt else self.q_ref[k], W.STOW - a
        # (gently off the ground: the arm's reaction would throw the body and with it the robot against the edge)
        rate = min(1.0 + 25.0 * self.t_sw[k], self.SWING)
        if q > q0 and top > -10:                               # and slowly down to it
            rate = min(rate, 0.6 + 12.0 * max(W.STOW - q0 - top - 0.06, 0.0))
        self.q_ref[k] = q0 + clamp(q - q0, -rate * dt, rate * dt)
        return self.q_ref[k], 0.0

    # ---------------------------------------------------------------- done?
    def clear(self, s, dt):
        """Nothing left to climb within reach, both tips stand and the posture is that of driving. The wheels have also left the last edge
        behind: a tread folds over it and gives way by 1 cm when the tips let go (on ground that never gets flat, wait 0.6 s for that)."""
        pl = self.plan
        if pl is None or not (self.on[0] and self.on[1]):
            return False
        x, _ = self.along(s)
        i0 = int((x - pl.X0) / P.H)
        a, b = sorted((i0 - int(0.12 / P.H) * self.d, i0 + int(0.80 / P.H) * self.d))
        ang = pl.ai[max(a, 0):b + 1]
        dz = np.abs(np.diff(pl.zi[max(a, 0):b + 1])).max() if b > max(a, 0) else 0.0
        i0 = min(i0, pl.N - 1)
        if not (b < pl.N and a >= 0 and dz < P.H * math.tan(ROLL) and np.nanmax(np.abs(ang)) < 0.6 and abs(-s["pitch"] - pl.slope[i0]) < 0.25):
            self.t_clear = 0.0
            return False
        if self.d > 0:                                         # the rear tip is up, too: its arm must not lie on the edge
            xr = x + self.tip_x(s, False)
            if abs(P.at(pl.zr, pl.x0, P.DX, xr) - W.TR - pl.zi[i0] + W.R - (xr - x) * math.tan(pl.slope[i0])) > P.RISE:
                self.t_clear = 0.0
                return False
        self.t_clear += dt
        a, b = sorted((i0 - int(0.08 / P.H) * self.d, i0))
        return np.nanmax(np.abs(pl.ai[max(a, 0):b + 1] - pl.slope[i0])) < 0.15 or self.t_clear > 0.6
