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


class Ride:
    KICK = 0.25                            # rad/s the map's bumps may give the robot on level ground
    NOISE = 0.30                           # rad/m, what the noise of an elevation map looks like
    BRAKE, LAG = 1.5, 0.08                 # m/s^2 to slow down for them, s until it does
    TIP, K_TIP = math.radians(8), 250.0    # lean from which the loaded wheel brakes, N m per rad beyond it
    XS = np.arange(-0.10, 1.70, 0.04)
    U = np.arange(-7, 8) * 0.04
    CAP = np.sqrt(W.R ** 2 - U ** 2) - W.R

    def __init__(self, body):
        h = W.R - body.zc
        self.I = 0.034 * body.M + body.M * (HO ** 2 + h ** 2)         # rolling about a crown
        self.PUSH = body.M * G * HO / (2 * LEVER) / 1.0                  # N per rad/s, the crown comes down at 1 rad/s at most
        self.reset()

    def reset(self):
        self.k, self.rate, self.acc, self.w1, self.down, self.side, self.t_up = 0, 0.0, 0.0, 0.0, False, 1.0, 0.0
        self.v_near, self.v_far, self.v_feel, self.E = 9.0, 9.0, 9.0, 0.0
        self.side_slope, self.lim = 0.0, 9.0

    def look(self, s, height, v):
        """Speed limit from the map: the next 1.7 m every 10th step, the 1.7 m after that in between when it goes fast."""
        self.k += 1
        far = self.k % 10 == 6 and abs(s["v"]) > 1.4
        if self.k % 10 != 1 and not far:
            return
        d = 1 if v >= 0 else -1
        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        X, Y = d * (self.XS[None, :] + 1.7 * far), np.concatenate([YL, YR])[:, None]
        h = height(s["pos"][0] + c * X - sn * Y, s["pos"][1] + sn * X + c * Y)
        z = []
        for a in (h[:2].mean(0), h[2:].mean(0)):
            p = np.concatenate([np.full(7, a[0]), a, np.full(7, a[-1])])
            z.append((np.lib.stride_tricks.sliding_window_view(p, 15) + self.CAP).max(1))
        phi = (z[0] - z[1]) / (2 * W.HW)
        kick = np.maximum(np.abs(phi[3:] - phi[:-3]) / 0.12 - self.NOISE, 0.0)          # rad/m beyond the noise
        dist = np.maximum(self.XS[1:-2] - 0.05 - self.LAG * abs(s["v"]) + 1.7 * far, 0.0)
        lean = np.clip(1.0 - np.abs(phi[1:-2]) / 0.36, 0.15, 1.0)              # across a slope less is enough to tip it
        v0 = self.KICK * lean / np.maximum(kick, 0.05)
        v = float(np.sqrt(np.maximum(v0, 0.12) ** 2 + 2 * self.BRAKE * dist).min())
        if far:
            self.v_far = v
        else:
            self.v_near, self.side_slope = v, float(phi[2] + (phi[3] - phi[2]) * 0.5)
            self.v_far = self.v_far if abs(s["v"]) > 1.4 else 9.0

    def feel(self, s, dt):
        """Rocking from the gyro; returns the push of each tip (N). On one crown gravity turns the robot back at about 10 rad/s^2: first
        it brakes the way up, then it speeds up the way down. Only an acceleration that has been seen braking counts (a bump
        accelerates too, and pushing then would throw the robot over)."""
        w = s["roll_rate"]
        a = min(dt / 0.010, 1.0)
        self.acc += a * ((w - self.w1) / dt - self.acc)
        self.w1 = w
        self.rate += a * (w - self.rate)
        self.E = max(0.5 * self.I * self.rate ** 2, self.E * (1 - dt / 0.6))                      # J, its last peak
        lim = clamp(1.3 - 0.4 * self.E, 0.25, 9.0) if self.E > 0.6 else 9.0
        self.v_feel = lim if lim < self.v_feel else min(self.v_feel + 0.8 * dt, 9.0) if self.v_feel < 2 else 9.0
        g = 1.0 if self.acc > 0 else -1.0
        if abs(self.acc) > 3.0 and self.rate * g < -0.05:
            self.t_up = self.t_up + dt if g == self.side else 0.0
            self.side = g
        elif self.acc * self.side < 1.0:                       # touchdown
            self.t_up = 0.0
        self.down = self.t_up > 0.02 and g == self.side and self.rate * g > 0.06 and (self.side_slope - s["roll"]) * g > -0.05
        lim = min(self.v_near, self.v_far, self.v_feel)
        self.lim = min(lim, self.lim + 1.0 * dt) if lim < 3.0 else lim
        return clamp(self.PUSH * abs(self.rate), 0.0, 120.0) if self.down else 0.0

    def brake(self, s):
        """Torque (N m, > 0: right wheel) with which the wheel leaned on brakes while the robot goes over: from TIP on, counted with the rate."""
        x = s["roll"] + 0.15 * self.rate
        if abs(x) < self.TIP or x * s["roll"] < 0 or abs(s["v"]) < 0.15:
            return 0.0
        return math.copysign(min(self.K_TIP * (abs(x) - self.TIP) + 3.0, 40.0), x)

    def limit(self):
        return self.lim
