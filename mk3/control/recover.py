"""
Getting up. Fat tyres 244 mm apart are not a true sphere: dropped anyhow, the robot comes to rest leaning ~60 deg on one
shoulder (tyre shoulder + dome). It stands up with what it has: driving the LOW wheel makes it roll around the point
where its axle meets the ground, a circle of ~0.19 m; the centrifugal moment M v^2 / rho * h beats the restoring moment
M g d (d <= 64 mm) above ~0.65 m/s and tips it upright, where the wheels are stopped and the arms come out.
"""
import math

import numpy as np

import wbc as W


class GetUp:
    """The low wheel drives; the high wheel, which is in the air, is the reaction wheel that keeps the body from spinning
    (gravity alone could hold only m g l cos(lean) ~ 4 N m)."""

    def __init__(self, v=1.6, acc=1.0, k=4.0, tmax=8.0, kb=3.0):
        self.v, self.acc, self.k, self.tmax, self.kb = v, acc, k, tmax, kb
        self.t = 0.0
        self.done = 0.0
        self.side = None

    def step(self, s, dt):
        """Torques for (wheelL, wheelR, armF, armR), and True once upright and quiet for 0.25 s."""
        self.t += dt
        roll = s["roll"]
        up = abs(roll) < math.radians(30)
        self.done = self.done + dt if up else 0.0
        T = [0.0, 0.0, -12.0 * s["qF"] - 2.0 * s["dF"], -12.0 * s["qR"] - 2.0 * s["dR"]]     # arms held in
        w = (s["wl"], s["wr"])
        if up:
            self.side = None
            for i in (0, 1):
                T[i] = W.clamp(-3.0 * w[i], -20, 20)
        else:
            if self.side is None:
                self.side, self.t = (1 if roll > 0 else 0), 0.0       # roll > 0: right side down
            low, high = self.side, 1 - self.side
            ref = min(self.v, self.acc * self.t) / W.R
            T[low] = W.clamp(self.k * (ref - w[low]), -self.tmax, self.tmax)
            T[high] = W.clamp(-T[low] + self.kb * s["pitch_rate"], -20, 20)
        return np.array(T), self.done > 0.25
