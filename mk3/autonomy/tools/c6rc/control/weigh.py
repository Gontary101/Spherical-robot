"""
Weighing itself: with the arms folded the body hangs between the wheels like a pendulum. The wheels shake it gently on the spot for
five seconds; how far the body swings against the torque gives its first moment (weight times distance of the centre of mass below
the axle), how quickly the robot follows its mass (not good enough to be used). Slope of the floor, friction of the
drives and rolling resistance are unknowns of the same fit.
"""
import math

import numpy as np

import wbc as W


class Weigh:
    T, A = 5.0, ((2.0, 0.4), (7.0, 1.3))       # s; N m and Hz of the two sines
    BIN = 0.05                                 # s, the equations are integrated over these

    def __init__(self, body):
        self.b, self.t, self.rows, self.acc, self.last = body, 0.0, [], np.zeros(6), None
        self.mass, self.up, self.err = None, None, None

    def step(self, s, dt):
        """Torque of the wheel pair (N m), and True when done (mass and up are set, or None where the fit is not to be trusted)."""
        t, phi, dphi, v = self.t, -s["pitch"], -s["pitch_rate"], s["v"]
        end = min(1.0, t / 0.3, max((self.T - t) / 0.3, 0.0))
        T = end * sum(a * math.sin(2 * math.pi * f * t) for a, f in self.A) - 6.0 * v
        c, sn = math.cos(phi), math.sin(phi)
        if self.last is not None:
            v0, T0 = self.last
            dv = v - v0
            self.acc += T0 * dt, W.G * sn * dt + c * dv, W.G * c * dt - sn * dv, dt, math.tanh(v / 0.02) * dt, math.tanh(0.5 * (s["wl"] + s["wr"]) / 0.15) * dt
        self.last = (v, T)
        self.t += dt
        if int(self.t / self.BIN) > int(t / self.BIN):
            self.rows.append(np.concatenate([self.acc, [dphi, v, c, sn]]))
            self.acc = np.zeros(6)
        if self.t < self.T:
            return T, False
        self._fit()
        return 0.0, True

    def _fit(self):
        a = np.array(self.rows)
        d = np.diff(a[:, 6:8], axis=0)
        q = a[1:]
        # body: I dw = int (T - friction) - p1 int(g sin + c a) - p2 int(g cos - s a)
        A = np.stack([d[:, 0], q[:, 1], q[:, 2], q[:, 5]], 1)
        (I, p1, p2, f), *_ = np.linalg.lstsq(A, q[:, 0], rcond=None)
        e1 = q[:, 0] - A @ (I, p1, p2, f)
        # robot: (M + Iw/R2) dv + d(horizontal momentum of the body's offset) = int (T - friction) / R - rolling - slope
        h = (p1 * a[:, 8] - p2 * a[:, 9]) * a[:, 6]
        B = np.stack([d[:, 1], q[:, 4], q[:, 3]], 1)
        y = (q[:, 0] - f * q[:, 5]) / W.R - np.diff(h)
        (m, _, _), *_ = np.linalg.lstsq(B, y, rcond=None)
        e2 = y - B @ np.linalg.lstsq(B, y, rcond=None)[0]
        S = lambda A, e: np.sqrt(np.diag(np.linalg.inv(A.T @ A)) * (e @ e) / max(len(e) - A.shape[1], 1))
        self.err = (float(S(B, e2)[0]), float(S(A, e1)[1]))
        M = float(m) - self.b.Iw / W.R ** 2
        self.raw = dict(I=float(I), p1=float(p1), p2=float(p2), f=float(f), M=M)
        # (the mass is in raw only: it comes out 5 to 11 % too high, worse than the table's. mass stays None)
        if self.err[1] < 0.15 and 0.0 < p1 < 6.0:
            self.up = (self.b.p1_folded - float(p1)) / (self.mass or self.b.M)
