"""
Does something rub or stick between a wheel and the frame (a strap, a stone, a hand), or does somebody hold it? From the drives' own torque, no extra sensor.

Two balances, both of what the motors do beyond what is explained, N m on both wheels together: of the body about the axle (its tilt, its angular acceleration, the tips'
forces), and of the wheels on the ground (the push the accelerometer feels). What rubs between wheel and frame shows in both with the same size and against the way the
wheels turn; a kerb, a push, a load off the middle in one of them only. The smaller one counts. What acts from outside (a person leaning on the rim) shows in the second
one only, like a push: there it takes longer until it counts.

rubs: more than RUB on average over 3 s: it goes on slowly and says so. jam: more than STICK without a break for 0.25 s: that wheel lets go.
held: the second balance alone more than HELD on average over 3 s. side: 0 left, 1 right (the one whose motor does more).
"""
import math

import numpy as np

import wbc as W


class Jam:
    DRAG = 2.0                                 # N m, the drives' own friction on both wheels
    RUB, T_RUB, STICK, T_STICK, HELD = 3.0, 3.0, 6.0, 0.25, 12.0
    LAG, SLOW = 0.04, 0.06                     # s, of the measurements, of the two balances

    def __init__(self, body):
        import model
        self.b, T = body, model.load_masses()
        m = lambda n: T[n]["mass"]
        self.arm = (m("armF") + m("armR") + m("tip") + m("tipR")) / 2
        self.sx, self.sz = m("base") * T["base"]["com"][0], m("base") * T["base"]["com"][2]        # first moment of the frame without the arms (kg m)
        self.base = m("base")
        self.reset()

    def reset(self):
        self.y, self.x, self.d = None, None, None
        self.J, self.jam, self.t, self.side, self.rubs, self.held = np.zeros(2), 0.0, 0.0, 0, False, False
        self.tenths, self.sum, self.n = np.zeros((int(self.T_RUB / 0.1), 2)), np.zeros(2), 0          # means of both (jam, ground) in every 0.1 s of the last 3
        self.more = 0.0                                        # N m the left motor does more than the right one
        self.age = 0.0

    def quiet(self):
        """Arms on their way, a fall, somebody's hands: the balances do not hold."""
        self.y, self.age, self.t, self.jam, self.held = None, 0.0, 0.0, 0.0, False
        self.J[:] = 0.0
        self.tenths[:, 1] = 0.0

    def look(self, s, tau, slope, dt):
        """tau: the last torques (left, right, front arm, rear arm), slope: of the ground along its way (rad). True: a wheel sticks."""
        b, a = self.b, s["force"]
        raw = np.array([a[0], a[2], s["pitch_rate"], s["wl"], s["wr"], *tau])
        if self.y is None:
            self.y, self.x, self.d = raw.copy(), raw.copy(), np.zeros(9)
        k = dt / self.LAG
        self.d += k * (raw - self.y - self.d)
        self.y = raw
        self.x += k * (raw - self.x)
        fx, fz, _, wl, wr, tl, tr, tf, tb = self.x
        dw, dl, dr = self.d[2:5] / dt
        c, sn, cs, ss = math.cos(s["pitch"]), math.sin(s["pitch"]), math.cos(slope), -math.sin(slope)
        n = (ss * c - cs * sn, ss * sn + cs * c)                # up from the ground, in the body
        sx, sz, tips = self.sx, self.sz, 0.0
        for q, front, t in ((s["qF"], True, tf), (s["qR"], False, tb)):
            x, z = W.tip_xz(q, front)
            g = 1 if front else -1
            ax, r = x - g * W.PX, b.arm_g / W.L
            sx, sz = sx + g * self.arm * W.PX + r * ax, sz + r * z
            lever = (ax * n[1] - z * n[0]) * g                  # of the ground's force on the tip about the arm's pivot
            F = max((t + r * (ax * fz - z * fx) * g) / max(lever, 0.08), 0.0) if q > 1.5 else 0.0
            tips += F * (z * n[0] - x * n[1])
        sz += (b.mb - self.base - 2 * self.arm) * b.cz
        body = b.Ib * dw + sz * fx - sx * fz + tl + tr - tips
        ground = tl + tr - W.R * b.M * (fx * n[1] - fz * n[0]) - b.Iw / 2 * (dl + dr)
        k = dt / self.SLOW
        self.J += k * (np.array([body, ground]) - self.J)
        self.more += k * (tl - tr - self.more)
        self.age += dt
        p, q = self.J - self.DRAG * math.tanh((wl + wr) / 0.6)
        j = math.copysign(min(abs(p), abs(q)), p) if p * q > 0 and self.age > 0.3 else 0.0
        self.sum, self.n = self.sum + (j, q), self.n + 1
        if self.n * dt >= 0.1:
            self.tenths = np.vstack([self.tenths[1:], self.sum / self.n])
            self.sum, self.n = np.zeros(2), 0
            m = np.abs(self.tenths.mean(0))
            self.rubs, self.held = bool(m[0] > (0.5 if self.rubs else 1.0) * self.RUB), bool(m[1] > self.HELD)
        self.t = self.t + dt if abs(j) > self.STICK and j * self.jam >= 0 else 0.0
        self.jam = j
        if self.t > self.T_STICK:
            self.side = 0 if self.more * j > 0 else 1
            return True
        return False
