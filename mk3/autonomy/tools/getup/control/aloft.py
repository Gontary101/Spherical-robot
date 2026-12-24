"""
Do the wheels carry anything? From what the robot itself measures: the torque it gives a wheel, how the wheel answers, the IMU, the tips.

free: neither wheel carries (lifted, or falling). A free wheel answers a torque with its own inertia, a wheel on the ground with the
robot's. Where nothing else moves the wheels, a small torque does, opposite on both, which on the ground turns the robot by a fraction of
a milliradian: for 0.4 s after a sign that something happens to it (IMU, arms), otherwise for 0.1 s every second. falling: the IMU has read almost nothing for 20 ms.

Belly down: in a fall as a ball the wheels turn the body against themselves until its belly points down, where it has the most room to
the ground, and stop it again before the ground comes.
"""
import math

import numpy as np

import wbc as W


class Aloft:
    N, EVERY = 80, 5                          # samples the answer is judged over (two periods of the shaking), and how often
    SHAKE, HZ = 3.0, 12.5                     # N m on each wheel (the drives' own friction takes 1 of it)
    PAUSE, BURST, AWAKE = 1.0, 0.1, 0.4       # s: how often and how long without a sign, after a sign
    CALM, JOLT, TURN = 0.5, 4.0, 0.15         # m/s^2 off gravity that count as a sign, and in somebody's hands; rad/s
    LEAST = 0.3                               # (rad/s)^2, sum over the samples: less torque than this says nothing
    LAG, DELAY = 2, 0.005                     # samples, s until a torque shows
    FREE, BOUND, DRAG = 0.45, 0.25, 2.0       # share of a free wheel's answer; N m that something else may do to it
    G0, G1, T_FALL, T_HANDS = 3.0, 12.0, 0.020, 0.060       # m/s^2; s of free fall until it believes it, and where somebody held it (18 mm)
    PEAK, RATE = 100.0, 19.0                  # N m of each wheel motor and rad/s between body and wheel when it turns the body in the air
    AMPS, VOLT = 80.0, 45.0                   # what the battery gives for it, both packs (one pack: 55)
    T_CLIMB = 0.6                             # s neither wheel carries before it counts on stairs
    LATE, KW = 0.015, 0.7                     # s it wants to be still before the ground comes; share of the torque it counts on for stopping

    def __init__(self, body):
        self.J, self.Jw = body.J_ball, 0.5 * body.Iw           # the body in the air, one wheel
        self.rel = self.RATE * body.Iw / (self.J + body.Iw)     # rad/s of the body then
        self.reset()

    def reset(self):
        self.n, self.t, self.t0 = 0, 0.0, 0.0
        self.y, self.u, self.a = np.zeros((self.N, 2)), np.zeros((self.N + self.LAG, 2)), np.zeros(2)
        self.c, self.drag = np.zeros(2), np.zeros(2)
        self.free = self.falling = False
        self.wake, self.t_loose = 9.0, 0.0
        self.t_off, self.go, self.sent = 0.0, None, [0.0] * 3

    def look(self, s, tips, dt, hands=False, pushed=False, climbing=False):
        """s: state (with acc: what the accelerometer reads, m/s^2), tips: does an arm's tip stand on something?
        hands: somebody holds it, and it must not whirl its body round in their hands; pushed: something moves its arms then;
        climbing: the arms lift both wheels off for up to 0.35 s at a time."""
        g = s.get("acc", W.G)
        self.t0 = self.t0 + dt if g < self.G0 else 0.0
        if self.t0 > (self.T_HANDS if hands else self.T_FALL):
            self.free = self.falling = True
        elif self.falling and g > self.G1:
            self.free = self.falling = False
            self.n, self.go, self.sent = 0, None, [0.0] * 3
        self.t_off = 0.0 if tips else self.t_off + dt
        off = abs(g - W.G)
        sign = pushed or off > self.JOLT if hands else off > self.CALM or abs(s["pitch_rate"]) + abs(s["roll_rate"]) > self.TURN
        self.wake = 0.0 if sign else self.wake + dt
        self.y = np.roll(self.y, -1, 0)
        self.y[-1] = s["wl"] + s["pitch_rate"], s["wr"] + s["pitch_rate"]
        self.n += 1
        if self.falling or self.n < self.N or self.n % self.EVERY:
            return
        A = np.ones((self.N, 3))
        A[:, 1] = np.arange(self.N) * dt
        if self.u[:self.N].var(0).min() * self.N < self.LEAST:
            return
        for i in (0, 1):
            A[:, 2] = self.u[:self.N, i]
            x = np.linalg.solve(A.T @ A + np.diag([0, 0, 1e-3]), A.T @ self.y[:, i])
            self.c[i], self.drag[i] = x[2], x[1] * self.Jw
        loose = self.c.min() > self.FREE and np.abs(self.drag).max() < self.DRAG
        self.t_loose = self.t_loose + self.EVERY * dt if loose else 0.0
        if loose and (self.t_loose > self.T_CLIMB if climbing else self.t_off > 0.04 or self.t_loose > 0.12):          # (held low, its tips still reach the ground)
            self.free = True
        elif self.c.min() < self.BOUND:
            self.free = False

    def told(self, tau, shake, dt):
        """The torques that go out (wheels), with the shaking where it is wanted."""
        self.t += dt
        if shake and (self.wake < self.AWAKE or self.t % self.PAUSE < self.BURST):
            x = self.SHAKE * math.copysign(1.0, math.sin(2 * math.pi * self.HZ * self.t))
            tau = tau + np.array([x, -x, 0.0, 0.0])
        self.a = self.a + tau[:2] * dt / self.Jw
        self.u = np.roll(self.u, -1, 0)
        self.u[-1] = self.a
        return tau

    # ---------------------------------------------------------------- belly down
    def reach(self, t):
        """rad the body can turn in t seconds from rest to rest."""
        w = self.rel
        ta = w * self.J / (2 * self.PEAK)
        up, down = ta, ta / self.KW
        if t <= up + down:
            return 0.5 * w / ta * max(t, 0.0) ** 2 / (1 + 1 / self.KW)
        return w * (t - 0.5 * (up + down))

    def turn(self, s, room, dt):
        """Torque of each wheel while it falls. room (m): from the lowest point to the ground."""
        v = -s["vz"]
        t = (math.sqrt(max(v * v + 2 * W.G * max(room, 0.0), 0.0)) - v) / W.G - self.LATE
        w = s["pitch_rate"] + sum(self.sent)                    # what the last torques have done to it since that was measured
        q = s["swing"] + self.DELAY * w
        if self.go is None:
            left = max(abs(q) - self.reach(t), 0.0)
            self.go = abs(s["lean"]) < 1.0 and self.better(left, abs(q))
        acc = 2 * self.PEAK / self.J
        want = 0.0
        if self.go and t > abs(w) / (self.KW * acc):
            want = -math.copysign(min(math.sqrt(2 * self.KW * acc * abs(q)), self.rel, 40.0 * abs(q)), q)
        T = W.clamp(-(want - w) * self.J / 0.006 / 2, -self.PEAK, self.PEAK)        # (the wheels get the opposite of what the body gets)
        rel = 0.5 * (s["wl"] + s["wr"])
        if T * rel > 0:                                        # per motor: copper + T rel <= half the battery's power
            c, P = 1.5 * W.S.RS04["R_line"] / W.S.RS04["kt"] ** 2, 0.5 * self.AMPS * self.VOLT
            T = math.copysign(min(abs(T), (math.sqrt(rel * rel + 4 * c * P) - abs(rel)) / (2 * c)), T)
        self.sent = [*self.sent[1:], -2 * T * dt / self.J]
        return T

    @staticmethod
    def better(new, old):
        return new < old - 0.05
