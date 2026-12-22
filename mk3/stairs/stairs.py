"""
Stairs, up and down, rest to rest: on every tread the robot stands still on two tyres and both tips, then crosses one nosing in one go.

    c = StairClimber.flight(rise, tread, n=6, x0=1.0, up=True)      # metres; or StairClimber(edges, heights, up)
    tau = c.step(state)                                             # state: dict of sim/model.py Robot.state(); wheelL wheelR armF armR (N m)
    c.mode, c.i, c.repeats, c.gave_up, c.done                                    # 'prepare' / 'cross' / 'landing', edge it works on, repeats, over the last edge

All references are functions of the contact angle of the wheel on the nosing (from the axle's position), not of time: the motion waits and
hurries with the robot, and a crossing that fails rolls back into the notch and is repeated. Laws: ctl.py (up), ctld.py (down); parameters:
params.json, made by opt2.py (CMA-ES on the planar twin plan.py, checked in full MuJoCo), one table per geometry, interpolated over the rise in between.
"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for _p in ("", "sim", "control"):
    sys.path.insert(1, os.path.join(os.path.dirname(HERE), _p))
import ctl, ctld
PAR = json.load(open(os.path.join(HERE, "params.json")))


def parameters(rise, up=True):
    """parameter table (first, middle, last edge of a flight) for this rise: between the two nearest trained ones"""
    d = "up" if up else "down"
    K = sorted((int(k[len(d):].split("x")[0]) * 1e-3, k) for k in PAR if k.startswith(d))
    T = [np.array(PAR[k]) if not up else ctl.grow(np.array(PAR[k])) for _, k in K]
    for (r0, _), (r1, _), A, B in zip(K, K[1:], T, T[1:]):
        if r0 <= rise <= r1: return A + (rise - r0) / (r1 - r0) * (B - A)
    return T[0] if rise < K[0][0] else T[-1]


class StairClimber:
    def __init__(self, edges, heights, up=True, frame=(0.0, 0.0, 0.0, 0.0), mass=34.65, params=None):
        """edges: x of the n nosings along the walking direction; heights: of the n + 1 levels, the one the robot stands on first.
        frame: x, y, z, yaw of the stairs' frame in the world of the state (x along the flight, y = 0 in the line to walk on)."""
        self.X, self.H, self.n, self.up, self.fr, self.M = np.array([0.0] + list(edges)), np.array(heights, float), len(edges), up, frame, mass
        self.P = parameters(abs(self.H[-1] - self.H[0]) / self.n, up) if params is None else np.array(params)
        self.mem, self.tau, self.s, self.t = np.zeros(24), np.zeros(4), np.zeros(19), None
        self.mem[1] = 1

    @classmethod
    def flight(cls, rise, tread, n=6, x0=1.0, up=True, z0=0.0, **kw):
        sg = 1 if up else -1
        return cls([x0 + i * tread for i in range(n)], [z0 + sg * i * rise for i in range(n + 1)], up, **kw)

    i = property(lambda self: int(self.mem[1]))
    repeats = property(lambda self: int(self.mem[18]))
    gave_up = property(lambda self: self.mem[17] > 0)                             # four crossings failed: it stands in the notch and stays there
    done = property(lambda self: self.mem[1] > self.n)
    slope = property(lambda self: float(self.mem[14]) * (1 if self.up else -1) * (self.mem[0] > 0))      # of the wheels' path now (rad), for the estimator
    mode = property(lambda self: "landing" if self.done else ("prepare", "cross")[int(self.mem[0])])

    def step(self, q, dt=0.002):
        s, (x0, y0, z0, w0) = self.s, self.fr
        c, sn, dx, dy = math.cos(w0), math.sin(w0), q["pos"][0] - x0, q["pos"][1] - y0
        yaw = math.atan2(math.sin(q["yaw"] - w0), math.cos(q["yaw"] - w0))
        s[0], s[1], s[2] = c * dx + sn * dy, -sn * dx + c * dy, q["pos"][2] - z0
        s[3], s[4], s[5] = q["v"] * math.cos(yaw) - q["vy"] * math.sin(yaw), q["v"] * math.sin(yaw) + q["vy"] * math.cos(yaw), q["vz"]
        s[6], s[7], s[8], s[9], s[10], s[11] = -q["swing"], -q["pitch_rate"], q["roll"], q["roll_rate"], yaw, q["w"]
        s[12], s[13], s[14], s[15], s[16], s[17] = q["qF"], q["qR"], q["dF"], q["dR"], q["wl"], q["wr"]
        k = 0 if self.mem[1] < 2 else 2 if self.mem[1] >= self.n else 1
        (ctl.control if self.up else ctld.control_down)(s, self.P[k], self.mem, self.X, self.H, self.n, self.M, dt, self.tau)
        return self.tau.copy()
