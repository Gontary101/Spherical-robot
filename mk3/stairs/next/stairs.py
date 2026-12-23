# not proven, work in progress: state of 23 Dec 01:08 UTC, see ../../handoff/stairs.md; the released files are one folder up
"""
Stairs up, rest to rest: on every tread the robot stands still in the notch (both tyres against the riser, both tips down), then crosses one nosing in one go.

    c = StairClimber(x1, x2, h1, h2, n, frame)      # standing square .2 to .4 m before the first riser. From the map, in the frame: x of risers 1 and 2, height of treads 1 and 2 above the ground, number of risers
    while not (c.done or c.gave_up or c.refused):
        if c.wants_view:  c.look(x_next, x_after, rise_next, rise_after)      # a fresh reading of the front camera / map: x of the next two risers, height of the next tread above the
                                                                              # one it stands on, rise from there to the one after (nan: there is none). No reading: do not call it. In the same frame
                                                                              # and with the SAME pose as the last state: only the distance from the robot counts. More than 8 cm off what it has felt: ignored
        tau = c.step(state)                         # every 2 ms. state: dict of sim/model.py Robot.state(). tau: wheelL wheelR armF armR (N m at the output)
    c.refused: the first 1 to 2 s are a friction test on the ground before the stairs (grip.py; the wheels jerk forward and back, the robot moves by up to 6 cm and stays folded). It measured c.friction, less than
    grip.MUMIN: it does not climb and stays where it is.   c.done: it stands on the landing, wheels rolling on slowly.   c.gave_up: it stands safely in the notch of step c.i on both arms and stays there as long as step() is called; somebody has to decide

The pose of the state is used once, at the start. From then on the climber counts its own way from v, vy, vz and w (ctl.reckon): a jump of the localisation moves nothing.
It learns the flight while it climbs: every riser it stands against is measured by touch, and so is what the map shows wrong on the average. The mass is always the empty robot's: what cargo there is it learns from the arms.
Laws: grip.py (friction test), ctl.py (climb), ctlb.py (way back after a failed crossing). Numbers: params.json, made by mkpar.py from tables/. Test: test_stairs.py; large sets of climbs with every limit: cl.py.
Only for flights up; the way down is not ready (ctlb.py control_tail, tail first, is in work).
"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
MK = os.path.join(HERE, "mk3") if os.path.isdir(os.path.join(HERE, "mk3")) else os.path.dirname(os.path.dirname(HERE))
for _p in (os.path.join(MK, "control"), os.path.join(MK, "sim"), MK, HERE):
    if _p not in sys.path: sys.path.insert(0, _p)
import ctl, ctlb, grip
MASS = 35.3                                       # kg, the empty robot
WAIT = 0.3                                        # s in the notch before the map is read: the camera needs that long


def parameters():
    p = json.load(open(os.path.join(HERE, "params.json")))
    up, back = ctl.grow(np.array(p["up"])[None])[0, :ctl.NP], np.array(p["back"])
    return np.concatenate([up, back, ctlb.SEEDB[len(back):]])


class StairClimber:
    def __init__(self, x1, x2, h1, h2, n, frame=(0.0, 0.0, 0.0, 0.0), mass=MASS, params=None, test=True):
        """frame: x, y, z, yaw of the stairs' frame in the world of the state: x along the flight, y = 0 the line to walk on, z = 0 the ground before the flight. test: with the friction test."""
        self.n, self.fr, self.M, self.P = n, frame, mass, parameters() if params is None else params
        self.X, self.H = np.zeros(n + 1), np.zeros(n + 1)
        self.mem, self.tau, self.s, self.t = np.zeros(110), np.zeros(4), np.zeros(19), 0.0
        self.est = self.mem[96:110]
        ctl.first(self.X, self.H, n, x1, x2, h1, h2, self.est)
        self.mem[1], self.in_notch = 1, 0.0
        self.g, self.test, self.own = np.zeros(grip.NG), test, np.zeros(12)       # own: place and heading counted from the wheels and the gyro (ctl.reckon)

    i = property(lambda self: int(self.mem[1]))                                  # the riser it stands before or crosses; n + 1: over the last one
    repeats = property(lambda self: int(self.mem[18]))
    friction = property(lambda self: float(self.g[4]))                            # measured; 0: not yet
    refused = property(lambda self: self.test and self.g[0] == 3 and self.g[4] < grip.MUMIN)
    gave_up = property(lambda self: self.mem[17] > 0 and self.mem[0] == 0)
    done = property(lambda self: self.mem[1] > self.n)
    wants_view = property(lambda self: self.in_notch > WAIT and self.est[7] != self.i <= self.n)
    slope = property(lambda self: float(self.mem[14]) * (self.mem[0] > 0))       # of the wheels' path now (rad), for the estimator
    mode = property(lambda self: "refused" if self.refused else "friction test" if self.test and self.g[0] < 3 else "landing" if self.done else "stopped" if self.gave_up else ("notch", "cross")[int(self.mem[0])])

    def look(self, x_next, x_after, rise_next, rise_after):
        d = float(self.own[4])                                                   # how far the map's pose is off the robot's own count now
        ctl.look(self.X, self.H, self.n, self.i, self.est, float(x_next) - d, float(x_after) - d, float(rise_next), float(rise_after))

    def step(self, q, dt=0.002):
        s, (x0, y0, z0, w0) = self.s, self.fr
        c, sn, dx, dy = math.cos(w0), math.sin(w0), q["pos"][0] - x0, q["pos"][1] - y0
        yaw = math.atan2(math.sin(q["yaw"] - w0), math.cos(q["yaw"] - w0))
        s[0], s[1], s[2] = c * dx + sn * dy, -sn * dx + c * dy, q["pos"][2] - z0
        s[5] = q["vz"]
        s[6], s[7], s[8], s[9], s[10], s[11] = -q["swing"], -q["pitch_rate"], q["roll"], q["roll_rate"], yaw, q["w"]
        s[12], s[13], s[14], s[15], s[16], s[17], s[18] = q["qF"], q["qR"], q["dF"], q["dR"], q["wl"], q["wr"], self.t
        ctl.reckon(s, self.own, q["v"], q["vy"], dt, self.gave_up)      # from here on the map's pose is not used any more: when the localisation corrects itself, the robot must not drive after it
        if self.test and (self.g[0] < 3 or self.refused):
            grip.grip(s, self.g, self.M, dt, self.tau); self.t += dt
            return self.tau.copy()
        i = self.i
        at = i <= self.n and self.mem[0] == 0 and (self.mem[81] > 0 if i == 1 else abs(ctl.notch(self.X, self.H, i)[0] - s[0] - self.mem[15]) < .035) and abs(s[3]) < .15
        self.in_notch = self.in_notch + dt if at else 0.0
        ctlb.control_climb(s, self.P, self.mem, self.X, self.H, self.n, self.M, dt, self.tau)
        self.t += dt
        return self.tau.copy()
