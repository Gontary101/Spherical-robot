"""Further drives with autonomy/tools/drive.py, unchanged, only with other orders of the stops.   drives.py <route> <file.npz> [until s] [seed] [speed m/s]
    round, back, both      the daily round (stairs left out), the same in the opposite direction, once each way
    blocks, bench, yard, facades    other streets, routes from the autonomy agent; the same small quarter, never more than 20 m from the round
STILL=2.5 in the environment: stands so many seconds before it drives off. SPIN=180: 2.5 s after the start it turns on the spot by so many degrees (within STILL: give it 4 s more).
LIFT="40,0.2,0 70,0.4,15 110,0.4,8,90 150,0.4,0,180,3 200,push,150,90": hands take it. At second 40 0.2 m up and let go; at 70 0.4 m up, 15 m further along its way at 1 m/s, a little unsteadily, and
    gently down again; at 110 the same with 8 m, set down turned by 90 deg against its way; at 150 up, held for 3 s, and down on the same spot turned by 180 deg; at 200 a push of 150 N for 0.2 s from 90 deg to the left of ahead."""
import math
import os
import sys

import numpy as np

AUT = os.environ.setdefault("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "autonomy"))
sys.path.insert(0, os.path.join(AUT, "tools"))
route = sys.argv.pop(1)
import drive  # noqa: E402

LAP = drive.LAP
W = str.split
drive.STOPS = dict(round=LAP, back=LAP[::-1], both=LAP + LAP[-2::-1],
                   blocks=W("home passage_east lane_east market lane_west passage_west passage_east lane_east culvert bench gate dock yard home"),
                   bench=W("home yard gate bench culvert lane_east market lane_east culvert hill bench gate dock home"),
                   yard=W("home yard dock gate bench hill bench gate yard home"),
                   facades=W("home passage_east passage_west lane_west market lane_east passage_east passage_west home"))[route]


class Turned(drive.play.Play):
    """The turn on the spot that tells the offset of the accelerometer from a tilt: the offset turns with the body, gravity does not."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        sim, go = self.sim, self.sim.advance
        left, last = math.radians(float(os.environ["SPIN"])), None

        def advance(v, om, dt, **k):
            nonlocal left, last
            if sim.t > 2.5 and left > 0:
                yaw = sim.s["yaw"]
                left -= math.remainder(yaw - last, 2 * math.pi) if last is not None else 0.0
                last, w = yaw, sim.ll.limits()[2]
                v, om, k = 0.0, min(2.0, max(w, 0.2), 0.3 + 2.0 * max(left, 0.0)), {**k, "hold": False}
            return go(v, om, dt, **k)
        sim.advance = advance


class Hands:
    """Forces on the body that hold it where the hands are (50 Hz); called by simworld as the world's disturbance."""

    def __init__(self, sim, plan):
        self.sim, self.plan, self.on, self.log = sim, [a.split(",") for a in plan.split()], None, []

    def step(self):
        sim, d = self.sim, self.sim.r.d
        b = sim.r.bid["base"]
        x, R = d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy()
        if self.on is None:
            if not self.plan or sim.t < float(self.plan[0][0]):
                return np.zeros(6)
            if self.plan[0][1] == "push":
                t, _, F, a = self.plan[0]
                a = math.radians(float(a)) + math.atan2(R[1, 0], R[0, 0]) + math.pi
                if sim.t > float(t) + 0.2:
                    self.plan.pop(0)
                    print(f"{sim.t:.2f} s: pushed with {F} N", flush=True)
                    return np.zeros(6)
                return np.r_[float(F) * math.cos(a), float(F) * math.sin(a), np.zeros(4)]
            _, h, far, turn, hold = [float(x) for x in (*self.plan.pop(0), 0, 0)][:5]
            q = WAY[-1]
            i = int(np.argmin(np.hypot(*(q - x[:2]).T)))
            self.on = dict(t=sim.t, h=h, far=far, turn=math.radians(turn), hold=hold, x=x, i=i, own=x[2] - float(sim.w.ground(x[0], x[1])), yaw=math.atan2(R[1, 0], R[0, 0]), last=x)
            print(f"{sim.t:.2f} s: taken up {h} m, " + (f"carried {far} m, turned {turn:.0f} deg" if far or hold else "to be let go"), flush=True)
        o, u = self.on, sim.t - self.on["t"]
        rise, go = 0.5 + o["h"], o["far"] or o["hold"]              # s to lift; s to carry (1 m/s) or to hold
        if u > rise + go and not go or u > 2 * rise + go + 0.3:
            print(f"{sim.t:.2f} s: let go", flush=True)
            self.on = None
            return np.zeros(6)
        q = WAY[-1]
        k = min(o["i"] + int(min(max(u - rise, 0.0), o["far"]) / 0.05), len(q) - 2)
        at, yaw = (q[k], math.atan2(*(q[min(k + 6, len(q) - 1)] - q[k])[::-1])) if o["far"] else (o["x"][:2], o["yaw"])
        ease = lambda a: 0.5 - 0.5 * math.cos(math.pi * min(max(a, 0.0), 1.0))  # noqa: E731
        up = o["h"] * (ease(u / rise) - ease((u - rise - go) / rise))
        m = ease(u / rise)
        want = np.r_[(1 - m) * o["x"][:2] + m * at, float(sim.w.ground(*at)) + o["own"] + up]
        yaw = o["yaw"] + m * math.remainder(yaw - o["yaw"], 2 * math.pi) + (o["turn"] * ease((u - rise) / go) if go else 0.0)
        v, o["last"] = (want - o["last"]) / 0.02, want
        c, s, w = math.cos(yaw), math.sin(yaw), math.radians(4) * (up > 0.1 and go > 0) * math.sin(5.0 * u)
        A = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ np.array([[1, 0, 0], [0, math.cos(w), -math.sin(w)], [0, math.sin(w), math.cos(w)]])
        E = A @ R.T
        e = 0.5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
        M, vel = float(sim.r.m.body_subtreemass[b]), d.qvel[:3]
        weak = 1.0 if u < 2 * rise + go else 1 - (u - 2 * rise - go) / 0.3
        return weak * np.r_[M * (np.array([0, 0, 9.81]) + 100 * (want - x) + 20 * (v - vel)), 2.0 * (100 * e - 20 * R @ d.qvel[3:6])]


class Load:
    """What the two tyres carry, 100 Hz, to <file>.load.csv: on the robot the low level has to work it out from torque and wheel speed. Put round simworld's own bookkeeping."""

    def __init__(self, sim):
        import mujoco
        m, d, self.rows, after, f = sim.r.m, sim.r.d, [], sim._after, np.zeros(6)
        tyres = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("wheelL", "wheelR")]

        def rec(s0):
            after(s0)
            if sim.k % 5 == 0:
                N = [0.0, 0.0]
                for i in range(d.ncon):
                    for j, g in enumerate(tyres):
                        if g in (d.contact[i].geom1, d.contact[i].geom2):
                            mujoco.mj_contactForce(m, d, i, f)
                            N[j] += f[0]
                self.rows.append((sim.t, *N))
        sim._after = rec


class Handled(drive.play.Play):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.w.disturb = Hands(self.sim, os.environ["LIFT"])
        LOADS.append(Load(self.sim))


LOADS, WAY, smooth = [], [], drive.smooth
drive.smooth = lambda *a, **k: WAY.append(smooth(*a, **k)) or WAY[-1]      # (the last one is the way it drives)
if "LIFT" in os.environ:
    drive.play.Play = Handled
if "SPIN" in os.environ:
    drive.play.Play = Turned
drive.main()
for x in LOADS:
    np.savetxt(sys.argv[1][:-4] + ".load.csv", x.rows, "%.3f", ",", header="t,left N,right N", comments="")
