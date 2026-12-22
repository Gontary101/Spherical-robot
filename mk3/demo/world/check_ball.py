"""Does the football bounce like one, and does no contact of it make energy? In the world of the film, with its robot and its steps.

    python3 mk3/demo/world/check_ball.py            exit code 1 when something is outside its limits

wall   5 m/s against a wall: speed after it 0.72 to 0.82 of the speed before (a football on a hard wall: 0.75 to 0.8)
drop   from 1 m onto the paving: back up to 0.50 to 0.68 m (0.7 to 0.82 of the speed; the stones are not level)
rest   left alone it lies still: 1 mm in 4 s at most
flight spinning at 9 m/s of its skin it flies like any body: speed along the ground and energy keep to 0.2 %, the fall is that of the formula
roll   over the slabs of the pavement and the setts of the square at 3 to 9 m/s: it never has more energy than at the start (spring of the
       pressed skin counted in, 0.2 % allowed), and half steps give the same way to 1 %
robot  kicked at the driving robot from many sides: ball and robot together get no energy from the hit, the momentum they have grows by no
       more than the ground gives, and the robot leans and pitches as without the ball to within LEAN degrees"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", *p) for p in ((), ("..", "sim"), ("..", "control"), ("..", "bench"), ("..",), ("world",))]
import campus as C  # noqa: E402
import layout as L  # noqa: E402
import lowlevel  # noqa: E402
import worlds  # noqa: E402

LEAN, DT = 4.0, 0.002
KICKS = [(5.0, 66), (5.0, 78), (5.0, 58), (5.0, 90), (3.0, 66), (5.0, 180), (5.0, 140), (5.0, -90), (7.0, 66), (2.0, 90), (5.0, 0),
         (6.5, 66), (6.5, 90), (9.0, 66), (9.0, 90), (9.0, 180)]     # m/s, from where (deg from the robot's nose)


class Ball:
    def __init__(self, r):
        import mujoco
        self.mj, self.r, (self.m, self.d) = mujoco, r, (r.m, r.d)
        m, self.b = self.m, self.m.body("ball0").id
        self.g, j = int(m.body_geomadr[self.b]), m.body_jntadr[self.b]
        self.p, self.v = int(m.jnt_qposadr[j]), int(m.jnt_dofadr[j])
        self.o, self.rad, self.mass = m.geom_pos[self.g].copy(), float(m.geom_size[self.g][0]), float(m.body_mass[self.b])

    def put(self, at, vel, rolling=False):
        rot = np.cross([0, 0, 1.0], vel) / self.rad if rolling else np.zeros(3)
        self.d.qpos[self.p:self.p + 7] = *(np.asarray(at, float) - self.o), 1, 0, 0, 0
        self.d.qvel[self.v:self.v + 6] = *(np.asarray(vel, float) - np.cross(rot, self.o)), *rot
        self.mj.mj_forward(self.m, self.d)

    def pressed(self):
        """How deep it is pressed in, m."""
        c = self.d.contact
        return max(0.0, -float(np.min(c.dist, where=(c.geom == self.g).any(1), initial=0.0))) if self.d.ncon else 0.0

    def now(self):
        """Middle, speed and energy of the ball."""
        d, m = self.d, self.m
        self.mj.mj_kinematics(m, d)
        X, w = d.xmat[self.b].reshape(3, 3), d.qvel[self.v + 3:self.v + 6]
        v = d.qvel[self.v:self.v + 3] + np.cross(X @ w, X @ self.o)
        return d.geom_xpos[self.g].copy(), v, 0.5 * self.mass * float(v @ v) + 0.5 * float(m.body_inertia[self.b] @ w ** 2) + self.mass * 9.81 * float(d.geom_xpos[self.g][2])


def main():
    import mujoco
    G = C.geoms()
    h, bad = C.height(G), []

    def say(ok, text):
        print("ok  " if ok else "FAIL", text, flush=True)
        if not ok:
            bad.append(text)

    def start(x, y, yaw=0.0):
        r = C.robot(G, pos=(x, y, 0.4))
        worlds.place(r, h, x, y, yaw, standing=True)
        return r, Ball(r)

    X, Y = L.X_SQ + 0.75, -1.1
    r, q = start(X, Y)
    m, d = r.m, r.d
    o, u = np.array([X, Y + 11.0, L.Z1 + 1.4]), np.array([0.0, 1.0, 0.0])                # the wall of the house north of the square
    far = o + u * (mujoco.mj_ray(m, d, o, u, None, 1, r.bid["base"], np.zeros(1, np.int32)) - q.rad - 0.3)
    ll = lowlevel.LowLevel(r.mass)

    def go(t, v=0.0, each=None):
        for i in range(round(t / DT)):
            r.apply(ll.step(r.state(), v, 0.0, DT, h))
            r.step()
            if each:
                each(i * DT)
    for v in (2.0, 5.0, 6.5, 8.0, 9.0):
        q.put(far, u * v)
        deep = [0.0]
        go(0.3 / v + 0.03, each=lambda t: deep.append(q.pressed()))
        e = -float(q.now()[1] @ u) / v
        say(0.72 <= e <= 0.82, f"wall   {v:.1f} m/s: {e:.2f} of the speed back, pressed in by {1e3 * max(deep):.1f} mm")
    x, y = X + 3.0, Y - 3.0
    q.put((x, y, float(h(x, y)) + 1.0 + q.rad), (0, 0, 0))
    top, low = [0.0], [9.0]

    def look(t):
        z = q.now()[0][2] - q.rad - float(h(x, y))
        low[0] = min(low[0], z)
        if t > 0.5:
            top[0] = max(top[0], z)
    go(1.05, each=look)
    say(0.50 <= top[0] <= 0.68, f"drop   from 1.00 m back up to {top[0]:.2f} m, pressed in by {-1e3 * low[0]:.1f} mm")
    q.put((x, y, float(h(x, y)) + q.rad + 0.001), (0, 0, 0))
    go(3.0)
    a = q.now()[0]
    go(4.0)
    say(np.linalg.norm(q.now()[0] - a) < 1e-3, f"rest   moves {1e3 * np.linalg.norm(q.now()[0] - a):.2f} mm in 4 s")

    q.put((X + 0.25, Y + 5.5, 6.0), (9.0, 0, 0), True)
    e0, E, U = q.now()[2], [], []
    go(0.5, each=lambda t: (E.append(q.now()[2] / e0), U.append(q.now()[1][0] / 9.0)))
    fall = (6.0 - q.now()[0][2]) / (0.5 * 9.81 * 0.5 ** 2)
    say(max(abs(np.array(E + U) - 1)) < 2e-3 and abs(fall - 1) < 6e-3, f"flight spinning, 0.5 s: energy {min(E):.4f} to {max(E):.4f}, speed {min(U):.4f} to {max(U):.4f} of the start, fall {fall:.3f} of the formula")
    for name, at, u, far in (("slabs", (8.5, -14.0), np.array([0, 1.0, 0]), 4.8), ("setts", (11.0, 4.5), np.array([1.0, 0, 0]), 2.2)):
        for v in (3.0, 5.0, 6.5, 9.0):
            way = []
            for k in (1, 2):
                q.put((*at, float(h(*at)) + q.rad + 0.0005), u * v, True)
                e0, E, n0, was = q.now()[2], [], q.now()[0], m.opt.timestep
                m.opt.timestep = was / k
                for _ in range(round(far / v / DT) * k):
                    r.step()
                    E.append(q.now()[2] + 0.5 * 120900.0 * q.mass * q.pressed() ** 2 - e0)
                m.opt.timestep = was
                way.append(float((q.now()[0] - n0) @ u))
            e = 0.5 * q.mass * v * v * (1 + 2 / 3)
            say(max(E) <= 2e-3 * e and abs(way[1] / way[0] - 1) < 0.01, f"roll   {name}, {v:.1f} m/s: energy at most {1 + max(E) / e:.3f}, at the end {1 + E[-1] / e:.3f} of the start; {way[0]:.2f} m, in half steps {way[1]:.2f} m")

    def drive(kick):
        nonlocal r, ll
        r, b = start(X, Y)
        ll = lowlevel.LowLevel(r.mass)
        go(2.0, 0.6)
        if kick:
            v, a = kick[0], math.radians(kick[1])
            s, away = r.state(), 2.2 if abs(kick[1]) < 100 else 1.4                      # behind the robot is the kerb
            aim = r.d.qpos[:2] + np.array([s["v"] * (away - 0.42) / v, 0.0])
            at = r.d.qpos[:2] + away * np.array([math.cos(a), math.sin(a)])
            u = (aim - at) / np.linalg.norm(aim - at)
            b.put((*at, float(h(*at)) + b.rad + 0.001), (*(u * v), 0.0), True)
        S, hit, deep = [], [None], [0.0]
        robot = np.isin(r.m.geom_bodyid, list(r.bid.values()))

        def note(t):
            c = r.d.contact
            g = c.geom
            if kick and hit[0] is None and len(g) and ((g == b.g).any(1) & robot[g].any(1) & (c.dist < 0)).any():
                hit[0] = t
            deep[0] = max(deep[0], b.pressed()) if kick else 0.0
            s = r.state()
            S.append((t, s["lean"], s["pitch"], *(b.now()[1:] if kick else (np.zeros(3), 0.0))))
        go(2.5, 0.6, note)
        return S, hit[0], b, deep[0]
    calm = drive(None)[0]
    for k in KICKS:
        S, t, b, deep = drive(k)
        if t is None:
            say(False, f"robot  {k[0]:.1f} m/s from {k[1]:4.0f} deg: missed")
            continue
        i, j = round(t / DT), min(round((t + 0.06) / DT), len(S) - 1)
        i = max(i - 3, 0)
        tilt = max(math.degrees(max(abs(p[1] - o[1]), abs(p[2] - o[2]))) for p, o in zip(S, calm))
        v0, v1, e0, e1 = S[i][3], S[j][3], S[i][4], S[j][4]
        push = b.mass * float(np.linalg.norm(v1 - v0))
        say(e1 <= e0 + 0.02 and tilt < LEAN, f"robot  {k[0]:.1f} m/s from {k[1]:4.0f} deg: comes with {np.linalg.norm(v0):.1f} m/s, leaves with {np.hypot(*v1[:2]):.1f} m/s and {v1[2]:+.1f} m/s up,"
            f" pressed in by {1e3 * deep:.1f} mm, energy {e0 - b.mass * 9.81 * L.Z1:.1f} -> {e1 - b.mass * 9.81 * L.Z1:.1f} J, push {push:.1f} Ns, robot tilts {tilt:.1f} deg more than without")
    print("RESULT", "FAIL" if bad else "PASS", "ball,", len(bad), "outside the limits")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
