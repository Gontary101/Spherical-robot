"""
Recordings for the film that need only the low-level controller: real controller, full physics, the visible world. What needs eyes and a
planner (crossing, people, cafe, desk, lane, sensors) is recorded by autonomy/play.py --full --rec.

    python3 takes.py [unfold,kerb,ramp,push,getup]      -> demo/rec/<name>.json; prints how each one went

Nothing here moves the robot by hand. Outside causes are written into the recording (info.outside): the kick that sends the football.
"""
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); MK3 = os.path.join(HERE, "..", "..")
sys.path[:0] = [os.path.join(MK3, x) for x in ("demo", "sim", "control", "bench", "demo/world", "")]
import campus as C  # noqa: E402
import layout as L  # noqa: E402
import lowlevel as LL  # noqa: E402
import spec as S  # noqa: E402
import worlds  # noqa: E402
from record import Recorder  # noqa: E402

DT = 0.002
# The LiDAR's mast (m of travel): up while the robot drives and climbs, down as a ball, on its side and while the arms unfold. simworld.MAST is the
# collision shape of the raised mast; MASS: LiDAR 265 g, plug, cap, bracket, rods, rack and screws (out/bom.csv)
UP, RATE, MASS = S.MAST_TRAVEL * 1e-3, 0.0495, 0.51
MAST = '<geom name="mast" type="capsule" fromto="0 0 0.24 0 0 0.375" size="0.033" group="3" friction="0.3" mass="0" rgba=".2 .2 .2 1"/>'


class Mast:
    def __init__(self, r, z):
        self.m, self.g, self.b, self.z = r.m, r.m.geom("mast").id, r.m.body("base").id, z
        self.com, self.pos, self.on = float(r.m.body_ipos[self.b, 2]), float(r.m.geom_pos[self.g, 2]), (int(r.m.geom_contype[self.g]), int(r.m.geom_conaffinity[self.g]))
        self.set()

    def set(self):
        m, g, b = self.m, self.g, self.b
        m.geom_pos[g, 2] = self.pos + self.z - UP
        m.body_ipos[b, 2] = self.com + MASS * self.z / m.body_mass[b]
        m.geom_contype[g], m.geom_conaffinity[g] = self.on if self.z > 0 else (0, 0)          # stowed it is inside the ball

    def step(self, mode):
        z = min(UP, self.z + RATE * DT) if mode in ("drive", "climb") else self.z if mode == "getup" and self.z > 0 else max(0.0, self.z - RATE * DT)
        if z != self.z:
            self.z = z; self.set()


def walker(x, y, heading, v, t0=0.0):
    """Person who walks straight ahead and passes (x, y) at t0."""
    return lambda t: (x + math.cos(heading) * v * (t - t0), y + math.sin(heading) * v * (t - t0), float(L.ground(x, y)), heading, v)


# seconds, start (x, y, heading), speed over time, people, extras. Everything must stay inside layout.CORRIDOR on the square: outside it the stones
# of the picture are not the ground of the physics
TAKES = dict(
    unfold=dict(T=7.0, at=(L.X_BAND + 1.0, -8.6, 0.0), stowed=True, request=lambda t: "unfold" if t > 2.2 else "fold", v=lambda t: 0.0),
    kerb=dict(T=9.0, at=(L.X_KERB - 1.8, -2.4, 0.0), v=lambda t: 0.8 if t > .6 else 0, people=[walker(L.X_KERB + 3.2, 1.35, -math.pi / 2, 1.25, 6.4)]),
    ramp=dict(T=13.0, at=(L.X_RAMP - 1.0, sum((L.RAMP["y0"], L.RAMP["y1"])) / 2, 0.0), v=lambda t: 0.8 if t > .6 else 0),
    push=dict(T=7.0, at=(L.X_SQ + 0.75, -1.1, 0.0), v=lambda t: 0.6 if t > .6 else 0, kick=dict(t=2.4, off=(1.15, 2.6), v=5.0, body="ball0")),
    getup=dict(T=8.0, at=(L.X_BAND + 1.0, -8.6, 0.0), stowed=True, roll=math.radians(100), v=lambda t: 0.0))


def run(name, k):
    import mujoco
    G = C.geoms(); h = C.height(G); x, y, yaw = k["at"]; r = C.robot(G, pos=(x, y, .4), visual=MAST); worlds.place(r, h, x, y, yaw, standing=not k.get("stowed")); m, d = r.m, r.d
    if "roll" in k:                                              # lies on its side: turned about the way it looks, resting on the ball's outline
        a = k["roll"] / 2; q = np.array([math.cos(yaw / 2) * math.cos(a), math.cos(yaw / 2) * math.sin(a), math.sin(yaw / 2) * math.sin(a), math.sin(yaw / 2) * math.cos(a)]); d.qpos[3:7] = q; d.qpos[2] = float(h(x, y)) + .3165; mujoco.mj_forward(m, d)
    c = LL.LowLevel(); mast = Mast(r, 0.0 if k.get('stowed') else UP); info = dict(take=name); kick = k.get("kick"); R = Recorder(r, G, info=info); t0 = time.time(); modes = []; lean = pitch = speed = 0.0; hit = None
    for i in range(int(k["T"] / DT)):
        t = i * DT; s = r.state()
        if kick and i == round(kick["t"] / DT):                  # the kick: the ball leaves the foot of somebody out of the picture
            b = m.body(kick["body"]).id; j = m.body_jntadr[b]; p, w = m.jnt_qposadr[j], m.jnt_dofadr[j]
            bx, by = d.qpos[0] + kick["off"][0], d.qpos[1] + kick["off"][1]; far = math.hypot(*kick["off"]) - .42; aim = np.array([d.qpos[0] + s["v"] * far / kick["v"], d.qpos[1]]); u = aim - [bx, by]; u /= np.linalg.norm(u)
            off = m.geom_pos[m.body_geomadr[b]].copy(); rad = float(m.geom_size[m.body_geomadr[b]][0]); rot = np.array([-u[1], u[0], 0]) * kick["v"] / rad; vel = np.r_[u * kick["v"], 0] - np.cross(rot, off)      # the body's origin is not the ball's centre
            d.qpos[p:p + 7] = *(np.array([bx, by, float(h(bx, by)) + rad + .001]) - off), 1, 0, 0, 0; d.qvel[w:w + 6] = *vel, *rot; mujoco.mj_forward(m, d)
            info["outside"] = f"{kick['body']} kicked at t = {t:.2f} s with {kick['v']} m/s from ({bx:.2f}, {by:.2f})"; mujoco.mj_forward(m, d)
            deep = min((float(x.dist) for x in d.contact[:d.ncon] if b in (m.geom_bodyid[x.geom1], m.geom_bodyid[x.geom2])), default=0.0)
            if deep < -.002: raise SystemExit(f"{name}: the ball starts {-1e3 * deep:.0f} mm inside something")
        if kick and t > kick["t"] and "left" not in k:               # the bounce itself lies between two steps: it shows in the ball's speed
            X = d.xmat[b].reshape(3, 3); v = d.qvel[w:w + 3] + np.cross(X @ d.qvel[w + 3:w + 6], X @ off); q = d.xpos[b] + X @ off; far = math.hypot(q[0] - d.qpos[0], q[1] - d.qpos[1])
            if hit is None and v[:2] @ u < .5 * speed and far < .6: hit, came = t, speed
            if hit is not None and t > hit + .15 and "left" not in k: k["left"] = 1; info["outside"] += f", hits the robot at t = {hit:.2f} s with {came:.1f} m/s, 0.15 s later it rolls away with {np.hypot(*v[:2]):.1f} m/s, {1e3 * k.get('ball', 0):.1f} mm deep at most"
            k["ball"] = max(k.get("ball", 0), -min((float(x.dist) for x in d.contact[:d.ncon] if b in (m.geom_bodyid[x.geom1], m.geom_bodyid[x.geom2])), default=0.0))
            speed = float(v[:2] @ u)
        r.apply(c.step(s, k["v"](t), 0.0, DT, h, request=k["request"](t) if "request" in k else None)); r.step()
        if kick and r.deepest > .0005 and "deep" not in k:
            x = min(d.contact[:d.ncon], key=lambda x: x.dist); k["deep"] = 1; print(f"  {name}: something sinks in at t = {t:.3f} s: {m.geom(x.geom1).name} / {m.geom(x.geom2).name} {1e3 * x.dist:.1f} mm at {np.round(x.pos, 2)}")
        mast.step(c.mode)
        if not modes or modes[-1][1] != c.mode: modes.append((round(t, 2), c.mode))
        for f in k.get("people", []):
            q = f(t); gap = math.hypot(q[0] - d.qpos[0], q[1] - d.qpos[1])
            if gap < .75: raise SystemExit(f"{name}: a person is {gap:.2f} m from the robot at t = {t:.1f} s: nobody here gives way")
        lean, pitch = max(lean, abs(s["lean"])) if t > 1 else 0, max(pitch, abs(s["pitch"])) if t > 1 else 0
        if i % 4 == 0: R.tick(mast=mast.z, people=[f(t) for f in k["people"]] if "people" in k else None, s=s)
    if kick and hit is None: raise SystemExit(f"{name}: the ball missed")
    p = d.xpos[m.body("base").id]; info.update(modes=modes); R.save(os.path.join(HERE, "..", "rec", name + ".json"))
    print(f"{name:7s} ends at ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}), {modes}, largest pitch {math.degrees(pitch):.1f}, lean {math.degrees(lean):.1f} deg, loose things sink {1e3 * r.deepest:.2f} mm at most, {info.get('outside', '')} ({time.time() - t0:.0f} s)", flush=True)


if __name__ == "__main__":
    for n in (sys.argv[1].split(",") if len(sys.argv) > 1 else TAKES): run(n, TAKES[n])
