"""Recorder: samples a MuJoCo run at 60 Hz into the JSON that the film renderer (stage.js) plays.

    rec = Recorder(robot, geoms); each physics step: rec.tick(mast=..., say=..., people=[(x, y, z, heading, speed)], path=[[x, y, z]...],
          goal=(x, y, z), points=Nx3, grid=dict(x0, y0, d, z=2D array)); rec.save(path)

Movable things are recorded by body name: every body named by a geom with dyn=True (campus.geoms()) that exists in the model
goes to out["dyn"][body] = [x y z qw qx qy qz, ...]; one that never moves keeps a single pose. out["dyn_obj"][body] is the name
of its object in the Blender scene.
"""
import json
import math
import os

import numpy as np

DEEPEST = 0.5e-3                   # m, the film's limit for loose objects in anything
DENT = 0.3e-3                      # m, from here on a dent of a football is written down
BODIES = ("base", "wheelL", "wheelR", "armF", "armR", "tipF", "tipR", "tipFi", "tipRi")


def _mul(a, b):
    w, x, y, z = a; p, q, r, s = b
    return np.array([w * p - x * q - y * r - z * s, w * q + x * p + y * s - z * r, w * r - x * s + y * p + z * q, w * s + x * r - y * q + z * p])


def law():
    """Fingerprint of the tyre laws in sim/model.py. A recording keeps the one it was made with; the final film takes no recording of an older law."""
    import hashlib
    import json as js
    import model
    c = {k: np.asarray(v).tolist() if not isinstance(v, dict) else {a: np.asarray(b).tolist() for a, b in v.items()} for k, v in vars(model).items() if k.startswith(("FE_", "TYRE", "EDGE_", "SIDE_", "FLAT_", "TREAD", "LAW", "OVER", "LOAD_Y", "SHOULDER", "HARD_Y", "CAP", "MAST")) and k not in ("EDGE_LIMIT", "TREADS") and not callable(v)}
    return hashlib.sha1(js.dumps(c, sort_keys=True).encode()).hexdigest()[:12]


def controller(folder=None):
    """{file: checksum} of the controller that drives: every module loaded from a folder named control (mk3/control or a released copy); folder: all files of that one."""
    import glob
    import hashlib
    import sys
    f = glob.glob(os.path.join(folder, "*.py")) if folder else [m.__file__ for m in list(sys.modules.values()) if getattr(m, "__file__", None) and os.path.basename(os.path.dirname(os.path.abspath(m.__file__))) == "control"]
    return {os.path.basename(p): hashlib.sha1(open(p, "rb").read()).hexdigest()[:12] for p in sorted(f)}


def masses(m, z=None):
    """{body: mass (kg), three moments of inertia, place of the centre of mass (m)} of the robot in a MuJoCo model. z: height of the base's with the mast down (the mast moves it)."""
    import mujoco
    o = {}
    for b in BODIES:
        i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)
        if i >= 0: c = m.body_ipos[i].copy(); c[2] = z if b == "base" and z is not None else c[2]; o[b] = [round(float(x), 4) + 0.0 for x in (m.body_mass[i], *m.body_inertia[i], *c)]
    return o


class Recorder:
    def __init__(self, robot, geoms=(), hz=60, info=None):
        self.r, self.hz, self.geoms = robot, hz, list(geoms)
        j = robot.m.body_jntadr[robot.m.body("base").id]
        if robot.m.jnt_qposadr[j] or robot.m.jnt_dofadr[j]:
            raise ValueError("the robot must be the first body in qpos / qvel, or its state (and the controller) reads another object: build it with campus.robot()")
        self.next = robot.d.time
        self.t0 = robot.d.time
        m = robot.m
        home = robot.home if hasattr(robot, "home") else self._home()
        self.out = dict(hz=hz, home=home, info=info if info is not None else {}, law=law(), masses=masses(m, robot.mast0[0] if hasattr(robot, "mast0") else None), bodies={b: [] for b in BODIES if b in home}, t=[], mast=[], tau=[], v=[], w=[], pitch=[],
                        say=[], people=[], path=[], points=[], grid=[], goal=[])
        self.last = dict(say=None, path=None, points=None, grid=None, goal=None)
        import mujoco
        self.now = mujoco.MjData(m)
        # An omni-wheel is a ball on a ball joint in the model; the real one can only turn about its axle (and its rollers about theirs):
        # record the arm's attitude and the turn about the axle, the y axis of the arm
        self.omni = {b: dict(turn=0.0, q=None) for b in self.out["bodies"] if b.startswith("tip") and m.body_jntnum[m.body(b).id]
                     and m.jnt_type[m.body_jntadr[m.body(b).id]] == mujoco.mjtJoint.mjJNT_BALL}
        self.dyn = {}
        for g in self.geoms:
            if g.get("dyn") and g["body"] not in self.dyn:
                i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, g["body"])
                if i >= 0:
                    self.dyn[g["body"]] = i
        if self.dyn and not hasattr(robot, "deepest"):
            raise ValueError("loose objects can sink into the ground with this robot's step(): build it with campus.robot()")
        self.out["dyn"] = {b: [] for b in self.dyn}
        # what the speeds add up to since the start, for film/steps.py, which holds every step of the picture against it: the way of the recorded point (m, world axes),
        # the turn (rad), and how far the way is uncertain because the speed changed within a physics step (m)
        self.out["way"] = {b: [] for b in [*self.out["bodies"], *self.dyn]}; self._id = np.array([self.dyn.get(b) or m.body(b).id for b in self.out["way"]]); self._way = np.zeros((len(self._id), 5)); self._v = None
        # a football is pressed in where it hits, 2 mm for every m/s: for every physics step the plane it is flat on (time; point on the other thing; normal towards the ball; depth).
        # The picture flattens it there (film/blender_film.py), so that it does not reach into what it hits
        self.balls = {b: int(m.body_geomadr[i]) for b, i in self.dyn.items() if b.startswith("ball")}; self.out["dents"] = {}; self.out["fine"] = {}; self._was = {}
        # and it turns round within milliseconds: while it moves its state is kept at every physics step (time, pose, way), or the film would cut the corner 30 mm before the wall
        self.out["dyn_obj"] = {g["body"]: g.get("obj", g["body"]) for g in self.geoms if g.get("dyn")}
        # what must never touch anything: the body between the wheels, the mast. {"belly / kerb": [first time, last time (s), deepest (m)]}; empty: it never did
        self.out["scrapes"] = {}; self._mine = m.body_rootid == m.body("base").id; self._hull = [i for i in (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("belly", "core", "mast")) if i >= 0]
        # everything the robot touches, itself as well, at every physics step, not only at the moments that are kept: {"armF / kerb": [first time, last time (s), deepest (m)]}.
        # Tyres, pads and rollers give way, there it is how far; what is hard may not be deeper than what the film allows (film/filmspec.py, fit)
        self.out["touch"] = {}; self._name = [m.geom(i).name or m.body(m.geom_bodyid[i]).name or f"geom{i}" for i in range(m.ngeom)]
        # how hard each main wheel is pressed onto whatever it stands on: {"wheelL": [time (s) and N of the largest load below 100 Hz, N of the largest at any physics step]}
        self.out["press"] = {"wheelL": [0.0, 0.0, 0.0], "wheelR": [0.0, 0.0, 0.0]}; self._load = np.zeros(2); self._at = self.t0; self._tyre = np.full(m.ngeom, -1)
        for i, (w, c) in enumerate((("wheelL", "capL"), ("wheelR", "capR"))):
            for n in (w, c):
                if (g := mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)) >= 0: self._tyre[g] = i

    def _axle(self, b, i):
        d, o = self.now, self.omni[b]; arm = d.xquat[self.r.m.body_parentid[i]].copy(); q = _mul(arm * [1, -1, -1, -1], d.xquat[i])
        if o["q"] is not None:
            r = _mul(q, o["q"] * [1, -1, -1, -1]); r = r if r[0] >= 0 else -r; n = np.linalg.norm(r[1:])
            o["turn"] += r[2] / n * 2 * math.atan2(n, r[0]) if n > 1e-12 else 0.0
        o["q"] = q
        return _mul(arm, [math.cos(o["turn"] / 2), 0, math.sin(o["turn"] / 2), 0])

    def _home(self):
        import mujoco
        d = mujoco.MjData(self.r.m)
        d.qpos[:] = self.r.m.qpos0
        mujoco.mj_kinematics(self.r.m, d)
        o = d.xpos[self.r.m.body("base").id].copy()
        h = {}
        for b in BODIES:
            i = mujoco.mj_name2id(self.r.m, mujoco.mjtObj.mjOBJ_BODY, b)
            if i >= 0:
                h[b] = [round(float(c), 6) for c in d.xpos[i] - o]
        return h

    def _walk(self):
        """Adds up the speeds of every body, at every call: call tick() after every physics step. Places and speeds are worked out anew for this very moment:
        what MuJoCo leaves in d.xpos belongs to the start of its last step, which is 2 ms or, in a bounce, 0.25 ms ago."""
        import mujoco
        m, e, d, i = self.r.m, self.r.d, self.now, self._id; d.qpos[:], d.qvel[:], d.time = e.qpos, e.qvel, e.time
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_comVel(m, d); w = d.cvel[i, :3]; v = d.cvel[i, 3:] + np.cross(w, d.xpos[i] - d.subtree_com[m.body_rootid[i]]); a = np.linalg.norm(w, axis=1)
        if self._v is not None:
            dt = d.time - self._v[2]; self._way[:, :3] += (v + self._v[0]) / 2 * dt; self._way[:, 3] += np.maximum(a, self._v[1]) * dt; self._way[:, 4] += np.linalg.norm(v - self._v[0], axis=1) / 2 * dt
        self._v = v, a, d.time
        if e.ncon:
            G = e.contact.geom; hull = np.isin(G, self._hull)
            for j in np.flatnonzero(hull.any(1) & (e.contact.dist < 0)):
                x, y = G[j][::-1] if hull[j, 1] else G[j]
                if self._mine[m.geom_bodyid[y]]: continue
                k = f"{m.geom(x).name} / {m.geom(y).name}"; q = self.out["scrapes"].setdefault(k, [round(d.time - self.t0, 3), 0.0, 0.0]); q[1] = round(d.time - self.t0, 3); q[2] = round(max(q[2], -float(e.contact.dist[j])), 5)
            for j in np.flatnonzero(self._mine[m.geom_bodyid[G]].any(1) & (e.contact.dist < 0)):
                x, y = G[j] if self._mine[m.geom_bodyid[G[j, 0]]] else G[j][::-1]; now = round(d.time - self.t0, 3)
                q = self.out["touch"].setdefault(f"{self._name[x]} / {self._name[y]}", [now, now, 0.0]); q[1] = now; q[2] = round(max(q[2], -float(e.contact.dist[j])), 5)
        now, f = np.zeros(2), np.zeros(6)
        for j in np.flatnonzero((self._tyre[e.contact.geom] >= 0).any(1)) if e.ncon else ():
            x, y = e.contact.geom[j] if self._tyre[e.contact.geom[j, 0]] >= 0 else e.contact.geom[j][::-1]
            if not self._mine[m.geom_bodyid[y]]: mujoco.mj_contactForce(m, e, j, f); now[self._tyre[x]] += f[0]
        self._load += (1 - np.exp(-2 * np.pi * 100 * max(d.time - self._at, 0.0))) * (now - self._load); self._at = d.time
        for q, x, y in zip(self.out["press"].values(), self._load, now):
            if x > q[1]: q[:2] = round(d.time - self.t0, 3), round(float(x))
            q[2] = max(q[2], round(float(y)))
        going = {}
        for b, g in self.balls.items():
            j = list(self.out["way"]).index(b); k = i[j]; now = [round(d.time - self.t0, 4), *[round(float(x), 5) for x in (*d.xpos[k], *d.xquat[k], *self._way[j])]]
            if np.linalg.norm(v[j]) > .05:
                going[b] = g; F = self.out["fine"].setdefault(b, [])
                if b in self._was and (not F or F[-1][0] < self._was[b][0]): F.append(self._was[b])      # as it lay just before
                F.append(now)
            elif self.out["fine"].get(b) and self.out["fine"][b][-1][0] == self._was[b][0]: self.out["fine"][b].append(now)      # as it came to rest
            self._was[b] = now
        if going:
            mujoco.mj_collision(m, d); G = d.contact.geom
            for b, g in going.items():
                for j in np.flatnonzero((G == g).any(1) & (d.contact.dist < -DENT)) if d.ncon else ():
                    n = d.contact.frame[j][:3] * (1 if G[j, 1] == g else -1); h = -float(d.contact.dist[j]); p = d.contact.pos[j] + n * h / 2; self.out["dents"].setdefault(b, []).append([round(d.time - self.t0, 4), *[round(float(x), 5) for x in (*p, *n, h)]])

    def tick(self, mast=0.0, say=None, people=None, path=None, goal=None, points=None, grid=None, s=None):
        self._walk(); d = self.now
        if d.time + 1e-9 < self.next:
            return
        self.next += 1.0 / self.hz
        o, k = self.out, len(self.out["t"])
        o["t"].append(round(d.time - self.t0, 4))
        for b, L in o["bodies"].items():
            i = self.r.m.body(b).id
            L += [round(float(x), 5) for x in d.xpos[i]] + [round(float(x), 6) for x in (self._axle(b, i) if b in self.omni else d.xquat[i])]
        for b, i in self.dyn.items():
            o["dyn"][b] += [round(float(x), 4) for x in d.xpos[i]] + [round(float(x), 5) for x in d.xquat[i]]
        for (b, L), w in zip(o["way"].items(), self._way): L += [round(float(x), 5) + 0.0 for x in w]
        s = s or self.r.state()
        o["mast"].append(round(float(mast), 4))
        o["tau"].append([round(float(x), 1) for x in self.r.tau])
        o["v"].append(round(s["v"], 3))
        o["w"].append(round(float(s.get("w", s.get("yaw_rate", 0.0))), 3))
        o["pitch"].append(round(math.degrees(s["pitch"]), 2))
        o["people"].append([[round(float(x), 3) for x in p] for p in people] if people is not None else [])
        for key, val in dict(say=say, path=path, goal=goal, points=points, grid=grid).items():      # sparse: only when it changes
            if val is None or (key in ("say", "goal") and val == self.last[key]):
                continue
            self.last[key] = val
            if key in ("path", "points"):
                val = np.round(np.asarray(val, float), 3).tolist()
            elif key == "grid":
                val = dict(x0=round(float(val["x0"]), 3), y0=round(float(val["y0"]), 3), d=val["d"], n=list(np.shape(val["z"])),
                           z=[None if not np.isfinite(z) else round(float(z), 3) for z in np.ravel(val["z"])])
            o[key].append([k, val])

    def save(self, path):
        if self.dyn:
            if self.r.deepest > DEEPEST:
                raise ValueError(f"a loose object was {1e3 * self.r.deepest:.2f} mm deep in something: this run must not be filmed")
            self.out["info"]["deepest_mm"] = round(1e3 * self.r.deepest, 3)
        out = dict(self.out, control=controller(), geoms=self.geoms, dyn={})
        for b, L in self.out["dyn"].items():
            a = np.reshape(L, (-1, 7)) if L else np.zeros((0, 7))
            still = len(a) and np.abs(a - a[0]).max() < 4e-4
            out["dyn"][b] = L[:7] if still else L
            if still: out["way"] = {k: v for k, v in out["way"].items() if k != b}
        json.dump(out, open(path, "w"), separators=(",", ":"))
        return len(self.out["t"])
