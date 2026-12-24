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


class FilmLoads:
    """Simulated loads of this take, before sampling for the camera. No measurements on real parts.

    The mission log can cover a different interval and the stairs' compiled check is a different run.
    Keep the peaks without rounding. A short blow can pass the 15 Hz check in autonomy/play.py.
    """
    def __init__(self):
        self.fast = np.zeros((4, 3))       # both tips, then their inner wheels, in arm axes
        self.slow = np.zeros((2, 3))       # resultant in the arm plane, sideways, across in the plane
        self.edges = np.zeros(2)
        self.on = {}
        self.elapsed = 0.
        self.result = dict(peaks={}, over={}, events=[], samples=0)

    def _count(self, name, ratios):
        # bench/lowlevel.often: each arm or wheel separately, back below 80% between blows.
        old = self.on.get(name, np.bool_(False))
        on = self.on[name] = ratios > np.where(old, .8, 1.)
        counts = self.result["over"]
        started = on & ~old
        counts[name] = counts.get(name, 0) + int(np.count_nonzero(started))
        if started.any():
            for i in np.flatnonzero(started):
                part = ("wheelL", "wheelR") if name in ("wheel", "edge") else ("armF", "armR")
                self.result["events"].append(dict(kind=name, part=part[i], recording_s=round(self.elapsed, 6),
                                                  ratio=float(ratios[i])))

    def step(self, dt, forces, torque, edge, wheels):
        if not (math.isfinite(dt) and dt > 0 and np.isfinite(forces).all() and np.isfinite(torque).all()
                and np.isfinite(edge).all() and np.isfinite(wheels).all()):
            raise ValueError("invalid physics step for film loads")
        self.elapsed += dt
        self.result["samples"] += 1
        a = 1 - math.exp(-2 * math.pi * 100 * dt)
        self.fast += a * (forces - self.fast)
        self.edges += a * (edge - self.edges)
        x, y, z = forces[:2].T
        self.slow += (1 - math.exp(-2 * math.pi * 15 * dt)) * (np.stack([np.hypot(x, z), abs(y), z], 1) - self.slow)
        tip, side, across = np.abs(self.slow).T
        along, lateral, transverse = np.abs(self.fast[:2]).T
        hard = np.abs(torque) > 60.
        peaks = self.result["peaks"]
        for k, v in dict(front15=tip[0], rear15=tip[1], sideF15=side[0], sideR15=side[1], across15=max(across),
                         alongF100=along[0], alongR100=along[1], side100=max(lateral), edge100=max(self.edges),
                         hard100=transverse[hard].max(initial=0.), soft100=transverse[~hard].max(initial=0.)).items():
            peaks[k] = max(peaks.get(k, 0.), float(v))
        # bench/lowlevel.Log.blows, including simultaneous loads on the inner wheel.
        u, s, c = np.abs(self.fast[2:]).T
        inner = s / 250. + np.hypot(u, c) / 570.
        self._count("blow", np.maximum.reduce([lateral / 250., transverse / np.where(hard, 350., 480.), inner]))
        self._count("tip", tip / 383.)
        self._count("edge", self.edges / 600.)
        self._count("wheel", wheels / 1440.)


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
        # A long run can cross the same kerb twice. Keep its actual onsets
        # alongside the conservative whole-run envelopes used by verify.py.
        self.out["onsets"] = {}
        self._active_contacts = {}
        # how hard each main wheel is pressed onto whatever it stands on: {"wheelL": [time (s) and N of the largest load below 100 Hz, N of the largest at any physics step]}
        self.out["press"] = {"wheelL": [0.0, 0.0, 0.0], "wheelR": [0.0, 0.0, 0.0]}; self._load = np.zeros(2); self._at = self.t0; self._tyre = np.full(m.ngeom, -1)
        for i, (w, c) in enumerate((("wheelL", "capL"), ("wheelR", "capR"))):
            for n in (w, c):
                if (g := mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)) >= 0: self._tyre[g] = i
        import model
        angle = math.radians(model.S.STOW_DEG)
        self._arms = []
        for arm, sign in (("armF", 1), ("armR", -1)):
            u = sign * math.cos(angle), 0., math.sin(angle)
            self._arms.append((m.body(arm).id, np.column_stack((u, (0., 1., 0.), (-u[2], 0., u[0])))))
        self._tips = {m.geom(n).id: i for i, n in enumerate(("tipF", "tipR", "tipFi", "tipRi"))}
        self._forces = FilmLoads()
        self.out["forces"] = self._forces.result
        if hasattr(robot, "sample_contacts"):
            robot.sample_contacts = self._sample_contacts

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

    def _sample_contacts(self):
        """Copy values from one integration step. The solver may still reject this trial."""
        import mujoco
        m, e = self.r.m, self.r.d
        touches, load = [], np.zeros(6)
        if e.ncon:
            G = e.contact.geom
            for j in np.flatnonzero(self._mine[m.geom_bodyid[G]].any(1) & (e.contact.dist < 0)):
                x, y = G[j] if self._mine[m.geom_bodyid[G[j, 0]]] else G[j][::-1]
                mujoco.mj_contactForce(m, e, j, load)
                touches.append((x, y, -float(e.contact.dist[j]), float(load[0])))
        now, f = np.zeros(2), np.zeros(6)
        for j in np.flatnonzero((self._tyre[e.contact.geom] >= 0).any(1)) if e.ncon else ():
            x, y = e.contact.geom[j] if self._tyre[e.contact.geom[j, 0]] >= 0 else e.contact.geom[j][::-1]
            if not self._mine[m.geom_bodyid[y]]: mujoco.mj_contactForce(m, e, j, f); now[self._tyre[x]] += f[0]
        forces = np.zeros((4, 3))
        for j, (g1, g2) in enumerate(e.contact.geom):
            if g1 not in self._tips and g2 not in self._tips: continue
            mujoco.mj_contactForce(m, e, j, f)
            force = e.contact.frame[j].reshape(3, 3).T @ f[:3]
            if g1 in self._tips: forces[self._tips[g1]] -= force
            if g2 in self._tips: forces[self._tips[g2]] += force
        forces[:2] += forces[2:]
        for k, (b, axes) in enumerate(self._arms):
            forces[k::2] = forces[k::2] @ e.xmat[b].reshape(3, 3) @ axes
        return e.time, touches, now, forces, self.r.tau[2:4].copy(), self.r.edge_loads()

    def _accept_contacts(self, t, touches, now, forces, torque, edge):
        dt, self._at = t - self._at, t
        stamp = round(t - self.t0, 6)
        normal = {}
        for x, y, depth, force in touches:
            name = f"{self._name[x]} / {self._name[y]}"
            if not self._mine[self.r.m.geom_bodyid[y]]:
                normal[name] = normal.get(name, 0.) + max(0., force)
            scrape = x in self._hull and not self._mine[self.r.m.geom_bodyid[y]]
            for key in (("touch", "scrapes") if scrape else ("touch",)):
                q = self.out[key].setdefault(name, [stamp, stamp, 0.])
                q[1], q[2] = stamp, max(q[2], depth)
        self._onsets(stamp, dt, normal)
        self._load += (1 - np.exp(-2 * np.pi * 100 * dt)) * (now - self._load)
        for q, x, y in zip(self.out["press"].values(), self._load, now):
            if x > q[1]: q[:2] = stamp, float(x)
            q[2] = max(q[2], float(y))
        self._forces.step(dt, forces, torque, edge, self._load)

    def _onsets(self, stamp, dt, normal):
        """Only accepted substeps. Each row gives the start and last sample
        in seconds, peak normal force (N) and normal impulse (N s) over the
        first 40 ms. A second manifold point does not start a second event.
        """
        for name, force in normal.items():
            rows = self.out["onsets"].setdefault(name, [])
            if name not in self._active_contacts:
                rows.append([stamp, stamp, 0., 0.])
            row = rows[-1]
            row[1] = stamp
            width = min(dt, self._active_contacts.get(name, .040))
            if width > 1e-10:
                row[2] = max(force, row[2])
                row[3] += width * force
        self._active_contacts = {name: max(0., self._active_contacts.get(name, .040) - dt)
                                 for name in normal}

    def _walk(self):
        """Adds up the speeds of every body, at every call: call tick() after every physics step. Places and speeds are worked out anew for this very moment:
        what MuJoCo leaves in d.xpos belongs to the start of its last step, which is 2 ms or, in a bounce, 0.25 ms ago."""
        import mujoco
        m, e, d, i = self.r.m, self.r.d, self.now, self._id; d.qpos[:], d.qvel[:], d.time = e.qpos, e.qvel, e.time
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_comVel(m, d); w = d.cvel[i, :3]; v = d.cvel[i, 3:] + np.cross(w, d.xpos[i] - d.subtree_com[m.body_rootid[i]]); a = np.linalg.norm(w, axis=1)
        if self._v is not None:
            dt = d.time - self._v[2]; self._way[:, :3] += (v + self._v[0]) / 2 * dt; self._way[:, 3] += np.maximum(a, self._v[1]) * dt; self._way[:, 4] += np.linalg.norm(v - self._v[0], axis=1) / 2 * dt
        self._v = v, a, d.time
        if d.time - self._at > m.opt.timestep + 1e-8:
            self.out.pop("forces", None)  # missed a step, usable only as a draft
        if d.time > self._at:
            for sample in getattr(self.r, "refined_samples", ()) or (self._sample_contacts(),):
                self._accept_contacts(*sample)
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
