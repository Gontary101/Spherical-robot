"""
The simulated robot in a benchmark world: MuJoCo physics at 500 Hz under the low-level controller, simulated sensors, contact
bookkeeping. KinSim is the kinematic surrogate (same worlds, sensors and contacts; velocities tracked with lag and
friction-limited accelerations): for tuning only, never for reported results.

What the autonomy may know leaves through sense(): LiDAR and depth points, a drifting pose estimate, speed, battery, low-level
state. Ground truth stays in here.
"""
import math
import os

import mujoco
import numpy as np

import paths  # noqa: F401
import climb
import model as M
import spec as S
import wbc as W
from lowlevel import LowLevel
from perception import Ground, holding

DT = 0.002
LIDAR_Z = (S.LIDAR_Z0 + S.MAST_TRAVEL) * 1e-3                             # with the mast up
# origin of the depth image (left imager) and tilt as built in cad/body.py; the rear camera is the same, turned half a turn about z
CAM_X, CAM_Y, CAM_Z = 0.2629, 0.0, -0.0414
CAM_TILT = math.radians(20)                                               # deg down
CAM_NEAR = 0.28                                                           # m, its shortest range
CAM_FINAL = True                                                          # (bench.py writes no score with a provisional camera)
BATTERY_WH = 48.0 * 17.5
MAST = ('<geom name="mast" type="capsule" fromto="0 0 0.24 0 0 0.375" size="0.033" group="3" friction="0.3" mass="0" rgba=".2 .2 .2 1"/>')


class Glass:
    """What is wrong with a stereo depth image:
    - noise growing with the square of the depth: 7 mm at 1 m, 28 mm at 2 m, 63 mm at 3 m (1 sigma). Half of its variance is shared by
      patches of 4 x 4 rays (the matching window), so averaging neighbours does not remove it. A scale error of 0.5 % per camera.
    - 10 - 30 % of the pixels missing at random (one value per mission), and up to three round patches per image (5 - 20 % of its width)
    - places on the ground too dark or too shiny to match, fixed in the world: 8 % of the area, 0.2 - 0.6 m in size
    - at edges (depth jumps by more than 6 %) 60 % missing, 15 % somewhere between front and back
    - in a quarter of the missions a low sun: a camera looking within 35 deg of it loses another 60 %.
    The LiDAR's own: 2 cm noise, 2 % missing."""
    K = 0.007

    def __init__(self, seed, w, h):
        r = self.r = np.random.default_rng([seed, 435])
        self.w, self.h = w, h
        self.scale, self.gone = 1 + r.normal(0, 0.005, 2), r.uniform(0.10, 0.30)
        self.sun = r.uniform(-math.pi, math.pi) if r.random() < 0.25 else None
        a = r.uniform(0, 2 * math.pi, 24)                          # smooth random field: waves of 0.8 - 2 m in all directions
        self.k = np.c_[np.cos(a), np.sin(a)] * (2 * math.pi / r.uniform(0.8, 2.0, 24))[:, None]
        self.f = r.uniform(0, 2 * math.pi, 24)
        self.dark = np.quantile(self._field(r.uniform(-30, 30, (4000, 2))), 0.92)

    def _field(self, q):
        return np.cos(q @ self.k.T + self.f).sum(1)

    def __call__(self, front, z, D, s):
        """z: true depths (h x w, flat; 9 = nothing), D: rays in the world per metre of depth. Returns measured depths, mask of the valid ones."""
        r, n, Z = self.r, len(z), z.reshape(self.h, self.w)
        ok = (z > CAM_NEAR) & (z < 3.0) & (r.random(n) > self.gone)
        # nearest and farthest neighbour, for the edges
        P = np.pad(Z, 1, mode="edge")
        N = np.stack([P[1:-1, :-2], P[1:-1, 2:], P[:-2, 1:-1], P[2:, 1:-1]])
        far = N.max(0).ravel()
        a, b = [np.abs(2 / Z - 1 / N[q] - 1 / N[q + 1]) * Z > 0.06 for q in (0, 2)]          # inverse depth: a plane has none, however obliquely it is seen
        e, q = (a | b).ravel(), r.random(n)
        ok &= ~(e & (q < 0.60))
        mix = e & (q > 0.85) & (far < 3.0)
        z = np.where(mix, z + (far - z) * r.random(n), z)
        i, j = np.divmod(np.arange(n), self.w)
        for _ in range(r.integers(0, 4)):
            ok &= np.hypot(i - r.uniform(0, self.h), j - r.uniform(0, self.w)) > self.w * r.uniform(0.05, 0.20)
        o = s["pos"][:2] + D[:, :2] * z[:, None]
        ok &= self._field(o) < self.dark
        if self.sun is not None:
            y = s["yaw"] + (0 if front else math.pi)
            if abs(math.remainder(y - self.sun, 2 * math.pi)) < math.radians(35):
                ok &= r.random(n) > 0.60
        m = r.normal(0, 1, (self.h // 4 + 1, self.w // 4 + 1))[i // 4, j // 4]
        return z * self.scale[0 if front else 1] + self.K * z * z * math.sqrt(0.5) * (m + r.normal(0, 1, n)), ok


CAM_OFF = float(os.environ.get("CAM_OFF", 0.3))                      # deg per axis: assumed, like the LiDAR's before slam/lio.py finds it; nobody estimates this one
MOUNT = [float(q) for q in os.environ.get("MOUNT", "0.354,0.08").split(",")]      # tilt of the LiDAR, deg per axis: before and after slam/lio.py has found it
AMP, HURST = 0.254e-3, 0.88                 # height error that belongs to the place: waves of 12 to 1200 m, amplitude AMP * length^HURST (m)


class Odometry:
    """Pose estimate in the odometry frame. "lio": LiDAR-inertial odometry with the error measured on mk3/slam's own filter
    (README there, test drives 101 to 104, the worse end): a share of the way fixed to the body (it cancels on a round), a heading that
    wanders for good and bends the way after it, and a fast error that does not grow. Height and tilt as measured on version 2 of the filter (SLAM agent, 23 Dec, 9
    drives in full physics): the height is off by a random walk with the way (13 mm median after 20 m) and by an error that belongs to the place (14, 34, 84 mm rms between
    places 10, 30, 100 m apart); the LiDAR is tilted against the body, fixed (0.5 deg; 0.08 per axis once the filter has found its mounting: 6 s after half a turn on the
    spot, or 60 s) and by the play of its mast (0.17 deg per axis, to the side it is pushed to by more than 0.3 m/s^2: assumed, not measured). Creeping or standing it also slides (SLIDE): straight on,
    with a slow swing on top, which together give the largest slips measured within 2, 5 and 10 s. "wheel": LiDAR odometry lost, encoders and a biased gyro; whoever builds the map registers the
    scans against it and hands the correction back (correct())."""

    def __init__(self, mode, rng, x, y, z, yaw):
        self.mode, self.r = mode, rng
        self.bias = rng.choice([-1, 1], 2) * [0.0015, 0.006]       # ahead, sideways; per metre driven
        self.zb = rng.normal(0, 0.003)
        self.fast = np.zeros((2, 4))
        self.scale, self.gyro = 1 + rng.normal(0, 0.02), 0.01 + rng.normal(0, 0.01)
        self.e = np.zeros(4)                                       # x, y, z, yaw error (lio)
        self.jit = np.zeros(4)
        self.p = np.array([x, y, z, yaw], float)                   # dead reckoning (wheel)
        self.c = np.zeros(3)                                       # correction: rotation about the origin, then shift
        self.mount, self.found = [rng.normal(0, math.radians(q), 2) for q in MOUNT]
        self.play, self.push, self.turned, self.settled, self.age, self.was = rng.choice([-1.0, 1.0], 2), np.zeros(2), 0.0, 0.0, 0.0, (yaw, 0.0)
        a, lam = rng.uniform(0, 2 * math.pi, 12), np.geomspace(12, 1200, 12)
        self.waves = 2 * math.pi / lam * np.array([np.cos(a), np.sin(a)]), rng.uniform(0, 2 * math.pi, 12), AMP * lam ** HURST
        self.walk, self.high = 0.0, self._place(x, y)
        self.loose, self.slid, self.way = 2, rng.uniform(0, 60), None                      # what holds it (perception.holding); s of sliding; fixed direction (odometry frame)
        self.last = np.array([x, y])
        self.truth = np.array([x, y, z, yaw], float)

    def _place(self, x, y):
        (kx, ky), f, a = self.waves
        return float((a * np.cos(kx * x + ky * y + f)).sum())

    @property
    def tilt(self):
        """Of the LiDAR against the body, about its x and y (rad)."""
        return (self.found if self.settled > 6.0 or self.age > 60.0 else self.mount) + math.radians(0.17) * self.play

    def _mast(self, s, dt):
        w = (yaw := s["yaw"]) - self.was[0]
        w = (w + math.pi) % (2 * math.pi) - math.pi
        a = np.array([-s["v"] * w / dt, (s["v"] - self.was[1]) / dt])                       # about x: pushed sideways; about y: lengthwise
        self.push += min(dt / 0.1, 1.0) * (a - self.push)
        self.play = np.where(np.abs(self.push) > 0.3, np.sign(self.push), self.play)
        self.turned += abs(w) if abs(s["v"]) < 0.1 else 0.0
        self.settled += dt if self.turned > 0.95 * math.pi else 0.0
        self.age, self.was = self.age + dt, (yaw, s["v"])

    SLIDE = np.array([[0.0035, 0.005], [0.0072, 0.0124], [0.016, 0.0196]])                  # m/s and m of swing in 10 s: between walls, beside one, in the open

    FAST = 1.41 * np.array([0.012, 0.012, 0.008, math.radians(0.045)])                       # (1.41: the second smoothing takes that much)

    def step(self, s, dt):
        pos, yaw = s["pos"], s["yaw"]
        d = pos[:2] - self.last
        ds = float(np.linalg.norm(d))
        self.last = pos[:2].copy()
        self.truth[:] = pos[0], pos[1], pos[2], yaw
        r = self.r
        self._mast(s, dt)
        if self.mode == "lio":
            c, s_ = math.cos(yaw), math.sin(yaw)
            ahead = c * d[0] + s_ * d[1]
            q = d + ahead * (self.bias[0] * np.array([c, s_]) + self.bias[1] * np.array([-s_, c]))
            c, s_ = math.cos(self.e[3]), math.sin(self.e[3])
            self.e[:2] += np.array([c * q[0] - s_ * q[1], s_ * q[0] + c * q[1]]) - d
            self.walk += math.sqrt(ds) * r.normal(0, 0.0045)
            self.e[2] = self.walk + self._place(*pos[:2]) - self.high
            self.e[3] += math.sqrt(ds) * r.normal(0, math.radians(0.032))
            g = 0.35 if ds < 0.03 * dt else min(max((0.8 - ds / dt) / 0.4, 0.0), 1.0)        # standing a third of it, driving: in the errors above
            if g > 0.0:
                k = int(self.slid / 15.0)                           # another direction every 15 s
                self.slid += g * dt
                u = 2.4 * k * k + self.zb * 1e4 if self.way is None else self.way
                v, a = self.SLIDE[self.loose]
                self.e[:2] += g * dt * (v + a * 0.628 * math.cos(0.628 * self.slid)) * np.array([math.cos(u), math.sin(u)])
        else:
            v = 0.5 * (s["wl"] + s["wr"] + 2 * s["pitch_rate"]) * W.R * self.scale
            self.p[3] += (s["w"] + self.gyro + r.normal(0, 0.02)) * dt
            self.p[0] += v * dt * math.cos(self.p[3]) * math.cos(s["pitch"])
            self.p[1] += v * dt * math.sin(self.p[3]) * math.cos(s["pitch"])
            self.p[2] = pos[2] + self.e[2]
            self.e[2] += ds * self.zb

    def scan_noise(self):
        if self.mode != "lio":
            self.jit = self.r.normal(0, [0.004, 0.004, 0.003, math.radians(0.05)])
            return
        a = math.exp(-0.1 / 0.6)                                   # twice smoothed: 12 mm in all, only 2 mm from scan to scan
        f = self.fast
        f[0] = a * f[0] + math.sqrt(1 - a * a) * self.r.normal(size=4)
        f[1] = a * f[1] + (1 - a) * f[0]
        self.jit = f[1] * self.FAST + np.r_[0, 0, 0, self.r.normal(0, math.radians(0.025))]

    def correct(self, dx, dy, dyaw, about):
        """What scan matching found: rotate the estimate by dyaw about a point, then shift it."""
        p = self.truth + self.e if self.mode == "lio" else self.p
        c, s = math.cos(dyaw), math.sin(dyaw)
        rx, ry = p[0] - about[0], p[1] - about[1]
        d = np.array([about[0] + c * rx - s * ry + dx - p[0], about[1] + s * rx + c * ry + dy - p[1], 0.0, dyaw])
        if self.mode == "lio":
            self.e += d
        else:
            self.p += d

    def pose(self):
        """x, y, z, yaw estimate now."""
        if self.mode == "lio":
            return self.truth + self.e + self.jit
        return self.p + self.jit * [1, 1, 1, 0]


class Sim:
    N_LIDAR, CAM_W, CAM_H = 6000, 48, 72
    physics = True

    def __init__(self, world, seed=0, trace=False):
        self.w = w = world
        self.seed = seed
        self.rng = np.random.default_rng(world.seed * 7 + seed + 17)
        self.cam_off = np.radians(CAM_OFF) * np.random.default_rng([world.seed, seed, 5]).normal(0, 1, (2, 2))       # mounting of the depth cameras: front, rear; about x, y
        x, y = w.start
        if hasattr(w, "model"):
            r = w.model(M, MAST)
        else:
            xml, assets = w.xml()
            r = M.Robot(M.build_xml(xml, assets, mu=w.mu, payload=w.payload, floor=False, visual=MAST))
        self.r = r
        m, d = r.m, r.d
        if w.hdata is not None:
            m.hfield_data[:] = w.hdata.ravel()
        q = W.q_for_height(-S.R * 1e-3 + W.TR + 0.004)
        for n in ("armF", "armR"):
            d.qpos[r.jq[n]] = q
        # rest on the highest point under the tyres
        c, s_ = math.cos(w.yaw), math.sin(w.yaw)
        ux, uy = [g.ravel() for g in np.meshgrid(np.linspace(-0.2, 0.2, 9), np.linspace(-0.12, 0.12, 5))]
        z = float(w.ground(x + c * ux - s_ * uy, y + s_ * ux + c * uy).max()) + S.R * 1e-3 + 0.004
        d.qpos[:3] = w.Rs @ [x, y, z]
        q0, q1 = np.zeros(4), np.array([math.cos(w.yaw / 2), 0, 0, math.sin(w.yaw / 2)])
        mujoco.mju_mat2Quat(q0, w.Rs.ravel())
        mujoco.mju_mulQuat(d.qpos[3:7], q0, q1)
        mujoco.mj_forward(m, d)
        gid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)  # noqa: E731
        # at rest: both tyres on the ground (the body leans with them), then both feet. A tyre left hanging would throw the robot over at t = 0
        def gap(names, rad=None):
            p = np.array([w.Rs.T @ d.geom_xpos[gid(k)] for k in names])
            g = p[:, 2] - (rad or np.array([m.geom_size[gid(k)][0] for k in names])) - w.ground(p[:, 0], p[:, 1])
            # the ground under the middle is not all: a slab beside it can reach into the tyre or the foot, and starting inside it throws the robot over
            for i, k in enumerate(names):
                if getattr(w, "hmap", None) is not None and rad:                     # uneven soil: under the whole tyre (6 cm wide, round along the way)
                    q = d.geom_xmat[gid(k)].reshape(3, 3)[:, 2] @ w.Rs
                    a = math.atan2(q[1], q[0])                      # its axis
                    u, v = np.meshgrid(np.linspace(-0.12, 0.12, 13), np.linspace(-0.03, 0.03, 5))
                    g[i] = min(g[i], float((p[i, 2] - np.sqrt(rad ** 2 - u ** 2) - w.ground(p[i, 0] - u * math.sin(a) + v * math.cos(a), p[i, 1] + u * math.cos(a) + v * math.sin(a))).min()))
                for b in boxes:
                    g[i] = min(g[i], mujoco.mj_geomDistance(m, d, gid(k), b, 0.1, None))
            return g
        top = lambda b: float((w.Rs.T @ d.geom_xpos[b])[2] + np.abs(w.Rs.T @ d.geom_xmat[b].reshape(3, 3))[2] @ m.geom_size[b])  # noqa: E731
        boxes = [b for b in range(m.ngeom) if m.geom_type[b] == mujoco.mjtGeom.mjGEOM_BOX and m.geom_bodyid[b] == 0 and m.geom_contype[b] | m.geom_conaffinity[b]
                 and np.linalg.norm(d.geom_xpos[b] - d.qpos[:3]) < m.geom_rbound[b] + 0.8 and top(b) < z - S.R * 1e-3 + 0.05]       # (what one can stand on, not a wall)
        roll = np.zeros(4)
        for _ in range(20):
            a = gap(("wheelL", "wheelR"), S.R * 1e-3)
            width = np.linalg.norm(d.geom_xpos[gid("wheelL")] - d.geom_xpos[gid("wheelR")])
            r_ = math.atan2(a[1] - a[0], width) / 2
            mujoco.mju_mulQuat(roll, d.qpos[3:7].copy(), np.array([math.cos(r_), math.sin(r_), 0, 0]))
            d.qpos[3:7] = roll
            mujoco.mj_forward(m, d)
            d.qpos[:3] -= w.Rs[:, 2] * (gap(("wheelL", "wheelR"), S.R * 1e-3).min() - 0.001)
            mujoco.mj_forward(m, d)
        for n, tips in (("armF", ("tipF", "tipFi")), ("armR", ("tipR", "tipRi"))):      # lowered from above until the first foot touches
            def at(h):
                d.qpos[r.jq[n]] = W.q_for_height(h - z + W.TR)
                mujoco.mj_forward(m, d)
                return gap(tips).min()
            z = float(d.geom_xpos[gid("wheelL")] @ w.Rs[:, 2] + d.geom_xpos[gid("wheelR")] @ w.Rs[:, 2]) / 2
            hs = z - S.R * 1e-3 + np.arange(0.08, -0.08, -0.002)
            h = next((b for b in hs if at(b) < 0.003), hs[-1])
            at(h + max(0.0, 0.001 - at(h)))
        for _ in range(4):                                         # what is left of it on uneven soil, a few mm: let it down from above
            deep = min((c.dist for c in d.contact[:d.ncon]), default=0.0)
            if -0.010 < deep < -0.001:
                d.qpos[:3] -= w.Rs[:, 2] * (deep - 0.0005)
                mujoco.mj_forward(m, d)
        if deep < -0.004:
            raise ValueError(f"the robot would start {-1e3 * deep:.0f} mm inside something: not a possible start")
        self.kind = np.zeros(m.ngeom + 1, np.int8)                 # 1 static obstacle, 2 person, 3 robot, 0 ground
        for o in w.statics:
            self.kind[gid(o["name"])] = 1
        for n in w.ped_names:
            self.kind[gid(n)] = 2
        rb = set(r.bid.values()) | {b for b in range(m.nbody) if m.body(b).name == "payload"}
        for g in range(m.ngeom):
            if m.geom_bodyid[g] in rb:
                self.kind[g] = 3
        self.quat_w = q0
        self.ll = LowLevel(r.mass)
        self.ll.reset()
        self.t, self.k = 0.0, 0
        self.s = r.state()
        self.glass = Glass(w.seed * 7 + self.seed, self.CAM_W, self.CAM_H)
        self.odo = Odometry(w.faults["odom"], np.random.default_rng(w.seed + 31), *self.s["pos"], self.s["yaw"])
        self.loc_err = np.zeros(3)                                 # localisation in the prior map: OU, 3 cm / 0.3 deg (as Mk2)
        self.hits = []
        self.pen = np.zeros(3)                                     # deepest penetration of tyres (beyond their compression), tips, body; m
        self.leans, self.t_lean, self.leaning = 0, 0.0, False      # over 25 deg: how often, and seconds until it drives upright again
        self.path_len, self.vmax, self.max_tilt = 0.0, 0.0, 0.0
        self.ramp = dict(over5=0.0, askew=0.0, turned=0.0, stood=0.0, steepest=0.0)     # judge_ramp()
        self.shoulder = self.since = 0.0                           # m, see _scrape()
        self.tnoise = np.ones(4)
        self.height = None
        self.soc = 1.0
        self.seq = self.rng.random(3)
        self.trace = [] if trace else None
        self.fallen, self.falls = False, 0
        self._peds(0.0)

    # ---------------------------------------------------------------- stepping
    def plane_xy(self):
        return self.w.to_plane(self.s["pos"])[:2]

    def _peds(self, dt):
        w = self.w
        if w.peds is None:
            return
        w.peds.body = self.s["yaw"], self.ll.mode != "ball"         # what somebody who looks sees of the robot (play.Actors)
        mp = w.peds.step(dt, self.plane_xy()) if dt > 0 else np.array([[o["p"][0], o["p"][1], o["z"]] for o in w.peds.dyn])
        self.r.d.mocap_pos[:len(mp)] = mp @ w.Rs.T
        self.r.d.mocap_quat[:len(mp)] = self.quat_w

    def judge_ramp(self, people=None):
        """How the slope rules are kept, by the true ground (called once per tick): seconds on more than 5 deg (mean over 0.9 m), of these more than
        25 deg off the fall line (20 allowed, 5 for the map), degrees turned there beyond what steering takes, seconds standing there with somebody within 3 m."""
        dt, self.t_ramp = self.t - getattr(self, "t_ramp", 0.0), self.t
        q, c, s = self.plane_xy(), math.cos(self.s["yaw"]), math.sin(self.s["yaw"])
        a, b = np.meshgrid(np.linspace(-0.45, 0.45, 7), np.linspace(-0.45, 0.45, 7))
        x, y = q[0] + a * c - b * s, q[1] + a * s + b * c
        z = self.w.to_world(np.c_[x.ravel(), y.ravel(), np.ravel(self.w.ground(x, y))])[:, 2]
        k = z < np.median(z) + 0.25                                 # the ground, not what stands beside it
        A = np.c_[a.ravel(), b.ravel(), np.ones(a.size)][k]
        f = np.linalg.lstsq(A, z[k], rcond=None)[0]
        g, R = math.degrees(math.atan(math.hypot(f[0], f[1]))), self.ramp
        if k.sum() < 25 or np.abs(A @ f - z[k]).max() > 0.05 or g < 5.5:       # an edge is not a slope; 0.5 for the grid of the true ground
            return
        R["over5"] += dt
        R["steepest"] = max(R["steepest"], g)
        R["askew"] += dt * (abs(f[1]) > math.sin(math.radians(25)) * math.hypot(f[0], f[1]))
        R["turned"] += math.degrees(max(abs(self.s["w"]) - 0.35, 0.0) * dt)
        if people is None and self.w.peds is not None:
            people = np.array([o["p"][:2] for o in self.w.peds.dyn])
        if abs(self.s["v"]) < 0.1 and people is not None and len(people) and np.linalg.norm(np.asarray(people)[:, :2] - q, axis=1).min() < 3.0:
            R["stood"] += dt

    def est_state(self):
        """Robot.state() as the robot knows it: pose from the estimator."""
        p = self.odo.pose()
        return dict(self.s, pos=p[:3], yaw=p[3])

    @property
    def mast(self):
        """Travel of the mast now (m); its shape and its mass go with it (sim/model.py). Models older than that: up while on its feet."""
        return getattr(self.r, "mast", S.MAST_TRAVEL * 1e-3 * (self.ll.mode in ("drive", "climb")))

    free, arms_free, around, rooms, climb_to, t_let = (0.0, 0.0), False, 0.0, (0.0,) * 16, 0.030, -9.0

    def let(self, au, cmd):
        """What the low level knows and may do by itself (stack.Autonomy.cmd): with every new command."""
        self.height, self.free, self.arms_free, self.around, self.t_let = Ground(au.terrain), cmd["free"], cmd["arms_free"], cmd["around"], self.t
        self.rooms, self.climb_to = cmd["rooms"], cmd["climb_to"]

    def advance(self, v, w, T, hold=False, request=None):
        """Run T seconds under a constant command. Returns True when the episode ended (contact or fall)."""
        r, wd = self.r, self.w
        self.ll.free, self.ll.arms_free, self.ll.around = self.free, self.arms_free, self.around if self.t - self.t_let < 0.3 else 0.0
        self.ll.rooms, self.ll.climb_to = (self.rooms, self.climb_to) if self.t - self.t_let < 0.3 else ((0.0,) * 16, 0.030)
        for i in range(int(round(T / DT))):
            if self.k % 10 == 0:
                self._peds(0.02)
                if wd.disturb is not None:
                    r.d.xfrc_applied[r.bid["base"]] = wd.disturb.step()
                if wd.tau_noise:
                    self.tnoise = 1 + wd.tau_noise * self.rng.normal(size=4)
            s = self.s
            tau = self.ll.step(self.est_state(), v, w, DT, self.height, hold=hold, request=request if i == 0 else None)
            lim = S.RS04["T_peak"] * wd.strength
            r.apply(np.clip(tau, -lim, lim) * self.tnoise, *([self.ll.mast] if hasattr(r, "mast") else []))
            r.step()
            self._after(s)
            if self.k % 5 == 0 and self._contacts():
                return True
        return False

    def _after(self, s0):
        self.k += 1
        self.t = self.k * DT
        self.s = s = self.r.state()
        ds = float(math.hypot(*(s["pos"][:2] - s0["pos"][:2])))
        self.path_len += ds
        self.since += ds
        if self.since > 0.02:
            if self.w.steps:
                self._scrape(self.since)
            self.since = 0.0
        self.vmax = max(self.vmax, abs(s["v"]))
        self.max_tilt = max(self.max_tilt, abs(s["lean"]))
        self.odo.step(s, DT)
        a = DT / 5.0
        self.loc_err += -a * self.loc_err + math.sqrt(2 * a) * self.rng.normal(0, [0.03, 0.03, math.radians(0.3)])
        self.soc = 1.0 - (self.r.energy / 3600.0 + 25.0 * self.t / 3600.0) / BATTERY_WH    # 25 W for computer and sensors
        f = abs(s["lean"]) > 0.6 or abs(s["swing"]) > 1.25         # the low level calls that fallen too
        self.falls += f and not self.fallen
        self.fallen = f
        if not self.leaning and abs(s["lean"]) > math.radians(25):
            self.leaning, self.leans = True, self.leans + 1
        elif self.leaning and abs(s["lean"]) < math.radians(10) and self.ll.mode in ("drive", "climb"):
            self.leaning = False
        self.t_lean += DT * self.leaning
        if self.physics:
            self.pen = np.maximum(self.pen, self.r.depth())

    # tyre shoulders: a kerb edge there, nearly along the way, wears the printed shell out (its crown and crossings are no matter)
    SHOULDER = np.r_[np.arange(0.062, 0.1301, 0.008), -np.arange(0.062, 0.1301, 0.008)]

    def _scrape(self, ds):
        """Adds ds metres to self.shoulder if a wheel's shoulder rolls along an edge of more than 20 mm at less than 30 deg to it."""
        p, c, s = self.w.to_plane(self.s["pos"]), math.cos(self.s["yaw"]), math.sin(self.s["yaw"])
        x, y = np.array([-0.05, 0.0, 0.05])[:, None], self.SHOULDER[None, :]
        h = self.w.ground(p[0] + c * x - s * y, p[1] + s * x + c * y)
        for k in (slice(0, 9), slice(9, 18)):
            d = np.abs(np.diff(h[:, k], axis=1))
            if (d.max(1) > 0.02).all() and np.ptp(d.argmax(1)) * 0.008 < 0.10 * math.tan(math.radians(30)):
                self.shoulder += ds
                return

    def _contacts(self):
        d = self.r.d
        n = d.ncon
        if n == 0:
            return False
        g = d.contact.geom[:n]
        k = self.kind[g]
        hit = ((k[:, 0] == 3) & ((k[:, 1] == 1) | (k[:, 1] == 2))) | ((k[:, 1] == 3) & ((k[:, 0] == 1) | (k[:, 0] == 2)))
        if not hit.any():
            return False
        i = int(np.argmax(hit))
        rg, og = (int(g[i, 0]), int(g[i, 1])) if k[i, 0] == 3 else (int(g[i, 1]), int(g[i, 0]))
        p, m = d.contact.pos[i].copy(), self.r.m
        s = self.s
        rel = p[:2] - s["pos"][:2]
        u = rel / max(np.linalg.norm(rel), 1e-6)
        vel = d.qvel[:2]
        rec = dict(kind="static" if self.kind[og] == 1 else "pedestrian", obstacle=m.geom(og).name, part=m.geom(rg).name, t=round(self.t, 2),
                   speed=float(np.linalg.norm(vel)), toward=float(vel @ u), z=float(self.w.to_plane(p)[2]),
                   bearing=math.degrees((math.atan2(rel[1], rel[0]) - s["yaw"] + math.pi) % (2 * math.pi) - math.pi))
        # same definition as Mk2's benchmark (rl/diagnose_nav.py): the robot moved toward the contact faster than 0.1 m/s
        rec["at_fault"] = bool(rec["toward"] > 0.1 or rec["kind"] == "static")
        if rec["kind"] == "pedestrian":
            o = self.w.peds.dyn[self.w.ped_names.index(rec["obstacle"])]
            rec["ped_speed"], rec["attentive"] = float(np.linalg.norm(o["v"])), bool(o["attentive"])
            rec["moving"] = max(abs(s["v"]), 0.53 * abs(s["w"])) > 0.05 or rec["toward"] > 0.05
        self.hits.append(rec)
        return True

    # ---------------------------------------------------------------- sensors
    def _cast(self, o, D, n, cut, skip=-1):
        dist, gid = np.zeros(n), np.zeros(n, np.int32)
        mujoco.mj_multiRay(self.r.m, self.r.d, o, np.ascontiguousarray(D).ravel(), np.array([1, 1, 0, 0, 0, 0], np.uint8), 1, skip, gid, dist, None, n, cut)
        ok = (gid >= 0) & (dist > 0)
        return dist, ok & (self.kind[gid] != 3)

    def lidar(self):
        """One 0.1 s frame of the upside-down Mid-360: a representative subset of its non-repetitive pattern. Rays that end on
        the robot itself are dropped. Points in the body frame."""
        f, n = self.w.faults, self.N_LIDAR
        s, R = self.s, self.s["R"]
        i = np.arange(n)
        self.seq = (self.seq + [0.7548776662466927 * n, 0.5698402909980532 * n, 0]) % 1.0
        az = 2 * math.pi * ((self.seq[0] + i * 0.7548776662466927) % 1.0) - math.pi
        el = np.radians(-52.0 + 59.0 * ((self.seq[1] + i * 0.5698402909980532) % 1.0))
        ce = np.cos(el)
        D = np.stack([ce * np.cos(az), ce * np.sin(az), np.sin(el)], 1)
        up = S.LIDAR_Z0 * 1e-3 + self.mast
        o = s["pos"] + R @ [0, 0, up]
        dist, ok = self._cast(o, D @ R.T, n, 25.0)
        r = self.rng
        ok &= dist > 0.1
        dist = dist + r.normal(0, 0.02, n)
        ok &= r.random(n) > 0.02
        if f.get("mirror"):
            self._mirror(f["mirror"], o, D @ R.T, dist, ok)
        if f["lidar_spurious"] > 0:
            sp = r.random(n) < f["lidar_spurious"]
            dist[sp], ok[sp] = r.uniform(0.3, 3.0, sp.sum()), True
        if f["lidar_sector"] is not None:
            a0, wd = f["lidar_sector"]
            ok &= np.abs((az - a0 + np.pi) % (2 * np.pi) - np.pi) >= wd / 2
        return D[ok] * dist[ok, None] + [0, 0, up]

    def _mirror(self, q, o, D, dist, ok):
        """Water or polish on level ground (at height z, default 0): `share` of the rays that end there go on from it as from a mirror and come back from what they meet,
        so the point lies below the floor, as deep as that is high. The others: back from the floor, or (`rest` False) not at all, as on still water.
        q: box (x, y, half, half) or None = everywhere; share; rest; ceiling (m) or None = the sky, which returns nothing. The robot itself is seen in it too."""
        P, z = o + D * dist[:, None], q.get("z", 0.0)
        on = ok & (np.abs(P[:, 2] - z) < 0.08) & (D[:, 2] < -0.02)
        if q["box"] is not None:
            on &= (np.abs(P[:, 0] - q["box"][0]) < q["box"][2]) & (np.abs(P[:, 1] - q["box"][1]) < q["box"][3])
        go = on & (self.rng.random(len(D)) < q["share"])
        if not q["rest"]:
            ok[on & ~go] = False
        g = np.zeros(1, np.int32)
        for k in np.flatnonzero(go):
            t = (z - o[2]) / D[k, 2]
            d = D[k] * [1, 1, -1]
            m = mujoco.mj_ray(self.r.m, self.r.d, np.array([*(o + D[k] * t)[:2], z + 0.004]), d, np.array([1, 1, 0, 0, 0, 0], np.uint8), 1, -1, g)
            top = (q["ceiling"] - z) / d[2] if q["ceiling"] else np.inf
            m = min(m if m >= 0 else np.inf, top)
            ok[k] = t + m < 25.0
            dist[k] = min(t + m, 99.0) + self.rng.normal(0, 0.02)

    def depth(self, front):
        """One D435i frame (vertical mount, 58 x 87 deg, tilted by CAM_TILT), 0.28 - 3 m, in the body frame. Errors: see Glass."""
        f, r = self.w.faults, self.rng
        if f["depth_blackout"] or (f["depth_drop"] > 0 and r.random() < f["depth_drop"]):
            return np.zeros((0, 3))
        sg = 1.0 if front else -1.0
        u = np.tan(np.radians(29)) * (2 * (np.arange(self.CAM_W) + r.random()) / self.CAM_W - 1)
        v = np.tan(np.radians(43.5)) * (2 * (np.arange(self.CAM_H) + r.random()) / self.CAM_H - 1)
        U, V = np.meshgrid(u, v)
        n = U.size
        ct, st = math.cos(CAM_TILT), math.sin(CAM_TILT)
        c = np.stack([np.ones(n), U.ravel(), V.ravel()], 1)
        L = np.linalg.norm(c, axis=1)
        D = np.stack([sg * (ct * c[:, 0] + st * c[:, 2]), sg * c[:, 1], -st * c[:, 0] + ct * c[:, 2]], 1) / L[:, None]
        o = np.array([sg * CAM_X, CAM_Y, CAM_Z])
        s = self.s
        a, b = self.cam_off[0 if front else 1]                     # its axis is not quite where the software takes it to be
        T = D @ np.array([[1, 0, b], [0, 1, -a], [-b, a, 1]]).T
        dist, ok = self._cast(s["pos"] + s["R"] @ o, T @ s["R"].T, n, 6.0, self.r.bid["base"])      # (its glass is flush with the hull, whose shape for contacts is coarser)
        if f.get("mirror") and not f["mirror"].get("camera", True):          # still water: the camera has nothing to match on
            P, b = s["pos"] + s["R"] @ o + T @ s["R"].T * dist[:, None], f["mirror"]["box"] or (0, 0, 99, 99)
            ok &= ~((np.abs(P[:, 2]) < 0.03) & (np.abs(P[:, 0] - b[0]) < b[2]) & (np.abs(P[:, 1] - b[1]) < b[3]))
        z, ok = self.glass(front, np.where(ok, dist / L, 9.0), T @ s["R"].T * L[:, None], s)
        return D[ok] * (z * L)[ok, None] + o

    def sense(self, *, timed_lidar=None):
        """Everything the autonomy gets, 10 times a second.

        A supplied scan already has its own acquisition and error model.
        Do not cast other rays or apply the surrogate LiDAR rotation again.
        """
        s = self.s
        self.odo.scan_noise()
        p = self.odo.pose()
        # attitude: heading from the estimator; the LiDAR is tilted against it (Odometry)
        cr, sr = math.cos(p[3] - s["yaw"]), math.sin(p[3] - s["yaw"])
        tx, ty = self.odo.tilt
        Rz, E, eye = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]]), np.array([[1, 0, ty], [0, 1, -tx], [-ty, tx, 1]]), np.array([0, 0, LIDAR_Z])
        loc = None
        if self.w.prior is not None and (self.odo.mode == "lio" or self.k == 0):    # LiDAR odometry lost: only the start is known
            loc = np.array([s["pos"][0], s["pos"][1], s["yaw"]]) + self.loc_err
        L = self.lidar() if timed_lidar is None else timed_lidar
        if timed_lidar is None and self.k % 100 == 0 and len(L) and self.odo.way is None:
            self.odo.loose = holding(L @ s["R"].T)
        return dict(t=self.t, pos=p[:3].copy(), yaw=float(p[3]), R=Rz @ s["R"], v=s["v"] + self.rng.normal(0, 0.03), w=s["w"] + self.rng.normal(0, 0.02),
                    lidar=(L - eye) @ E.T + eye if timed_lidar is None else L, depth=[self.depth(True), self.depth(False)], map_pose=loc, soc=self.soc, lean=s["lean"], pitch=s["pitch"],
                    mast=self.mast, mode=self.ll.mode, busy=self.ll.busy, blocked=getattr(self.ll, "blocked", None), limits=self.ll.limits(), odom=self.odo.mode,
                    stands=not any(self.ll.wbc.air) and getattr(self.ll, "blocked", None) != "fallen")       # both wheels carry load, as the low level knows it


class KinSim(Sim):
    """Kinematic surrogate."""
    physics = False

    def __init__(self, world, seed=0, trace=False):
        super().__init__(world, seed, trace)
        self.v = self.om = self.a = 0.0
        self.refused = self.pushed = 0
        self.turn = 1.0                                            # share of the turning it lets through on the slope here
        self.ll.mode = "drive"

    report_ride_limits = False

    def _reported_limits(self, limits):
        """KinSim skips Ride.feel, which normally folds these limits into
        Ride.lim. A reading holds for just the motion interval preceding this
        sensor packet and only for the direction the low level examined.
        """
        bound = getattr(self, "_ride_feedback", None)
        if not self.report_ride_limits or bound is None:
            return limits
        direction, speed = bound
        lo, hi, turn = limits
        if direction > 0:
            hi = min(hi, speed)
        else:
            lo = max(lo, -speed)
        return lo, hi, turn

    def sense(self):
        p = super().sense()
        if self.report_ride_limits:
            self._raw_limits = p["limits"]
            p["limits"] = self._reported_limits(p["limits"])
            p["ride_feedback"] = getattr(self, "_ride_feedback", None)
        if self.turn < 1:
            p["limits"] = (*p["limits"][:2], p["limits"][2] * self.turn if self.turn > 0.3 else 0.0)
        return p

    def advance(self, v, w, T, hold=False, request=None):
        r, wd = self.r, self.w
        d = r.d
        v = 0.0 if hold else v
        ride = self.ll.ride
        if self.report_ride_limits:
            self._ride_feedback = None
        left = int(round(T / DT))
        while left > 0:                                            # steps of 20 ms; the last one is what is left
            n = min(left, 10)
            left, dt = left - n, n * DT
            self._peds(dt)
            s = self.s
            if self.height is not None:                            # the low level's own speed limit for bumps, from the map it gets
                e = self.est_state()
                if hasattr(self.ll, "allowed"):                    # from c6 on: all its laws of speed in one
                    if abs(v) > 0.01 or abs(self.v) > 0.01:
                        before = v
                        v = float(self.ll.allowed(e, v, dt, self.height))
                        if self.report_ride_limits and abs(before) > 0.01:
                            self._ride_feedback = (1 if before > 0 else -1, min(ride.v_near, ride.v_far))
                else:
                    ride.k = 0
                    ride.look(e, self.height, v if abs(v) > 0.01 else self.v)
                    v = float(np.clip(v, -ride.limit(), ride.limit()))
            # its limits on slopes: hardly any turning with the front downhill, none further across a steep slope
            p, c_, s_ = wd.to_plane(s["pos"]), math.cos(s["yaw"]), math.sin(s["yaw"])
            q = np.array([[0.3, 0], [-0.3, 0], [0, 0.3], [0, -0.3]])
            x_, y_ = p[0] + q[:, 0] * c_ - q[:, 1] * s_, p[1] + q[:, 0] * s_ + q[:, 1] * c_
            h_, h0 = wd.ground(x_, y_), float(wd.ground(p[0], p[1]))
            off = np.abs(h_ - h0) > 0.15                            # beyond a rim or on a kerb, where no wheel of it stands: not a slope
            h_ = np.where(off, np.where(off[[1, 0, 3, 2]], h0, 2 * h0 - h_[[1, 0, 3, 2]]), h_)
            z_ = wd.to_world(np.c_[x_, y_, h_])[:, 2]
            al, cr = (z_[0] - z_[1]) / 0.6, (z_[2] - z_[3]) / 0.6
            g, w_ = math.degrees(math.atan(math.hypot(al, cr))), w
            down = math.degrees(math.atan2(abs(cr), -al))           # angle between heading and downhill
            if g > 8 and down < np.interp(g, [8, 10, 12, 15], [0, 40, 60, 140]) and self.v > -0.1:
                w_ *= max(1 - (g - 8) / (2.7 if abs(self.v) < 0.2 else 4.0), 0.0)
            if abs(cr) > math.tan(math.radians(15)) and -cr * al * w > 0:
                w_ = 0.0
            self.refused += abs(w) > 0.1 and abs(w_) < 0.3 * abs(w)
            self.turn = abs(w_) / abs(w) if abs(w) > 0.1 else 1.0
            am = 0.6 * 9.81 * wd.mu
            ad = float(np.clip((v - self.v) / 0.12, -min(5.0, am), min(5.0, am)))
            self.a += float(np.clip(ad - self.a, -60 * dt, 60 * dt))
            self.v += self.a * dt
            self.om += float(np.clip((w_ - self.om) / 0.10, -14, 14)) * dt
            yaw = s["yaw"] + self.om * dt
            p = wd.to_plane(s["pos"]) + np.array([self.v * math.cos(yaw) * dt, self.v * math.sin(yaw) * dt, 0])
            c_, s_ = math.cos(yaw), math.sin(yaw)
            ux = np.array([-0.15, 0, 0.15, -0.15, 0, 0.15])
            uy = S.WHEEL_Y * 1e-3 * np.array([1, 1, 1, -1, -1, -1])
            h = wd.ground(p[0] + c_ * ux - s_ * uy, p[1] + s_ * ux + c_ * uy)
            # a kerb is climbed slowly and on purpose, or it is a crash (the wheels' own points: +- 0.05 m)
            a = wd.ground(p[0] + np.array([0.05, 0.05, -0.05, -0.05]) * c_ - uy[[0, 3, 0, 3]] * s_, p[1] + np.array([0.05, 0.05, -0.05, -0.05]) * s_ + uy[[0, 3, 0, 3]] * c_)
            if abs(self.v) > 0.45 and np.abs(a[:2] - a[2:]).max() > 0.05:
                self.hits.append(dict(kind="static", obstacle="edge at speed", part="wheel", t=round(self.t, 2), speed=abs(self.v), toward=abs(self.v), z=0.0, bearing=0.0, at_fault=True))
                return True
            # up to 50 mm the wheels roll over it; higher only if the low level has seen it on the map it gets and climbs, otherwise they stand against it
            if np.sign(self.v) * (a[:2] - a[2:]).max() > 0.052 and self.height is not None:
                f, e = climb.Footing(), dict(self.est_state())
                d_ = 1 if self.v > 0 else -1                       # from where the tyre first touches: 0.13 - 0.22 m before the edge
                e["pos"] = np.array(e["pos"], float) - 0.25 * d_ * np.array([math.cos(e["yaw"]), math.sin(e["yaw"]), 0])
                f.look(e, self.height, d_)
                if f.dist is None or f.dist > 0.40:
                    p = wd.to_plane(s["pos"])
                    h = wd.ground(p[0] + c_ * ux - s_ * uy, p[1] + s_ * ux + c_ * uy)
                    self.v = self.a = 0.0
                    self.pushed += 1
            p[2] = h.max() + S.R * 1e-3 + 0.006
            d.qpos[:3] = wd.to_world(p)
            d.qpos[3:7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
            d.qvel[:3] = [self.v * c_, self.v * s_, 0]
            d.qvel[3:6] = [0, 0, self.om]
            for j, y in (("wheelL", 1), ("wheelR", -1)):            # what the encoders count
                d.qvel[r.m.joint(j).dofadr[0]] = (self.v - y * self.om * W.HW) / W.R
            mujoco.mj_forward(r.m, d)
            self.k += n - 1
            self._after(s)
            for _ in range(n - 1):
                self.odo.step(self.s, DT)
            if self._contacts():
                return True
        return False
