"""
Benchmark worlds for Mk3's navigation.

mk2(...)      Mk2's benchmark worlds, unchanged: the same generator (rl/nav2_env.py), seeds, terrain, obstacles, start, goal,
              prior map, sensor faults, disturbances and pedestrian motion model. Only the robot in them is Mk3.
kerbs, stairs, rubble, crowd: new sets on the same 16 x 16 m walled arena.

A world is laid out in a plane frame. Slopes are real inclines: the whole plane is tilted by World.Rs in MuJoCo (Mk2 tilted
gravity instead; same physics, but Mk3 has to see and measure the slope).
"""
import math
from types import SimpleNamespace

import numpy as np

import paths  # noqa: F401
import terrain as TR
from gyra2_model import obstacle_vertices

ARENA = 8.0
_fmt = lambda v: " ".join(f"{c:.6f}" for c in np.asarray(v, float).ravel())  # noqa: E731


def _quat(R):
    import mujoco
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel())
    return q


class World:
    """hmap: heightfield (sim/terrain.py layout) or None for a flat floor; steps: boxes that are ground, not obstacles
    (kerbs, stairs, rubble): (x, y, half x, half y, yaw, top z[, bottom z])."""

    def __init__(self, name, statics, start, yaw, goal, hmap=None, steps=(), mu=0.7, payload=0.0, Rs=None, prior=None, faults=None,
                 disturb=None, strength=1.0, tau_noise=0.0, peds=None, tmax=60.0, geo0=None, seed=0, goal_r=0.5):
        self.name, self.statics, self.start, self.yaw, self.goal = name, list(statics), np.asarray(start, float), yaw, np.asarray(goal, float)
        self.hmap, self.steps, self.mu, self.payload = hmap, list(steps), mu, payload
        self.Rs = np.eye(3) if Rs is None else Rs
        self.prior, self.faults = prior, dict(lidar_sector=None, lidar_spurious=0.0, depth_blackout=False, depth_drop=0.0, odom="lio") | (faults or {})
        self.disturb, self.strength, self.tau_noise = disturb, strength, tau_noise
        self.peds, self.tmax, self.geo0, self.seed, self.goal_r = peds, tmax, geo0, seed, goal_r

    def ground(self, x, y):
        """True ground height in the plane frame (spawning, and judging the map; never given to the planner)."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        z = TR.height_at(self.hmap, x, y) if self.hmap is not None else np.zeros(np.broadcast(x, y).shape)
        for s in self.steps:
            c, sn = math.cos(s[4]), math.sin(s[4])
            dx, dy = x - s[0], y - s[1]
            z = np.where((np.abs(c * dx + sn * dy) <= s[2]) & (np.abs(-sn * dx + c * dy) <= s[3]), np.maximum(z, s[5]), z)
        return z

    def to_world(self, p):
        return np.asarray(p) @ self.Rs.T

    def to_plane(self, p):
        return np.asarray(p) @ self.Rs

    def xml(self):
        q = _quat(self.Rs)
        A, W, fr = [], [], f'friction="{self.mu} 0.015 0.005" condim="6"'
        self.hdata = None
        if self.hmap is not None:
            asset, lo, data = TR.hfield_xml(self.hmap)
            self.hdata = data
            A.append(asset)
            W.append(f'<geom name="terrain" type="hfield" hfield="terrain" pos="{_fmt(self.Rs @ [0, 0, lo])}" quat="{_fmt(q)}" {fr} material="ground"/>')
        else:
            W.append(f'<geom name="floor" type="plane" size="40 40 0.1" quat="{_fmt(q)}" {fr} material="ground"/>')
        import mujoco

        def place(pos, quat):
            r = np.zeros(4)
            mujoco.mju_mulQuat(r, q, np.asarray(quat, float))
            return f'pos="{_fmt(self.Rs @ np.asarray(pos, float))}" quat="{_fmt(r)}"'
        for i, s in enumerate(self.steps):
            b = s[6] if len(s) > 6 else -0.05
            W.append(f'<geom name="step{i}" type="box" size="{s[2]} {s[3]} {(s[5] - b) / 2:.5f}" '
                     f'{place((s[0], s[1], (s[5] + b) / 2), (math.cos(s[4] / 2), 0, 0, math.sin(s[4] / 2)))} {fr} rgba=".62 .60 .56 1"/>')
        for o in self.statics:
            A.append(f'<mesh name="m_{o["name"]}" vertex="{_fmt(o["verts"])}"/>')
            W.append(f'<geom name="{o["name"]}" type="mesh" mesh="m_{o["name"]}" {place(o["pos"], o["quat"])} group="1" rgba=".55 .45 .35 1"/>')
        self.ped_names = []
        if self.peds is not None:
            for i, p in enumerate(self.peds.specs):
                A.append(f'<mesh name="m_{p["name"]}" vertex="{_fmt(p["verts"])}"/>')
                W.append(f'<body name="{p["name"]}" mocap="true" {place(p["pos"], (1, 0, 0, 0))}>'
                         f'<geom name="{p["name"]}" type="mesh" mesh="m_{p["name"]}" group="1" rgba=".2 .5 .9 1"/></body>')
                self.ped_names.append(p["name"])
        return "\n".join(W), "\n".join(A)


class Peds:
    """Mk2's pedestrians: calls Nav2Env._move_dyn itself on the same state (speeds, targets, attentive flags, free cells),
    every 20 ms as Mk2 did. Its random stream is shared with Mk2's sensor noise, so after a person's first target the
    walks are the same in law, not identical."""

    def __init__(self, env, specs):
        from nav2_env import Nav2Env
        self.env, self.specs, self._move = env, specs, Nav2Env._move_dyn
        self.dyn = env.dyn
        self.env.d = SimpleNamespace(qpos=np.zeros(3), mocap_pos=np.zeros((max(len(env.dyn), 1), 3)))

    def step(self, dt, robot_xy):
        self.env.d.qpos[:2] = robot_xy
        self._move(self.env, dt)
        return self.env.d.mocap_pos[:len(self.dyn)]


class Disturb:
    """Mk2's wind, gusts, pushes and yaw kicks (Loco2Env._disturb), on the robot's body."""

    def __init__(self, S, rng):
        from loco2_env import Loco2Env
        self._f = Loco2Env._disturb
        self.sh = SimpleNamespace(rng=rng, S=S, push_left=0, push_f=np.zeros(3), kick=0.0, gust=np.zeros(2), wind_f=np.zeros(2),
                                  bid={"spine": 0}, mu=S["mu"], d=SimpleNamespace(xfrc_applied=np.zeros((1, 6)), time=0.0))

    def step(self):
        self._f(self.sh)
        return self.sh.d.xfrc_applied[0]


def mk2(scenario, ep, seed0=0, over=None):
    """Mk2's benchmark episode (scenario name of rl/eval_nav2.py, episode, GYRA_SEED0)."""
    import os
    import torch
    torch.set_num_threads(1)
    from eval_nav2 import CALM, LOCO, SCEN, SCEN_EXTRA
    from nav2_env import Nav2Env
    if scenario not in SCEN and scenario not in SCEN_EXTRA:        # a misspelt name used to give an empty world, and a result that looked good
        raise KeyError(f"no scenario called {scenario!r}: {', '.join([*SCEN, *SCEN_EXTRA, *NEW])}")
    sd = dict(SCEN.get(scenario) or SCEN_EXTRA.get(scenario) or {}) | (over or {})
    seed = 70000 + seed0 + ep
    e = Nav2Env(seed=seed, low_ckpt=os.path.join(paths.ROOT, "rl/runs/loco31/best.pt"), level=0.8, adaptive=False, shield=False,
                scenario={"nav": CALM | {k: v for k, v in sd.items() if k != "loco"}, "loco": LOCO | sd.get("loco", {})})
    e.reset()
    S, P = e.loco.S, e.P
    sl, dr = S["slope"], S["slope_dir"]
    up = np.array([math.sin(sl) * math.cos(dr), math.sin(sl) * math.sin(dr), math.cos(sl)])     # vertical in the plane frame
    ax = np.array([up[1], -up[0], 0.0])                                                     # rotation taking it to z
    n = np.linalg.norm(ax)
    Rs = np.eye(3)
    if n > 1e-9:
        k = ax / n
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        Rs = np.eye(3) + math.sin(sl) * K + (1 - math.cos(sl)) * K @ K
    hm = e.loco.hmap
    dyn = [dict(name=f"ped{i}", verts=obstacle_vertices("cylinder", (0.25, 0.8), n_seg=32), pos=(o["p"][0], o["p"][1], o["z"]))
           for i, o in enumerate(e.dyn)]
    yaw = float(e.odo[2])
    peds = Peds(e, dyn) if dyn else None
    # the prior map Mk2's planner had: walls and the free-standing obstacles that survived map_stale, 0.1 m cells
    prior = dict(occ=e.plan_clear0 <= 0, cell=0.1, origin=(-ARENA, -ARENA)) if P["map"] else None
    w = World(scenario, e.static_specs, e.start, yaw, e.goal, hmap=hm, mu=S["mu"], payload=S["payload"], Rs=Rs, prior=prior,
              faults=dict(lidar_sector=e.lidar_sector, lidar_spurious=P["lidar_spurious"], depth_blackout=P["depth_blackout"],
                          depth_drop=P["depth_drop"], odom=P["odom"]),
              disturb=Disturb(S, np.random.default_rng(seed + 5)), strength=float(S["strength"][0]), tau_noise=S["tau_noise"],
              peds=peds, geo0=e.geo0, seed=seed)
    w.slope = float(sl)
    if scenario.startswith("slope"):
        w.name = f"slope {math.degrees(sl):.0f} deg"
    return w


# ------------------------------------------------------------------ new sets
def _wall_specs(extra=()):
    L = ARENA
    out = []
    for i, (x, y, sx, sy, h, yaw) in enumerate([(L, 0, .1, L + .1, .8, 0), (-L, 0, .1, L + .1, .8, 0), (0, L, L + .1, .1, .8, 0),
                                                (0, -L, L + .1, .1, .8, 0), *extra]):
        out.append(dict(name=f"wall{i}", kind="box", wall=True, verts=obstacle_vertices("box", (sx, sy, h / 2 + 0.05)),
                        pos=(x, y, h / 2 - 0.05), quat=(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))))
    return out


def _clutter(r, n, taken, lim=ARENA - 0.7, clear=0.9):
    """Free-standing boxes that keep `clear` from every (x, y, radius) in taken."""
    out = []
    for _ in range(400):
        if len(out) >= n:
            break
        x, y = r.uniform(-lim, lim, 2)
        s = r.uniform(0.15, 0.45)
        if all(math.hypot(x - a, y - b) > rr + s + clear for a, b, rr in taken + [(o[0], o[1], o[2]) for o in out]):
            out.append((x, y, s, r.uniform(0.15, 0.45), r.uniform(0.3, 1.2), r.uniform(0, math.pi)))
    return out


def kerbs(ep, seed0=0):
    """Pavements 60-200 mm high across the whole arena or most of it: the goal is on one, or behind one. Where a way round
    exists, the planner chooses."""
    r = np.random.default_rng(81000 + seed0 + ep)
    h = float([0.06, 0.10, 0.14, 0.17, 0.20][ep % 5])
    kind = ("onto", "over", "detour")[ep % 3]
    yaw = float(r.choice([0, 1]) * math.pi / 2)
    w = 3.0 if kind != "onto" else 5.0
    c0 = float(r.uniform(-1.0, 1.5))
    half_len = ARENA if kind != "detour" else float(r.uniform(3.5, 5.0))
    off = 0.0 if kind != "detour" else float(r.choice([-1, 1]) * (ARENA - half_len))
    c, s = math.cos(yaw), math.sin(yaw)
    T = lambda u, v: np.array([c * u - s * v, s * u + c * v])  # noqa: E731
    mid = T(c0 + w / 2, off)
    steps = [(mid[0], mid[1], w / 2, half_len, yaw, h)]
    a = T(float(r.uniform(-6.5, c0 - 2.5)), float(r.uniform(-5, 5)))
    b = T(c0 + (w * 0.55 if kind == "onto" else w + float(r.uniform(1.2, max(1.3, 6.8 - c0 - w)))), float(np.clip(r.uniform(-4, 4), -6, 6)))
    cl = _clutter(r, 5, [(a[0], a[1], 0.8), (b[0], b[1], 0.8)] + [(T(c0, v)[0], T(c0, v)[1], 0.9) for v in np.arange(-8, 8, 0.8)]
                  + [(T(c0 + w, v)[0], T(c0 + w, v)[1], 0.9) for v in np.arange(-8, 8, 0.8)])
    st = _wall_specs(cl)
    for o, q in zip(st[4:], cl):                                   # things on the pavement stand on it
        if abs(c * (q[0] - mid[0]) + s * (q[1] - mid[1])) < w / 2:
            o["pos"] = (o["pos"][0], o["pos"][1], o["pos"][2] + h)
    wd = World(f"kerb {kind} {round(h * 1000)} mm", st, a, float(r.uniform(-math.pi, math.pi)), b, steps=steps, mu=0.8, seed=81000 + seed0 + ep, tmax=90.0)
    wd.kind = kind
    return wd


def stairs(ep, seed0=0):
    """Even episodes: one flight of 3-6 steps, up to 150 / 300 mm, between two side walls up to a landing with the goal on it.
    Odd ones: a platform with a flight in front that is too steep for the robot and one round the corner that is not."""
    r = np.random.default_rng(82000 + seed0 + ep)
    yaw = float(r.uniform(-math.pi, math.pi))
    if ep % 2 == 0:
        n = int(r.integers(3, 7))
        rise, run = [(0.15, 0.30), (0.12, 0.35), (0.14, 0.32)][ep // 2 % 3]
        w = float(r.uniform(0.9, 1.4))                              # half width
        x0, yc = float(r.uniform(-1.0, 1.0)), float(r.uniform(-3, 3))
        steps = [((x0 + i * run + 7.8) / 2, yc, (7.8 - x0 - i * run) / 2, w, 0.0, (i + 1) * rise) for i in range(n)]
        a = np.array([float(r.uniform(-6.5, x0 - 2.5)), float(r.uniform(-5, 5))])
        b = np.array([x0 + n * run + float(r.uniform(1.0, 2.5)), yc])
        side = [((x0 + 7.9) / 2, yc + sg * (w + 0.06), (7.9 - x0) / 2, 0.06, n * rise + 0.8, 0.0) for sg in (1, -1)]
        name = f"stairs {n} x {round(rise * 1000)}/{round(run * 1000)}"
        free = [(v, yc, 2.0) for v in np.arange(x0 - 2, 8, 0.8)]
    else:
        n, rise, run, m, up, tread = [(3, 0.20, 0.28, 4, 0.15, 0.30), (3, 0.16, 0.26, 4, 0.12, 0.32)][ep // 2 % 2]
        L, w, sg = 1.2, 1.0, float(r.choice([-1, 1]))               # half platform, half flight; side of the gentle flight
        cx, cy, H = float(r.uniform(1.5, 3.5)), float(r.uniform(-1.5, 1.5)), n * rise
        steps = [(cx, cy, L, L, 0.0, H)]
        for i in range(n - 1):
            d = (n - 1 - i) * run
            steps.append((cx - L - d / 2, cy, d / 2, w, 0.0, (i + 1) * rise))
        for i in range(m - 1):
            d = (m - 1 - i) * tread
            steps.append((cx, cy + sg * (L + d / 2), w, d / 2, 0.0, (i + 1) * up))
        dx, dy, t, h = (n - 1) * run, (m - 1) * tread, 0.06, H + 0.8
        side = [(cx - L - dx / 2, cy + q * (w + t), dx / 2, t, h, 0.0) for q in (1, -1)] + [(cx + q * (w + t), cy + sg * (L + dy / 2), t, dy / 2, h, 0.0) for q in (1, -1)]
        side += [(cx + L + t, cy, t, L + 2 * t, h, 0.0), (cx, cy - sg * (L + t), L, t, h, 0.0)]
        c = (L + w) / 2
        side += [(cx - L - t, cy + q * (c + t), t, (L - w) / 2, h, 0.0) for q in (1, -1)] + [(cx + q * (c + t), cy + sg * (L + t), (L - w) / 2, t, h, 0.0) for q in (1, -1)]
        a = np.array([float(r.uniform(-6.5, cx - 5.0)), cy - sg * float(r.uniform(-1, 2))])
        b = np.array([cx, cy])
        name = f"stairs {n} x {round(rise * 1000)}/{round(run * 1000)} (too steep) or {m} x {round(up * 1000)}/{round(tread * 1000)}"
        free = [(cx, cy, 3.6)]
    st = _wall_specs(side + _clutter(r, 4, [(a[0], a[1], 0.8)] + free))
    return World(name, st, a, yaw, b, steps=steps, mu=0.8, seed=82000 + seed0 + ep, tmax=120.0)


def rubble(ep, seed0=0):
    """A 5-6 m wide band of loose-looking slabs 20-80 mm high, any orientation, between start and goal."""
    r = np.random.default_rng(83000 + seed0 + ep)
    hmax = [0.04, 0.06, 0.08][ep % 3]
    steps = []
    for _ in range(110):
        x, y = r.uniform(-2.8, 2.8), r.uniform(-7.5, 7.5)
        steps.append((float(x), float(y), float(r.uniform(0.1, 0.4)), float(r.uniform(0.1, 0.4)), float(r.uniform(0, math.pi)), float(r.uniform(0.02, hmax))))
    a = np.array([float(r.uniform(-6.8, -4.6)), float(r.uniform(-6, 6))])
    b = np.array([float(r.uniform(4.6, 6.8)), float(r.uniform(-6, 6))])
    return World(f"rubble to {round(hmax * 1000)} mm", _wall_specs(_clutter(r, 4, [(a[0], a[1], 0.8), (b[0], b[1], 0.8)])), a, float(r.uniform(-math.pi, math.pi)), b,
                 steps=steps, mu=0.8, seed=83000 + seed0 + ep, tmax=60.0)


def crowd(ep, seed0=0):
    """Mk2's clutter world with twelve of its pedestrians at 0.6-1.4 m/s (twice its densest scenario)."""
    return mk2("6 pedestrians to 1.4 m/s", ep, seed0, over=dict(n_dyn=12, dyn_speed=(0.6, 1.4)))


def slope(deg):
    return lambda ep, seed0=0: mk2("slope 8 deg", ep, seed0, over=dict(loco=dict(slope=math.radians(deg), slope_dir="random")))


NEW = {"kerbs": kerbs, "stairs": stairs, "rubble": rubble, "crowd of 12": crowd, "slope 8 deg": slope(8), "slope 12 deg": slope(12), "slope 20 deg": slope(20)}


def make(scenario, ep, seed0=0):
    w = NEW[scenario](ep, seed0) if scenario in NEW else mk2(scenario, ep, seed0)
    w.scenario, w.ep = scenario, ep
    return w
