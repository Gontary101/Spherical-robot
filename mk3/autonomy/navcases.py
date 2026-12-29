"""Seeded 16 m navigation arenas, independent of the robot and its controller.

The order of random draws, obstacle enumeration and grid cells matters. See
BENCHMARK.md before changing the sampler or interpreting an old seed.
"""
import math
from functools import lru_cache

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

import paths  # noqa: F401
import terrain as TR

ARENA = 8.0
GRID = 0.1
N = round(2 * ARENA / GRID)
AXIS = (np.arange(N) + 0.5) * GRID - ARENA
GX, GY = np.meshgrid(AXIS, AXIS)
# Fixed sampling clearance, independent of the footprint used by the planner.
CLEARANCE = 0.393 + 0.08

SCEN = {
    "clutter": dict(family="clutter"),
    "forest (thin poles)": dict(family="forest"),
    "rooms, 1.0 m doors": dict(family="rooms", door=1.0),
    "maze": dict(family="maze"),
    "mixed": dict(family="mixed"),
    "maze, no map": dict(family="maze", map=False),
    "mixed, 40 % stale map": dict(family="mixed", map_stale=0.4),
    "6 pedestrians to 1.4 m/s": dict(family="clutter", n_dyn=6, dyn_speed=(1.0, 1.4)),
    "LiDAR 60 deg blind sector": dict(family="mixed", lidar_sector=True),
    "depth camera dead": dict(family="mixed", depth_blackout=True),
    "dust: spurious returns 3 %": dict(family="mixed", lidar_spurious=0.03),
    "LiDAR odometry lost (wheel+gyro)": dict(family="mixed", odom="wheel"),
    "everything at once": dict(family="mixed", n_dyn=4, map_stale=0.3, lidar_sector=True, lidar_spurious=0.01, depth_drop=0.2),
}
EXTRA = {
    "crowd of 12": dict(family="clutter", n_dyn=12, dyn_speed=(0.6, 1.4)),
    **{f"slope {deg} deg": dict(family="mixed", slope=math.radians(deg)) for deg in (8, 12, 20)},
}


def rough_ground(seed):
    """Advance the original terrain stream past randomized trial parameters.

    The benchmark overrides those parameters with fixed values. Skipping the
    draws would silently change every ground profile, even on the same seed.
    """
    r = np.random.default_rng(seed)
    if r.random() >= 0.2:
        r.choice(TR.FAMILIES[1:])
    r.random()                       # relief
    if r.random() < 0.4:
        r.random()                   # incline
    r.random(2)                      # direction, friction
    if r.random() < 0.3:
        r.random()                   # second friction
    r.random(10)                     # switch time, contact, masses, centre
    if r.random() < 0.5:
        r.random()                   # cargo
    r.random(7)                      # location, tyre radius, strength, slew
    r.integers(0, 2)                 # delay
    r.random()                       # push
    if r.random() < 0.5:
        r.random()                   # wind
    r.random(6)                      # wind direction, gyro and tilt
    return TR.make(r, "rough", 0.5)


def _parameters(r, case):
    # Fixed level 0.8. Family and counts are overridden after sampling.
    r.integers(5)
    r.integers(6)
    door = 1.6 - 0.6 * 0.8 * r.uniform(0.5, 1.0)
    r.random(5)  # fault and map choices
    return dict(door=door, density=0.88, n_dyn=0, dyn_speed=(0.4, 0.4 + 0.8), map=True,
                map_stale=0.0, lidar_sector=False, lidar_spurious=0.0,
                depth_blackout=False, depth_drop=0.0, odom="lio", slope=0.0) | case


def obstacle_vertices(typ, size, n_seg=64):
    """Convex vertex set of an obstacle in its own frame (the single source for collision AND rendering).
    cylinder: size = (radius, half-height), n_seg-sided prism.  box: size = half-extents (x, y, z)."""
    if typ == "cylinder":
        r, h = size[0], size[1]
        a = np.linspace(0, 2 * np.pi, n_seg, endpoint=False)
        ring = np.stack([r * np.cos(a), r * np.sin(a)], 1)
        return np.concatenate([np.c_[ring, np.full(n_seg, -h)], np.c_[ring, np.full(n_seg, h)]])
    sx, sy, sz = size[:3]
    return np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)], dtype=float)


def _box(name, cx, cy, sx, sy, h, yaw=0.0, wall=False):
    return dict(name=name, kind="box", size=(sx, sy, h / 2), xy=(cx, cy), yaw=yaw, h=h, wall=wall)


def _cyl(name, cx, cy, r, h):
    return dict(name=name, kind="cylinder", size=(r, h / 2), xy=(cx, cy), yaw=0.0, h=h, wall=False)


def _footprint(o):
    """2-D convex footprint polygon (CCW) of an obstacle spec."""
    cx, cy = o["xy"]
    if o["kind"] == "cylinder":
        a = np.linspace(0, 2 * np.pi, 32, endpoint=False)
        return np.c_[cx + o["size"][0] * np.cos(a), cy + o["size"][0] * np.sin(a)]
    sx, sy = o["size"][:2]
    c, s = np.cos(o["yaw"]), np.sin(o["yaw"])
    pts = np.array([[sx, sy], [-sx, sy], [-sx, -sy], [sx, -sy]])
    return pts @ np.array([[c, s], [-s, c]]) + [cx, cy]


def _static_layout(r, P):
    L = ARENA
    obs = [_box(f"wall{i}", x, y, sx, sy, 0.8, wall=True)
           for i, (x, y, sx, sy) in enumerate([(L, 0, .1, L + .1), (-L, 0, .1, L + .1), (0, L, L + .1, .1), (0, -L, L + .1, .1)])]
    fam = P["family"]
    if fam in ("rooms", "mixed"):
        nr = int(r.integers(2, 4))
        edges = np.linspace(-L, L, nr + 1)
        for ax in (0, 1):
            for e in edges[1:-1]:
                segs = []
                for j in range(nr):                      # one door per room boundary segment
                    a0, a1 = edges[j], edges[j + 1]
                    dc = r.uniform(a0 + 0.9, a1 - 0.9)
                    dw = P["door"]
                    segs += [(a0, dc - dw / 2), (dc + dw / 2, a1)]
                for s0, s1 in segs:
                    if s1 - s0 < 0.05:
                        continue
                    c, hl = (s0 + s1) / 2, (s1 - s0) / 2
                    nm = f"iw{len(obs)}"
                    obs.append(_box(nm, e, c, 0.06, hl, 0.8, wall=True) if ax == 0 else _box(nm, c, e, hl, 0.06, 0.8, wall=True))
    if fam == "maze":
        cs = r.uniform(2.4, 3.0)
        nc = int(2 * L // cs)
        off = -nc * cs / 2
        seen = np.zeros((nc, nc), bool)
        open_e = set()
        stack = [(0, 0)]
        seen[0, 0] = True
        while stack:                                     # randomized DFS maze
            cx, cy = stack[-1]
            nb = [(cx + dx, cy + dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))
                  if 0 <= cx + dx < nc and 0 <= cy + dy < nc and not seen[cx + dx, cy + dy]]
            if not nb:
                stack.pop()
                continue
            nx, ny = nb[int(r.integers(len(nb)))]
            open_e.add(frozenset(((cx, cy), (nx, ny))))
            seen[nx, ny] = True
            stack.append((nx, ny))
        for i in range(nc):                              # extra openings: loops make it less of a pure tree
            for j in range(nc):
                for dx, dy in ((1, 0), (0, 1)):
                    if i + dx < nc and j + dy < nc and r.random() < 0.15:
                        open_e.add(frozenset(((i, j), (i + dx, j + dy))))
        for i in range(nc):
            for j in range(nc):
                if i + 1 < nc and frozenset(((i, j), (i + 1, j))) not in open_e:
                    obs.append(_box(f"mw{len(obs)}", off + (i + 1) * cs, off + (j + 0.5) * cs, 0.06, cs / 2 + 0.06, 0.8, wall=True))
                if j + 1 < nc and frozenset(((i, j), (i, j + 1))) not in open_e:
                    obs.append(_box(f"mw{len(obs)}", off + (i + 0.5) * cs, off + (j + 1) * cs, cs / 2 + 0.06, 0.06, 0.8, wall=True))
    # free-standing obstacles
    n_cl = {"clutter": int(10 + 22 * P["density"]), "forest": int(6 * P["density"]), "rooms": int(6 + 8 * P["density"]),
            "maze": int(3 + 5 * P["density"]), "mixed": int(6 + 8 * P["density"])}[fam]
    n_pole = {"forest": int(25 + 35 * P["density"]), "mixed": int(8 + 10 * P["density"])}.get(fam, 0)
    for i in range(n_cl):
        x, y = r.uniform(-L + 0.5, L - 0.5, 2)
        h = r.uniform(0.25, 1.2)
        if r.random() < 0.5:
            obs.append(_cyl(f"c{len(obs)}", x, y, r.uniform(0.12, 0.45), h))
        else:
            obs.append(_box(f"b{len(obs)}", x, y, r.uniform(0.15, 0.6), r.uniform(0.15, 0.6), h, yaw=r.uniform(0, np.pi)))
    for i in range(n_pole):
        x, y = r.uniform(-L + 0.4, L - 0.4, 2)
        obs.append(_cyl(f"p{len(obs)}", x, y, r.uniform(0.05, 0.15), r.uniform(0.8, 2.0)))
    return obs


def _occupancy(obs):
    occ = np.zeros((N, N), bool)
    X, Y = GX, GY
    for o in obs:
        poly = _footprint(o)
        lo, hi = poly.min(0) - GRID, poly.max(0) + GRID
        sel = (X >= lo[0]) & (X <= hi[0]) & (Y >= lo[1]) & (Y <= hi[1])
        if not sel.any():
            continue
        px, py = X[sel], Y[sel]
        inside = np.ones(px.shape, bool)
        for j in range(len(poly)):
            a, b = poly[j], poly[(j + 1) % len(poly)]
            inside &= (b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0]) >= -1e-9
        occ[sel] |= inside
    return occ


@lru_cache(maxsize=1)
def _edges():
    idx = np.arange(N * N).reshape(N, N)
    rows, cols, costs = [], [], []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = idx[:N - dy, max(0, -dx):N - max(0, dx)]
        b = idx[dy:, max(0, dx):N + min(0, dx)]
        rows.append(a.ravel())
        cols.append(b.ravel())
        costs.append(np.full(a.size, GRID * math.hypot(dx, dy)))
    return np.concatenate(rows), np.concatenate(cols), np.concatenate(costs)


def _distance(free, start):
    rows, cols, costs = _edges()
    valid = free.ravel()[rows] & free.ravel()[cols]
    graph = csr_matrix((costs[valid], (rows[valid], cols[valid])), shape=(N*N, N*N))
    return dijkstra(graph, directed=False, indices=start[0]*N + start[1]).reshape(N, N)


def _point(cell):
    return AXIS[cell[::-1]]


def _layout(r, params):
    for _ in range(20):
        obs = _static_layout(r, params)
        clear = distance_transform_edt(~_occupancy(obs)) * GRID
        starts = np.argwhere(clear > 0.75)
        if len(starts) < 10:
            continue
        start = starts[r.integers(len(starts))]
        free = clear > CLEARANCE
        geo = _distance(free, start)
        goals = np.argwhere((clear > 0.6) & (geo > 3.0) & (geo < 12.0))
        if len(goals):
            goal = goals[r.integers(len(goals))]
            # Preserve the goal-to-start summation order used by the SPL metric.
            return obs, clear, _point(start), _point(goal), float(_distance(free, goal)[tuple(start)])
    raise RuntimeError("no feasible layout")


def _mesh(o, hmap):
    x, y = _footprint(o).T
    zs = TR.height_at(hmap, x, y)
    base, top = float(zs.min()) - 0.05, float(zs.max()) + o["h"]
    half = (top - base) / 2
    size = (*o["size"][:-1], half)
    return dict(name=o["name"], kind=o["kind"], wall=o["wall"], verts=obstacle_vertices(o["kind"], size),
                pos=(*o["xy"], base + half), quat=(np.cos(o["yaw"] / 2), 0, 0, np.sin(o["yaw"] / 2)))


def _walk_stream(r, params):
    # Pedestrian targets shared the layout generator with the initial sensor
    # packet. Consume the same noise draws without simulating sensors.
    r.normal(size=5)
    r.normal(size=72)
    r.random(72)
    r.random(np.count_nonzero(r.random(72) < params["lidar_spurious"]))
    if not params["depth_blackout"] and r.random() >= params["depth_drop"]:
        r.normal(size=288)
    r.normal()


class Pedestrians:
    def __init__(self, r, params, clear, start, hmap):
        self.rng = r
        self.free = clear > 0.5
        self.targets = np.argwhere(self.free)
        self.dyn, self.specs = [], []
        candidates = np.argwhere(clear > 0.6)
        for i in range(params["n_dyn"]):
            for _ in range(50):
                p = _point(candidates[r.integers(len(candidates))])
                if np.linalg.norm(p - start) > 2.5:
                    break
            z = float(TR.height_at(hmap, p[:1], p[1:])[0]) + 0.8
            self.dyn.append(dict(p=p, z=z, speed=r.uniform(*params["dyn_speed"]), attentive=r.random() < 0.5,
                                 target=p.copy(), v=np.zeros(2), wait=0.0))
            self.specs.append(dict(name=f"ped{i}", verts=obstacle_vertices("cylinder", (0.25, 0.8), 32), pos=(*p, z)))

    def step(self, dt, robot_xy):
        for o in self.dyn:
            o["v"] = np.zeros(2)
            if o["wait"] > 0:
                o["wait"] -= dt
                continue
            delta = o["target"] - o["p"]
            distance = np.linalg.norm(delta)
            if distance < 0.2:
                o["target"] = _point(self.targets[self.rng.integers(len(self.targets))])
                o["wait"] = self.rng.uniform(0, 2.0)
                continue
            v = delta / distance * o["speed"]
            rel = robot_xy - o["p"]
            if o["attentive"] and np.linalg.norm(rel) < 1.3 and rel @ v > 0:
                continue
            nxt = o["p"] + v * dt
            x, y = np.clip((nxt + ARENA) / GRID, 0, N - 1).astype(int)
            if self.free[y, x]:
                o["p"], o["v"] = nxt, v
            else:
                o["target"] = o["p"].copy()
        return np.array([[*o["p"], o["z"]] for o in self.dyn])


class Disturbance:
    """20 ms force/torque samples in world coordinates."""
    def __init__(self, seed):
        self.rng = np.random.default_rng(seed)
        self.gust = np.zeros(2)
        self.wind = 10 * np.array([np.cos(0.5), np.sin(0.5)])
        self.remaining = 0

    def step(self):
        r, dt = self.rng, 0.02
        if self.remaining <= 0 and r.random() < dt / 6:
            angle, magnitude = r.uniform(-np.pi, np.pi), r.uniform(50, 150)
            self.push = magnitude * np.array([np.cos(angle), np.sin(angle)])
            self.remaining = r.integers(3, 16)
            self.kick = r.uniform(-10, 10) if r.random() < 0.4 else 0.0
        self.gust += -self.gust * dt + 4 * np.sqrt(2 * dt) * r.normal(size=2)
        force = np.zeros(6)
        force[:2] = self.wind + self.gust
        if self.remaining > 0:
            force[:2] += self.push
            force[5] = self.kick
            self.remaining -= 1
        return force


def sample(scenario, seed):
    """Arguments for navworlds.World, using independent streams for geometry, terrain and loads."""
    r = np.random.default_rng(seed + 991)
    params = _parameters(r, (SCEN | EXTRA)[scenario])
    slope = params["slope"]
    direction = r.uniform(-np.pi, np.pi) if slope else 0.0
    ground = rough_ground(seed)
    obs, clear, start, goal, geo0 = _layout(r, params)
    kept = [o for o in obs if o["wall"] or r.random() >= params["map_stale"]]
    prior = dict(occ=_occupancy(kept), cell=GRID, origin=(-ARENA, -ARENA)) if params["map"] else None
    peds = Pedestrians(r, params, clear, start, ground) if params["n_dyn"] else None
    yaw = float(r.uniform(-np.pi, np.pi))
    faults = {k: params[k] for k in ("lidar_spurious", "depth_blackout", "depth_drop", "odom")}
    faults["lidar_sector"] = (r.uniform(-np.pi, np.pi), r.uniform(np.radians(30), np.radians(70))) if params["lidar_sector"] else None
    if peds:
        _walk_stream(r, params)
    return slope, direction, dict(statics=[_mesh(o, ground) for o in obs], start=start, yaw=yaw, goal=goal,
                                  hmap=ground, prior=prior, peds=peds, faults=faults, geo0=geo0, seed=seed,
                                  mu=0.7, payload=3.0, strength=0.9, tau_noise=0.03, disturb=Disturbance(seed + 5))
