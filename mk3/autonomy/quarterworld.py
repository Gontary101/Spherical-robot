"""
The quarter (demo/world/quarter.json) with the square (demo/campus.py) in MuJoCo, for the missions of play.py.

    w = Quarter(start=(x, y), yaw=0.0, fine=False)        # a World for simworld.Sim / KinSim
    w.prior                                               # the map the robot is given: walls, planting, kerbs, stairs, roads; nothing that may have
                                                          # been moved (chairs, cars, stalls, fences, pallets)
fine: every stone of the square is its own box and chairs, cones and the door can be pushed (full physics). Without it the square is level and all
furniture is fixed (planning tests).
"""
import hashlib
import json
import math
import os
import re
import sys

import numpy as np
from scipy import ndimage as ndi

import paths

DEMO = os.path.join(paths.MK3, "demo")
# campus inserts demo/world ahead of the Mk2 benchmark. Scope that edit
# so importing play first cannot replace sim/terrain.py with Blender code.
_original_paths = sys.path[:]
try:
    sys.path.insert(1, DEMO)
    import campus
    import layout as L
finally:
    sys.path[:] = _original_paths
    del _original_paths

GROUND = re.compile(r"^(street|kerb|gutter|patch|sett|pave|stair\d+(_t|_e)?$|square|ramp$)")
STONES = re.compile(r"^(sett\d|settjoint|pave\d|square\d)")
MOVED = re.compile(r"^(parked|car\d|van|stall|site_fence|pallets|container|chair|table|bike|board|wetsign|carton|parcel|crate|cone|trashbag|ball|stand|armchair|coffeetable|sign)")
D = 0.02                                                    # m, cells of the true ground


def cut(g, X, Y, Z):
    """What is left of a solid without the box X x Y x Z. For boxes parallel to the axes; along y also for bars (kerb edges) and pitched boxes."""
    p, s = g["pos"], g["size"]
    if g["type"] == "cylinder" and "quat" in g:
        r = [s[0], s[1], s[0]]
    elif g["type"] == "box" and g.get("pitch") and not any(g.get(k) for k in ("yaw", "roll", "quat")):
        c, n = abs(math.cos(g["pitch"])), abs(math.sin(g["pitch"]))
        r = [c * s[0] + n * s[2], s[1], n * s[0] + c * s[2]]
        if max(X[0] - p[0] + r[0], p[0] + r[0] - X[1], Z[0] - p[2] + r[2], p[2] + r[2] - Z[1]) > 0.03:              # (a lower corner may reach a little farther)
            raise ValueError(f"{g['name']} is pitched: only cuts through its whole section are possible")
    elif g["type"] == "box" and not any(g.get(k) for k in ("yaw", "pitch", "roll", "quat")):
        r = s
    else:
        raise ValueError(f"{g['name']} is not parallel to the axes")
    lo, hi = [a - b for a, b in zip(p, r)], [a + b for a, b in zip(p, r)]
    c = [(max(a, q[0]), min(b, q[1])) for a, b, q in zip(lo, hi, (X, Y, Z))]
    if g.get("pitch"):
        c[0], c[2] = (lo[0], hi[0]), (lo[2], hi[2])
    if any(b - a < 1e-6 for a, b in c):
        return [g]
    out = []
    for k in range(3):                                      # slabs before and behind the hole along x, then y, then z
        for a, b in ((lo[k], c[k][0]), (c[k][1], hi[k])):
            if b - a > 1e-6 and (k == 1 or not (g["type"] == "cylinder" or g.get("pitch"))):
                l_, h_ = list(lo), list(hi)
                l_[k], h_[k] = a, b
                q = [(v - u) / 2 for u, v in zip(l_, h_)]
                out.append(dict(g, name=f"{g['name']}_c{len(out)}", pos=[(u + v) / 2 for u, v in zip(l_, h_)], size=[s[0], q[1]] if g["type"] == "cylinder" else [s[0], q[1], s[2]] if g.get("pitch") else q))
        lo[k], hi[k] = c[k]
    return out


def box(name, x0, x1, y0, y1, z0, z1, mat="granite", **k):
    return dict(name=name, type="box", pos=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], size=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], mat=mat, solid=True, **k)


def geometry(q, fine):
    """All fixed and loose solids: (geoms, names of those that are ground)."""
    own = [dict(g, solid=True) for g in q["solids"]]
    names = {g["name"] for g in own} | set(q["replaces"])
    G = [g for g in campus.geoms() if g["name"] not in names and g["solid"]]
    if not fine:                                            # the beds under the stones come up to their nominal height
        G = [dict(g) for g in G if not STONES.match(g["name"])]
        for g in G:
            z = {"pavement": L.Z1, "sett_bed": L.Z1, "square_a": L.Z2, "square_b": L.Z2, "square_c": L.Z2}.get(g["name"])
            if z:
                g["pos"], g["size"] = list(g["pos"]), list(g["size"])
                d = z - g["pos"][2] - g["size"][2]
                g["pos"][2] += d / 2
                g["size"][2] += d / 2
            g.pop("dyn", None)
    for c in q["cuts"]:                                     # what stands in the new ways is taken out of the square
        r = re.compile(c["names"])
        G = [p for g in G for p in (cut(g, c["x"], c["y"], c["z"]) if r.match(g["name"]) else [g])]
    ground = {g["name"] for g in own if g.get("kind") == "ground"} | {g["name"] for g in G if GROUND.match(g["name"])}
    return G + own, ground


def _axes(g):
    w, x, y, z = campus.quat(g)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def top(g, x, y, least=0.0):
    """(inside, height) of the upper face of a box at points; of its upright bounding box for other shapes. least: half width that thin things get, so
    that a pane does not fall between two points."""
    p, R = np.array(g["pos"]), _axes(g)
    if g["type"] != "box":
        s = g["size"]
        r = [s[0]] * 3 if g["type"] == "sphere" else np.abs(R[:, 2]) * s[1] + s[0] * (np.sqrt(np.maximum(1 - R[:, 2] ** 2, 0)) if g["type"] == "cylinder" else 1.0)
        return (np.abs(x - p[0]) <= max(r[0], least)) & (np.abs(y - p[1]) <= max(r[1], least)), np.full(np.shape(x), p[2] + r[2]), p[2] - r[2]
    k = int(np.argmax(np.abs(R[2])))                        # the axis that is most upright
    n = R[:, k] * np.sign(R[2, k])
    h = g["size"][k]
    z = p[2] + h * n[2] - (n[0] * (x - p[0] - h * n[0]) + n[1] * (y - p[1] - h * n[1])) / n[2]
    q = np.stack([x - p[0], y - p[1], z - p[2]], -1) @ R
    a, b = [i for i in range(3) if i != k]
    return (np.abs(q[..., a]) <= max(g["size"][a], least) + 1e-9) & (np.abs(q[..., b]) <= max(g["size"][b], least) + 1e-9), z, float(p[2] - np.abs(R[2]) @ g["size"])


def fingerprint(G, q):
    """Two recordings belong to the same world when this is the same."""
    return hashlib.sha1((repr([(g["name"], g["type"], np.round(g["pos"], 4).tolist(), np.round(g["size"], 4).tolist()) for g in G]) + json.dumps(q["heightfield"])).encode()).hexdigest()[:12]


def hands_off(r):
    """What is moved by hand (people, cars, the barrier) meets the robot, but not the loose things: it would push them with any force, and one that
    sleeps cannot be touched far from the robot, where model.Tread does not wake it (a car that grazes a cone stopped the simulation)."""
    m = r.m
    solid = (m.geom_contype | m.geom_conaffinity) > 0
    hand = solid & (m.body_mocapid[m.geom_bodyid] >= 0)
    m.geom_contype[hand], m.geom_conaffinity[hand] = 0, 2
    m.geom_contype[solid & (m.body_rootid[m.geom_bodyid] == m.body_rootid[r.bid["base"]])] |= 2
    for of, by in ((m.geom_contype, m.body_contype), (m.geom_conaffinity, m.body_conaffinity)):        # (MuJoCo looks at the bodies' first)
        by[:] = 0
        np.bitwise_or.at(by, m.geom_bodyid, of)
    return r


class Quarter:
    """What simworld.Sim wants to know about a world, for the whole quarter."""

    def __init__(self, start, yaw, fine=False, actors=None, seed=0, mu=0.8, cargo=0.001, moved=None):
        self.q = q = json.load(open(os.path.join(DEMO, "world", "quarter.json")))
        self.name, self.start, self.yaw, self.goal = "quarter", np.asarray(start, float), yaw, np.asarray(start, float)
        self.mu, self.payload, self.seed, self.fine = mu, cargo, seed, fine
        self.Rs, self.strength, self.tau_noise, self.disturb, self.geo0 = np.eye(3), 1.0, 0.0, None, None
        self.faults = dict(lidar_sector=None, lidar_spurious=0.0, depth_blackout=False, depth_drop=0.0, odom="lio")
        self.G, self.ground_names = geometry(q, fine)
        self.steps = [1]                                    # (there are edges: the tyres' shoulders are watched)
        fixed = [g for g in self.G if not g.get("dyn")]
        self.loose = {g["name"] for g in self.G if g.get("dyn")}
        h = q["heightfield"]
        self.park = np.array(h["z"], np.float32).reshape(h["nx"], h["ny"])                       # [x, y]
        self._raster([g for g in fixed if g["name"] in self.ground_names])
        self.ground_names |= {g["name"] for g in fixed if g["type"] == "box" and g["size"][2] <= 0.002 and _axes(g)[2, 2] > 0.999
                              and abs(g["pos"][2] + g["size"][2] - float(self.ground(*g["pos"][:2]))) < 0.006}         # plates let into the floor
        self.statics = [dict(name=g["name"]) for g in self.G if g["name"] not in self.ground_names]
        self.prior = self._survey([g for g in fixed if g["name"] not in self.ground_names])
        for g in self.G:                                    # things that stand elsewhere than on the map: {start of the name: (dx, dy)}
            for k, v in (moved or {}).items():
                if g["name"].startswith(k):
                    g["pos"] = [g["pos"][0] + v[0], g["pos"][1] + v[1], *g["pos"][2:]]
        self.peds = actors
        self.ped_names = [a["name"] for a in actors.specs] if actors else []

    # ---------------------------------------------------------------- truth
    def _raster(self, ground):
        q = self.q
        self.o = np.array([q["outline"][0], q["outline"][2]])
        nx, ny = [int(round((q["outline"][i + 1] - q["outline"][i]) / D)) for i in (0, 2)]
        H = np.full((ny, nx), -1.0, np.float32)
        h = q["heightfield"]
        i0, j0 = int(round((h["y0"] - self.o[1]) / D)), int(round((h["x0"] - self.o[0]) / D))
        n = int(round(h["d"] / D))
        y, x = np.meshgrid((np.arange((h["ny"] - 1) * n) + 0.5) / n, (np.arange((h["nx"] - 1) * n) + 0.5) / n, indexing="ij")
        z = ndi.map_coordinates(self.park, [x.ravel(), y.ravel()], order=1).reshape(x.shape)
        H[i0:i0 + z.shape[0], j0:j0 + z.shape[1]] = z[:ny - i0, :nx - j0]
        for g in ground:
            w, x, y = self._window(g, H.shape)
            if x.size:
                k, z, _ = top(g, x, y)
                H[w] = np.where(k, np.maximum(H[w], z), H[w])
        self.H = H

    def _window(self, g, shape, d=D):
        r = np.abs(_axes(g)) @ g["size"] if g["type"] == "box" else np.full(3, sum(g["size"]))
        i, j = [slice(max(int((g["pos"][k] - r[k] - self.o[k]) / d), 0), max(min(int((g["pos"][k] + r[k] - self.o[k]) / d) + 2, shape[1 - k]), 0)) for k in (1, 0)]
        x, y = np.meshgrid(self.o[0] + (np.arange(j.start, max(j.stop, j.start)) + 0.5) * d, self.o[1] + (np.arange(i.start, max(i.stop, i.start)) + 0.5) * d)
        return (slice(i.start, max(i.stop, i.start)), slice(j.start, max(j.stop, j.start))), x, y

    def ground(self, x, y):
        i = np.floor((np.asarray(y, float) - self.o[1]) / D).astype(int).clip(0, self.H.shape[0] - 1)
        j = np.floor((np.asarray(x, float) - self.o[0]) / D).astype(int).clip(0, self.H.shape[1] - 1)
        return self.H[i, j].astype(float)

    def to_world(self, p):
        return np.asarray(p)

    to_plane = to_world

    # ---------------------------------------------------------------- the map the robot is given
    def _survey(self, solid, c=0.1):
        n = int(round(c / D))
        H = self.H
        ny, nx = H.shape[0] // n, H.shape[1] // n
        blk = lambda a: a[:ny * n, :nx * n].reshape(ny, n, nx, n)  # noqa: E731
        jump = np.zeros_like(H)                             # change of height over 60 mm that the slope around does not explain
        for ax in (0, 1):
            d = np.abs(ndi.correlate1d(H, [-1, 0, 0, 1], ax))
            jump = np.maximum(jump, d - 3 * D * math.tan(math.radians(20)))
        step = blk(jump).max((1, 3))
        occ = (blk(H).min((1, 3)) < -0.5) | (step > 0.20)
        low = blk(H).mean((1, 3))
        gy, gx = np.gradient(ndi.uniform_filter(low, 3), c)
        occ |= (np.hypot(gx, gy) > math.tan(math.radians(20))) & (step < 0.05)
        # small ramps, up to 60 mm on flanks of 8 to 20 deg: the robot's own sensors smear so low a rise over 0.3 m and see an edge; only this survey (2 cm) tells
        f = np.hypot(*[np.maximum(np.abs(ndi.correlate1d(H, [-1, 0, 0, 1], ax)) / (3 * D) - math.tan(math.radians(4)), 0) for ax in (0, 1)])
        rise = blk(ndi.maximum_filter(H, 15)).max((1, 3)) - blk(ndi.minimum_filter(H, 15)).min((1, 3))
        ramp = (blk((f > math.tan(math.radians(4))) & (f < math.tan(math.radians(17)))).mean((1, 3)) > 0.5) & (rise > 0.030) & (rise < 0.075)
        ramp = ndi.binary_dilation(ndi.binary_opening(ndi.binary_closing(ramp, np.ones((5, 5))), np.ones((3, 3))), iterations=2) & ~ndi.binary_dilation(step > 0.034, iterations=3)
        flight = np.zeros_like(occ)                         # one step after another: stairs
        for ax in (0, 1):
            e = step > 0.06
            for k in range(3, 8):
                a = np.zeros_like(e)
                s = [slice(None)] * 2
                s[ax] = slice(0, e.shape[ax] - k)
                t = [slice(None)] * 2
                t[ax] = slice(k, None)
                m = np.abs(low[tuple(t)] - low[tuple(s)]) > 0.2
                a[tuple(s)] = e[tuple(s)] & e[tuple(t)] & m
                flight |= a
                a[:] = False
                a[tuple(t)] = e[tuple(s)] & e[tuple(t)] & m
                flight |= a
        flight = ndi.binary_closing(flight, np.ones((5, 5)))
        occ |= flight
        for g in solid:
            if MOVED.match(g["name"]):
                continue
            w, x, y = self._window(g, occ.shape, c)
            if x.size:
                k, z, b = top(g, x, y, c / 2)
                occ[w] |= k & (z > low[w] + 0.205) & (b < low[w] + 0.80)
        Z = self.q["zebra"]
        x, y = self.o[0] + (np.arange(nx) + 0.5) * c, self.o[1] + (np.arange(ny) + 0.5) * c
        road = (x[None, :] > L.X_OPP - 0.3) & (x[None, :] < L.X_KERB + 0.3) & (np.abs(y[:, None] - Z["y"]) > Z["w"] / 2 - 0.3)
        my, mx = [ndi.uniform_filter(ndi.median_filter(np.clip(q, -0.4, 0.4), 5), 7) for q in np.gradient(low, c)]          # mean over 0.7 m, kerbs left out
        ramp &= ~ndi.binary_dilation(np.hypot(mx, my) > math.tan(math.radians(5)), iterations=8)                               # long slopes are no small ramps
        way = np.zeros(ramp.shape, np.float32)              # their direction, modulo 180 deg: they are crossed straight
        lab, k = ndi.label(ramp & ~occ)
        for q in range(1, k + 1):
            m = lab == q
            way[m] = 0.5 * math.atan2(2 * float((gx * gy)[m].sum()), float((gx * gx - gy * gy)[m].sum()))
        return dict(ramp_way=way, grade=np.stack([mx, my]).astype(np.float32), occ=occ, step=np.where(occ, 0, np.where(step > 0.034, step, 0)).astype(np.float32), cell=c, origin=tuple(self.o), closed=road, stairs=flight, ramp=ramp & ~occ, h=low.astype(np.float32),
                    roads=[dict(name="Main street", x=(L.X_OPP, L.X_KERB), y=(Z["y"] - Z["w"] / 2, Z["y"] + Z["w"] / 2), lane=(-2.0, 0.7))])

    # ---------------------------------------------------------------- MuJoCo
    def model(self, M, visual):
        """The robot in this world: sim.model.Robot, or in the fine world campus.robot()'s with loose things that sink into nothing."""
        h = self.q["heightfield"]
        z = self.park.T
        lo, hi = float(z.min()), float(z.max())
        sx, sy = (h["nx"] - 1) * h["d"] / 2, (h["ny"] - 1) * h["d"] / 2
        self.hdata = ((z - lo) / (hi - lo)).astype(np.float32)
        assets = f'<hfield name="park" nrow="{h["ny"]}" ncol="{h["nx"]}" size="{sx} {sy} {hi - lo:.6f} 0.5"/>'
        fr = f'friction="{self.mu} 0.012 0.0006" condim="6"'
        world = campus.xml(self.G, self.mu, "fixed") + f'\n<geom name="park" type="hfield" hfield="park" pos="{h["x0"] + sx} {h["y0"] + sy} {lo:.6f}" {fr}/>'
        for a in self.peds.specs if self.peds else ():
            world += f'\n<body name="{a["name"]}" mocap="true" pos="{campus._fmt(a["pos"])}"><geom name="{a["name"]}" type="{a["type"]}" size="{campus._fmt(a["size"])}"/></body>'
        if not self.fine:
            return M.Robot(M.build_xml(world, assets, mu=self.mu, payload=self.payload, floor=False, visual=visual))

        def whole(G, mu, **kw):
            s = M.build_xml(world, assets, mu=mu, floor=False, **kw)
            i = s.rindex("</worldbody>")
            s = s[:i] + campus.xml(G, mu, "loose") + "\n" + s[i:]
            i = s.rindex("</mujoco>")
            return s[:i] + '<option><flag sleep="enable"/></option>\n' + s[i:]
        if not hasattr(M, "Tread"):                         # control's c5 steps with mj_step, which wakes what is touched by itself
            M.Tread = type("Tread", (), dict(__init__=lambda self, m, d: None))
        was, campus.robot_xml = campus.robot_xml, whole     # (robot() has no way in for a height field and for people)
        try:
            return hands_off(campus.robot(self.G, self.mu, payload=self.payload, visual=visual))
        finally:
            campus.robot_xml = was
