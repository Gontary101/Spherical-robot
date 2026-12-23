"""How the robot is drawn apart in the shot `inside`: in the order and in the directions in which it really comes apart (mk3/out/sequence.json, proven by cad/sequence.py), so that
no part goes through another one.

    python3 tools/draw_apart.py write      LAYOUT below -> ways.json (read by filmspec.explode_offset)
    python3 tools/draw_apart.py parts .002 "computer|console"      a quick look while working on LAYOUT: without screws, coarser, only these groups against everything
    python3 tools/draw_apart.py mend       only the last part of write: screws that go through other screws find another way
    python3 tools/draw_apart.py check      every pair of parts all the way, in steps of 1.5 mm: prints who goes through whom; exit 1 if any does

What is one piece in reality moves as one piece (GROUPS) and opens only when it hangs free (OPEN). The robot is built like a sandwich across its axle: along the axle whatever comes
off first goes farthest, all at the same time, so nothing there can catch up with anything. A new part of the CAD that is in no group stops the program."""
import json
import multiprocessing
import os
import pickle
import re
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__)); FILM = os.path.dirname(HERE); sys.path.insert(0, FILM)
import apart  # noqa: E402
import filmspec as FS  # noqa: E402
import pierce  # noqa: E402

H, DEEP, REACH, FEW, LIMIT, THREAD = .002, .0004, .002, 5, .00015, .00035          # m: cell; how far behind a surface counts; how far from it is looked; so many points must be behind it; thin sheets: how far an edge may come out behind a face; a screw in its insert (the CAD draws an M3 thread, 0.31 mm deep, as a full bar)
Y, OUT, LATE = (.08, .52), (.35, .5), (.6, .4); FIRST = [(0, .1), (.38, .14), (.5, .1), (.6, .15)]      # when (start, length, of the whole movement): along the axle; what then has room to leave between the wheels; what opens at the end

# group: parts, moves. s: 1 on the left, -1 on the right side; the first pattern that fits counts
LR = lambda s, left, right: (0, left if s > 0 else -right, 0, *Y)      # along the axle; the left half goes further, because the camera looks from there: the ring and the drives stand free between the plates
GROUPS = [
    ("cap", r"cap_[LR]", lambda s: [(0, 1.17 * s, 0, *Y)]),
    ("ring", r"white_ring.*", lambda s: [(0, 1.07 * s, 0, *Y)]),
    ("plug", r"plug_[LR]", lambda s: [LR(s, .96, .93)]),
    ("tyre", r"(side_pad|crown_pad|shell)\d.*", lambda s: [LR(s, .77, .70)]),
    ("disc", r"(disc|star|web\d)_.*", lambda s: [LR(s, .68, .60)]),
    ("edge", r"(edge_ring|stop_strip\d|seam\d)_.*", lambda s: [LR(s, .57, .47)]),
    ("shaft", r"shaft_[LR]", lambda s: [LR(s, .62, .53)]),
    ("hub", r"(hub|bearing\d|circlip|shim\d|snout|vring)_[LR]", lambda s: [LR(s, .43, .33)]),
    ("pack", r"(pack_(floor|window|frame|fuse)|strips_(in|out)|bms|holder_(in|out)|cells|cell_ends|lead0|lead1)_[LR]", lambda s: [LR(s, .38, .22), (0, 0, -.24, *LATE)]),
    ("computer", r"comp_.*|orin_nx|nx_pad|heat_block|j401|carrier|plugs.*|amp.*|router|reg5.*|coil_drv.*|can_(if|lead)\d.*|ant_plugs|ant_lead|gland_.|usb.*_lead|usb_can\d|eth_lead|patch|dc_lead|cam_[FR]|loom_[FR]_L|(motor|battery)_plus_L|guard_L|comb[23]_L", lambda s: [(0, .38, 0, *Y)]),
    ("wiring", r"led_drv\d.*|cradle_.|sbs_.*|ptc_12v.*|comb\d_.|tray_.*|wago_.*|dcdc\d+.*|guard_.|dc_fuse\d.*|brake_res|bus_cap|clamp.*|relay_.*|rc_.*|precharge|contactor.*|loom_[FR]_R|tail_.*|(minus|motor_plus|battery_plus|pack_plus|pack_minus)_[LR]", lambda s: [LR(s, .285, .125)]),
    ("half", r"plate_[LR]|drive_[LR]|led_line_[LR]|rim_arch_[LR]|arm_(stop_(post|cup)_.1|detent_pin_..)|arm_trunnion_.|grommet_.*|arm_(act|ring)_.", lambda s: [LR(s, .26, .10)]),
    ("drawer", r"drawer_[FR]|cargo_label_[FR]", lambda x: [(.30 if x > 0 else -.13, 0, 0, .2, .6)]),
    ("drawer face", r"drawer_face_[FR]|latch.*", lambda x: [(.30 if x > 0 else -.13, 0, 0, .2, .6), (.09 * x, 0, 0, *LATE)]),
    ("belt panel", r"belt_panel_[FR]|cam_(plug|window)_[FR]|camera_.*|light_(lens|pcb)_.*|speaker_[FR]|power_button|charge_socket|lte_ant|wifi_ant\d", lambda x: [(.24 * x, 0, 0, *OUT), (0, 0, .02, .42, .3)]),      # and up a little: its lower lip passes over the screws of the drawer's face
    ("arm", r"arm_.*|tip_.*|skate_.*|omni_.*", lambda s: [LR(s, .246, .086), (0, 0, .32, .55, .45)]),
    ("console", r"console_lid|estop.*|out_.*|usb_port", lambda x: [(.135, 0, .21, .45, .35), (.08, 0, 0, .7, .3)]),
    ("bay lid", r"bay_lid|cargo_label_bay", lambda x: [(0, 0, .30, .4, .5)]),
    ("mast", r"mast_.*|lidar.*|rod_[LR]|rack|pinion|bushing_..|guide_block|servo|servo_clip|cable_clip|bay_F|eth_switch|servo_if.*|harness_bay|bulkhead_F|imu_lead", lambda x: [(0, 0, .22, .57, .43)]),      # the bulkhead hangs on the screws of the bay: the lidar's cable stands in front of two of them; the lead of the IMU runs through a closed window of the bulkhead
    ("drive ring", r"drive_ring", lambda x: [(0, -.03, 0, *Y)]),   # makes room for the lead of the IMU
    ("tray below", r"belly_pan|slide_tape_[FR]", lambda x: [(0, 0, -.12, *LATE)]),
    ("middle", r"deck|bulkhead_R|imu.*|harness_[FR]|bay_R|cam_lead_[FR]", lambda x: []),
]
# what a group opens into once it hangs free: added to the moves of the group
OPEN = [
    (r"comp_(cover|gasket)", lambda s: (0, .22, 0)), (r"plugs_top|ant_plugs", lambda s: (0, .12, 0)), (r"amp.*|comp_fan|router|reg5.*|coil_drv.*", lambda s: (0, .10, 0)),
    # the other boards stay in their tray: the aerial's lead runs over them and through a closed hole in its rim, so in reality it has to be bent aside first
    (r"pack_window_.", lambda s: (0, .15 * s, 0)), (r"strips_out_.", lambda s: (0, .075 * s, 0)), (r"pack_frame_.|lead[01]_.", lambda s: (0, .11 * s, 0)), (r"holder_out_.", lambda s: (0, .05 * s, 0)),
    (r"holder_in_.", lambda s: (0, -.03 * s, 0)), (r"bms_.|pack_fuse_.", lambda s: (0, -.055 * s, 0)), (r"strips_in_.", lambda s: (0, -.075 * s, 0)), (r"pack_floor_.", lambda s: (0, -.11 * s, 0)),
    (r"rim_arch_.", lambda s: (0, .03 * s, .10)), (r"drive_[LR]", lambda s: (0, -.215 if s > 0 else .008, 0)), (r"(star|web\d)_.*", lambda s: (0, .05 * s, 0)),
]
FRONT = {"power_button": 1, "charge_socket": -1, "lte_ant": -1, "wifi_ant0": -1, "wifi_ant1": -1, "speaker_F": 1, "speaker_R": -1}


def layout(names, centre):
    """{part: moves}, {part: group}"""
    W, G = {}, {}
    for n in names:
        g = next((g for g in GROUPS if re.fullmatch(g[1], n)), None)
        if not g: raise SystemExit(f"{n} is in no group: GROUPS in tools/draw_apart.py")
        side = 1 if centre[n][1] > 0 else -1
        if re.fullmatch(r"(arm|tip|skate|omni)_.*", n) and "_F" in n: side = -1 if re.fullmatch(r"arm_(act|ring)_.", n) else 1
        elif re.fullmatch(r"(arm|tip|skate|omni)_.*", n): side = 1 if re.fullmatch(r"arm_(act|ring)_.", n) else -1
        x = FRONT.get(n) or (1 if centre[n][0] > 0 else -1); long_ = g[0] in ("drawer", "drawer face", "belt panel")
        o = next((m(side) for p, m in OPEN if re.fullmatch(p, n)), None)
        W[n], G[n] = [list(m) for m in g[2](x if long_ else side)] + ([[*o, *LATE]] if o else []), f"{g[0]} {'F' if x > 0 else 'R'}" if long_ else f"{g[0]} {'L' if side > 0 else 'R'}" if g[0] in ("cap", "ring", "plug", "tyre", "disc", "edge", "shaft", "hub", "pack", "wiring", "half", "arm") else g[0]
    return W, G


class Part:
    def __init__(self, name, tri, turn, meta, rng):
        self.name, self.R, self.meta = name, turn, meta; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); a = np.linalg.norm(n, axis=1); tri, n, a = tri[a > 0], n[a > 0], a[a > 0]; n /= a[:, None]

        def spread(step, least, most):
            k = int(np.clip(a.sum() / 2 / step ** 2 * 1.5, least, most)); f = rng.choice(len(a), k, p=a / a.sum()); u, v = rng.random((2, k)); s = u + v > 1; u[s], v[s] = 1 - u[s], 1 - v[s]
            return tri[f, 0] + u[:, None] * (tri[f, 1] - tri[f, 0]) + v[:, None] * (tri[f, 2] - tri[f, 0]), n[f]
        self.tri = tri; self.closed = closed(tri); self.p, _ = spread(.001, 250, 2000 if "#" in name else 15000) if "#" in name or a.sum() < .02 else spread(.0025, 80, 30000);      # small and thin things closer: a lead through a sheet is a spot of 7 mm2
        self.q, self.n = spread(.0008, 400, 500000); self.lo, self.hi = tri.min((0, 1)), tri.max((0, 1)); self.tree = None
        self.o = self.lo - 2 * H; self.shape = np.ceil((self.hi - self.lo) / H).astype(int) + 5; self.grid = np.zeros(self.shape, bool); c = ((self.q - self.o) / H).astype(int)
        for d in np.array(np.meshgrid(*[(-1, 0, 1)] * 3)).reshape(3, -1).T: self.grid[tuple(np.clip(c + d, 0, self.shape - 1).T)] = True

    def behind(self, p):
        """Those of these points that lie behind the surface, inside the material."""
        c = ((p - self.o) / H).astype(int); m = ((c >= 0) & (c < self.shape)).all(1); m[m] = self.grid[tuple(c[m].T)]
        if m.sum() < FEW: return p[:0]
        if self.tree is None: self.tree = cKDTree(self.q)
        p = p[m]; d, i = self.tree.query(p, distance_upper_bound=REACH); k = np.isfinite(d); d, i, p = d[k], i[k], p[k]; s = ((p - self.q[i]) * self.n[i]).sum(1)
        return p[(s < -DEEP) & (-s > .7 * d)]


def closed(tri):
    """Is every edge shared by an even number of triangles?  Then inside() is exact."""
    _, i = np.unique(tri.reshape(-1, 3).round(6), axis=0, return_inverse=True); f = i.reshape(-1, 3); f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    e = np.sort(np.vstack([f[:, :2], f[:, 1:], f[:, ::2]]), 1); return bool((np.unique(e, axis=0, return_counts=True)[1] % 2 == 0).all())


def inside(p, tri):
    """Which points are inside the solid (solid angle of its whole surface)."""
    o = []
    for x in p:
        a, b, c = tri[:, 0] - x, tri[:, 1] - x, tri[:, 2] - x; la, lb, lc = (np.sqrt((v * v).sum(1)) for v in (a, b, c))
        o.append(np.arctan2((a * np.cross(b, c)).sum(1), la * lb * lc + (a * b).sum(1) * lc + (b * c).sum(1) * la + (c * a).sum(1) * lb).sum() / (2 * np.pi))
    return np.abs(np.array(o)) > .5


def deep(a, b, rel, exact=False):
    """a stands `rel` away from its home, b at home: points of each inside the other. exact: every point found is looked at again (sampled if there are many)."""
    lo, hi = np.maximum(a.lo + rel, b.lo) - H, np.minimum(a.hi + rel, b.hi) + H
    if (lo >= hi).any(): return 0
    p = a.p + rel; p = p[((p > lo) & (p < hi)).all(1)]; q = b.p[((b.p > lo) & (b.p < hi)).all(1)] - rel; n = 0
    for x, y in ((p, b), (q, a)):
        x = y.behind(x) if len(x) else x; k = max(1, len(x) // 60); n += int(k * inside(x[::k], y.tri).sum()) if exact and y.closed and len(x) else len(x)
    return n


ROBOT = None


def turned(tri):
    """The axis of a turned part: seen along it, its surfaces look the same all round, so two of the three moments of their directions are equal."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); l = np.linalg.norm(n, axis=1); n = n[l > 0] / np.sqrt(l[l > 0])[:, None]; m, v = np.linalg.eigh(n.T @ n); return v[:, 0] if m[1] - m[0] > m[2] - m[1] else v[:, 2]


def touch(a, b, near=.001):
    if ((a.hi + near < b.lo) | (b.hi + near < a.lo)).any(): return False
    if b.tree is None: b.tree = cKDTree(b.q)
    return int((b.tree.query(a.p, distance_upper_bound=near)[0] < near).sum()) > 3


def _job(x): return x[0], getattr(ROBOT, x[1])(*x[2:])


class Robot:
    def __init__(self):
        F = FS.film(); s = FS.shot(F, "inside"); r = FS.shot_rec(s); t = float(FS.rec_time(F, s, 0)); rng = np.random.default_rng(0); path = os.path.join(FS.ROBOT, "robot.glb"); N = json.load(open(os.path.join(FS.ROBOT, "robot.json")))["nodes"]
        self.parts = {}
        for name, tri in sorted(apart.meshes(path, triangles=True).items()):
            m = N[name]; p, q = FS.pose(r["B"].get(m["body"], r["B"]["base"]), r["hz"], t); w, x, y, z = q / np.linalg.norm(q)
            R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
            for n, t_ in screws(name, tri) if name.startswith("fasteners") else [(name, tri)]: self.parts[n] = Part(n, (t_ - np.array(r["home"].get(m["body"], [0, 0, 0]))) @ R.T + p, R, m, rng)
        self.names = [n for n in self.parts if "#" not in n]; self.screws = [n for n in self.parts if "#" in n]; self.home = {}; self.X = np.linspace(0, 1, 41)
        self.centre = {n: N[n]["centre"] for n in self.names}; self.W, self.G = layout(self.names, self.centre)

    def hold(self, n, also=()):
        """A screw: the way that it can take without going through anything. It rides with one of the parts it sits in, or first leaves along its own axis. also: other screws that count as well."""
        c = self.parts[n]; near = next(x for d in (.001, .003, .01, 1.0) if (x := [m for m in self.names if touch(c, self.parts[m], d)])); best = None; ax = turned(c.tri) @ c.R; L = float(np.ptp(c.q @ c.R @ ax)) + .004
        ride = list({json.dumps(self.W[m]): self.W[m] for m in sorted(near, key=lambda m: -max(np.abs(FS.along(self.W[m], 1.0))))}.values()); side = 1 if sum(self.centre[m][1] for m in near) > 0 else -1
        own = [[[*(k * L * ax).round(4).tolist(), *w]] for w in FIRST for k in (1, -1)]; far = [[[0, side * v, 0, *Y]] for v in (.17, .3, .36, .43, .5, .56, .65, .8, .9)]      # far: on its own along the axle, before the parts it holds
        for own, ways in [([], ride), ([], far), *((o, ride) for o in own)]:
            for w in ways:
                A = self.path(n, w + own); bad = []
                for m in [*near, *also, *(m for m in self.names if m not in near)]:
                    if (c := self.pair(n, m, A, self.P[m], .003, True)[0]): bad.append((c, m))
                    elif self.cut(n, m, A, self.P[m], True)[0]: bad.append((1, m))
                    if best and len(bad) > best[0][0]: break    # not better than the best so far
                k = (len(bad), sum(b[0] for b in bad), len(own))
                if best is None or k < best[0]: best = (k, w + own, bad)
                if not bad: return best
        return best

    def path(self, n, w=None): return np.array([FS.along(self.W[n] if w is None else w, x) for x in self.X]) @ self.parts[n].R.T

    def slack(self, n):
        """What two parts overlap at home already (threads, press fits, as the CAD draws them) does not count, nor the chance in counting it: the points on the surfaces are random."""
        return int(1.3 * n + 2 * n ** .5)

    def pair(self, a, b, A, B, step, first_=False):
        """Worst count on the common way, and the first and last moment. A, B: where both are at the moments self.X. first_: the first moment is enough."""
        a_, b_ = self.parts[a], self.parts[b]; rel = A - B; lo, hi = b_.lo - a_.hi, b_.hi - a_.lo                     # their boxes meet while rel is between these
        if ((rel.max(0) < lo) | (rel.min(0) > hi)).any(): return 0, 0, 0, 0
        k = (a, b)
        if k not in self.home: self.home[k] = deep(a_, b_, np.zeros(3))
        worst, first, last, much = 0, 1.0, 0.0, 0
        for i in range(len(rel) - 1):
            d = rel[i + 1] - rel[i]; n = max(1, int(np.ceil(np.linalg.norm(d) / (step if np.linalg.norm(rel[i]) > .006 else .001))))      # finer where they leave each other
            if ((np.maximum(rel[i], rel[i + 1]) < lo) | (np.minimum(rel[i], rel[i + 1]) > hi)).any() or not np.abs(d).any(): continue
            for j in range(1, n + 1):
                e = rel[i] + d * j / n
                if (e < lo).any() or (e > hi).any() or np.abs(e).max() < .0008: continue
                c = deep(a_, b_, e) - self.slack(self.home[k])
                if c >= FEW:
                    if (k, 1) not in self.home: self.home[k, 1] = deep(a_, b_, np.zeros(3), True)
                    c = deep(a_, b_, e, True) - self.slack(self.home[k, 1])
                if c >= FEW and first_: return c, self.X[i], self.X[i], 1
                if c >= FEW: worst = max(worst, c); x = self.X[i] + (self.X[i + 1] - self.X[i]) * j / n; first, last = min(first, x), max(last, x); much += 1
        return worst, first, last, much

    def row(self, i, P, step):
        P = self.P; N = [*self.names, *self.screws]; a = N[i]; return [((a, b), c) for b in N[i + 1:] if (not self.only or any(re.fullmatch(self.only, self.G.get(x, "screw")) for x in (a, b))) and (c := self.pair(a, b, P[a], P[b], step))[0]]

    def cut(self, a, b, A, B, stop=False):
        """Triangles against triangles, in steps that jump over nothing (pierce.glide): sees thin sheets, which have no points inside. How deep (m), when, how deep at home already: twice that is allowed, because the CAD draws threads and bought parts so."""
        a_, b_ = self.parts[a], self.parts[b]; rel = A - B; l = np.linalg.norm(rel, axis=1)
        if l.max() < 1e-6 or ((rel.max(0) < b_.lo - a_.hi) | (rel.min(0) > b_.hi - a_.lo)).any(): return 0, 0, 0
        for x in (a_, b_): x.surface = getattr(x, "surface", None) or pierce.Surface(x.tri)
        d = rel[l > 1e-6][0]; home = pierce.glide(a_.surface, b_.surface, np.array([0 * d, d / np.linalg.norm(d) * 5e-5]), least=1e-5)[0]; most = max(LIMIT, 2 * home, THREAD * (("brass" in a) != ("brass" in b) and "#" in a and "#" in b))
        z, at, u = pierce.glide(a_.surface, b_.surface, rel, enough=most, stop=stop); return (z, u, home) if z > most else (0, 0, 0)

    def sheet(self, i):
        """Part i against every other one."""
        N = [*self.names, *self.screws]; a = N[i]; o = [((a, b), self.cut(a, b, self.P[a], self.P[b])) for b in N[i + 1:] if not self.only or any(re.fullmatch(self.only, self.G.get(x, "screw")) for x in (a, b))]
        return [((a, b), (f"{1e3 * z:.2f} mm (at home {1e3 * h:.2f})", u, u)) for (a, b), (z, u, h) in o if z]

    def all(self, step):
        """Everybody against everybody, in both ways of looking: points behind surfaces, and edges through faces."""
        self.P = {n: self.path(n) for n in [*self.names, *self.screws]}; J = range(len(self.P)); o = {k: (f"{c[0]} points", *c[1:3]) for r in self.run("row", [(i, None, step) for i in J]) for k, c in r}
        for k, c in (x for r in self.run("sheet", [(i,) for i in J]) for x in r): o[k] = (c[0] + (" and " + o[k][0] if k in o else ""), *c[1:])
        return o

    def run(self, what, jobs):
        global ROBOT
        for p in self.parts.values():                             # once, here: each process would make its own otherwise, gigabytes together
            p.tree = p.tree or cKDTree(p.q)
            if what != "row" and not getattr(p, "surface", None): p.surface = pierce.Surface(p.tri); pierce.solid(p.surface)
        ROBOT = self                                              # the processes take over everything as it stands now
        with ProcessPoolExecutor(int(os.environ.get("JOBS", os.cpu_count())), multiprocessing.get_context("fork")) as pool:      # not Pool: that one waits for ever when the system has killed a process for memory; this one stops with an error
            o, t = [None] * len(jobs), time.time()
            for k, f in enumerate(as_completed([pool.submit(_job, (i, what, *j)) for i, j in enumerate(jobs)]), 1):
                i, o_ = f.result(); o[i] = o_
                if time.time() - t > 60: print(f"  {what} {k} of {len(jobs)}", flush=True); t = time.time()
            return o



def keep_(w):
    """One line for each part, so that git shows what changed."""
    json.dump(w["proof"], sys.stdout) if "proof" in w else None; print(flush=True)
    open(FS.WAYS, "w").write("{" + ",\n".join(f'"{k}": ' + (json.dumps(v) if k == "proof" else "{\n" + ",\n".join(f" {json.dumps(n)}: {json.dumps(x, separators=(',', ':'))}" for n, x in v.items()) + "}") for k, v in w.items()) + "}\n")


def screws(name, tri):
    """The single screws, nuts and pins of a merged node: (name#number, triangles), sorted by place."""
    return [(f"{name}#{i}", tri[k]) for i, (_, k) in enumerate(FS.pieces(tri))]


if __name__ == "__main__":
    t0 = time.time(); keep = os.path.join(tempfile.gettempdir(), f"draw_apart_{FS.sha(os.path.join(FS.ROBOT, 'robot.glb'))[:12]}.pkl")      # the points on the parts, made once for each robot.glb
    if os.path.exists(keep): R = pickle.load(open(keep, "rb"))
    else: R = Robot(); pickle.dump(R, open(keep, "wb"))
    R.W, R.G = layout(R.names, R.centre); print(f"{len(R.names)} parts, {len(R.screws)} screws, {time.time() - t0:.0f} s", flush=True); step = float(sys.argv[2]) if len(sys.argv) > 2 else .0015; R.only = sys.argv[3] if len(sys.argv) > 3 else ""

    def tell(bad):
        by = {}
        for (a, b), c in bad.items(): by.setdefault(tuple(sorted((R.G.get(a, "screw"), R.G.get(b, "screw")))), []).append((c[0], a, b, round(c[1], 2), round(c[2], 2)))
        for g, L in sorted(by.items(), key=lambda x: -len(x[1])): print(f"{g[0]} / {g[1]}: {len(L)} pairs", *[f"{a} / {b} ({c}, {x} to {y})" for c, a, b, x, y in L[:12]], sep="; ")
        print(f"{len(bad)} pairs of parts go through each other, {time.time() - t0:.0f} s", flush=True)
    if sys.argv[1] in ("parts", "write"):
        S, R.screws = R.screws, []; bad = R.all(step); tell(bad); R.screws = S
        if sys.argv[1] == "parts": sys.exit(1 if bad else 0)
        got = dict(zip(R.screws, R.run("hold", [(n,) for n in R.screws]))); print(f"screws: {sum(g[1] in R.W.values() for g in got.values())} ride with a part, {time.time() - t0:.0f} s")
        for n, g in got.items():
            if g[2]: print(f"  {n}: no free way; best {g[1]} through {g[2][:4]}")
        at = {n: [*(q := t.reshape(-1, 3)).min(0).round(5).tolist(), *q.max(0).round(5).tolist()] for name, tri in apart.meshes(os.path.join(FS.ROBOT, "robot.glb"), triangles=True).items() if name.startswith("fasteners") for n, t in screws(name, tri)}      # the box of each screw at home: blender_film.py finds it by that
        keep_(dict(parts=R.W, screws={n: g[1] for n, g in got.items()}, at=at)); FS.moves.cache_clear()
    if sys.argv[1] == "check" and (n := pierce.test()): sys.exit(f"{n} known answers are wrong: pierce.py")
    w = FS.moves(); R.W = {**w["parts"], **w["screws"]}; bad = R.all(step); tell(bad)
    if sys.argv[1] in ("write", "mend") and bad:                  # a screw that goes through something after all, most often another screw or its insert: a way that is free of them too
        for a, b in list(bad):
            n = next((x for x in (b, a) if "#" in x and "brass" not in x), None)
            if not n: continue
            g = R.hold(n, [m for m in R.screws if m != n and not ((R.parts[m].lo > R.parts[n].hi + .03) | (R.parts[m].hi < R.parts[n].lo - .03)).any()]); print(f"  {n}: {g[1]}", *g[2][:4]); w["screws"][n] = R.W[n] = g[1]; R.P[n] = R.path(n)
        bad = {k: c for k in bad if (c := R.pair(*k, R.P[k[0]], R.P[k[1]], step))[0] or (c := R.cut(*k, R.P[k[0]], R.P[k[1]]))[0]}; tell(bad); w.pop("proof", None); keep_(w); sys.exit("now: tools/draw_apart.py check")
    if step <= .0015 and not R.only: keep_({**w, "proof": dict(key=FS.moves_key(w, True), pairs=len(bad), step=step)})      # verify.py asks for it
    sys.exit(1 if bad else 0)
