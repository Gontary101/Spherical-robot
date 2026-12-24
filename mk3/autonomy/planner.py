"""
Where the robot can go, and the best way there.

Terrain        traversability of the elevation map: obstacles, edges (kerbs, stairs) with their direction, slope, unknown.
GlobalPlanner  time-to-goal, in seconds. Far away on (x, y) over everything known (prior map where nothing has been seen yet, own
               map where it has), within 5 m on (x, y, heading) with the robot's real outline, so that turning needs room, edges are
               only crossed square, slopes only straight up or down. The result is a field, not a path: the local planner reads the
               time-to-goal of any pose it might reach, and a detour appears by itself when the field changes.
"""
import copy
import math
import os

import numpy as np
from scipy import ndimage as ndi
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

import fast
import paths  # noqa: F401
import spec
from fast import HAVE, sweep
from lowlevel import LowLevel
from perception import AXLE, CELL, NEVER, outline

# outline of the deployed robot seen from above, from spec.py: the ball, and the arms' tips fore and aft (offset along the
# heading, radius of a disc around them)
_a = math.asin((spec.R - spec.TIP_R - 15.0) / spec.ARM_L)           # the arms slope down to tips on the ground
_tip = (spec.PIVOT_X + spec.ARM_L * math.cos(_a)) * 1e-3
_rt = math.hypot(spec.TIP_R, max(abs(y) for y in spec.TIP_Y) + 12.0) * 1e-3
BALL = spec.R_SPHERE * 1e-3 + 0.004
ARMS = ((_tip - 0.10, _rt), (_tip, _rt), (-_tip + 0.10, _rt), (-_tip, _rt))
LENGTH = _tip + spec.TIP_R * 1e-3           # from the axle to the end of a tip wheel


class Caps:
    """What the low level can do (measured on mk3/control)."""
    ramp_rules = "GYRA_NORULES" not in os.environ      # off: "ability, not allowed in use" (bench.py --norules), for the comparison with Mk2, which had none
    roll_over = 0.034                       # height the wheels roll over in any direction (m)
    edge = 0.023                            # ... measured over a patch of 0.4 x 0.45 m, which returns 50-65 % of a low edge
    step_no, step_yes = 0.030, 0.035        # m: surely lower, no edge; surely higher, an edge; between them it stays what it was (Terrain._judge)
    ramp_mm = 60                            # what the map calls a small ramp (cable bridge) is no edge up to this height, whatever kerb_mm says (0: it is) ...
    v_ramp, ramp_off = 0.40, math.radians(20)                     # ... but ground to be crossed at this speed, no further askew than that
    v_edge, v_rough = 0.325, 0.3            # m/s over an edge of 20 mm (0.3), and as one over the root of the height; on rough paving (handoff/control.md)
    kerb = 0.205                            # highest edge climbed, square on (m)
    kerb_mm = float(os.environ.get("GYRA_KERB_MM", 35))          # highest edge the robot may cross on any trip, up or down: the one place to set it (0, 50, 100, 150, 200;
    highest = 0.0                           # 0: only what the wheels roll over); highest: the same in m on the map (allow())
    align = math.radians(15)                # planner: heading within this of an edge's normal
    pitch = math.tan(math.radians(25))      # steepest slope driven straight up or down
    cross = math.tan(math.radians(10 if ramp_rules else 13))      # steepest slope across the heading: 9 deg, and 1 for the error of the map; from 5 deg on it is dear (askew)
    long = math.tan(math.radians(13 if ramp_rules else 21))       # steepest slope longer than a metre: 12 deg, on which a fall is still caught, and 1 for the error of the map
    stairs = False                          # the controller has proven single kerbs only: every flight is closed, whatever its size
    flight = 0.56                           # (with stairs) steepest staircase, rise over tread: 150 / 300 mm is climbed, 160 / 290 is not
    landing = 0.80                          # (without) m of flat ground before and behind an edge: longer than the robot's stance
    second = 0.06                           # m, a change of height there that counts as another edge; lower ones are rolled over
    v_max, w_max = min(2.0, getattr(LowLevel, "V_OWN", 2.0)), fast.W_MAX      # m/s, on ground that only its own map calls smooth (control/lowlevel.py); rad/s
    v_climb = 0.35
    v_dark = 0.3                            # ground of which nobody can tell: as fast as the robot can stop inside what it knows
    v_guess = 0.35                          # onto ground whose height is only filled in: a step of 30 mm there tips the robot over at 1 m/s
    v_back = 0.5                            # the front foot carries then, and its rollers only turn forwards
    # speed limit of control/ride.py on uneven ground, fitted to it on this map's scale: rad/s the ground may throw the robot with, twist in rad/m
    # that is noise, gain of the coarse map, side slope at which it tips over (rad), m/s on uneven ground without side slope
    kick, kick_free, kick_gain, tip, v_side = 0.8, 0.05, 4.0, 0.34, 1.5
    zone = 0.30                             # m from an edge within which the robot is busy with it: climbing speed
    square_up = 1.5                         # s to enter or leave such a zone: a flight is squared up to once, not once per step

    @classmethod
    def allow(cls, mm):
        """For what has to climb higher than the missions may (benchmark's kerbs, the film's kerb). 4 mm: 95 % of the error of an edge's height
        that has been looked at for some seconds. Up to 35 mm the wheels roll over it, and whatever is an edge at all is closed."""
        cls.kerb_mm, cls.highest = float(mm), min(mm * 1e-3 + 0.004, cls.kerb) if mm > 35 else cls.roll_over + 5e-4


Caps.allow(Caps.kerb_mm)
HEADS = [(2, 0), (2, 1), (2, 2), (1, 2), (0, 2), (-1, 2), (-2, 2), (-2, 1), (-2, 0), (-2, -1), (-2, -2), (-1, -2), (0, -2), (1, -2), (2, -2), (2, -1)]
NH = len(HEADS)
ANG = np.unwrap([math.atan2(b, a) for a, b in HEADS])
EYE = (spec.LIDAR_Z0 + spec.MAST_TRAVEL) * 1e-3 + AXLE      # the LiDAR above the ground
PC = 2 * CELL                                # planning cell


def slowness(c, v_max=Caps.v_max):
    """Seconds per metre at clearance c: the speed that room allows, walls kept at a distance where there is room."""
    v = np.clip(0.35 + 3.2 * np.maximum(c, 0.0), 0.35, v_max)
    s = 1.0 / v + 1.2 * np.clip(0.25 - c, 0.0, 0.25) / 0.25
    return np.where(c < 0.03, s + 60.0 * (0.03 - c) + 1.0, s)


def v_bump(k, side):
    """Speed the low level allows where the ground turns the axle by k rad per metre and falls off sideways with the slope side."""
    left, q = np.clip(1 - np.arctan(side) / Caps.tip, 0.05, 1.0), Caps.kick_gain * k - Caps.kick_free
    v = np.minimum(Caps.kick * left / np.maximum(q, 1e-3), np.where(q > 0.1, Caps.v_side * left ** 2, 9.0))
    return np.clip(v, 0.08, Caps.v_max)


def v_step(h):
    """Speed at which the low level rolls over a step of this height (m): 0.30 m/s for 20 mm, 0.25 for 30. What is below 4 mm is the map's own noise."""
    return np.where(h > 0.004, Caps.v_edge * np.sqrt(0.020 / (np.maximum(h, 0.004) + 0.0035)), 9.0)


# finite differences over +- 60 mm along the way and +- 90 mm across it (the crowns), on 50 mm cells
K_ALONG = np.array([-0.2, -0.8, 0, 0.8, 0.2]) / 0.12
K_ACROSS = np.array([-0.8, -0.2, 0, 0.2, 0.8]) / 0.18
K_BEND = np.array([0.12, 0.88, 0, -2, 0, 0.88, 0.12]) / (0.1125 * 0.0987)
RING = np.array([[1, 1, 1], [1, 0, 1], [1, 1, 1]], bool)


def close_gaps(a, r):
    """Fill gaps up to 2 r cells wide."""
    p = np.pad(a, r, mode="edge").astype(np.uint8)
    return ndi.minimum_filter(ndi.maximum_filter(p, 2 * r + 1), 2 * r + 1)[r:-r, r:-r].astype(bool)


# How far the believed position may have slipped (m) since the rim of a drop was last seen (s): the largest values the SLAM agent measured in two
# drives for a point 0.8 m from the robot, creeping. Rows: things standing upright on both sides, on one side, nowhere (perception.holding)
SEEN, SLIP = (0.0, 2.0, 5.0, 10.0, 60.0), np.array([[0.010, 0.018, 0.023, 0.035, 0.155], [0.015, 0.029, 0.057, 0.072, 0.36], [0.030, 0.055, 0.123, 0.160, 0.53]])
FOOT = 0.50                             # m from the axle to the far end of a foot
RESERVE = 0.20                          # m before a rim on the map: the 0.10 wanted in the world, 0.03 by which the map can still be wrong, 0.07 for what
                                        # the feet went on beyond the law in the worst of 75 runs (body rocking, position jitter)
SHY = (0.55, 3.0)                       # m from a rim, below which it costs, and s/m more at RESERVE: a wish, never a ban


def shy(d):
    return np.clip((SHY[0] - d) / (SHY[0] - RESERVE), 0.0, 1.0) ** 2


def _dist(m):
    if not m.any():
        return np.full(m.shape, 3.0, np.float32)
    return (np.minimum(ndi.distance_transform_edt(~m) * CELL, 3.0) - 0.4 * CELL).astype(np.float32)


class Terrain:
    """Traversability layers at the map's resolution. update() refreshes the window around the robot."""
    LAYERS = dict(tall=(bool, False), low_t=(np.float32, -1e9), edge=(np.float32, 0.0), phi=(np.float32, 0.0), gx=(np.float32, 0.0), gy=(np.float32, 0.0),
                  rough=(np.float32, 0.0), known=(bool, False), close=(bool, False), look=(np.uint8, 0), tw0=(np.float32, 0.0), tw45=(np.float32, 0.0), felt=(bool, False),
                  tall_at=(np.float32, 0.0), sure=(np.float32, 0.0), what=(np.uint8, 0), looked=(np.float32, -1e9), line_up=(np.float32, 0.0), doubt=(bool, False), turns=(np.uint8, 0), z1=(np.float32, 0.0), ramp=(bool, False), ramp_way=(np.float32, 0.0),
                  drop=(bool, False), rim=(bool, False), again=(bool, False), stood=(bool, False), low=(bool, False), steep=(bool, False), sx=(np.float32, 0.0), sy=(np.float32, 0.0))
    CLOSE = 2.0                             # m from which the shape of an edge can be told
    PIT, PROVEN = 4, 20.0                   # cells in a quarter of a metre; s
    VOID = (1.30, 5)                        # m, looks: in view that close that often and still without a height: a drop. From 1.3 m a flight that
                                            # may be taken shows its treads (the LiDAR is 0.67 m up), a steeper one or a cliff does not

    HOLD = 1.0                              # s
    OPENED = 3.0                            # s for which a floor that was seen through counts as gone, if nothing else is seen there

    STILL = 0.35                            # standing, the odometry slips a third as fast (mk3/slam's filter, measured)
    spent = None                            # times, and the seconds of driving that they are worth

    def passes(self, t, v, w):
        a, b = self.spent if self.spent is not None else (np.array([t - 0.1]), np.array([0.0]))
        k = (1.0 if abs(v) > 0.03 or abs(w) > 0.05 else self.STILL) * (t - a[-1])
        self.spent = np.r_[a[-900:], t], np.r_[b[-900:], b[-1] + k]

    def held(self, si, sj, rim, t):
        """Cells that are, or were within the last second, a drop or what may be one. Seen from another angle in a turn, or from near at speed, the layer
        loses a rim for up to half a second, and a gate that looks tick by tick lets the foot go on meanwhile."""
        q = self.low_t[si, sj] = np.where(rim, t, self.low_t[si, sj])
        return q > t - self.HOLD

    BEYOND = 0.034                          # m by which the map shows a rim too far out: a cell with one return from the ground counts as ground to its far end
                                            # (tools/rimbias.py: median; 95 % below 0.056, most 0.061)

    def room(self, si, sj, t, maybe=None):
        """Distance (m) of every cell to the nearest drop, lower ground behind an edge, or what may be one."""
        known = self.known[si, sj]
        if maybe is None:
            maybe = ~close_gaps(known, 3) & (self.look[si, sj] > 0) & (_dist(self.tall[si, sj]) > 0.10)
        low = self.lows = self.held(si, sj, self.low[si, sj] | maybe, t)
        D = _dist(low) - self.BEYOND
        if low.any():                                               # nearer than a metre the robot's own body hides the rim: from then on only odometry carries it
            ts = ndi.maximum_filter(np.where(known, self.m.t_seen[si, sj], -1e9), 5)
            i, j = ndi.distance_transform_edt(~low, return_distances=False, return_indices=True)
            age = np.clip(self.spent[1][-1] - np.interp(ts[i, j], *self.spent, left=self.spent[1][0] - 60.0) if self.spent is not None else t - ts[i, j], 0.0, 60.0)
            D -= np.where(age < 0.35, 0.0, np.interp(age, SEEN, SLIP[self.loose])).astype(np.float32)
        return D

    RIM = 0.15                              # m of ground along a drop that neither wheel nor foot uses: it may crumble, and the map is not exact

    def __init__(self, emap):
        self.m = emap
        n = emap.N
        for k, (dt, v) in self.LAYERS.items():
            setattr(self, k, np.full((n, n), v, dt))
        self.org = emap.org.copy()
        self.loose = 2                                              # row of SLIP
        self.eyes = np.ones(emap.AZ, bool)                          # directions, from its front, in which the LiDAR is known to see
        self.ramps = None                                           # x, y (odometry frame) -> small ramps of the given map there, and their direction
        self.line = None                                            # the edge being crossed: point and normal. What it is has been settled
        self.touched = []                                           # edges found by touch or measured closely: x, y, direction (odometry frame), height at least

    def _follow(self):
        d = np.round((self.m.org - self.org) / CELL).astype(int)
        if d.any():
            for k, (_, v) in self.LAYERS.items():
                a = np.roll(getattr(self, k), (-d[1], -d[0]), (0, 1))
                for ax, s in ((0, d[1]), (1, d[0])):
                    if s:
                        sl = [slice(None)] * 2
                        sl[ax] = slice(a.shape[0] - s, None) if s > 0 else slice(0, -s)
                        a[tuple(sl)] = v
                setattr(self, k, a)
            self.org = self.m.org.copy()

    def forget(self, xy, r=3.0):
        """No way left: what was closed from afar and is farther off than r has to be seen again, once for every place. Not drops, nor what may be one."""
        self._follow()
        m, n = self.m, self.m.N
        X, Y = [m.org[k] + (np.arange(n) + 0.5) * CELL - xy[k] for k in (0, 1)]
        low = ndi.binary_dilation(self.drop | self.rim | self.low | (self.look > 0), iterations=6)
        k = ndi.binary_dilation(self.tall | self.steep | (self.edge > 0), iterations=2) & (X[None, :] ** 2 + Y[:, None] ** 2 > r * r) & ~low & ~self.close & ~self.again
        self.again |= k
        m.h[k], m.var[k], m.ev[k], m.hb[k], m.up[k] = np.nan, 1.0, 0.0, 0, 0.0
        m.t_hit[k] = m.born[k] = NEVER
        for q in ("tall", "steep", "edge", "tall_at", "line_up", "known", "close", "doubt", "rough"):
            getattr(self, q)[k] = 0
        return int(k.sum())

    def update(self, xy, half=96):
        self._follow()
        # rays clear the map farther out than this window: what was measured to stand there and is gone would close the way just beyond its border
        si, sj, _ = self.m.window(xy, half + 32)
        gone = np.isnan(self.m.h[si, sj]) & self.known[si, sj] & ~self.drop[si, sj]
        self.tall[si, sj] &= ~gone
        self.steep[si, sj] &= ~ndi.binary_dilation(gone, iterations=4)
        self.known[si, sj] &= ~gone
        si, sj, corner = self.m.window(xy, half)
        exposed = getattr(self.m, "lidar_exposed", True)
        if exposed:
            self._fresh_rim(xy, si, sj, corner)
        h = self.m.h[si, sj].astype(np.float32)
        nan = np.isnan(h)
        ts = self.m.t_seen[si, sj]                                  # neighbours seen at different times have the drift between them
        # for steps: beside new heights old ones have no say, and the shadow without returns behind the rim of a drop (up to 0.3 m)
        # belongs to the nearest ground
        old = nan | (ts < ndi.maximum_filter(np.where(nan, -1e9, ts), 5) - 2.0)
        apart = 0.003 * np.clip(ndi.maximum_filter(np.where(old, -1e9, ts), 3) - ndi.minimum_filter(np.where(old, 1e9, ts), 3), 0, 15)
        lo_ = np.where(nan, np.inf, h)
        ring = ndi.minimum_filter(lo_, footprint=RING)               # a single deep cell is not a pit
        lo_ = np.where(lo_ < ring - 0.08, ring, lo_)
        lo5 = ndi.minimum_filter(lo_, 5)
        lo3 = ndi.minimum_filter(lo_, 3)
        with np.errstate(invalid="ignore"):
            # higher than an edge that can be climbed; within 0.3 and 0.6 m, higher than three and four steps of a staircase
            tall = ~nan & ((h - lo3 > Caps.kerb + 0.02) | (h - lo5 > Caps.kerb + 0.10) | (h - ndi.minimum_filter(lo_, 13) > 0.53) | (h - ndi.minimum_filter(lo_, 25) > 0.70))
        # (not what stands there: beside a shelf seen just now the floor seen before would get its height, up to 0.15 m before it, and every passage closes by as much)
        hs, sig2, gap = h, self.m.var[si, sj], nan
        if old.any() and not old.all():
            d, (a, b) = ndi.distance_transform_edt(old, return_indices=True)
            thing = tall[a, b]
            gap = nan & (d > 3.2)
            hs, sig2 = [np.where((d > 3.2) | thing & ~nan & ~tall, q, q[a, b]) for q in (h, sig2)]
        # slope of the ground at the robot's own scale, objects left out
        ok = (~nan & ~ndi.binary_dilation(tall, iterations=1)).astype(np.float32)
        z0 = float(np.median(h[ok > 0])) if ok.any() else 0.0
        hz = np.where(ok > 0, h - z0, 0).astype(np.float32)
        blur = lambda a, s: ndi.gaussian_filter(a, s, mode="nearest", truncate=2.5)  # noqa: E731
        w = blur(ok, 4.0) + 1e-4
        gy, gx = np.gradient(blur(hz, 4.0) / w, CELL)
        weak = w < 0.15
        gx[weak] = gy[weak] = 0.0
        # twist of the ground (rad per metre by which it turns the axle): for heading a it is tw0 cos 2a + tw45 sin 2a
        w1 = blur(ok, 1.0)
        H = np.where(w1 > 0.5, blur(hz, 1.0) / np.maximum(w1, 0.5), blur(hz, 4.0) / w).astype(np.float32)
        c1 = lambda a, k, ax: ndi.correlate1d(a, k, ax, mode="nearest")  # noqa: E731
        self.felt[si, sj] = ndi.minimum_filter(w1 > 0.5, 5)
        self.tw0[si, sj] = np.where(self.felt[si, sj], c1(c1(H, K_ALONG, 1), K_ACROSS, 0), 0.0)
        self.tw45[si, sj] = np.where(self.felt[si, sj], 0.5 * (c1(H, K_BEND, 0) - c1(H, K_BEND, 1)), 0.0)
        # edges: a height change within 15 cm that the slope does not explain. The median gradient (over 0.5 m) follows a ramp but
        # not a step
        py, px = [np.kron(ndi.median_filter(np.clip(q[::2, ::2], -Caps.pitch, Caps.pitch), 5, mode="nearest"), np.ones((2, 2), np.float32)) * CELL for q in np.gradient(H, CELL)]
        A = lambda q: ndi.uniform_filter(q, 13, mode="nearest") / CELL                # with the median before it: over a good metre, kerbs do not count  # noqa: E731
        # the bank under the side of a bridge is no slope of the bridge: beside a jump the ground on this side of it counts, where there is some
        jump = ndi.maximum_filter(ndi.maximum_filter(np.where(nan, -np.inf, h), 5) - lo5 > 0.15, 11) | (w1 < 0.5)
        flat = A(np.where(jump, 0.0, CELL).astype(np.float32))
        sx, sy = [np.where(nan, 0, np.where(flat > 0.15, A(np.where(jump, 0, q)) / np.maximum(flat, 0.15), A(q))) for q in (px, py)]
        self.steep[si, sj] = np.hypot(sx, sy) > Caps.long
        self.sx[si, sj], self.sy[si, sj] = (sx, sy) if Caps.ramp_rules else (0.0, 0.0)
        seen = np.where(old, 0.0, fast.steps(h, old, px, py))
        st = np.where(gap | tall, 0.0, fast.steps(hs, gap, px, py))
        st = np.where(np.isfinite(st), st, 0.0) - 2.0 * np.sqrt(ndi.maximum_filter(np.where(gap, 0, sig2), 3)) - apart
        # ... and low edges, too low to stand out of the noise cell by cell, over a longer stretch
        H[gap] = np.nan
        look = (fast.steps(H, gap, px, py) > 0.010) & ~tall
        es = fast.edge_steps(hs, gap | tall, look)
        self.raw = si, sj, st.copy(), es, gap | tall
        ex, ey = np.meshgrid(corner[0] + (np.arange(h.shape[1]) + 0.5) * CELL - xy[0], corner[1] + (np.arange(h.shape[0]) + 0.5) * CELL - xy[1])
        e, st = self._judge(si, sj, np.maximum(st, es / self.PATCH), np.hypot(ex, ey), ts, tall | gap, h, ex, ey, gx, gy, apart)
        # ... of which direction: structure tensor of the unsmoothed gradient over 0.45 m. Straight edges (kerbs, stairs) have
        # one; rubble has not
        d, (a, b) = ndi.distance_transform_edt(ok < 1, return_indices=True)      # where the treads are not seen, the risers alone tell
        uy, ux = np.gradient(blur(hz[a, b], 1.0), CELL)
        ux, uy = np.where(d > 4, 0.0, ux - px / CELL), np.where(d > 4, 0.0, uy - py / CELL)
        ux, uy = np.where(ndi.binary_dilation(e), ux, 0), np.where(ndi.binary_dilation(e), uy, 0)
        U = lambda a: ndi.uniform_filter(a, 9, mode="constant")  # noqa: E731
        A, B, C = U(ux * ux), U(ux * uy), U(uy * uy)
        ramp = np.zeros(h.shape, bool)
        if self.ramps is not None:
            ramp, self.ramp_way[si, sj] = self.ramps(ex + xy[0], ey + xy[1])
            ramp = ramp & ~(st > Caps.ramp_mm * 1e-3 + 0.004)
        self.ramp[si, sj] = ramp
        self.doubt[si, sj] &= ~ramp
        coh = np.hypot(A - C, 2 * B) / (A + C + 1e-9)
        phi = 0.5 * np.arctan2(2 * B, A - C)                       # direction of the gradient, modulo 180 deg
        # far away a few scattered returns do not show the shape: expensive ground until seen from close by
        close = self.close[si, sj] = self.close[si, sj] | (~gap & (ex ** 2 + ey ** 2 < self.CLOSE ** 2))
        dens = U((~nan).astype(np.float32))
        # (whether it is one is noisy too: the mean of the last looks, and it stays what it was while that is undecided)
        q = self.line_up[si, sj]
        q += np.where(self.what[si, sj] == 2, 0.2, 1.0) * ((coh > 0.80) - q)
        self.line_up[si, sj] = q
        straight = e & (q > np.where(self.edge[si, sj] > 0, 0.25, 0.60)) & (close | (dens > 0.6))
        self.tall[si, sj] = tall | (e & ~straight & close & (dens > 0.5) & (np.minimum(st, seen) > 0.085))      # an obstacle has to have been measured
        # edge after edge: what counts is the mean slope over a step and its neighbours (one kerb of 200 mm stays below 0.4)
        if Caps.stairs:                                             # (this slope is too steep across the shadow behind a single high edge; without stairs the profile below decides)
            self.tall[si, sj] |= straight & close & (ndi.maximum_filter(np.hypot(gx, gy), 3) > Caps.flight)
        new = np.where(straight, np.minimum(st, Caps.kerb), 0.0)
        shut = (self.edge[si, sj] > Caps.highest) & (new > Caps.highest - 0.005)       # what has been too high for the robot stays so for the last 5 mm
        self.edge[si, sj] = np.where(ramp, 0.0, np.where(shut, np.maximum(new, Caps.highest + 1e-3), new))
        self.phi[si, sj] = phi
        if not Caps.stairs:                                         # another edge along the way within a landing's length: a flight, or a beam
            i, j = np.nonzero(straight & close & ~ramp)
            if len(i):
                c, s = np.cos(phi[i, j])[:, None], np.sin(phi[i, j])[:, None]
                d = CELL * np.arange(-19, 20)
                a, b = (i[:, None] + d * s / CELL + 0.5).astype(int).clip(0, h.shape[0] - 1), (j[:, None] + d * c / CELL + 0.5).astype(int).clip(0, h.shape[1] - 1)
                z = np.where(gap, np.nan, ndi.uniform_filter(hs, 3))[a, b]
                # the slope of the ground under it: the median along the profile (at the edge itself the edge is part of every slope)
                q = np.sort(np.diff(z), 1)                          # (nan last)
                q = np.nan_to_num(np.take_along_axis(q, ((~np.isnan(q)).sum(1) // 2).clip(0, q.shape[1] - 1)[:, None], 1))
                z = z - q * np.arange(z.shape[1])
                # first the edge itself, which the sensors smear over up to 0.30 m: where the height changes most over that length, near this cell
                own = np.nan_to_num(np.abs(z[:, 6:] - z[:, :-6]))
                at = 12 + own[:, 12:21].argmax(1)[:, None]          # it reaches from sample at to at + 6
                jump = np.nan_to_num(np.abs(z[:, 4:] - z[:, :-4]))  # then what is left on either side of it, over 0.20 m
                k = np.arange(jump.shape[1])[None, :]
                jump[((k + 4 > at) & (k < at + 6)) | (np.abs(k + 2 - at - 3) * CELL > Caps.landing)] = 0.0
                flight = (jump.max(1) > Caps.second) & (own[:, 12:21].max(1) > 0.8 * Caps.roll_over)
                if self.line is not None:                           # (seen from above it, half under the robot, its shape is no longer clear)
                    p, q, u, v = self.line
                    flight &= np.abs((ex[i, j] + xy[0] - p) * u + (ey[i, j] + xy[1] - q) * v) > 0.25
                self.tall[si, sj][i[flight], j[flight]] = True
        if self.line is not None:                                   # single cells of the edge being crossed that come out too high from noise are the edge; what stands on it sticks out
            p, q, u, v = self.line
            a, b = (ex + xy[0] - p) * u + (ey + xy[1] - q) * v, np.abs((ey + xy[1] - q) * u - (ex + xy[0] - p) * v)
            level = [float(np.median(h[k])) if k.sum() > 10 else -9.0 for k in (~nan & (b < 0.5) & (np.abs(a - s * 0.375) < 0.125) for s in (-1, 1))]
            k = self.tall[si, sj] & (np.abs(a) < 0.25) & (b < 0.7) & (h < max(level) + 0.06)
            if min(level) > -9.0 and k.any():
                self.tall[si, sj] &= ~k
                self.edge[si, sj] = np.where(k, min(abs(level[1] - level[0]), Caps.kerb), self.edge[si, sj])
                self.phi[si, sj] = np.where(k, math.atan(v / u) if abs(u) > 1e-6 else math.pi / 2, self.phi[si, sj])
        for x, y, a, q in self.touched:                             # an edge the wheels have found stays, whatever the sensors say
            i, j = self.m.idx(x - np.arange(-0.4, 0.41, 0.04) * math.sin(a), y + np.arange(-0.4, 0.41, 0.04) * math.cos(a))
            i, j = i.clip(0, self.m.N - 1), j.clip(0, self.m.N - 1)
            self.edge[i, j], self.phi[i, j] = np.maximum(self.edge[i, j], q), a
        self.rough[si, sj] = np.where((e & ~straight | self.doubt[si, sj]) & ~ramp, st, 0.0)
        self.gx[si, sj], self.gy[si, sj] = gx, gy
        self.known[si, sj] = ~nan
        # no data is no ground
        eye, L = self.m.eye, self.look[si, sj]
        ci, cj = (eye[1] - corner[1]) / CELL - 0.5, (eye[0] - corner[0]) / CELL - 0.5
        k = min(max(int(ci), 0), h.shape[0] - 1), min(max(int(cj), 0), h.shape[1] - 1)
        q = fast.in_view(h, ci, cj, eye[2], eye[2] - EYE, float(gx[k]), float(gy[k]), self.m.R, CELL, self.VOID[0] / CELL)
        r = np.hypot(ex, ey)
        yaw = math.atan2(self.m.R[1, 0], self.m.R[0, 0])
        # a side on which the LiDAR has returned nothing at all, at no height, however the robot stood, is covered: from there it is no news that nothing
        # comes. That ground is not known, but not missing either
        eyes = self.eyes = ndi.minimum_filter1d(self.m.t_az, 3, mode="wrap") > self.m.t - self.PROVEN
        if not eyes.all():
            q[(q == 1) & ~eyes[np.floor((np.arctan2(ey, ex) - yaw) / (2 * math.pi) * len(eyes)).astype(int) % len(eyes)]] = 0
        # No expected missing ray if the LiDAR is retracted. Keep prior
        # counts, measured holes and unknown cells. Camera hits still update h.
        if exposed:
            L += (q == 1) & (L < 200)
            L[q == 2] = 0
        L[~nan] = 0
        core = (L >= self.VOID[1]) & ~close_gaps(~nan, 3)
        hole = nan & (self.m.t_hole[si, sj] > self.m.t - self.OPENED)
        if hole.any():                                              # floor that rays have gone through: no gap between rays, and seen from any distance. From 0.2 m
            core |= hole & ndi.binary_opening(nan, np.ones((4, 4), bool))                         # on; the ball sinks 16 mm into that
        self.stood[si, sj] |= outline(ex, ey, math.cos(yaw), math.sin(yaw))
        robot = -ey[0, 0] / CELL, -ex[0, 0] / CELL, 1.6 / CELL
        void = nan & ndi.binary_dilation(core, iterations=4) if core.any() else np.zeros(h.shape, bool)
        if void.any():                                              # what lies unseen between a drop and the robot (its own shadow) belongs to the drop
            void |= fast.shadow(void, ~nan, self.stood[si, sj], *robot)
        self.tall[si, sj] |= void
        # drops: no ground, or closed ground below the plane on which the robot stands
        me, low, high, under = (r < 0.35) & ~nan, np.zeros(h.shape, bool), np.zeros(h.shape, bool), np.zeros(h.shape, bool)
        if me.any():
            up = np.where(nan, 0.0, h - self._plane(h, nan, me, r, ex, ey, gx, gy))
            shut = self.tall[si, sj] & ~nan
            below, high = up < -0.06 - 0.04 * r, (up > 0.10) & shut
            below &= ndi.uniform_filter(below.astype(np.float32), 5, mode="constant") * 25 > self.PIT - 0.5       # lower ground is a place, and one look shows it; dust gives single points
            low = below & ndi.binary_dilation(shut, iterations=3)
            # lower ground behind any edge, and what lies unseen before lower ground: no place for a foot unless that edge is being crossed
            under = below & ndi.binary_dilation(shut | (self.edge[si, sj] > 0), iterations=3)
            hi, lo = ndi.maximum_filter(np.where(nan, -9.0, up), 7), ndi.minimum_filter(np.where(below, up, 9.0), 7)
            under |= nan & (hi - lo > 0.11) & (hi < 0.10)           # a gap with a jump down across it: the shadow behind a rim
            if (below & (r < 1.6)).any():
                under |= fast.shadow(ndi.binary_dilation(below), close_gaps(~nan, 3), self.stood[si, sj], *robot) & nan
        D = self.drop[si, sj] = np.where(r < 1.6, low, self.drop[si, sj] & ~nan) | void
        self.low[si, sj] = D | np.where(r < 1.6, under, self.low[si, sj])
        self.rim[si, sj] = ~nan & ~D & (ndi.distance_transform_edt(~D) * CELL <= self.RIM + 0.4 * CELL) & ~ndi.binary_dilation(high, iterations=3) if D.any() else False
        self.tall[si, sj] |= self.rim[si, sj]

    PATCH = 1.0                             # edge_steps() returns this share of the height of a long edge; of one 0.4 m long 0.8
    LOOK = np.array([[0.0, 2.0, 2.6, 3.3, 5.0], [0.006, 0.006, 0.0125, 0.028, 0.040], [0.0, 0.0, 0.006, 0.015, 0.020]])
                                            # distance (m): error of one look at an edge's height, and what it comes out too high (tools/edgelook.py, 760,000 looks)
    BLINK = 1.0                             # s between two looks that do not share their error
    BEST = 0.0025                           # m the height is never known better than, however long one looks

    def _judge(self, si, sj, z, r, ts, shut, h, ex, ey, gx, gy, apart):
        """Every place has one height of the edge there, the mean of all looks at it weighted by their error, not the last look; and what it is
        changes only when that height is sure (95 %) to be on the other side: no edge below Caps.step_no, an edge above Caps.step_yes. Not decided
        yet: drive slowly (doubt) and look from nearer; within 0.9 m it is decided by the better guess. A single look closes what is over 60 mm
        from within a metre, or 1.6 m if it falls (deeper falls are Terrain.low's business): hysteresis is for steps, never for rims. Returns edge or not, and the heights."""
        t = self.m.t
        m, w, k, last = self.tall_at[si, sj], self.sure[si, sj], self.what[si, sj], self.looked[si, sj]
        sd = np.hypot(np.interp(r, self.LOOK[0], self.LOOK[1]), apart)
        z = np.clip(z - np.interp(r, self.LOOK[0], self.LOOK[2]), 0.0, 1.0).astype(np.float32)
        new = ~shut & (ndi.maximum_filter(ts, 3) > t - 0.6)                                 # seen again; what is hidden now stays what it was
        dt = np.where(last < -1e8, 1.0, np.clip((t - last) / self.BLINK, 0.0, 1.0))
        q = np.where(new, dt / sd ** 2, 0.0)
        w = np.minimum(w, 1.0 / self.BEST ** 2 - q)
        m = np.where(new, (m * w + z * q) / np.maximum(w + q, 1e-9), m).astype(np.float32)
        w = w + q
        off = 1.65 / np.sqrt(np.maximum(w, 1e-3))
        a = (z > 0.060) & (r < 1.0) & ((self.z1[si, sj] > 0.045) | ~new)               # two looks in a row: one in some hundred thousand is wrong by 60 mm
        far = (z > 0.060) & (r < 1.6)                                 # a fall: the ground on one side lies below that under the robot
        if far.any():
            me = (r < 0.35) & np.isfinite(h)
            if me.any():
                a |= far & (ndi.minimum_filter(np.where(np.isnan(h), 9.0, h), 5) < float(np.median(h[me])) + gx * ex + gy * ey - 0.045)
        again = w * sd ** 2 > 1.25                                    # looked at for a quarter of a second: the first look alone decides nothing
        yes, no = again & (m - off > Caps.step_yes), again & (m + off < Caps.step_no)
        self.z1[si, sj] = np.where(new, z, self.z1[si, sj])
        near = (k == 0) & (r < 0.9) & (w > 1.0 / 0.006 ** 2)
        mid = 0.5 * (Caps.step_no + Caps.step_yes)
        n = np.where(new & (yes | a | near & (m > mid)), 2, np.where(new & (no | near & (m <= mid)), 1, k)).astype(np.uint8)
        m = np.where(new & a, np.maximum(m, z), m)
        n[shut] = 0
        w = np.where(shut, 0.0, w)
        self.turns[si, sj] += (n != k) & (k > 0) & (n > 0) & ~self.low[si, sj]
        self.tall_at[si, sj], self.sure[si, sj], self.what[si, sj], self.looked[si, sj] = m, w, n, np.where(new, t, last)
        self.doubt[si, sj] = (n == 0) & ~shut & (r < 2.2) & (m > 0.022) & (w > 0)
        return n == 2, np.where(n == 2, np.maximum(m, Caps.roll_over + 1e-3), m)

    def plain(self, x, y):
        """Seen, and nothing but ground."""
        i, j = [q.clip(0, self.m.N - 1) for q in self.m.idx(x, y)]
        return self.known[i, j] & ~(self.tall[i, j] | self.low[i, j] | self.steep[i, j]) & (self.edge[i, j] == 0)

    def low_steps(self, si, sj):
        """Height of the low steps the robot rolls over, as far as it is sure (one standard deviation)."""
        return np.maximum(self.rough[si, sj], np.maximum(self.tall_at[si, sj] - 1.0 / np.sqrt(np.maximum(self.sure[si, sj], 1.0)), 0.0))

    def low_speed(self, si, sj):
        """Speed over them: on ramps, steps, and rough ground."""
        v = np.minimum(v_step(self.low_steps(si, sj)), np.where(self.rough[si, sj] > 0.004, Caps.v_rough, 9.0))
        return np.where(self.ramp[si, sj], Caps.v_ramp, v)

    def _fresh_rim(self, xy, si, sj, corner):
        """The rim of a drop must come from fresh sight. Ground beside a drop, 0.8 to 1.3 m away and in view of the LiDAR, is hit again within 0.3 s
        (97 %); what was not for 0.6 s is no longer there, because the believed position has slipped since it was seen, and is forgotten."""
        near = ndi.binary_dilation(self.low[si, sj], iterations=3) if self.low[si, sj].any() else None
        if near is None or getattr(self.m, "eye", None) is None:
            return
        h, eye = self.m.h[si, sj], self.m.eye
        n = h.shape[0]
        c = corner[0] + (np.arange(n) + 0.5) * CELL - xy[0], corner[1] + (np.arange(n) + 0.5) * CELL - xy[1]
        r = np.hypot(c[0][None, :], c[1][:, None])
        old = near & ~np.isnan(h) & (self.m.t - self.m.t_seen[si, sj] > 0.6) & (r > 0.8) & (r < 1.3)
        if not old.any():
            return
        ci, cj = (eye[1] - corner[1]) / CELL - 0.5, (eye[0] - corner[0]) / CELL - 0.5
        k = min(max(int(ci), 0), n - 1), min(max(int(cj), 0), n - 1)
        q = fast.in_view(np.where(old, np.nan, h).astype(np.float32), ci, cj, eye[2], eye[2] - EYE, float(self.gx[si, sj][k]), float(self.gy[si, sj][k]), self.m.R, CELL, 1.3 / CELL)
        h[old & (q == 1)] = np.nan

    @staticmethod
    def _plane(h, nan, me, r, ex, ey, gx, gy):
        """Height of the plane on which the robot stands. The gradient right under it will not do: it is seen worst there, and an error of
        0.05 is a drop of 8 cm at 1.6 m. So: start from the median gradient around it, then lay the plane through ever more of the ground
        that agrees with it."""
        k = (r < 0.8) & ~nan
        a = np.array([float(np.median(h[me])), float(np.median(gx[k])), float(np.median(gy[k]))])
        for rad in (0.6, 0.9, 1.2, 1.2):
            k = (r < rad) & ~nan
            k[k] = np.abs(h[k] - a[0] - a[1] * ex[k] - a[2] * ey[k]) < 0.04
            if k.sum() < 60:
                break
            A = np.c_[np.ones(k.sum()), ex[k], ey[k]]
            A, b = A.T @ A, A.T @ h[k]
            if np.linalg.cond(A) > 1e3:                             # a narrow strip says nothing about the slope across it
                break
            a = np.linalg.solve(A, b)
        return a[0] + a[1] * ex + a[2] * ey


def edges_of(shape, *ok):
    """Pairs of 8-connected cells (flat indices) that are both free, with their direction: (a, b, step length in cells, dx, dy) four times."""
    ny, nx = shape
    idx = np.arange(ny * nx).reshape(ny, nx)
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        sa = (slice(0, ny - dy), slice(max(0, -dx), nx - max(0, dx)))
        sb = (slice(dy, ny), slice(max(0, dx), nx + min(0, dx)))
        yield sa, sb, idx[sa], idx[sb], math.hypot(dx, dy), dx, dy


BACKWARDS = math.tan(math.radians(np.interp(-160.0, -fast.FACE[1, :3], fast.FACE[0, :3])))      # rise over run from which the way straight down is out of reach front first


def downhill(S, L, u, sa, sb):
    """Extra slowness of going from cell a to b, and from b to a (u: that direction): down steep ground it goes backwards (fast.FACE), at walking pace."""
    g = 0.5 * (L["sx"][sa] + L["sx"][sb]) * u[0] + 0.5 * (L["sy"][sa] + L["sy"][sb]) * u[1]
    more = np.maximum(1.35 * np.maximum(S[sa], 1.0 / Caps.v_back) - S[sa], 0.0)
    return np.where(g < -BACKWARDS, more, 0.0), np.where(g > BACKWARDS, more, 0.0)


def askew(L, u, at=slice(None), along=fast.ALONG):
    """Extra slowness (s/m) of heading u on a slope: none along the fall line, 2 to 5 s/m across it (fast.ACROSS, ASKEW)."""
    sx, sy = (L[k][at] for k in ("sx", "sy"))
    g = np.hypot(sx, sy)
    off = np.abs(sy * u[0] - sx * u[1]) / np.maximum(g, 1e-6) - along
    return np.clip((g - fast.ACROSS[0]) / (fast.ACROSS[1] - fast.ACROSS[0]), 0, 1) * np.where(off > 0, fast.ASKEW[0] + fast.ASKEW[1] * off, 0.0)


class Atlas:
    """The whole prior map when it is larger than what the robot can overlook: time to the goal from everywhere, and what the robot has found
    out about it on the way (closed places, slopes). prior: occ, cell, origin; step: height of kerbs per cell, 0 where there is none; grade: slope
    of the ground (x, y; rise over run)."""
    SPAN = 24.0                              # m: smaller maps fit into the far field itself
    AGAIN = 3.0                              # s between two searches because of news
    LASTS = 3.0                              # s for which something has to be in the way

    def __init__(self, prior, max_step=None):
        self.p, self.shape = prior, prior["occ"].shape
        step = prior.get("step")
        self.step = np.zeros(self.shape, np.float32) if step is None else step
        self.max_step = Caps.highest if max_step is None else max_step
        self.known = ndi.binary_dilation(prior["occ"], iterations=2)          # seen again a cell or two beside where the map has it: nothing new
        self.shut, self.open = np.zeros(self.shape, bool), np.ones(self.shape, bool)
        self.grade = np.nan_to_num(np.array(prior.get("grade", np.zeros((2,) + self.shape)), np.float32))
        self.last = np.full(self.shape, -1e9, np.float32)            # when a cell was measured
        self.narrow = np.full(self.shape, -np.inf, np.float32)       # until when the robot is taken not to fit there, though the map has room for it
        self.tight, self.n_narrow = np.full(self.shape, np.inf, np.float32), 0         # since when that has been so
        self.jams, self.n_jams = [], 0                               # places where it did not get through: x, y, radius, until
        self.since = np.full(prior["occ"].shape, np.inf, np.float32)
        self.goal, self.G, self.dirty, self.t, self.t_forgot = None, None, True, -1e9, -1e9

    @staticmethod
    def large(prior):
        return prior is not None and max(prior["occ"].shape) * prior["cell"] > Atlas.SPAN

    def cells(self, x, y):
        o, c = self.p["origin"], self.p["cell"]
        i, j = np.floor((y - o[1]) / c).astype(int), np.floor((x - o[0]) / c).astype(int)
        return i, j, (i >= 0) & (j >= 0) & (i < self.shape[0]) & (j < self.shape[1])

    def learn(self, x, y, seen, closed, t, grade=None):
        """Cells measured (map frame) and found closed or free. Closed counts once it has lasted: what passes by does not change the way
        across the whole map."""
        i, j, k = self.cells(x, y)
        k &= seen
        i, j, new = i[k], j[k], closed[k]
        self.since[i, j] = np.where(new, np.minimum(self.since[i, j], t), np.inf)
        was, new = self.shut[i, j], new & ~self.known[i, j] & (t - self.since[i, j] >= self.LASTS)
        self.shut[i, j], self.last[i, j] = new, t
        if grade is not None:                                       # a window is seen again and again: only what changes the way is news
            g = np.stack(grade)[:, k]
            self.dirty |= (np.hypot(*(g - self.grade[:, i, j])) > 0.05).sum() > 60
            self.grade[:, i, j] = g
        self.dirty |= bool((was & ~new).any() or (new & ~was & self.open[i, j]).any())       # beside a wall it changes nothing

    def fits(self, x, y, seen, until, t):
        """What the field around the robot knows of the cells it has seen: -inf the robot fits, else until when that counts as closed. The two have to
        say the same, or the way turns round as soon as a closed gap is out of the smaller one, and round again when it is back."""
        i, j, k = self.cells(x, y)
        k &= seen
        i, j, u = i[k], j[k], until[k]
        no = u > t
        self.tight[i, j] = np.where(no, np.minimum(self.tight[i, j], t), np.inf)
        self.narrow[i, j] = np.where(no, np.where(t - self.tight[i, j] >= self.LASTS, u, self.narrow[i, j]), -np.inf)

    def field(self, goal, t):
        """Seconds to the goal (map frame) on the map's cells."""
        goal = tuple(np.round(goal, 2))
        self.jams = [q for q in self.jams if q[3] > t]
        narrow = (self.narrow > t) & self.free if self.G is not None else self.narrow > t
        self.dirty |= len(self.jams) != self.n_jams or abs(int(narrow.sum()) - self.n_narrow) > 3
        if goal != self.goal or (self.dirty and t - self.t > self.AGAIN):
            c = self.p["cell"]
            wall = self.p["occ"] | self.shut | (self.step > self.max_step) | self.p.get("closed", False)
            for x, y, r, _ in self.jams:
                wall |= (self.p["origin"][0] + (np.arange(wall.shape[1])[None, :] + 0.5) * c - x) ** 2 + (self.p["origin"][1] + (np.arange(wall.shape[0])[:, None] + 0.5) * c - y) ** 2 < r * r
            self.n_jams = len(self.jams)
            D = np.minimum(ndi.distance_transform_edt(~wall) * c, 3.0) - 0.4 * c - BALL
            L = dict(sx=self.grade[0], sy=self.grade[1])
            self.free = (D > -0.05) & (np.hypot(L["sx"], L["sy"]) < Caps.long)
            narrow = (self.narrow > t) & self.free
            ok, self.n_narrow = self.free & ~narrow, int(narrow.sum())
            S = slowness(D) + (0.0 if "seen" not in self.p else np.where(self.p["seen"], 0.0, 0.6)) + np.where(self.step > 0, 1.0 / Caps.v_climb + 1.2 + Caps.square_up / c / 2, 0.0)
            R = []
            for sa, sb, a, b, n, u, v in edges_of(self.shape):
                k, u = ok[sa] & ok[sb], (u / n, v / n)
                w = 0.5 * (S[sa] + S[sb]) + askew(L, u, sa, 0.45)
                R += [(b_[k], a_[k], ((w + more) * n * c)[k]) for more, a_, b_ in zip(downhill(S, L, u, sa, sb), (a, b), (b, a))]
            A = csr_matrix((np.concatenate([r[2] for r in R]), (np.concatenate([r[0] for r in R]), np.concatenate([r[1] for r in R]))), shape=(ok.size,) * 2)
            i, j, k = self.cells(np.array([goal[0]]), np.array([goal[1]]))
            i, j = int(np.clip(i[0], 0, ok.shape[0] - 1)), int(np.clip(j[0], 0, ok.shape[1] - 1))
            if not ok[i, j]:
                yy, xx = np.nonzero(ok)
                k = np.argmin((yy - i) ** 2 + (xx - j) ** 2)
                i, j = int(yy[k]), int(xx[k])
            self.G = dijkstra(A, indices=i * ok.shape[1] + j).reshape(ok.shape).astype(np.float32)
            self.goal, self.dirty, self.t, self.open = goal, False, t, ok
        return self.G

    def forget(self, t):
        """Shut in: what was found closed may have moved on. All of it is open again until it is seen."""
        if (self.shut.any() or self.n_narrow) and t - self.t_forgot > 40.0:
            self.shut[:], self.since[:], self.dirty, self.t_forgot = False, np.inf, True, t
            self.narrow[:], self.tight[:] = -np.inf, np.inf
            return True
        return False

    def at(self, x, y):
        """Seconds to the goal at points: the best cell within one of them."""
        i, j, k = self.cells(x, y)
        g = np.full(i.shape, np.inf, np.float32)
        G = ndi.minimum_filter(self.G, 3)
        g[k] = G[i[k], j[k]]
        return g


class GlobalPlanner:
    HALF = 50                                # planning cells: 10 x 10 m on (x, y, heading)

    def __init__(self, terrain, prior=None):
        self.T = terrain
        self._lay(prior)
        self.max_step = Caps.highest         # m, higher edges are closed to this mission
        self.goal = self.goal_h = None
        self.G = None
        self.V = None
        self.closed = np.full((terrain.m.N // 2,) * 2, -1e9)       # when near() last found that the robot fits in this cell in no heading
        self.closed_org = terrain.m.org.copy()
        self.typical = 1.0 / Caps.v_max      # s per metre that the ground seen so far takes on average
        self.chosen = np.zeros((0, 2))       # the way it is on (odometry frame): it stays cheaper by KEEP, or two ways that cost the same send it to and fro
        self.learner = None                  # f(x, y, seen, closed, step, grade, t), odometry frame: told once a second what has been measured
        self.standing = []                   # people who have stood for a while: things in the way, but not of the map (x, y, radius, until)
        self.blocked = []                    # places that turned out impassable: (x, y, radius, until)
        self.t_ms = {}

    def _lay(self, prior):
        if prior is not None and "stairs" in prior and not Caps.stairs:        # known flights stay closed, however open they look from afar
            prior = prior | dict(closed=prior["stairs"] | prior.get("closed", False))
        self.prior = prior
        self.atlas = Atlas(prior) if Atlas.large(prior) else None

    def new_map(self, prior, was, now, t):
        """Another map, or the same one corrected (was, now: from the odometry frame into it, before and after). What was found closed in the last
        5 s goes over, older finds are in it. Places where it did not get through go over unless they moved by more than 0.3 m."""
        old = self.atlas
        self._lay(prior)
        if old is None or self.atlas is None or was is None:
            return
        o, c = old.p["origin"], old.p["cell"]
        back = lambda x, y: (was[0] * (x - was[2]) + was[1] * (y - was[3]), -was[1] * (x - was[2]) + was[0] * (y - was[3]))  # noqa: E731
        to = lambda x, y: (now[0] * x - now[1] * y + now[2], now[1] * x + now[0] * y + now[3])  # noqa: E731
        i, j = np.nonzero(old.shut & (old.last > t - 5.0))
        a, b, k = self.atlas.cells(*to(*back(o[0] + (j + 0.5) * c, o[1] + (i + 0.5) * c)))
        self.atlas.shut[a[k], b[k]], self.atlas.since[a[k], b[k]], self.atlas.last[a[k], b[k]] = True, t - Atlas.LASTS, t
        for x, y, r, until in old.jams:
            u, v = to(*back(x, y))
            if math.hypot(u - x, v - y) < 0.3:
                self.atlas.jams.append((u, v, r, until))

    def set_goal(self, xy, heading=None, r=0.25):
        if self.goal is not None and np.linalg.norm(np.asarray(xy, float) - self.goal) > 1.0:
            self.chosen = np.zeros((0, 2))
        self.goal, self.goal_h, self.goal_r = np.asarray(xy, float), heading, r
        self.G = self.V = None

    # ---------------------------------------------------------------- layers on the planning grid
    def _grid(self, lo, hi):
        """Planning-cell index range covering world points lo..hi."""
        o, n = self.T.m.org, self.T.m.N // 2
        a = np.floor((np.asarray(lo) - o) / PC).astype(int)
        b = np.ceil((np.asarray(hi) - o) / PC).astype(int)
        return np.clip(a, 0, n), np.clip(b, 0, n)

    def _layers(self, a, b, pose2map, t, extra=()):
        """Obstacles, edges, slopes and unknown on cells a..b (x, y): own map where seen, prior map elsewhere."""
        T = self.T
        si, sj = slice(2 * a[1], 2 * b[1]), slice(2 * a[0], 2 * b[0])
        blk = lambda x: x.reshape(x.shape[0] // 2, 2, x.shape[1] // 2, 2)  # noqa: E731
        fine = T.tall[si, sj] | T.steep[si, sj]
        tall = blk(fine).any((1, 3))
        own = tall.copy()
        known = blk(T.known[si, sj]).any((1, 3))
        X = T.m.org[0] + (np.arange(a[0], b[0]) + 0.5) * PC
        Y = T.m.org[1] + (np.arange(a[1], b[1]) + 0.5) * PC
        solid = blk(T.tall[si, sj] & T.known[si, sj] & ~T.rim[si, sj] | (T.edge[si, sj] > self.max_step)).any((1, 3))         # measured, not concluded from missing data
        seen = known.copy()
        e = blk(T.edge[si, sj]).transpose(0, 2, 1, 3).reshape(known.shape + (4,))
        k = e.argmax(-1)[..., None]
        edge = np.take_along_axis(e, k, -1)[..., 0]
        phi = np.take_along_axis(blk(T.phi[si, sj]).transpose(0, 2, 1, 3).reshape(e.shape), k, -1)[..., 0]
        if (edge > 0).any():
            z = blk(np.where(T.known[si, sj], T.m.h[si, sj], np.nan))
            z, k = np.nan_to_num(z).sum((1, 3)), np.isfinite(z).sum((1, 3)).astype(float)
            z, k = [ndi.convolve(q, np.ones((3, 3)), mode="constant") for q in (z, k)]
            self._go_on(edge, phi, blk(T.close[si, sj]).any((1, 3)), solid, np.where(k > 0.5, z / np.maximum(k, 1.0), np.nan))
        if self.max_step < Caps.kerb:
            tall |= edge > self.max_step
        rough = blk(T.rough[si, sj]).max((1, 3))
        ramp, way = blk(T.ramp[si, sj]).any((1, 3)), blk(T.ramp_way[si, sj]).max((1, 3))
        step = blk(T.low_steps(si, sj)).max((1, 3))
        gx, gy = blk(T.gx[si, sj]).mean((1, 3)), blk(T.gy[si, sj]).mean((1, 3))
        sx, sy = blk(T.sx[si, sj]).mean((1, 3)), blk(T.sy[si, sj]).mean((1, 3))
        a0, a45 = T.tw0[si, sj], T.tw45[si, sj]                      # the worse of a cell's four is what counts
        k = blk(np.hypot(a0, a45)).transpose(0, 2, 1, 3).reshape(known.shape + (4,)).argmax(-1)[..., None]
        tw0, tw45 = [np.take_along_axis(blk(q).transpose(0, 2, 1, 3).reshape(known.shape + (4,)), k, -1)[..., 0] for q in (a0, a45)]
        felt = blk(T.felt[si, sj]).any((1, 3))
        # sparse ground returns far away: a cell between seen cells counts as seen
        near = ndi.binary_closing(np.pad(known, 3), np.ones((3, 3)), iterations=2)[3:-3, 3:-3] | known
        trust = near.copy()
        if self.prior is not None and pose2map is not None:
            P = self.prior
            c, s, tx, ty = pose2map
            mx, my = c * X[None, :] - s * Y[:, None] + tx, s * X[None, :] + c * Y[:, None] + ty
            ix, iy = np.floor((mx - P["origin"][0]) / P["cell"]).astype(int), np.floor((my - P["origin"][1]) / P["cell"]).astype(int)
            ins = (ix >= 0) & (iy >= 0) & (ix < P["occ"].shape[1]) & (iy < P["occ"].shape[0])
            occ = np.full(mx.shape, "seen" not in P)                 # a map the robot draws itself has gaps, and beyond it nothing is known
            occ[ins] = P["occ"][iy[ins], ix[ins]]
            tall = tall | (occ & ~near)
            if "closed" in P:                                       # rules of the map (the road beside its crossings) hold whatever is seen there
                occ[ins] = P["closed"][iy[ins], ix[ins]]
                tall |= occ & ins
            trust = trust | (ins if "seen" not in P else ins & P["seen"][iy.clip(0, P["occ"].shape[0] - 1), ix.clip(0, P["occ"].shape[1] - 1)])
            g = self.atlas.grade if self.atlas is not None else P.get("grade")
            if g is not None and Caps.ramp_rules:                   # slopes not seen yet, as the map has them
                g = np.where(ins & ~known, g[:, iy.clip(0, g.shape[1] - 1), ix.clip(0, g.shape[2] - 1)], 0)
                sx, sy = np.where(ins & ~known, c * g[0] + s * g[1], sx), np.where(ins & ~known, c * g[1] - s * g[0], sy)
        unk = np.where(trust, 0.0, 0.6).astype(np.float32)          # s/m for ground nobody has seen
        gone = blk(T.drop[si, sj]).any((1, 3))
        if gone.any():                                              # beside a known drop it is most likely the same drop, not a way round it
            unk = np.where(trust, 0.0, np.maximum(unk, self.CLIFF * (1 - ndi.distance_transform_edt(~gone) * PC / 3.0))).astype(np.float32)
        tall0 = tall.copy()                                         # without people and other passing things
        for x, y, r, until in self.blocked + self.standing:
            if until > t:
                tall |= (X[None, :] - x) ** 2 + (Y[:, None] - y) ** 2 < r * r
        crowd = np.zeros(tall.shape, bool)                          # somebody standing in the way: dear, not closed, or the robot goes round the block for a person who moves on
        for x, y, r, until in extra:
            crowd |= (X[None, :] - x) ** 2 + (Y[:, None] - y) ** 2 < (r + BALL) ** 2
        fine = fine | np.kron(tall & ~own, np.ones((2, 2), bool))    # at the map's resolution, except what only the planning grid knows
        return dict(fine=fine, ramp=ramp, way=way, step=step, tall=tall, tall0=tall0, crowd=crowd, edge=edge, phi=phi, rough=rough, gx=gx, gy=gy, sx=sx, sy=sy, known=near, trust=trust, X=X, Y=Y, tw0=tw0, tw45=tw45, felt=felt, solid=solid, seen=seen, unk=unk)

    @staticmethod
    def _go_on(edge, phi, close, shut, z, far=40):
        """A kerb does not end where the robot has not looked closely yet: straight edges go on (up to 4 m) through such cells. Otherwise the
        way always seems free just beyond the part that is known, and the robot runs along the kerb after it. But not further than the length
        that has been seen of it, or the side of a box closes a whole room, not through what stands there, and not where the few heights known on
        either side (z) are level: the bank of a stream ends at the bridge."""
        E = edge > 0
        (i, j), (n, m) = np.nonzero(E), E.shape
        c, s, h = np.cos(phi[i, j]), np.sin(phi[i, j]), edge[i, j]
        at = lambda d: ((i + d * c + 0.5).astype(int).clip(0, n - 1), (j - d * s + 0.5).astype(int).clip(0, m - 1))  # noqa: E731
        same = lambda q: E[q] & (np.abs(np.cos(phi[q]) * c + np.sin(phi[q]) * s) > 0.95)  # noqa: E731
        k = sum(same(at(d)).astype(int) for d in (-4, -3, -2, 2, 3, 4)) >= 3
        i, j, c, s, h, f = i[k], j[k], c[k], s[k], h[k], phi[i, j][k]
        gone = close & ~ndi.binary_dilation(E, iterations=2) | shut & ~E
        long = np.ones(len(i), int)

        def side(q, sg):
            v = np.stack([z[(q[0] + (sg * k * s).round().astype(int)).clip(0, n - 1), (q[1] + (sg * k * c).round().astype(int)).clip(0, m - 1)] for k in (2, 3, 4)])
            k = np.isfinite(v)
            return np.where(k.any(0), np.where(k, v, 0).sum(0) / np.maximum(k.sum(0), 1), np.nan)
        for sg in (1, -1):
            gap = np.zeros(len(i), int)
            for d in range(1, far):
                q = same(at(sg * d))
                gap = np.where(q | (gap > 3), gap * (gap > 3), gap + 1)
                long += q & (gap <= 3)
        for sg in (1, -1):
            on = np.ones(len(i), bool)
            for d in range(1, far):
                q = at(sg * d)
                on &= ~gone[q] & (d <= long) & ~(np.abs(side(q, 1) - side(q, -1)) < 0.5 * h)
                new = on & ~close[q]
                edge[q[0][new], q[1][new]], phi[q[0][new], q[1][new]] = h[new], f[new]

    @staticmethod
    def _clear(block, cell=PC):
        if not block.any():
            return np.full(block.shape, 3.0, np.float32)
        return (np.minimum(ndi.distance_transform_edt(~block) * cell, 3.0) - 0.4 * cell).astype(np.float32)

    def _bumps(self, S, L, a=None):
        """Slowness with the speed that bumps allow: for heading a, or on average over the headings. Ground whose shape is not
        known yet is taken to be like what has been seen."""
        A = np.hypot(L["tw0"], L["tw45"])
        k = 0.64 * A if a is None else np.abs(L["tw0"] * math.cos(2 * a) + L["tw45"] * math.sin(2 * a))
        side = 0.64 * np.hypot(L["gx"], L["gy"]) if a is None else np.abs(L["gy"] * math.cos(a) - L["gx"] * math.sin(a))
        q = np.where(L["felt"], 1.0 / v_bump(k, side), self.typical)
        if a is None and L["felt"].sum() > 200:
            self.typical = float(q[L["felt"] & ~L["tall"]].mean())
        q = np.maximum(np.maximum(q, 1.0 / v_step(L["step"])), np.where(L["rough"] > 0.004, 1.0 / Caps.v_rough, 0.0))
        if L["ramp"].any():
            q = np.where(L["ramp"], np.maximum(q, 1.0 / Caps.v_ramp), q)
            if a is not None:
                q = q + np.where(L["ramp"] & (np.abs(np.cos(L["way"] - a)) < math.cos(Caps.ramp_off)), 15.0, 0.0)
        return np.maximum(S, q)

    @staticmethod
    def _edge_zone(S, edge):
        """Slowness with the climbing speed (and 1.2 s/m for the risk) around edges, and that zone."""
        if not edge.any():
            return S, np.zeros(edge.shape, bool)
        Z = ndi.distance_transform_edt(~edge) * PC < Caps.zone
        return S + np.where(Z, 1.0 / Caps.v_climb - 1.0 / Caps.v_max + 1.2, 0.0), Z

    def _follow(self):
        d = np.round((self.T.m.org - self.closed_org) / PC).astype(int)
        if d.any():
            c = np.full_like(self.closed, -1e9)
            n = len(c)
            y, x = np.arange(max(0, -d[1]), min(n, n - d[1])), np.arange(max(0, -d[0]), min(n, n - d[0]))
            c[np.ix_(y, x)] = self.closed[np.ix_(y + d[1], x + d[0])]
            self.closed, self.closed_org = c, self.T.m.org.copy()

    # ---------------------------------------------------------------- far: (x, y)
    def far(self, xy, pose2map, t, extra=(), *, observation=None):
        """Time to the cost target. An observation never replaces the mission goal."""
        T, self.here = self.T, np.asarray(xy, float)
        self.observation = observation
        g = self.goal if observation is None else observation
        kn = np.argwhere(T.known[::8, ::8])
        o = T.m.org
        lo, hi = np.minimum(xy, g) - 2.0, np.maximum(xy, g) + 2.0
        if len(kn):
            lo, hi = np.minimum(lo, o + kn.min(0)[::-1] * 8 * CELL - 0.5), np.maximum(hi, o + kn.max(0)[::-1] * 8 * CELL + 0.9)
        if self.atlas is not None:                                  # a window around the robot; what lies behind its rim is the atlas' business
            lo, hi = xy - self.atlas.SPAN / 2, xy + self.atlas.SPAN / 2
        elif self.prior is not None and pose2map is not None:
            c, s, tx, ty = pose2map
            P = self.prior
            hh, ww = P["occ"].shape
            cs = np.array([[u, v] for u in (P["origin"][0], P["origin"][0] + ww * P["cell"]) for v in (P["origin"][1], P["origin"][1] + hh * P["cell"])])
            q = (cs - [tx, ty]) @ np.array([[c, -s], [s, c]])
            lo, hi = np.minimum(lo, q.min(0)), np.maximum(hi, q.max(0))
        a, b = self._grid(lo, hi)
        L = self._layers(a, b, pose2map, t, extra)
        ny, nx = L["tall"].shape
        D = self._clear(L["tall"]) - BALL
        S = self._bumps(slowness(D), L)
        S = S + L["unk"] + np.where(L["rough"] > 0, 0.6, 0.0) + self.PERSON * L["crowd"]
        S, Z = self._edge_zone(S, L["edge"] > 0)
        mine = self._mine(L)
        S = S * mine
        self._follow()
        room, shut = D > np.where(mine < 1.0, -0.08, -0.05), self.closed[a[1]:b[1], a[0]:b[0]] + self.STALE
        ok = room & (t > shut)
        L["until"] = np.where(room, shut, np.inf)
        rows, cols, wts = [], [], []
        cphi, sphi = np.cos(L["phi"]), np.sin(L["phi"])
        E = L["edge"] > 0
        for sa, sb, ia, ib, ln, dx, dy in edges_of((ny, nx)):
            ln *= PC
            w = 0.5 * (S[sa] + S[sb]) * ln
            u = np.array([dx, dy]) / math.hypot(dx, dy)
            # slope along the step, both ways the same limit
            gr = 0.5 * (L["gx"][sa] + L["gx"][sb]) * u[0] + 0.5 * (L["gy"][sa] + L["gy"][sb]) * u[1]
            flat = ~(E[sa] | E[sb])
            keep = ok[sa] & ok[sb] & (~flat | (np.abs(gr) < Caps.pitch))
            al = np.maximum(np.abs(cphi[sa] * u[0] + sphi[sa] * u[1]) * E[sa], np.abs(cphi[sb] * u[0] + sphi[sb] * u[1]) * E[sb])
            keep &= flat | (al > math.cos(math.radians(24)))
            w = w + np.where(flat, (0.4 * np.abs(gr) + askew(L, u, sa, 0.45)) * ln, 0.0) + Caps.square_up * (Z[sa] != Z[sb])
            for more, a_, b_ in zip(downhill(S, L, u, sa, sb), (ia, ib), (ib, ia)):         # searched from the goal: the arc b -> a costs what it takes from a to b
                rows.append(b_[keep])
                cols.append(a_[keep])
                wts.append((w + more * ln * flat)[keep])
        fj, fi = (g - o) / PC - a
        inside = 0 <= fj < nx and 0 <= fi < ny
        if self.learner is not None:                                # slam/mapper.py keeps it in pieces that can still be moved (slam/MAP.md)
            self.learner(np.broadcast_to(L["X"][None, :], ok.shape), np.broadcast_to(L["Y"][:, None], ok.shape), L["seen"], L["solid"], L["edge"], np.stack([L["sx"], L["sy"]]), t)
        src = 0 if self.atlas is None or pose2map is None else self._rim(L, ok, pose2map, t, g, (rows, cols, wts))        # one more node: beyond the rim
        A = csr_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))), shape=(ny * nx + (src > 0),) * 2)
        jg, ig = int(np.clip(fj, 0, nx - 1)), int(np.clip(fi, 0, ny - 1))
        if not ok[ig, jg]:                                          # the goal is on something: nearest free cell
            yy, xx = np.nonzero(ok)
            k = np.argmin((yy - ig) ** 2 + (xx - jg) ** 2)
            ig, jg = int(yy[k]), int(xx[k])
        self.goal_cell_gap = math.hypot(L["X"][jg] - g[0], L["Y"][ig] - g[1]) if inside or not src else 0.0
        if src:
            G = dijkstra(A, indices=src)[:-1]
            if inside:
                G = np.minimum(G, dijkstra(A[:-1, :-1], indices=ig * nx + jg))
        else:
            G = dijkstra(A, indices=ig * nx + jg)
        self.G = G.reshape(ny, nx).astype(np.float32)
        self.Go = o + a * PC                                        # corner of G (odometry frame: the map may be moved under it)

    def _rim(self, L, ok, pose2map, t, g, graph):
        """Tell the atlas what has been seen, and join the window's rim to the goal by what the atlas says. Returns the index of that node."""
        c, s, tx, ty = pose2map
        to = lambda x, y: (c * x - s * y + tx, s * x + c * y + ty)  # noqa: E731
        mx, my = to(L["X"][None, :], L["Y"][:, None])
        self.atlas.max_step = self.max_step
        self.atlas.learn(mx, my, L["seen"], L["solid"], t, (c * L["sx"] - s * L["sy"], s * L["sx"] + c * L["sy"]) if Caps.ramp_rules else None)
        self.atlas.fits(np.broadcast_to(mx, ok.shape), np.broadcast_to(my, ok.shape), L["seen"], L["until"], t)
        self.atlas.field(to(*g), t)
        # An inaccessible observation point is no reason to forget obstacles.
        if self.observation is None and not np.isfinite(self.atlas.at(*[np.array([q]) for q in to(*self.here)])).any():
            if self.atlas.forget(t):                                # (its own window too, or it closes the same places again in the next moment, unseen)
                self.T.forget(self.here)
        n, rim = ok.size, np.ones(ok.shape, bool)
        rim[1:-1, 1:-1] = False
        i, j = np.nonzero(rim & ok)
        w = self.atlas.at(mx[i, j], my[i, j])
        k = np.isfinite(w)
        for q, v in zip(graph, (np.full(k.sum(), n), i[k] * ok.shape[1] + j[k], w[k] + 1e-3)):
            q.append(v)
        return n

    def far_at(self, xy):
        """Time to go at a point (nearest reachable cell within 0.3 m), inf if there is no way."""
        j, i = [int(q) for q in (np.asarray(xy) - self.Go) / PC]
        w = self.G[max(i - 3, 0):i + 4, max(j - 3, 0):j + 4]
        return float(w.min()) if w.size else math.inf

    # ---------------------------------------------------------------- near: (x, y, heading)
    def near(self, xy, pose2map, t, extra=()):
        """Value iteration on (heading, y, x) around the robot; the window's rim carries the far field."""
        T, H = self.T, self.HALF
        o = T.m.org
        ci = np.floor((np.asarray(xy) - o) / PC).astype(int)
        a = np.clip(ci - H, 0, T.m.N // 2 - 2 * H)
        b = a + 2 * H
        L = self._layers(a, b, pose2map, t, extra)
        n = 2 * H
        # on the planning grid a gap reads up to 20 cm narrower than it is, and to let the robot through where it fits, gaps would pass in which it gets stuck
        D0 = self._clear(L["fine"], CELL)
        has_edge = bool((L["edge"] > 0).any())
        unk = L["unk"] + np.where(L["rough"] > 0, 0.6, 0.0) + self.PERSON * L["crowd"]
        S = np.empty((NH, n, n), np.float32)
        C = np.empty((NH, n, n), np.float32)
        slow, on = self._edge_zone(np.zeros((n, n), np.float32), L["edge"] > 0)
        mine = self._mine(L)
        tight = np.where(mine < 1.0, -0.05, -0.03)                   # a gap it is on its way through does not close for a return more or less at its side
        grad, away = np.hypot(L["gx"], L["gy"]), np.empty((NH, n, n), bool)
        deg, down = np.degrees(np.arctan(grad)), np.empty((NH, n, n), bool)
        mean = np.hypot(L["sx"], L["sy"])
        ramp = np.clip((mean - fast.ACROSS[0]) / (fast.ACROSS[1] - fast.ACROSS[0]), 0, 1)
        face = np.where(deg > fast.FACE[0, 0], np.cos(np.radians(np.interp(deg, *fast.FACE))), -1.1)
        low = T.room(slice(2 * a[1], 2 * b[1]), slice(2 * a[0], 2 * b[0]), t)
        low = np.pad(low, 12, constant_values=3.0) if low.min() < SHY[0] + FOOT else None
        R = np.full((NH, n, n), 9.0, np.float32)                     # room of the foot or tyre nearest to a rim
        for k in range(NH):
            u = (math.cos(ANG[k]), math.sin(ANG[k]))
            if low is not None:
                q = np.min([_shift(low, x / CELL, y / CELL)[12:-12, 12:-12] for x, y in ((FOOT * u[0], FOOT * u[1]), (-FOOT * u[0], -FOOT * u[1]), (-0.11 * u[1], 0.11 * u[0]), (0.11 * u[1], -0.11 * u[0]))], 0)
                R[k] = q.reshape(n, 2, n, 2).max((1, 3))
            Dk = D0
            if has_edge:                                            # edges not square to this heading are walls
                al = np.abs(np.cos(L["phi"]) * u[0] + np.sin(L["phi"]) * u[1])
                mis = (L["edge"] > 0) & (al < math.cos(Caps.align))
                if mis.any():
                    Dk = np.minimum(D0, np.kron(self._clear(mis), np.ones((2, 2), np.float32)))
            c = Dk - BALL
            for off, r in ARMS:
                c = np.minimum(c, _shift(D0, off * u[0] / CELL, off * u[1] / CELL) - r)
            c = c.reshape(n, 2, n, 2).max((1, 3))
            gr = L["gx"] * u[0] + L["gy"] * u[1]
            cr = -L["gx"] * u[1] + L["gy"] * u[0]
            C[k] = c
            s = self._bumps(slowness(c), L, ANG[k]) + unk + 0.6 * np.abs(gr) + slow
            steep = ~on & ((np.abs(gr) > Caps.pitch) | (np.abs(cr) > Caps.cross))
            s[(c < tight) | steep] = np.inf
            away[k] = ~on & (gr < face * grad)                      # front too far from uphill (fast.FACE)
            S[k] = (s + 4.0 * away[k] + askew(L, u) * ~on + SHY[1] * shy(R[k]) * ~on) * mine
            down[k] = L["sx"] * u[0] + L["sy"] * u[1] < 0
        self.C, self.Vo = C, o + a * PC
        self._follow()
        self.closed[a[1] + 2:b[1] - 2, a[0] + 2:b[0] - 2] = np.where(np.isfinite(S).any(0), -1e9, t)[2:-2, 2:-2]
        V = np.full((NH, n + 4, n + 4), np.inf, np.float32)
        I = slice(2, n + 2)
        # rim: the far field; goal: zero
        ga = np.round((self.Vo - self.Go) / PC).astype(int)
        far = np.full((n, n), np.inf, np.float32)
        gy0, gx0 = max(-ga[1], 0), max(-ga[0], 0)
        gy1, gx1 = max(min(n, self.G.shape[0] - ga[1]), gy0), max(min(n, self.G.shape[1] - ga[0]), gx0)
        far[gy0:gy1, gx0:gx1] = self.G[gy0 + ga[1]:gy1 + ga[1], gx0 + ga[0]:gx1 + ga[0]]
        rim = np.ones((n, n), bool)
        rim[2:-2, 2:-2] = False
        observation = getattr(self, "observation", None)
        aim = self.goal if observation is None else observation
        gd = np.hypot(L["X"][None, :] - aim[0], L["Y"][:, None] - aim[1])
        tgt = gd < max(self.goal_r if observation is None else .12, 0.09, getattr(self, "goal_cell_gap", 0.0) + 0.1)
        for k in range(NH):
            v = np.where(rim & np.isfinite(S[k]), far, np.inf)
            if tgt.any():
                w = 0.0
                if observation is None and self.goal_h is not None:
                    w = 1.5 * abs(math.remainder(ANG[k] - self.goal_h, 2 * math.pi))
                v = np.where(tgt & np.isfinite(S[k]), np.minimum(v, w), v)
            V[k][I, I] = v
        F, Bk = np.empty((NH, n, n), np.float32), np.empty((NH, n, n), np.float32)
        Sp = np.pad(S, ((0, 0), (2, 2), (2, 2)), constant_values=np.inf)
        On = np.pad(on, 2, mode="edge")
        rims = np.pad(ndi.binary_dilation(L["edge"] > 0), 2, mode="edge")
        slow_b = 1.0 / Caps.v_back                                  # so more than about 1 m backwards is worth turning round for
        for k, (dx, dy) in enumerate(HEADS):
            ln = PC * math.hypot(dx, dy)
            F[k] = 0.5 * ln * (S[k] + Sp[k, 2 + dy:n + 2 + dy, 2 + dx:n + 2 + dx])
            Bk[k] = 0.5 * ln * 1.35 * (np.maximum(S[k], slow_b) + np.maximum(Sp[k, 2 - dy:n + 2 - dy, 2 - dx:n + 2 - dx], slow_b)) + 0.02
            if has_edge:
                F[k] += Caps.square_up * (on != On[2 + dy:n + 2 + dy, 2 + dx:n + 2 + dx])
                Bk[k] += Caps.square_up * (on != On[2 - dy:n + 2 - dy, 2 - dx:n + 2 - dx])
                Bk[k][rims[2:-2, 2:-2] | rims[2 - dy:n + 2 - dy, 2 - dx:n + 2 - dx]] = np.inf             # over edges front first only
        dth = np.abs(np.diff(np.r_[ANG, ANG[0] + 2 * math.pi])).astype(np.float32)[:, None, None]
        # turning on the spot between k and k+1; a turn while driving costs a little time
        C1 = np.minimum(C, np.roll(C, -1, 0))
        # not on a slope: before it or behind it. Whoever stands there askew all the same may turn, but from 8 deg on only with the front uphill
        stuck = (down | np.roll(down, -1, 0)) & (mean > math.tan(math.radians(8.5))) | (away | np.roll(away, -1, 0)) & (deg > 11.0)
        Rt = (np.where(np.isfinite(S + np.roll(S, -1, 0)) & ~stuck, dth / 1.4 + 0.12 + fast.SPIN * dth * ramp, np.inf) + 6.0 * np.clip(0.05 - C1, 0, 0.2)).astype(np.float32)
        Rb = Rt.copy()                                              # the way back, from k + 1 to k
        if low is not None:                                         # the law of the feet (stack._feet): inside the line only away from the rim
            Rp, nearer = np.pad(R, ((0, 0), (2, 2), (2, 2)), constant_values=9.0), lambda p, q: ~on & (q < np.minimum(p, RESERVE) - 0.01)  # noqa: E731
            for k, (dx, dy) in enumerate(HEADS):
                F[k][nearer(R[k], Rp[k, 2 + dy:n + 2 + dy, 2 + dx:n + 2 + dx])] = np.inf
                Bk[k][nearer(R[k], Rp[k, 2 - dy:n + 2 - dy, 2 - dx:n + 2 - dx])] = np.inf
            q = np.roll(R, -1, 0)
            Rt[nearer(R, q)], Rb[nearer(q, R)] = np.inf, np.inf
        self.moves = F, Bk, Rt, Rb, 0.35 * dth
        self.V, self.free = self._solve(V), np.isfinite(S)
        self.L, self.vt = L, t
        self._top()

    KEEP = 0.2
    STALE = 120.0                            # s after which a place where it did not fit is worth another look: somebody stood there, or a thing that is gone
    CLIFF = 5.0                              # s/m across ground that has not been seen next to a drop that has
    PERSON = 8.0                             # s/m through somebody who stands: about 10 s, as long as one waits before asking or going another way

    def _mine(self, L):
        """Factor on the price of every cell: less along the way chosen last."""
        if len(self.chosen) < 2:
            return 1.0
        ij = np.floor((self.chosen - [L["X"][0], L["Y"][0]]) / PC + 0.5).astype(int)
        k = (ij >= 0).all(1) & (ij[:, 0] < len(L["X"])) & (ij[:, 1] < len(L["Y"]))
        on = np.zeros((len(L["Y"]), len(L["X"])), bool)
        on[ij[k, 1], ij[k, 0]] = True
        return np.where(ndi.binary_dilation(on, iterations=3), 1.0 - self.KEEP, 1.0).astype(np.float32)

    def keep(self, x, y, th, far=12.0):
        """Remember the way from here: the near field's, then down the far one."""
        q = [a[:2] for a in self.path(x, y, th, 80)]
        if len(q) < 2:
            self.chosen = np.zeros((0, 2))
            return
        G, (j, i) = self.G, [int(a) for a in (np.array(q[-1]) - self.Go) / PC]
        for _ in range(int(far / PC)):
            i, j = min(max(i, 1), G.shape[0] - 2), min(max(j, 1), G.shape[1] - 2)
            a, b = divmod(int(np.argmin(G[i - 1:i + 2, j - 1:j + 2])), 3)
            if (a, b) == (1, 1) or not np.isfinite(G[i - 1 + a, j - 1 + b]):
                break
            i, j = i - 1 + a, j - 1 + b
            q.append((self.Go[0] + (j + 0.5) * PC, self.Go[1] + (i + 0.5) * PC))
        self.chosen = np.array(q, float)

    def _top(self):
        fin = self.V[np.isfinite(self.V)]
        self.vmax = float(fin.max()) + 15.0 if len(fin) else 1e3

    def stand(self, p, h, back, side=0.07):
        """The same ground and the same prices, but the goal is to stand facing h, back[0]..back[1] m short of p on the line through it."""
        f, (c, s) = copy.copy(self), (math.cos(h), math.sin(h))
        X, Y = self.L["X"][None, :] - p[0], self.L["Y"][:, None] - p[1]
        al, lat = X * c + Y * s, np.abs(Y * c - X * s)
        there = (al > -back[1]) & (al < -back[0]) & (lat < max(side, 0.6 * PC))
        V = np.full((NH, *(q + 4 for q in there.shape)), np.inf, np.float32)
        for k in range(NH):
            V[k, 2:-2, 2:-2][there & self.free[k]] = 1.5 * abs(math.remainder(ANG[k] - h, 2 * math.pi))
        f.V = self._solve(V)
        f._top()
        return f

    def along(self, p, h, d, v=0.5):
        """No way, just a direction: d m from p along the heading h (d < 0: backwards), for making room where the ground offers no way at all."""
        f, (c, s) = copy.copy(self), (math.cos(h), math.sin(h))
        X, Y = self.L["X"][None, :] - p[0], self.L["Y"][:, None] - p[1]
        r, lat = d - (X * c + Y * s), np.abs(Y * c - X * s)
        a, e = np.maximum(r, 0.0), np.abs(np.angle(np.exp(1j * (ANG - h))))[:, None, None]
        f.V = (np.where(r > 0, r, -2.0 * r) / v + 4.0 * lat / (1.0 + a) + 2.5 * e / (1.0 + 2.0 * a)).astype(np.float32)
        f._top()
        return f

    def _solve(self, V, sweeps=160):
        """Value iteration from the values in V (two cells of margin all round) down to the time to go at every pose."""
        (F, Bk, Rt, Rb, arc), n, I = self.moves, V.shape[1] - 4, slice(2, -2)
        if HAVE:
            W, hd = V[:, I, I].copy(), np.array(HEADS)
            self.sweeps = sweep(W, F, Bk, Rt, Rb, arc.ravel(), hd[:, 0], hd[:, 1], 40, 0.01)
            return W
        up, dn = np.empty_like(V), np.empty_like(V)
        Rt, Rb = [np.pad(q, ((0, 0), (2, 2), (2, 2)), constant_values=np.inf) for q in (Rt, Rb)]
        for it in range(sweeps):
            chk = it % 10 == 9
            if chk:
                old = V[:, 2:-2:4, 2:-2:4].copy()
            for _ in range(2):                                       # turns: two steps per sweep
                up[:-1], up[-1] = V[1:], V[0]
                dn[1:], dn[0] = V[:-1] + Rb[:-1], V[-1] + Rb[-1]
                np.minimum(V, up + Rt, out=V)
                np.minimum(V, dn, out=V)
            up[:-1], up[-1] = V[1:], V[0]
            up += arc
            dn[1:], dn[0] = V[:-1] + arc[:-1], V[-1] + arc[-1]
            np.minimum(up, dn, out=up)
            np.minimum(up, V, out=up)                                # best over heading k and its neighbours
            for k, (dx, dy) in enumerate(HEADS):
                v = V[k][I, I]
                np.minimum(v, F[k] + up[k, 2 + dy:n + 2 + dy, 2 + dx:n + 2 + dx], out=v)
                np.minimum(v, Bk[k] + up[k, 2 - dy:n + 2 - dy, 2 - dx:n + 2 - dx], out=v)
            if chk:
                with np.errstate(invalid="ignore"):
                    d = old - V[:, 2:-2:4, 2:-2:4]
                if not np.nanmax(np.where(np.isnan(d), 0, d)) > 0.02:
                    break
        self.sweeps = it + 1
        return V[:, I, I]

    # ---------------------------------------------------------------- queries
    def value(self, x, y, th):
        """Time to go at poses (arrays): bilinear in position over reachable cells, linear in heading."""
        o = self.Vo
        n = self.V.shape[1]
        fx = np.clip((np.asarray(x) - o[0]) / PC - 0.5, 0, n - 1.001)
        fy = np.clip((np.asarray(y) - o[1]) / PC - 0.5, 0, n - 1.001)
        j, i = fx.astype(np.int32), fy.astype(np.int32)
        u, v = fx - j, fy - i
        th = np.mod(np.asarray(th), 2 * math.pi)
        k = np.searchsorted(ANG, th, side="right") - 1
        k = np.clip(k, 0, NH - 1)
        nxt = np.where(k == NH - 1, 2 * math.pi, ANG[np.minimum(k + 1, NH - 1)])
        a = (th - ANG[k]) / (nxt - ANG[k])
        num, den = 0.0, 1e-9
        for kk, wk in ((k, 1 - a), ((k + 1) % NH, a)):
            for di, dj, w in ((0, 0, (1 - u) * (1 - v)), (0, 1, u * (1 - v)), (1, 0, (1 - u) * v), (1, 1, u * v)):
                q = self.V[kk, i + di, j + dj]
                f = np.isfinite(q)
                ww = w * wk * f
                num = num + ww * np.where(f, q, 0.0)
                den = den + ww
        return np.where(den > 0.02, num / den, self.vmax)

    def path(self, x, y, th, n=60):
        """The field's own way from a pose: a list of (x, y, heading, direction) by greedy descent."""
        o = self.Vo
        N = self.V.shape[1]
        j, i = int(np.clip((x - o[0]) / PC, 2, N - 3)), int(np.clip((y - o[1]) / PC, 2, N - 3))
        k = int(np.argmin(np.abs(np.angle(np.exp(1j * (ANG - th))))))
        V, out = self.V, []
        if not np.isfinite(V[k, i, j]):                             # start from the best finite neighbour
            W = V[:, i - 2:i + 3, j - 2:j + 3]
            if not np.isfinite(W).any():
                return out
            dk = np.abs(np.angle(np.exp(1j * (ANG - th))))[:, None, None]
            q = np.argmin(np.where(np.isfinite(W), W + 1.0 * dk, np.inf))
            k, di, dj = np.unravel_index(q, W.shape)
            i, j = i + di - 2, j + dj - 2
        for _ in range(n):
            out.append((o[0] + (j + 0.5) * PC, o[1] + (i + 0.5) * PC, float(ANG[k]), 1))
            v0 = V[k, i, j]
            if v0 < 1e-3:
                break
            best, arg = v0 - 1e-4, None
            dx, dy = HEADS[k]
            for sg in (1, -1):
                ii, jj = i + sg * dy, j + sg * dx
                if 0 <= ii < N and 0 <= jj < N:
                    for kk in (k, (k + 1) % NH, (k - 1) % NH):
                        q = V[kk, ii, jj] + 0.05 * (kk != k) + (0.05 if sg < 0 else 0)
                        if q < best:
                            best, arg = q, (kk, ii, jj, sg)
            for kk in ((k + 1) % NH, (k - 1) % NH):
                q = V[kk, i, j] + 0.05
                if q < best:
                    best, arg = q, (kk, i, j, 0)
            if arg is None:
                break
            k, i, j, sg = arg
            out[-1] = out[-1][:3] + (sg,)
        return out


def _shift(D, dx, dy):
    """D sampled at (x + dx, y + dy) (cells, bilinear); outside: the edge value."""
    n, m = D.shape
    j0, i0 = math.floor(dx), math.floor(dy)
    u, v = dx - j0, dy - i0
    p = np.pad(D, 12, mode="edge")
    s = lambda i, j: p[12 + i:12 + i + n, 12 + j:12 + j + m]  # noqa: E731
    return (1 - v) * ((1 - u) * s(i0, j0) + u * s(i0, j0 + 1)) + v * ((1 - u) * s(i0 + 1, j0) + u * s(i0 + 1, j0 + 1))
