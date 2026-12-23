"""The map in pieces (interface: MAP.md). What has been seen is kept in tiles; each hangs on one keyframe and moves with it when a loop is closed. The map for planning is drawn from them anew.

    m = Mapper(rules, start)            rules: `closed`, `stairs`, `roads` given by people, with their `cell` and `origin`; start: pose in the frame of the rules, if it is known
    m.keyframe(T, x, t)                 pose of the odometry (4 x 4), points in the body frame; True: the map has moved
    m.learn(x, y, seen, closed, step, grade, t)       cells measured, in the frame of the odometry
    m.p2m(), m.prior(), m.number
    m.sure                              False: does not know its place. "provisional": joined after a cut by ONE loop that agrees with the odometry's guess, no second witness yet. True. (see _judge)
    m.gap(sound, far)                   it was carried or has lost its track (LIO.anew says since when, and how far it can have got)
What comes in is taken over a second later (slam.LATE): a jump is noticed only after some scans, and what came in since then is thrown away."""
import collections
import math

import numba as nb
import numpy as np

import loops as L
from slam import AGAINST, CROSS, GUESS, LATE, LEAD, REACH, SCORE, SHARE, Slam, heading, look, same_story

CELL, HALF, NEW = 0.1, 15.0, 8.0                                   # m: cell, half a tile, a new tile after so much way from the last anchor
N = int(2 * HALF / CELL)


class Mounting:
    """How the LiDAR is turned against its believed mounting: estimated by the filter only (LIO.C), read by autonomy (MAP.md). ok: 6 s after the robot has turned by half a turn, or 60 s after switching on, or from the start with the
    calibration of an earlier drive. From then on its tilt was at most 0.33 deg wrong, 0.13 to 0.29 deg in 95 % of the time (9 drives); before that it can be worse than none. A blow that bends the mast is not noticed."""

    def __init__(self):
        self.yaw = self.lo = self.hi = self.since = None

    def __call__(self, f):
        yaw = math.atan2(f.R[1, 0], f.R[0, 0])
        if self.yaw is None:
            self.yaw = self.lo = self.hi = yaw
        self.yaw += math.remainder(yaw - self.yaw, 2 * math.pi)
        self.lo, self.hi = min(self.lo, self.yaw), max(self.hi, self.yaw)
        if self.since is None and self.hi - self.lo > math.radians(170):
            self.since = f.t
        return f.C.copy(), f.cal is not None or f.t - f.t0 > 60 or self.since is not None and f.t - self.since > 6


class Tile:
    def __init__(self, key):
        self.key = key
        self.t = np.full((N, N), -np.inf, np.float32)              # when last seen
        self.closed = np.zeros((N, N), bool)
        self.step = np.zeros((N, N), np.float16)
        self.grade = np.full((2, N, N), np.nan, np.float16)


@nb.njit(cache=True)
def lay(c, s, x, y, ox, oy, tile_t, tile_c, tile_s, tile_g, t, closed, step, grade):
    """One tile into the map: for every cell of the map under it the cell of the tile; the one seen last wins."""
    n, (h, w) = tile_t.shape[0], t.shape
    r = HALF * (abs(c) + abs(s))
    for i in range(max(0, int((y - r - oy) / CELL)), min(h, int((y + r - oy) / CELL) + 1)):
        for j in range(max(0, int((x - r - ox) / CELL)), min(w, int((x + r - ox) / CELL) + 1)):
            u, v = ox + (j + 0.5) * CELL - x, oy + (i + 0.5) * CELL - y
            a, b = int(math.floor((-s * u + c * v + HALF) / CELL)), int(math.floor((c * u + s * v + HALF) / CELL))
            if 0 <= a < n and 0 <= b < n and tile_t[a, b] > t[i, j]:
                t[i, j], closed[i, j], step[i, j] = tile_t[a, b], tile_c[a, b], tile_s[a, b]
                gx, gy = tile_g[0, a, b], tile_g[1, a, b]
                grade[0, i, j], grade[1, i, j] = c * gx - s * gy, s * gx + c * gy


@nb.njit(cache=True)
def cells(x, near=10.0, c=0.2):
    """Cells of one scan (points level, about the robot), for tests without autonomy's own map: middle x, middle y, closed (points more than 0.2 m apart in height)."""
    n = int(2 * near / c)
    lo, hi, k = np.full((n, n), 1e9), np.full((n, n), -1e9), np.zeros((n, n), np.int32)
    for p in x:
        i, j = int(math.floor((p[1] + near) / c)), int(math.floor((p[0] + near) / c))
        if 0 <= i < n and 0 <= j < n:
            lo[i, j], hi[i, j] = min(lo[i, j], p[2]), max(hi[i, j], p[2])
            k[i, j] += 1
    out = [(-near + (j + a) * c, -near + (i + b) * c, 1.0 if hi[i, j] - lo[i, j] > 0.2 else 0.0) for i in range(n) for j in range(n) if k[i, j] > 1 for a in (0.25, 0.75) for b in (0.25, 0.75)]
    return np.array(out)


class Mapper:
    def __init__(self, rules=None, start=None, loops=True):
        self.S, self.tiles, self.rules, self.number, self.sure = Slam(loops), [], rules, 0, True
        self.start, self.t, self.queue, self.times = start, -np.inf, collections.deque(), []
        self.loose, self.since, self.undone = [], -np.inf, 0       # loops that stand alone across a cut, with the keyframe at which they came and the ways of the next looks; time of the last cut; joinings taken back

    def gap(self, sound=None, far=math.inf):
        """sound, far: from LIO.anew: time of the last sound moment, metres it can have got away since then at most."""
        self.queue = collections.deque(q for q in self.queue if q[1] <= self.queue[-1][1] - LATE)
        self.flush()
        k = None if sound is None else int(np.searchsorted(self.times, sound, "right")) - 1
        self.S.gap(*((k, far) if k is not None and k >= 0 else ()))
        self.sure, self.since = False, self.queue[-1][1] if self.queue else self.t

    def _judge(self, loops, k):
        """A joining by one loop is provisional until a second look at the old side says the same. That look uses only what was seen after the joining: 3, 5, 8 and 10 m of way, then every 5 m the last 10 m, as long as the old side
        is near. It says the same if it passes the test for a place across a cut and lies where the joining says, or if 10 m of scans fit there without being the only place where they would. If it passes and lies elsewhere the
        joining is taken back; then only three loops can join again. loops: the loops before this keyframe. Returns True if something was taken back."""
        S, G = self.S, self.S.G
        have, G.loops = G.loops, loops
        new = [x for x in have if not any(x is y for y in loops) and not G.joined(x["t"], x["q"])]
        G.loops = have
        if new and sum(G.part(x["t"]) == G.part(new[-1]["t"]) and G.part(x["q"]) == G.part(new[-1]["q"]) for x in new) < 2:
            self.loose.append(dict(lp=new[-1], k=k, looks=[3.0, 5.0, 8.0, 10.0]))
        back = False
        for one in self.loose[:]:
            lp, on = one["lp"], S.way[-1] - S.way[one["k"]]
            G.loops = [x for x in G.loops if x is not lp]
            alone = not G.joined(lp["t"], lp["q"])
            if len(G.loops) == len(have) or any(same_story(x, lp, G) for x in G.loops):    # thrown out by the balancing, or there is a second one
                self.loose.remove(one)
            elif alone and one["looks"] and on >= one["looks"][0]:
                one["looks"] = one["looks"][1:] or [one["looks"][0] + 5.0]
                i = [j for j in range(max(one["k"] + 1, S.first), k + 1) if S.way[-1] - S.way[j] <= L.PIECE]
                old = [t for t in S.P if G.joined(t.key, lp["t"]) and np.linalg.norm((G.T[t.key] - G.T[i[len(i) // 2]])[:2, 3]) < 11.0] if len(i) > 5 and G.joined(k, lp["q"]) else []
                if old:
                    q, x, G.loops = S._piece(i, len(i) // 2), None, have

                    def reach(t):
                        D = L.inv(L.flat(G.T[t.key])) @ L.flat(G.T[q.key])
                        return D[0, 3], D[1, 3], heading(D), REACH[0] + REACH[1] * on, math.radians(REACH[2] + REACH[3] * math.sqrt(on))
                    x = look(q, old, lambda t: L.flat(G.T[t.key]), reach)
                    if x is not None and x["against"] < AGAINST and x["s"] > SCORE:
                        E = L.inv(G.T[x["t"]]) @ G.T[x["q"]] @ L.inv(x["D"])
                        w = abs(x["wq"] - lp["wq"]) + min(abs(x["wt"] - lp["wt"]), 60.0)
                        far = max(np.linalg.norm(E[:3, 3]) / (GUESS[0] + GUESS[1] * w), abs(heading(E)) / math.radians(GUESS[2] + GUESS[3] * math.sqrt(w)))
                        good = x["s"] > CROSS and x["lead"] > LEAD and (x["share"] > SHARE or x["share"] > 0.6 and far < 0.5)
                        if far < 1 and (good or on >= L.PIECE and x["share"] > SHARE):
                            self.loose.remove(one)
                        elif far > 1.5 and good:
                            self.loose.remove(one)
                            have = [y for y in have if y is not lp]
                            S.wait.append(lp)
                            S.reach.pop(G.part(lp["q"]), None)     # its guess is worth nothing any more
                            G.loops, back = have, True
                            G.T = G.balance()
                            self.undone += 1
            G.loops = have
        G.loops = [x for x in have if not any(x is y["lp"] for y in self.loose)]
        self.sure = G.joined(0, k)
        G.loops = have
        self.sure = self.sure or G.joined(0, k) and "provisional"
        return back

    def pose(self, k):
        """Level pose of a keyframe in the map."""
        return L.flat(self.S.G.T[k])

    def _feed(self, *what):
        """The first keyframe at once, everything else when it is LATE old."""
        self.queue.append(what)
        return self.flush(what[1] - LATE if self.tiles else np.inf)

    def flush(self, until=np.inf):
        moved = False
        while self.queue and self.queue[0][1] <= until:
            f, t, *a = self.queue.popleft()
            moved |= bool(f(*a, t))
        return moved

    def keyframe(self, T, x, t):
        return self._feed(self._keyframe, t, T, x)

    def learn(self, x, y, seen, closed, step, grade, t):
        """(The arrays are kept for a second: do not write into them.)"""
        if self.tiles:
            self._feed(self._learn, t, x, y, seen, closed, step, grade)

    def _keyframe(self, T, x, t):
        G = self.S.G
        if self.start is not None and not G.odo:                   # the map frame is that of the rules: the first pose is laid on the start
            self.off = self.start @ L.inv(L.flat(T))
        first = len(G.odo) in G.gaps
        loops = G.loops[:]
        moved = self.S.add(T, x)
        k = len(G.odo) - 1
        self.times.append(t)
        if not self.tiles or first or np.linalg.norm(T[:2, 3] - G.odo[self.tiles[-1].key][:2, 3]) > NEW:
            self.tiles.append(Tile(k))
        moved |= self._judge(loops, k)
        self.number += moved or first
        self.t = t
        return moved

    def _learn(self, x, y, seen, closed, step, grade, t):
        q = self.tiles[-1]
        A = L.inv(L.flat(self.S.G.odo[q.key]))
        x, y, closed = np.asarray(x)[seen], np.asarray(y)[seen], np.asarray(closed)[seen]
        a, b = np.floor((A[1, 0] * x + A[1, 1] * y + A[1, 3] + HALF) / CELL).astype(int), np.floor((A[0, 0] * x + A[0, 1] * y + A[0, 3] + HALF) / CELL).astype(int)
        k = (a >= 0) & (b >= 0) & (a < N) & (b < N)
        a, b = a[k], b[k]
        q.t[a, b], q.closed[a, b] = t, closed[k]
        if step is not None:
            q.step[a, b] = np.asarray(step)[seen][k]
        if grade is not None:
            g = np.asarray(grade)[:, seen][:, k]
            q.grade[0, a, b], q.grade[1, a, b] = A[0, 0] * g[0] + A[0, 1] * g[1], A[1, 0] * g[0] + A[1, 1] * g[1]

    def _off(self):
        return self.off if self.start is not None else np.eye(4)

    def p2m(self):
        """(c, s, tx, ty): from the odometry into the map, or None: it does not know where it is."""
        if not self.sure:
            return None
        G = self.S.G
        D = self._off() @ L.flat(G.T[-1]) @ L.inv(L.flat(G.odo[-1]))
        return math.cos(heading(D)), math.sin(heading(D)), float(D[0, 3]), float(D[1, 3])

    def prior(self):
        """The dict that stack.py knows, drawn from all tiles that hang together with the first."""
        ok = [q for q in self.tiles if self.S.G.joined(0, q.key)]
        P = [self._off() @ self.pose(q.key) for q in ok]
        c = np.array([p[:2, 3] for p in P])
        r = HALF * math.sqrt(2)
        lo, hi = np.floor((c.min(0) - r) / CELL) * CELL, c.max(0) + r
        if self.rules is not None:                                 # their raster, so that they need not be turned or shifted by parts of a cell
            o, n = np.asarray(self.rules["origin"], float), np.array(self.rules["closed"].shape[::-1])
            lo, hi = np.minimum(o - np.ceil((o - lo) / CELL) * CELL, o), np.maximum(hi, o + n * CELL)
        w, h = np.ceil((hi - lo) / CELL - 1e-6).astype(int)
        t, closed, step, grade = np.full((h, w), -np.inf, np.float32), np.zeros((h, w), bool), np.zeros((h, w), np.float32), np.full((2, h, w), np.nan, np.float32)
        for q, p in zip(ok, P):
            lay(p[0, 0], p[1, 0], p[0, 3], p[1, 3], lo[0], lo[1], q.t, q.closed, q.step.astype(np.float32), q.grade.astype(np.float32), t, closed, step, grade)
        out = dict(occ=closed, cell=CELL, origin=tuple(lo), step=step, grade=grade, seen=np.isfinite(t), own=t >= self.since, t=float(self.t))       # own: seen after the last cut, holds whatever becomes of the joining
        if self.rules is not None:
            i, j = np.round((o - lo) / CELL).astype(int)[::-1]
            for k in ("closed", "stairs"):
                if k in self.rules:
                    out[k] = np.zeros((h, w), bool)
                    out[k][i:i + n[1], j:j + n[0]] = self.rules[k]
            if "roads" in self.rules:
                out["roads"] = self.rules["roads"]
        return out
