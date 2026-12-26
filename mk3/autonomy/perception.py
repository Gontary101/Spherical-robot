"""
What the robot knows about the world around it, from its own sensors, in the odometry frame.

ElevationMap  2.5D grid, 5 cm cells, updated in a 12 x 12 m window around the robot and remembered beyond it (a robot that
              forgets explores the same dead end twice). Per cell: height and variance (Kalman), when it was last seen, when it
              was last hit, when a ray last crossed it at body height. Anything more than 0.8 m above the ground of its
              neighbourhood is overhead and ignored. Rays that cross a cell below its stored height take the obstacle away again.
Tracker       moving objects: points at body height where rays recently passed (violations of the known free space), clustered
              and followed by constant-velocity Kalman filters.
"""
import math

import numpy as np
from scipy import ndimage as ndi
from scipy.optimize import linear_sum_assignment

import paths  # noqa: F401
import spec
import fast
from fast import HAVE, alone, march, seen_through, through_floor

CELL = 0.05
HEAD = 0.80                       # the raised mast ends 0.72 m above the ground: higher things are not obstacles
AXLE = 0.297                      # axle above the ground
LOW, TALL = 0.12, 0.25            # counted as an object above LOW; people and most obstacles reach above TALL
TILE = 8                          # cells per ground-reference tile (0.4 m)
NEVER = -1e6
DRIFT = 0.008                     # m/s: 1 % of the distance at walking speed
R_BALL, HALF_LEN, HALF_ARM = spec.R_SPHERE * 1e-3, 0.50, 0.07


AROUND = np.array([[1, 1, 1], [1, 0, 1], [1, 1, 1]], bool)


class ElevationMap:
    N = 960                       # 48 m; recentred when the robot gets near the rim
    HALF = 120                    # cells: half window updated per scan (6 m)
    AZ = 72
    RAYS = 6000                   # LiDAR rays per scan as they arrive here, those without a return too (simworld.N_LIDAR; the Mid-360 itself: 20,000)

    def __init__(self, xy):
        n = self.N
        self.org = np.floor(np.asarray(xy, float) / (CELL * TILE)) * CELL * TILE - n * CELL / 2
        f = lambda v: np.full((n, n), v, np.float32)  # noqa: E731
        self.h, self.var = f(np.nan), f(1.0)
        self.eye, self.R = np.zeros(3), np.eye(3)                  # where the LiDAR is, attitude
        self.t_seen, self.t_hit, self.t_free = f(NEVER), f(NEVER), f(NEVER)
        self.up, self.born = f(0.0), f(NEVER)                      # born: when it became an object
        self.side = f(0.0)                                         # bearing from which it was seen then: a wall has two faces
        self.mx, self.my, self.mn = f(0.0), f(0.0), f(0.0)         # mean position of its returns in its first second, and their number
        self.lidar_exposed = True                                  # stack updates this before each scan, including controlled mast retraction
        self.t_az = np.full(self.AZ, NEVER)                        # when each direction of the LiDAR (from its front, 5 deg each) last returned anything at all
        self.hb, self.ev = np.zeros((n, n), np.int64), f(0.0)       # heights at which something was hit there, and how much that weighs against rays that pass (fast.march)
        self.thru, self.t_thru = np.zeros((n, n), np.int64), 0.0   # heights at which rays went through (bits: fast.march) in these 2 s, and shifted by 16 in the 2 s before
        self.gone = f(0.0)                                         # how surely the floor round each cell is there no longer (fast.seen_through: S)
        self.votes, self.t_hole = f(0.0), f(NEVER)                  # rays that went through the floor stored there (fast.seen_through); when that took it out of the map
        self.t = 0.0
        self.fine = FineMap()
        self.spot0 = True                                          # the first _guess
        self.spot = self.before = None                             # where the robot was put down (_guess); what an earlier map knew to be plain ground: f(X, Y)

    # ---------------------------------------------------------------- indexing
    def idx(self, x, y):
        return np.floor((np.asarray(y) - self.org[1]) / CELL).astype(np.int64), np.floor((np.asarray(x) - self.org[0]) / CELL).astype(np.int64)

    @staticmethod
    def _reference(low, own):
        """Height of the bare ground per cell from the lowest height per tile: the lowest around, along the slope of the ground there. Without the
        slope the ground of a 12 deg slope lies up to 0.25 m "above the ground" by itself and passes for things and people. low: inf where nothing is
        known; own: height to take when nothing is known at all."""
        bad = ~np.isfinite(low)
        if bad.all():
            return np.full((low.shape[0] * TILE,) * 2, own)
        w, z = CELL * TILE, np.pad(np.where(bad, np.nan, low), 1, constant_values=np.nan)
        S = []
        for d in (np.diff(z, axis=1)[1:-1], np.diff(z, axis=0)[:, 1:-1]):               # the median of 5 x 5 tiles: a wall, a kerb or a drop is a minority
            d = np.pad(d, 2, constant_values=np.nan)
            q = np.sort(np.lib.stride_tricks.sliding_window_view(d, (5, 5)).reshape(d.shape[0] - 4, d.shape[1] - 4, 25), 2)
            k = (~np.isnan(q)).sum(2)
            q = np.where(k >= 8, np.take_along_axis(q, (np.maximum(k - 1, 0) // 2)[..., None], 2)[..., 0], 0.0) / w
            q = q[:low.shape[0], :low.shape[1]]
            S.append(np.sign(q) * np.clip(np.abs(q) - 0.03, 0.0, 0.47))                 # flat but uneven ground stays without
        sx, sy = S
        mid = np.pad(low + (np.abs(sx) + np.abs(sy)) * (w - CELL) / 2, 1, constant_values=np.inf)     # the lowest cell is the one down the slope
        n = low.shape[0]
        g = np.min([mid[1 + a:1 + a + n, 1 + b:1 + b + n] - (a * sy + b * sx) * w for a in (-1, 0, 1) for b in (-1, 0, 1)], 0)
        bad = ~np.isfinite(g)
        if bad.any():
            ii, jj = ndi.distance_transform_edt(bad, return_distances=False, return_indices=True)
            g = g[ii, jj]
        u = (np.arange(TILE) - (TILE - 1) / 2) * CELL
        full = lambda q: np.repeat(np.repeat(q, TILE, 0), TILE, 1)  # noqa: E731
        return full(g) + full(sx) * np.tile(u, n)[None, :] + full(sy) * np.tile(u, n)[:, None]

    def window(self, xy, half):
        """Slices of a square window (multiple of TILE cells) around xy, and the world position of its corner."""
        i, j = self.idx(*xy)
        half = (half // TILE) * TILE
        i0 = int(np.clip((i // TILE) * TILE - half, 0, self.N - 2 * half))
        j0 = int(np.clip((j // TILE) * TILE - half, 0, self.N - 2 * half))
        return slice(i0, i0 + 2 * half), slice(j0, j0 + 2 * half), self.org + [j0 * CELL, i0 * CELL]

    def _recentre(self, xy):
        i, j = self.idx(*xy)
        m = self.HALF + 2 * TILE
        if m < i < self.N - m and m < j < self.N - m:
            return
        di, dj = [int(round((k - self.N // 2) / TILE)) * TILE for k in (i, j)]
        for a, fill in ((self.h, np.nan), (self.var, 1.0), (self.t_seen, NEVER), (self.t_hit, NEVER), (self.t_free, NEVER), (self.up, 0.0), (self.born, NEVER), (self.side, 0.0), (self.mx, 0.0), (self.my, 0.0), (self.mn, 0.0), (self.thru, 0), (self.hb, 0), (self.ev, 0.0), (self.votes, 0.0), (self.gone, 0.0), (self.t_hole, NEVER)):
            b = np.roll(a, (-di, -dj), (0, 1))
            for ax, d in ((0, di), (1, dj)):
                if d:
                    sl = [slice(None)] * 2
                    sl[ax] = slice(self.N - d, None) if d > 0 else slice(0, -d)
                    b[tuple(sl)] = fill
            a[:] = b
        self.org += [dj * CELL, di * CELL]

    # ---------------------------------------------------------------- update
    def level(self, pose, R, lidar, least=80):
        """Moves the map, as one piece, onto the ground of this scan, before that is laid down. The height of the pose wanders by centimetres while the robot goes to and
        fro in one place, and what is left of its tilt turns with it (the mast has play; before slam/lio.py knows the mounting it is 0.5 deg, 5 cm at 6 m): laid on
        top of each other as they come, two looks at level ground make steps of it, and it is closed. The scan itself is not changed, so nothing creeps after the
        map, and steps within map or scan stay what they are. Only small moves, and only where most of the ground that both know agrees."""
        P = lidar @ R.T
        r = np.hypot(P[:, 0], P[:, 1])
        P = P[(r > 0.6) & (r < 6.0)]
        i, j = self.idx(P[:, 0] + pose[0], P[:, 1] + pose[1])
        k = (i >= 0) & (j >= 0) & (i < self.N) & (j < self.N)
        q = i.clip(0, self.N - 1) * self.N + j.clip(0, self.N - 1)
        d = P[:, 2] + pose[2] - self.h.ravel()[q]
        k &= (np.abs(d) < 0.15) & (self.t_hit.ravel()[q] < 0)      # ground, not things
        _, q, n = np.unique(q[k], return_inverse=True, return_counts=True)
        if len(n) < least:
            return
        mean = lambda a: np.bincount(q, a[k]) / n  # noqa: E731
        d, X = mean(d), np.c_[np.ones(len(n)), mean(P[:, 0]), mean(P[:, 1])]
        f = np.array([np.median(d), 0.0, 0.0])
        for tol in (0.08, 0.05, 0.03):
            ok = np.abs(d - X @ f) < tol
            if ok.sum() < least:
                return
            f = np.linalg.solve(X[ok].T @ X[ok] + np.diag([0.0, 5.0, 5.0]), X[ok].T @ d[ok])
        if ok.mean() < 0.6:
            return
        f = np.clip(f, [-0.03, -0.012, -0.012], [0.03, 0.012, 0.012])                 # (3 cm and 0.7 deg from one scan to the next: the mast jumps by 0.57 deg)
        x, y = [(self.org[a] + (np.arange(self.N) + 0.5) * CELL - pose[a]).astype(np.float32) for a in (0, 1)]
        self.h += (f[0] + f[1] * x)[None, :].astype(np.float32) + (f[2] * y)[:, None].astype(np.float32)
        self.fine.shift(f, pose)

    def update(self, t, pose, R, lidar_o, lidar, depth, tracker=None, stands=True):
        """pose: x, y, z of the axle centre. R: body attitude in the odometry frame. lidar_o: optical centre, body frame. lidar,
        depth: points in the body frame. stands: both wheels carry load, and slam knows where that is: the only proof that there is ground under the robot, which no
        sensor sees (_guess)."""
        self.t = t
        self._recentre(pose[:2])
        if t - self.t_thru > 2.0:
            self.thru, self.t_thru = (self.thru & 0xFFFF) << 16, t
        o = pose + R @ lidar_o
        self.eye, self.R = o, np.ascontiguousarray(R)
        self.t_az[np.floor(np.arctan2(lidar[:, 1], lidar[:, 0]) / (2 * math.pi) * self.AZ).astype(int) % self.AZ] = t
        L = lidar @ R.T + pose
        L = L[_isolated(L, o)]
        D = depth @ R.T + pose
        ch, sh = R[:2, 0] / math.hypot(R[0, 0], R[1, 0])
        L, D = [q[~outline(q[:, 0] - pose[0], q[:, 1] - pose[1], ch, sh, -0.02)] for q in (L, D)]     # nothing is inside the robot
        sl_i, sl_j, corner = self.window(pose[:2], self.HALF)
        n = 2 * (self.HALF // TILE) * TILE
        if HAVE and len(L):
            L = L[~through_floor(o, L, corner[0], corner[1], CELL, self.h[sl_i, sl_j], self.hb[sl_i, sl_j])]
            V = np.maximum(self.votes[sl_i, sl_j], 0.0) * 0.7
            G = self.gone[sl_i, sl_j].copy()
            c, held = seen_through(o, L, D, corner[0], corner[1], CELL, self.h[sl_i, sl_j], pose[2] - AXLE, self.hb[sl_i, sl_j], V, G, self.t_hole[sl_i, sl_j], t, self.RAYS)
            L, self.gone[sl_i, sl_j] = L[~held], G
            self.votes[sl_i, sl_j] = V
            i, j = c // n + sl_i.start, c % n + sl_j.start
            self.h[i, j], self.var[i, j], self.ev[i, j], self.t_hole[i, j] = np.nan, 1.0, 0.0, t
        P = np.concatenate([L, D])
        k = len(L)
        ix, iy = np.floor((P[:, 0] - corner[0]) / CELL).astype(np.int64), np.floor((P[:, 1] - corner[1]) / CELL).astype(np.int64)
        inside = (ix >= 0) & (iy >= 0) & (ix < n) & (iy < n)
        layers = (self.h, self.var, self.t_seen, self.t_hit, self.t_free, self.up, self.born, self.side, self.mx, self.my, self.mn, self.thru, self.hb, self.ev)
        h, var, seen, hit, free, up, born, side, mx, my, mn, thru, hb, ev = win = [a[sl_i, sl_j].copy() for a in layers]          # contiguous: ravel() is a view
        # ground reference: lowest height per tile and its neighbours
        nt = n // TILE
        hn = np.where(np.isnan(h) | alone(h), np.inf, h)
        g, new = [a.reshape(nt, TILE, nt, TILE).min((1, 3)).astype(np.float64) for a in (hn, np.where(seen > t - 5.0, hn, np.inf))]
        ti = (iy[inside] // TILE) * nt + ix[inside] // TILE
        # of a tile's returns the lowest tenth is skipped: some lie below the ground
        o_ = np.lexsort((P[inside, 2], ti))
        tt, zt = ti[o_], P[inside, 2][o_]
        cnt = np.bincount(tt, minlength=nt * nt)
        at = np.r_[0, np.cumsum(cnt)[:-1]] + cnt // 10 + 1
        got = cnt >= 4
        gf = new.ravel()
        gf[got] = np.minimum(gf[got], zt[at[got]])
        # heights seen long ago are off by the drift since then: they count where they are clearly lower, or nothing newer is there
        g = np.where(np.isfinite(new) & (new < g + 0.16), new, g)
        g = self._reference(g, pose[2] - AXLE)
        self.g, self.g_slices = g, (sl_i, sl_j)
        c = np.where(inside, iy.clip(0, n - 1) * n + ix.clip(0, n - 1), 0)
        gp = g[iy.clip(0, n - 1), ix.clip(0, n - 1)]
        zr = np.where(inside, P[:, 2] - gp, 9.0)
        # rays that crossed cells at body height: free there, and evidence against anything stored higher than the ray
        fr = None if HAVE else self._march(o, L[inside[:k]], corner, n, g, h)
        free0, thru0 = (free.copy(), thru.copy()) if HAVE else (free, thru)     # what was known before this scan
        dyn = np.zeros(len(P), bool)
        if tracker is not None:
            tracker.own = pose[2] - AXLE
            dyn[:k] = tracker.update(t, L, o, zr[:k], inside[:k], c[:k], free0, thru0, hit, born, h, g, n, corner)
            dyn[k:] = tracker.near(D)
        use = inside & (zr < HEAD) & ~dyn
        self._fuse(t, P[use], c[use], zr[use], use[:k].sum(), o, h, var, seen, hit, up, born, side, (mx, my, mn), hb, ev)
        # one deep cell in the middle of ground is no pit but a return from below it (dust, reflections); it would lower the reference for all round it
        seen_ = np.where(np.isnan(h), np.inf, h)
        lone = (h < ndi.minimum_filter(seen_, footprint=AROUND) - 0.05) & (ndi.uniform_filter(np.isfinite(seen_).astype(np.float32), 3) * 9 > 4.5)
        h[lone], var[lone], ev[lone], hb[lone] = np.nan, 1.0, 0.0, 0
        if HAVE and k:
            E = L if len(L) <= 3000 else L[np.random.default_rng(int(t * 1000)).choice(len(L), 3000, replace=False)]
            gone = march(o, E, corner[0], corner[1], CELL, n, g, 1, h, free, thru, up, hit, hb, ev, t, 0.05, 6.0, 0.12)
            born.ravel()[gone], hb.ravel()[gone], ev.ravel()[gone] = NEVER, 0, 0.0
            h.ravel()[gone], var.ravel()[gone] = np.nan, 1.0       # not there, but how deep the ground is there has yet to be seen
            c = gone[V.ravel()[gone] > 0.0]
            self.t_hole[c // n + sl_i.start, c % n + sl_j.start] = t
        elif fr is not None:
            f = fr[0]
            free.ravel()[f], thru.ravel()[f] = t, 0xFFFF
            hh, hv, u = h.ravel(), var.ravel(), up.ravel()
            under = fr[1]
            u[under] = 0.0
            gone = under[(hit.ravel()[under] < t - 0.45)]
            hh[gone], hv[gone] = np.nan, 1.0
        # where the robot is there is no object, whatever was taken for one before
        a = slice(int((pose[1] - corner[1]) / CELL) - 12, int((pose[1] - corner[1]) / CELL) + 13)
        b = slice(int((pose[0] - corner[0]) / CELL) - 12, int((pose[0] - corner[0]) / CELL) + 13)
        X, Y = np.meshgrid(corner[0] + (np.arange(b.start, b.stop) + 0.5) * CELL - pose[0], corner[1] + (np.arange(a.start, a.stop) + 0.5) * CELL - pose[1])
        with np.errstate(invalid="ignore"):
            wrong = outline(X, Y, ch, sh, -0.03) & (h[a, b] > pose[2] - AXLE + 0.22 + 0.3 * np.hypot(X, Y))
        h[a, b][wrong], hit[a, b][wrong], born[a, b][wrong] = np.nan, NEVER, NEVER
        # and under it there is ground, whatever took its height out of the map (a thing forgotten, _stuck): from where it stands no sensor sees it again, and it
        # does not move onto ground nobody has seen: it would stand there for good
        if self.spot == () and stands:
            a, b = [int((pose[k] - corner[k]) / CELL) for k in (1, 0)]
            if np.isnan(h[a - 2:a + 3, b - 2:b + 3]).any() and self.t_hole[sl_i, sl_j][a - 8:a + 9, b - 8:b + 9].max() < t - 20.0:
                self.spot = None
        if self.spot != () and (self.spot is not None or stands):
            self._guess(pose, h, var, seen, corner, n)
        for a, b in zip(layers, win):
            a[sl_i, sl_j] = b
        q = use & (zr < 0.45 + 1.0 * np.abs(P[:, 0] - pose[0]) + 1.0 * np.abs(P[:, 1] - pose[1]))
        F = P[q]
        d = F - o
        r = np.linalg.norm(d, axis=1)
        sr = np.where(np.arange(len(P))[q] < k, 0.02, 0.02 * r)
        # range noise seen in the height, and what 2 cm of ground shift does to it (attitude, neighbours in the cell)
        self.fine.update(t, F, (sr * d[:, 2] / r) ** 2 + 0.004 ** 2, pose[:2], pose[2] - AXLE, self)

    def _fuse(self, t, P, c, zr, nl, o, h, var, seen, hit, up, born, side, mean, hb, ev):
        if len(c) == 0:
            return
        hh, vv, ss, tt, uu = [a.ravel() for a in (h, var, seen, hit, up)]
        n = h.size
        top = np.full(n, -np.inf)
        np.maximum.at(top, c, P[:, 2])
        near = P[:, 2] > top[c] - 0.03                                 # the top surface: points within 3 cm of the highest
        d = P - o
        r = np.linalg.norm(d, axis=1)
        hr = np.hypot(d[:, 0], d[:, 1])
        s = np.where(np.arange(len(P)) < nl, 0.02, 0.02 * r) * np.abs(d[:, 2]) / r + 0.004 + 0.002 * hr       # last: attitude error
        w = 1.0 / s ** 2
        W_ = np.bincount(c[near], w[near], n)
        Z = np.bincount(c[near], w[near] * P[near, 2], n)
        cnt = np.bincount(c[near], minlength=n)
        cells = np.flatnonzero(cnt)
        far = np.zeros(n)
        far[c] = 0.002 * hr                                          # common to all points of a scan: averaging does not help
        z, r2, m = Z[cells] / W_[cells], 1.0 / W_[cells] + 0.004 ** 2 + far[cells] ** 2, cnt[cells]
        old, pv = hh[cells], vv[cells] + 0.002 ** 2 + (DRIFT * np.clip(t - ss[cells], 0, 15)) ** 2      # the pose drifts meanwhile
        new = np.isnan(old)
        df = np.where(new, 0.0, z - old)
        obj = np.zeros(n, bool)
        obj[c[zr > LOW]] = True
        deep = np.zeros(n, bool)                                     # far below its surroundings: seen twice, or it is not true
        deep[c[zr < -LOW]] = True
        ob = obj[cells]
        # heights that agree are fused; a higher return needs a second one; a lower one says nothing (the foot of an object is
        # seen too): only rays passing through take an object away. Ground that turns out lower is believed slowly
        tol = np.maximum(0.05, 3 * np.sqrt(pv + r2))
        same = ~new & (np.abs(df) < tol)
        K = pv / (pv + r2)
        hh[cells[same]] = old[same] + (K * df)[same]
        vv[cells[same]] = np.maximum((1 - K) * pv, 0.5 * far[cells] ** 2)[same]
        uu[cells[same]] = np.maximum(uu[cells[same]] - 0.25, 0.0)    # nothing but the ground this time
        rise = ~same & (new | (df > 0))
        uu[cells[rise]] += np.minimum(m[rise], 1.0)                  # a second scan, that is, and no ray through it in between
        first = rise & ((uu[cells] >= 2) | (new & ~ob & ~deep[cells]))
        hh[cells[first]], vv[cells[first]], uu[cells[first]] = z[first], r2[first], 0.0
        lower = ~new & (df <= -tol) & ~ob
        ee, bb = ev.ravel(), hb.ravel()
        ee[cells[lower]] -= m[lower]
        lower &= (tt[cells] < t - 1.0) & (ee[cells] <= 0)
        bb[cells[lower]] = 0
        hh[cells[lower]], vv[cells[lower]] = z[lower], r2[lower]
        ss[cells] = t
        ob = cells[ob]
        tt[ob] = t
        q = zr > 0.15
        bb[ob] &= 0xFFFF                                             # (what has passed counts from the last hit on)
        np.bitwise_or.at(bb, c[q], 1 << (np.floor(P[q, 2] * 10.0).astype(np.int64) & 15))
        ee[ob] = np.minimum(np.maximum(ee[ob], 0.0) + 4.0 * np.minimum(np.bincount(c[zr > LOW], minlength=n)[ob], 3), 60.0)
        b = born.ravel()
        nb = ob[b[ob] < 0]
        b[nb] = t
        k = np.zeros(n, np.int64)
        k[c] = np.arange(len(c))
        side.ravel()[nb] = np.arctan2(d[k[nb], 1], d[k[nb], 0])
        mx, my, mn = [a.ravel() for a in mean]
        mn[nb] = 0.0
        q = ob[b[ob] > t - 1.0]
        if len(q):
            o_ = zr > TALL
            add = np.bincount(c[o_], minlength=n)[q]
            tot = np.maximum(mn[q] + add, 1.0)
            for a, u in ((mx, P[o_, 0]), (my, P[o_, 1])):
                a[q] = (a[q] * mn[q] + np.bincount(c[o_], u, n)[q]) / tot
            mn[q] += add

    def _march(self, o, E, corner, n, g, h, step=0.07, rmax=6.0, nmax=2000):
        """Cells crossed by a sample of the rays between the sensor and their returns: (crossed at body height, crossed below
        the stored height)."""
        if len(E) == 0:
            return None
        if len(E) > nmax:
            E = E[np.random.default_rng(int(self.t * 1000)).choice(len(E), nmax, replace=False)]
        d = E - o
        L = np.hypot(d[:, 0], d[:, 1])
        s = np.arange(0.35, rmax, step, dtype=np.float32)
        k = s[None, :] < (L - 0.12)[:, None]
        q = (s[None, :] / L[:, None].astype(np.float32))[k]
        ray = np.nonzero(k)[0]
        z = (o[2] + d[ray, 2] * q).astype(np.float32)
        ix = ((o[0] - corner[0] + d[ray, 0] * q) / CELL).astype(np.int64)
        iy = ((o[1] - corner[1] + d[ray, 1] * q) / CELL).astype(np.int64)
        ok = (ix >= 0) & (iy >= 0) & (ix < n) & (iy < n)
        ix, iy, z = ix[ok], iy[ok], z[ok]
        zr = z - g[iy, ix]
        c = iy * n + ix
        body = (zr > 0.12) & (zr < 1.1)
        hz = h[iy, ix]
        with np.errstate(invalid="ignore"):
            under = (hz - z > 0.05)
        return c[body], c[under]

    def _guess(self, pose, h, var, seen, corner, n, r=0.6):
        """The spot the robot was put down on is hidden from every sensor by its own tyres, but it is ground. Until it is seen, it
        is filled from the ground around it: the plane through that, bent to meet it (weights 1 / distance^3). So is what the map before this one
        had seen as plain ground within 1.2 m: beside its tyres the robot hides up to a metre from the LiDAR."""
        if self.spot is None:
            x, y = [corner[k] + (np.arange(n) + 0.5) * CELL for k in (0, 1)]
            X, Y = np.meshgrid(x, y)
            m = np.hypot(X - pose[0], Y - pose[1])
            r = r if self.spot0 else 0.45                          # later: no further than a foot at rest may stand from an edge (0.32 + 0.20 m), or it fills a drop
            self.spot0 = False
            m = ((m < r) | (m < 2 * r) & self.before(X, Y) if self.before is not None else m < r) & np.isnan(h)
            self.spot, self.before = (np.c_[X[m], Y[m]], self.t, pose[:2].copy(), pose[2] - AXLE), None
        Q, t0, xy, zc = self.spot
        i, j = [((Q[:, k] - corner[k]) / CELL).astype(np.int64) for k in (1, 0)]
        ok = (i >= 0) & (j >= 0) & (i < n) & (j < n)
        i, j = i[ok], j[ok]
        k = (seen[i, j] <= t0) if self.t > t0 else np.ones(len(i), bool)
        i, j = i[k], j[k]
        if len(i) == 0 or np.hypot(*(pose[:2] - xy)) > 4.0:
            self.spot = ()
            return
        h[i, j] = np.nan
        a, b = [slice(max(q.min() - 6, 0), q.max() + 7) for q in (i, j)]
        g = h[a, b]
        u, v = np.nonzero(np.isfinite(g) & (np.abs(g - zc) < 0.25))
        z = np.full(len(i), zc)
        if len(u) > 30:
            z = g[u, v].astype(float)
            A = np.c_[u, v, np.ones(len(u))]
            w = np.ones(len(u), bool)
            for _ in range(3):                                     # objects beside the robot are not part of the ground
                p = np.linalg.lstsq(A[w], z[w], rcond=None)[0]
                q = np.abs(z - A @ p) < 0.08
                w = q if q.sum() > 30 else w
            w = np.flatnonzero(w)[::1 + int(w.sum()) // 800]
            u, v, z, A = u[w], v[w], z[w], A[w]
            D = 1.0 / ((i[:, None] - a.start - u) ** 2 + (j[:, None] - b.start - v) ** 2) ** 1.5
            z = np.c_[i - a.start, j - b.start, np.ones(len(i))] @ p + D @ (z - A @ p) / D.sum(1)
        h[i, j], var[i, j], seen[i, j] = z, 0.03 ** 2, t0

    def forget(self, xy, r, before):
        """Drop objects near xy that nothing has hit since `before`."""
        si, sj, c = self.window(xy, int(r / CELL) + TILE)
        old = (self.t_hit[si, sj] < before) & (self.t_hit[si, sj] > NEVER / 2)
        self.h[si, sj] = np.where(old, np.nan, self.h[si, sj])
        self.t_hit[si, sj] = np.where(old, NEVER, self.t_hit[si, sj])

    def height(self, xs, ys):
        """Ground height at odometry-frame points, for the low-level controller."""
        return self.fine.height(xs, ys)


class Ground:
    """What the low level gets as `height`: ground(xs, ys) = height of the ground, ground.steps(xs, ys) = height (m) of the low straight steps there as the
    planner judges them (Terrain.tall_at; 0 where never looked), so that both slow down for the same number. Odometry frame."""

    def __init__(self, terrain):
        self.t = terrain

    def __call__(self, xs, ys):
        return self.t.m.height(xs, ys)

    def steps(self, xs, ys):
        i, j = self.t.m.idx(np.asarray(xs, float), np.asarray(ys, float))
        ok = (i >= 0) & (j >= 0) & (i < self.t.m.N) & (j < self.t.m.N)
        return np.where(ok, self.t.tall_at[i.clip(0, self.t.m.N - 1), j.clip(0, self.t.m.N - 1)], 0.0)


class FineMap:
    """The ground around the robot (3.2 x 3.2 m) in 2 cm cells for placing wheels and tips: depth images and near LiDAR returns,
    sharpened at edges, holes filled. Ring buffer in the odometry frame."""
    CELL, N = 0.02, 160
    LOW = 0.036                              # m, edges up to this on the coarse map (25 to 45 mm in truth) are always shown: under one tyre they tip the robot over unless the controller sees them
    FACE = 0.018                             # m, scatter of the heights in one cell beyond the sensors' noise
    GENTLE = math.tan(math.radians(25))      # the steepest slope driven; the climber starts at 27 deg (control/climb.py, ROLL)

    def __init__(self):
        n = self.N
        self.H, self.V, self.G, self.NG = np.zeros((n, n)), np.ones((n, n)), np.zeros((n, n)), np.zeros((n, n))
        self.T, self.W, self.S, self.F = np.full((n, n), -1.0), np.zeros((n, n)), np.zeros((n, n)), np.zeros((n, n))
        self.lo = None
        self.out = None

    def shift(self, g, xy):
        """Raise the map by g[0] and turn it by the slopes g[1:] about xy (ElevationMap.level)."""
        if self.lo is not None:
            x, y = [(self.lo[a] + (np.arange(self.N) - self.lo[a]) % self.N + 0.5) * self.CELL - xy[a] for a in (0, 1)]
            up = g[0] + g[1] * x[None, :] + g[2] * y[:, None]
            self.H += up
            self.G += up

    def _move(self, xy):
        """Forget the cells that leave the window."""
        n = self.N
        lo = np.floor(np.asarray(xy) / self.CELL).astype(int) - n // 2
        if self.lo is not None:
            for ax, d in ((1, lo[0] - self.lo[0]), (0, lo[1] - self.lo[1])):
                if d:
                    old = self.lo[1 - ax]
                    k = np.arange(old, old + d) if d > 0 else np.arange(old + n + d, old + n)
                    k = np.unique(k % n) if abs(d) < n else slice(None)
                    k = (k, slice(None)) if ax == 0 else (slice(None), k)
                    self.T[k], self.W[k] = -1.0, 0.0
        self.lo = lo

    def update(self, t, P, s2, xy, z0, coarse):
        """P: points on the ground and on low objects; s2: variances of their heights; coarse: ElevationMap, for the holes."""
        n, c = self.N, self.CELL
        self._move(xy)
        self.F *= 0.9                                               # fresh looks count: the believed position may have slipped since the old ones
        fast.fuse_patch(self.H, self.V, self.T, P, s2, c, self.lo[0] * c, self.lo[1] * c, t, self.W, self.G, self.NG, self.S, self.F, self.FACE)
        ii, jj = (self.lo[1] + np.arange(n)) % n, (self.lo[0] + np.arange(n)) % n
        h, w = self.H[np.ix_(ii, jj)], self.W[np.ix_(ii, jj)]
        # range noise carries returns past the rim of a drop: the ground ends where the density of returns has fallen to half
        have = w > 0
        mean = ndi.uniform_filter(w, 9) / np.maximum(ndi.uniform_filter(have.astype(float), 9), 0.05)
        have &= (w > 0.45 * mean) | (mean < 4.0)
        if have.sum() > 50:
            d, (a, b) = ndi.distance_transform_edt(~have, return_indices=True)
            # The face of a step returns any height between the two, ten times as densely as the treads, and noise spreads it over the cells before and
            # behind it. Those behind are seen again from nearer, those before it soon hide under the robot and keep what was wrong: taken for ground
            # they draw the step 20 mm nearer. So where its returns are densest is the step, and the treads reach up to there.
            face = have & (self.S[np.ix_(ii, jj)] > self.FACE ** 2)
            if face.any():
                h = fast.off_the_face(h, face, ndi.gaussian_filter(self.F[np.ix_(ii, jj)], 1.5))
            h = fast.fill_shadows(h[a, b], d, xy[1] / c - self.lo[1], xy[0] / c - self.lo[0], 20)
        else:
            d = np.full(h.shape, 99.0)
        far = d > 3                                                 # more than 6 cm from any return: what the coarse map says
        if far.any():
            a, b = np.nonzero(far)
            i, j = coarse.idx((self.lo[0] + b + 0.5) * c, (self.lo[1] + a + 0.5) * c)
            q = coarse.h[i.clip(0, coarse.N - 1), j.clip(0, coarse.N - 1)]
            ok = np.isfinite(q)
            h[a[ok], b[ok]] = q[ok]
            if have.sum() <= 50:
                h[a[~ok], b[~ok]] = z0
        out = np.empty_like(h)
        fast.kuwahara(h, out, 4)
        self.sure = ~far                                            # measured, not filled in
        self.out = self.shown = (out, self.lo[0] * c, self.lo[1] * c)

    def hide(self, coarse, tall, edge, xy, line=None):
        """What the controller may take for ground. It climbs whatever stands in its way, so of the edges it is shown only those
        that the planner has decided to cross (line: point, direction; 0.25 m to either side of it) and low ones, obstacles (tall) never.
        Seen from the robot (xy) the ground in front of them simply goes on behind. What is left there is shown no steeper than
        GENTLE: the path of the axle, a running maximum of it, cannot be steeper either, and only steep places start the climber.
        Both masks are on the coarse map."""
        p, x0, y0 = self.out
        x, y = x0 + (np.arange(self.N) + 0.5) * self.CELL, y0 + (np.arange(self.N) + 0.5) * self.CELL
        i, j = coarse.idx(x, y)
        k = np.ix_(i.clip(0, coarse.N - 1), j.clip(0, coarse.N - 1))
        m = ndi.binary_dilation(edge[k] > self.LOW, iterations=2)
        way = np.zeros(m.shape, bool)
        if line is not None:
            way = np.abs(-line[3] * (x[None, :] - line[0]) + line[2] * (y[:, None] - line[1])) < 0.25
            m &= ~way
            # the confirmed edge itself: sensors smear it over 10 - 15 cm, the planner has measured where it is along 1.4 m
            u = line[2] * (x[None, :] - line[0]) + line[3] * (y[:, None] - line[1])
            a, b = np.nonzero(way & (np.abs(u) < 0.09))
            d = (np.where(u[a, b] > 0, 0.09, -0.09) - u[a, b]) / self.CELL
            p = p.copy()
            p[a, b] = self.out[0][np.rint(a + d * line[3]).astype(int).clip(0, self.N - 1), np.rint(b + d * line[2]).astype(int).clip(0, self.N - 1)]
        # Tall things, and what belongs to them: 6 cm round them, where returns from the foot of a wall reach into the floor's last cells here, and holes that were
        # filled with their height. Left in, `gentle` made a hill of them that reached under the robot, up to 0.2 m high (23 Dec)
        T = ndi.binary_dilation(tall[k], iterations=3) if tall[k].any() else tall[k]
        if T.any() and self.sure.any():
            a, b = ndi.distance_transform_edt(~self.sure, return_distances=False, return_indices=True)
            T |= ~self.sure & T[a, b]
        m |= tall[k] | T & ~way
        if m.any():
            p = fast.hold(p, m, (xy[1] - y0) / self.CELL - 0.5, (xy[0] - x0) / self.CELL - 0.5)
        p = fast.gentle(p, way, self.GENTLE * self.CELL)
        self.shown = (p, x0, y0)

    def guessed(self, x, y, c, s, v, w, half=0.16, reach=1.4):
        """Metres the tyres can roll on this way (v, w: speed and turn rate) before one of them comes to ground whose height is only filled in
        over a stretch of 6 cm or more: a step there would not be in what the controller gets. (Where the tyres stand now does not count.)"""
        d = np.arange(0.06, reach, self.CELL)
        a = (w / v if abs(v) > 0.05 else 0.0) * d * (1 if v > 0 else -1) + math.atan2(s, c)
        sg = 1 if v >= 0 else -1
        X, Y = x + sg * np.cumsum(np.cos(a)) * self.CELL, y + sg * np.cumsum(np.sin(a)) * self.CELL
        bad = np.zeros(len(d), bool)
        for q in (-half, half):
            j, i = ((X - q * np.sin(a) - self.out[1]) / self.CELL).astype(int), ((Y + q * np.cos(a) - self.out[2]) / self.CELL).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < self.N) & (j < self.N)
            m = np.zeros(len(d), bool)
            m[ok] = ~self.sure[i[ok], j[ok]]
            bad |= m
        run = bad[:-2] & bad[1:-1] & bad[2:]
        return float(d[int(np.argmax(run))]) if run.any() else reach

    def height(self, xs, ys):
        """Bilinear on continuous ground, nearest cell at edges."""
        p, x0, y0 = self.shown
        m = self.N - 1
        fx = np.clip((np.asarray(xs, float) - x0) / self.CELL - 0.5, 0, m - 1e-6)
        fy = np.clip((np.asarray(ys, float) - y0) / self.CELL - 0.5, 0, m - 1e-6)
        fx, fy = np.broadcast_arrays(fx, fy)
        j, i = fx.astype(np.int64), fy.astype(np.int64)
        u, v = fx - j, fy - i
        a, b, c, d = p[i, j], p[i, j + 1], p[i + 1, j], p[i + 1, j + 1]
        hi, lo = np.maximum(np.maximum(a, b), np.maximum(c, d)), np.minimum(np.minimum(a, b), np.minimum(c, d))
        z = (1 - v) * ((1 - u) * a + u * b) + v * ((1 - u) * c + u * d)
        return np.where(hi - lo < 0.015, z, p[i + (v > 0.5), j + (u > 0.5)])


def holding(L):
    """How badly the position is held by what stands upright within 15 m (points relative to the axle, level): 0 things on both sides, 1 on one side,
    2 in under a sixth of the directions."""
    r = np.hypot(L[:, 0], L[:, 1])
    k = (r < 15.0) & (L[:, 2] + AXLE > 0.4 + 0.15 * r)
    k = np.bincount((np.arctan2(L[k, 1], L[k, 0]) / math.pi * 17.99 + 18).astype(int), minlength=36) >= 3
    return 2 if k.sum() < 6 else 1 if (k & np.roll(ndi.maximum_filter1d(k, 3, mode="wrap"), 18)).sum() < 4 else 0


def outline(x, y, c, s, margin=0.0):
    """Points (relative to the axle centre) under the robot: the ball and the two arms along the heading (c, s)."""
    a, b = x * c + y * s, -x * s + y * c
    return (x * x + y * y < (R_BALL + margin) ** 2) | ((np.abs(a) < HALF_LEN + margin) & (np.abs(b) < HALF_ARM + margin))


def _isolated(P, o):
    """Keep returns that have neighbours: a surface returns a cluster, dust single points. The number of neighbours asked for
    follows from how many rays a 12 cm patch gets at that range."""
    if len(P) == 0:
        return np.zeros(0, bool)
    r = np.linalg.norm(P - o, axis=1)
    q = np.floor((P - o) / 0.12).astype(np.int64) + 512
    key = (q[:, 0] << 20) | (q[:, 1] << 10) | q[:, 2]
    u, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    tot = cnt.astype(float)
    for d in (1 << 20, 1 << 10, 1):                                # plus the six face neighbours
        for s in (d, -d):
            k = np.searchsorted(u, u + s).clip(0, len(u) - 1)
            tot += np.where(u[k] == u + s, cnt[k], 0)
    dens = len(P) / (2 * math.pi * 1.0)                            # rays per steradian (the field of view is ~6 sr)
    need = np.clip(0.15 * dens * (0.12 / np.maximum(r, 0.2)) ** 2, 1.0, 9.0)
    return (tot[inv] - 1 >= need) | (r > 4.0)


class Track:
    n_id = 0

    def __init__(self, z, t, mid=0.0):
        self.mid = mid                                                 # height of its middle
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.P = np.diag([0.05 ** 2, 0.05 ** 2, 1.0, 1.0])
        self.t0 = self.t = self.seen = t
        self.z0 = z.copy()
        self.left = False                                              # the place it came from seen empty since
        self.hits, self.moving, self.person, self.new = 1, False, False, 1.0       # new: share of its points where a moment ago nothing was
        self.r = 0.25
        self.still, self.spot = 0.0, (z[0], z[1], t)
        self.far = 0.0                                                 # farthest it has been from where it was first seen
        self.trail = [[t, z[0], z[1], False]]                          # where it has been, every 10 cm; have rays gone through there since?
        Track.n_id += 1
        self.id = Track.n_id

    def predict(self, t):
        dt = max(t - self.t, 0.0)
        self.t = t
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        self.x = F @ self.x
        q = 3.0 ** 2
        G = np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]]) * q * 0.5
        Q = np.zeros((4, 4))
        Q[np.ix_([0, 2], [0, 2])] = G
        Q[np.ix_([1, 3], [1, 3])] = G
        self.P = F @ self.P @ F.T + Q

    def correct(self, z, t, dt, new=1.0):
        H = np.eye(2, 4)
        S = H @ self.P @ H.T + np.eye(2) * 0.05 ** 2
        e = z - self.x[:2]
        if e @ np.linalg.solve(S, e) > 12.0:                       # people stop and start abruptly
            self.P[2, 2] += 1.0
            self.P[3, 3] += 1.0
            S = H @ self.P @ H.T + np.eye(2) * 0.05 ** 2
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ e
        self.P = (np.eye(4) - K @ H) @ self.P
        self.seen, self.hits = t, self.hits + 1
        sp = math.hypot(*self.x[2:])
        gone = np.linalg.norm(z - self.z0)
        self.new += 0.3 * (new - self.new)
        # who walks comes into places that were seen empty; of a thing that stands, ever other parts come into view as the robot goes by
        if self.hits >= 4 and sp > 0.25 and gone > max(0.22, 0.4 * sp * (t - self.t0)) and self.new > 0.5:
            self.moving = self.person = True
        if sp < 0.15:
            self.moving = False
        if math.hypot(self.x[0] - self.spot[0], self.x[1] - self.spot[1]) > 0.35:
            self.spot = (self.x[0], self.x[1], t)
        self.still = t - self.spot[2]
        if math.hypot(self.x[0] - self.trail[-1][1], self.x[1] - self.trail[-1][2]) > 0.10:
            self.trail = self.trail[-59:] + [[t, self.x[0], self.x[1], False]]

    def left_open(self, o, L):
        """Do rays go through at least half of the places it has left (0.45 m and more from where it is now), at its height? Things that come into view piece by piece
        as the robot drives by, or a wall behind a door that is ajar, move as well, but the pieces seen first are still there, or hidden again."""
        far = [q for q in self.trail if math.hypot(q[1] - self.x[0], q[2] - self.x[1]) > 0.45]
        for q in far:
            if not q[3]:
                u, w = q[1] - o[0], q[2] - o[1]
                r = max(math.hypot(u, w), 0.1)
                a = ((L[:, 0] - o[0]) * u + (L[:, 1] - o[1]) * w) / r                 # how far each ray goes in that direction
                k = L[a > r + 0.25]
                e = r / a[a > r + 0.25]
                q[3] = bool((np.hypot(o[0] + (k[:, 0] - o[0]) * e - q[1], o[1] + (k[:, 1] - o[1]) * e - q[2]) + 0.5 * np.abs(o[2] + (k[:, 2] - o[2]) * e - self.mid) < 0.10).any())
        return 2 * sum(q[3] for q in far) >= len(far) > 0


class Tracker:
    guard_split_clusters = False
    guard_merged_clusters = False
    shadow_search = False
    protect_sightline = False
    hold_merged = False
    COAST, STAND = 1.2, 20.0       # s a track lives without being seen; if it stood and the place has not been seen empty
    FORGET = 5.0                   # s within 0.35 m of one spot after which an object becomes part of the map, unless it has been seen to walk

    def __init__(self):
        self.suspects = []                                             # compact new things that may turn out to walk
        self.tracks, self.settled = [], []                             # settled: (x, y, until) of what has just gone to the map
        self.t, self.own = None, 0.0                                   # own: height of the ground on which the robot stands

    def update(self, t, L, o, zr, inside, c, free, thru, hit, born, h, g, n, corner):
        """Returns the mask of LiDAR points that belong to moving objects."""
        dt = 0.1 if self.t is None else max(t - self.t, 1e-3)
        self.t = t
        for k in self.tracks:
            k.predict(t)
        body = inside & (zr > TALL) & (zr < 1.8)
        fresh = np.zeros(len(L), bool)
        # violations of known free space: rays crossed this cell within the last 3 s, at the height of this return (above a box, under a van, a
        # bench or a table there is always free space), and nothing was hit there since well before; the neighbours must be free too, so that
        # a wall's noise beside its own cells does not count
        fr = (free > t - 3.0) & (free > hit + 0.25)
        with np.errstate(invalid="ignore"):
            fixed = h - g > LOW
        fr = ndi.minimum_filter(fr, 3, mode="constant") & ~ndi.maximum_filter(fixed, 3)
        fresh[body] = fr.ravel()[c[body]]
        k = np.flatnonzero(fresh)
        if len(k):
            m = thru.ravel()[c[k][:, None] + np.array([-n - 1, -n, -n + 1, -1, 0, 1, n - 1, n, n + 1])]
            q = np.floor(L[k, 2] * 10).astype(np.int64)
            q = (1 << (q - 1 & 15)) | (1 << (q & 15)) | (1 << (q + 1 & 15))
            fresh[k] = ((m | m >> 16) & q[:, None] != 0).sum(1) >= 7       # two of the nine cells may have been missed
        self.settled = [q for q in self.settled if q[2] > t]
        for x, y, _ in self.settled:
            fresh &= np.hypot(L[:, 0] - x, L[:, 1] - y) > 0.5
        shadow = {}
        near, b = np.zeros(len(L), bool), born.ravel()[c]
        stood = (b > NEVER / 2) & (b < t - 2.0)                                # where something has been for more than 2 s: not somebody who walks past it
        for k in self.tracks:
            if k.hits >= 3:
                d = np.hypot(L[:, 0] - k.x[0], L[:, 1] - k.x[1])
                width = .25 + .15 + .5 * min(math.sqrt(k.P[0, 0]), .4)
                near |= (d < width) & ~(stood & (math.hypot(*k.x[2:]) > .4))
                if self.shadow_search and t - k.seen > .35 and not np.any(body & (d < width)):
                    from cluster_gates import stopped_in_shadow, vertical_patch
                    stop = stopped_in_shadow(k, self.tracks, o, t, self.COAST)
                    if stop is not None:
                        patch = body & ~stood & (np.hypot(L[:, 0] - stop[0], L[:, 1] - stop[1]) < width)
                        if vertical_patch(L[patch], k.r):
                            near |= patch
                            shadow[k.id] = patch
        cand = body & (fresh | near)
        up = self._stands_out(L, h, corner, n)
        Z = [q for q in self._clusters(L, np.flatnonzero(cand), o, corner, n, 1.3) if up(*q)]
        if shadow or self.protect_sightline:
            members = [q[1] for q in Z]
        Z, new = [q[0] for q in Z], [float(fresh[q[1]].mean()) for q in Z]
        self._suspect(t, dt, L, body & ~cand, o, corner, n, c, born, up, thru)
        T = self.tracks
        used = set()
        if Z and T:
            C = np.array([[np.linalg.norm(z - k.x[:2]) for z in Z] for k in T])
            gate = np.array([0.35 + 2.0 * min(math.sqrt(k.P[0, 0]), 0.3) for k in T])
            admissible = C < gate[:, None]
            if self.guard_split_clusters:
                from cluster_gates import observed_pair_gate
                admissible = observed_pair_gate(C, gate, T, Z, t, dt)
            if self.guard_merged_clusters:
                from cluster_gates import merged_return_gate
                admissible = merged_return_gate(admissible, C, T, t, dt, self.COAST if self.hold_merged else 0.)
            if self.protect_sightline:
                from cluster_gates import standing_edge_gate
                with np.errstate(invalid="ignore"):
                    established = stood & ((h.ravel()[c] - g.ravel()[c]) > TALL)
                admissible = standing_edge_gate(admissible, T, t, o, members, established)
            a, b = linear_sum_assignment(np.where(admissible, C, 1e3))
            for i, j in zip(a, b):
                if admissible[i, j]:
                    if T[i].id in shadow and shadow[T[i].id][members[j]].all() and vertical_patch(L[members[j]], T[i].r):
                        T[i].shadow_seen = t
                    T[i].correct(Z[j], t, dt, new[j])
                    used.add(j)
        for j, z in enumerate(Z):
            if j not in used and all(np.linalg.norm(z - k.x[:2]) > 0.45 for k in T):
                T.append(Track(z, t))
        def proven(k):                                                 # it did walk: a person as long as it is there, however still it stands
            return k.person and k.far > 0.5

        def empty(k):                                                  # rays go through where it stood
            i, j = int((k.x[1] - corner[1]) / CELL), int((k.x[0] - corner[0]) / CELL)
            w = free[max(i - 2, 0):i + 3, max(j - 2, 0):j + 3]
            return w.size == 0 or (w > t - 0.5).mean() > 0.7
        for k in T:
            k.far = max(k.far, float(np.hypot(*(k.x[:2] - k.z0))))
            if t - k.seen > 0.35 and k.still > 1.0:                    # hidden for a moment, but they were standing
                k.x[2:] = 0.0
        done = [k for k in T if not proven(k) and (k.still > self.FORGET or (not k.person and t - k.t0 > 2.5))]        # not moving (any more): the map's
        self.settled += [(k.x[0], k.x[1], t + 1.5) for k in done]
        self.tracks = [k for k in T if k not in done and (t - k.seen < (self.COAST if k.person else 0.35) or proven(k) and k.still > 1.0 and t - k.seen < self.STAND and not empty(k))]
        return near_mask(L, self.tracks) | (cand & fresh)

    @staticmethod
    def _clusters(L, ids, o, corner, n, size):
        """Connected groups of the points ids, no larger than size: [(centre of the body, its points)]."""
        out = []
        if len(ids) == 0:
            return out
        gx, gy = [np.floor((L[ids, a] - corner[a]) / 0.10).astype(np.int64) for a in (0, 1)]
        m = n // 2 + 2
        occ = np.zeros((m, m), bool)
        gx, gy = gx.clip(0, m - 1), gy.clip(0, m - 1)
        occ[gy, gx] = True
        lab, nl = ndi.label(occ, np.ones((3, 3)))
        for q, (sy, sx) in enumerate(ndi.find_objects(lab), 1):
            if max(sy.stop - sy.start, sx.stop - sx.start) > size / 0.10 + 1:
                continue
            k = ids[lab[gy, gx] == q]
            p = L[k]
            mc = p[:, :2].mean(0)
            rr = float(np.hypot(*(mc - o[:2])))
            if len(p) < max(3, min(8, 24.0 / max(rr, 1.0) ** 2)) or max(p[:, :2].max(0) - p[:, :2].min(0)) > size:
                continue
            u = (mc - o[:2]) / max(rr, 1e-6)
            half = 0.5 * np.ptp(p[:, :2] @ [-u[1], u[0]])
            back = 0.72 * float(np.clip(half, 0.12, 0.28))             # the visible half of a round body: its mean lies this far in front
            out.append((mc + u * back, k))
        return out

    def _stands_out(self, L, h, corner, n):
        """Test for a cluster: does it rise above the ground around it? The bank of a stream is an object above the bed, and the part of it in view
        moves with the robot. Asked only of what stays below the robot's own ground level, for a table is no ground."""
        def test(z, k):
            top = L[k, 2].max()
            if top > self.own + TALL:
                return True
            i, j = int((z[1] - corner[1]) / CELL), int((z[0] - corner[0]) / CELL)
            w = h[max(i - 12, 0):i + 13, max(j - 12, 0):j + 13]
            w = w[~np.isnan(w)]
            return len(w) > 10 and top > np.percentile(w, 85) + TALL
        return test

    def _suspect(self, t, dt, L, body, o, corner, n, c, born, up, thru):
        """Whoever walks straight away from the robot stays in their own shadow, which nobody has seen free. So: a compact thing
        of its own, on ground where nothing stood two seconds ago, that moves on while the place it left is seen to be empty. And whoever comes straight
        at the robot has what they left behind them: there it is the place where they are now that rays went through, at their height, seconds ago. Seen as
        large as a person at that distance: the few points between other things are a new thing at every step."""
        b, q = born.ravel(), 0.3 * 1900.0 * len(L) / (360 * 59)
        person = lambda z, k: len(k) > q / max(float(np.sum((z - o[:2]) ** 2)), 1.0) and np.ptp(L[k, 2]) > 0.4  # noqa: E731
        C = [(z, k) for z, k in self._clusters(L, np.flatnonzero(body), o, corner, n, 0.8) if (~((b[c[k]] > NEVER / 2) & (b[c[k]] < t - 2.0))).mean() > 0.6 and person(z, k) and up(z, k)]
        for s in self.suspects:
            s.predict(t)
            q = min(C, key=lambda a: np.linalg.norm(a[0] - s.x[:2]), default=None)
            if q is not None and np.linalg.norm(q[0] - s.x[:2]) < 0.35:
                s.correct(q[0], t, dt)
                C = [a for a in C if a is not q]
        go = []
        for s in self.suspects:
            if s.seen < t:                                           # where it is thought to be by now proves nothing
                continue
            if s.hits >= 3 and not s.left:
                s.left = s.left_open(o, L)
                i, j, q = int((s.x[1] - corner[1]) / CELL), int((s.x[0] - corner[0]) / CELL), int(math.floor(s.mid * 10))
                if 0 < i < n - 1 and 0 < j < n - 1:
                    m = thru[i - 1:i + 2, j - 1:j + 2]
                    s.left |= bool((((m | m >> 16) & (1 << (q - 1 & 15) | 1 << (q & 15) | 1 << (q + 1 & 15))) != 0).sum() >= 7) and np.linalg.norm(s.x[:2] - s.z0) > 0.5
            s.person = s.moving = s.hits >= 5 and s.left and np.linalg.norm(s.x[:2] - s.z0) > max(0.5, 0.6 * math.hypot(*s.x[2:]) * (t - s.t0)) and math.hypot(*s.x[2:]) > 0.3
            if s.person and all(np.linalg.norm(s.x[:2] - k.x[:2]) > 0.45 for k in self.tracks):
                go.append(s)
        self.tracks += go
        self.suspects = [s for s in self.suspects if s not in go and t - s.seen < 0.35 and t - s.t0 < 4.0] + [Track(z, t, float(L[k, 2].mean())) for z, k in C]

    def near(self, P):
        return near_mask(P, self.tracks)

    def people(self, all=False):
        """Confirmed moving objects: (id, x, y, vx, vy, position sigma, speed sigma, radius, seconds since seen). all: also those
        not yet confirmed. The map leaves them out from the second sighting on, so whoever moves the robot must know of them."""
        return [(k.id, *k.x, math.sqrt(k.P[0, 0]), math.sqrt(k.P[2, 2]), k.r, self.t - k.seen) for k in self.tracks if k.person or (all and k.hits >= 2)]


def near_mask(P, tracks):
    m = np.zeros(len(P), bool)
    for k in tracks:
        if k.hits >= 2:
            m |= np.hypot(P[:, 0] - k.x[0], P[:, 1] - k.x[1]) < k.r + 0.17
    return m
