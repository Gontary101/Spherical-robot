"""
What the robot knows about the world around it, from its own sensors, in the odometry frame.

ElevationMap  2.5D grid, 5 cm cells, updated in a 12 x 12 m window around the robot and remembered beyond it (a robot that
              forgets explores the same dead end twice). Per cell: height and variance (Kalman), when it was last seen, when it
              was last hit, when a ray last crossed it at body height. Anything more than 0.8 m above the ground of its
              neighbourhood is overhead and ignored. Rays that cross a cell below its stored height take the obstacle away again.
Tracker       moving objects: points at body height where rays recently passed (violations of the known free space), clustered
              and followed by constant-velocity Kalman filters.
register()    scan-to-map registration, for when the pose source is only wheels and gyro.
"""
import math

import numpy as np
from scipy import ndimage as ndi
from scipy.optimize import linear_sum_assignment

import paths  # noqa: F401
import spec
import fast
from fast import HAVE, march

CELL = 0.05
HEAD = 0.80                       # the raised mast ends 0.72 m above the ground: higher things are not obstacles
AXLE = 0.297                      # axle above the ground
LOW, TALL = 0.12, 0.25            # counted as an object above LOW; people and most obstacles reach above TALL
TILE = 8                          # cells per ground-reference tile (0.4 m)
NEVER = -1e6
DRIFT = 0.008                     # m/s: 1 % of the distance at walking speed
R_BALL, HALF_LEN, HALF_ARM = spec.R_SPHERE * 1e-3, 0.50, 0.07


class ElevationMap:
    N = 960                       # 48 m; recentred when the robot gets near the rim
    HALF = 120                    # cells: half window updated per scan (6 m)

    def __init__(self, xy):
        n = self.N
        self.org = np.floor(np.asarray(xy, float) / (CELL * TILE)) * CELL * TILE - n * CELL / 2
        f = lambda v: np.full((n, n), v, np.float32)  # noqa: E731
        self.h, self.var = f(np.nan), f(1.0)
        self.t_seen, self.t_hit, self.t_free = f(NEVER), f(NEVER), f(NEVER)
        self.up, self.born = f(0.0), f(NEVER)                      # born: when it became an object
        self.side = f(0.0)                                         # bearing from which it was seen then: a wall has two faces
        self.low = f(1e9)                                          # lowest height at which rays went through while it was free
        self.t = 0.0
        self.fine = FineMap()
        self.spot = None                                           # where the robot was put down (_guess)

    # ---------------------------------------------------------------- indexing
    def idx(self, x, y):
        return np.floor((np.asarray(y) - self.org[1]) / CELL).astype(np.int64), np.floor((np.asarray(x) - self.org[0]) / CELL).astype(np.int64)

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
        for a, fill in ((self.h, np.nan), (self.var, 1.0), (self.t_seen, NEVER), (self.t_hit, NEVER), (self.t_free, NEVER), (self.up, 0.0), (self.born, NEVER), (self.side, 0.0), (self.low, 1e9)):
            b = np.roll(a, (-di, -dj), (0, 1))
            for ax, d in ((0, di), (1, dj)):
                if d:
                    sl = [slice(None)] * 2
                    sl[ax] = slice(self.N - d, None) if d > 0 else slice(0, -d)
                    b[tuple(sl)] = fill
            a[:] = b
        self.org += [dj * CELL, di * CELL]

    # ---------------------------------------------------------------- update
    def update(self, t, pose, R, lidar_o, lidar, depth, tracker=None):
        """pose: x, y, z of the axle centre. R: body attitude in the odometry frame. lidar_o: optical centre, body frame. lidar,
        depth: points in the body frame."""
        self.t = t
        self._recentre(pose[:2])
        o = pose + R @ lidar_o
        L = lidar @ R.T + pose
        L = L[_isolated(L, o)]
        D = depth @ R.T + pose
        ch, sh = R[:2, 0] / math.hypot(R[0, 0], R[1, 0])
        L, D = [q[~outline(q[:, 0] - pose[0], q[:, 1] - pose[1], ch, sh, -0.02)] for q in (L, D)]     # nothing is inside the robot
        sl_i, sl_j, corner = self.window(pose[:2], self.HALF)
        n = 2 * (self.HALF // TILE) * TILE
        P = np.concatenate([L, D])
        k = len(L)
        ix, iy = np.floor((P[:, 0] - corner[0]) / CELL).astype(np.int64), np.floor((P[:, 1] - corner[1]) / CELL).astype(np.int64)
        inside = (ix >= 0) & (iy >= 0) & (ix < n) & (iy < n)
        layers = (self.h, self.var, self.t_seen, self.t_hit, self.t_free, self.up, self.born, self.side, self.low)
        h, var, seen, hit, free, up, born, side, low = win = [a[sl_i, sl_j].copy() for a in layers]          # contiguous: ravel() is a view
        # ground reference: lowest height per tile and its neighbours
        nt = n // TILE
        hn = np.where(np.isnan(h), np.inf, h)
        g, new = [a.reshape(nt, TILE, nt, TILE).min((1, 3)).astype(np.float64) for a in (hn, np.where(seen > t - 5.0, hn, np.inf))]
        ti = (iy[inside] // TILE) * nt + ix[inside] // TILE
        # of a tile's returns the lowest tenth is skipped: some lie below the ground
        o_ = np.lexsort((P[inside, 2], ti))
        tt, zt = ti[o_], P[inside, 2][o_]
        cnt = np.bincount(tt, minlength=nt * nt)
        at = np.r_[0, np.cumsum(cnt)[:-1]] + cnt // 10 + (cnt > 6)
        got = cnt >= 4
        gf = new.ravel()
        gf[got] = np.minimum(gf[got], zt[at[got]])
        # heights seen long ago are off by the drift since then: they count where they are clearly lower, or nothing newer is there
        g = np.where(np.isfinite(new) & (new < g + 0.16), new, g)
        g = ndi.minimum_filter(g, 3, mode="nearest")
        bad = ~np.isfinite(g)
        if bad.any():
            if bad.all():
                g[:] = pose[2] - AXLE
            else:
                ii, jj = ndi.distance_transform_edt(bad, return_distances=False, return_indices=True)
                g = g[ii, jj]
        self.g, self.g_slices = g, (sl_i, sl_j)
        c = np.where(inside, iy.clip(0, n - 1) * n + ix.clip(0, n - 1), 0)
        gp = g[iy.clip(0, n - 1) // TILE, ix.clip(0, n - 1) // TILE]
        zr = np.where(inside, P[:, 2] - gp, 9.0)
        # rays that crossed cells at body height: free there, and evidence against anything stored higher than the ray
        fr = None if HAVE else self._march(o, L[inside[:k]], corner, n, g, h)
        free0, low0 = (free.copy(), low.copy()) if HAVE else (free, low)     # what was known before this scan
        dyn = np.zeros(len(P), bool)
        if tracker is not None:
            dyn[:k] = tracker.update(t, L, o, zr[:k], inside[:k], c[:k], free0, low0, hit, h, g, n, corner)
            dyn[k:] = tracker.near(D)
        use = inside & (zr < HEAD) & ~dyn
        self._fuse(t, P[use], c[use], zr[use], use[:k].sum(), o, h, var, seen, hit, up, born, side)
        if HAVE:
            E = L if len(L) <= 3000 else L[np.random.default_rng(int(t * 1000)).choice(len(L), 3000, replace=False)]
            gone = march(o, E, corner[0], corner[1], CELL, n, g, TILE, h, free, low, up, hit, t, 0.05, 6.0, 0.12)
            born.ravel()[gone] = NEVER
            h.ravel()[gone], var.ravel()[gone] = np.nan, 1.0       # not there, but how deep the ground is there has yet to be seen
        elif fr is not None:
            f = fr[0]
            free.ravel()[f], low.ravel()[f] = t, -1e9
            hh, hv, u = h.ravel(), var.ravel(), up.ravel()
            thru = fr[1]
            u[thru] = 0.0
            gone = thru[(hit.ravel()[thru] < t - 0.45)]
            hh[gone], hv[gone] = np.nan, 1.0
        # where the robot is there is no object, whatever was taken for one before
        a = slice(int((pose[1] - corner[1]) / CELL) - 12, int((pose[1] - corner[1]) / CELL) + 13)
        b = slice(int((pose[0] - corner[0]) / CELL) - 12, int((pose[0] - corner[0]) / CELL) + 13)
        X, Y = np.meshgrid(corner[0] + (np.arange(b.start, b.stop) + 0.5) * CELL - pose[0], corner[1] + (np.arange(a.start, a.stop) + 0.5) * CELL - pose[1])
        with np.errstate(invalid="ignore"):
            wrong = outline(X, Y, ch, sh, -0.03) & (h[a, b] > pose[2] - AXLE + 0.22 + 0.3 * np.hypot(X, Y))
        h[a, b][wrong], hit[a, b][wrong], born[a, b][wrong] = np.nan, NEVER, NEVER
        if self.spot != ():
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

    def _fuse(self, t, P, c, zr, nl, o, h, var, seen, hit, up, born, side):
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
        rise = ~same & (new | (df > 0))
        uu[cells[rise]] += np.minimum(m[rise], 1.0)                  # a second scan, that is, and no ray through it in between
        first = rise & ((uu[cells] >= 2) | (new & ~ob & ~deep[cells]))
        hh[cells[first]], vv[cells[first]], uu[cells[first]] = z[first], r2[first], 0.0
        lower = ~new & (df <= -tol) & ~ob & (tt[cells] < t - 1.0)
        hh[cells[lower]], vv[cells[lower]] = z[lower], r2[lower]
        ss[cells] = t
        ob = cells[ob]
        tt[ob] = t
        b = born.ravel()
        nb = ob[b[ob] < 0]
        b[nb] = t
        k = np.zeros(n, np.int64)
        k[c] = np.arange(len(c))
        side.ravel()[nb] = np.arctan2(d[k[nb], 1], d[k[nb], 0])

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
        zr = z - g[iy // TILE, ix // TILE]
        c = iy * n + ix
        body = (zr > 0.12) & (zr < 1.1)
        hz = h[iy, ix]
        with np.errstate(invalid="ignore"):
            under = (hz - z > 0.05)
        return c[body], c[under]

    def _guess(self, pose, h, var, seen, corner, n, r=0.6):
        """The spot the robot was put down on is hidden from every sensor by its own tyres, but it is ground. Until it is seen, it
        is filled from the ground around it: the plane through that, bent to meet it (weights 1 / distance^3)."""
        if self.spot is None:
            x, y = [corner[k] + (np.arange(n) + 0.5) * CELL for k in (0, 1)]
            X, Y = np.meshgrid(x, y)
            m = (np.hypot(X - pose[0], Y - pose[1]) < r) & np.isnan(h)
            self.spot = np.c_[X[m], Y[m]], self.t, pose[:2].copy(), pose[2] - AXLE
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


class FineMap:
    """The ground around the robot (3.2 x 3.2 m) in 2 cm cells for placing wheels and tips: depth images and near LiDAR returns,
    sharpened at edges, holes filled. Ring buffer in the odometry frame."""
    CELL, N = 0.02, 160

    def __init__(self):
        n = self.N
        self.H, self.V, self.G, self.NG = np.zeros((n, n)), np.ones((n, n)), np.zeros((n, n)), np.zeros((n, n))
        self.T, self.W = np.full((n, n), -1.0), np.zeros((n, n))
        self.lo = None
        self.out = None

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
        fast.fuse_patch(self.H, self.V, self.T, P, s2, c, self.lo[0] * c, self.lo[1] * c, t, self.W, self.G, self.NG)
        ii, jj = (self.lo[1] + np.arange(n)) % n, (self.lo[0] + np.arange(n)) % n
        h, w = self.H[np.ix_(ii, jj)], self.W[np.ix_(ii, jj)]
        # range noise carries returns past the rim of a drop: the ground ends where the density of returns has fallen to half
        have = w > 0
        mean = ndi.uniform_filter(w, 9) / np.maximum(ndi.uniform_filter(have.astype(float), 9), 0.05)
        have &= (w > 0.45 * mean) | (mean < 4.0)
        if have.sum() > 50:
            d, (a, b) = ndi.distance_transform_edt(~have, return_indices=True)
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
        self.out = self.shown = (out, self.lo[0] * c, self.lo[1] * c)

    def hide(self, coarse, tall, edge, xy, line=None):
        """What the controller may take for ground. It climbs whatever stands in its way, so of the edges it is shown only those
        that the planner has decided to cross (line: point, direction; 0.25 m to either side of it), obstacles (tall) never.
        Seen from the robot (xy) the ground in front of them simply goes on behind. Both masks are on the coarse map."""
        p, x0, y0 = self.out
        x, y = x0 + (np.arange(self.N) + 0.5) * self.CELL, y0 + (np.arange(self.N) + 0.5) * self.CELL
        i, j = coarse.idx(x, y)
        k = np.ix_(i.clip(0, coarse.N - 1), j.clip(0, coarse.N - 1))
        m = ndi.binary_dilation(edge[k], iterations=2)
        if line is not None:
            m &= np.abs(-line[3] * (x[None, :] - line[0]) + line[2] * (y[:, None] - line[1])) > 0.25
        m |= tall[k]
        if m.any():
            p = fast.hold(p, m, (xy[1] - y0) / self.CELL - 0.5, (xy[0] - x0) / self.CELL - 0.5)
        self.shown = (p, x0, y0)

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

    def __init__(self, z, t):
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.P = np.diag([0.05 ** 2, 0.05 ** 2, 1.0, 1.0])
        self.t0 = self.t = self.seen = t
        self.z0 = z.copy()
        self.hits, self.moving, self.person = 1, False, False
        self.r = 0.25
        self.still, self.spot = 0.0, (z[0], z[1], t)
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

    def correct(self, z, t, dt):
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
        if self.hits >= 4 and sp > 0.25 and gone > max(0.22, 0.4 * sp * (t - self.t0)):
            self.moving = self.person = True
        if sp < 0.15:
            self.moving = False
        if math.hypot(self.x[0] - self.spot[0], self.x[1] - self.spot[1]) > 0.35:
            self.spot = (self.x[0], self.x[1], t)
        self.still = t - self.spot[2]


class Tracker:
    COAST = 1.2                    # s a track lives without being seen
    FORGET = 5.0                   # s within 0.35 m of one spot after which an object becomes part of the map

    def __init__(self):
        self.tracks, self.settled = [], []                             # settled: (x, y, until) of what has just gone to the map
        self.t = None

    def update(self, t, L, o, zr, inside, c, free, low, hit, h, g, n, corner):
        """Returns the mask of LiDAR points that belong to moving objects."""
        dt = 0.1 if self.t is None else max(t - self.t, 1e-3)
        self.t = t
        for k in self.tracks:
            k.predict(t)
        body = inside & (zr > TALL) & (zr < 1.8)
        fresh = np.zeros(len(L), bool)
        # violations of known free space: rays crossed this cell within the last 3 s, lower than this return (above a stair or a
        # box there is always free space), and nothing was hit there since well before; the neighbours must be free too, so that
        # a wall's noise beside its own cells does not count
        fr = (free > t - 3.0) & (free > hit + 0.25)
        with np.errstate(invalid="ignore"):
            fixed = h - np.repeat(np.repeat(g, TILE, 0), TILE, 1) > LOW
        fr = ndi.minimum_filter(fr, 3, mode="constant") & ~ndi.maximum_filter(fixed, 3)
        fresh[body] = fr.ravel()[c[body]] & (L[body, 2] > ndi.maximum_filter(low, 3).ravel()[c[body]] + 0.06)
        self.settled = [q for q in self.settled if q[2] > t]
        for x, y, _ in self.settled:
            fresh &= np.hypot(L[:, 0] - x, L[:, 1] - y) > 0.5
        near = np.zeros(len(L), bool)
        for k in self.tracks:
            if k.hits >= 3:
                d = np.hypot(L[:, 0] - k.x[0], L[:, 1] - k.x[1])
                near |= d < 0.25 + 0.15 + 0.5 * min(math.sqrt(k.P[0, 0]), 0.4)
        cand = body & (fresh | near)
        ids = np.flatnonzero(cand)
        Z = []
        if len(ids):
            gx, gy = [np.floor((L[ids, a] - corner[a]) / 0.10).astype(np.int64) for a in (0, 1)]
            m = n // 2 + 2
            occ = np.zeros((m, m), bool)
            gx, gy = gx.clip(0, m - 1), gy.clip(0, m - 1)
            occ[gy, gx] = True
            lab, nl = ndi.label(occ, np.ones((3, 3)))
            lb = lab[gy, gx]
            for q in range(1, nl + 1):
                p = L[ids[lb == q]]
                rr = float(np.hypot(*(p[:, :2].mean(0) - o[:2])))
                if len(p) < max(3, min(8, 24.0 / max(rr, 1.0) ** 2)):
                    continue
                e = p[:, :2].max(0) - p[:, :2].min(0)
                if max(e) > 1.3:
                    continue
                mc = p[:, :2].mean(0)
                u = (mc - o[:2]) / max(rr, 1e-6)
                half = 0.5 * np.ptp(p[:, :2] @ [-u[1], u[0]])
                back = 0.72 * float(np.clip(half, 0.12, 0.28))         # the visible half of a round body: its mean lies this far in front
                Z.append(mc + u * back)
        T = self.tracks
        used = set()
        if Z and T:
            C = np.array([[np.linalg.norm(z - k.x[:2]) for z in Z] for k in T])
            gate = np.array([0.35 + 2.0 * min(math.sqrt(k.P[0, 0]), 0.3) for k in T])
            a, b = linear_sum_assignment(np.where(C < gate[:, None], C, 1e3))
            for i, j in zip(a, b):
                if C[i, j] < gate[i]:
                    T[i].correct(Z[j], t, dt)
                    used.add(j)
        for j, z in enumerate(Z):
            if j not in used and all(np.linalg.norm(z - k.x[:2]) > 0.45 for k in T):
                T.append(Track(z, t))
        done = [k for k in T if k.still > self.FORGET or (not k.person and t - k.t0 > 2.5)]        # not moving (any more): the map's
        self.settled += [(k.x[0], k.x[1], t + 1.5) for k in done]
        self.tracks = [k for k in T if k not in done and t - k.seen < (self.COAST if k.person else 0.35)]
        return near_mask(L, self.tracks) | (cand & fresh)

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


def _normals(obj, r=4):
    """For each object cell the normal of the line that the object cells around it (0.45 m) form, and whether they form one."""
    n = obj.shape[0]
    f = obj.astype(np.float64)
    y, x = np.mgrid[:n, :n].astype(np.float64) - n / 2
    U = lambda a: ndi.uniform_filter(a * f, 2 * r + 1, mode="constant")  # noqa: E731
    m = np.maximum(U(1.0), 1e-9)
    mx, my = U(x) / m, U(y) / m
    A, B, C = U(x * x) / m - mx * mx, U(x * y) / m - mx * my, U(y * y) / m - my * my
    s = np.hypot(A - C, 2 * B)
    phi = 0.5 * np.arctan2(2 * B, A - C) + math.pi / 2             # across the longest extent
    return np.cos(phi), np.sin(phi), (s > 0.7 * (A + C)) & (A + C > 1.0)


def register(emap, P, pose, tracks=(), age=None, it=8):
    """Correction (dx, dy, dyaw about the robot) that lays the scan's objects on the map's (Gauss-Newton on the map's distance
    field). P: points in the odometry frame at the predicted pose. age: only on objects that have been in the map for so long:
    against what was drawn a moment ago, matching would only add a drift of its own; and then only the shift, as the heading of
    LiDAR-inertial odometry (0.2 deg) is better than what matching gives. Directions that the objects do not
    determine (along a wall) are left alone. None when there is too little to match."""
    if not hasattr(emap, "g"):
        return None
    sl_i, sl_j = emap.g_slices
    corner = emap.org + [sl_j.start * CELL, sl_i.start * CELL]
    n = sl_i.stop - sl_i.start
    h = emap.h[sl_i, sl_j]
    g = np.kron(emap.g, np.ones((TILE, TILE)))
    with np.errstate(invalid="ignore"):
        obj = h - g > TALL
    if age is not None:
        b = emap.born[sl_i, sl_j]
        obj &= (b > 0) & (b < emap.t - age)
    # only faces that are in view from here: matched with the back of a thin wall, its front would shift the pose by its thickness
    nx, ny, line = _normals(obj)
    a = emap.side[sl_i, sl_j]
    X, Y = np.meshgrid(corner[0] + (np.arange(n) + 0.5) * CELL - pose[0], corner[1] + (np.arange(n) + 0.5) * CELL - pose[1])
    then, now = np.cos(a) * nx + np.sin(a) * ny, X * nx + Y * ny
    obj &= np.where(line, then * now > 0, np.cos(a) * X + np.sin(a) * Y > 0)
    if obj.sum() < 40:
        return None
    dist, near = ndi.distance_transform_edt(~obj, return_indices=True)
    dist = np.minimum(dist * CELL, 0.5)
    gy, gx = np.gradient(dist, CELL)
    nx, ny, line = [a[near[0], near[1]] for a in (nx, ny, line)]
    ix, iy = ((P[:, 0] - corner[0]) / CELL).astype(np.int64), ((P[:, 1] - corner[1]) / CELL).astype(np.int64)
    ok = (ix > 0) & (iy > 0) & (ix < n - 1) & (iy < n - 1)
    P, ix, iy = P[ok], ix[ok], iy[ok]
    zr = P[:, 2] - g[iy, ix]
    P = P[(zr > TALL) & (zr < HEAD) & ~near_mask(P, tracks)]
    if len(P) < 60:
        return None
    P = P[:: max(1, len(P) // 700), :2]
    x = np.zeros(3)
    pr, S = 4.0 * np.eye(3), np.outer([1, 1, 1 / 3.0], [1, 1, 1 / 3.0])
    for _ in range(it):
        c, s = math.cos(x[2]), math.sin(x[2])
        q = P - pose[:2]
        r = np.c_[c * q[:, 0] - s * q[:, 1], s * q[:, 0] + c * q[:, 1]]
        w = r + pose[:2] + x[:2]
        fx, fy = (w[:, 0] - corner[0]) / CELL - 0.5, (w[:, 1] - corner[1]) / CELL - 0.5
        j, i = np.clip(fx.astype(np.int64), 0, n - 2), np.clip(fy.astype(np.int64), 0, n - 2)
        u, v = np.clip(fx - j, 0, 1), np.clip(fy - i, 0, 1)
        d = (1 - v) * ((1 - u) * dist[i, j] + u * dist[i, j + 1]) + v * ((1 - u) * dist[i + 1, j] + u * dist[i + 1, j + 1])
        a, b = gx[i, j], gy[i, j]
        # a wall says how far away it is, not where one is along it: its far end in the map is only where the view ended, and
        # would pull the pose back at every new piece of wall
        k, q = line[i, j], a * nx[i, j] + b * ny[i, j]
        a, b, d = np.where(k, q * nx[i, j], a), np.where(k, q * ny[i, j], b), np.where(k, d * np.abs(q), d)
        J = np.c_[a, b, (-a * r[:, 1] + b * r[:, 0]) * (age is None)]
        wt = 1.0 / (1.0 + (d / 0.08) ** 2) ** 2    # objects the map does not hold yet have no say
        A = (J * wt[:, None]).T @ J
        dx = np.linalg.solve(A + pr, (J * wt[:, None]).T @ d + pr @ x)
        l, Q = np.linalg.eigh(A * S)                                 # yaw scaled to metres at 3 m
        Q = Q[:, l > 25.0]
        x = x - (Q @ (Q.T @ (dx * [1, 1, 3.0]))) / [1, 1, 3.0]
    if np.hypot(x[0], x[1]) > 0.35 or abs(x[2]) > 0.2:
        return None
    return x
