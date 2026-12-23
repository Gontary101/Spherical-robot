"""
What to do in the next three seconds: sampling model-predictive control on (v, w), 10 times a second.

Every candidate is rolled out through the robot's own response (acceleration limits, lag), its real outline is checked against
the map and against where people will be, and it is judged in seconds: time-to-goal of the pose it ends in (planner.py) plus
the price of the risks it takes (fast.rollout). Three rules are as good as hard:
  1. whatever happens after the next 0.3 s, braking from there must end on free ground;
  2. inside the seen world only as fast as the robot can stop before the unseen part begins;
  3. of people, the predicted region grows with time: standing where someone is about to walk counts as driving into them.
"""
import math

import numpy as np
from scipy import ndimage as ndi

import fast
from perception import CELL
from planner import ANG, ARMS, BALL, PC, Caps, close_gaps

DT = 0.1
T = 30
A_BRAKE = 3.5                      # planned full braking on level ground, m/s^2
T_REACT = 0.15                     # command latency plus the jerk limit
R_PED = 0.25
FOOT = 0.50                                   # m from the axle to the far end of a foot
_ARMS = np.array(ARMS)
BUMP = np.array([Caps.kick, Caps.kick_free, Caps.kick_gain, Caps.tip, Caps.v_side])


# How far the believed position may have slipped (m) since the rim of a drop was last seen (s): the largest values the SLAM agent measured in two
# drives for a point 0.8 m from the robot, creeping. Rows: things standing upright on both sides, on one side, nowhere (perception.holding)
SEEN, SLIP = (0.0, 2.0, 5.0, 10.0, 60.0), np.array([[0.010, 0.018, 0.023, 0.035, 0.155], [0.015, 0.029, 0.057, 0.072, 0.36], [0.030, 0.055, 0.123, 0.160, 0.53]])


def _dist(m):
    if not m.any():
        return np.full(m.shape, 3.0, np.float32)
    return (np.minimum(ndi.distance_transform_edt(~m) * CELL, 3.0) - 0.4 * CELL).astype(np.float32)


class View:
    """Clearances around the robot at the map's resolution, recomputed with every scan."""

    def __init__(self, terrain, emap, xy, t, half=80, loose=2):
        si, sj, self.c = emap.window(xy, half)
        self.n = si.stop - si.start
        tall, edge, known = terrain.tall[si, sj], terrain.edge[si, sj], terrain.known[si, sj]
        e = edge > 0
        self.D = _dist(tall)
        self.Dw = _dist(tall | e) if e.any() else self.D             # edges are walls until the planner crosses one on purpose (stack._cross)
        low = terrain.low[si, sj]
        self.Dl = _dist(low) - self.BEYOND
        if low.any():                                               # nearer than a metre the robot's own body hides the rim: from then on only odometry carries it
            ts = ndi.maximum_filter(np.where(known, emap.t_seen[si, sj], -1e9), 5)
            i, j = ndi.distance_transform_edt(~low, return_distances=False, return_indices=True)
            age = np.clip(t - ts[i, j], 0.0, 60.0)
            self.Dl -= np.where(age < 0.35, 0.0, np.interp(age, SEEN, SLIP[loose])).astype(np.float32)
        self.edges = bool(e.any())

        def far(e, phi):
            if not e.any():
                return np.full(e.shape, 9.0, np.float32), np.zeros(e.shape, np.float32)
            d, (ii, jj) = ndi.distance_transform_edt(~e, return_indices=True)
            return (d * CELL).astype(np.float32), phi[ii, jj]
        ramp, phi = terrain.ramp[si, sj], terrain.phi[si, sj]
        self.E, self.Ephi = far(e, phi)                              # edges; S: what has to be crossed square on, they and small ramps
        self.S, self.Sphi = far(e | ramp, np.where(ramp, terrain.ramp_way[si, sj], phi)) if ramp.any() else (self.E, self.Ephi)
        self.vstep = terrain.low_speed(si, sj).astype(np.float32)
        self.rough, self.gx, self.gy, self.sx, self.sy, self.tw0, self.tw45 = [np.ascontiguousarray(a[si, sj]) for a in (terrain.rough, terrain.gx, terrain.gy, terrain.sx, terrain.sy, terrain.tw0, terrain.tw45)]
        d = terrain.doubt[si, sj]
        self.doubt = _dist(d) if d.any() else None                   # may be an edge too high to roll over: to be looked at from nearer
        # unseen ground: cells without a height next to seen free ones; pinholes between returns do not count
        known = close_gaps(known, 3)
        out = ~known & (self.D > 0.10)
        self.unseen = _dist(out)
        maybe = out & (terrain.look[si, sj] > 0)                     # a ray should have shown it and did not: a drop, unless the next looks say otherwise
        if maybe.any():
            d = _dist(maybe)
            self.unseen = np.minimum(self.unseen, d - self.MAYBE)
            self.Dl = np.minimum(self.Dl, d - self.BEYOND)           # for feet and tyres a rim already: the drop layer loses it for a second when the robot comes near fast
        self.bad, self.bad_e = ~known | tall, ~known | tall | e            # where no wheel may go: without / with edges
        # where somebody could step out from: not looked into for a second, room for a person, larger than a gap between rays
        hid = ~close_gaps(emap.t_free[si, sj] > t - 1.0, 2) & (self.D > R_PED)
        hid = ndi.maximum_filter(ndi.minimum_filter(hid.astype(np.uint8), 5), 5).astype(bool)
        hid[:4] = hid[-4:] = hid[:, :4] = hid[:, -4:] = False
        self.hidden = _dist(hid)

    def free_way(self, x, y, th, v, w, edges=True):
        """How far the wheels can roll on this arc before they come to unseen ground, a drop, an obstacle (or an edge)."""
        return fast.free_way(self.bad_e if edges else self.bad, x, y, math.cos(th), math.sin(th), float(np.clip(w / v, -4, 4)), self.c[0], self.c[1], CELL, self.n, math.copysign(1.8, v))

    def unseen_near(self, x, y, th, g, r=0.6):
        """The nearest ground before the wheels (g: 1 forwards, -1 backwards) that has not been seen, or None."""
        a, b = int((y - self.c[1]) / CELL), int((x - self.c[0]) / CELL)
        k = int(r / CELL)
        i, j = np.nonzero(self.unseen[max(a - k, 0):a + k + 1, max(b - k, 0):b + k + 1] <= 0)
        X, Y = self.c[0] + (j + max(b - k, 0) + 0.5) * CELL, self.c[1] + (i + max(a - k, 0) + 0.5) * CELL
        d = np.where(g * ((X - x) * math.cos(th) + (Y - y) * math.sin(th)) > 0, np.hypot(X - x, Y - y), 9.0)
        return None if not len(d) or d.min() > r else (float(X[d.argmin()]), float(Y[d.argmin()]))

    def doubtful(self, x, y, th, v, w, reach=1.0):
        """How far the wheels can roll on this arc before they come to an edge that has not been judged yet."""
        if self.doubt is None:
            return reach
        s = np.arange(0.0, reach, CELL)
        k = float(np.clip(w / v, -4, 4))
        a = th + k * s * math.copysign(1.0, v)
        px = x + math.copysign(1.0, v) * np.r_[0.0, np.cumsum(np.cos(a) * CELL)[:-1]]
        py = y + math.copysign(1.0, v) * np.r_[0.0, np.cumsum(np.sin(a) * CELL)[:-1]]
        i, j = ((py - self.c[1]) / CELL).astype(int).clip(0, self.n - 1), ((px - self.c[0]) / CELL).astype(int).clip(0, self.n - 1)
        bad = self.doubt[i, j] < 0.20
        return float(s[bad.argmax()]) if bad.any() else reach

    def unseen_on(self, path, reach=1.2):
        """The first place on a way (poses x, y, heading, direction) where the foot in front would stand over ground that has not been seen, or None."""
        way = 0.0
        for a, b in zip(path, path[1:]):
            way += math.hypot(b[0] - a[0], b[1] - a[1])
            g = FOOT * math.copysign(1.0, (b[0] - a[0]) * math.cos(b[2]) + (b[1] - a[1]) * math.sin(b[2]))
            X, Y = b[0] + g * math.cos(b[2]), b[1] + g * math.sin(b[2])
            i, j = int((Y - self.c[1]) / CELL), int((X - self.c[0]) / CELL)
            if way > reach or not (0 <= i < self.n and 0 <= j < self.n):
                return None
            if self.unseen[i, j] < 0.06:
                return X, Y
        return None

    def unseen_foot(self, x, y, th, v, w, reach=1.8, where=False):
        """How far the robot can go on this arc before the foot in front stands over ground that has not been seen (what it stands over now does
        not count); where: and the place."""
        sg, s = math.copysign(1.0, v), np.arange(0.0, reach, CELL)
        a = th + np.clip(w / v, -4, 4) * sg * s
        X = x + sg * np.r_[0.0, np.cumsum(np.cos(a[1:]))] * CELL + sg * FOOT * np.cos(a)
        Y = y + sg * np.r_[0.0, np.cumsum(np.sin(a[1:]))] * CELL + sg * FOOT * np.sin(a)
        i, j = [np.clip(((q - o) / CELL).astype(int), 0, self.n - 1) for q, o in ((Y, self.c[1]), (X, self.c[0]))]
        bad = self.unseen[i, j] < 0.06
        k = int(np.argmin(bad)) if bad[0] else 0                    # out of what it stands over first
        k = k + int(np.argmax(bad[k:])) if bad[k:].any() and not bad.all() else -1
        d = float(s[k]) if k >= 0 else reach
        return (d, X[k], Y[k]) if where else d

    def feet(self, x, y, th):
        """Distance of the foot closest to a drop or to any lower ground behind an edge, for poses of any shape (between the cells: linear)."""
        c, s = np.cos(th), np.sin(th)
        d = np.full(np.shape(x), 9.0)
        for a in (-FOOT, FOOT):
            for b in (-0.05, 0.05):
                u, v = (x + a * c - b * s - self.c[0]) / CELL - 0.5, (y + a * s + b * c - self.c[1]) / CELL - 0.5
                u, v = np.clip(u, 0, self.n - 1.001), np.clip(v, 0, self.n - 1.001)
                i, j = v.astype(int) if np.ndim(v) else int(v), u.astype(int) if np.ndim(u) else int(u)
                p, q, D = v - i, u - j, self.Dl
                d = np.minimum(d, (1 - p) * ((1 - q) * D[i, j] + q * D[i, j + 1]) + p * ((1 - q) * D[i + 1, j] + q * D[i + 1, j + 1]))
        return d

    MAYBE = 0.10                            # m more to keep from what may be a drop than from what is only not seen (stack.RESERVE - UNSEEN)
    BEYOND = 0.034                          # m by which the map shows a rim too far out: a cell with one return from the ground counts as ground to its far end
                                            # (tools/rimbias.py: median; 95 % below 0.056, most 0.061)

    def rim(self, x, y):
        """Distance of points to the nearest drop or lower ground behind an edge, and the unit vector in which it grows."""
        def at(x, y):
            u, v = np.clip((x - self.c[0]) / CELL - 0.5, 0, self.n - 1.001), np.clip((y - self.c[1]) / CELL - 0.5, 0, self.n - 1.001)
            i, j, D = v.astype(int), u.astype(int), self.Dl
            p, q = v - i, u - j
            return (1 - p) * ((1 - q) * D[i, j] + q * D[i, j + 1]) + p * ((1 - q) * D[i + 1, j] + q * D[i + 1, j + 1])
        g = np.c_[at(x + CELL, y) - at(x - CELL, y), at(x, y + CELL) - at(x, y - CELL)]
        return at(x, y), g / np.maximum(np.hypot(g[:, 0], g[:, 1]), 1e-6)[:, None]

    def clearance(self, x, y, th, edges=False):
        return fast.clearance(self.Dw if edges else self.D, x, y, math.cos(th), math.sin(th), self.c[0], self.c[1], CELL, self.n, BALL, _ARMS)

    def slope(self, x, y):
        i, j = [min(max(int((a - b) / CELL), 0), self.n - 1) for a, b in ((y, self.c[1]), (x, self.c[0]))]
        return float(self.gx[i, j]), float(self.gy[i, j])


class LocalPlanner:
    K_NOISE = 256

    def __init__(self, seed=0):
        self.rng = np.random.default_rng(seed)
        self.U = np.zeros((T, 2))
        self.last = np.zeros(2)
        self.v_max = Caps.v_max
        self.rate = 4.5                                             # m/s^2 by which the speed may change (less with fragile cargo)
        vs, ws = np.array([-0.8, -0.35, 0.0, 0.35, 0.7, 1.2, 1.7, 2.2]), np.array([-2.0, -1.2, -0.6, -0.25, 0.0, 0.25, 0.6, 1.2, 2.0])
        V, W = [a.ravel() for a in np.meshgrid(vs, ws)]
        A = np.empty((len(V), T, 2))                                # constant arcs
        A[..., 0], A[..., 1] = V[:, None], W[:, None]
        B = A.copy()                                                # turn first, then straight
        B[:, 8:, 1] = 0.0
        B[:, :8, 0] *= 0.4
        self.fixed = np.concatenate([np.zeros((1, T, 2)), A, B])
        g = np.meshgrid([0.3, 0.6, 1.0, 1.5, 2.0], [0.35, 0.7], [-0.15, 0.0, 0.15], indexing="ij")
        self.fol = [a.ravel() for a in g]

    def reset(self):
        self.U[:] = 0

    # ---------------------------------------------------------------- candidates
    def _candidates(self, x0, path, lim, now):
        """Command sequences (K, T, 2): the previous plan and noise around it, stop, constant arcs, ways of following the
        global field's own path."""
        r, U = self.rng, np.concatenate([self.U[1:], self.U[-1:]])
        k = self.K_NOISE
        kn = np.linspace(0, 6, T)
        i0 = np.minimum(kn.astype(int), 5)
        f = (kn - i0)[None, :, None]
        z = r.normal(size=(k, 7, 2)) * [0.5, 0.7] * np.repeat([0.35, 1.0, 1.6], [k // 3, k // 3, k - 2 * (k // 3)])[:, None, None]
        out = [U[None], self.fixed, U[None] + z[:, i0] * (1 - f) + z[:, i0 + 1] * f]
        if len(path) > 1:
            out.append(self._followers(x0, path))
        U = np.concatenate(out)
        U[..., 0] = np.clip(U[..., 0], lim[0], lim[1])
        U[..., 1] = np.clip(U[..., 1], -lim[2], lim[2])
        if now is not None:
            U[:, :5, 0] = np.clip(U[:, :5, 0], now[0], now[1])
            U[:, :5, 1] = np.clip(U[:, :5, 1], -now[2], now[2])
        return U

    def _followers(self, x0, path):
        """Only up to the path's first change of direction: what comes after a reversal or a turn on the spot is another manoeuvre."""
        P, sg = np.array([p[:3] for p in path]), [p[3] for p in path]
        d0 = next((s for s in sg if s != 0), 1)
        turn = 0
        while turn < len(sg) - 1 and sg[turn] == 0:
            turn += 1
        end = next((i for i in range(turn, len(sg)) if sg[i] != d0), len(sg) - 1)
        Q = P[turn:end + 1, :2]
        if len(Q) > 1:
            t_ = np.diff(Q, axis=0)
            t_ = np.r_[t_, t_[-1:]]
            t_ = t_ / np.maximum(np.linalg.norm(t_, axis=1, keepdims=True), 1e-6)
        else:
            t_ = np.array([[math.cos(P[turn, 2]), math.sin(P[turn, 2])]]) * d0
        N = np.c_[-t_[:, 1], t_[:, 0]]
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
        out = np.empty((len(self.fol[0]), T, 2))
        fast.follow(x0, np.ascontiguousarray(Q), N, s, float(d0), float(P[min(end, len(P) - 1), 2]), *self.fol, T, DT, out)
        return out

    # ---------------------------------------------------------------- one step
    def plan(self, x0, view, field, people=(), lim=None, now=None, dt_people=0.0, watch=1.0):
        """x0: x, y, heading, v, w (odometry frame) at the time the command takes effect.
        lim: (v_min, v_max, w_max) of the whole plan; now: those of the low level at this moment, which hold for the
        first half second (it slows down for a bump ahead, and is fast again behind it). Returns v, w."""
        lim = (-Caps.v_back, self.v_max, Caps.w_max) if lim is None else lim
        self.room = view.clearance(x0[0], x0[1], x0[2], edges=True)
        if self.room < 0.01:                                         # touching something, says the map: whatever is right, slowly
            lim = (max(lim[0], -0.35), min(lim[1], 0.35), min(lim[2], 1.2))
        self.path = field.path(x0[0], x0[1], x0[2])
        U = self._candidates(x0, self.path, lim, now)
        P = np.array([p[1:8] for p in people], float).reshape(-1, 7)
        gx, gy = view.slope(x0[0], x0[1])
        down = max(0.0, -math.copysign(1.0, x0[3]) * (gx * math.cos(x0[2]) + gy * math.sin(x0[2])))
        brake = max(min(A_BRAKE, self.rate) - 9.81 * down, 1.0)                      # downhill, gravity takes its share of the grip
        o = field.Vo
        X = np.empty((len(U), T, 6))

        def price(U, X):
            return fast.rollout(x0, U, DT, view.Dw, view.S, view.Sphi, view.vstep, view.tw0, view.tw45, BUMP, view.gx, view.gy, view.sx, view.sy, view.unseen, view.hidden, view.c[0], view.c[1], CELL, view.n,
                                BALL, _ARMS, field.V, ANG, o[0], o[1], PC, field.vmax, P, brake, T_REACT, self.last, watch, Caps.v_climb, dt_people, X, *((self.rate, self.rate) if self.rate < 4.0 else (4.0, 4.5)))
        J = price(U, X)
        b = int(np.argmin(J))
        # path-integral average over the good ones like the best, if it holds up when rolled out itself
        el = np.argsort(J)[:48]
        el = el[np.abs(U[el, :8] - U[b, :8]).mean((1, 2)) < 0.8]
        w = np.exp(-(J[el] - J[b]) / 0.12)
        Ua = (w[:, None, None] * U[el]).sum(0) / w.sum()
        X2 = np.empty((2, T, 6))
        J2 = price(np.stack([Ua, U[b]]), X2)
        k = 0 if J2[0] <= J2[1] + 0.02 else 1
        self.U = (Ua, U[b])[k].copy()
        self.traj, self.cost, self.J_stop = X2[k], float(J2[k]), float(J[1])
        self.last = self.U[0].copy()
        return self.last
