"""
Room round the wheel: every solid that stands still against every solid of the wheel, the wheel deformed by its loads.
    python3 mk3/cad/calc_room.py            # JOBS=n for n workers, budget 40 GB for the frame, needs pypardiso
Moves together: printed shell, edge ring and rim (finite elements round the axle), straps (second order), snout, bearings with their play, the whole frame in free flight
(finite elements). Its stress and a hand on its rim: calc_drop.py.
Demands, whatever the pitch of the body: FREE to every part under every load of use and in the drop that calc_wheel.py allows, but for the rim of the side plate. There the wheel's edge
arrives in a tilted drop as soon as the body is pitched by more than some 5 deg, because the wheel itself bends by more than the seam. The rubber strip on its ring then lies on the printed
rim, which bends aside (calc_ring.py). Demanded: half of the strip's millimetre is left, METAL between the rim, the plate, all that is fixed to them and metal and shell of the wheel, and no more
force on the rim than calc_drop.py puts on the frame. Behind the rim only the wheels of the folded arm may be touched.
"""
import copy
import json
import math
import multiprocessing
import os
import sys
from unittest import mock

import numpy as np
from scipy.optimize import brentq
from scipy.spatial import cKDTree

import calc_ring
import calc_wheel as C
import iface as I
import wheel as W
import wheel_fe
from base import *
from tri import tri
from clearance_copy import for_mesh

FRAME = 1.10                             # on the lean under the loads of use: seats of the screws, bent flanges (estimate)
PLAY = 0.05, 0.10                        # mm: disc on its pilot, axial play of the bearings
TILT = 0.02 / (C.yb[1] - C.yb[0])        # their radial play
REACH = 3.0                              # mm: distances are looked for up to here
FREE, METAL = 1.0, 0.5                   # mm; METAL: between side plate and the wheel's metal and shell while the strip carries, and to the strip in LC3
O = np.array([0.0, 60.0, 0.0])           # middle of the snout's seat, inner face of the side plate
yb, LB = C.yb, C.yb[1] - C.yb[0]
R_EDGE = 280.0                           # where the wheel's edge meets the rim, on average
RUBBER = ("stop_strip", "crown_pad")
e_ = lambda a: np.array([math.cos(a), math.sin(a)])                                  # (x, z)


# ------------------------------------------------------------------------------------------------ frame
class Frame:
    """The frame of calc_drop.py (both side plates and all that joins them) in free flight: every load is balanced by the inertia of what the frame carries. One factorization for the loads of
    the left hub and for 1 N on each place of the left plate's rim. Motions count from the ends of pan and deck at the left plate, where the equipment is fixed."""

    def __init__(self):
        import calc_drop as D
        with mock.patch.dict(D.B.CARGO, {k: 0.0 for k in D.B.CARGO}):       # empty: the higher drop
            F = D.Frame()
        self.frame, self.G, self.X, self.D = F, F.G, F.X, D
        self.T = F.el["plate_L"]
        self.el = dict(F.el, cross=np.vstack([F.el["belly_pan"], F.el["deck"]]))

    def response(self, loads, nl):
        """Nodal motions for all loads and flexibility for the first nl (left hub and rim)."""
        # calc_drop assembles the same stiffness matrix, factors it once and solves in batches of 32 loads.
        self.frame.R = loads
        U = self.frame.solved()
        self.frame.R = []
        R = np.stack([q.ravel() for q in loads[:nl]], 1)
        return U, R.T @ U.reshape(-1, len(loads))[:, :nl]

    def flex(self, st, ring=None, capture_edge=False):
        """Loads: force x, y, z and moment x, z at O, then 1 N inward on each station (r0, r1, angle, half width) of the printed rim, handed over by its flange to the plate's end or the arch."""
        ring = ring or calc_ring.Ring(calc_ring.segments())
        ring.places(st)
        D, X = self.D, self.X
        tot = combine(list(self.G.values()))
        mt, ct, It = tot["mass"], np.array(tot["com_mm"]), np.array(tot["I_com_kgm2"]) * 1e6
        box = np.unique(self.el["mast_box"])                        # as in calc_drop.py: the bays pull at their screws in the mast box, the mast at its guide, the drives at their ring
        wt = {n: D.body_weights(X, self.el[q]) for n, q in dict(cross="cross", axle="drive_ring", mast_box="mast_box", plate_L="plate_L", plate_R="plate_R").items()}
        for n, sg in (("bay_F", 1), ("bay_R", -1), ("mast", 0)):
            i = box[(abs(X[box, 0] - sg * D.B.XB[1]) < 1e-3) & (np.min([np.hypot(X[box, 1] - y, X[box, 2] - z) for y, z in D.B.BAY_AT], axis=0) < 7)] if sg else np.unique(self.el["guide block"])
            assert len(i) > 11, n
            wt[n] = np.isin(np.arange(len(X)), i) * 1.0
        assert set(self.G) == set(wt), (set(self.G), set(wt))
        r, a = np.hypot(X[:, 0], X[:, 2]), np.arctan2(X[:, 2], X[:, 0])
        for n in ("plate_L", "plate_R"):                            # what a plate carries is fixed inside the rim; the rim carries itself
            own, m = wt[n] * 2.81e-6, r > 235
            wt[n] = np.where(m, own, own * (self.G[n]["mass"] - own[m].sum()) / own[~m].sum())

        def fly(f):
            F, M = f.sum(0), np.cross(X - O, f).sum(0)
            acc, al = F / mt, np.linalg.solve(It, M + np.cross(O - ct, F))
            for n, q in self.G.items():
                c = np.array(q["com_mm"])
                f = f + D.spread(X, wt[n], -q["mass"] * (acc + np.cross(al, c - ct)), -np.array(q["I_com_kgm2"]) @ al * 1e6, c)
            return f
        pl = np.unique(self.T)
        top = pl[(X[pl, 1] < 45.01) & (r[pl] < 59)]
        R = []
        for w in np.eye(6)[[0, 1, 2, 3, 5]]:
            f = np.zeros((len(X), 3))
            f[top] = D.spread(X[top], np.ones(len(top)), w[:3], w[3:], O)
            R.append(fly(f))
        f = ring.tri                                                # the rim's outer face, in 144 equal parts each: a contact may be 1 mm wide
        k = np.array([(i + d / 3, j + d / 3) for i in range(12) for j in range(12) for d in (1, 2) if i + j + d <= 12]) / 12
        c = np.einsum("ka,nab->nkb", np.c_[1 - k.sum(1), k], ring.X[f]).reshape(-1, 3)
        n = np.cross(ring.X[f[:, 1]] - ring.X[f[:, 0]], ring.X[f[:, 2]] - ring.X[f[:, 0]])[:, 1] / 2
        self.fA, self.fr_, self.fa = np.repeat(abs(n) / len(k), len(k)), np.hypot(c[:, 0], c[:, 2]), np.arctan2(c[:, 2], c[:, 0])
        self.ring, self.st, self.face = ring, ring.st, ring.face
        end = pl[(r[pl] > calc_ring.R_PLATE - 18) & (r[pl] < calc_ring.R_PLATE + .5) & (X[pl, 1] > 59.9)]
        at = np.array([((s[0] + s[1]) / 2 * math.cos(s[2]), y, (s[0] + s[1]) / 2 * math.sin(s[2])) for s, y in zip(self.st, self.face)])
        self.push = []
        for s, p in zip(self.st, at):
            n = end[abs((a[end] - s[2] + math.pi) % (2 * math.pi) - math.pi) <= math.radians(6)]
            f = np.zeros((len(X), 3))
            f[n] = D.spread(X[n], np.ones(len(n)), np.array([0, -1.0, 0]), np.zeros(3), p)
            self.push.append((n, f[n]))
            R.append(fly(f))
        right, nl = np.unique(self.el["plate_R"]), len(R)            # upright both wheels land at once: forces x, z and moments x, z on the right hub
        right = right[(X[right, 1] > -45.01) & (r[right] < 59)]
        for w in np.eye(6)[[0, 2, 3, 5]]:
            f = np.zeros((len(X), 3))
            f[right] = D.spread(X[right], np.ones(len(right)), w[:3], w[3:], -O)
            R.append(fly(f))
        U, self.C = self.response(R, nl)
        self.C[5:, 5:] += ring.S
        del R

        def motion(n):
            q = X[n] - O
            A = np.zeros((3 * len(n), 6))
            for i, w in enumerate(np.eye(3)):
                A[i::3, i] = 1
                A[:, 3 + i] = np.cross(w, q).ravel()
            return np.linalg.lstsq(A, U[n].reshape(len(A), -1), rcond=None)[0]
        ends = np.unique(self.el["cross"])
        ref = motion(ends[X[ends, 1] > 45])
        H = motion(top) - ref                                       # motion of the snout's seat (6) x loads
        self.H, self.Hr, U, ref = H[:, :nl], H[:, nl:], U[:, :, :nl], ref[:, :nl]
        if capture_edge:
            # Diagnostic only. Sample the true left plate near the bottom
            # corner. Subtract the same rigid-body fit as in the hub motion.
            n = pl[(r[pl] >= 242) & (X[pl, 0] > 0) & (X[pl, 2] < -150)
                   & (X[pl, 1] > 62) & (X[pl, 1] < 65.01)]
            rel = np.cross(ref[3:].T[:, None, :], (X[n] - O)[None, :, :])
            self.edge_nodes = X[n], U[n] - ref[:3] - rel.transpose(1, 2, 0)
        self.Qm = np.array([np.einsum("nk,nkj->j", f, U[n]) + ref[1] + ref[5] * (p - O)[0] - ref[3] * (p - O)[2] for (n, f), p in zip(self.push, at)])        # stations x loads, inward: what the metal does,
        self.Q = self.Qm.copy()                                     # and with the rim's own bending
        self.Q[:, 5:] += ring.S
        return self


# ------------------------------------------------------------------------------------------------ wheel
def shaft(r1, r2):
    """Snout: way of the hub at the inner bearings (up) and its slope (outer end up) from the forces of inner and outer bearings on the hub (up)."""
    EI, s = 71.7e3 * C.ring_I(W.BRG["d"], 2 * W.R_BORE), np.linspace(I.PL_OUT + W.FL_T, yb[1], 200)
    M, ds = r1 * np.clip(yb[0] - s, 0, None) + r2 * (yb[1] - s), s[1] - s[0]
    w = np.cumsum(np.cumsum(M) * ds / EI) * ds
    a, b = np.interp(yb[0], s, w) + r1 / 2 / 1.5e5, w[-1] + r2 / 1.0e5
    return a, (b - a) / LB


def wheels(nominal_only=False):
    out = []
    for lab, E in (("nominal", None), ("softest shell", W.E_LOW)):
        if nominal_only and E is not None:
            continue
        H = wheel_fe.Hemisphere(W, E=E)
        X = H.m.X
        H.lab, H.tree = lab, cKDTree(X)
        ring = lambda r, v: (r > W.R_E - .1) & (r < W.SEAT - 2.9) & (v < W.Y_S0 + .1)
        H.ring = np.flatnonzero(ring(*X.T))
        H.m.solve(ring, (0.0, 1.0), math.radians(6.0))              # 1 N outward on the edge, then the straps' answer as in Hemisphere.load
        p, N, th = H.pair, len(H.m.LU), np.radians(36.0 * np.arange(10))
        g = np.array([[[math.cos(n * t), math.cos(n * t), math.sin(n * t), math.cos(n * t)] for t in th] for n in range(N)])
        A = np.einsum("nik,nkl,njl->ikjl", g, H.c, g).reshape(40, 40)
        f = np.linalg.solve(np.eye(40) + A @ np.kron(np.eye(10), p.Q), np.einsum("nik,nk->ik", g, H.m.U @ H.P.T).ravel()).reshape(10, 4) @ p.Q.T
        H.stop = H.m.back(H.m.rhs - np.einsum("njk,jk,kx,n->nx", g, f, H.P, H.s))
        out.append(H)
    return out


def section(U, th):
    """(radial, axial) of every node of the section at th."""
    c = np.cos(np.arange(len(U)) * th)
    return np.stack([c @ U[:, 0::3], c @ U[:, 1::3]], 1)


def edge(H, u):
    """Stiff motion of the shell's edge with its ring, for the tread that stands out over it."""
    X, n = H.m.X, H.ring
    c, d = X[n].mean(0), u[n].mean(0)
    p, q = X[n] - c, u[n] - d
    w = (p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum() / (p * p).sum()
    return lambda x: d + w * np.stack([-(x[:, 1] - c[1]), x[:, 0] - c[0]], 1)


class Case:
    """The wheel under one load P (N) at |y|: motion of any of its points (r, |y|) at the angle th from the contact. F: direction (outward, along the axle) on the wheel."""

    def __init__(self, H, y, F, off, P, pl=None, crown=False, flat=False, name="", o=None, turns=range(0, 360, 15), both=False):
        o = o or H.load(y, tuple(1500 * f for f in F), off, crown=crown)
        self.y = y
        self.H, self.U, self.name, self.off = H, o.get("U", H.m.U) * (P / 1500), f"{name}, {H.lab}, straps {off:.0f}", math.radians(off)
        # On the spherical side, y and C.normal(y) refer to the skin under the pad (wheel_fe.Hemisphere.load).
        # The same normal reaches the tread at a different y. Its moment about the sphere centre is zero.
        rc = C.R if flat else W.sph(W.RS, y)
        Fr, Fa = -P * F[0], -P * F[1]                              # on the hub: up, inward
        r2 = (Fr * (y - yb[0]) - Fa * rc) / LB
        self.a, self.sl = shaft(Fr - r2, r2)
        self.Fr, self.Fa, self.rc, self.turns = Fr, Fa, rc, turns
        self.seat = [(0.0, 0.0, 0.0)] if pl is None else self.lean(pl, y, both)
        if "U" not in o:
            self.bend(o["rim"] * (P / 1500))

    def lean(self, pl, y, both):
        """Motion of the snout's seat (slope: bottom outward, along the axle: outward, radial: towards the contact), the furthest inward and outward of all pitches of the body."""
        L = []
        for t in self.turns:
            pc = math.radians(t) - math.pi / 2
            e, q = e_(pc), np.zeros(pl.H.shape[1])
            f = np.array([-self.Fr * e[0], -self.Fa, -self.Fr * e[1]])
            q[:5] = five(f, np.cross(np.array([self.rc * e[0], y, self.rc * e[1]]) - O, f))
            h = (pl.H @ q + both * pl.Hr @ [q[0], q[2], -q[3], -q[4]]) * FRAME                    # both: the same on the other wheel, mirrored
            w = h[5] * e[0] - h[3] * e[1]
            L.append((w + math.copysign(TILT, w), h[1], h[[0, 2]] @ e))
        k = lambda v: v[0] * R_EDGE + v[1]
        return sorted({min(L, key=k), max(L, key=k)})

    def bend(self, rim, second=True):
        """Shape of the ten pairs of straps for these motions of the rim."""
        p, self.shape = self.H.pair, []
        for u in rim:
            p.solve(u, second)
            n, v = p.hubs[1], p.u.reshape(-1, 3)
            self.shape.append(((p.X[:n, 0], v[:n, :2]), (p.X[n:, 0], v[n:, :2])))

    def straps(self, th, kind, X, d):
        k = ((th - self.off) / math.radians(36)) % 10
        a, t = int(k), k - int(k)
        for q in (1, 2):
            m = kind == q
            d[m] = sum(g * np.stack([np.interp(X[m, 0], self.shape[b % 10][q - 1][0], self.shape[b % 10][q - 1][1][:, j]) for j in (0, 1)], 1) for b, g in ((a, 1 - t), (a + 1, t)))

    def moved(self, th, node, kind, X):
        """Motion of the points for every motion of the seat. node: next node of the section; kind: 0 shell and rim, 1 the disc's straps, 2 the star's, 3 stiff, 4 edge of the tread."""
        u = section(self.U, th)
        d = u[node]
        self.straps(th, kind, X, d)
        d[kind == 3] = 0
        d[kind == 4] = edge(self.H, u)(X[kind == 4])
        c = math.cos(th)
        for w, ax, ra in self.seat:
            yield d + np.stack([c * (ra - self.a - self.sl * (X[:, 1] - yb[0]) - w * (X[:, 1] - O[1])) - PLAY[0], c * (self.sl + w) * X[:, 0] + ax - PLAY[1]], 1)


# ------------------------------------------------------------------------------------------------ solids
ry = lambda p: np.stack([np.hypot(p[..., 0], p[..., 2]), abs(p[..., 1])], -1)
grid = lambda q, g: np.unique(np.round(q / g).astype(int), axis=0) * g


def fine(v, f, side, near=None, reach=14.0):
    """Points on the triangles, at most `side` apart; near: tree of (r, |y|), what is further from it than reach is left out."""
    T, out = v[f], []
    for _ in range(40):
        l = np.linalg.norm(T - np.roll(T, -1, 1), axis=2)
        if near is not None:
            m = near.query(ry(T.mean(1)))[0] < reach + l.max(1)
            T, l = T[m], l[m]
        s = l.max(1) <= side
        out.append(T[s].reshape(-1, 3))
        T, l = T[~s], l[~s]
        if not len(T):
            break
        k, i = l.argmax(1), np.arange(len(T))                       # halve the longest side
        a, b, c = T[i, k], T[i, (k + 1) % 3], T[i, (k + 2) % 3]
        T = np.concatenate([np.stack([a, (a + b) / 2, c], 1), np.stack([(a + b) / 2, b, c], 1)])
    p = np.concatenate(out)
    return ry(p), np.degrees(np.arctan2(p[:, 2], p[:, 0])), p


ARMS = "arms, anywhere between their stops"
OWN = ("snout_", "shim", "circlip_", "drive_L", "drive_R")            # carry the wheel and move with it: they touch it on purpose (checks.py, calc_wheel.py)


def swing(arms):
    """(r, |y|) of the parts of the arms, [(name of the body, vertices, triangles)], in every position between the stops."""
    q = np.vstack([fine(v if n.endswith("F") else v * (-1, -1, 1), f, 1.0)[2] for n, v, f in arms if abs(v[:, 1]).max() > 48])
    q = q[q[:, 1] > 48] - (S.PIVOT_X, 0, S.PIVOT_Z)
    l, a, y, out = np.hypot(q[:, 0], q[:, 2]), np.arctan2(q[:, 2], q[:, 0]), np.round(q[:, 1] / .2).astype(int), np.zeros((1501, 500), bool)
    for t in np.radians(np.arange(S.MIN_DEG - S.STOW_DEG - 1, 1.1, .5)):
        r = np.round(np.hypot(S.PIVOT_X + l * np.cos(a + t), S.PIVOT_Z + l * np.sin(a + t)) / .2).astype(int)
        out[r[r < 1500], y[r < 1500]] = True
    return np.argwhere(out) * .2


def solids(parts=None, behind_only=False, wheel_names=None):
    from assemble import build
    wh, st, arms = [], [], []
    P = build(verbose=False)[0] if parts is None else parts
    for p in P:
        b = p.shape.BoundingBox()
        if not behind_only and p.body[:3] in ("arm", "tip"):
            arms.append((p.body, *tri(p.shape, .1)))
        if p.body == "wheelR" or p.name.startswith(OWN) or max(abs(b.ymin), abs(b.ymax)) < 48:
            continue
        (wh if p.body == "wheelL" else st).append((p.name, *tri(for_mesh(p), .1)))
    W0 = cKDTree(grid(np.vstack([fine(v, f, 3.0)[0] for _, v, f in wh]), 1.0))
    S, name = [], []
    for n, v, f in st:
        q, a, x = fine(v, f, .6, W0)
        a = np.where(x[:, 1] < 0, 180 - a, a)                       # the right side is the left one turned about the vertical axis
        q, a = q[q[:, 1] > 48], a[q[:, 1] > 48]
        if len(q):
            S.append(np.unique(np.c_[np.full(len(q), len(name)), np.round(a / 3) * 3, np.round(q / .2) * .2], axis=0))
            name.append(n)
    if behind_only:
        # behind() uses only the first four fields, and excludes the synthetic
        # swept volume ARMS. Actual stowed arm parts are still in st.
        return name, np.vstack(S)
    q = swing(arms)
    S.append(np.c_[np.full(len(q), len(name)), np.zeros(len(q)), q])
    name.append(ARMS)
    S = np.vstack(S)
    near, X, K, soft = cKDTree(grid(S[:, 2:], .5)), [], [], []
    for n, v, f in wh:
        q = grid(fine(v, f, .6, near)[0], .2)
        inner = q[:, 0] < W.R_IN
        k = np.where(inner, 2 if n.startswith(("star", "web")) else 1, 0)
        k[q[:, 0] < 62] = 3
        k[(q[:, 1] < 80) & n.startswith("crown_pad")] = 4
        X.append(q)
        if wheel_names is not None:
            wheel_names.extend([n] * len(q))
        K.append(k)
        soft.append(np.full(len(q), n.startswith(RUBBER)))
    print(f"{len(P)} parts: {len(wh)} of the left wheel, {len(st)} that do not turn with it (both sides, |y| above 48); {len(S)} points near the wheel, {sum(map(len, X))} on it", flush=True)
    X = np.vstack(X)
    return name, np.c_[S, cKDTree(X).query(S[:, 2:])[0]], np.c_[X, cKDTree(S[:, 2:]).query(X)[0]], np.concatenate(K), np.concatenate(soft)


def nearest(name, q, moved, best, tag):
    """Updates best = {name: (mm, tag..., r, |y|)} with the distances of the points q = (part, r, |y|) to the moved points of the wheel."""
    i = q[:, 0].astype(int)
    g = np.minimum(cKDTree(moved).query(q[:, 1:], distance_upper_bound=15.0)[0], 15.0)
    g = np.sqrt(np.maximum(g * g - .4 ** 2, 0))                       # points up to 0.4 mm beside the nearest place
    m = np.full(len(name), 99.0)
    np.minimum.at(m, i, g)
    for k in np.flatnonzero(m < 14):
        if m[k] < best.get(name[k], (99,))[0]:
            j = np.flatnonzero(i == k)
            j = j[g[j].argmin()]
            best[name[k]] = (float(m[k]), *tag, q[j, 1], q[j, 2])


def close(name, q, X, D, best, tag, steps=(1.0,)):
    """nearest() for points whose distance to the wheel at rest (last column of q; dX of the wheel's own) lets them come within REACH at all. D: motion of the points X = (r, |y|, dX)."""
    l = np.hypot(*D.T)
    m = X[:, 2] < l + REACH
    if m.any():
        q = q[q[:, 3] < l[m].max() + REACH]
        for f in steps if len(q) else ():
            nearest(name, q[:, :3], X[m, :2] + f * D[m], best, tag)


def spread(f, jobs):
    """f(job) -> {name: (mm, ...)} on all cores; the smallest of each name."""
    global _job
    _job, best = lambda i: f(jobs[i]), {}                           # forked: the jobs need not be sent
    with multiprocessing.get_context("fork").Pool(int(os.environ.get("JOBS", 0)) or os.cpu_count()) as p:
        for b in p.imap_unordered(_call, range(len(jobs))):
            for n, v in b.items():
                best[n] = min(best.get(n, v), v, key=lambda v: v[0])
    return best


def _call(i):
    return _job(i)


def room(cases, sol, pitch=180.0, steps=(1.0,), skip=(), above=0.0):
    """Smallest distance to each part that stands still: {name: (mm, case, angle from the contact, r, |y|)}, exact below REACH; the body pitched by up to so many degrees either way.
    steps: parts of the motion that are looked at too, so that nothing passes through something. above: only what stands further out than this |y|."""
    name, S, X, K, _ = sol
    S = S[~np.isin(S[:, 0], [i for i, n in enumerate(name) if n.startswith(tuple(skip) or "-")]) & (S[:, 3] > above)]
    d, TH = abs((S[:, 1] + 270) % 360 - 180), np.arange(0, 181, 6)                       # angle from straight down
    every = np.unique(S[:, [0, 2, 3, 4]], axis=0)
    Q = [np.unique(S[abs(d - p) <= pitch + 3][:, [0, 2, 3, 4]], axis=0) if pitch < 180 else every for p in TH]

    def one(c):
        best, node = {}, c.H.tree.query(X[:, :2])[1]
        for p, q in zip(TH, Q):
            for D in c.moved(math.radians(p), node, K, X[:, :2]) if len(q) else ():
                close(name, q, X, D, best, (c.name, p), steps)
        return best
    return spread(one, cases)


ROWS = []                                                             # the smallest of each kind, for freeze.py: case, part, what, found, asked, unit, factor, factor asked


def report(what, best, need=FREE, count=True, where="deg from the contact"):
    s = sorted(best.items(), key=lambda b: b[1][0])
    if s and count:
        n, b = s[0]
        ROWS.append((what, n, f"mm free, {need} asked", b[0], need, "mm", b[0] / need, 1.0))
    print(f"\n{what}: at least {need} mm" + ("" if s else f"; everything further than {REACH} mm"))
    for n, b in s[:12]:
        print(f"  {n:28s}{b[0]:6.2f} mm at r {b[3]:.1f}, |y| {b[4]:.1f}, {b[2]} {where}; {b[1]}{'' if b[0] >= need else '   < ' + str(need)}", flush=True)
    return sum(b[0] < need for _, b in s) * count


# ------------------------------------------------------------------------------------------------ the wheel's edge on the rim of the side plate
RAMP = np.arange(-44.0, -23, 4)                                       # where the rim begins, it rises by 2.6 mm: narrow places
STN = [(p, q, math.radians(t), math.radians(h)) for t, h in [(t, 2.0) for t in (*RAMP, *(180 - RAMP))] + [(t, 106 / 18) for t in np.linspace(-16, 196, 19)] for p, q in ((252.0, 262.0), (262.0, 274.0), (280.0, 287.0))]
K_TREAD = 60.0                           # N/mm on 12 deg: the tread's edge, pressed along the axle (20 MPa x 7 x 60 mm x 0.7 over 36 mm, less for the core that shears: estimate)


def five(f, m):
    return np.r_[f, m[0], m[2]]


def lean(pl, f, w, q):
    """Hub and snout: way (x, z) and slope (x, z) of the axle, motion (6) of the snout's seat, from the forces f and moments w = f |y| on the bearings and the loads q of the plate."""
    r2 = w / LB
    k = [shaft(f[i] - r2[i], r2[i]) for i in (0, 1)]
    return np.array([v[0] for v in k]), np.array([v[1] for v in k]), pl.H @ q


def shift(L, a, r, y):
    """(outward, along the axle) of the wheel's point (r, |y|) at the angle a of the body, wheel stiff."""
    e = e_(a)
    g = L[2][:3] + np.cross(L[2][3:], np.array([r * e[0], y, r * e[1]]) - O)
    return np.array([(L[0] + (y - yb[0]) * L[1] + g[[0, 2]]) @ e, -r * (L[1] @ e) + g[1]])


R_TREAD = 289.0                          # where the tread's face begins that looks at the rim
K_STRIP = 5e4                            # N/mm on 12 deg of 10 mm width: 1 mm of rubber that cannot get away sideways


def rim(H, pl):
    """What 1 N between the wheel's edge and each place of the plate's rim does to the gaps at all places."""
    n, nl, a = len(pl.st), pl.H.shape[1], np.array([s[2] for s in pl.st])
    pl.rr, pl.tread = np.array([(s[0] + s[1]) / 2 for s in pl.st]), np.array([s[1] > 281 for s in pl.st])
    pl.G5 = np.array([five((0, 1, 0), np.cross(np.array([R_EDGE * math.cos(t), W.Y_E - 1, R_EDGE * math.sin(t)]) - O, (0, 1, 0))) for t in a])
    d = lambda i, j: round(abs((math.degrees(a[i] - a[j]) + 180) % 360 - 180), 3)
    at = {k: edge(H, section(H.stop, math.radians(k))) for k in {d(i, j) for i in range(n) for j in range(n)}}
    G = np.zeros((n, n))
    for j in range(n):
        q = np.zeros(nl)
        q[:5], q[5 + j] = pl.G5[j], 1
        L = lean(pl, np.zeros(2), -R_EDGE * e_(a[j]), q)
        G[:, j] = [at[d(i, j)](np.array([[pl.rr[i], W.Y_E]]))[0, 1] + shift(L, a[i], R_EDGE, W.Y_E - 1)[1] for i in range(n)] + pl.Q @ q
        G[j, j] += 1 / ((K_TREAD if pl.tread[j] else K_STRIP) * pl.st[j][3] / math.radians(6))
    return G


def rim_forces(G, free, meets):
    """Compressive contact at stations that overlap radially. A failed solve cannot certify clearance."""
    act = np.zeros(len(free), bool)
    for _ in range(300):
        N = np.zeros(len(free))
        if act.any():
            N[act] = np.linalg.solve(G[np.ix_(act, act)], -free[act])
        gap = free + G @ N
        if not (np.isfinite(N).all() and np.isfinite(gap).all()):
            raise RuntimeError("nonfinite rim contact solution")
        if N.min() < -1e-6:
            act[N.argmin()] = False
        elif (meets & ~act & (gap < -1e-3)).any():
            act[np.where(meets & ~act, gap, 9).argmin()] = True
        else:
            return N
    raise RuntimeError("rim contact did not converge")


def stop(H, pl, y, M, h, turn, o, support=None):
    """Drop on |y|, the body pitched by `turn` (rad): forces between the wheel's edge and the rim. Complementarity: gap >= 0, force >= 0.
    The force on the ground follows from the way of the contact point with the rim's help; the straps then bend in that state."""
    F, pc, n, nl = C.normal(y), turn - math.pi / 2, len(pl.st), pl.H.shape[1]
    up, a = -e_(pc), np.array([s[2] for s in pl.st])
    ang = a - pc
    one = Case(H, y, F, 0.0, 1.0, o=o)                          # per N; the play: free0
    q1 = np.zeros(nl)
    ground = np.array([one.Fr * up[0], -one.Fa, one.Fr * up[1]])
    # moment about O: of the force at the contact point, but for its part along the axle's direction (the bearings turn)
    q1[:5] = five(ground, np.cross(np.array([one.rc * math.cos(pc), y, one.rc * math.sin(pc)]) - O, ground))
    w1 = one.Fr * y * up - one.rc * one.Fa * up - one.Fr * yb[0] * up
    L1 = lean(pl, one.Fr * up, w1, q1)
    snout = lambda P, w: shift((*lean(pl, P * one.Fr * up, w, np.zeros(nl))[:2], np.zeros(6)), pc, one.rc, y) @ F
    rigid = snout(1.0, w1) + q1 @ pl.C @ q1                         # mm/N of snout, bearings and frame; calc_wheel.py takes 1 / K_HUB
    P0, ground0 = C.impact(y, o["give"] / 1500 + rigid - 1 / C.K_HUB, h, M)
    ed, hub = [edge(H, section(one.U, t)) for t in ang], np.array([shift(L1, t, R_EDGE, W.Y_E - 1) for t in a])
    at = lambda r: np.array([e(np.array([[v, W.Y_E]]))[0] for e, v in zip(ed, r)]) + hub
    lo, hi = np.where(pl.tread, 290.0, W.R_E + .5), np.where(pl.tread, 297.0, W.SEAT - .5)
    rad = at(pl.rr)[:, 0]
    free0, free1 = W.Y_E - 1 - np.array(pl.face) - PLAY[1] - TILT * R_EDGE, at(np.clip(pl.rr - P0 * rad, lo, hi))[:, 1] + pl.Q @ q1          # the place of the wheel that has come to lie over the rim's
    s0, s1 = np.array([s[0] for s in pl.st]), np.array([s[1] for s in pl.st])

    def touch(P):
        meets = np.minimum(hi + P * rad, s1) - np.maximum(lo + P * rad, s0) > 1.0
        free = free0 + P * free1
        N = rim_forces(H.G, free, meets) if support is None else support.contact(free, meets)
        q, w = P * q1, P * w1 - R_EDGE * sum(k * e_(t) for k, t in zip(N, a))
        q[:5] += pl.G5.T @ N
        q[5:] = N
        return N, q, w
    back = np.array([section(H.stop, t)[o["pk"]].mean(0) @ F for t in ang])                       # way of the contact point from 1 N on the edge
    way = lambda P, N, q, w: P * o["give"] / 1500 + N @ back + snout(P, w) + q1 @ pl.C @ q          # against the middle of the robot's mass
    PP = np.r_[0:22e3:1e3]
    d = np.array([way(P, *touch(P)) for P in PP])
    assert (np.diff(d) > 0).all(), d
    P, tread = C.impact(y, o["give"] / 1500, h, M, curve=(d, PP))
    N, q, w = touch(P)
    c = Case(H, y, F, 0.0, P, o=o)
    n_ = np.arange(len(H.stop))
    T = np.array([[[math.cos(k * t), math.cos(k * t), math.sin(k * t), math.cos(k * t)] for k in n_] for t in np.radians(36.0 * np.arange(10))[:, None].repeat(n, 1).ravel() - np.tile(ang, 10)])
    ways = o["rim"] * P / 1500 + np.einsum("j,ijm->im", N, np.einsum("tkm,km->tm", T, H.stop @ H.P.T).reshape(10, n, 4))
    r = dict(free=np.where(np.minimum(hi + P * rad, s1) - np.maximum(lo + P * rad, s0) > 1.0, free0 + P * free1, 99.0), H=H, M=M, h=h, y=y, turn=math.degrees(turn), P=P, P0=P0, ground=tread, ground0=ground0, soft=(o["give"] / 1500, rigid), N=N, q=q, q1=q1, L=lean(pl, c.Fr * up, w, q), r1=c.Fr * up - w / LB, r2=w / LB, r0=np.array([one.Fr * up - w1 / LB, w1 / LB]),
             bend=pl.Q @ q, metal=pl.Qm @ q, c=c, pc=pc, ph=a, rad=P * rad, ways=ways, way=way(P, N, q, w), pair=H.pair.P_cr / max(1e-9, -min(H.pair.hub(u)[2] for u in ways)))
    if support is not None:
        # The last touch(P) fixes both sets of reactions at the actual peak.
        r["bend"] = r["metal"] + support.bend(N)
        r["support_N"] = support.last.force[n:].copy()
    return r


class Landed:
    """The wheel at the end of a landing on the rim: motion of its points at the angle a of the body."""

    def __init__(self, r):
        self.r = r
        self.name = f"drop {r['h']} m {r['M']:.1f} kg on |y| {r['y']:.0f}, body pitched {r['turn']:.0f} deg, {r['H'].lab}"

    def moved(self, a, node, kind, X):
        r, e, c, th = self.r, e_(a), self.r["c"], a - self.r["pc"]
        u = section(c.U, th) + sum(n * section(r["H"].stop, a - p) for n, p in zip(r["N"], r["ph"]) if n > 0)
        d = u[node]
        c.straps(th, kind, X, d)
        d[kind == 3] = 0
        d[kind == 4] = edge(r["H"], u)(X[kind == 4])
        ax, sl, h = r["L"]
        g = h[:3] + np.cross(h[3:], np.stack([X[:, 0] * e[0], X[:, 1], X[:, 0] * e[1]], 1) - O)
        d[:, 0] += ax @ e + (X[:, 1] - yb[0]) * (sl @ e) + g[:, [0, 2]] @ e - PLAY[0]
        d[:, 1] += -X[:, 0] * (sl @ e) + g[:, 1] - PLAY[1] - TILT * X[:, 0]
        return d


def strip(pl, r):
    """Largest pressure (MPa) on the strip, what is left of its millimetre, width of the contact. The rim bends away from the ring by SLOPE, so the strip is pressed as a wedge,
    most at one edge; rubber of 20 MPa, 1 mm thick, that cannot get away sideways: 20 (1 + w^2 / 2) MPa on a width w."""
    out, SLOPE, ang = (0.0, 1.0, 0.0), .20, np.array([s[2] for s in pl.st])
    for t in set(ang):
        J = np.flatnonzero((ang == t) & ~pl.tread)
        N = r["N"][J].sum()
        if N < 1:
            continue
        rad, h = r["rad"][J].mean(), pl.st[J[0]][3]
        lo, hi = max(min(pl.st[j][0] for j in J), W.R_E + .5 + rad), min(max(pl.st[j][1] for j in J), W.SEAT - .5 + rad)
        m = (abs((pl.fa - t + math.pi) % (2 * math.pi) - math.pi) <= h) & (pl.fr_ > max(lo, hi - 4)) & (pl.fr_ < hi)
        b = max(hi - lo, .1)
        n = 1.5 * N / max(pl.fA[m].sum() / min(b, 4.0), 1.0)          # N/mm of the length that is really there; 1.5: not even within the place
        E = lambda w: 20 * (1 + w * w / 2)
        w = brentq(lambda w: E(w) * SLOPE * w * w / 2 - n, 0, 99)
        p, left = (2 * n / w, 1 - SLOPE * w) if w < b else (n / b + E(b) * SLOPE * b / 2, 1 - SLOPE * b / 2 - n / b / E(b))
        out = (max(out[0], p), min(out[1], left), out[2] if left > out[1] else min(w, b))
    return out


def landings(pl, HH, *, keep_fields=False):
    """Every pitch of the body: forces, stresses, what is left of the strip. Keep the extreme force and moment cases for clearance, but all contact patterns for strain."""
    print("\nlanding on the rim of the side plate, the worst of both loads, both shells and |y| 107 ... 190 for each pitch of the body")
    L = []
    for H in HH:
        H.G = rim(H, pl)
        for y in (107.5, 130.0, 142.0, 155.0, 190.0):
            o = H.load(y, tuple(1500 * f for f in C.normal(y)), 0.0)
            L.append((H, y, dict(o, U=H.m.U.copy(), pk=H.m.pk.copy())))
    bad, keep, loads, big, low = 0, [], [], np.zeros(5), (9.0, 9.0)
    for turn in range(0, 360, 15):
        R = [stop(H, pl, y, M, h, math.radians(turn), o) for H, y, o in L for M, h in ((I.M_ROBOT, C.DROP), (C.M_FULL, C.DROP_FULL))]
        # Retain the force vectors without holding hundreds of full wheel displacement fields.
        for q in R:
            case = dict(turn=turn, shell=q["H"].lab, M=q["M"], h=q["h"], y=q["y"], N=q["N"])
            if keep_fields:
                case.update(metal=q["metal"].copy(), bend=q["bend"].copy())
            loads.append(case)
        r = max(R, key=lambda q: q["N"].sum())
        t = max(R, key=lambda q: np.hypot(*(q["q"][3:5])) - 1e-3 * (q is r))
        p, left, w = max((strip(pl, q) for q in R), key=lambda v: 1 - v[1])
        s = 0.0
        for q in (r, t):
            try:
                q["c"].bend(q["ways"])
                s = max(s, max(v[0] for u in q["ways"] for v in q["H"].pair.stress(u)))
            except RuntimeError:                                    # a pair buckles
                q["c"].bend(q["ways"], False)
                s = 999.0
        pair, br = min(q["pair"] for q in R), [max(math.hypot(*q[k]) for q in R) / 1e3 for k in ("r1", "r2")]
        ok = left >= .5 and s <= C.SY["al7075"] and pair >= 1 and C.SHARE[0] * br[0] * 1e3 <= W.BRG["C0"] and C.SHARE[1] * br[1] * 1e3 <= W.BRG["C0"]
        bad += not ok
        low = min(low[0], left), min(low[1], pair)
        keep += [r] if t is r else [r, t]
        tr = max((q["N"][pl.tread].sum(), q["y"]) for q in R)
        i = [i for i in np.argsort(-r["N"])[:4] if r["N"][i] > 1]
        big = np.maximum(big, (r["N"].sum(), max(q["ground"] for q in R), s, *br))
        print(f"  {turn:3d} deg, {r['H'].lab}, {r['M']:.0f} kg |y| {r['y']:.0f}: ground {r['ground'] / 1e3:.1f} kN (without the rim {r['ground0'] / 1e3:.1f}), disc and star {r['P'] / 1e3:.1f} kN (without the rim {r['P0'] / 1e3:.1f}; wheel {1 / r['soft'][0]:.0f}, snout and frame {1 / r['soft'][1]:.0f} N/mm), on the rim {r['N'].sum():.0f} N (" + ", ".join(f"{r['N'][i]:.0f} at {math.degrees(pl.st[i][2]):.0f} deg r {pl.st[i][0]:.0f}" for i in i)
              + f"; tread {tr[0]:.0f}), strip {p:.1f} MPa on {w:.1f} mm width, {left:.2f} mm left; rim gives {r['bend'].max():.1f} mm, bearings {br[0]:.1f} / {br[1]:.1f} kN, straps {s:.0f} MPa, pairs buckle at {pair:.2f} x; load of the frame at O (N, N m) {(r['q'][:3]).round(0).tolist()} {(r['q'][3:5] / 1e3).round(0).tolist()}{'' if ok else '   < BROKEN'}", flush=True)
    print("  largest of all: on the rim {:.0f} N, ground {:.0f} N, straps {:.0f} MPa, bearings {:.1f} / {:.1f} kN".format(*big) + f"; allowed for the bearings {W.BRG['C0'] / C.SHARE[0] / 1e3:.1f} / {W.BRG['C0'] / C.SHARE[1] / 1e3:.1f}")
    for part, what, val, allow, unit, sf in (("rubber strip", "mm left of its millimetre, 0.5 asked", low[0], .5, "mm", low[0] / .5), ("straps of the wheel", "stress against yield", big[2], C.SY["al7075"], "MPa", C.SY["al7075"] / big[2]),
                                             ("straps of the wheel", "pairs buckle", low[1], 1.0, "x", low[1]), ("inner bearings", "static load, kN", big[3], W.BRG["C0"] / C.SHARE[0] / 1e3, "kN", W.BRG["C0"] / C.SHARE[0] / 1e3 / big[3]),
                                             ("outer bearing", "static load, kN", big[4], W.BRG["C0"] / C.SHARE[1] / 1e3, "kN", W.BRG["C0"] / C.SHARE[1] / 1e3 / big[4])):
        ROWS.append(("landing on the rim, every pitch", part, what, float(val), float(allow), unit, float(sf), 1.0))
    return bad, keep, loads


ON_FEED = ("flex_guide_", "flex_saddle_", "led_lead_")  # follows the web and must stay clear of rubber too
ON_RING = ("plate_rim", "rim_strip", "led_line")                       # bend with the printed rim,
ON_PLATE = ("plate_", "rim_arch", "arch_screw", "rim_screw", "rim_nut", "belt_panel", "panel_screw")        # with the plate's end


def landed_room(res, pl, sol):
    """All parts that do not hang on the rim against the whole wheel; the bent rim and what is fixed to it against metal and shell of the wheel (rubber lies on it)."""
    name, S, X, K, soft = sol
    S = S[S[:, 0] != name.index(ARMS)]
    own = np.array([3 if n.startswith(ON_FEED) else 2 if n.startswith(ON_RING) else n.startswith(ON_PLATE) for n in name])[S[:, 0].astype(int)]
    A, turns, ang = (np.round(S[:, 1] / 3) * 3 + 180) % 360 - 180, range(-180, 180, 3), np.array([s[2] for s in pl.st])
    Q = {(a, k): np.unique(S[(A == a) & (own == k)][:, [0, 2, 3, 4]], axis=0) for a in turns for k in (0, 1, 2, 3)}
    row_ = [np.array(sorted(np.flatnonzero((pl.rr >= p) & (pl.rr < q)), key=lambda i: ang[i])) for p, q in ((250, 262), (262, 275), (275, 290))]      # the three rows of places

    def one(r):
        l, node, best = Landed(r), r["H"].tree.query(X[:, :2])[1], {}
        for a in turns:
            D, t = l.moved(math.radians(a), node, K, X[:, :2]), math.radians(a if a > -90 else a + 360)
            close(name, Q[a, 0], X, D, best, (l.name, a))
            m = np.array([np.interp(t, ang[i], np.maximum(r["metal"][i], 0)) for i in row_])
            b, R_ = np.array([np.interp(t, ang[i], np.maximum(r["bend"][i], 0)) for i in row_]) - m, [pl.rr[i].mean() for i in row_]
            for k in (1, 2, 3):
                q = Q[a, k].copy()
                if not len(q):
                    continue
                d = np.interp(q[:, 1], [150, *R_], [0, *m]) + (np.interp(q[:, 1], [calc_ring.R_ROOT, *R_], [0, *b]) if k >= 2 else 0)
                q[:, 2] -= d
                q[:, 3] -= d
                if k == 3:
                    close(name, q, X, D, best, (l.name, a))
                else:
                    close([n + " " for n in name], q, X[~soft], D[~soft], best, (l.name, a))
        return best
    best = spread(one, res)
    return {n: v for n, v in best.items() if n[-1] != " "}, {n: v for n, v in best.items() if n[-1] == " "}


def cold_cases(pl, wheels):
    """Cold, clamped PA12, FIT further out. Apply the same sweep as landings.

    A load includes the five hub components in the convention of five(), plus
    all the station forces at that instant. Keep the two coupled systems on
    precisely the same mesh indices, including the omitted end stations.
    """
    ring = calc_ring.Ring(calc_ring.segments(), E=calc_ring.E_COLD).places(STN, retain=True)
    if len(ring.st) != len(pl.st) or not np.allclose(ring.st, pl.st, atol=1e-5, rtol=0.):
        raise RuntimeError("cold rim station mismatch")
    v = copy.copy(pl)
    v.Q, v.C, v.face = pl.Q.copy(), pl.C.copy(), list(np.array(pl.face) + calc_ring.FIT)
    v.Q[:, 5:] += ring.S - pl.ring.S
    v.C[5:, 5:] += ring.S - pl.ring.S
    v.ring = ring
    rows = []
    for H in wheels:
        old = getattr(H, "G", None)
        try:
            H.G = rim(H, v)
            for y in (142., 155., 107.5, 130., 190.):
                o = H.load(y, tuple(1500 * f for f in C.normal(y)), 0.)
                o = dict(o, U=H.m.U.copy(), pk=H.m.pk.copy())
                for mass, height in ((I.M_ROBOT, C.DROP), (C.M_FULL, C.DROP_FULL)):
                    for t in range(0, 360, 15):
                        case = stop(H, v, y, mass, height, math.radians(t), o)
                        N = case["N"].copy()
                        if not np.isfinite(case["q"]).all() or N.min() < -1e-6:
                            raise RuntimeError("invalid cold load")
                        rows.append(dict(turn=t, shell=H.lab, M=mass, h=height, y=y,
                                         N=N, q=case["q"][:5].copy(), F=float(N.sum())))
        finally:
            H.G = old
    return ring, rows


def cold_extrema(ring, cases):
    """Nonlinear replays of the two linear extrema, holding each contact pattern fixed.

    Only the linear solve covers every pattern. The nonlinear replays do
    not establish an upper bound on nonlinear strain for the other cases.
    """
    loads = np.stack([case["N"] for case in cases])
    force_id = int(np.argmax(loads.sum(1)))
    linear, location, strain_id = peak_strain(ring, loads)
    if linear <= 0. or not np.isfinite(linear):
        raise RuntimeError("no valid cold contact to replay")
    result = {}
    for i in dict.fromkeys((force_id, int(strain_id))):
        k, extension, at = ring.stretched(loads[i])
        if not (math.isfinite(k) and k > 0. and math.isfinite(extension) and extension > 0.):
            raise RuntimeError("invalid nonlinear cold equilibrium")
        result[i] = dict(k=k, strain=extension, at=at, reaction=k*loads[i].sum())
    return float(linear), location, result


def hardest(pl, wheels):
    """Test load transfer and material strain separately on the cold rim."""
    import calc_drop as D
    ring, cases = cold_cases(pl, wheels)
    linear, at, replays = cold_extrema(ring, cases)
    print(f"\ncold rim, E {calc_ring.E_COLD:g} MPa, fit {calc_ring.FIT:g} mm, "
          f"{len(cases)} patterns, linear peak {linear:.4f}% at {at}")
    for i, out in replays.items():
        r = cases[i]
        print(f"   {r['shell']}, pitch {r['turn']} deg, |y| {r['y']:g}, {r['M']:g} kg from {r['h']:g} m, "
              f"{r['F']:.3f} N becomes {out['reaction']:.3f} N, principal extension "
              f"{out['strain']:.4f}% at {out['at']}", flush=True)
    force = max(max(row["F"] for row in cases), max(q["reaction"] for q in replays.values()))
    finite = max(q["strain"] for q in replays.values())
    bad = 0
    for what, value, limit, unit in (
        ("force to the frame, linear sweep and two stretched extrema", force, D.RIM_F, "N"),
        ("strain, linear sweep", linear, calc_ring.ALLOW, "%"),
        ("strain, nonlinear replays of linear extrema", finite, calc_ring.ALLOW, "%"),
    ):
        ROWS.append(("landing on the rim, cold", "printed rim", what, value, float(limit), unit, limit / value, 1.))
        bad += int(value > limit)
        print(f"   {what}: {value:.4f} / {limit:g} {unit}{'   LOW' if value > limit else ''}", flush=True)
    return bad


def strain_bounds(R, U):
    """Upper bound in percent for each load in U, over exactly the elements and Gauss points of Ring.strain.
    An absolute principal strain cannot exceed the Frobenius norm. Each engineering shear is twice the tensor
    entry, which appears twice in the norm, hence the factor 1/2 on its square.
    """
    square = np.zeros(U.shape[2])
    T = R.T[R.sound]
    if not len(T):
        raise RuntimeError("no PA12 elements to check for rim strain")
    for start in range(0, len(T), 4096):
        q = T[start:start + 4096]
        u = U[q].reshape(len(q), 30, -1)
        for L in R.D.GAUSS:
            e = R.D.strain(R.X, q, L)[0] @ u
            f2 = (e[:, :3] ** 2).sum(1) + .5 * (e[:, 3:] ** 2).sum(1)
            square = np.maximum(square, f2.max(0))
    if not np.isfinite(square).all():
        raise RuntimeError("nonfinite rim strain")
    return 100 * np.sqrt(square)


def peak_strain(R, N, batch=24):
    """Largest absolute principal strain, its location and the load index. No force threshold or assumption
    that the largest point load or the largest sum produces the largest strain.
    """
    ids = np.unique(N, axis=0, return_index=True)[1]
    ids = ids[np.argsort(-N[ids].sum(1))]
    peak = (-1., None, None)
    for start in range(0, len(ids), batch):
        group = ids[start:start + batch]
        # The flange can lift off the metal. Solve that contact problem separately for every force pattern
        # before batching the linear solves, just as Ring.bent does for one pattern.
        F = np.column_stack([np.r_[N[i], R.press(N[i], R.W)] for i in group])
        U = R.responses(F)
        bound = strain_bounds(R, U)
        for j in np.argsort(-bound):
            if bound[j] + 1e-10 < peak[0]:
                break
            value, where = R.strain(U[:, :, j])
            if value > peak[0]:
                peak = value, where, group[j]
    return peak


def strained(pl, loads):
    """Check all landing patterns from the clamped rim against a rim held by its nuts and unilateral contact."""
    import calc_body
    R = calc_ring.Ring(calc_ring.segments(), screws=calc_ring.screws(calc_body.built(("wheel", "arm", "body"))[1])).places(STN)
    if len(pl.st) != len(R.st) or not np.allclose(pl.st, R.st, rtol=0, atol=1e-5):
        raise RuntimeError("rim stations changed between load and strain calculations")
    N = np.stack([r["N"] for r in loads])
    value, (radius, angle), i = peak_strain(R, N)
    r, bad = loads[i], value > calc_ring.ALLOW
    print(f"\nstrain of the printed rim held by its nuts: {value:.2f} % of {calc_ring.ALLOW} at r {radius}, {angle} deg, pitch {r['turn']} on |y| {r['y']:g}, {N[i].sum():.2f} N"
          f", {r['shell']}, {r['M']:g} kg from {r['h']:g} m, maximum of {len(loads)} cases{'   LOW' if bad else ''}", flush=True)
    # A replay on the same rim needs every force, including small loads, and the station order.
    record = dict(pitch_deg=r["turn"], shell=r["shell"], mass_kg=r["M"], drop_m=r["h"], contact_y_mm=r["y"],
                  strain_percent=value, radius_mm=radius, angle_deg=angle, station_columns=["r0_mm", "r1_mm", "angle_rad", "half_width_rad"],
                  stations=R.st, inward_N=N[i].tolist())
    print("critical rim load " + json.dumps(record, allow_nan=False, separators=(",", ":")), flush=True)
    ROWS.append(("landing on the rim, every pitch", "printed rim", "strain", value, calc_ring.ALLOW, "%", calc_ring.ALLOW / max(value, 1e-12), 1.0))
    return int(bad)


TOUCH = (("arm", 520.0), ("belt_panel", 20.0), ("drawer", 20.0), ("", 10.0))          # N allowed on what stands behind the rim: wheels of the folded arm for a short time (calc_arm.py); thin lips over the seam, two of them; everything else
LIP = 10.0                               # N: the thin lip over the seam folds down to the step behind it (body.edge_lip); not seen as a rigid part here


def behind(pl, res, sol):
    """The rim bends aside and meets what stands behind it: with which force, the rim pressed between it and the wheel (rigid parts, soft rim)."""
    name, S, *_ = sol
    ang, S_ = np.array([s[2] for s in pl.st]), pl.ring.S
    ok = np.array([not n.startswith((*ON_RING, *ON_FEED, "plate_", "rim_", "arch_")) and n != ARMS for n in name])[S[:, 0].astype(int)] & (S[:, 3] < 60.2) & (S[:, 2] > calc_ring.R_PLATE)
    ok &= ~(np.array([n.startswith(("belt_panel", "drawer")) for n in name])[S[:, 0].astype(int)] & (S[:, 2] > pl.D.B.R_BACK) & (S[:, 3] > .1 - pl.D.B.Y_BACK))
    Q, near = S[ok], {}
    for i, (p, q, a, h) in enumerate(pl.st):
        m = (Q[:, 2] > p - 1) & (Q[:, 2] < q + 1) & (abs((Q[:, 1] - math.degrees(a) + 180) % 360 - 180) <= math.degrees(h) + 1.5)
        for n in np.unique(Q[m, 0]):
            near.setdefault(name[int(n)], {})[i] = 60.0 - Q[m & (Q[:, 0] == n), 3].max()
    bad = 0
    print("\nbehind the printed rim in a landing: gap at rest, force on the part")
    for n, g in sorted(near.items(), key=lambda t: min(t[1].values())):
        b, allow, worst = np.array(sorted(g)), next(f for k, f in TOUCH if n.startswith(k)), (0.0,)
        for r in res:
            M = np.block([[r["H"].G, -S_[:, b]], [-S_[b], S_[np.ix_(b, b)] + 1e-4 * np.eye(len(b))]])
            x = calc_ring.lcp(M, np.r_[r["free"], np.array([g[i] for i in b]) - r["bend"][b] + S_[b] @ r["N"]])
            worst = max(worst, (float(x[len(ang):].sum()) + LIP * (allow == 20), round(r["turn"]), r["y"]), key=lambda v: v[0])
        bad += worst[0] > allow
        print(f"  {n:28s}{min(g.values()):6.2f} mm, " + (f"{worst[0]:.0f} N of {allow:.0f} at pitch {worst[1]} on |y| {worst[2]:.0f}" if worst[0] > 0 else "not touched") + ("   LOW" if worst[0] > allow else ""), flush=True)
        if worst[0] > allow:
            # At zero obstacle reaction the lower block's slack reduces
            # to clearance minus the original loaded station displacement.
            # Move only the obstacle in this diagnostic, keeping the loads
            # and station footprint unchanged.
            short = max(float(np.max(r["bend"][b] - np.array([g[i] for i in b]))) for r in res)
            print(f"    extra clearance to avoid contact on this footprint, selected loads: {max(short, 0.):.3f} mm")
        ROWS.append(("landing on the rim, every pitch", n, "force of the bent rim on it", worst[0], allow, "N", allow / max(worst[0], 1e-3), 1.0))
    return bad


def seam(pl, cases):
    """Loads of use: what is left between the strip or the tread's edge and the rim of the side plate, which moves too, at any pitch of the body."""
    best = {}
    for c in cases:
        for t in c.turns:
            pc = math.radians(t) - math.pi / 2
            up, a = -e_(pc), np.array([s[2] for s in pl.st])
            f, q = np.array([c.Fr * up[0], -c.Fa, c.Fr * up[1]]), np.zeros(pl.H.shape[1])
            q[:5] = five(f, np.cross(np.array([c.rc * math.cos(pc), c.y, c.rc * math.sin(pc)]) - O, f)) * FRAME
            w = (c.Fr * (c.y - yb[0]) - c.rc * c.Fa) * up
            L = lean(pl, c.Fr * up, w, q)
            u = np.array([edge(c.H, section(c.U, v - pc))(np.array([[r, W.Y_E]]))[0, 1] for v, r in zip(a, pl.rr)])
            g = W.Y_E - 1 - np.array(pl.face) + u + [shift(L, v, R_EDGE, W.Y_E - 1)[1] for v in a] + pl.Q @ q - PLAY[1] - TILT * R_EDGE
            rad = np.array([edge(c.H, section(c.U, v - pc))(np.array([[r, W.Y_E]]))[0, 0] + shift(L, v, R_EDGE, W.Y_E - 1)[0] for v, r in zip(a, pl.rr)])
            g = np.where(pl.tread, np.hypot(np.maximum(R_TREAD + rad - [s[1] for s in pl.st], 0), np.maximum(g, 0)), g)       # the tread begins outside the rim
            for n, m in (("rubber strip and rim", ~pl.tread), ("edge of the tread and rim", pl.tread)):
                j = np.where(m, g, 99).argmin()
                if g[j] < best.get(n, (99,))[0]:
                    best[n] = (float(g[j]), c.name, round(math.degrees(a[j] - pc)) % 360, pl.st[j][0], pl.face[j])
    return best


def main(pl=None, sol=None):
    pl = pl or Frame().flex(STN)
    print(f"frame: {len(pl.X)} nodes; the snout's seat leans {1e9 * pl.H[3, 3]:.2f} / {1e9 * pl.H[5, 4]:.2f} mrad per 1000 N m about x / z; {len(pl.st)} places of the rim", flush=True)
    HH = wheels()
    bad, res, loads = landings(pl, HH)
    sol, use, fall, level = sol or solids(), [], [], []
    for H in HH:
        for off in (0.0, 18.0):
            use += [Case(H, y, C.normal(y), off, C.F_FALL, pl, name=f"1500 N on |y| {y:.0f}") for y in (107.5, 130.0, 155.0, 190.0, 217.0, 250.0)]
            for n, a, u in (("LC1", 0, C.F1[2]), ("LC3 inward", -abs(C.F3[1]), C.F3[2]), ("LC3 outward", abs(C.F3[1]), C.F3[2]), ("stairs' edge 900 N, 88 N inward", -88.0, 900.0), ("stairs' edge 900 N, 88 N outward", 88.0, 900.0)):
                p = math.hypot(a, u)
                use += [Case(H, y, (-u / p, a / p), off, p, pl, crown=y < W.Y_STEP, flat=True, name=f"{n} at |y| {y:.0f}") for y in (90.0, C.RIB)]
            for M, h in ((I.M_ROBOT, C.DROP), (C.M_FULL, C.DROP_FULL)):
                for y in (107.5, 130.0, 142.0, 155.0, 190.0, 217.0, C.RIB):
                    F = (-1.0, 0.0) if y == C.RIB else C.normal(y)
                    o = H.load(y, tuple(1500 * f for f in F), off)
                    o = dict(o, U=H.m.U.copy())
                    P = C.impact(y, C.stretch(o, y == C.RIB), h, M, flat=y == C.RIB)[0]
                    for l, t in ((fall, range(0, 360, 15)), (level, (0,))):
                        c = Case(H, y, F, off, P, pl, flat=y == C.RIB, name=f"drop {h} m {M:.1f} kg {'upright' if y == C.RIB else f'on |y| {y:.0f}'}", o=o, turns=t, both=y == C.RIB)
                        c.bend(o["rim"] * (P / 1500)) if l is fall else setattr(c, "shape", fall[-1].shape)
                        l.append(c)
    way = (.34, .67, 1.0)
    print(len(use), "loads of use,", len(fall), "drops", flush=True)
    rim_ = [i for i, n in enumerate(sol[0]) if n.startswith(ON_RING)]
    bad += strained(pl, loads) + hardest(pl, HH) + behind(pl, res, sol)
    S_ = sol[1]
    off_rim = (sol[0], S_[~(np.isin(S_[:, 0], rim_) & (S_[:, 2] > 249) & (S_[:, 3] < 66))], *sol[2:])      # the rim itself: seam()
    for what, cs, need in (("use, body at any pitch", [c for c in use if not c.name.startswith("LC3")], FREE),
                           ("a blow of 400 N from the side with 268 N of weight (LC3: more than the tyre's friction can give)", [c for c in use if c.name.startswith("LC3")], METAL)):
        bad += report(what + ": rubber strip and tread against the rim, which moves too", seam(pl, cs), need)
        bad += report(what + ": all other parts, arms anywhere", room(cs, off_rim), need)
    bad += report("drop, body level, arms stowed", room(level, off_rim, 0.0, way, (ARMS,)))
    bad += report("drop, inside the bowl at any pitch, no help from the rim", room(fall, off_rim, 180.0, way, (ARMS,), above=66.0))
    parts, plate = landed_room(res, pl, sol)
    bad += report("drop, body at any pitch, wheel resting on the rim: all other parts", parts, where="deg on the body")
    bad += report("the same: rim and what is fixed to it against metal and shell of the wheel", plate, METAL, where="deg on the body")
    i = sol[0].index(ARMS)
    q = S_[S_[:, 0] == i].copy()
    q[:, 0] = 0
    report("for information: drop with the arms out beside the wheel", room(fall, ([ARMS], q, *sol[2:])), count=False)
    print(f"{bad} below their minimum")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
