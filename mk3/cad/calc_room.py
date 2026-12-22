"""
Room round the wheel: every solid that stands still against every solid of the wheel, the wheel deformed by its loads.
    python3 mk3/cad/calc_room.py            # some twenty minutes on two cores, 12 GB
Moves together: printed shell, edge ring and rim (finite elements round the axle), straps (second order), snout, bearings with their play, side plate (finite elements).
Pan, deck and bulkheads are taken as rigid; FRAME is the allowance for them.
Demands: FREE to every part under every load of use, whatever the pitch of the body; the same to every part in the drop that calc_wheel.py allows, body pitched up to LEVEL.
Beyond that pitch the edge of the wheel may land on the rim of the side plate, on nothing else, and nothing yields.
"""
import math
import os
import sys

import gmsh
import numpy as np
import scipy.sparse as sp
from scipy.spatial import cKDTree

import calc_wheel as C
import iface as I
import wheel as W
import wheel_fe
from base import *
from tri import tri

FRAME = 1.10                             # on the lean of the side plate: seats of its screws, bent flanges of pan and deck (estimate)
PLAY = 0.05, 0.10                        # mm: disc on its pilot, axial play of the bearings
FREE, LEVEL = 1.0, 45.0                  # mm, deg
SY_PL = dict(al=276.0, al7075=480.0)     # side plate: 7075-T651 sheet, 1.5 ... 6 mm (AMS 4045: 462 ... 483)
O = np.array([0.0, 60.0, 0.0])           # middle of the snout's seat, inner face of the side plate
yb, LB = C.yb, C.yb[1] - C.yb[0]
R_EDGE = 280.0                           # where the wheel's edge meets the rim, on average
RIMPARTS = ("plate_", "led_line", "seam", "belt_panel", "panel_screw")              # they give way together with the rim: see stop()
e_ = lambda a: np.array([math.cos(a), math.sin(a)])                                  # (x, z)


# ------------------------------------------------------------------------------------------------ side plate
class Plate:
    """Side plate, 10-node tetrahedra, held at its screws, loaded at the snout's seat and on the rim; one factorization for all loads."""

    def __init__(self, h=9.0):
        import calc_body as CB
        c = next(q for q in CB.fea_cases() if q["name"] == "side plate LC1")
        self.skip, self.mat = c["skip"], c["mat"]
        gmsh.initialize(["-nt", "1"], interruptible=False)
        gmsh.option.setNumber("General.Terminal", 0)
        f = f"/tmp/room_{os.getpid()}.step"
        cq.exporters.export(cq.Workplane(obj=c["shape"]), f)
        gmsh.model.occ.importShapes(f)
        os.remove(f)
        gmsh.model.occ.synchronize()
        for k, v in (("MeshSizeMax", h), ("MeshSizeMin", h / 5), ("MeshSizeFromCurvature", 12), ("HighOrderOptimize", 1)):
            gmsh.option.setNumber("Mesh." + k, v)
        gmsh.model.mesh.generate(3)
        gmsh.model.mesh.setOrder(2)
        tag, xyz, _ = gmsh.model.mesh.getNodes()
        et, _, en = gmsh.model.mesh.getElements(3)
        gmsh.finalize()
        ids, T = np.unique(en[list(et).index(11)].astype(int), return_inverse=True)
        pos = np.zeros(int(tag.max()) + 1, int)
        pos[tag.astype(int)] = np.arange(len(tag))
        self.X, self.T = X, T = xyz.reshape(-1, 3)[pos[ids]], T.reshape(-1, 10)
        E, nu = 71e3, .33
        self.D = D = np.zeros((6, 6))
        D[:3, :3] = E / (1 + nu) / (1 - 2 * nu) * (nu * np.ones((3, 3)) + (1 - 2 * nu) * np.eye(3))
        D[3:, 3:] = np.eye(3) * E / 2 / (1 + nu)
        a, b, K = .5854101966, .1381966011, 0
        for L in np.full((4, 4), b) + np.eye(4) * (a - b):
            B, J = self.B(L)
            K = K + np.einsum("eki,kl,elj,e->eij", B, D, B, J / 24, optimize=True)
        dof = (3 * T[:, :, None] + np.arange(3)).reshape(len(T), 30)
        K = sp.coo_matrix((K.ravel(), (np.repeat(dof, 30, 1).ravel(), np.tile(dof, (1, 30)).ravel())), shape=(3 * len(X),) * 2).tocsr()
        self.fr = np.flatnonzero(~np.repeat(c["fixed"](*X.T), 3))
        self.K = K[self.fr][:, self.fr]
        self.r, self.a = np.hypot(X[:, 0], X[:, 2]), np.arctan2(X[:, 2], X[:, 0])
        self.hub = (self.r < 58.5) & (X[:, 1] < 60.01)

    def B(self, L):
        """Strain matrix of all elements at the barycentric point L (gmsh's order of nodes), and det J."""
        a, b, c, d = 4 * np.asarray(L)
        g = np.array([[a - 1, 0, 0, 0], [0, b - 1, 0, 0], [0, 0, c - 1, 0], [0, 0, 0, d - 1], [b, a, 0, 0], [0, c, b, 0], [c, 0, a, 0], [d, 0, 0, a], [0, 0, d, c], [0, d, 0, b]])
        d = (g[:, 1:] - g[:, :1]).T
        J = np.einsum("ab,ebc->eac", d, self.X[self.T])
        G = np.einsum("eab,bc->eac", np.linalg.inv(J), d)
        B = np.zeros((len(J), 6, 30))
        for k, (i, j) in enumerate(((0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (2, 0))):
            B[:, k, j::3] = G[:, i]
            if i != j:
                B[:, k, i::3] = G[:, j]
        return B, abs(np.linalg.det(J))

    def solve(self, R):
        U = np.zeros_like(R)
        try:
            import pypardiso
            U[self.fr] = pypardiso.spsolve(self.K, R[self.fr])
        except ImportError:
            import scipy.sparse.linalg as sla
            U[self.fr] = sla.splu(self.K.tocsc(), permc_spec="MMD_AT_PLUS_A", options=dict(SymmetricMode=True)).solve(R[self.fr])
        return U

    def on(self, m, F):
        R = np.zeros((len(self.X), 3))
        R[m] = np.array(F, float) / m.sum()
        return R

    def flex(self, st):
        """Unit loads: force x, y, z and moment x, z at O, and 1 N inward on each station (r0, r1, angle, half width) of the outer face."""
        X, m = self.X, self.X[:, 1] < 45.01                          # the actuator's ring

        def moment(a):
            R = np.zeros((len(X), 3))
            R[m] = np.cross(a, (X[m] - O) * (1, 0, 1))
            return R / (np.cross(X[m] - O, R[m]).sum(0) @ np.array(a))
        mx, mz = moment((1, 0, 0)), moment((0, 0, 1))
        R = [self.on(m, (1, 0, 0)) - 15 * mz, self.on(m, (0, 1, 0)), self.on(m, (0, 0, 1)) + 15 * mx, mx, mz]
        for k, q in enumerate(R):
            assert abs(np.r_[q.sum(0), np.cross(X - O, q).sum(0)][[0, 1, 2, 3, 5]] - np.eye(5)[k]).max() < 2e-2 * (1 if k > 2 else 60), (k, q.sum(0), np.cross(X - O, q).sum(0))
        self.st, self.sel, self.face = [], [], []
        for s in st:
            n = np.flatnonzero((self.r >= s[0]) & (self.r <= s[1]) & (abs((self.a - s[2] + math.pi) % (2 * math.pi) - math.pi) < s[3]) & (X[:, 1] > 61.9))
            n = n[X[n, 1] > X[n, 1].max() - 1.6] if len(n) else n
            if len(n) > 8:
                self.st.append(s)
                self.sel.append(n)
                self.face.append(X[n, 1].mean())
        for n in self.sel:
            q = np.zeros((len(X), 3))
            q[n, 1] = -1 / len(n)
            R.append(q)
        self.U = self.solve(np.stack([q.ravel() for q in R], 1))
        P, A = X[self.hub] - O, np.zeros((3 * self.hub.sum(), 6))
        for i, w in enumerate(np.eye(3)):
            A[i::3, i] = 1
            A[:, 3 + i] = np.cross(w, P).ravel()
        U = self.U.reshape(len(X), 3, -1)
        self.H = np.linalg.lstsq(A, U[self.hub].reshape(len(A), -1), rcond=None)[0]              # motion of the snout's seat (6) x loads
        self.Q = np.array([-U[n, 1].mean(0) for n in self.sel])                                  # stations x loads, inward
        return self

    def stress(self, q):
        """von Mises stress of every element, near its corners, for the loads q."""
        u = (self.U @ q)[(3 * self.T[:, :, None] + np.arange(3)).reshape(len(self.T), 30)]
        out, at = np.zeros(len(self.T)), self.X[self.T[:, :4]].mean(1)
        for L in np.full((4, 4), .05) + np.eye(4) * .8:
            s = np.einsum("kl,elj,ej->ek", self.D, self.B(L)[0], u, optimize=True)
            out = np.maximum(out, np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1)))
        out[self.skip(*at.T)] = 0
        return out, at


# ------------------------------------------------------------------------------------------------ wheel
def shaft(r1, r2):
    """Snout: way of the hub at the inner bearings (up) and its slope (outer end up) from the forces of inner and outer bearings on the hub (up)."""
    EI, s = 71.7e3 * C.ring_I(W.BRG["d"], 2 * W.R_BORE), np.linspace(I.PL_OUT + W.FL_T, yb[1], 200)
    M, ds = r1 * np.clip(yb[0] - s, 0, None) + r2 * (yb[1] - s), s[1] - s[0]
    w = np.cumsum(np.cumsum(M) * ds / EI) * ds
    a, b = np.interp(yb[0], s, w) + r1 / 2 / 1.5e5, w[-1] + r2 / 1.0e5
    return a, (b - a) / LB


def wheels():
    out = []
    for lab, E in (("nominal", None), ("softest shell", W.E_LOW)):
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

    def __init__(self, H, y, F, off, P, lean, crown=False, flat=False, name=""):
        o = H.load(y, tuple(1500 * f for f in F), off, crown=crown)
        self.H, self.U, self.name, self.off = H, H.m.U * (P / 1500), f"{name}, {H.lab}, straps {off:.0f}", math.radians(off)
        rc = C.R if flat else math.sqrt(W.RO ** 2 - y * y)
        Fr, Fa = -P * F[0], -P * F[1]                              # on the hub: up, inward
        r2 = (Fr * (y - yb[0]) - Fa * rc) / LB
        self.a, self.sl = shaft(Fr - r2, r2)
        self.M = Fr * (y - O[1]) - Fa * rc                          # on the plate; negative: the wheel's bottom inward
        self.w = lean * self.M * FRAME + math.copysign(.02 / LB, self.M)
        self.shape = []
        for u in o["rim"] * (P / 1500):
            H.pair.solve(u)
            n, v = H.pair.hubs[1], H.pair.u.reshape(-1, 3)
            self.shape.append(((H.pair.X[:n, 0], v[:n, :2]), (H.pair.X[n:, 0], v[n:, :2])))

    def at(self, th, node, kind, X, f=1.0):
        """Moved points. node: next node of the section; kind: 0 shell and rim, 1 the disc's straps, 2 the star's, 3 stiff, 4 edge of the tread."""
        u = section(self.U, th)
        d = u[node]
        k = ((th - self.off) / math.radians(36)) % 10
        a, t = int(k), k - int(k)
        for q in (1, 2):
            m = kind == q
            d[m] = sum(g * np.stack([np.interp(X[m, 0], self.shape[b % 10][q - 1][0], self.shape[b % 10][q - 1][1][:, j]) for j in (0, 1)], 1) for b, g in ((a, 1 - t), (a + 1, t)))
        d[kind == 3] = 0
        d[kind == 4] = edge(self.H, u)(X[kind == 4])
        c, s = math.cos(th), self.sl + self.w
        d[:, 0] -= c * (self.a + self.sl * (X[:, 1] - yb[0]) + self.w * (X[:, 1] - O[1])) + PLAY[0]
        d[:, 1] += c * s * X[:, 0] - PLAY[1]
        return X + f * d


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
    return ry(p), np.degrees(np.arctan2(p[:, 2], p[:, 0]))


def solids():
    from assemble import build
    wh, st, arms = [], [], 0.0
    P = build(verbose=False)[0]
    for p in P:
        b = p.shape.BoundingBox()
        if p.body[:3] in ("arm", "tip"):
            arms = max(arms, abs(b.ymin), abs(b.ymax))
        if p.body == "wheelR" or max(abs(b.ymin), abs(b.ymax)) < 48:
            continue
        (wh if p.body == "wheelL" else st).append((p.name, *tri(p.shape, .1)))
    W0 = cKDTree(grid(np.vstack([fine(v, f, 3.0)[0] for _, v, f in wh]), 1.0))
    S, name = [], []
    for n, v, f in st:
        q, a = fine(v, f, .6, W0)
        q, a = q[q[:, 1] > 48], a[q[:, 1] > 48]
        if len(q):
            S.append(np.unique(np.c_[np.full(len(q), len(name)), np.round(a / 3) * 3, np.round(q / .2) * .2], axis=0))
            name.append(n)
    r = np.arange(200, 300, .4)                                     # arms and tips pass beside the wheels in every position
    S.append(np.vstack([np.c_[np.full(len(r), len(name)), np.full(len(r), a), r, np.full(len(r), arms)] for a in range(-180, 180, 3)]))
    name.append(f"arms, out, |y| {arms:.1f}")
    S = np.vstack(S)
    near, X, K = cKDTree(grid(S[:, 2:], .5)), [], []
    for n, v, f in wh:
        q = grid(fine(v, f, .6, near)[0], .2)
        inner = q[:, 0] < W.R_IN
        k = np.where(inner, 2 if n.startswith(("star", "web")) else 1, 0)
        k[q[:, 0] < 62] = 3
        k[(q[:, 1] < 80) & n.startswith("crown_pad")] = 4
        X.append(q)
        K.append(k)
    print(f"{len(P)} parts: {len(wh)} of the left wheel, {len(st)} that do not turn with it (both sides, |y| above 48); {len(S)} points near the wheel, {sum(map(len, X))} on it", flush=True)
    return name, S, np.vstack(X), np.concatenate(K)


def room(cases, sol, pitch=180.0, steps=(1.0,), skip=()):
    """Smallest distance to each part that stands still: {name: (mm, case, angle from the contact, r, |y|)}; the body pitched by up to so many degrees either way.
    steps: parts of the motion that are looked at too, so that nothing passes through something."""
    name, S, X, K = sol
    S = S[~np.isin(S[:, 0], [i for i, n in enumerate(name) if n.startswith(tuple(skip) or "-")])]
    d, TH = abs((S[:, 1] + 270) % 360 - 180), np.arange(0, 181, 6)                       # angle from straight down
    Q = [np.unique(S[abs(d - p) <= pitch + 3][:, [0, 2, 3]], axis=0) for p in TH] if pitch < 180 else [np.unique(S[:, [0, 2, 3]], axis=0)] * len(TH)
    best = {}
    for c in cases:
        node = c.H.tree.query(X)[1]
        for p, q in zip(TH, Q):
            if not len(q):
                continue
            i = q[:, 0].astype(int)
            for f in steps:
                g = np.minimum(cKDTree(c.at(math.radians(p), node, K, X, f)).query(q[:, 1:], distance_upper_bound=15.0)[0], 15.0)
                g = np.sqrt(np.maximum(g * g - .4 ** 2, 0))           # points up to 0.4 mm beside the nearest place
                m = np.full(len(name), 99.0)
                np.minimum.at(m, i, g)
                for k in np.flatnonzero(m < 14):
                    if m[k] < best.get(name[k], (99,))[0]:
                        j = np.flatnonzero(i == k)
                        j = j[g[j].argmin()]
                        best[name[k]] = (float(m[k]), c.name, p, q[j, 1], q[j, 2])
    return best


def report(what, best, need=FREE, count=True):
    s = sorted(best.items(), key=lambda b: b[1][0])
    print(f"\n{what}: at least {need} mm")
    for n, b in s[:12]:
        print(f"  {n:28s}{b[0]:6.2f} mm at r {b[3]:.1f}, |y| {b[4]:.1f}, {b[2]} deg from the contact; {b[1]}{'' if b[0] >= need else '   < ' + str(need)}", flush=True)
    return sum(b[0] < need for _, b in s) * count


# ------------------------------------------------------------------------------------------------ the wheel's edge on the rim of the side plate
STN = [(a, b, math.radians(t), math.radians(6.0)) for t in range(-32, 214, 12) for a, b in ((250.0, 266.0), (266.0, 280.0), (280.0, 287.0))]
K_TREAD = 60.0                           # N/mm on 12 deg: the tread's edge, pressed along the axle (20 MPa x 7 x 60 mm x 0.7 over 36 mm, less for the core that shears: estimate)


def stop(H, pl, y, M, h, turn):
    """Drop on |y|, the body pitched by `turn` (rad): forces between the wheel's edge and the rim. Complementarity: gap >= 0, force >= 0."""
    F = C.normal(y)
    P = C.impact(y, H.load(y, tuple(1500 * f for f in F), 0.0)["give"] / 1500 - 1 / 4000.0, h, M)[0]           # the stop bridges snout, bearings and plate: the wheel's own give alone
    c, pc, n, nl = Case(H, y, F, 0.0, P, 0.0), turn - math.pi / 2, len(pl.st), pl.H.shape[1]
    up, ang = -e_(pc), np.array([s[2] for s in pl.st]) - pc
    rr, tread = np.array([(s[0] + s[1]) / 2 for s in pl.st]), np.array([s[1] > 281 for s in pl.st])
    p = np.array([[R_EDGE * math.cos(s[2]), W.Y_E - 1, R_EDGE * math.sin(s[2])] for s in pl.st]) - O
    five = lambda f, m: np.r_[f, m[0], m[2]]
    G5 = np.array([five((0, 1, 0), np.cross(q, (0, 1, 0))) for q in p])                    # 1 N outward on the wheel's edge, as loads of the plate at O

    def stiff(f, w, q):                                             # way along the axle of the wheel's edge from forces on the bearings and motion of the plate
        r2 = w / LB
        sl = np.array([shaft(f[i] - r2[i], r2[i])[1] for i in (0, 1)])
        h_ = pl.H @ q * FRAME
        return np.array([-R_EDGE * sl @ e_(s[2]) + (h_[:3] + np.cross(h_[3:], q_))[1] for s, q_ in zip(pl.st, p)])
    ground = np.array([c.Fr * up[0], -c.Fa, c.Fr * up[1]])
    q0, w0 = np.zeros(nl), -c.Fr * yb[0] * up
    q0[:5] = five(ground, np.cross(-O, ground))
    us = [edge(H, section(c.U, t))(np.array([[r, W.Y_E]]))[0] for t, r in zip(ang, rr)]
    free = np.where(tread, W.Y_E - 1, W.Y_E) - np.array(pl.face) + np.array([u[1] for u in us]) + stiff(c.Fr * up, w0, q0) + pl.Q @ q0
    rad = np.array([u[0] for u in us]) + np.array([c.a * (up @ e_(s[2])) for s in pl.st])
    lo, hi = np.where(tread, 290.0, W.R_E) + rad, np.where(tread, 297.0, W.SEAT) + rad
    meets = np.minimum(hi, [s[1] for s in pl.st]) - np.maximum(lo, [s[0] for s in pl.st]) > 1.0
    G = np.zeros((n, n))
    for j in range(n):
        q = np.zeros(nl)
        q[:5], q[5 + j] = G5[j], 1
        G[:, j] = [edge(H, section(H.stop, t - ang[j]))(np.array([[r, W.Y_E]]))[0, 1] for t, r in zip(ang, rr)] + stiff(np.zeros(2), -R_EDGE * e_(pl.st[j][2]), q) + pl.Q @ q
        G[j, j] += tread[j] / K_TREAD
    act = np.zeros(n, bool)
    for _ in range(300):
        N = np.zeros(n)
        if act.any():
            N[act] = np.linalg.solve(G[np.ix_(act, act)], -free[act])
        gap = free + G @ N
        if N.min() < -1e-6:
            act[N.argmin()] = False
        elif (meets & ~act & (gap < -1e-3)).any():
            act[np.where(meets & ~act, gap, 9).argmin()] = True
        else:
            break
    q = q0.copy()
    q[:5] += G5.T @ N
    q[5:] = N
    w = w0 - R_EDGE * sum(k * e_(s[2]) for k, s in zip(N, pl.st))
    r2 = w / LB
    return dict(H=H.lab, M=M, h=h, y=y, turn=math.degrees(turn), P=P, N=N, q=q, q0=q0, r1=math.hypot(*(c.Fr * up - r2)), r2=math.hypot(*r2), Fa=c.Fa - N.sum(), bend=(pl.Q @ q), tread=tread, free=free, meets=meets, Fr=c.Fr)


def landings(pl, HH):
    print("\nlanding on the rim of the side plate, body pitched, worst of both loads, both shells and |y| 130 and 155")
    bad = 0
    for turn in range(0, 360, 15):
        R = [stop(H, pl, y, M, h, math.radians(turn)) for H in HH for M, h in ((I.M_ROBOT, C.DROP), (C.M_FULL, .25)) for y in (130.0, 155.0)]
        r = max(R, key=lambda q: q["N"].sum())
        out = []
        for q in (r["q"], r["q0"]):
            v, at = pl.stress(q)
            f = np.hypot(at[:, 0], at[:, 2]) < 66
            out += [(v[m].max(), *at[m][v[m].argmax()].round(0)) for m in (f, ~f)]
        t = [i for i in np.argsort(-r["N"])[:4] if r["N"][i] > 1]
        print(f"  {turn:3d} deg, {r['H']}, {r['M']:.0f} kg |y| {r['y']:.0f}: P {r['P'] / 1e3:.1f} kN, on the rim {r['N'].sum():.0f} N (" + ", ".join(f"{r['N'][i]:.0f} at {math.degrees(pl.st[i][2]):.0f} deg r {pl.st[i][0]:.0f}" for i in t)
              + f"), rim gives {r['bend'].max():.1f} mm, bearings {r['r1'] / 1e3:.1f} / {r['r2'] / 1e3:.1f} kN; plate MPa: flange {out[0][0]:.0f} at {out[0][1:]}, elsewhere {out[1][0]:.0f} at {out[1][1:]}; without the rim's help {out[2][0]:.0f} / {out[3][0]:.0f} at {out[3][1:]}", flush=True)
        bad += max(o[0] for o in out[:2]) * 1.15 > SY_PL[pl.mat]
    return bad


def main():
    pl = Plate().flex(STN)
    lean = max(pl.H[3, 3], pl.H[5, 4])
    print(f"side plate: {len(pl.X)} nodes; lean at the snout {1e9 * pl.H[3, 3]:.2f} / {1e9 * pl.H[5, 4]:.2f} mrad per 1000 N m about x / z; {len(pl.st)} places of the rim", flush=True)
    HH = wheels()
    bad = landings(pl, HH)
    sol, use, fall = solids(), [], []
    for H in HH:
        for off in (0.0, 18.0):
            use += [Case(H, y, C.normal(y), off, C.F_FALL, lean, name=f"1500 N on |y| {y:.0f}") for y in (107.5, 130.0, 155.0, 190.0, 217.0, 250.0)]
            for n, a, u in (("LC1", 0, C.F1[2]), ("LC3 inward", -abs(C.F3[1]), C.F3[2]), ("LC3 outward", abs(C.F3[1]), C.F3[2]), ("stairs' edge 820 N, 80 N inward", -80.0, 820.0), ("stairs' edge 820 N, 80 N outward", 80.0, 820.0)):
                p = math.hypot(a, u)
                use += [Case(H, y, (-u / p, a / p), off, p, lean, crown=y < W.Y_STEP, flat=True, name=f"{n} at |y| {y:.0f}") for y in (90.0, C.RIB)]
            for M, h in ((I.M_ROBOT, C.DROP), (C.M_FULL, .25)):
                for y in (107.5, 130.0, 142.0, 155.0, 190.0, 217.0, C.RIB):
                    F = (-1.0, 0.0) if y == C.RIB else C.normal(y)
                    P = C.impact(y, H.load(y, tuple(1500 * f for f in F), off)["give"] / 1500, h, M, flat=y == C.RIB)[0]
                    fall.append(Case(H, y, F, off, P, lean, flat=y == C.RIB, name=f"drop {h} m {M:.0f} kg {'upright' if y == C.RIB else f'on |y| {y:.0f}'}"))
    print(len(use), "loads of use,", len(fall), "drops", flush=True)
    bad += report("use, body at any pitch", room(use, sol))
    part = (.34, .67, 1.0)
    bad += report(f"drop, body pitched up to {LEVEL:.0f} deg", room(fall, sol, LEVEL, part, ("arms",)))
    bad += report("drop, body at any pitch, all but the rim of the side plate and what sits on it", room(fall, sol, 180.0, part, RIMPARTS + ("arms",)))
    report("for information: drop with the arms out beside the wheel", {k: v for k, v in room(fall, (["arms, out"], np.c_[np.zeros((sol[1][:, 0] == len(sol[0]) - 1).sum()), sol[1][sol[1][:, 0] == len(sol[0]) - 1][:, 1:]], *sol[2:])).items()}, count=False)
    print(f"{bad} below their minimum")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
