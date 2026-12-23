"""
Every part or group above 50 g in a hard landing (LC-M in iface.py): what holds it, the load, the lowest factor.
    python3 mk3/cad/calc_modules.py            # needs pypardiso; exits non-zero if something is below its factor or without a line
"""
import math
import os
import re
import sys
import tempfile

import numpy as np
import scipy.sparse as sp
from scipy.optimize import nnls

import body as B
import calc_drop as D
from base import *

G = 9.81
MAT = {"al": (69e3, .33, 276.0), "al5052": (70e3, .33, 193.0), "al7075": (71.7e3, .33, 503.0), "steel": (205e3, .29, 235.0),          # E, nu, yield, MPa
       "pa12": (1650.0, .39, 45.0), "pa12fr": (1600.0, .39, 42.0), "pcabs": (1200.0, .37, 30.0), "pc": (2300.0, .37, 62.0), "g10": (18e3, .15, 250.0), "peek": (3700.0, .4, 98.0)}
PITCH = range(0, 360, 15)


def cases():
    """Accelerations (g) in the axes of the body: along the radius at every pitch with +- the part sideways, and the level fall."""
    r, s, level = I_LCM
    for a in PITCH:
        u = np.array([math.cos(math.radians(a)), 0, math.sin(math.radians(a))])
        for v in (r * u + (0, s, 0), r * u - (0, s, 0), level * u):
            yield a, v


I_LCM = B.I.LANDING_G


class Solid:
    """Pieces {name: (shape, material)} grown together where they touch. held(x, y, z): fixed nodes, or three masks for fixed along x, y, z; loads are added with add(), solved at once."""
    def __init__(self, pieces, held, h, fine=()):
        with tempfile.TemporaryDirectory(prefix="mod_") as tmp:
            X, T, own = D.mesh({n: s for n, (s, _) in pieces.items()}, tmp, h, fine)
        T = T[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
        self.X, self.T, self.own, self.names, self.mat = X, T, own, list(pieces), [m for _, m in pieces.values()]
        self.el = {n: T[own == k] for k, n in enumerate(self.names)}
        self.C = [self.elast(m) for m in self.mat]
        fix = np.asarray(held(*X.T))
        fix = (np.stack([fix] * 3, 1) if fix.ndim == 1 else fix.T) & np.isin(np.arange(len(X)), T)[:, None]
        self.held = np.flatnonzero(fix.any(1))
        self.free, new = np.flatnonzero(~fix.ravel()), np.full(3 * len(X), -1)
        new[self.free] = np.arange(len(self.free))
        K = sp.csr_matrix((len(self.free),) * 2)
        for k, C in enumerate(self.C):
            for q in np.array_split(T[own == k], max(1, (own == k).sum() // 40000)):
                e = 0
                for L in D.GAUSS:
                    H, J = D.strain(X, q, L)
                    e = e + np.einsum("eki,kl,elj,e->eij", H, C, H, J / 24, optimize=True)
                dof = new[(3 * q[:, :, None] + np.arange(3)).reshape(len(q), 30)]
                i, j = np.repeat(dof, 30, 1).ravel(), np.tile(dof, (1, 30)).ravel()
                m = (i >= 0) & (j >= i)
                K = K + sp.coo_matrix((e.ravel()[m], (i[m], j[m])), shape=K.shape).tocsr()
        self.K, self.F = K, []

    @staticmethod
    def elast(m):
        E, nu, _ = MAT[m]
        C = np.zeros((6, 6))
        C[:3, :3] = E / (1 + nu) / (1 - 2 * nu) * (nu * np.ones((3, 3)) + (1 - 2 * nu) * np.eye(3))
        C[3:, 3:] = np.eye(3) * E / 2 / (1 + nu)
        return C

    def add(self, w, f):
        """Force f (N) shared out over the nodes with the weights w; -> its number"""
        self.F.append((w / w.sum())[:, None] * np.asarray(f, float))
        return len(self.F) - 1

    def weights(self, *names):
        return sum(D.body_weights(self.X, self.el[n]) for n in names)

    def solve(self):
        from pypardiso import PyPardisoSolver
        R = np.stack([f.ravel() for f in self.F], 1)
        U = np.zeros_like(R)
        s = PyPardisoSolver(mtype=2)
        U[self.free] = s.solve(self.K, np.asfortranarray(R[self.free]))
        s.free_memory(everything=True)
        self.K, self.U = None, U.reshape(len(self.X), 3, -1)

    def rest(self, W, pads):
        """Adds to every column of W the forces of the loads pads (1 N each, pushing the piece off its support) that keep these places from sinking in."""
        q = np.stack([self.F[p].ravel() for p in pads])
        P = q @ self.U.reshape(-1, self.U.shape[2])                 # how far each place moves off, per load
        L = np.linalg.cholesky((P[:, pads] + P[:, pads].T) / 2 + 1e-12 * np.eye(len(pads)))
        for w in W.T:
            w[pads] = nnls(L.T, -np.linalg.solve(L, P @ w), maxiter=5000)[0]
        return W

    def stress(self, name, W, over=0.0):
        """von Mises stress of each element and case, the largest of its points; over > 0: of the mean of all six stresses within that distance (mm). At a sharp inner corner and at the edge of a harder
        part the first grows with every finer mesh, the second does not."""
        T, C = self.el[name], self.C[self.names.index(name)]
        u, out = (self.U[T] @ W).reshape(len(T), 30, -1), 0
        mises = lambda s: np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1))
        if over:
            from scipy.spatial import cKDTree
            s = sum(np.einsum("ij,ejk,ekw->eiw", C, D.strain(self.X, T, L)[0], u, optimize=True) for L in D.GAUSS) / 4
            t = cKDTree(self.X[T[:, :4]].mean(1))
            A = sp.csr_matrix(t.sparse_distance_matrix(t, over, output_type="coo_matrix"))
            A.data[:] = 1
            A = (A - sp.diags(A.diagonal()) + sp.eye(len(T))).tocsr() @ sp.diags(D.volumes(self.X, T))
            return mises((sp.diags(1 / np.asarray(A.sum(1)).ravel()) @ A @ s.reshape(len(T), -1)).reshape(s.shape))
        for L in D.GAUSS:
            s = np.einsum("ij,ejk,ekw->eiw", C, D.strain(self.X, T, L)[0], u, optimize=True)
            out = np.maximum(out, mises(s))
        return out

    def reaction(self, near, W):
        """Force (3 x cases) that the held nodes with near(x, y, z) give to the body."""
        n, f = self.held[near(*self.X[self.held].T)], 0
        for k, C in enumerate(self.C):
            T = self.T[(self.own == k) & np.isin(self.T, n).any(1)]
            if len(T):
                u, m = (self.U[T] @ W).reshape(len(T), 30, -1), np.isin(T, n)
                for L in D.GAUSS:
                    H, J = D.strain(self.X, T, L)
                    g = np.einsum("eji,jk,ekl,elw,e->eiw", H, C, H, u, J / 24, optimize=True).reshape(len(T), 10, 3, -1)
                    f = f + np.einsum("enkw,en->kw", g, m)
        return f


    def moment(self, T, near, about, W):
        """Moment (N mm) that the held nodes with near() give to the elements T."""
        n = self.held[near(*self.X[self.held].T)]
        T = T[np.isin(T, n).any(1)]
        C, f = self.C[self.own[np.flatnonzero((self.T == T[0]).all(1))[0]]], 0
        u, m, x = (self.U[T] @ W).reshape(len(T), 30, -1), np.isin(T, n), self.X[T] - np.array(about)
        for L in D.GAUSS:
            H, J = D.strain(self.X, T, L)
            f = f + np.einsum("eji,jk,ekl,elw,e->eiw", H, C, H, u, J / 24, optimize=True)
        f = f.reshape(len(T), 10, 3, -1)
        q = lambda i, j: np.einsum("en,enw,en->w", x[..., i], f[:, :, j], m)
        return np.stack([q(1, 2) - q(2, 1), q(2, 0) - q(0, 2), q(0, 1) - q(1, 0)])


# mm between the battery's window at rest and the straps of the wheel's disc at the hardest moment of any landing (owner of the wheel, 23 December; calc_room.py replaces it): r of the place; its angle from the contact point
ROOM = (170, 190, 210, 220, 230), {0: (5.6, 4.1, 2.7, 2.2, 1.8), 15: (6.0, 5.0, 3.9, 3.5, 3.1), 30: (6.7, 6.0, 5.3, 4.9, 4.5), 60: (8.2, 7.9, 7.6, 7.4, 7.2), 90: (8.8,) * 5}


def interp2(T, r, a):
    return np.interp(a, list(T[1]), [np.interp(r, T[0], q) for q in T[1].values()])


OVER = {"frame": 1.6, "holder_in": 1.6, "holder_out": 1.6}         # printed parts, tough: mean over the thickness of a wall


def pack():
    """Battery: floor, housing and window grown together, the holders as plates that carry the cells, the two posts with their liners; it hangs on four lugs and two posts and leans on the plate."""
    P = {p.name: p.shape for p in B_PARTS()}
    ol, y0, yt = B.pack_outline, B.YO, 141.3
    slab = lambda y: solid(B.prism(ol(1.6), y, y + 5).cut(box(-300, 300, y - 1, y + 6, -145.0, 0), *[cyl(4.5, (x, y - 1, z), (x, y + 6, z)) for x, z in map(B.thru, (1, -1))]))
    a, b, Y = yt - 5.3, yt - 2.2, B.Y_CELL
    q = lambda c, r, u, v: cyl(r, (c[0], u, c[1]), (c[0], v, c[1]))
    pc = {"floor": (P["pack_floor_L"], "g10"), "frame": (P["pack_frame_L"], "pa12fr"), "window": (P["pack_window_L"], "pc"), "holder_in": (slab(Y - 1), "pcabs"), "holder_out": (slab(Y + B.CELL["h"] - 4), "pcabs")}
    for i, c in enumerate(map(B.thru, (1, -1))):
        pc[f"post{i}"] = solid(q(c, 3.5, y0, a).fuse(q(c, 6.05, y0, y0 + B.T_G10)).clean()), "al7075"          # gaps closed
        pc[f"liner{i}"] = solid(q(c, 4.5, y0 + B.T_G10, b).fuse(q(c, 7.2, b, yt)).cut(q(c, 3.5, y0, a))), "peek"
    th, lg = [B.thru(s) for s in (1, -1)], [B.lug(sg, r, d) for sg in (1, -1) for r, d, _ in B.LUG]
    at = lambda x, z, c: np.min([np.hypot(x - u, z - v) for u, v in c], axis=0)
    held = lambda x, y, z: (abs(y - y0) < .01) & (at(x, z, th) < 6.01) | (abs(y - y0 - B.H_LUG) < .01) & (at(x, z, lg) < 4.51)
    return pc, held, th, lg


def B_PARTS():
    k = B.Kit()
    B.packs(k)
    J = [j for j in k.J if j.name.startswith("pack_") and "_L" in j.name and "plate_L" not in j.members]
    parts = {p.name: p for p in k.P if p.name.endswith("_L")}
    for j in k.J:                                                   # the holes of the screws
        if j.name.startswith("pack_m4_L"):
            x, z = j.seat[0], j.seat[2]
            for n in ("pack_frame_L", "pack_floor_L"):
                parts[n].shape = solid(parts[n].shape.cut(cyl(2.25, (x, 60, z), (x, 80, z))))
    return parts.values()


CARGO = B.CARGO["drawer"]


def drawer(h=3.5):
    """One belly drawer with its limit of cargo: the cargo leans on one wall with all its weight, the drawer hangs on its two bolts, stands on the pan and leans on the flanges of the pan."""
    L = B.latch()
    x, z = B.X_BOLT, B.Z_KNOB
    glue = [box(x - 3.2, x + 5, *sorted((m * 54.5, m * 55.0)), z - 5, z + 5).cut(box(x - 4, x + 3.2, -60, 60, z - 3.15, z + 3.15)) for m in (1, -1)]
    S_ = Solid({"drawer": (B.drawer(), "al5052"), "latch_case": (solid(L["latch_case"].fuse(*glue).clean()), "pa12"), "latch_cover": (L["latch_cover"], "pa12")},
               lambda x, y, z: np.stack([(m := (abs(np.hypot(x - B.X_BOLT, z - B.Z_KNOB) - 3.05) < .02) & (abs(y) > B.DY - B.TS - .01)), (abs(x - 77) < 4) & (abs(y) < 4) & (z < B.DZ[0] + .01), m]), h)
    X, T = S_.X, S_.el["drawer"]
    n = np.zeros(len(X), bool)
    n[np.unique(T)] = True
    x0, x1 = B.DX
    t, m = B.TS, D.volumes(X, T).sum() * RHO["al5052" if "al5052" in RHO else "al"]
    print(f"drawer: {len(X)} nodes, sheet {m:.3f} kg, {CARGO:.0f} kg in it", flush=True)
    zc = X[:, 2] > B.DZ[0] + t + .5
    wall = {"front": n & zc & (abs(X[:, 0] - x1 + t) < .01), "back": n & zc & (abs(X[:, 0] - x0 - t) < .01), "L": n & zc & (abs(X[:, 1] - B.DY + t) < .01), "R": n & zc & (abs(X[:, 1] + B.DY - t) < .01)}
    own = S_.weights("drawer") / S_.weights("drawer").sum() * m + S_.weights("latch_case", "latch_cover") / S_.weights("latch_case", "latch_cover").sum() * .025
    face = n & (abs(X[:, 0] - B.X_FL) < 5)                          # the flanges carry the face
    own = own + face / face.sum() * .11
    M = own.sum()
    e = np.eye(3)
    k = {"x": S_.add(own, G * M * e[0]), "y": S_.add(own, G * M * e[1]), "z": S_.add(own, G * M * e[2]),
         **{q: S_.add(w.astype(float), G * CARGO * v) for (q, w), v in zip(wall.items(), (e[0], -e[0], e[1], -e[1]))}}
    pads = []
    for a in np.arange(x0 + 8, x1, 14.0):
        for b in np.arange(-48, 49, 16.0):                          # floor on the pan
            pads.append(S_.add((n & (X[:, 2] < B.DZ[0] + .01) & (np.hypot(X[:, 0] - a, X[:, 1] - b) < 6)).astype(float), e[2]))
    for a in (*np.arange(14.0, 45, 10), *np.arange(92.0, 123, 10)):       # runners at the flanges
        for sg in (1, -1):
            pads.append(S_.add((n & (abs(X[:, 1] - sg * B.DY) < .01) & (np.hypot(X[:, 0] - a, X[:, 2] + 167) < 6)).astype(float), -sg * e[1]))
    S_.solve()
    C = list(cases())
    W = np.zeros((len(S_.F), len(C)))
    for i, (a, v) in enumerate(C):
        W[k["x"], i], W[k["y"], i], W[k["z"], i] = v[0], v[1], v[2]
        W[k["front" if v[0] > 0 else "back"], i], W[k["L" if v[1] > 0 else "R"], i] = abs(v[0]), abs(v[1])
    W = S_.rest(W, pads)                                            # cargo pressed on the floor loads the pan, not the drawer
    lab = lambda i: f"{np.linalg.norm(C[i][1][[0, 2]]):.0f} g at {C[i][0]} deg, {C[i][1][1]:+.0f} g sideways"
    c = X[T[:, :4]].mean(1)
    s = S_.stress("drawer", W)
    s[np.hypot(c[:, 0] - B.X_BOLT, c[:, 2] - B.Z_KNOB) < 5] = 0     # pressure of the bolt in its hole: by formula
    v, at = s.max(1), []
    for q in np.argsort(-v)[:6000]:
        if len(at) < 8 and all(np.linalg.norm(c[q] - c[o]) > 12 for o in at):
            at.append(q)
    for q in at:
        print(f"   sheet    {v[q]:7.1f} MPa of 193 at {c[q].round(0).astype(int).tolist()}, {lab(s[q].argmax())}   SF {193 / v[q]:.2f}")
    for sg in (1, -1):
        f = S_.reaction(lambda x, y, z: y * sg > 40, W)
        print(f"   bolt {'L' if sg > 0 else 'R'}: {np.hypot(f[0], f[2]).max():.0f} N ({lab(np.hypot(f[0], f[2]).argmax())})")
    u = np.einsum("ndk,kw->ndw", S_.U[wall["front"]], W)
    print(f"   front wall moves by up to {abs(u[:, 0]).max():.1f} mm")
    return S_, W


def battery(h=7.0):
    pc, held, th, lg = pack()
    S_ = Solid(pc, held, h)
    X, y0 = S_.X, B.YO
    print(f"battery pack: {len(X)} nodes, volumes " + ", ".join(f"{n} {D.volumes(X, t).sum() / 1e3:.0f}" for n, t in S_.el.items()) + " cm3", flush=True)
    m = {"cells": 39 * B.CELL["m"] + .06, "bms": .19 + .024, "floor": .054, "frame": .111, "window": .047, "holders": .086}
    hi, ho = S_.weights("holder_in"), S_.weights("holder_out")
    hi, ho = hi / hi.sum(), ho / ho.sum()
    rest = sum(S_.weights(n) / S_.weights(n).sum() * m[n] for n in ("floor", "frame", "window"))
    fr = S_.weights("frame")
    fr = np.where((abs(X[:, 0]) < 62) & (X[:, 2] > -137), fr, 0)    # flat wall that the BMS is bonded to
    fr = fr / fr.sum() * m["bms"]
    M = sum(m.values())
    c = m["cells"] + m["holders"]
    k = [S_.add(rest + fr + c * (hi + ho) / 2, G * M * e) for e in np.eye(3)[[0, 2]]]
    out = S_.add(rest + fr + c * ho, (0, G * M, 0))
    into = S_.add(rest + fr + c * hi, (0, -G * M, 0))
    fl = np.unique(S_.el["floor"])
    fl = fl[abs(X[fl, 1] - y0) < .01]
    pl, r = B.side_plate(), B.pack_outline(3.0)
    at = [(x, z) for x in np.arange(-168, 169, 14.0) for z in np.arange(-178, -100, 11.0) if pl.isInside(Vector(x, 62.5, z)) and r.isInside(Vector(x, .5, z)) and min(np.hypot(x - u, z - v) for u, v in th + lg) > 9]
    pads = []
    for x, z in at:                                                 # where the plate lies behind the floor
        i = fl[np.hypot(X[fl, 0] - x, X[fl, 2] - z) < 9]
        w = np.zeros(len(X))
        w[i] = 1
        pads.append(S_.add(w, (0, 1, 0)))
    S_.solve()
    C = [(a, v) for a, v in cases()]
    W = np.zeros((len(S_.F), len(C)))
    for i, (a, v) in enumerate(C):
        W[k[0], i], W[k[1], i], W[out, i], W[into, i] = v[0], v[2], max(v[1], 0), max(-v[1], 0)
    W = S_.rest(W, pads)
    lab = lambda i: f"{np.linalg.norm(C[i][1][[0, 2]]):.0f} g at {C[i][0]} deg, {C[i][1][1]:+.0f} g sideways"
    d = np.hypot(X[S_.T[:, :4]].mean(1)[:, 0][:, None] - np.array([p[0] for p in th + lg]), X[S_.T[:, :4]].mean(1)[:, 2][:, None] - np.array([p[1] for p in th + lg])).min(1)
    for n in S_.names:
        s = S_.stress(n, W, OVER.get(n, 0.0))
        dd = d[S_.own == S_.names.index(n)]
        T = S_.el[n]
        ok = dd > 6.0 if n in ("floor", "frame") else X[T[:, :4], 1].mean(1) > y0 + 2.0 if n[:4] in ("post", "line") else dd > -1      # discs under the screws' heads; foot of the post: below
        s, T = s[ok], T[ok]
        e, i = np.unravel_index(s.argmax(), s.shape)
        y = MAT[S_.mat[S_.names.index(n)]][2]
        if os.environ.get("SPOTS"):                                 # the ten worst places, 12 mm apart
            v, p, at = s.max(1), X[T[:, :4]].mean(1), []
            for q in np.argsort(-v)[:4000]:
                if len(at) < 10 and all(np.linalg.norm(p[q] - p[o]) > 12 for o in at):
                    at.append(q)
            print("      " + "; ".join(f"{v[q]:.0f} at {p[q].round(0).astype(int).tolist()} {lab(s[q].argmax())}" for q in at))
        print(f"   {n:11s}{s[e, i]:7.1f} MPa of {y:.0f} at {X[T[e, :4]].mean(0).round(0).astype(int).tolist()}, {lab(i)}   SF {y / s[e, i]:.2f}")
    if os.environ.get("DUMP"):
        np.savez(os.environ["DUMP"], X=X, T=S_.T, own=S_.own, u=np.einsum("ndk,kw->ndw", S_.U, W).astype(np.float32), a=[a for a, _ in C], v=[v for _, v in C], pads=np.array(at), wp=W[pads])
    t = np.unique(S_.el["window"][:, :4])
    dy = S_.U[t, 1] @ W
    i = dy.max(0).argmax()
    for n in ("holder_in", "holder_out"):
        q = np.stack([S_.U[np.unique(S_.el[n]), e] @ W for e in range(3)])
        print(f"   {n}: mean motion up to " + ", ".join(f"{abs(v).max():.2f} mm along {a}" for v, a in zip(q.mean(1), "xyz")))
    r, th_ = np.hypot(X[t, 0], X[t, 2]), np.degrees(np.arctan2(X[t, 2], X[t, 0]))
    off = abs((th_[:, None] - np.array([a for a, _ in C]) + 180) % 360 - 180)                   # angle between the place and the point of the wheel that hits the ground: the masses press towards it
    room = np.array([[interp2(ROOM, q, u) for u in o] for q, o in zip(r, off)]) - .5 - dy
    n, i_ = np.unravel_index(room.argmin(), room.shape)
    print(f"   window against the straps of the wheel's disc: bulge {dy[n, i_]:.2f} mm at r {r[n]:.0f}, {off[n, i_]:.0f} deg from the contact point, {lab(i_)}: {room[n, i_] + .5:.2f} mm stay free (needs 0.5)")
    print(f"   window moves out by {dy.max():.2f} mm, {lab(i)}; everything at most {np.linalg.norm(np.einsum('ndk,kw->ndw', S_.U, W), axis=1).max():.2f} mm")
    for q, c in [("post", c) for c in th] + [("lug", c) for c in lg]:
        f = S_.reaction(lambda x, y, z: np.hypot(x - c[0], z - c[1]) < 7, W)
        a, p = np.hypot(f[0], f[2]), -f[1]
        if q == "post":                                             # what its M5 has to take: moment at the foot
            n = S_.el[f"post{th.index(c)}"]
            m = S_.moment(n, lambda x, y, z: np.hypot(x - c[0], z - c[1]) < 7, (c[0], y0, c[1]), W)
            print(f"      moment at its foot {np.hypot(m[0], m[2]).max() / 1e3:.2f} N m")
        print(f"   {q} {np.round(c, 0)}: across {a.max():.0f} N ({lab(a.argmax())}), pull {p.max():.0f} N ({lab(p.argmax())})")
    return S_, W


if __name__ == "__main__":
    todo = [q for q in sys.argv[1:] if not q[0].isdigit()] or ["battery", "drawer"]
    size = [float(q) for q in sys.argv[1:] if q[0].isdigit()]
    for q in todo:
        globals()[q](*size)
