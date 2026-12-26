"""
Every part or group above 50 g in the hardest landings (LC-M in iface.py): what holds it, the load, the lowest factor.
Loads: calc_landing.py, each part at its own frequency 15 % up and down, or at the worst of a range where nobody knows it; it acts back on the frame. Factor 1.5 against yield for the battery, 1.15 for
the rest. Judged with a tread that gives back 80 % of a blow's energy; the last table shows the factors without any loss and with 64 % beside it.
    python3 mk3/cad/calc_modules.py            # needs pypardiso; exits non-zero if something is below its factor or without a line
"""
import contextlib
import functools
import io
import math
import os
import re
import sys
import tempfile

import numpy as np
import scipy.sparse as sp
from scipy.optimize import nnls

import body as B
import iface as I
import calc_drop as D
import calc_landing as L
import belt_support as belt
from base import *

G = 9.81
MAT = {"al": (69e3, .33, 276.0), "al5052": (70e3, .33, 193.0), "al7075": (71.7e3, .33, 503.0), "steel": (205e3, .29, 235.0),          # E, nu, yield, MPa
       "pa12": (1650.0, .39, 45.0), "pa12fr": (1600.0, .39, 42.0), "pcabs": (1200.0, .37, 30.0), "pc": (2300.0, .37, 62.0), "g10": (18e3, .15, 250.0), "peek": (3700.0, .4, 98.0)}
CELL_E = 12.4e3                                                     # steel can 21.2 x 0.25 as a full cylinder that bends and shears like it between the holders; what is wound in it does not count
MAT["tray7075"] = (71.7e3, .33, D.C.SY["plate7075"])
MAT["resin"] = (250., .34, 25.)    # conditional joint properties, see BATTERY.md
MAT["cell"] = (CELL_E, .3, 1e9)
DATA, BAD, ROWS = L.load(), [], []


def row(part, what, val, allow, unit="MPa", need=1.15, note=""):
    sf = allow / max(abs(val), 1e-9)
    ROWS.append((part, what, sf, need))
    BAD.extend([part] * int(sf < need))
    print(f"   {part:12s}{what}: {val:.{3 if abs(val) < 1 else 1}f} {unit} of {allow:.{2 if allow < 10 else 0}f}{note}   SF {min(sf, 999):.2f} (needs {need}){'' if sf >= need else '   LOW'}", flush=True)


def felt(name, f, cargo=False):
    """Loads on a module of calc_landing.B_MODS at its frequencies f (Hz along x, y, z) and 15 % beside them: (acceleration of its centre in g and rad/s2, angle of the point that hits the ground, state)"""
    out = []
    for off in (1 / L.OFF, 1.0, L.OFF):
        mods = L.B_MODS(cargo)
        for n in mods:
            if n.split()[0] == name.split()[0]:
                mods[n] = mods[n] | dict(f=tuple(np.array(f) * off))
        for st in L.STATES:
            b = L.Landing(DATA, st, mods, .20 if cargo else .22)
            j = 6 * b.names.index(name)
            for a in L.PITCH:
                q = np.stack([t[2][j:j + 6] for t in b.run(a)]) / ([G * 1e3] * 3 + [1.0] * 3)
                out += [(v, (a - 90) % 360, f"{st}, pitch {a:+d}, {'' if off == 1 else 'softer, ' if off < 1 else 'stiffer, '}{np.hypot(v[0], v[2]):.0f} g and {abs(v[1]):.0f} g sideways") for v in L.worst(q)]
    return out


@functools.cache
def fall(cargo, r):
    """All landings with a tread that gives back the share r"""
    return L.Fall(DATA, cargo)


SCAN = (50.0, 65.0, 80.0, 100.0, 140.0, 200.0, 300.0, 1000.0)       # Hz


def at_worst(lump, q, f0, zeta, cargo=False, own=None):
    """Loads (n x 3, g) on what hangs on a piece of the frame, q: its mass (mass_props), from f0 (Hz) up to rigid. own: what of it that piece holds already (all). 5 % of it stay there, a piece without mass cannot be solved."""
    m, p, c = q["mass"], own or q, np.array(q["com_mm"], float)
    part = dict(mass=.95 * p["mass"], com_mm=p["com_mm"], I_com_kgm2=.95 * np.array(p["I_com_kgm2"]))
    mod = lambda f: dict(on=lump, m=m, com=c, I=np.array(q["I_com_kgm2"]), f=(f,) * 3, zeta=zeta, part=part)
    F = fall(cargo, NOW[0])
    return np.array([v[:3] for f in SCAN if f >= f0 for v, _, _ in F.felt("this", mod(f), ("bay's cargo",) if own else ())])


NOW = [L.JUDGED]


class Solid:
    """Pieces {name: (shape, material)} grown together where they touch. held(x, y, z): fixed nodes, or three masks for fixed along x, y, z; loads are added with add(), solved at once."""
    def __init__(self, pieces, held, h, fine=(), block=40000):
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
            for q in np.array_split(T[own == k], max(1, (own == k).sum() // block)):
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

    def stress(self, name, W, samples=1500000):
        """Of each element of the piece: the largest von Mises stress of its points over all cases, and in which case"""
        T, C, S_, I_ = self.el[name], self.C[self.names.index(name)], [], []
        for t in np.array_split(T, max(1, len(T) * W.shape[1] // samples)):
            u, out = (self.U[t] @ W).reshape(len(t), 30, -1), 0
            for q in D.GAUSS:
                s = np.einsum("eik,ekw->eiw", np.einsum("ij,ejk->eik", C, D.strain(self.X, t, q)[0]), u, optimize=True)
                out = np.maximum(out, .5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1))
            i = out.argmax(1)
            S_.append(np.sqrt(out[np.arange(len(t)), i]))
            I_.append(i)
        return np.concatenate(S_), np.concatenate(I_)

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


def pack():
    """Battery: floor, housing, window, both holders and the cells bonded into their pockets, the two posts with their liners; it hangs on four lugs and two posts and leans on the plate."""
    parts = {p.name: p for p in B_PARTS()}
    P = {n: p.shape for n,p in parts.items()}
    ol, y0, yt, Y, H = B.pack_outline, B.YO, 141.3, B.Y_CELL, B.CELL["h"]
    at_ = [B.pxz(r, t) for r in B.RC for t in B.TH]
    up = lambda r, a, b: [cyl(r, (x, a, z), (x, b, z)) for x, z in at_]

    def slab(y, lip):                                               # to the wall of the housing, pockets 4 mm deep, lip 1 mm
        s = B.prism(ol(1.6), y, y + 5).intersect(B.sector(161.9, 240, -150, -30, y - 1, y + 6, 48)).cut(*[cyl(4.5, (x, y - 1, z), (x, y + 6, z)) for x, z in map(B.thru, (1, -1))])
        a, b = (y + 1, y + 6) if lip < 0 else (y - 1, y + 4)
        return max(s.cut(*up(B.CELL["d"] / 2, a, b), *up(8.6, y - 1, y + 6)).clean().Solids(), key=lambda q: q.Volume())
    a, b = yt - 5.3, yt - 2.2
    q = lambda c, r, u, v: cyl(r, (c[0], u, c[1]), (c[0], v, c[1]))
    pc = {"floor": (P["pack_floor_L"], "tray7075"), "frame": (P["pack_frame_L"], "pa12fr"), "window": (P["pack_window_L"], "pc"), "holder_in": (slab(Y - 1, -1), "pcabs"), "holder_out": (slab(Y + H - 4, 1), "pcabs")}
    for i, c in enumerate(map(B.thru, (1, -1))):
        pc[f"post{i}"] = solid(q(c, 3.5, y0, a).fuse(q(c, 6.05, y0, y0 + B.T_POST)).clean()), "al7075"          # gaps closed
        pc[f"liner{i}"] = solid(q(c, 4.5, y0 + B.T_POST, b).fuse(q(c, 7.2, b, yt)).cut(q(c, 3.5, y0, a))), "peek"
    pc |= {f"cell{i}": (s, "cell") for i, s in enumerate(up(B.CELL["d"] / 2, Y, Y + H))}
    pc["adhesive"] = P["pack_bond_L"], "resin"
    th, lg = [B.thru(s) for s in (1, -1)], [B.lug(sg, r, d) for sg in (1, -1) for r, d, _ in B.LUG]
    at = lambda x, z, c: np.min([np.hypot(x - u, z - v) for u, v in c], axis=0)
    held = lambda x, y, z: (abs(y - y0) < .01) & (at(x, z, th) < 6.01) | (abs(y - y0 - B.H_LUG) < .01) & (at(x, z, lg) < 4.51)
    return pc, held, th, lg, parts["pack_insulation_L"].mass


def B_PARTS():
    k = B.Kit()
    B.packs(k)
    parts = {p.name: p for p in k.P if p.name.endswith("_L")}
    floor = parts["pack_floor_L"]
    for j in k.J:
        if j.name.startswith("pack_m4_L"):
            x, _, z = j.seat
            floor.shape = solid(floor.shape.cut(cyl(kernel.CLEAR[4]/2, (x, 60, z), (x, 80, z))))
    return parts.values()


CARGO = B.CARGO["drawer"]


@functools.cache
def drawer_model(h):
    """One belly drawer with its limit of cargo: the cargo leans on one wall with all its weight, the drawer hangs on its two bolts, stands on the pan and leans on the flanges of the pan."""
    lt = B.latch()
    x, z = B.X_BOLT, B.Z_KNOB
    glue = [box(x - 3.2, x + 5, *sorted((m * 54.5, m * 55.0)), z - 5, z + 5).cut(box(x - 4, x + 3.2, -60, 60, z - 3.15, z + 3.15)) for m in (1, -1)]
    S_ = Solid({"drawer": (B.drawer(), "al5052"), "latch_case": (solid(lt["latch_case"].fuse(*glue).clean()), "pa12"), "latch_cover": (lt["latch_cover"], "pa12")},
               lambda x, y, z: np.stack([(m := (abs(np.hypot(x - B.X_BOLT, z - B.Z_KNOB) - 3.05) < .02) & (abs(y) > B.DY - B.TS - .01)), (abs(x - 77) < 4) & (abs(y) < 4) & (z < B.DZ[0] + .01), m]), h)
    X, T = S_.X, S_.el["drawer"]
    n = np.zeros(len(X), bool)
    n[np.unique(T)] = True
    x0, x1 = B.DX
    t, m = B.TS, D.volumes(X, T).sum() * RHO["al5052" if "al5052" in RHO else "al"]
    print(f"\nDrawer: {len(X)} nodes, sheet {m:.3f} kg, {CARGO:.1f} kg in it", flush=True)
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
            pads.append(S_.add((n & (abs(X[:, 1] - sg * B.DY) < .01) & (abs(X[:, 0] - a) < 5) & (abs(X[:, 2] - sum(B.RUNNER) / 2) < 3)).astype(float), -sg * e[1]))
    S_.solve()
    m1 = own + sum(w / w.sum() * CARGO / 4 for w in wall.values())

    def comb(V):
        W = np.zeros((len(S_.F), len(V)))
        for i, v in enumerate(-np.array(V)):
            W[k["x"], i], W[k["y"], i], W[k["z"], i] = v[:3]
            W[k["front" if v[0] > 0 else "back"], i], W[k["L" if v[1] > 0 else "R"], i] = abs(v[0]), abs(v[1])
        return S_.rest(W, pads)                                     # cargo pressed on the floor loads the pan, not the drawer
    return S_, comb, [tone(S_, comb(45.0 * np.eye(3)[[a, a]] * [[1], [-1]]), m1, a) for a in range(3)], wall["front"], lt


def drawer(h=3.5):
    S_, comb, f, front, lt = drawer_model(h)
    X, T = S_.X, S_.el["drawer"]
    print(f"   its own frequency along x, y, z: {f[0]:.0f}, {f[1]:.0f}, {f[2]:.0f} Hz (calc_landing.py works with {', '.join(f'{q:.0f}' for q in L.F_DRAWER)})")
    row("frequency", "calc_landing.py against this, softest axis", L.OFF, L.OFF / max(max(a / b, b / a) for a, b in zip(f[:2], L.F_DRAWER)) * L.OFF, "x", 1.0)
    C = felt("drawer F", f, True)
    W, lab = comb([v[:3] for v, _, _ in C]), lambda i: C[i][2]
    print(f"   {len(C)} loads; the hardest: {lab(int(np.argmax([np.linalg.norm(v[:3]) for v, _, _ in C])))}")
    c = X[T[:, :4]].mean(1)
    v, w = S_.stress("drawer", W)
    v[np.hypot(c[:, 0] - B.X_BOLT, c[:, 2] - B.Z_KNOB) < 5] = 0     # pressure of the bolt in its hole: by formula
    at = []
    for q in np.argsort(-v)[:6000]:
        if len(at) < 6 and all(np.linalg.norm(c[q] - c[o]) > 12 for o in at):
            at.append(q)
    for q in at:
        row("sheet", f"stress at {c[q].round(0).astype(int).tolist()}, {lab(w[q])}", v[q], 193.0)
    f_ = [np.hypot(*S_.reaction(lambda x, y, z: y * sg > 40, W)[[0, 2]]) for sg in (1, -1)]
    F = max(q.max() for q in f_)
    row("bolts", f"shear, {F:.0f} N on one, cargo spread evenly, {lab(int(np.argmax(np.maximum(*f_))))}", F / (math.pi * 9), 503.0 * .577)
    lock(F, max(np.linalg.norm(v[:3]) for v, _, _ in C), {n: q.Volume() * RHO[r] for n, q, r in ((n, lt[n], r) for n, r in (("latch", "pa12"), ("latch_shaft", "al"), ("latch_crank", "ss"), ("latch_bolt0", "al7075"), ("latch_bolt1", "al7075")))})
    u = np.einsum("ndk,kw->ndw", S_.U[front], W)
    print(f"   front wall moves by up to {abs(u[:, 0]).max():.1f} mm")
    return S_, W


def lock(F, a, m):
    """The two bolts that hold a drawer: F N on the harder loaded one with the cargo spread evenly, a g, m: masses of the parts of the lock (kg)"""
    d, F = 6.0, 1.5 * F                                             # cargo at one side wall: three quarters on that bolt instead of half
    e, l = (I.PL_IN + 1 + B.Y_TIP - 1.2) / 2 - (B.DY - B.TS / 2), 30.0         # middle of what is in the plate, from the drawer's wall; between its two guides
    way, play = B.Y_TIP - 1.2 - I.PL_IN, 58.0 - B.DY - 1.5          # in the plate; runner to the flange of the pan
    row("lock", f"bending of the bolt at the drawer's wall, cargo at one side: {F:.0f} N", F * e / (math.pi * d ** 3 / 32), 503.0)
    row("lock", "pressure in the 1 mm wall of the drawer", F * (1 + e / l) / (d * B.TS), 1.5 * 193.0)
    row("lock", f"pressure on the edge of the hole in the side plate, {way - play:.1f} mm of it with the drawer pushed to the other side", F / (d * (way - play)), 276.0)
    row("lock", "pressure in the printed guide at its inner end", F * e / l / (6.0 * 15.0), 42.0)
    # shut, the bolts stand on the dead centre of the crank. What could turn it all the same: 2 deg of play, a knob 0.2 mm out of balance, the robot thrown into a turn (as if 40 g came from the turn at the rim alone)
    r, g, b2 = B.R_CRANK * math.sin(math.radians(2)), a * G, m["latch_bolt0"] + m["latch_bolt1"]
    t = g * b2 * r + g * .2 * (m["latch"] + m["latch_shaft"] + m["latch_crank"]) + 40 * G / .285 * (m["latch"] * 110 + b2 * B.R_CRANK ** 2) / 1e3
    row("lock", f"moment that could turn it at {a:.0f} g, against the ball that holds the knob (6 N, half lost)", t, 6.0 * 12.0 / 2, "N mm", 3.0)
    row("lock", "turn at which the first bolt has left its plate; it stands at 0 deg, the ball gives 10", 10.0, math.degrees(math.acos(1 - way / B.R_CRANK)), "deg", 3.0)
    row("lock", f"one hand: force at the end of the 34 mm wide knob, two fingers; then pull {.2 * (CARGO + .49) * G + 1.2:.0f} N", (6.0 * 12.0 + .3 * 6.0 * 3) / 17.0, 15.0, "N", 1.5)


def mast(P, mp):
    """The lowered mast in a landing: downwards it stands on its stops, upwards the servo holds it by the teeth; across the rods in their bushings."""
    q = [mp[n] for n in P if P[n].body == "mast"]
    q = combine(q)
    m, c = q["mass"], np.array(q["com_mm"])
    v = at_worst("mast", q, 50, L.BOLTED)
    up, down = max(v[:, 2].max(), 0), max(-v[:, 2].min(), 0)
    print(f"\nMast, lowered: {m:.2f} kg, its centre at z {c[2]:.0f}; {up:.0f} g off its stops, {down:.0f} g onto them")
    Fd = (up + 1) * m * G - 3.0                                     # on its back the weight pulls off the stops too; friction of the two shoes
    for n, t, sy in zip(("rack", "pinion"), D.C.teeth(Fd), (42.0, D.C.SY_POM)):
        row(n, f"tooth root, robot on its back: teeth and servo alone hold {Fd:.0f} N", t, sy)
    row("servo", "the same force against its stall torque, which its gear has to stand", Fd, D.C.SERVO_F, "N")
    Fd = (down + 1) * m * G / 2
    row("stops", "pressure on two of POM, 76 mm2 each", Fd / 76.0, 20.0, need=1.5)
    row("stops", "give with the tail of the rack (12 x 9, 11 mm out), against the play in the teeth: these must not carry", Fd * 6 / 76 / 2800 + Fd * 11.0 ** 3 / (3 * 1650 * 12 * 9 ** 3 / 12), .33, "mm", 1.5)
    zb, a = (B.GUIDE[0] + 5, B.GUIDE[1] - 5), np.hypot(v[:, 0], v[:, 1])
    F = a.max() * m * G
    M = F * max(c[2] - zb[1], 0)
    row("rods", f"2 x 10 mm, 7075-T6, bending at the upper bushing: {a.max():.0f} g across, {F:.0f} N", M / 2 / (math.pi * 10 ** 3 / 32), 503.0)
    row("bushings", "10 x 10, pressure", (M / (zb[1] - zb[0]) + F) / 2 / 100, 40.0, note=" (iglidur G: 80 at rest)")
    (_, zl, zu), z0 = B.GUIDE_SIDE, B.Z_FOOT                        # inserts M4 pull 900 N, inserts M3 press on the PA12
    pull = sorted({z for _, z in B.GUIDE_AT})
    hold = 2 * 900 * sum((z - z0) ** 2 for z in pull) / (pull[-1] - z0) + 2 * 4.2 * 5.7 * 42.0 * (zu - zl)
    row("guide block", "moment on its screws, 6 x M4 and 4 x M3", F * abs(c[2] - z0) / 1e3, hold / 1e3, "N m")


def tone(S_, W, m, k, g=45.0):
    """Frequency (Hz) of a module along one axis, from the way its masses m (per node) go under g times their weight; contacts as they are then."""
    u = (S_.U[:, k] @ W)
    return math.sqrt(g * G * 1e3 / abs((m[:, None] * u).sum(0) / m.sum()).max()) / 2 / math.pi


@functools.cache
def pack_model(h):
    pc, held, th, lg, pack_film_mass = pack()
    S_ = Solid(pc, held, h)
    X, y0, cells = S_.X, B.YO, [n for n in pc if n[:4] == "cell"]
    m = {"cells": 39 * B.CELL["m"] + .06, "bms": .19 + .024, "window": .047, "holders": .086, "posts": .05}
    for n, rho in (("floor", RHO["al7075"]), ("frame", RHO["pa12"]), ("adhesive", B.BOND_RHO)):
        m[n] = rho * pc[n][0].Volume()
    m["floor"] += pack_film_mass
    sh = lambda *n: S_.weights(*n) / S_.weights(*n).sum()
    fr = sh("frame")
    fr = np.where((abs(X[:, 0]) < 62) & (X[:, 2] > -137), fr, 0)    # flat wall that the BMS is bonded to
    M = m["cells"] * sh(*cells) + m["bms"] * fr / fr.sum() + sum(m[n] * sh(n) for n in ("floor", "frame", "window", "adhesive")) + m["holders"] * sh("holder_in", "holder_out") + m["posts"] * sh("post0", "post1", "liner0", "liner1")
    com = (M[:, None] * X).sum(0) / M.sum()
    print(f"\nBattery pack: {len(X)} nodes, {M.sum():.2f} kg at {com.round(0).astype(int).tolist()}; cells bonded into both holders; needs 1.5", flush=True)
    for e in np.eye(3):                                             # 1 g each; 1000 rad/s2 each
        S_.F.append(-M[:, None] * e * G)
    for e in np.eye(3):
        S_.F.append(-M[:, None] * np.cross(e, X - com))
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
    return S_, M, pads, th, lg, cells


def traction(s, normal):
    """Normal stress and norm of in-plane shear, for a unit normal per element."""
    x, y, z = normal.T[:, :, None]
    tx, ty, tz = (x*s[0] + y*s[3] + z*s[5],
                  x*s[3] + y*s[1] + z*s[4],
                  x*s[5] + y*s[4] + z*s[2])
    n = x*tx + y*ty + z*tz
    return n, np.sqrt(np.maximum(0., tx**2 + ty**2 + tz**2 - n**2))


def resin_peaks(S_, W):
    """Screen the resin on both legs.
    Preserve simultaneous normal and shear stresses across all Gauss points."""
    T, C = S_.el["adhesive"], S_.C[S_.names.index("adhesive")]
    if not len(T):
        raise ValueError("no adhesive elements")
    peaks = np.zeros(4)
    for t in np.array_split(T, max(1, len(T)*W.shape[1]//300000)):
        u = (S_.U[t] @ W).reshape(len(t), 30, -1)
        n = np.tile([0., 1., 0.], (len(t), 1))
        # Use both planes where a tetrahedron spans the elbow.
        x = S_.X[t[:, :4]]
        end = x[:, :, 1].max(1) > B.YO + B.T_FLOOR + B.T_BOND + 1.e-6
        angle = math.radians(B.PACK_ANGLE)
        side = np.column_stack((np.sign(x[:, :, 0].mean(1))*math.cos(angle),
                                np.zeros(len(x)), np.full(len(x), math.sin(angle))))
        n[end] = side[end]
        elbow = end & (x[:, :, 1].min(1) < B.YO + B.T_FLOOR + B.T_BOND - 1.e-6)
        for q in D.GAUSS:
            s = (C @ D.strain(S_.X, t, q)[0] @ u).transpose(1, 0, 2)
            normal, shear = traction(s, n)
            if elbow.any():
                other = traction(s[:, elbow], np.tile([0., 1., 0.], (elbow.sum(), 1)))
                normal, shear = (np.vstack(v) for v in zip((normal, shear), other))
            mixed = np.hypot(np.maximum(0., normal), shear)
            peaks = np.maximum(peaks, [normal.max(), -normal.min(), shear.max(), mixed.max()])
    return peaks


def lug_support(F, M, installed):
    """N and N mm at the plate face. Annular contact and fixed preload.
    Include eccentric pressure and torsion together, without credit for added
    compression. See BATTERY.md for the friction field and sign convention."""
    r, R = kernel.CLEAR[4]/2, kernel.WASHER[4][1]/2
    area, j = math.pi*(R*R-r*r), (R*R+r*r)/2
    tip = np.hypot(M[0], M[2]) / (j/(2*R))
    pull = np.maximum(0., -F[1])
    # Smallest clamp permitting no opening or sliding. Scale clamp to
    # scale all external forces and moments by the same safety factor.
    def sticks(pre):
        P = np.maximum(pre - pull, 1.e-10)
        ex, ez = M[2]/P, -M[0]/P
        eccentricity = np.hypot(ex, ez)
        torsion = abs(M[1]) + abs(ez*F[0] - ex*F[2])
        required = np.hypot(F[0], F[2]) + torsion*(R+eccentricity)/np.maximum(j-eccentricity**2, 1.e-10)
        return (pre >= pull + tip) & (required <= C_MU*P)
    lo, hi = np.zeros_like(pull), np.full_like(pull, 1.e6)
    if not sticks(hi).all():
        raise ValueError("unbounded lug loads")
    for _ in range(40):
        trial = (lo+hi)/2
        ok = sticks(trial)
        lo, hi = np.where(ok, lo, trial), np.where(ok, trial, hi)
    return hi, pull + tip, (installed + abs(F[1]) + tip) / area


def battery(h=7.0):
    S_, M, pads, th, lg, cells = pack_model(h)
    X, y0 = S_.X, B.YO
    W = np.zeros((len(S_.F), 6))
    for i in range(6):
        W[i // 2, i] = 45.0 * (-1) ** i
    W = S_.rest(W, pads)
    f = [tone(S_, W[:, 2 * k:2 * k + 2], M, k) for k in range(3)]
    print(f"   its own frequency along x, y, z: {f[0]:.0f}, {f[1]:.0f}, {f[2]:.0f} Hz (calc_landing.py works with {', '.join(f'{q:.0f}' for q in L.F_PACK)})")
    row("frequency", "calc_landing.py against this, softest axis", L.OFF, L.OFF / max(max(a / b, b / a) for a, b in zip(f, L.F_PACK)) * L.OFF, "x", 1.0)
    C = felt("pack L", f)
    W = np.zeros((len(S_.F), len(C)))
    for i, (v, _, _) in enumerate(C):
        W[:3, i], W[3:6, i] = v[:3], v[3:] / 1e3
    W = S_.rest(W, pads)
    lab = lambda i: C[i][2]
    print(f"   {len(C)} loads; the hardest: {lab(int(np.argmax([np.linalg.norm(v[:3]) for v, _, _ in C])))}")
    c = X[S_.T[:, :4]].mean(1)
    d = np.min([np.hypot(c[:, 0] - x, c[:, 2] - z) for x, z in th + lg], axis=0)
    for n in S_.names:
        if n in cells:
            continue
        s, w = S_.stress(n, W)
        T, p = S_.el[n], c[S_.own == S_.names.index(n)]
        ok = d[S_.own == S_.names.index(n)] > 6.0 if n in ("floor", "frame") else p[:, 1] > y0 + 2.0 if n[:4] in ("post", "line") else np.ones(len(p), bool)      # discs under the screws' heads; foot of the post: below
        q = np.where(ok, s, 0)
        if os.environ.get("SPOTS"):                                 # the ten worst places, 12 mm apart
            far = []
            for e in np.argsort(-q)[:4000]:
                if len(far) < 10 and all(np.linalg.norm(p[e] - p[o]) > 12 for o in far):
                    far.append(e)
            print("      " + "; ".join(f"{q[e]:.0f} at {p[e].round(0).astype(int).tolist()} {lab(w[e])}" for e in far))
        e = q.argmax()
        row(n, f"stress at {p[e].round(0).astype(int).tolist()}, {lab(w[e])}", q[e], MAT[S_.mat[S_.names.index(n)]][2], need=1.5)
        if n == "adhesive":
            nt, nc, ts, mixed = resin_peaks(S_, W)
            label = "resin bed and end laps"
            row(n, f"{label} simultaneous tension + shear (peaks separately {nt:.1f}, {ts:.1f})", mixed,
                RESIN_TRACTION, need=1.5)
            row(n, f"{label} compression", nc, RESIN_TRACTION, need=1.5)
    t = np.unique(S_.el["window"][:, :4])
    dy = S_.U[t, 1] @ W
    r, th_ = np.hypot(X[t, 0], X[t, 2]), np.degrees(np.arctan2(X[t, 2], X[t, 0]))
    off = abs((th_[:, None] - np.array([a for _, a, _ in C]) + 180) % 360 - 180)                # angle between the place and the point of the wheel that hits the ground
    room = np.array([interp2(ROOM, q, o) for q, o in zip(r, off)]) - dy
    n, i = np.unravel_index(room.argmin(), room.shape)
    row("window", f"against the straps of the wheel's disc: moves out by {dy[n, i]:.2f} mm at r {r[n]:.0f}, {off[n, i]:.0f} deg from the point that hits, {lab(i)} (at most {dy.max():.2f}); mm that stay free", .5, room[n, i], "mm", 1.0)
    print(f"   M4 direct clamp qualification required. Target {B.PACK_PRE_TARGET:.0f} N. "
          f"Trial {B.PACK_M4['T']:.2f} N m would need a measured nut factor "
          f"{B.PACK_M4['T']*1000/(4*B.PACK_PRE_TARGET):.3f} at target.")
    for q, x in [("post", x) for x in th] + [("lug", x) for x in lg]:
        F = S_.reaction(lambda a, b, c_: np.hypot(a - x[0], c_ - x[1]) < 7, W)
        a, p = np.hypot(F[0], F[2]), -F[1]
        if q == "post":                                             # M6 in the plate, tightened to 60 %: the foot must not lift at its edge
            mo = S_.moment(S_.el[f"post{th.index(x)}"], lambda a, b, c_: np.hypot(a - x[0], c_ - x[1]) < 7, (x[0], y0, x[1]), W)
            mo = np.hypot(mo[0], mo[2]) / 1e3
            i = (mo + np.clip(p, 0, None) * R_FOOT / 1e3).argmax()
            row(q, f"foot must not open at its edge: {mo[i]:.1f} N m with {p[i]:.0f} N of pull, {a[i]:.0f} N across; {lab(i)}", mo[i] + max(p[i], 0) * R_FOOT / 1e3, PRE_POST * R_FOOT / 1e3, "N m", 1.15)
            row(q, f"M6 of 7075 in the plate, preload and pull ({p.max():.0f} N)", (PRE_POST + max(p.max(), 0)) / 20.1, MAT["al7075"][2], need=1.5)
            row(q, "its thread (7075, 4 mm bear) in the steel insert", PRE_POST + max(p.max(), 0), .5 * math.pi * 6 * 4.0 * .75 * 503 * .577, "N", 1.5)
            row(q, "flange of the insert, 11 on a bore of 8, on the plate (7075-T651)", PRE_POST + max(p.max(), 0), math.pi / 4 * (11 ** 2 - 8 ** 2) * D.C.SY["plate7075"], "N", 1.5)
            row(q, "the plate under that flange, 2.6 mm, shear", PRE_POST + max(p.max(), 0), math.pi * 8 * 2.6 * D.C.SY["plate7075"] * .577, "N", 1.5)
        else:
            # M4. A single reaction resolved at the plate face. The washer
            # carries preload and the flange reacts the entire tipping moment.
            bolt = B.PACK_M4
            pre = B.PACK_PRE_MAX
            nominal = B.PACK_PRE_TARGET
            if ((bolt["grade"], bolt["end"], bolt["washer"]) != ("10.9", "tap", True)
                    or not 0 < B.PACK_PRE_MIN <= nominal <= pre or bolt["T"] <= 0.):
                raise ValueError("update the battery bolt check for this joint")
            moment = S_.moment(S_.el["floor"], lambda a, b, c_: np.hypot(a-x[0], c_-x[1]) < 7, (x[0], y0, x[1]), W)
            slip, opening, pressure = lug_support(F, moment, pre)
            i = slip.argmax()
            row(q, f"friction incl. torsion at {x[0]:.1f} mm, {a[i]:.0f} N across, {p[i]:.0f} N pull, {lab(i)}",
                slip[i], B.PACK_PRE_MIN, "N", 1.15)
            row(q, "flange edge must stay seated", opening.max(), B.PACK_PRE_MIN, "N", 1.15)
            row(q, "7075 contact at full preload with tipping", pressure.max(), D.C.SY["plate7075"], need=1.5)
            le = min(B.YO - B.YP + B.PACK_LAND, bolt["L"] - B.H_LUG) - 2*kernel.PITCH[4]
            sy, d = D.C.SY["plate7075"], kernel.TAPDRILL[4]
            row(q, "M4 thread in plate, maximum preload plus pull", pre + max(p.max(), 0), .5 * math.pi * d * le * sy / math.sqrt(3), "N", 1.5)
            row(q, "M4 bearing on tapped wall", a.max(), d * le * sy, "N", 1.5)
            row(q, "M4 shank, preload plus pull and shear", D.bolt_vm(pre, p, a, 1.).max(), 900., need=1.5)
    # Avoid allocating the whole nodes x components x landings array.
    motion = max(np.linalg.norm(block @ W, axis=1).max() for block in np.array_split(S_.U, 48))
    glue, worst = math.pi * B.CELL["d"] * 3.0, max(np.linalg.norm(v[:3]) for v, _, _ in C) * G * B.CELL["m"]
    row("cell", f"glue ring 3 mm high in one holder, the whole weight of a cell on it: {worst:.0f} N", worst / glue, 5.0, need=1.5, note=" (2K epoxy or acrylic on nickel plated steel and PC-ABS, at least 5 in shear)")
    print(f"   everything at most {motion:.2f} mm")
    return S_, W


# Required certified minima in MPa on the finished parts, see BATTERY.md.
RESIN_TRACTION = 20.
R_FOOT, PRE_POST, C_MU = 4.5, 4000.0, .15                           # mm, core of a disc of 12 with the M6 in it; N; friction


# ------------------------------------------------------------------------------------------------ everything above 50 g that hangs on screws, tape or glue
NONE = "none stated"
# name: parts that hang there; the screws that hold them; lowest frequency looked at (Hz; nobody knows it, so the worst from there up to rigid); damping; the vendor's own shock rating
HUNG = {
    "drive L": (r"drive_L", r"(ring_screw|act)_L.*", 100, L.BOLTED, "RS04: " + NONE),
    "drive R": (r"drive_R", r"(ring_screw|act)_R.*", 100, L.BOLTED, "RS04: " + NONE),
    "arm F with its drive": (r"arm_act_F|arm_ring_F|@armF|@tipF", r"arm_act_screw_F.*", 50, L.BOLTED, "RS04: " + NONE),
    "arm R with its drive": (r"arm_act_R|arm_ring_R|@armR|@tipR", r"arm_act_screw_R.*", 50, L.BOLTED, "RS04: " + NONE),
    "LiDAR": (r"lidar|lidar_plug|lidar_cable", r"lidar_screw.*", 80, L.BOLTED, "Livox Mid-360: " + NONE + "; manual: do not drop"),
    "head of the mast": (r"lidar.*|mast_cap", r"rod_screw.*", 60, L.BOLTED, ""),
    "guide of the mast": (r"guide_block|servo|servo_clip|pinion|rod_pad.*|pad_spring.*|bushing.*", r"guide_screw.*", 80, L.BOLTED, "servo: " + NONE),
    "computer in its tray": (r"comp_tray|comp_cover|fan_screw.*|carrier|j401|orin_nx|heat_block|router|comp_fan|can_if.*|reg5.*|amp.*|coil_drv.*|plugs.*|cam_[FR]|ant_.*|usb.*|eth_lead|dc_lead|patch|can_lead.*", r"comp_(screw|bolt).*", 60, L.BOLTED,
                             "Orin NX: no figure found (data sheet DS-10712-001 not reachable); RUT241: tested after IEC 60068-2-27, level not published"),
    "computer board": (r"j401|orin_nx|plugs", r"j401_screw.*", 60, L.BOLTED, "as above"),
    "carrier with router": (r"carrier|router|can_if.*|reg5.*|amp.*|coil_drv.*|plugs_top|ant_.*", r"carrier_screw.*", 60, L.BOLTED, "as above"),
    "contactor": (r"contactor|contactor_studs", r"contactor_screw.*", 80, L.BOLTED, ""),
    "tray with the contactor": (r"tray_main_L|contactor.*|guard_L|.*fuse.*(?<!pack)_L", r"guard_screw_L.*", 60, L.BOLTED, ""),
    "tray R": (r"tray_main_R|guard_R", r"guard_screw_R.*", 60, L.BOLTED, ""),
    "belt panel F": (r"belt_panel_F|panel_bush\d_F|camera_F|cam_plug_F|speaker_F|power_button.*|light_.*_F.*", r"panel_screw_F.*", 50, L.BOLTED, "camera, speaker: " + NONE),
    "belt panel R": (r"belt_panel_R|panel_bush\d_R|camera_R|cam_plug_R|speaker_R|charge_socket|light_.*_R.*", r"panel_screw_R.*", 50, L.BOLTED, "camera, speaker: " + NONE),
    "camera F": (r"camera_F|cam_plug_F", r"camera_screw_F.*", 80, L.BOLTED, "RealSense D435i: none in the data sheet of March 2026"),
    "camera R": (r"camera_R|cam_plug_R", r"camera_screw_R.*", 80, L.BOLTED, "as above"),
    "face of drawer F": (r"drawer_face_F", r"face_screw_F.*", 80, L.BOLTED, ""),
    "face of drawer R": (r"drawer_face_R", r"face_screw_R.*", 80, L.BOLTED, ""),
    # Load the printed rim directly on its M3 fasteners. The carbon
    # strip and light line ride on it. The aluminium arch is now frame.
    "printed rim L": (r"plate_rim_L\d|rim_strip_L|led_l\w+_L", r"rim_screw_L\d+", 80, L.BOLTED, "its light line"),
    "printed rim R": (r"plate_rim_R\d|rim_strip_R|led_l\w+_R", r"rim_screw_R\d+", 80, L.BOLTED, "its light line"),
    "front bay with what is in it": (r"bay_F|console_lid|out_.*|estop.*|harness_bay|servo_if.*", r"bay_screw_F.*", 50, L.BOLTED, "emergency stop, sockets: " + NONE),
    "rear bay with its cargo": (r"bay_R|bay_lid|CARGO", r"bay_screw_R.*", 50, L.BOLTED, ""),
    "lid of the console": (r"console_lid|out_.*|estop.*", r"console_screw.*", 60, L.BOLTED, ""),
    "battery plug L": (r"sbs_body_L|sbs_pack_L|cradle_L", r"cradle_screw_L.*", 50, L.BOLTED, ""),
    "battery plug R": (r"sbs_body_R|sbs_pack_R|cradle_R", r"cradle_screw_R.*", 50, L.BOLTED, ""),
    "resistor for charging the capacitors": (r"precharge|tail_res.*", r"precharge_screw.*", 80, L.BOLTED, ""),
    "resistor for braking": (r"brake_res", r"brake_res_screw.*", 80, L.BOLTED, ""),
}
FRAME = r"plate_[LR]|deck|belly_pan|mast_box|drive_ring|ring_shim|lug_pad.*"               # calc_drop.py, calc_landing.py
PACK = r"cells_.*|cell_ends_.*|bms_.*|holder_.*|strips_.*|pack_(?!m4|top).*"               # battery()
WHEEL = r"snout_.*"                                                 # calc_wheel.py, calc_room.py
CLAMP = {"rod": "rods and rack: mast()", "drawer_[FR]|latch.*": "drawer()"}
HEAD_D = {2.5: 4.5, 3: 5.5, 4: 7.0, 5: 8.5}
AS = {2.5: 3.39, 3: 5.03, 4: 8.78, 5: 14.2}
INS = {3: (4.0, 6.4, 500.0), 4: (5.6, 7.9, 900.0)}                  # heat-set insert: diameter, length, N of pull in PA12 or PC-ABS that it bears for sure (tables of the makers: 1.0 and 1.8 kN when it comes out)


def strong(p):
    """Yield (MPa) of what a part is made of"""
    r = p.rho or ""
    if re.fullmatch(r"plate_[LR]|deck|belly_pan", p.name):
        return D.C.SY[D.metal(p.name)]
    if re.fullmatch(r"drawer_[FR]|mast_box", p.name):
        return 193.0
    return {"al": 276.0, "al7075": 503.0, "pa12": 42.0, "petg": 45.0, "asa": 40.0, "pc": 30.0, "steel": 235.0, "ss": 200.0, "tpu": 25.0}.get(r, 140.0 if not r else 30.0)        # bought parts: cast aluminium


def screw_can(j, P):
    """(N of pull, N across) that this screw, its thread and the walls under it bear at yield; no friction counted"""
    d, i, a, b = j.d, j.info, P[j.members[0]], P[j.members[-1]]
    hd, t, e = 2 * d if j.washer else HEAD_D.get(d, 1.7 * d), min(i["grip"], 2 * d), i["engagement"]
    pull = [AS[d] * 640, .577 * strong(a) * math.pi * hd * min(i["grip"], 2 * d)]
    side = [AS[d] * 640 * .577, 1.5 * strong(a) * d * t]
    if j.name.startswith("rim_screw_"):
        # The thin steel nut is pressed into PA12. Check the plastic left
        # under it and the metal floor separately from the nut thread.
        metal = B.T_ARCH if j.head == "BHCS" else B.YO - B.YP - B.T_WEB - .1
        web = i["grip"] - metal - (0. if j.head == "BHCS" else .1)  # clearance at plate seat
        nylon = strong(P[j.members[1]])
        pull.extend((.5 * .75 * math.pi * d * e * .577 * strong(b),
                     math.pi * hd * metal * .577 * strong(a),
                     math.pi * 5.5 * web * .577 * nylon))
        side.extend((1.5 * strong(a) * d * metal, 1.5 * nylon * d * web))
    elif j.end == "tap":
        pull.append(.5 * .75 * math.pi * d * e * .577 * strong(b))
        side.append(1.5 * strong(b) * d * min(e, 2 * d))
    elif j.end == "insert":
        D_, l, F = INS[int(d)]
        pull.append(F)
        side.append(1.5 * strong(b) * D_ * min(l, 2 * D_) / 2)      # half: the insert tips
    else:                                                           # pressed nut in sheet: PEM, 1 mm steel sheet and up
        pull.append({3: 1000.0, 4: 1500.0}[int(d)])
        side.append(1.5 * strong(b) * d * 1.5)
    return min(pull), min(side)


def lump_of(p, c):
    """The piece of the frame that carries a part (as calc_drop.inertia)"""
    if p.body.startswith(("arm", "tip")) or p.name.startswith(("arm_act", "arm_ring")):
        return "plate_R" if (p.body[-1] if p.body.startswith(("arm", "tip")) else p.name[8 if p.name[4] == "a" else 9]) == "F" else "plate_L"
    return "plate_R" if c.y < -40 else "plate_L" if c.y > 40 else D.hung(p, c)


@functools.cache
def robot():
    import assemble
    P, J, _ = assemble.build(verbose=False)
    P = {p.name: p for p in P}
    return P, J, {n: mass_props(p) for n, p in P.items()}


def table():
    """Every group of HUNG as a rigid body on its screws; every part above 50 g must be in one of them or in one of the other calculations."""
    (P, J, mp), seen = robot(), {}
    mast(P, mp)
    carriers = {}
    print("\nHung parts: mass, screws; hardest landing; the weakest screw with its wall and thread, no friction counted; needs 1.15")
    for name, (parts, screws, f0, zeta, shock) in HUNG.items():
        is_ = lambda n: re.fullmatch(parts, n) or f"@{P[n].body}" in parts.split("|")
        on, by = [n for n in P if is_(n) and P[n].kind != "fastener"], [j for j in J if re.fullmatch(screws, j.name)]
        if name.startswith("belt panel "):
            on.extend(n for n in belt.extras(P, name[-1]) if n not in on)
        assert on and by, (name, on, len(by))
        seen |= {n: name for n in on}
        own = combine([mp[n] for n in on])
        q = combine([own, D.point(B.CARGO["bay"], (-100.0, 0, 90.0))]) if "CARGO" in parts else own
        m, c = q["mass"], np.array(q["com_mm"])
        k = max(on, key=lambda n: mp[n]["mass"])
        V = at_worst(lump_of(P[k], P[k].shape.Center()), q, f0, zeta, "CARGO" in parts, own if "CARGO" in parts else None)
        r, n = np.array([j.seat for j in by]) - c, np.array([unit(j.n).toTuple() for j in by])
        K, X = [np.outer(a, a) + .4 * (np.eye(3) - np.outer(a, a)) for a in n], [L.skew(p) for p in r]      # stiff along the screw, softer across
        S_ = sum(np.block([[k_, k_ @ x], [x.T @ k_, x.T @ k_ @ x]]) for k_, x in zip(K, X)) + np.diag([0.0] * 3 + [1e-3] * 3)
        A = np.linalg.solve(S_, np.eye(6))[:, :3]                   # motion under 1 N in each direction at the centre
        F = np.stack([k_ @ (A[:3] + x @ A[3:]) for k_, x in zip(K, X)])        # screws x 3 x 3
        f = m * G * np.einsum("sij,vj->svi", F, V)
        ax = np.einsum("svi,si->sv", f, n)
        pull, side = np.clip(-ax, 0, None), np.linalg.norm(f - ax[..., None] * n[:, None], axis=2)
        can = np.array([screw_can(j, P) for j in by])
        use = pull / can[:, :1] + side / can[:, 1:]
        if name in ("arm F with its drive", "arm R with its drive"):
            carriers[name[4]] = belt.carrier(c, r, n, can, use)
        if name.startswith("belt panel "):
            # The panel loads now split between three inserts and the bonded,
            # stationary motor case. Report the unassisted counterfactual too.
            print(f"   {name} without a cured joint: SF {1/use.max():.2f}. Do not load until cured and tested per BELT.md")
            own_forces = m * G * V
            pull, side, use, condition, combined, adhesive = belt.cases(name[-1], c, r, n, can, own_forces, carriers[name[-1]])
            row(name, "PU normal and shear on rigid seat", adhesive, 1., "fraction")
            row(name, "motor screws with arm and seat", combined, 1., "fraction")
            print(f"   critical seat stiffness case (insert N/mm, PU MPa, bond gap mm) {condition}. Also run calc_belt.py")
        i, v = np.unravel_index(use.argmax(), use.shape)
        ROWS.append((name, "its screws", 1 / use[i, v], 1.15))
        if "CARGO" in parts:
            wall = abs(V[:, 0]).max() + 1, 2 * (B.YW - B.T_BAY)
        BAD.extend([name] * int(use[i, v] > 1 / 1.15))
        print(f"   {name:36s}{m:6.3f} kg, {len(by):2d} x M{by[i].d:g} {by[i].end:6s} {np.hypot(V[v][0], V[v][2]):4.0f} g and {abs(V[v][1]):3.0f} g sideways: {pull[i, v]:5.0f} N of {can[i][0]:.0f} pull, {side[i, v]:5.0f} N of {can[i][1]:.0f} across ({by[i].name})   "
              f"SF {1 / use[i, v]:.2f}{'' if use[i, v] < 1 / 1.15 else '   LOW'}{'   | ' + shock if shock else ''}", flush=True)
    p = wall[0] * G * B.CARGO["bay"] / wall[1] / 198                # cargo lies on the whole wall
    row("rear bay", f"its wall, {B.T_BAY:g} mm, bends between the side walls under {B.CARGO['bay']:g} kg at {wall[0]:.0f} g", .5 * p * wall[1] ** 2 / B.T_BAY ** 2, 45.0)
    print("\nParts above 50 g and where they are proven")
    for n in sorted((n for n in P if P[n].body in ("base", "mast") and mp[n]["mass"] > .05), key=lambda n: -mp[n]["mass"]):
        w = seen.get(n) or ("the frame: calc_drop.py, calc_landing.py" if re.fullmatch(FRAME, n) else "battery" if re.fullmatch(PACK, n) else "calc_wheel.py, calc_room.py" if re.fullmatch(WHEEL, n) else None) or next((v for k, v in CLAMP.items() if re.match(k, n)), None)
        BAD.extend([n] * (w is None))
        print(f"   {n:16s}{mp[n]['mass'] * 1e3:6.0f} g   {w or 'NOWHERE   LOW'}")
    print("   Wheels: calc_wheel.py. Each fastener is part of what it holds.")


if __name__ == "__main__":
    todo = [q for q in sys.argv[1:] if not q[0].isdigit()] or ["battery", "drawer", "table"]
    size = [float(q) for q in sys.argv[1:] if q[0].isdigit()]
    sf, name = {}, lambda q: (q[0], re.split(r"[:,(\[]| at |\d", q[1])[0].strip())
    for r in (L.JUDGED, *L.OTHERS):
        L.rebound(r)
        NOW[0], low = r, list(BAD)
        with contextlib.nullcontext() if r == L.JUDGED else contextlib.redirect_stdout(io.StringIO()):
            for q in todo:
                globals()[q](*(size if q != "table" else ()))
        for q in ROWS:
            k = sf.setdefault(name(q), {}) | {"need": q[3]}
            sf[name(q)] = k | {r: min(k.get(r, 1e9), q[2])}
        ROWS.clear()
        BAD[:] = BAD if r == L.JUDGED else low
        if r == L.JUDGED:
            print("\n" + ("MODULES HOLD" if not BAD else f"{len(BAD)} BELOW: " + ", ".join(BAD)), flush=True)
    print(f"\nLowest factor by what the tread gives back of a blow's energy: judged is {100 * L.JUDGED:.0f} %\n{'':74s}needs" + "".join(f"{f'{100 * r:.0f} %':>8s}" for r in (L.JUDGED, *L.OTHERS)))
    for (part, what), k in sf.items():
        v = [k[r] for r in (L.JUDGED, *L.OTHERS)]
        print(f"   {part[:36]:37s}{what[:34]:35s}{k['need']:4.2f}" + "".join(f"{min(q, 999):8.2f}" for q in v) + ("   LOW" if v[0] < k["need"] else "   LOW ONLY WITHOUT LOSS" if v[1] < k["need"] else "   LOW ONLY AT 64 %" if v[2] < k["need"] else ""))
    sys.exit(1 if BAD else 0)
