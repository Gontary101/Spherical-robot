"""
Printed rim of the side plates: five segments of PA12 a side, a carbon strip through their lips, clamped under the plate's end and on the arch.
    python3 mk3/cad/calc_ring.py            # some minutes; exits non-zero if something is below its minimum. What a landing does to the ring: calc_room.py, which takes Ring from here
It holds nothing. In a hard tilted drop the edge of the wheel comes in by up to 8 mm, whatever stands there; a stiff rim takes 0.9 kN from it and hands that to the frame. This one gives way:
its web, 1.5 mm thick, bends from the clamp at r 238 and not at the wheel's edge. So a hand can pull it against the wheel too. That is allowed: it meets rubber, its edges are round, it springs back.
Data: HP 3D High Reusability PA 12 (data sheet): 1700 MPa, 48 MPa, breaks at 20 % (along the layers) and 15 % (across them); bent to 5 % at 65 and 70 MPa.
Stratasys SAF PA12 (data sheet 0724a), sintered as well: at -50 C 130 % of the modulus, 58 % (along) and 64 % (across) of the elongation at break of room temperature.
De Biasi and others, J. Mater. Res. Technol. 43 (2026) 2220, table 6, MJF PA12 at R = 0.1, 5 Hz: amplitude 22.33 MPa N^-0.0416. At 100 loads this is a line extended beyond their tests, not a
measurement: 41 MPa. Bench test for it: PRINTING.md, "Rim of the side plates".
"""
import math
import sys
import tempfile
import weakref

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sl
from scipy.optimize import minimize
from scipy.spatial import cKDTree

import iface as I
from base import *
from body import R_PLATE

G = 9.81
E_PA, E_COLD, E_CFK, NU = 1700.0, 2400.0, 130e3, .35               # MPa; at -10 C: more than the 130 % at -50 C
E_HOT = 900.0                                                       # at 54 C (40 C outside, light line on): estimate, PA12 softens around 50 C
RHO_PA, RHO_CFK = 1.01e-9, 1.6e-9                                   # t/mm3
ALLOW, RUB = 2.5, 1.0                                               # %, half of what the bars of the data sheet are bent to; friction of rubber on the ring (assumed, high)
R_ROOT, GAP = 238.0, 0.1                            # the clamp ends; the plate ends; air between web and plate in between
Y_PLATE, Y_ARCH, A_PLATE = 61.6, 65.0, 20.0                         # |y| of the metal over the flange: end of the plate; between A_PLATE and its mirror image (deg) the arch
R_LIP, Y_LIP, T_WEB, TREAD_IN = 287.0, 65.0, 1.5, 68.0               # TREAD_IN: |y| of the tread's edge above r 289; the wheel's face opposite the lip, under that edge, lies deeper: beside()
FIT = 0.5                                                           # mm that the ring stands further out than drawn: print, plate, clamp (assumed)
PULL, SPEED = 50.0, 1.0                                             # N by a hand at the lip; m/s of the wheel's edge
LAW = (0, .5, 1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 14), (0, 14, 30, 47, 106, 231, 375, 725, 1129, 1566, 2507, 3536, 4610, 5774)          # mm, N: tread on flat ground, axle level (calc_wheel.flat_law())
SOFT = 1 / 19741 + 1 / 35000                                        # mm/N of rim and hub there (calc_wheel.stretch(), K_HUB)
ROWS = []


def principal_extensions(F):
    """Signed engineering strains along principal stretches, invariant to superposed rotation."""
    F = np.asarray(F, float)
    if F.shape[-2:] != (3, 3) or not np.isfinite(F).all() or np.any(np.linalg.det(F) <= 0):
        raise ValueError("invalid or inverted deformation gradient")
    return np.linalg.svd(F, compute_uv=False) - 1


def constrained_step(solve, residual, pattern, remaining):
    """Newton step for g(u) = k f and f.T u = target, with symmetric tangent K.

    Eliminate the scalar load multiplier by solving K on two right-hand sides.
    The sign convention is residual = k f - g and remaining = target - f.T u.
    """
    a, b = solve(np.column_stack((residual, pattern))).T
    compliance = float(pattern @ b)
    if not math.isfinite(compliance) or compliance <= 0:
        raise RuntimeError("load pattern has no positive tangent compliance")
    dk = (remaining - float(pattern @ a)) / compliance
    return a + dk * b, dk


def solver(K):
    """K: upper half"""
    try:
        from pypardiso import PyPardisoSolver
    except ImportError:
        return sl.splu((K + sp.triu(K, 1).T).tocsc()).solve
    p = PyPardisoSolver(mtype=2)
    def solve(b):
        return p.solve(K, np.asfortranarray(b))

    # PyPardiso holds native MKL memory outside Python. A persistent ring
    # reuses one factorization, whereas large() drops one per Newton update.
    weakref.finalize(solve, p.free_memory, everything=True)
    p.factorize(K)
    return solve


def lcp(M, q):
    """x >= 0, q + M x >= 0, one of both zero."""
    act = np.zeros(len(q), bool)
    for _ in range(2000):
        x = np.zeros(len(q))
        if act.any():
            x[act] = np.linalg.solve(M[np.ix_(act, act)], -q[act])
        g = q + M @ x
        if x.min() < -1e-7:
            act[x.argmin()] = False
        elif (~act & (g < -1e-5)).any():
            act[np.where(act, 9, g).argmin()] = True
        else:
            return x
    raise RuntimeError("no end")


class Ring:
    """One side (the left one) as solid elements. shapes: name -> solid, "strip" in the name of the carbon. screws: their (x, z); held there by the nuts, elsewhere the metal over it
    can only press. Without screws: held everywhere up to R_ROOT, the stiffest it can be."""

    def __init__(self, shapes, E=E_PA, h=4.0, screws=(), fine=()):
        import calc_drop as D
        self.D = D
        with tempfile.TemporaryDirectory(prefix="ring_") as tmp:
            X, T, own = D.mesh(shapes, tmp, h, fine)
        self.X, self.T = X, T[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
        self.cfk = np.isin(own, [k for k, n in enumerate(shapes) if "strip" in n])
        self.r, self.a = np.hypot(X[:, 0], X[:, 2]), np.arctan2(X[:, 2], X[:, 0])
        self.mod = np.where(self.cfk, E_CFK, E)
        f = np.sort(np.concatenate([self.T[:, list(q)] for q in ((0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3))]), 1)
        f, n = np.unique(f, axis=0, return_counts=True)
        f = f[n == 1]
        n, y = np.cross(X[f[:, 1]] - X[f[:, 0]], X[f[:, 2]] - X[f[:, 0]]) / 2, X[f, 1].mean(1)
        f = f[(abs(n[:, 1]) > .95 * np.linalg.norm(n, axis=1)) & (y > 61.0)]
        self.tri, self.outer, fix = f, np.unique(f), self.r <= R_ROOT + .02
        self.loose = len(screws) > 0
        if self.loose:
            fix[:] = False
            m = f[(cKDTree(np.asarray(screws)).query(X[f].mean(1)[:, [0, 2]])[0] < 3.2) & (self.r[f].max(1) < R_PLATE)]
            fix[m] = True
        k = (3 * np.flatnonzero(~fix)[:, None] + np.arange(3)).ravel()
        self.free, self.dof = k, np.full(3 * len(X), -1)
        self.dof[k] = np.arange(len(k))
        c = np.zeros((6, 6))
        c[:3, :3] = (NU + (1 - 2 * NU) * np.eye(3)) / (1 + NU) / (1 - 2 * NU)
        c[3:, 3:] = np.eye(3) / 2 / (1 + NU)
        self.sound = ~self.cfk & ~np.isin(self.T, self.T[self.cfk]).any(1) & ~((self.dof[3 * self.T] < 0).any(1) & self.loose)
        self.c, K = c, sp.csr_matrix((len(k),) * 2)
        for q in self.parts():
            K = K + self.sum(sum(np.einsum("eki,kl,elj,e->eij", H, c, H, J / 24 * self.mod[q], optimize=True) for H, J in (D.strain(X, self.T[q], L) for L in D.GAUSS)), q)
        self.solve = solver(K)

    def parts(self, n=30000):
        return np.array_split(np.arange(len(self.T)), max(1, len(self.T) // n))

    def sum(self, k, q):
        d = self.dof[(3 * self.T[q][:, :, None] + np.arange(3)).reshape(len(q), 30)]
        i, j = np.repeat(d, 30, 1).ravel(), np.tile(d, (1, 30)).ravel()
        m = (i >= 0) & (j >= i)
        return sp.coo_matrix((k.ravel()[m], (i[m], j[m])), shape=(len(self.free),) * 2).tocsr()

    def at(self, r0, r1, ang, half):
        """Nodes of the outer faces between two radii, ang +- half (rad)."""
        n = self.outer
        return n[(self.r[n] >= r0) & (self.r[n] <= r1) & (abs((self.a[n] - ang + math.pi) % (2 * math.pi) - math.pi) <= half)]

    def motion(self, sets, F):
        """Motion of all nodes (nodes x 3 x columns of F) by the forces F, N inward (towards y = 0) on each set of nodes."""
        F = np.asarray(F, float).reshape(len(sets), -1)
        R = np.zeros((3 * len(self.X), F.shape[1]))
        for n, f in zip(sets, F):
            R[3 * n + 1] -= f / len(n)
        R[self.free] = self.solve(R[self.free]).reshape(len(self.free), -1)
        R[self.dof < 0] = 0
        return R.reshape(len(self.X), 3, -1)

    def flex(self, sets, retain=False):
        """Compliance of each set under a unit force on every set.

        Optional displacement columns cost 24 bytes per (node, set).
        Reuse them only for this linear ring and these exact nodal loads.
        Contact reactions still have to be solved separately for every case.
        """
        E = np.eye(len(sets))
        W = np.empty_like(E)
        self.basis = np.empty((len(sets), 3 * len(self.X))) if retain else None
        for i in range(0, len(sets), 24):
            u = self.motion(sets, E[:, i:i + 24])
            W[:, i:i + 24] = [-u[n, 1].mean(0) for n in sets]
            if retain:
                self.basis[i:i + 24] = u.reshape(-1, u.shape[-1]).T
        return W

    def responses(self, F):
        """Displacements after the active set has been determined."""
        if getattr(self, "basis", None) is None:
            return self.motion(self.sets + self.metal, F)
        # Few stations carry a nonzero force. Never truncate a small one.
        n = len(self.sets) + len(self.metal)
        w = sp.csr_matrix(np.asarray(F, float).reshape(n, -1).T)
        return (w @ self.basis).T.reshape(len(self.X), 3, -1)

    def places(self, st, retain=False):
        """The places (r0, r1, angle, half width) that exist, the height of their faces, S: their flexibility while all are pushed inward (some of the flange then lies on the metal, some not)."""
        self.sets, self.st, self.face = [], [], []
        for s in st:
            n = self.at(*s)
            if len(n) > 3:
                self.sets.append(n)
                self.st.append((self.r[n].min(), self.r[n].max(), s[2], s[3]))
                self.face.append(self.X[n, 1].max())
        self.metal, self.gap = [], []
        for a in np.arange(-44, 226, 3.0) if self.loose else ():
            for p, q in ((227, 231), (231, 235), (235, R_ROOT + .1), (R_ROOT + .1, 242), (242, R_PLATE)):
                n = self.at(p, q, math.radians(a), math.radians(1.5))
                if len(n) > 3:
                    self.metal.append(n)
                    self.gap.append(max(0.0, (Y_ARCH if A_PLATE < a < 180 - A_PLATE else Y_PLATE) - self.X[n, 1].max() - GAP * (self.r[n].mean() < R_ROOT) * (self.X[n, 1].max() < 62)))
        self.gap = np.array(self.gap)
        k, W = len(self.sets), self.flex(self.sets + self.metal, retain)
        self.W, on = W, self.press(np.ones(k), W) > 0
        i = k + np.flatnonzero(on)
        self.S = W[:k, :k] - W[:k, i] @ np.linalg.solve(W[np.ix_(i, i)], W[i, :k]) if len(i) else W[:k, :k]
        return self

    def press(self, N, W):
        """N of the metal on the flange under the forces N on the places."""
        k = len(N)
        return lcp(W[k:, k:], self.gap + W[k:, :k] @ N) if len(self.metal) else np.zeros(0)

    def bent(self, N):
        """Motion of all nodes under the forces N on the places."""
        return self.motion(self.sets + self.metal, np.r_[N, self.press(N, self.W)])[:, :, 0]

    def strain(self, U, *, finite=False):
        """Largest principal strain (%, pulled or pressed) in the PA12, and where: r, deg. Left out: elements that touch the strip, which is only taped in and slips a little at its ends, and those
        that touch a node held fixed, where a real nut gives way a little."""
        big, T = (0.0, np.zeros(3)), self.T[self.sound]
        for q in np.array_split(T, max(1, len(T) // 40000)):
            for L in self.D.GAUSS:
                H = self.D.strain(self.X, q, L)[0]
                if finite:
                    G = np.stack([H[:, i, i::3] for i in range(3)], 1)
                    F = np.eye(3) + np.einsum("eai,eja->eij", U[q], G)
                    v = abs(principal_extensions(F)).max(1)
                else:
                    e = np.einsum("eki,ei->ek", H, U[q].reshape(len(q), 30))
                    v = abs(np.linalg.eigvalsh(np.stack([e[:, 0], e[:, 3] / 2, e[:, 5] / 2, e[:, 3] / 2, e[:, 1], e[:, 4] / 2, e[:, 5] / 2, e[:, 4] / 2, e[:, 2]], 1).reshape(-1, 3, 3))).max(1)
                if v.max() > big[0]:
                    big = v.max(), self.X[q[v.argmax(), :4]].mean(0)
        x = big[1]
        return 100 * big[0], (round(math.hypot(x[0], x[2])), round(math.degrees(math.atan2(x[2], x[0]))))

    def modes(self, k=3):
        w, P = np.zeros(len(self.X)), self.X[self.T[:, :4]]
        m = np.where(self.cfk, RHO_CFK, RHO_PA) * abs(np.einsum("ei,ei->e", np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), P[:, 3] - P[:, 0])) / 6
        np.add.at(w, self.T[:, :4], (m / 32)[:, None])              # lumped: corners 1/32, middles 7/48 of the element
        np.add.at(w, self.T[:, 4:], (m * 7 / 48)[:, None])
        s = np.sqrt(np.repeat(w, 3)[self.free])
        op = sl.LinearOperator((len(s),) * 2, matvec=lambda x: s * self.solve((s * x.ravel())[:, None]).ravel())
        return np.sort(1 / np.sqrt(sl.eigsh(op, k=k, return_eigenvectors=False, tol=1e-4)) / 2 / math.pi), float(m.sum()) * 1e6

    def large(self, f, steps=4, *, target=None):
        """Geometrically nonlinear elastic equilibrium, optionally controlling f.T u in N mm."""
        u, n, ab = np.zeros(3 * len(self.X)), len(self.X), ((0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (2, 0))
        if steps < 1 or (target is not None and (not math.isfinite(target) or target <= 0)):
            raise ValueError("expected positive steps and prescribed displacement")
        load = 0.
        for s in np.linspace(0, 1, steps + 1)[1:]:
            if target is None:
                load = s
            for it in range(12):
                K, g = sp.csr_matrix((len(self.free),) * 2), np.zeros(3 * n)
                for q in self.parts():
                    k, h, uq = 0, 0, u.reshape(n, 3)[self.T[q]]
                    for L in self.D.GAUSS:
                        H, J = self.D.strain(self.X, self.T[q], L)
                        G = np.stack([H[:, 0, 0::3], H[:, 1, 1::3], H[:, 2, 2::3]], 1)             # slopes of the shape functions
                        F, w, N = np.eye(3) + np.einsum("eai,eja->eij", uq, G), J / 24, np.zeros((len(q), 6, 30))
                        if not np.isfinite(F).all() or np.any(np.linalg.det(F) <= 0):
                            raise RuntimeError("element inversion in large motion")
                        for m, (a, b) in enumerate(ab):
                            for i in range(3):
                                N[:, m, i::3] = F[:, i, a, None] * G[:, b] + (a != b) * F[:, i, b, None] * G[:, a]
                        E = (np.einsum("eki,ekj->eij", F, F) - np.eye(3)) / 2
                        S = np.einsum("kl,el->ek", self.c, np.stack([E[:, a, b] * (1 + (a != b)) for a, b in ab], 1)) * self.mod[q, None]
                        g_ = np.einsum("eai,eab,ebj,e->eij", G, S[:, [0, 3, 5, 3, 1, 4, 5, 4, 2]].reshape(-1, 3, 3), G, w, optimize=True)
                        k = k + np.einsum("eki,kl,elj,e->eij", N, self.c, N, w * self.mod[q], optimize=True)
                        for i in range(3):
                            k[:, i::3, i::3] += g_
                        h = h + np.einsum("eki,ek,e->ei", N, S, w)
                    K = K + self.sum(k, q)
                    np.add.at(g, (3 * self.T[q][:, :, None] + np.arange(3)).reshape(len(q), 30), h)
                d = (load * f - g)[self.free]
                remaining = 0. if target is None else s * target - f @ u
                if (it and abs(remaining) <= 1e-8 * max(1., target or 0.)
                        and np.linalg.norm(d) <= 1e-4 * np.linalg.norm(load * f[self.free])):
                    break
                if target is None:
                    u[self.free] += solver(K)(d[:, None]).ravel()
                else:
                    du, dk = constrained_step(solver(K), d, f[self.free], remaining)
                    load += dk
                    u[self.free] += du
            else:
                raise RuntimeError("no balance")
        if target is not None:
            if not math.isfinite(load) or load <= 0:
                raise RuntimeError("no positive load multiplier")
            return u.reshape(n, 3), load
        return u.reshape(n, 3)

    def stretched(self, N):
        """How many times the force of small motions it takes to bring the ring as far under the pattern N of forces on the places; its strain then."""
        f = np.zeros(3 * len(self.X))
        for n, p in zip(self.sets, N):
            f[3 * n + 1] -= p / len(n)
        # Match the linear pattern displacement and evaluate strain at that
        # very equilibrium. Force scaling holds the contact pattern fixed.
        U, k = self.large(f, target=float(N @ (self.S @ N)))
        return k, *self.strain(U, finite=True)


def segments():
    """The left ring out of the drawing: its pieces before the holes of the screws are cut (their rims end 0.1 mm beside a fillet, which no mesh takes), the strip with its 0.1 mm of tape as carbon."""
    import body as B
    return {**{f"plate_rim_L{i}": q for i, q in enumerate(B.rims())}, "rim_strip_L": solid(B.strip(0.0))}


def screws(J, s="L"):
    """(x, z) of the screws that hold it."""
    q = [(j.seat[0], j.seat[2]) for n, j in J.items() if n.startswith(f"rim_screw_{s}")]
    assert q
    return q


def line(what, val, allow, unit, need=1.0, low=True):
    """low: val has to stay below allow"""
    sf = allow / max(val, 1e-9) if low else val / allow
    ROWS.append(("printed rim", "plate_rim", what, float(val), float(allow), unit, float(sf), need))
    print(f"   {what}: {val:.2f} {unit}, {'at most' if low else 'at least'} {allow:g}    {sf:.2f}{'' if sf >= need else '   LOW'}", flush=True)
    return int(sf < need)


# ------------------------------------------------------------------------------------------------ a hand, a strap, a branch
def pulled(G, wheel, angles):
    """The lip is pulled out against the wheel, 3 deg wide; the web leans on the plate's end then. For each angle: N at the touch, way, strain, where; mm at PULL if no wheel were there."""
    grip = [G.at(281.0, 287.0, math.radians(a), math.radians(1.5)) for a in angles]
    g, out = len(grip), []
    W = G.flex(grip + G.metal)
    for i, a in enumerate(angles):
        press = lambda F: lcp(W[g:, g:], G.gap - W[g:, i] * F)
        way = lambda F, x: W[i, i] * F - W[i, g:] @ x
        room, F = wheel - G.X[grip[i], 1].max(), 30.0
        for _ in range(10):
            F *= room / way(F, press(F))
        out.append((a, F, room, *G.strain(G.motion([grip[i], *G.metal], np.r_[-F, press(F)])[:, :, 0]), way(PULL, press(PULL))))
    return out


def fingers(G, wheel, angles, behind=48.7):
    """What the soft ring does to a finger in the seam. For each angle, 15 mm of the lip: N/mm when it is pushed away from the wheel, mm at PULL, N on fingers of 8 and 12 mm between lip and wheel (beyond `behind`, |y|, stands
    something hard), mm by which PULL on the lip's top (a hand laid on it, half of it sideways, both ways) moves it from the wheel and to it, mm by which PULL towards the wheel opens the seam anywhere else."""
    grip = [G.at(281.0, 287.0, math.radians(a), math.radians(1.5)) for a in angles]
    g, out, lip = len(grip), [], np.flatnonzero(G.r > 279.0)
    W = G.flex(grip + G.metal)
    top = np.flatnonzero(G.r > R_LIP - .1)
    for i, a in enumerate(angles):
        way = lambda F: W[i, i] * F + W[i, g:] @ lcp(W[g:, g:], G.gap + W[g:, i] * F)
        k = PULL / way(PULL)
        n = top[abs((G.a[top] - math.radians(a) + math.pi) % (2 * math.pi) - math.pi) <= math.radians(2)]
        f = np.zeros((3 * len(G.X), 2))
        for j, m in enumerate((-.5, .5)):
            for q, x in enumerate((-math.cos(math.radians(a)), m, -math.sin(math.radians(a)))):
                f[3 * n + q, j] = PULL * x / len(n)
        u = np.zeros_like(f)
        u[G.free] = G.solve(f[G.free])
        u = u.reshape(len(G.X), 3, 2)[grip[i], 1].mean(0) if len(n) else np.zeros(2)
        x = lcp(W[g:, g:], G.gap - W[g:, i] * PULL)
        v = G.motion([grip[i], *G.metal], np.r_[-PULL, x])[lip, 1, 0]
        far = abs((G.a[lip] - math.radians(a) + math.pi) % (2 * math.pi) - math.pi) > math.radians(3)
        w = way(PULL)
        stop = G.X[grip[i], 1].max() - 5.0 - behind
        out.append((a, k, w, *(k * max(t - wheel + G.X[grip[i], 1].max(), 0) if t - wheel + G.X[grip[i], 1].max() < stop else math.inf for t in (8.0, 12.0)), -u[0], u[1], max(0.0, -v[far].min())))
    return out


def rubbed(N, v, mu=RUB, L=.015, b=.008, at=43.0):
    """Lip pressed on the turning wheel with N, spot L x b (m). C, 25 C around: strip's face under the spot within the first turns, and after minutes; s until the lip's other side, 5 mm away, has `at` C (heat straight through:
    in truth later). Nearly all heat goes into the moving strip; by hand, band source on a half space (Jaeger), the lip takes the face's temperature."""
    Q, kr, c = mu * N * v, .20, 2.0e6                               # W; TPU: W/m K, J/m3 K
    flash = 1.06 * Q / (L * b) * math.sqrt(L / (v * kr * c))
    first = 25 + flash + Q / (2 * math.pi * .283 * b) * 1e-3 / kr   # through the strip's 1 mm into the aluminium ring under it
    late, x = first + Q / (20 * .05), (at - 25) / max(first - 25, 1e-9)
    return Q, first, late, .005 ** 2 * 4 / math.pi ** 2 / 1.6e-7 * -math.log(max(1e-9, (1 - x) * math.pi / 4)) if x < 1 else math.inf


# ------------------------------------------------------------------------------------------------ ground on the rim, body tumbled
def ground(h, M, tilt):
    """Radius at which flat ground ends up beside the rim, |y| 64, in a fall from h (m) on both wheels, the axle `tilt` deg off level. Law of the tread: calc_wheel.py."""
    x = np.linspace(0, 20, 801)
    f = np.interp(x, *LAW) + np.maximum(x - LAW[0][-1], 0) * (LAW[1][-1] - LAW[1][-2]) / (LAW[0][-1] - LAW[0][-2])
    d, m, Jr = x + f * SOFT, M * 1e-3, 1.003e3 * M / I.M_ROBOT      # t mm2: about the roll axis, sim/model.py
    ph, v, w, dt, low = math.radians(tilt), math.sqrt(2 * G * h) * 1e3, 0.0, 2e-5, 0.0
    z = -90 * math.sin(ph)
    while v > 0 or z + 90 * abs(math.sin(ph)) > .3:
        q = np.interp((z + 90 * math.sin(ph), z - 90 * math.sin(ph)), d, f, left=0)
        v, w = v + (G * 1e3 - q.sum() / m) * dt, w - (q[0] - q[1]) * 90 / Jr * dt
        z, ph = z + v * dt, ph + w * dt
        low = max(low, z + 64 * abs(math.sin(ph)))
    return 297.0 - low


N_, L_ = 41, 1.0                                                    # pieces and their length (mm) from the clamp to the lip
CORNER = np.array(((8., 4.25), (8., -.75), (0., 4.25), (0, -.75)))  # of the stiff lip, from the web's end


def pressed(RG, sticks, out, k=2e3):
    """Flat ground at the radii RG, one after the other further in, presses on the lip, which slides along y or sticks: elastic line of 1 mm of the arc, large motions, material stays elastic (it does not above some 3 %: then
    the force is too high, the shape about right). N per mm of arc, strain (%), |y| over which web and lip are spread. out: way to the wheel's rubber."""
    EI, EA, mid = E_PA * T_WEB ** 3 / 12, E_PA * T_WEB, 60 + T_WEB / 2

    def line_(x):
        th, e = x[:N_], x[N_:]
        r, y, a = R_ROOT + np.r_[0, np.cumsum((1 + e) * L_ * np.cos(th))], np.r_[0, np.cumsum((1 + e) * L_ * np.sin(th))], th[-1]
        c, s = math.cos(a), math.sin(a)
        return r, y, np.array([r[-1], y[-1]]) + CORNER @ np.array([[c, s], [-s, c]]), CORNER @ np.array([[-s, c], [-c, -s]])       # corners, and what turning the lip does to them

    def energy(x, g):
        th, e = x[:N_], x[N_:]
        r, y, c, dc = line_(x)
        d, p, q, w = np.diff(th), np.maximum(c[:, 0] - g, 0), np.maximum(y[:9] - GAP, 0), np.maximum(c[:, 1] - 4.25 - out, 0)
        m = sticks * (c[:2, 1].mean() - 1.75)
        U = EI / 2 / L_ * ((d ** 2).sum() + 2 * th[0] ** 2) + EA * L_ / 2 * (e ** 2).sum() + k / 2 * ((p ** 2).sum() + (w ** 2).sum() + m ** 2) + k / 10 * (q ** 2).sum()
        fr, fy = k * p, k * w + k * m * np.array([.5, .5, 0, 0])
        Sr, Sy = np.full(N_, fr.sum()), np.full(N_, fy.sum())
        Sy[:9] += k / 5 * np.cumsum(np.r_[q[1:], 0][::-1])[::-1]
        t = L_ * (1 + e) * (np.cos(th) * Sy - np.sin(th) * Sr)
        t[-1] += fr @ dc[:, 0] + fy @ dc[:, 1]
        t += EI / L_ * (np.r_[2 * th[0], d] - np.r_[d, 0])
        return U, np.r_[t, EA * L_ * e + L_ * (np.cos(th) * Sr + np.sin(th) * Sy)]
    u, v = math.sqrt(EI / L_), math.sqrt(EA * L_)                   # in these unknowns the web's own stiffness is 1

    def scaled(z, g):
        U, t = energy(np.r_[np.cumsum(z[:N_]) / u, z[N_:] / v], g)
        return U, np.r_[np.cumsum(t[:N_][::-1])[::-1] / u, t[N_:] / v]
    z = np.r_[np.full(N_, .02 / N_) * u, np.zeros(N_)]
    res, last = [], R_LIP
    for rg in RG:
        for g in np.linspace(last, rg, 2 + int(last - rg))[1:]:
            z = minimize(scaled, z, args=(g,), jac=True, method="L-BFGS-B", options=dict(maxiter=20000, maxfun=40000, ftol=1e-13, gtol=1e-4)).x
        last, th = rg, np.cumsum(z[:N_]) / u
        r, y, c, _ = line_(np.r_[th, z[N_:] / v])
        res.append((k * np.maximum(c[:, 0] - rg, 0).sum(), 100 * abs(np.r_[2 * th[0], np.diff(th)]).max() / L_ * T_WEB / 2, min(c[:, 1].min(), y.min()) + mid, max(c[:, 1].max(), y.max()) + mid))
    return res


def tumbled(out):
    print(f"\nfall on both wheels, body pitched so that the rim is below: ground beside the rim (r {R_LIP:g}), axle level to 5 deg off, {I.M_ROBOT} kg", flush=True)
    HT = (.05, .06, .07, .08, .10, .15, .22)
    RG = [min(R_LIP, *(ground(h, I.M_ROBOT, t) for t in (0, 2, 5))) for h in HT]
    safe, on = 0.0, True
    for h, rg, *q in zip(HT, RG, *(pressed(RG, s, out) for s in (0, 1))):
        arc, e = 2 * R_LIP * math.acos(rg / R_LIP), max(v[1] for v in q)
        on = on and e <= ALLOW
        safe = h if on else safe
        print(f"   {h:.2f} m: ground at r {rg:.1f}; the lip slides / sticks: strain {q[0][1]:.1f} / {q[1][1]:.1f} %, at most {max(v[0] for v in q) * arc:.0f} N towards the axle on {arc:.0f} mm, "
              f"spread over |y| {min(v[2] for v in q):.0f} ... {max(v[3] for v in q):.0f}; to the plate's end {rg - R_PLATE:.0f} mm", flush=True)
    print(f"   no damage up to {safe:.2f} m ({ALLOW} %); above that segments of the ring are lost, nothing else")
    return safe


# ------------------------------------------------------------------------------------------------ what stands beside it
def _bond(a, b):
    """Measure a common face, not just zero distance to a vertex. Units mm, mm²."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    def area(s):
        # The right saddle bears on a curved ramp. Use adaptive quadrature
        # on trimmed surfaces, not the default one-pass area estimate.
        out = GProp_GProps()
        BRepGProp.SurfaceProperties_s(s.wrapped, out, 1.e-9)
        return out.Mass()

    if a.distance(b) > 1.e-5 or abs(a.intersect(b).Volume()) > 1.e-6:
        raise ValueError("gap or interference")
    u = a.fuse(b)
    if len(u.Solids()) != 1 or not u.isValid():
        raise ValueError("no connected solid through this joint")
    return .5 * (area(a) + area(b) - area(u))


def on_web(P, links):
    """Identify the light-feed parts carried by each moving web.

    Prove every intended seat in the actual assembly. A matching name alone
    is insufficient. None of these parts is exempt from the wheel envelope
    in calc_room. The sliding lead is separate, as is the clamp on the plate.
    """
    bonds = {(a, b) for a, b, _ in links}
    mounted = {}
    for hand, host in (("L", "plate_rim_L0"), ("R", "plate_rim_R4")):
        guide = "flex_guide_" + hand
        cap = "flex_guide_cap_" + hand
        # Nominal length 57.7, two 0.20 wide lands. Right-hand guide
        # bridges a printed ramp with a cast saddle for the second seat.
        joints = [(cap, guide, 2 * .20 * 57.7), (guide, host, 0.)]
        if hand == "R":
            joints += [("flex_saddle_R", host, 0.), ("flex_saddle_R", guide, 0.)]
        for a, b, minimum in joints:
            if (a, b) not in bonds:
                raise ValueError(f"{a} on {b}: assembly link missing")
            if P[a].body != P[b].body:
                raise ValueError(f"{a} on {b}: different moving bodies")
            try:
                area = _bond(P[a].shape, P[b].shape)
            except ValueError as exc:
                raise ValueError(f"{a} on {b}: {exc}") from exc
            if area <= 1.e-6 or area + 1.e-5 < minimum:
                raise ValueError(f"{a} on {b}: insufficient seat, {area:g} mm2")
            print(f"   {a} on {b}: {area:.3f} mm2 in contact")
            mounted[a] = host

    # A part riding on one segment could still hit an adjacent one.
    for a, host in mounted.items():
        for name, part in P.items():
            if name.startswith("plate_rim_") and name != host:
                x, y = P[a].shape, part.shape
                r, s = x.BoundingBox(), y.BoundingBox()
                if any(getattr(i, k + 'min') - getattr(j, k + 'max') >= 1.
                       for i, j in ((r, s), (s, r)) for k in 'xyz'):
                    continue
                if x.distance(y) < 1.:
                    raise ValueError(f"{a} on {host}: less than 1 mm to {name}")
    return mounted


def beside(G, P, mounted=()):
    """At rest: the wheel's face opposite the lip, and the smallest distance of everything that stands behind the ring."""
    from calc_room import RUBBER, fine
    from tri import tri
    from clearance_copy import for_mesh
    tree, near, face = cKDTree(G.X[G.r > R_PLATE + 1]), {}, {}
    for n, p in P.items():
        if n in mounted or n.startswith(("rim_", "led_line_", "led_lead_", "arch_")) or p.body == "wheelR":
            continue
        b = p.shape.BoundingBox()
        if max(abs(b.ymin), abs(b.ymax)) < 45 or max(b.xmax, -b.xmin, b.zmax, -b.zmin) < 170:
            continue
        q = fine(*tri(for_mesh(p), .1), 1.5)[2]
        for s in (1, -1):                                           # the right side is the left one turned about the vertical axis
            v = q[q[:, 1] * s > 40] * (s, s, 1)
            r = np.hypot(v[:, 0], v[:, 2])
            if p.body == "wheelL":
                m = (r > 279) & (r < 287) & (v[:, 1] > 61)
                if s > 0 and m.any():
                    face[n] = v[m, 1].min()
            elif ((r > R_PLATE) & (r < 292)).any() and not n.startswith("plate_"):
                d = tree.query(v[(r > R_PLATE - 5) & (r < 292)])[0].min()
                near[n] = min(near.get(n, 99), d)
    n = min(face, key=face.get)
    return face[n], n, n.startswith(RUBBER), dict(sorted(near.items(), key=lambda t: t[1])[:8])


# without any detection of a jam, controller c6rc, one run each in simulation at 1 m/s, resistance between the right wheel and the frame (control module, 23 December)
RUBBING = 3.0, 5.0                                                  # N m of resistance; N m that the drive then gives (2 without). Speed stays, the robot turns by 2 deg, nothing reports it
JAMMED = 25.0, 36.0, 17.0                                           # N m of the drive against a full jam, least and most; N m that it still holds standing. No limit in time; the motor could give 120


def main(P=None, J=None, links=()):
    if P is None:
        from assemble import build
        parts, joints, links = build(verbose=False)
        P = {p.name: p for p in parts}
        J = {j.name: j for j in joints}
    mounted = on_web(P, links)
    R = Ring(segments(), screws=screws(J))
    f, m = R.modes()
    print(f"ring: {len(R.X)} nodes, {m:.0f} g a side, held by {len(screws(J))} screws, lowest modes {', '.join(f'{x:.0f}' for x in f)} Hz", flush=True)
    bad = line("moves in driving over edges (5 g, taken twice), at 54 C", 2 * 5 * G * 1e3 / (2 * math.pi * f[0]) ** 2 * E_PA / E_HOT, 3.0, "mm")
    wheel, name, soft, near = beside(R, P, mounted)
    print(f"   opposite the lip: {name} at |y| {wheel:.1f}, {'rubber' if soft else 'NOT RUBBER'}; behind the ring at rest, mm: " + ", ".join(f"{n} {d:.1f}" for n, d in near.items()))
    bad += (not soft) + line("free behind it at rest", min(near.values(), default=9.0), 1.0, "mm", low=False)
    R.places([])
    q = pulled(R, wheel, (-37, -30, -10, 10, 30, 50, 70, 90, 110, 130, 150, 170, 190, 210, 217))
    print("   pulled at the lip, it meets the wheel at: " + ", ".join(f"{a} deg {F:.0f} N ({s:.1f} %; {w:.0f} mm at {PULL:.0f} N)" for a, F, _, s, _, w in q))
    bad += line("strain when it touches the turning wheel", max(v[3] for v in q), ALLOW, "%")
    print(f"   a finger in the seam, {TREAD_IN - Y_LIP:.1f} mm wide between lip and the tread's edge (r 289, over it). angle: lip pushed away from the wheel, N/mm (mm at {PULL:.0f} N); N on a finger of 8 / 12 mm; a hand of {PULL:.0f} N on its top moves it from / to the wheel; opened elsewhere by {PULL:.0f} N to the wheel")
    for a, k, w, *t in fingers(R, TREAD_IN, (-37, -30, -10, 10, 30, 50, 70, 90, 110, 130, 150, 170, 190, 210, 217)):
        print(f"      {a:4d} deg: {k:4.1f} ({w:4.1f}); {t[0]:3.0f} / {t[1]:3.0f}; {t[2]:4.1f} / {t[3]:4.1f}; {t[4]:.1f} mm", flush=True)
    N = PULL - min(v[1] for v in q)
    print(f"   at 54 C it meets the wheel at some {min(v[1] for v in q) * E_HOT / E_PA:.0f} to {max(v[1] for v in q) * E_HOT / E_PA:.0f} N, bent the same")
    print(f"   {PULL:.0f} N press it on the wheel with at most {N:.0f} N: rubbing {RUB * N:.0f} N, {RUB * N * SPEED:.0f} W at {SPEED:g} m/s, {RUB * N * .28:.0f} N m on the drive; "
          f"with {RUBBING[0]:g} N m the drive gives {RUBBING[1]:g} and nothing else happens")
    print(f"   something hard jammed between lip and wheel: the drive presses with {JAMMED[0]:g} to {JAMMED[1]:g} N m, that is {JAMMED[1] / .28:.0f} N at the edge, and holds {JAMMED[2]:g} N m standing: switch off first (guide)")
    bad += line("height of a tumbled fall without damage", tumbled(wheel - Y_LIP), .05, "m", low=False)
    print(f"{bad} below their minimum")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
