"""
Finite elements for the hemisphere: a body of revolution under loads that are not. The section (r, y) is meshed with 6-node triangles and the
displacement round the axle is a Fourier series, so the thin 600 mm shell is solved in seconds with several elements through each box.
    m = Section([(polygon, E, nu), ...], h); m.factor(fixed, nmax); m.solve(pick, (F_radial, F_axial), half_angle); m.disp(theta); m.stress(theta)
Hemisphere puts the wheel together: that section plus the twenty straps as beams.
    python3 mk3/cad/wheel_fe.py      # validation: the pinched cylinder with diaphragms (MacNeal and Harder: 1.8248e-5)
"""
import math

import gmsh
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla
import shapely

GP = np.array([[1 / 6, 1 / 6], [2 / 3, 1 / 6], [1 / 6, 2 / 3]])


def _n(s, t):
    u = 1 - s - t
    return np.array([u * (2 * u - 1), s * (2 * s - 1), t * (2 * t - 1), 4 * u * s, 4 * s * t, 4 * t * u])


def _dn(s, t):
    u = 1 - s - t
    return np.array([[1 - 4 * u, 4 * s - 1, 0, 4 * (u - s), 4 * t, -4 * t], [1 - 4 * u, 0, 4 * t - 1, -4 * s, 4 * s, 4 * (u - t)]])


class Section:
    def __init__(self, regions, h):
        gmsh.initialize(["-nt", "1"], interruptible=False)
        gmsh.option.setNumber("General.Terminal", 0)
        o = gmsh.model.occ
        S = []
        for P, *_ in regions:
            for g in P.geoms if hasattr(P, "geoms") else [P]:
                def loop(c):
                    p = [o.addPoint(x, y, 0) for x, y in list(c)[:-1]]
                    return o.addCurveLoop([o.addLine(p[i], p[(i + 1) % len(p)]) for i in range(len(p))])
                S.append((2, o.addPlaneSurface([loop(g.exterior.coords)] + [loop(i.coords) for i in g.interiors])))
        if len(S) > 1:
            o.fragment(S[:1], S[1:])
        o.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMax", h)
        gmsh.option.setNumber("Mesh.MeshSizeMin", h / 5)
        gmsh.model.mesh.generate(2)
        gmsh.model.mesh.setOrder(2)
        tag, xyz, _ = gmsh.model.mesh.getNodes()
        pos = np.zeros(int(tag.max()) + 1, int)
        pos[tag.astype(int)] = np.arange(len(tag))
        T = [pos[en.reshape(-1, 6).astype(int)] for _, t in gmsh.model.getEntities(2) for et, _, ens in [gmsh.model.mesh.getElements(2, t)] for e, en in zip(et, ens) if e == 9]
        gmsh.finalize()
        T = np.vstack(T)
        used, inv = np.unique(T, return_inverse=True)
        self.X, self.T = xyz.reshape(-1, 3)[used, :2], inv.reshape(-1, 6)
        c = self.X[self.T[:, :3]].mean(1)
        self.reg = np.full(len(T), -1)
        self.D = np.zeros((len(T), 6, 6))
        for k, (P, E, nu) in enumerate(regions):
            e = np.flatnonzero(shapely.contains_xy(P, c[:, 0], c[:, 1]))
            self.reg[e] = k
            G = E / 2 / (1 + nu)
            a = E / ((1 + nu) * (1 - 2 * nu))
            D = np.diag([a * (1 - 2 * nu)] * 3 + [G] * 3)
            D[:3, :3] += a * nu
            self.D[e] = D
        assert (self.reg >= 0).all()
        dof = np.stack([3 * self.T, 3 * self.T + 1, 3 * self.T + 2], -1).reshape(len(T), 18)
        self.dof, self.I, self.J, self.q = dof, np.repeat(dof, 18, 1).ravel(), np.tile(dof, (1, 18)).ravel(), []
        x = self.X[self.T]
        for g in GP:
            d = _dn(*g)
            J = np.einsum("ab,ebc->eac", d, x)
            r = x[:, :, 0] @ _n(*g)
            self.q.append((_n(*g), np.einsum("eab,bc->eac", np.linalg.inv(J), d), r, np.abs(np.linalg.det(J)) / 6 * r))

    def B(self, q, n):
        N, dx, r, _ = self.q[q]
        R, B = r[:, None], np.zeros((len(r), 6, 18))
        B[:, 0, 0::3], B[:, 1, 1::3], B[:, 2, 0::3], B[:, 2, 2::3] = dx[:, 0], dx[:, 1], N / R, n * N / R
        B[:, 3, 0::3], B[:, 3, 1::3], B[:, 4, 0::3], B[:, 4, 2::3] = dx[:, 1], dx[:, 0], -n * N / R, dx[:, 0] - N / R
        B[:, 5, 2::3], B[:, 5, 1::3] = dx[:, 1], -n * N / R
        return B

    def factor(self, fixed, nmax, ground=None):
        """ground = (node mask function, N/mm): soft springs to earth, shared evenly by the picked nodes, for a body that nothing else holds."""
        nd = 3 * len(self.X)
        fx = np.asarray(fixed(self.X[:, 0], self.X[:, 1]))
        fx = np.repeat(fx, 3) if fx.ndim == 1 else fx.ravel()
        soft = np.zeros(nd)
        if ground:
            g = ground[0](self.X[:, 0], self.X[:, 1])
            soft[np.repeat(g, 3)] = ground[1] / g.sum() / 2
        self.LU = []
        for n in range(nmax + 1):
            K = sum(np.einsum("eki,ekl,elj,e->eij", B, self.D, B, self.q[q][3] * math.pi * (2 if n == 0 else 1), optimize=True) for q in range(3) for B in [self.B(q, n)])
            K = (sp.coo_matrix((K.ravel(), (self.I, self.J)), shape=(nd, nd)) + sp.diags(soft * (2 if n == 0 else 1))).tocsc()
            fr = np.flatnonzero(~fx & ((np.arange(nd) % 3 != 2) | (n > 0)))
            self.LU.append((fr, sla.splu(K[fr][:, fr].tocsc())))

    def back(self, rhs):
        """Displacement harmonics for generalized load vectors rhs[n]."""
        U = np.zeros((len(self.LU), 3 * len(self.X)))
        for n, (fr, lu) in enumerate(self.LU):
            U[n, fr] = lu.solve(rhs[n][fr])
        return U

    def solve(self, pick, F, half):
        """F = (outward along the ray theta = 0, along the axle), spread evenly over the picked nodes and |theta| < half (rad)."""
        pk = np.flatnonzero(pick(self.X[:, 0], self.X[:, 1]))
        t, w = np.linspace(-half, half, 401), np.full(401, 1 / 400.0)
        w[[0, -1]] /= 2
        self.rhs = np.zeros((len(self.LU), 3 * len(self.X)))
        for n in range(len(self.LU)):
            self.rhs[n, 3 * pk] = F[0] * (w * np.cos(t) * np.cos(n * t)).sum() / len(pk)
            self.rhs[n, 3 * pk + 2] = -F[0] * (w * np.sin(t) * np.sin(n * t)).sum() / len(pk)
            self.rhs[n, 3 * pk + 1] = F[1] * (w * np.cos(n * t)).sum() / len(pk)
        self.U, self.pk = self.back(self.rhs), pk
        return self

    def disp(self, th):
        """(radial, axial, tangential) of every node at theta."""
        n = np.arange(len(self.U))[:, None]
        c, s = np.cos(n * th), np.sin(n * th)
        return np.stack([(self.U[:, 0::3] * c).sum(0), (self.U[:, 1::3] * c).sum(0), (self.U[:, 2::3] * s).sum(0)], 1)

    def comp(self, q, th):
        """Stresses (rr, yy, tt, ry, rt, yt) of every element at theta, integration point q."""
        e = 0
        for n in range(len(self.U)):
            b = np.einsum("eij,ej->ei", self.B(q, n), self.U[n][self.dof])
            b[:, [0, 1, 2, 3]] *= math.cos(n * th)
            b[:, 4:] *= math.sin(n * th)
            e = e + b
        return np.einsum("eij,ej->ei", self.D, e)

    def stress(self, th):
        """von Mises stress per element at theta."""
        out = 0
        for q in range(3):
            s = self.comp(q, th)
            out = np.maximum(out, np.sqrt(((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) / 2 + 3 * (s[:, 3:] ** 2).sum(1)))
        return out

    def across(self, th, lean=(0.0, 12.0, 24.0, 36.0)):
        """Tension per element on printed layers whose normal leans by `lean` deg from the tangential direction: 0 at the seam face the segment stands on, 36 at the other."""
        out = 0
        for s in (self.comp(q, th) for q in range(3)):
            for a in np.radians(lean):
                out = np.maximum(out, s[:, 2] * math.cos(a) ** 2 + s[:, 0] * math.sin(a) ** 2 + 2 * abs(s[:, 4]) * math.sin(a) * math.cos(a))
        return out

    def hoop(self, th):
        """Mean hoop stress per element at theta."""
        e = sum(np.einsum("eij,ej->ei", self.B(q, n), self.U[n][self.dof])[:, :4] * math.cos(n * th) for q in range(3) for n in range(len(self.U))) / 3
        return np.einsum("ej,ej->e", self.D[:, 2, :4], e)


class Hemisphere:
    """The wheel: printed shell, edge ring, rim ring of the disc, white ring and cap as one Section; the ten straps of the disc and the ten of the
    star as beams between the rim and the (rigid) hub. Loads act at theta = 0, straps at 36 k + off deg with off = 0 (on a strap) or 18 (between)."""

    def __init__(self, W, h=4.5, nmax=40):
        E_shell = W.E_SH
        self.W, self.E = W, E_shell
        t = W.T_DISC
        q = shapely.set_precision(W.profile(), .02)
        ring = shapely.set_precision(W.ring_section(0.0), .01).difference(q)
        cap = shapely.Polygon(W.cap_section()).difference(shapely.box(-1, 0, .5, 400)).difference(W.ring_section(0.0))
        fill = shapely.set_precision(W.infill(), .02)                       # the white ring is only clamped, and cut in five: a tenth of its stiffness
        self.m = m = Section([(q.difference(fill), E_shell, .39), (shapely.box(W.R_E, W.Y_E, W.SEAT - 3, W.Y_S0), 69e3, .33), (shapely.box(W.R_IN, W.Y_D, W.R_DISC, W.Y_D + t), 69e3, .33),
                              (shapely.box(W.R_IN, W.Y_D + t, W.R_DISC, W.Y_FL), 69e3 * .3, .33), (ring, E_shell / 10, .39), (cap, 2350.0, .37), (fill, E_shell * W.FILL ** 2, .3)], h)
        X = m.X
        self.edge = e = np.flatnonzero((abs(X[:, 0] - W.R_IN) < 1e-6) & (X[:, 1] > W.Y_D - 1e-6) & (X[:, 1] < W.Y_D + t + 1e-6))
        m.factor(lambda r, y: r < -1, nmax, ((lambda r, y: (abs(r - W.R_IN) < 1e-6) & (y < W.Y_D + t + 1e-6)), 20.0))
        z = X[e, 1] - W.Y_D - t / 2
        P = np.zeros((4, 3 * len(X)))                              # rim motion: radial, axial, tangential, rotation d(u_r)/dy
        P[0, 3 * e], P[1, 3 * e + 1], P[2, 3 * e + 2], P[3, 3 * e] = 1 / len(e), 1 / len(e), 1 / len(e), z / (z @ z)
        self.P = P
        half = np.linspace(-.07, .07, 41)
        self.s = [np.cos(n * half).mean() for n in range(nmax + 1)]
        self.c = []                                                # rim motion per rim force, for each harmonic
        for n, (fr, lu) in enumerate(m.LU):
            u = np.zeros((3 * len(X), 4))
            u[fr] = lu.solve(P[:, fr].T * self.s[n])
            self.c.append(P @ u)

    def straps(self):
        """(name, stiffness on the rim's four motions, matrix to (axial, transverse, slope), L, A, thickness, Euler load)."""
        W, out = self.W, []
        for name, t, w, (r0, y0), (dr, dy) in (("disc", W.T_DISC, W.W_ST, (62.0, W.Y_D + W.T_DISC / 2), (0.0, 0.0)), ("star", W.T_AL, W.W_STAR, (48.0, W.Y_STAR + W.T_AL / 2), (-1.0, (W.T_DISC + W.T_AL) / 2))):
            r1, y1 = W.R_IN + dr, W.Y_D + W.T_DISC / 2 + dy
            L = math.hypot(r1 - r0, y1 - y0)
            c, s = (r1 - r0) / L, -(y1 - y0) / L
            A, EI, EJ = w * t, 69e3 * w * t ** 3 / 12, 69e3 * t * w ** 3 / 12
            u = np.array([[1, 0, 0, dy], [0, 1, 0, -dr]])                                  # motion of the strap's end
            T = np.vstack([np.array([c, -s]) @ u, np.array([s, c]) @ u, [0, 0, 0, -1]])
            K = np.array([[69e3 * A / L, 0, 0], [0, 12 * EI / L ** 3, -6 * EI / L ** 2], [0, -6 * EI / L ** 2, 4 * EI / L]])
            Q = T.T @ K @ T
            Q[2, 2] += 12 * EJ / L ** 3
            out.append((name, Q, T, L, A, t, 4 * math.pi ** 2 * EI / L ** 2, EI))
        return out

    def load(self, y, F, off=0.0, a=65.0, crown=False, ring=False):
        """Force F = (outward, along the axle) N at |y| on the outline, spread over a contact patch of radius a; returns the strap forces and stresses.
        crown: on the pads' seat; ring: all round the axle (F in total, axial)."""
        W, m = self.W, self.m
        if crown:
            m.solve(lambda r, v: (abs(r - W.SEAT) < .01) & (v > 75) & (v < 101.5), F, a / W.SEAT)
        elif ring:
            m.solve(lambda r, v: (abs(np.hypot(r, v) - W.RS) < .35) & (abs(v - y) < 3), F, math.pi)
        else:
            c = math.sqrt(1 - (y / W.RS) ** 2)
            m.solve(lambda r, v: (abs(np.hypot(r, v) - W.RS) < .35) & (abs(v - y) < a * c), F, a / (W.RS * c))
        th, N = np.radians(36.0 * np.arange(10) + off), len(m.LU)
        g = np.array([[[math.cos(n * t), math.cos(n * t), math.sin(n * t), math.cos(n * t)] for t in th] for n in range(N)])      # n, strap, motion
        u0 = np.einsum("nik,nk->ik", g, m.U @ self.P.T).ravel()
        C = np.einsum("nik,nkl,njl->ikjl", g, self.c, g).reshape(40, 40)
        S_ = self.straps()
        Ks = np.kron(np.eye(10), sum(s[1] for s in S_))
        u = np.linalg.solve(np.eye(40) + C @ Ks, u0)
        f = (Ks @ u).reshape(10, 4)
        m.rhs -= np.einsum("njk,jk,kx,n->nx", g, f, self.P, self.s)
        m.U = m.back(m.rhs)
        d = [T @ u.reshape(10, 4).T for _, _, T, *_ in S_]
        N_ = [69e3 * A / L * x[0] for x, (_, _, _, L, A, *_) in zip(d, S_)]
        # buckling: the web (struts 1.6 x 10 at 60 deg) is a foundation of about 120 N/mm2 between the two straps; together they can only bow
        # against the web's shear stiffness E A sin2 cos and their own bending stiffness
        P_pair = self.E * 1.6 * W.W_STAR * .75 * .5 + S_[0][6] + S_[1][6]
        pair = np.minimum(N_[0] + N_[1], 0.0)
        out = dict(pair=P_pair / max(1e-9, -pair.min()))
        for (name, Q, T, L, A, t, Pe, EI), (ax, w, psi), Nf in zip(S_, d, N_):
            M = np.maximum(abs(6 * EI / L ** 2 * w - 4 * EI / L * psi), abs(6 * EI / L ** 2 * w - 2 * EI / L * psi)) / np.clip(1 + pair / P_pair, .05, 1)            # both ends, second order
            out[name] = dict(N=Nf, sigma=abs(Nf) / A + M * t / 2 / (EI / 69e3), buckling=2 * math.sqrt(120 * self.E / 1500.0 * EI) / max(1e-9, -Nf.min()))
        d = np.array(F) / math.hypot(*F)
        out["give"] = float((m.disp(0.0)[m.pk][:, :2] @ d).mean())
        out["ends"] = [(u.reshape(10, 4) @ Q.T) for _, Q, *_ in S_]                                    # N, N, N, N mm on the rim end of each strap (r, y, t, rotation)
        out["rim"] = u.reshape(10, 4)
        return out

    def gap(self, limit):
        """Smallest distance between the deformed inner surface and the bowl's stationary outline [(|y|, r)] for a solution of load()."""
        W, X = self.W, self.m.X
        pod = shapely.Polygon([(r, y) for y, r in limit] + [(0, limit[-1][0]), (0, limit[0][0])])
        n = np.flatnonzero((X[:, 0] < W.R_E + .1) & (X[:, 1] < W.Y_D + .1))
        out = 1e9
        for th in np.linspace(0, math.pi, 49):
            q = X[n] + self.m.disp(th)[n][:, :2]
            out = min(out, float(shapely.distance(pod, shapely.points(q)).min()))
        return out

    def seam(self):
        """Largest force per mm2 of bonded lap if a whole seam carried the hoop stress in its section, bending counted as if it were tension."""
        m, e = self.m, np.flatnonzero(self.m.reg == 0)
        a = shapely.area(shapely.polygons(m.X[m.T[e, :3]]))
        return max(float((abs(m.hoop(t)[e]) * a).sum()) for t in np.linspace(0, math.pi, 37))


class Dent:
    """The printed shell pressed on flat ground anywhere on its spherical part: unilateral contact through the side pads (springs of k N/mm3), the
    disc's rim held. The size of the contact patch is a result, not an input."""

    def __init__(self, W, k_pad, h=4.0, nmax=90):
        q = shapely.set_precision(W.profile(), .02)
        ring = shapely.set_precision(W.ring_section(0.0), .01).difference(q)
        cap = shapely.Polygon(W.cap_section()).difference(shapely.box(-1, 0, .5, 400)).difference(W.ring_section(0.0))
        self.W, self.k = W, k_pad                                    # the white ring is only clamped, and cut in five: a tenth of its stiffness
        fill = shapely.set_precision(W.infill(), .02)
        self.m = m = Section([(q.difference(fill), W.E_SH, .39), (shapely.box(W.R_E, W.Y_E, W.SEAT - 3, W.Y_S0), 69e3, .33), (shapely.box(W.R_IN, W.Y_D, W.R_DISC, W.Y_FL), 69e3, .33), (ring, W.E_SH / 10, .39), (cap, 2350.0, .37), (fill, W.E_SH * W.FILL ** 2, .3)], h)
        m.factor(lambda r, y: (abs(r - W.R_IN) < 1e-3) & (y > W.Y_D - .1) & (y < W.Y_FL + .1), nmax)
        c = m.X[m.T[:, :3]].mean(1)                                  # stress is infinite at the inner corners between glued parts: 2.5 mm around them do not count
        tip = [(W.R_DISC, W.Y_FL)] + [(r_ * math.sin(math.radians(b)), r_ * math.cos(math.radians(b))) for r_, b in ((W.RO - W.T_CAP, 28.6), (W.RS, 28.6), (W.RS - W.T_LIP, 28.5), (W.RS, W.B_RING - 0.95))]
        self.ok = np.all([np.hypot(*(c - t).T) > 2.5 for t in tip], 0)
        X = m.X
        R = np.hypot(X[:, 0], X[:, 1])
        n = np.flatnonzero((abs(R - W.RS) < .06) & (X[:, 1] > W.Y_STEP - .1))
        b = np.arccos(X[n, 1] / R[n])
        o = np.argsort(b)
        self.n, self.b = n[o], b[o]
        self.n, self.b = self.n[self.b > math.radians(W.B_RING - 1.0)], self.b[self.b > math.radians(W.B_RING - 1.0)]

    def press(self, y, P, span=52.0, step=7.0, dth=2.5, kerb=None):
        """P N on flat ground, or on a rounded edge (R 10 mm) that runs round the axle (kerb = 'round') or along the meridian ('along')."""
        W, m = self.W, self.m
        b0 = math.acos(y / W.RS)
        grid = np.arange(max(self.b[0], b0 - span / W.RS), min(self.b[-1], b0 + span / W.RS), step / W.RS)
        nod = be = grid                                             # contact cells: hat functions along the meridian, dth wide round the axle
        wb = np.full(len(be), step)
        N, half = len(m.LU), math.radians(dth) / 2
        S_ = np.sinc(np.arange(N) * half / math.pi)
        hat = np.clip(1 - abs(self.b - be[:, None]) * W.RS / step, 0, None) * np.gradient(self.b)
        hat /= hat.sum(1, keepdims=True)
        L = np.zeros((len(nod), 3 * len(m.X)))
        L[:, 3 * self.n], L[:, 3 * self.n + 1] = -hat * np.sin(self.b), -hat * np.cos(self.b)                                 # inward normals
        C = []
        for n, (fr, lu) in enumerate(m.LU):
            u = np.zeros((3 * len(m.X), len(nod)))
            u[fr] = lu.solve(L[:, fr].T * S_[n])
            C.append(L @ u * S_[n])
        C = np.array(C)
        nt = int(span / (W.RS * math.sin(b0)) / math.radians(dth)) + 1
        th = np.arange(-nt, nt + 1) * math.radians(dth)
        dt = th[:, None] - th
        G = np.einsum("nij,nkl->ikjl", C, np.cos(np.arange(N)[:, None, None] * dt), optimize=True).reshape(len(nod) * len(th), -1)
        area = np.repeat(wb, len(th)) * np.tile(np.full(len(th), 2 * half), len(nod)) * np.repeat(W.RS * np.sin(be), len(th))
        A = G + np.diag(1 / (self.k * area))
        A = (A + A.T) / 2
        Bm, Tm = np.meshgrid(be, th, indexing="ij")
        h = (W.RS * (1 - np.cos(Bm) * math.cos(b0) - np.sin(Bm) * math.sin(b0) * np.cos(Tm))).ravel()
        T = np.kron(np.eye(len(nod)), np.vstack([np.eye(nt + 1)[:0:-1], np.eye(nt + 1)]))        # symmetric about theta = 0: half the unknowns
        A, w = T.T @ A @ T, T.sum(0)
        if kerb:                                                    # distance from the edge's line, on the edge's round nose
            q = (Bm - b0).ravel() * W.RS if kerb == "round" else (W.RS * np.sin(Bm) * Tm).ravel()
            h = h + np.where(abs(q) < 9.0, 10.0 - np.sqrt(np.maximum(100.0 - q * q, 0)), 1e3)
        h = h @ T / T.sum(0)
        on = h < max(1.5, h.min() + .1)
        for _ in range(80):                                         # active set, with the approach d as one more unknown and the force given
            k = np.flatnonzero(on)
            K = np.block([[A[np.ix_(k, k)], -T.T[k].sum(1)[:, None]], [w[k][None], np.zeros((1, 1))]])
            q = np.linalg.solve(K, np.append(-T.T[k].sum(1) * h[k], P))
            p, d = np.zeros(len(h)), q[-1]
            p[k] = q[:-1]
            new = np.where(on, p > 0, (A @ p) / T.sum(0) + h - d < 0)
            if (new == on).all():
                break
            on = new
        else:
            raise RuntimeError("contact did not settle")
        p = (T @ p).reshape(len(nod), len(th))
        m.U = m.back([(p @ np.cos(n * th) * S_[n]) @ L for n in range(N)])
        v = np.array([m.stress(t) for t in np.radians([0, 3, 6, 9, 12, 15, 18])]).max(0) * self.ok
        z = np.array([m.across(t) for t in np.radians([0, 6, 12, 18])]).max(0) * self.ok * (m.reg == 0)
        cells = [(b, t, p[i, j]) for i, b in enumerate(be) for j, t in enumerate(th) if p[i, j] > 0]
        return dict(d=d, v=v, z=float(z.max()), cells=cells, area=float(area[p.ravel() > 0].sum()), F=float(p.sum()), at=m.X[m.T[:, :3]].mean(1)[np.where(m.reg == 0, v, 0).argmax()])


if __name__ == "__main__":
    R, t, L = 300.0, 3.0, 300.0
    m = Section([(shapely.box(R - t / 2, 0, R + t / 2, L), 3e6, .3)], 10.0)
    m.factor(lambda r, y: np.stack([y > L - 1e-6, y < 1e-6, y > L - 1e-6], 1), 80)
    m.solve(lambda r, y: y < 1e-6, (0.25, 0.0), 1e-4)
    m.U[1::2] = 0                                                  # two opposite loads, half the length: even harmonics, twice
    w = 4 * m.disp(0.0)[m.pk, 0].mean()
    print(f"pinched cylinder: {w:.4e}, reference 1.8248e-05, error {100 * (w / 1.8248e-5 - 1):+.1f} %")
