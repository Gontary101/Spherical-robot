"""
Finite elements for the hemisphere: a body of revolution under loads that are not. The section (r, y) is meshed with 6-node triangles and the
displacement round the axle is a Fourier series, so the thin 600 mm shell is solved in seconds with several elements through each box.
    m = Section([(polygon, E, nu, coverage), ...], h); m.factor(fixed, nmax); m.solve(pick, (F_radial, F_axial), half_angle); m.disp(theta); m.stress(theta)
coverage None: isotropic; a function of r: straps (radial and shear stiffness times coverage, next to nothing round the axle).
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
        self.D, self.cov = np.zeros((len(T), 6, 6)), np.ones(len(T))
        for k, (P, E, nu, cover) in enumerate(regions):
            e = np.flatnonzero(shapely.contains_xy(P, c[:, 0], c[:, 1]))
            self.reg[e] = k
            G = E / 2 / (1 + nu)
            if cover is None:
                a = E / ((1 + nu) * (1 - 2 * nu))
                D = np.diag([a * (1 - 2 * nu)] * 3 + [G] * 3)
                D[:3, :3] += a * nu
                self.D[e] = D
            else:
                f = self.cov[e] = np.minimum(1.0, cover(c[e, 0]))
                for i, q in enumerate((E, E, .02 * E, G, .02 * G, .02 * G)):              # rr, yy, tt, ry, rt, yt
                    self.D[e, i, i] = q * f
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

    def factor(self, fixed, nmax):
        nd = 3 * len(self.X)
        fx = np.asarray(fixed(self.X[:, 0], self.X[:, 1]))
        fx = np.repeat(fx, 3) if fx.ndim == 1 else fx.ravel()
        self.LU = []
        for n in range(nmax + 1):
            K = sum(np.einsum("eki,ekl,elj,e->eij", B, self.D, B, self.q[q][3] * math.pi * (2 if n == 0 else 1), optimize=True) for q in range(3) for B in [self.B(q, n)])
            K = sp.coo_matrix((K.ravel(), (self.I, self.J)), shape=(nd, nd)).tocsc()
            fr = np.flatnonzero(~fx & ((np.arange(nd) % 3 != 2) | (n > 0)))
            self.LU.append((fr, sla.splu(K[fr][:, fr].tocsc())))

    def solve(self, pick, F, half):
        """F = (outward along the ray theta = 0, along the axle), spread evenly over the picked nodes and |theta| < half (rad)."""
        pk, nd, U = np.flatnonzero(pick(self.X[:, 0], self.X[:, 1])), 3 * len(self.X), []
        t = np.linspace(-half, half, 401)
        w = np.full(401, 1 / 400.0)
        w[[0, -1]] /= 2
        for n, (fr, lu) in enumerate(self.LU):
            f = np.zeros(nd)
            f[3 * pk] = F[0] * (w * np.cos(t) * np.cos(n * t)).sum() / len(pk)
            f[3 * pk + 2] = -F[0] * (w * np.sin(t) * np.sin(n * t)).sum() / len(pk)
            f[3 * pk + 1] = F[1] * (w * np.cos(n * t)).sum() / len(pk)
            u = np.zeros(nd)
            u[fr] = lu.solve(f[fr])
            U.append(u)
        self.U, self.pk = np.array(U), pk
        return self

    def disp(self, th):
        """(radial, axial, tangential) of every node at theta."""
        n = np.arange(len(self.U))[:, None]
        c, s = np.cos(n * th), np.sin(n * th)
        return np.stack([(self.U[:, 0::3] * c).sum(0), (self.U[:, 1::3] * c).sum(0), (self.U[:, 2::3] * s).sum(0)], 1)

    def stress(self, th):
        """von Mises stress per element at theta (in straps: of the strap itself)."""
        out = 0
        for q in range(3):
            e = 0
            for n in range(len(self.U)):
                b = np.einsum("eij,ej->ei", self.B(q, n), self.U[n][self.dof])
                b[:, [0, 1, 2, 3]] *= math.cos(n * th)
                b[:, 4:] *= math.sin(n * th)
                e = e + b
            s = np.einsum("eij,ej->ei", self.D, e) / self.cov[:, None]
            out = np.maximum(out, np.sqrt(((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) / 2 + 3 * (s[:, 3:] ** 2).sum(1)))
        return out

    def pull(self, k, th, r0, r1):
        """Mean radial stress of region k between r0 and r1 at theta: the axial stress of its straps."""
        c = self.X[self.T[:, :3], 0].mean(1)
        e = np.flatnonzero((self.reg == k) & (c > r0) & (c < r1))
        s = w = 0
        for q in range(3):
            v = self.q[q][3][e] / self.q[q][2][e]
            for n in range(len(self.U)):
                b = np.einsum("ej,ej->e", self.B(q, n)[e, 0], self.U[n][self.dof[e]]) * math.cos(n * th)
                s, w = s + (b * self.D[e, 0, 0] / self.cov[e] * v).sum(), w + (v.sum() if n == 0 else 0)
        return s / w


if __name__ == "__main__":
    R, t, L = 300.0, 3.0, 300.0
    m = Section([(shapely.box(R - t / 2, 0, R + t / 2, L), 3e6, .3, None)], 10.0)
    m.factor(lambda r, y: np.stack([y > L - 1e-6, y < 1e-6, y > L - 1e-6], 1), 80)
    m.solve(lambda r, y: y < 1e-6, (0.25, 0.0), 1e-4)
    m.U[1::2] = 0                                                  # two opposite loads, half the length: even harmonics, twice
    w = 4 * m.disp(0.0)[m.pk, 0].mean()
    print(f"pinched cylinder: {w:.4e}, reference 1.8248e-05, error {100 * (w / 1.8248e-5 - 1):+.1f} %")
