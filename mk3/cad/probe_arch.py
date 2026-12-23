"""Front plate and arch under the four fixed unsupported arm states.

Simulation only. Split the metal at the attachment plane before meshing.
By default both surfaces are tied, with the arch bores filled. Use
--drilled for arch bores and --bond KN KS for interface sensitivity in
N/mm3. The 160 MPa yield is a nominal stock value from calc_arm, subject
to verification after forming. The exit code checks two metal stresses
only. Adhesive strength and fatigue remain unverified.

An illustrative linear law with E = 1000 MPa, nu = .35, t = .2 mm
gives Kn = E/t and Ks = E/(2(1+nu)t). No measured adhesive data.

    python mk3/cad/probe_arch.py --size 1.2 --drilled --bond 5000 1852
    python mk3/cad/probe_arch.py --size .75 --drilled --bond 5000 1852
"""
import argparse

import numpy as np
import scipy.sparse as sp

import calc_drop as D

FOCUS = ((226., -68., 41.), (234., -62., -73.))
ARCH_YIELD = 160.  # MPa, nominal 6060-T66


def region(X, T):
    """Conformal split at the outer plate face. No mixed-material tets."""
    y = -X[T[:, :4], 1]
    arch = y.mean(1) > D.B.YO
    if not arch.any() or arch.all() or y[~arch].max() > D.B.YO + 1e-5 or y[arch].min() < D.B.YO - 1e-5:
        raise ValueError("invalid plate/arch interface")
    return arch


def quality(x):
    """Shape of a linear-sided tetrahedron, 1 for a regular tetrahedron."""
    q = np.array([x[i] - x[j] for i in range(4) for j in range(i)])
    return np.sqrt(2) * abs(np.linalg.det(x[1:] - x[0])) / np.mean((q*q).sum(1))**1.5


def cases(name):
    for F, at, tag, _ in D.CP.states(name, [-10., 60.], (0.,), "F"):
        if tag[2:] == (-46., -1):
            yield D.CP.say(tag), {f"arm {i}": v for i, v in enumerate(D.CP.on_ring(F, at))}


class Bond:
    """Linear, zero-thickness law on matching quadratic triangular faces.

    K_n and K_s are tractions per opening and slip (N/mm3). No bolt,
    preload, friction, damage or post-debond contact. Same stiffness in
    normal compression and tension. A sensitivity model, not an allowable.
    """
    # Integral of N_i*N_j over a unit-area P2 triangle, corner nodes first,
    # then edge midpoints 01, 12, 20. The full matrix preserves rigid modes.
    MASS = np.array([[6, -1, -1, 0, -4, 0], [-1, 6, -1, 0, 0, -4],
                     [-1, -1, 6, -4, 0, 0], [0, 0, -4, 32, 16, 16],
                     [-4, 0, 0, 16, 32, 16], [0, -4, 0, 16, 16, 32]]) / 180.

    def __init__(self, normal, shear):
        self.k = np.array([shear, normal, shear], float)
        if not np.isfinite(self.k).all() or self.k.min() <= 0:
            raise ValueError("positive normal and shear stiffness required")

    def split(self, X, el):
        """Duplicate the arch side of common nodes before assembling loads."""
        T = el["plate_R"]
        arch = region(X, T)
        A, P = [D.pad_contact.surface(X, T[m], -D.B.YO) for m in (arch, ~arch)]
        opposite = set(map(tuple, np.sort(P, axis=1)))
        tri = A[[tuple(row) in opposite for row in np.sort(A, axis=1)]]
        self.left, ids = np.unique(tri, return_inverse=True)
        self.faces = ids.reshape(-1, 6)
        if not len(tri) or not np.array_equal(self.left, np.intersect1d(T[arch], T[~arch])):
            raise ValueError("incomplete bond surface")
        a, b, c = X[tri[:, :3]].transpose(1, 0, 2)
        self.area = np.linalg.norm(np.cross(b-a, c-a), axis=1) / 2
        if not np.isfinite(self.area).all() or self.area.min() <= 0:
            raise ValueError("degenerate bond surface")
        self.right = len(X) + np.arange(len(self.left))
        index = np.arange(len(X))
        index[self.left] = self.right
        T[arch] = index[T[arch]]
        return np.vstack((X, X[self.left]))

    def stiffness(self, new):
        """Upper triangle on free DOFs, in calc_drop's numbering."""
        n = len(self.left)
        face = self.faces
        local = sp.coo_matrix(((self.area[:, None, None] * self.MASS).ravel(),
                              (np.repeat(face, 6, 1).ravel(), np.tile(face, (1, 6)).ravel())),
                              shape=(n, n)).tocsr()
        K = sp.kron(sp.bmat([[local, -local], [-local, local]]), sp.diags(self.k), format="coo")
        dof = new[(np.r_[self.left, self.right][:, None] * 3 + np.arange(3)).ravel()]
        i, j = dof[K.row], dof[K.col]
        keep = (i >= 0) & (j >= i)
        return sp.coo_matrix((K.data[keep], (i[keep], j[keep])), shape=(new.max()+1,)*2).tocsr()

    def bounds(self, U):
        """Node samples and rigorous Bernstein upper estimates on each face.

        The arch is on the negative-y side. A positive y jump from arch to
        plate opens the bond. Bernstein weights are nonnegative and sum to 1.
        Their control values bound positive opening, compression and shear norm.
        """
        value = (U[self.left] - U[self.right]) * self.k
        if not np.isfinite(value).all():
            raise ValueError("nonfinite joint traction")
        corners, mid = value[self.faces[:, :3]], value[self.faces[:, 3:]]
        edge = 2*mid - .5*(corners + np.roll(corners, -1, axis=1))

        def peak(q):
            return np.array([max(q[:, 1].max(), 0), max(-q[:, 1].min(), 0),
                             np.hypot(q[:, 0], q[:, 2]).max()])
        return peak(value), peak(np.vstack([value, edge.reshape(-1, 3)]))


def run(h, stiffness=None, drilled=False):
    if not np.isfinite(h) or h <= 0:
        raise ValueError("positive mesh size required")
    bond = Bond(*stiffness) if stiffness else None
    fr = D.Frame(real="R", fine=[(p, h) for p in FOCUS], split_arch=True, interface=bond, drilled=drilled)
    print(f"arch drilled: {drilled}, interface: " +
          (f"elastic, Kn/Ks {stiffness} N/mm3, area {bond.area.sum():.3f} mm2" if bond else "tied"))
    T = fr.el["plate_R"]
    arch = region(fr.X, T)
    print(f"Front plate/arch, local target {h:g} mm, {len(fr.X)} nodes, "
          f"{arch.sum()} arch elements, {len(T)-arch.sum()} plate elements", flush=True)
    D.arm_loads(fr)
    fr.solve()
    rep = D.Report(fr)
    c = fr.X[T[:, :4]].mean(1)
    valid = rep.judged[rep.own == fr.names.index("plate_R")] & D.arm_mask(c, D.arm_seats(fr)[0])
    # The arm-seat mask extends 1 mm beyond the plate. It cannot shield
    # a real tube wall. Retain the old sample for a like-for-like comparison
    # and check the remaining arch elements separately.
    volume = D.volumes(fr.X, T)
    failed = False
    for name in ("LC7", "LC7b"):
        need = D.CP.CASES[name][2]
        labels, loads = zip(*cases(name))
        if len(labels) != 2:
            raise ValueError("unexpected number of load cases")
        W = np.stack([rep.comb(load) for load in loads], 1)
        if bond:
            for j, state in enumerate(labels):
                lo, hi = bond.bounds(fr.U @ W[:, j])
                print(f"{name} {state} bond opening/compression/shear MPa, "
                      f"sample {lo.round(3).tolist()}, upper {hi.round(3).tolist()}", flush=True)
        vm = fr.stress(T, W)
        if not np.isfinite(vm).all() or (vm.max(0) <= 0).any():
            raise ValueError("invalid stresses")
        for piece, mask, sy in (("arch", arch & valid, ARCH_YIELD),
                                ("plate", ~arch & valid, rep.SY["plate_R"]),
                                ("arch inside seat mask", arch & ~valid, ARCH_YIELD)):
            ids = np.flatnonzero(mask)
            if not len(ids) and piece == "arch inside seat mask":
                continue
            for j, state in enumerate(labels):
                i = ids[vm[ids, j].argmax()]
                peak = vm[i, j]
                over = volume[ids][vm[ids, j] > sy/need].sum()
                failed |= peak * need > sy
                print(f"{name} {state} {piece}: {peak:.3f} MPa of {sy/need:.3f}, SF {sy/peak:.4f} "
                      f"(need {need:g}) at {c[i].round(3).tolist()}, shape {quality(fr.X[T[i, :4]]):.5f}, "
                      f"{over:.3f} mm3 of elements above criterion", flush=True)
    return int(failed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=1.2)
    parser.add_argument("--bond", type=float, nargs=2, metavar=("KN", "KS"), help="N/mm3 for opening and shear")
    parser.add_argument("--drilled", action="store_true", help="use arch with its CAD holes")
    args = parser.parse_args()
    raise SystemExit(run(args.size, args.bond, args.drilled))
