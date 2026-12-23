"""Minimum complementary energy for a two-seat arm with unilateral frame contacts.

All lengths in mm, forces in N, energy in N mm. The first two unknowns in H
are the trunnion reaction on the arm in x,z. Remaining coordinates are the
compressive patch resultants. Free motion b has the corresponding ordering.
An isotropic angular dead band at the output bearing costs play * |moment|.
At spacing d, that is d * play * |reaction - centre|, where centre balances
the tip moment about that bearing. A radial gap costs gap * |reaction|.
"""
from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_triangular
from scipy.optimize import minimize, nnls


@dataclass
class Result:
    force: np.ndarray
    compression: np.ndarray
    residual: float


class Joint:
    def __init__(self, H):
        H = np.asarray(H, float)
        if not np.all(np.isfinite(H)) or not np.allclose(H, H.T, atol=1e-10, rtol=1e-7):
            raise ValueError("nonfinite or nonreciprocal compliance")
        self.H = (H + H.T) / 2
        np.linalg.cholesky(self.H)    # a strictly convex energy, including the pads
        self.L = np.linalg.cholesky(self.H[2:, 2:])

    def solve(self, b, centre, d, stiffness, play, gap, tol=1e-7):
        """Return the unique minimum, checking the optimality conditions in mm."""
        b, centre = np.asarray(b, float), np.asarray(centre, float)
        if (d <= 0 or stiffness <= 0 or play < 0 or gap < 0 or tol <= 0 or
                not np.isfinite(np.r_[b, centre, d, stiffness, play, gap, tol]).all()):
            raise ValueError("invalid load or bearing data")
        c = d*d / stiffness
        terms = [(np.zeros(2), gap), (centre, d*play)]

        def evaluate(r):
            # For fixed reaction, solve the convex contact problem exactly
            # to NNLS tolerance. Stationarity eliminates dp/dr from dE/dr.
            h = b[2:] + self.H[2:, :2] @ r
            p = nnls(self.L.T, -solve_triangular(self.L, h, lower=True),
                     maxiter=3000)[0] if h.size else h
            x = np.r_[r, p]
            e = self.H @ x
            value = x @ (.5*e + b) + .5*c*((r-centre) @ (r-centre))
            g = e[:2] + b[:2] + c*(r-centre)
            radius = 0.
            for a, length in terms:
                n = np.linalg.norm(r - a)
                value += length*n
                if n == 0:
                    radius += length     # subgradient is a disk here
                else:
                    g += length * (r - a)/n
            opening = e[2:] + b[2:]
            # Projection residual in mm. Positive reaction requires zero gap.
            comp = np.max(abs(np.minimum(np.diag(self.H)[2:]*p, opening)), initial=0.)
            err = max(np.linalg.norm(g) - radius, comp)
            return value, g, Result(r, p, float(err))

        # Check both nonsmooth optima explicitly, including overlapping disks.
        for point, _ in terms:
            ans = evaluate(point)[2]
            if ans.residual <= tol:
                return ans
        initial = np.linalg.solve(self.H[:2, :2]+c*np.eye(2), c*centre-b[:2])
        result = minimize(lambda r: evaluate(r)[:2], initial, jac=True, method="BFGS",
                          options={"gtol": tol/10, "hess_inv0": np.eye(2)/(c+np.trace(self.H[:2, :2])/2)})
        ans = evaluate(result.x)[2]
        if not np.isfinite(ans.residual) or ans.residual > tol:
            raise ArithmeticError(f"contact residual {ans.residual:g} mm, {result.message}")
        return ans
