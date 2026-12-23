"""Small algebraic wheel/rim + flange/metal contact diagnostic, mm and N.

The original clamped-ring matrix already includes the wheel and frame.
Replace its ring block by the nut-supported compliance. Frame flexibility
still acts on a station resultant, not on resolved individual screw loads.
"""

from dataclasses import dataclass
import numpy as np


@dataclass
class Solution:
    force: np.ndarray
    gap: np.ndarray
    iterations: int


def verify(A, b, eligible, z, tol=1.0e-7):
    gap = b + A @ z
    if not (np.isfinite(gap).all() and np.isfinite(z).all()):
        raise RuntimeError("nonfinite contact solution")
    if np.any(z < -tol) or np.any(z[~eligible] != 0.0):
        raise RuntimeError("tensile or ineligible reaction")
    if np.any(gap[eligible] < -tol) or np.any(abs(gap[z > tol]) > tol):
        raise RuntimeError("contact inequalities failed")
    return gap


def solve(A, b, eligible, tol=1.0e-9):
    """Primal-dual active set with end checks. Do not silently relax on failure."""
    A, b, eligible = np.asarray(A, float), np.asarray(b, float), np.asarray(eligible, bool)
    if (
        b.ndim != 1
        or not b.size
        or A.shape != (len(b), len(b))
        or b.shape != eligible.shape
        or not np.isfinite(tol)
        or tol <= 0.0
    ):
        raise ValueError("contact shapes")
    if not np.isfinite(A).all() or not np.isfinite(b).all():
        raise ValueError("contact values")
    act = np.zeros(len(b), bool)
    visited = set()
    for iteration in range(1, 8 * len(b) + 20):
        if act.tobytes() in visited:
            raise RuntimeError("contact pivots cycled")
        visited.add(act.tobytes())
        z = np.zeros_like(b)
        if act.any():
            z[act] = np.linalg.solve(A[np.ix_(act, act)], -b[act])
            if z.min() < -tol:
                act[z.argmin()] = False
                continue
        g = b + A @ z
        missing = eligible & ~act & (g < -tol)
        if not missing.any():
            z[z < 0.0] = 0.0
            return Solution(z, verify(A, b, eligible, z), iteration)
        act[np.where(missing, g, np.inf).argmin()] = True
    raise RuntimeError("contact pivots exhausted")


class Mixed:
    def __init__(self, G, S, W, gap):
        """G from calc_room.rim, S from clamped ring, W and gap from the loose ring."""
        self.n = len(G)
        self.gap = np.asarray(gap, float)
        n = self.n
        if G.shape != S.shape or G.shape != (n, n) or W.shape != (n + len(gap),) * 2:
            raise ValueError("incompatible rim matrices")
        self.W = np.array(W, dtype=float, copy=True)
        self.A = self.W.copy()
        self.A[:n, :n] += G - S
        if not np.isfinite(self.A).all() or np.any(self.gap < 0.0) or not np.isfinite(self.gap).all():
            raise ValueError("invalid contact inputs")
        self.last = None
        self.max_iterations = 0

    def contact(self, free, meets):
        all_meet = np.r_[meets, np.ones(len(self.gap), bool)]
        self.last = None
        self.last = solve(self.A, np.r_[free, self.gap], all_meet)
        self.max_iterations = max(self.max_iterations, self.last.iterations)
        self.input = (free.copy(), meets.copy())
        return self.last.force[: self.n]

    def bend(self, N):
        """Recover the displacement including the active metal supports."""
        if self.last is None or not np.array_equal(self.last.force[: self.n], N):
            raise ValueError("the contact state does not match the loads")
        return self.W[: self.n] @ self.last.force

    def replay(self, N):
        """One-way replay at the same peak state. Recheck wheel gaps and reactions."""
        if self.last is None:
            raise ValueError("solve the contact before replay")
        n = self.n
        free, meets = self.input
        support = solve(self.A[n:, n:], self.gap + self.A[n:, :n] @ N, np.ones(len(self.gap), bool))
        wheel = free + self.A[:n, :] @ np.r_[N, support.force]
        active = N > 1e-6
        return dict(
            open_loaded_mm=float(wheel[active].max(initial=0.0)),
            interpenetration_mm=float(-wheel[meets].min(initial=0.0)),
            metal_N=float(support.force.sum()),
            inadmissible_N=float(N[~meets].sum()),
        )
