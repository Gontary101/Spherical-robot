"""Deck and fastener screen over calc_drop.arms' complete discrete load set.

The peak over the deck is exact on this mesh, subject to the same masks and
contact tolerances as calc_drop. It says nothing about excluded screw-seat
stress or other parts. No trunnion credit except in the required LC8 case.
"""
import argparse
import math

import numpy as np

import calc_drop as D


def peak(stress, T, W):
    """Bound each element before evaluating all load combinations at contenders.

    W=A B, with the singular values split equally. Von Mises is a seminorm
    (Euclidean norm of a linear transformation). For every Gauss point the
    triangle and Cauchy-Schwarz inequalities bound its value under W[:, j]
    by ||stress(element,A)||_2 * ||B[:, j]||_2. Taking the maximum over
    Gauss points separately for each column can only increase the bound.
    No singular values are discarded. Always report a directly evaluated load.
    """
    u, s, v = np.linalg.svd(W, full_matrices=False)
    A, B = u * np.sqrt(s), np.sqrt(s)[:, None] * v
    np.testing.assert_allclose(A @ B, W, rtol=1e-10, atol=1e-8)
    bound = np.linalg.norm(stress(T, A), axis=1) * np.linalg.norm(B, axis=0).max()
    if not np.isfinite(bound).all():
        raise ValueError("nonfinite stress bound")
    order = np.argsort(-bound)
    best = (-1., None, None)
    for k in range(0, len(T), 512):
        if bound[order[k]] * (1 + 1e-9) + 1e-7 < best[0]:
            break
        ids = order[k:k + 512]
        val = stress(T[ids], W)
        if not np.isfinite(val).all():
            raise ValueError("nonfinite stress")
        a, b = np.unravel_index(val.argmax(), val.shape)
        if val[a, b] > best[0]:
            best = float(val[a, b]), ids[a], b
    return best


class DeckReport(D.Report):
    def judge(self, title, cases, need, blows=D.N_LAND):
        W = np.stack([self.comb(w) for _, w in cases], 1)
        if not need:
            return W
        sel = (self.own == self.fr.names.index("deck")) & self.judged
        p, i, j = peak(self.fr.stress, self.T[sel], W)
        if p <= 0:
            raise ValueError("invalid stress solution")
        sy = self.SY["deck"]
        fail = p * need > sy
        print(f"{title} ({len(cases)} cases): deck {p:.4f} MPa at {self.c[sel][i].round(2).tolist()}, "
              f"{cases[j][0]}, SF {sy/p:.3f} (needs {need}){' LOW' if fail else ''}", flush=True)
        self.bad += fail
        if need < D.LIFT:
            su, se = D.LIFE_AL[D.metal("deck")]
            life = .9 * su * (1e3 / blows / D.SWINGS) ** (math.log10(.9 * su / se) / 5.7) * (2 / p - 1 / su)
            print(f"   estimated fatigue factor {life:.3f}, {blows} events, assumed S-N curve")
            self.bad += life < 1
        self.screws(W, cases, need)
        return W


def main(args):
    fine = [(p, D.FINER / 1.6) for p in args.focus]
    fr = D.Frame(real="L" if args.rear else "R", fine=fine)
    print(f"{len(fr.X)} nodes, extra refinement {fine}", flush=True)
    D.arm_loads(fr)
    fr.solve()
    rep = DeckReport(fr)
    D.arms(rep)
    print(f"deck and screw screens, {rep.bad} below minimum")
    return int(bool(rep.bad))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--rear", action="store_true")
    p.add_argument("--focus", type=float, nargs=3, action="append", default=[])
    raise SystemExit(main(p.parse_args()))
