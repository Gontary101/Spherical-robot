"""Diagnostic only. Couple trunnion clearance, bearing play and frame contact.

    python mk3/cad/probe_joint.py [--refine]

Use the same full frame mesh and influence solutions as probe_deck. The
unsupported cases remain mandatory. No change to calc_drop acceptance.
"""
import argparse

import numpy as np

import calc_drop as D
import calc_plate as CP
from joint_contact import Joint


def reduced(fr):
    """The columns of B transfer an internal force from one seat to the other.
    The rows of A measure the conjugate motions in the loaded frame. Thus
    A @ B is a compliance in mm/N. Maxwell reciprocity is checked by Joint.
    """
    t, a, b = D.arm_seats(fr)
    at = t * D.TRUNNION
    relative = t[:, None]*(fr.motion(a, at) - fr.motion(b, at))[:3]
    A = np.vstack((relative[[0, 2]], [q @ fr.U[n, 1] for n, q in fr.pads]))
    B = np.zeros((len(fr.key), len(A)))
    for j, axis in enumerate("xz"):
        transfer = CP.on_ring(np.eye(3)[2*j], D.TRUNNION)
        for i, x in enumerate(transfer):
            B[fr.key[f"arm {i}"], j] = x
        B[fr.key["trunnion " + axis], j] = -1.
    for j in range(len(fr.pads)):
        B[fr.key[f"pad {j}"], 2+j] = 1.
    return A, B


def loads(fr):
    A, B = reduced(fr)
    H = A @ B
    print(f"compliance {len(H)} coordinates, reciprocity error {abs(H-H.T).max():.3g} mm/N")
    joint = Joint(H)
    d = CP.YB - CP.YT
    bearing = CP.C0 * (1., 0., 1.) + (0., CP.YB, 0.)
    # [Mx,Mz] due to [Rx,Rz] at the second bearing.
    Dm = np.array([[0., -d], [d, 0.]])
    for name, angle, motor in (("LC5", -50., 1.), ("LC7", -10., 0.), ("LC7b", -10., 0.),
                               ("LC7", 60., 0.), ("LC7b", 60., 0.)):
        (F, at), = [(F, at) for F, at, tag, _ in CP.states(name, [angle])
                    if tag[1:] == (motor, -46., -1)]
        ext = np.zeros(len(fr.key))
        for i, f in enumerate(CP.on_ring(F, at)):
            ext[fr.key[f"arm {i}"]] = f
        m = np.cross(at - bearing, F)[[0, 2]]
        centre = np.linalg.solve(Dm, -m)
        for k, play in ((1e10, 0.), (CP.K_TILT, CP.PLAY), (CP.K_LOW, CP.PLAY)):
            for gap in (0., CP.GAP):
                q = joint.solve(A @ ext, centre, d, k, play, gap)
                w = ext + B @ np.r_[q.force, q.compression]
                moment = np.linalg.norm(m + Dm @ q.force)/1000
                # Independent check on the unaveraged compliance and actual loads.
                opening = (A @ w)[2:]
                if opening.min() < -1e-7 or abs(q.compression @ opening) > 1e-5:
                    raise ArithmeticError("patch complementarity failed")
                R = np.array([q.force[0], 0., q.force[1]])
                ring = np.array([w[fr.key[f"arm {i}"]] for i in range(6)])
                np.testing.assert_allclose(ring + CP.on_ring(-R, D.TRUNNION),
                                           CP.on_ring(F, at), atol=1e-9)
                yield (f"{name} {angle:+.0f} K={k:g} gap={gap:g}, trunnion "
                       f"{np.linalg.norm(R):.1f} N, bearing {moment:.2f} N m, "
                       f"residual {q.residual:.2g} mm"), w


def run(refine):
    point = (150., -56., -85.)
    fr = D.Frame(real="R", fine=[(point, D.FINER/1.6)] if refine else [])
    print(f"{len(fr.X)} nodes, front, local refinement {refine}", flush=True)
    D.arm_loads(fr)
    fr.solve()
    rep = D.Report(fr)
    titles, W = zip(*loads(fr))
    sel = rep.judged & D.arm_mask(rep.c, D.arm_seats(fr)[0])
    peaks = []
    for part in ("deck", "plate_R"):
        T = rep.T[sel & (rep.own == fr.names.index(part))]
        peaks.append(fr.stress(T, np.stack(W, 1)).max(0))
    if not np.isfinite(peaks).all():
        raise ValueError("invalid stress solution")
    for title, deck, plate in zip(titles, *peaks):
        print(f"{title}, deck {deck:.2f} MPa, plate {plate:.2f} MPa")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--refine", action="store_true")
    run(parser.parse_args().refine)
