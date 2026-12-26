"""How well is the inside of the ball used? Volume by body region and by what fills it, from the finished build.

    python mk3/cad/packing.py            # table and mk3/out/score_packing.json

Regions of the ball (outline S.wheel_profile() turned about the axle): centre |y| <= 65; bowls (stationary, iface.pod_envelope);
arm sweep (must stay empty because the arms pass through it); wheels (hub, disc, shell, tread, cap)."""
import json
from types import SimpleNamespace

import numpy as np
from matplotlib.path import Path

import body as B
import iface as I
from assemble import build
from base import *
from scipy.ndimage import distance_transform_edt as edt

from tri import tri
from clearance_copy import for_mesh

BELLY = -177.0                                                                             # below the pan: ground clearance


def cargo_space(X, Y, Z):
    """Inside of the two belly drawers (and of the nose what lies behind the opening in the drawer's front wall) and of the rear bay, from the dimensions body.py builds them with."""
    x, t = np.abs(X), B.TS
    z = (Z > B.DZ[0] + t) & (Z < B.DZ[1] - 2 * t)
    box = (x > B.DX[0] + t) & (x < B.DX[1] - t) & (np.abs(Y) < B.DY - t) & z
    box &= ~((x > B.X_BOLT - 6.5) & (Z > B.Z_KNOB - 14))              # the lock behind the front wall
    yf = np.where(X > 0, Y, -Y)                                    # the rear drawer is the front one turned by 180 deg
    nose = (x >= B.DX[1] - t) & (x < B.X_LATCH - 12) & (np.abs(yf - -12.0) < 38) & (np.abs(Z - -148.5) < 17)          # through the opening in the front wall
    p = Path(B.bay_profile(1.3) + [B.RIM[1], B.RIM[0]])            # section of the bay (x, z)
    bay = p.contains_points(np.stack([-X.ravel(), Z.ravel()], 1)).reshape(X.shape) & (np.abs(Y) < B.YW - 1.3)
    return box | nose, bay


def sample(parts, step=4.0, turn=(0.41, 0.67, 1.13)):
    """Grid points (x, y, z) in the robot frame and the part that fills each (number or 0). Column test: a point is inside a part when
    the part's surface, triangulated, is crossed an odd number of times below it. The grid is turned by odd angles: on a grid parallel
    to the plates, one thinner than the step counts fully or not at all."""
    a, b, c = turn
    Rz, Ry, Rx = (np.array(m) for m in ([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]],
                                        [[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]],
                                        [[1, 0, 0], [0, np.cos(c), -np.sin(c)], [0, np.sin(c), np.cos(c)]]))
    Q = Rz @ Ry @ Rx                                               # robot = Q @ grid
    R = S.R_SPHERE
    xs = ys = zs = np.arange(-R + step / 2, R, step)
    gx, gy = xs, ys
    occ = np.zeros((len(xs),) * 3, np.int16)
    for n, p in enumerate(parts, 1):
        V, F = tri(for_mesh(p), 0.2)
        T = (V @ Q)[F]
        odd = np.zeros(occ.shape, bool)
        lo, hi = T[:, :, :2].min(1), T[:, :, :2].max(1)
        box = np.stack([np.searchsorted(g, v[:, k]) for k, g in ((0, gx), (1, gy)) for v in (lo, hi)], 1)
        det_ = (T[:, 1, 0] - T[:, 0, 0]) * (T[:, 2, 1] - T[:, 0, 1]) - (T[:, 2, 0] - T[:, 0, 0]) * (T[:, 1, 1] - T[:, 0, 1])
        hit = (box[:, 0] < box[:, 1]) & (box[:, 2] < box[:, 3]) & (np.abs(det_) >= 1e-9)            # most triangles are smaller than the grid
        for (A, B, C), (i0, i1, j0, j1), det in zip(T[hit], box[hit], det_[hit]):
            X, Y = np.meshgrid(gx[i0:i1], gy[j0:j1], indexing="ij")
            u = ((X - A[0]) * (C[1] - A[1]) - (C[0] - A[0]) * (Y - A[1])) / det
            w = ((B[0] - A[0]) * (Y - A[1]) - (X - A[0]) * (B[1] - A[1])) / det
            for i, j in zip(*np.where((u >= 0) & (w >= 0) & (u + w <= 1))):
                z = A[2] + u[i, j] * (B[2] - A[2]) + w[i, j] * (C[2] - A[2])
                odd[i0 + i, j0 + j, np.searchsorted(zs, z):] ^= True
        occ[odd] = n
    P = np.stack(np.meshgrid(xs, ys, zs, indexing="ij"), -1) @ Q.T
    return P[..., 0], P[..., 1], P[..., 2], occ


def test():
    """Known answers: a cup with 3 mm walls, a bored ball, a 1.5 mm sheet, each within 3 %."""
    W = cq.Workplane
    P = [W().circle(100).extrude(80).faces(">Z").shell(-3).translate((3, -9, 20)), W().sphere(45).cut(W().circle(12).extrude(200, both=True)).translate((-120, 60, -50)),
         W("XZ").circle(150).extrude(1.5).translate((0, 120, 0))]
    fixtures = ("test_cup", "test_bored_ball", "test_sheet")
    occ = sample([SimpleNamespace(name=name, shape=p.val()) for name, p in zip(fixtures, P, strict=True)])[3]
    for n, p in enumerate(P, 1):
        got, exact = (occ == n).sum() * 0.064, p.val().Volume() / 1000
        print(f"{got:7.1f} cm3 sampled, {exact:7.1f} exact")
        assert abs(got / exact - 1) < 0.03


def main():
    parts, _, _ = build(verbose=False)
    body = [p for p in parts if p.kind != "fastener"]
    X, Y, Z, occ = sample(body)
    r, ay, L = np.hypot(X, Z), np.abs(Y), 4.0 ** 3 * 1e-6
    pr = np.array(S.wheel_profile())
    order = np.argsort(pr[3:, 1])
    ball = r < np.where(ay < S.WHEEL_IN, S.BELT_R, np.interp(ay, pr[3:, 1][order], pr[3:, 0][order]))
    sweep = np.zeros_like(ball)
    for sg in (1, -1):                                             # arm strip and the tips' ring over the travel
        px, a = sg * S.PIVOT_X, np.degrees(np.arctan2(Z, sg * (X - sg * S.PIVOT_X)))
        d = np.hypot(X - px, Z)
        t = (a > S.MIN_DEG) & (a < S.STOW_DEG)
        sweep |= t & (d < S.ARM_L) & (sg * Y > S.ARM_Y[0]) & (sg * Y < S.ARM_Y[1])
        sweep |= t & (np.abs(d - S.ARM_L) < S.TIP_R) & (sg * Y > S.TIP_Y[1] - 14) & (sg * Y < 60)
    lim = np.interp(ay, [q[0] for q in I.POD_R1], [q[1] for q in I.POD_R1])
    pods = (ay > I.POD_Y[0]) & (ay < I.POD_Y[1]) & (r > I.POD_R0) & (r < lim)
    region = {"centre": ball & (ay <= 65) & ~sweep, "bowls": ball & pods, "wheels": ball & (ay > 65) & ~pods, "arm sweep": ball & (ay <= 65) & sweep}
    print(f"{'region':10s} {'volume l':>9s} {'filled l':>9s}  share")
    out = {}
    for k, m in region.items():
        v, f = m.sum() * L, (m & (occ > 0)).sum() * L
        out[k] = f / v
        print(f"{k:10s} {v:9.1f} {f:9.1f}  {100 * f / v:4.0f} %")
    # stationary space: what it is used for. Gap: a ball of 24 mm diameter does not fit, so nothing more goes in there
    use = (region["centre"] & (Z > BELLY)) | region["bowls"]
    belly, bay = (c & use & (occ == 0) for c in cargo_space(X, Y, Z))
    cargo = belly | bay
    solid = use & (occ > 0)
    free = use & ~solid & ~cargo
    far = edt(np.pad(free, 1))[1:-1, 1:-1, 1:-1] * 4.0 > 12
    wide = free & (edt(np.pad(~far, 1, constant_values=True))[1:-1, 1:-1, 1:-1] * 4.0 <= 12)
    shares = {"parts": solid, "gaps under 24 mm": free & ~wide, "cargo": cargo, "unused": wide}
    print(f"stationary space without arm sweep and ground clearance: {use.sum() * L:.1f} l")
    for k, m in shares.items():
        print(f"  {k:18s} {m.sum() * L:5.1f} l  {100 * m.sum() / use.sum():3.0f} %")
    out = 100 * (1 - wide.sum() / use.sum())
    print(f"cargo: two drawers {belly.sum() * L:.2f} l, rear bay {bay.sum() * L:.2f} l")
    top = sorted(((occ == n).sum() * L, p.name) for n, p in enumerate(body, 1))[::-1][:15]
    print("largest:", ", ".join(f"{n} {v:.2f}" for v, n in top))
    os.makedirs(OUT, exist_ok=True)
    json.dump({"packing_pct": round(out, 1), "cargo_l": round(float(cargo.sum() * L), 2)}, open(os.path.join(OUT, "score_packing.json"), "w"))


if __name__ == "__main__":
    test()
    main()
