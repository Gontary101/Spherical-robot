"""How well is the inside of the ball used? Volume by body region and by what fills it, from the finished build.

    python mk3/cad/packing.py            # table and mk3/out/score_packing.json

Regions of the ball (outline S.wheel_profile() turned about the axle): centre |y| <= 65; bowls (stationary, iface.pod_envelope);
arm sweep (must stay empty because the arms pass through it); wheels (hub, disc, shell, tread, cap)."""
import json

import numpy as np

import iface as I
from assemble import build
from base import *


def sample(parts, step=4.0):
    """Occupancy on a grid from the triangulated parts (ray parity along z), so that hollow boxes count as what they hold."""
    import trimesh
    R = S.R_SPHERE
    xs, ys, zs = (np.arange(-R + step / 2, R, step) for _ in range(3))
    occ = np.zeros((len(xs), len(ys), len(zs)), np.int16)
    for n, p in enumerate(parts, 1):
        v, t = p.shape.tessellate(0.3, 0.3)
        m = trimesh.Trimesh([q.toTuple() for q in v], t, process=True)
        lo, hi = m.bounds
        ix, iy = np.where((xs > lo[0]) & (xs < hi[0]))[0], np.where((ys > lo[1]) & (ys < hi[1]))[0]
        if not len(ix) or not len(iy):
            continue
        gx, gy = np.meshgrid(ix, iy, indexing="ij")
        o = np.c_[xs[gx.ravel()] + 1e-3, ys[gy.ravel()] + 1.3e-3, np.full(gx.size, lo[2] - 1.0)]
        loc, ray, _ = m.ray.intersects_location(o, np.tile([0, 0, 1.0], (len(o), 1)), multiple_hits=True)
        for r in np.unique(ray):
            z = np.sort(loc[ray == r, 2])
            for a, b in zip(z[::2], z[1::2]):
                k = (zs > a) & (zs < b)
                occ[gx.ravel()[r], gy.ravel()[r], k] = n
    return xs, ys, zs, occ


def main():
    parts, _, _ = build(verbose=False)
    body = [p for p in parts if p.kind != "fastener"]
    xs, ys, zs, occ = sample(body)
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
    r, ay, L = np.hypot(X, Z), np.abs(Y), (xs[1] - xs[0]) ** 3 * 1e-6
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
    use = region["centre"] | region["bowls"]
    out = 100 * (use & (occ > 0)).sum() / use.sum()
    print(f"usable stationary space filled: {out:.0f} %")
    top = sorted(((occ == n).sum() * L, p.name) for n, p in enumerate(body, 1))[::-1][:15]
    print("largest:", ", ".join(f"{n} {v:.2f}" for v, n in top))
    os.makedirs(OUT, exist_ok=True)
    json.dump({"packing_pct": round(out, 1)}, open(os.path.join(OUT, "score_packing.json"), "w"))


if __name__ == "__main__":
    main()
