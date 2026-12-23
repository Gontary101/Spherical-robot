"""Returns from below the floor (dust, reflections) against true holes: what fast.through_floor drops, and what the elevation map makes of it.
python3 tools/floortest.py      exit code 1 if dust makes holes in the floor, or a floor that has gone stays in the map longer than it would without the rule"""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np
import fast
import perception as pc

EYE, B = 0.67, 99.0
HOLES = {"flat": None, "edge, 1 m deep": (((1.0, B), (-B, B)), 1.0), "edge, 0.15 m deep": (((1.0, B), (-B, B)), 0.15), "trench 0.6 m": (((1.0, 1.6), (-B, B)), 0.4),
         "slot 0.3 m": (((1.0, 1.3), (-B, B)), 1.0), "hole 0.3 x 0.3 m": (((1.0, 1.3), (-0.15, 0.15)), 1.0)}


def scan(rg, hole, N=20000, dust=0.03):
    """Points relative to the axle's foot, whether dust, whether truly from inside the hole."""
    az, el = rg.uniform(-np.pi, np.pi, N), np.radians(rg.uniform(-52, 7, N))
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
    r, f, o = np.full(N, 99.0), d[:, 2] < -0.02, np.array([0, 0, EYE])
    r[f] = -EYE / d[f, 2]
    inside = np.zeros(N, bool)
    if hole is not None:
        box, deep = hole
        P = o + d * r[:, None]
        inside = f & np.all([(P[:, k] > box[k][0]) & (P[:, k] < box[k][1]) for k in (0, 1)], 0)
        t = (-EYE - deep) / np.minimum(d[:, 2], -1e-9)              # the first of bottom and walls
        for k in (0, 1):
            t = np.minimum(t, np.where(d[:, k] > 0, box[k][1], box[k][0]) / np.where(d[:, k] == 0, 1e-9, d[:, k]))
        r[inside] = t[inside]
    r += rg.normal(0, 0.02, N)
    s = rg.random(N) < dust
    r[s] = rg.uniform(0.3, 3.0, s.sum())
    ok = r < 20
    P = (o + d * r[:, None])[ok]
    return P, s[ok], (inside[ok] & ~s[ok] & (P[:, 2] < -0.10))


def main():
    bad, old = [], []
    for name, hole in HOLES.items():
        row = []
        for rule in (True, False):                                  # the map drives on with the floor whole for 3 s, then the hole opens
            rg, m, keep = np.random.default_rng(1), pc.ElevationMap(np.zeros(2)), pc.through_floor
            lost = np.zeros(2, int)

            def tf(o, E, *a):
                q = keep(o, E, *a)
                deep = E[:, 2] < -0.10
                lost[:] += [int((q & deep).sum()), int(deep.sum())]
                return q if rule else np.zeros(len(E), bool)
            pc.through_floor = tf
            gone, wrong = None, 0
            for k in range(80):
                P, s, H = scan(rg, hole if k >= 30 else None)
                if k == 30:
                    lost[:] = 0
                m.update(0.1 * k, np.array([0, 0, pc.AXLE]), np.eye(3), np.array([0, 0, EYE - pc.AXLE]), P - [0, 0, pc.AXLE], np.zeros((0, 3)))
                a = (np.arange(-40, 40) + 0.5) * pc.CELL
                X, Y = np.meshgrid(a, a)
                i, j = m.idx(X.ravel(), Y.ravel())
                h, r = m.h[i, j].reshape(X.shape), np.hypot(X, Y)
                ring = (r > 0.9) & (r < 1.6)
                if hole is None:
                    wrong += int((np.isnan(h) & ring).sum()) if k >= 30 else 0
                elif k >= 30 and gone is None:
                    box = hole[0]
                    at = ring & (X > box[0][0] + 0.05) & (X < box[0][1] - 0.05) & (Y > box[1][0] + 0.05) & (Y < box[1][1] - 0.05)
                    if (np.abs(h[at]) < 0.05).mean() < 0.1:
                        gone = 0.1 * (k - 30)
            pc.through_floor = keep
            row.append((gone, wrong / 50 / max(ring.sum(), 1), lost.copy()))
        (g1, w1, l1), (g0, w0, _) = row
        if hole is None:
            print("%-18s floor without a height, 0.9 to 1.6 m away: %.2f %% of the cells (without the rule %.2f %%); returns below it dropped %d of %d" % (name, 100 * w1, 100 * w0, *l1), flush=True)
            bad += [name] * int(w1 > 0.002)
        else:
            print("%-18s opens after 3 s: the floor is out of the map after %s s (without the rule %s s)" % (name, "%.1f" % g1 if g1 is not None else "> 5", "%.1f" % g0 if g0 is not None else "> 5"), flush=True)
            bad += [name] * int(g0 is not None and (g1 is None or g1 > g0 + 0.3))
            old += [name] * int(g1 is None and g0 is None)
    if old:
        print("known limit, with the rule and without: where %s opens in a floor already known, the map keeps the floor for more than 5 s" % " or ".join(old))
    print("floortest:", "FAILED " + ", ".join(bad) if bad else "PASS")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
