"""Picture without a shape: whatever is visible, stands higher than 20 mm above the ground or hangs lower than 0.80 m, and lies within reach of the robot, needs a
collision shape. The other direction (a shape without a picture) is part 4 of check_overlap.py.

    <system python> check_reach.py [out/visible.npz]        after export_visible.py; exit code 1 if something has none

Where the robot gets to: every place of square, quarter and hall that is connected with the start by steps of at most 0.205 m, with room for a body of 0.25 m radius;
REACH from there. The visible surfaces are sampled (one point per 2 cm2); a point counts when it is more than 20 mm outside every shape. Points next to each other
make one place."""
import json
import os
import sys

import numpy as np
from scipy import ndimage as ndi
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "autonomy")]
import campus as C  # noqa: E402
import layout as L  # noqa: E402
import quarterworld as QW  # noqa: E402

LOW, HIGH, OUT, REACH, BODY, STEP = 0.02, 0.80, 0.02, 0.90, 0.25, 0.205
# What may be there without a shape, and why. Everything else that turns up is a fault.
SOFT = {}


def sdf(X, G):
    """Distance of every point to the nearest shape (negative inside), 9 beyond 0.1 m."""
    k = np.argsort(X[:, 0])
    Y, best = X[k], np.full(len(X), 9.0)
    for p, R, r, s, t in G:
        i, j = np.searchsorted(Y[:, 0], (p[0] - r[0] - 0.1, p[0] + r[0] + 0.1))
        if i == j:
            continue
        m = i + np.flatnonzero((np.abs(Y[i:j, 1:] - p[1:]) < r[1:] + 0.1).all(1))
        if not len(m):
            continue
        q = (Y[m] - p) @ R
        if t in ("box", "cylinder"):
            e = np.abs(q) - s if t == "box" else np.stack([np.hypot(q[:, 0], q[:, 1]) - s[0], np.abs(q[:, 2]) - s[1]], 1)
            d = np.linalg.norm(np.maximum(e, 0), axis=1) + np.minimum(e.max(1), 0)
        else:
            z = np.clip(q[:, 2], -s[1], s[1]) if t == "capsule" else 0 * q[:, 2]
            d = np.linalg.norm(q - np.stack([0 * z, 0 * z, z], 1), axis=1) - s[0]
        best[m] = np.minimum(best[m], d)
    out = np.empty(len(X))
    out[k] = best
    return out


def places(W, solid, c=0.04):
    """(distance of every cell to the nearest place where the robot can stand, cell)."""
    n = int(round(c / QW.D))
    H = W.H[:W.H.shape[0] // n * n, :W.H.shape[1] // n * n].reshape(W.H.shape[0] // n, n, W.H.shape[1] // n, n)
    low, lo = H.max((1, 3)), H.min((1, 3))
    occ = lo < -0.5
    e = int(round(1.5 / c))                                   # the edge of the world is no way round the end of a wall
    occ[:e] = occ[-e:] = True
    occ[:, :e] = occ[:, -e:] = True
    for g in solid:
        w, x, y = W._window(g, occ.shape, c)
        if x.size:
            k, z, b = QW.top(g, x, y, c / 2)
            occ[w] |= k & (z > low[w] + STEP) & (b < low[w] + 0.64)
    free = ndi.distance_transform_edt(~np.pad(occ, 1, constant_values=True))[1:-1, 1:-1] * c > BODY
    a = np.arange(free.size).reshape(free.shape)
    I, J = [], []
    for u, v in ((np.s_[:, :-1], np.s_[:, 1:]), (np.s_[:-1], np.s_[1:])):
        m = free[u] & free[v] & (np.abs(low[u] - low[v]) < STEP)
        I.append(a[u][m])
        J.append(a[v][m])
    I, J = np.concatenate(I), np.concatenate(J)
    _, lab = connected_components(coo_matrix((np.ones(len(I), np.int8), (I, J)), (free.size, free.size)), directed=False)
    i, j = int((L.START[1] - W.o[1]) / c), int((L.START[0] - W.o[0]) / c)
    ok = (lab.reshape(free.shape) == lab[a[i, j]]) & free
    assert ok.sum() > 1000, "the start is not free"
    print(f"places      the robot gets to {ok.sum() * c * c:.0f} m2 of {(~occ).sum() * c * c:.0f} m2 ground, reach {REACH} m, {len(solid)} shapes that are not ground")
    return ndi.distance_transform_edt(~ok) * c, c


def main(path=os.path.join(HERE, "out", "visible.npz")):
    W = QW.Quarter((L.START[0], L.START[1]), 0.0)
    D, c = places(W, [g for g in W.G if g["name"] not in W.ground_names])
    G = []
    for g in W.G:
        R, s = L._mat(C.quat(g)), np.array(g["size"], float)
        r = np.abs(R) @ s if g["type"] == "box" else np.full(3, s.sum())
        G.append((np.array(g["pos"], float), R, r, s, g["type"]))
    Z = np.load(path)
    soft, rows, total = set(map(str, Z["soft"])), [], 0
    F = np.pad(D, 1, constant_values=99.0)                     # beyond the map: out of reach
    at = lambda X: F[tuple(np.clip(np.floor((X[:, i] - W.o[1 - i]) / c).astype(int) + 1, 0, F.shape[1 - i] - 1) for i in (1, 0))]                          # noqa: E731
    h = W.q["heightfield"]
    park = lambda X: ndi.map_coordinates(W.park, [(X[:, 0] - h["x0"]) / h["d"], (X[:, 1] - h["y0"]) / h["d"]], order=1, cval=-9.0) - X[:, 2]              # noqa: E731
    for n in map(str, Z["names"]):
        v, f = Z[n + "|v"].astype(float), Z[n + "|f"]
        t = v[f]
        half, mid = np.linalg.norm(t.max(1) - t.min(1), axis=1) / 2, t.mean(1)
        k = at(mid) < REACH + half
        if not k.any():
            continue
        t = t[k]
        r = np.random.default_rng(sum(map(ord, n)))
        m = np.clip(np.ceil(np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) / 2 / 2e-4), 1, 20000).astype(int)
        for q in np.array_split(np.arange(len(t)), int(m.sum() // 3000000) + 1):
            o = np.repeat(q, m[q])
            X = np.einsum("nk,nkc->nc", r.dirichlet((1, 1, 1), len(o)), t[o])
            X = X[at(X) < REACH]
            h = X[:, 2] - W.ground(X[:, 0], X[:, 1])
            X = X[(h > LOW) & (h < HIGH)]
            total += len(X)
            if not len(X):
                continue
            d = np.minimum(sdf(X, G), np.maximum(-park(X), 0))
            X, d = X[d > OUT], d[d > OUT]
            if not len(X):
                continue
            P = cKDTree(X).query_pairs(0.05, output_type="ndarray") if len(X) < 60000 else np.zeros((0, 2), int)
            _, lab = connected_components(coo_matrix((np.ones(len(P), np.int8), (P[:, 0], P[:, 1])), (len(X), len(X))), directed=False) if len(P) or len(X) < 60000 else (1, np.zeros(len(X), int))
            for i in np.unique(lab):
                p = X[lab == i]
                h = p[:, 2] - W.ground(p[:, 0], p[:, 1])
                rows.append((n, len(p), (p.min(0) + p.max(0)) / 2, np.ptp(p, axis=0), h.min(), h.max(), float(np.minimum(d[lab == i], 0.1).max()), float(at(p).min())))
    why = lambda n: next((w for k, w in SOFT.items() if n.startswith(k)), "gives way: leaves, stalks, litter" if n in soft else None)          # noqa: E731
    bad = [q for q in rows if why(q[0]) is None]
    print(f"picture without a shape: {total} points of visible surface between {1e3 * LOW:.0f} and {1e3 * HIGH:.0f} mm above the ground within reach")
    for w in sorted({why(q[0]) for q in rows if why(q[0])}):
        N = sorted({q[0] for q in rows if why(q[0]) == w})
        print(f"  named: {w}: {len(N)} objects: {', '.join(N[:14])}{' ...' if len(N) > 14 else ''}")
    for n in sorted({q[0] for q in bad}, key=lambda n: -sum(q[1] for q in bad if q[0] == n)):
        Q = sorted((q for q in bad if q[0] == n), key=lambda q: -q[1])
        print(f"  {n}: {len(Q)} places")
        for _, k, m, e, a, b, d, x in Q[:4]:
            print(f"      {k} points at {m.round(2).tolist()}, size mm {(1e3 * e).round().astype(int).tolist()}, {1e3 * a:.0f} to {1e3 * b:.0f} mm high, out by {1e3 * d:.0f}{'+' if d >= 0.1 else ''}, {x:.2f} m from the robot's place")
    print("RESULT", "PASS" if not bad else "FAIL", f"{len({q[0] for q in bad})} objects without a shape")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
