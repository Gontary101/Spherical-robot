"""Streets that look alike, for counting false loops.   alike.py <folder> <things per 10 m of street> <rate of the odometry error> <seed>
Four parallel streets of 64 m, built from the SAME house eight times on both sides: 8 m wide, door set back, bollard every 2 m, tree every 8 m, all at the same places in every street.
Only `things` differ: bins, planters, parked cars, boxes (0.3 to 2 m) at random places along the house fronts. 0 things: the streets are exact copies.
The robot drives up one street and down the next and then the first two again. Scans: the rays of recorded Mid-360 scans (r0a), cast on boxes, cylinders and the ground, 2 cm noise.
Odometry: the truth with slam.worsen's errors. Written as from odom.py with kf (out.npz), and the truth for score.py. A scene drawn by me, not a real street."""
import math
import os
import sys

import numba as nb
import numpy as np

HOUSE, LONG, WIDE, APART = 8.0, 8, 8.0, 30.0


def town(things, seed):
    """Boxes (x0, y0, z0, x1, y1, z1) and cylinders (x, y, r, height). Streets run along y, at x = 0, APART, ..."""
    r, B, C = np.random.default_rng((seed, 5)), [], []
    for k in range(4):
        x = k * APART
        for s in (-1, 1):
            a, b = x + s * WIDE / 2, x + s * (WIDE / 2 + 4)
            for h in range(LONG):
                y = h * HOUSE
                for u, v, w in ((0.0, 3.0, 0.0), (3.0, 4.2, 0.35), (4.2, 8.0, 0.0)):        # front, door set back, front
                    B.append((min(a + s * w, b), y + u, 0, max(a + s * w, b), y + v, 9))
                C.append((a - s * 1.6, y + 6.0, 0.12, 6))
                C += [(a - s * 1.2, y + 2 * i + 1.0, 0.05, 0.9) for i in range(4)]
            for _ in range(r.poisson(things * LONG * HOUSE / 20)):
                l, w, h = r.uniform(0.3, 2.0), r.uniform(0.3, 0.9), r.uniform(0.4, 1.6)
                y, d = r.uniform(0, LONG * HOUSE - 2), r.uniform(0.0, 0.3)
                p, q = a - s * d, a - s * (d + w)
                B.append((min(p, q), y, 0, max(p, q), y + l, h))
    e = LONG * HOUSE
    B += [(-12, -11, 0, 3 * APART + 12, -10, 9), (-12, e + 10, 0, 3 * APART + 12, e + 11, 9)]                       # what closes the cross streets
    return np.array(B, float), np.array(C, float)


@nb.njit(cache=True)
def cast(o, D, B, C):
    """Length of every ray from o along D (rows) to the first thing."""
    out = np.full(len(D), 40.0)
    for k in range(len(D)):
        d, t = D[k], 40.0
        if d[2] < -1e-6:
            t = min(t, -o[2] / d[2])
        for b in B:
            lo, hi = 0.0, t
            for i in range(3):
                if abs(d[i]) < 1e-9:
                    if o[i] < b[i] or o[i] > b[3 + i]:
                        hi = -1.0
                    continue
                u, v = (b[i] - o[i]) / d[i], (b[3 + i] - o[i]) / d[i]
                lo, hi = max(lo, min(u, v)), min(hi, max(u, v))
                if lo > hi:
                    break
            if lo <= hi and lo > 0:
                t = lo
        a = d[0] * d[0] + d[1] * d[1]
        for c in C:
            x, y = o[0] - c[0], o[1] - c[1]
            h, q = x * d[0] + y * d[1], x * x + y * y - c[2] * c[2]
            w = h * h - a * q
            if w > 0:
                u = (-h - math.sqrt(w)) / a
                if 0 < u < t and 0 <= o[2] + u * d[2] <= c[3]:
                    t = u
        out[k] = t
    return out


def way(seed):
    """Poses of the body every 0.4 m or 15 deg: up street 0, down 1, up 2, down 3, then back to street 0 and 1 again, in both directions by turns."""
    r = np.random.default_rng((seed, 6))
    e, P = LONG * HOUSE, []
    corners = [(0, -5), (0, e + 5), (1, e + 5), (1, -5), (2, -5), (2, e + 5), (3, e + 5), (3, -5), (0, -5), (0, e + 5), (1, e + 5), (1, -5), (0, -5)]
    if seed % 2:
        corners = corners[:8] + [(1, -5), (1, e + 5), (0, e + 5), (0, -5), (1, -5)]                                     # the second time the other way round
    c = np.array([(k * APART, y) for k, y in corners], float)
    side, h = r.uniform(-1.2, 1.2, len(c)), None
    for i, (a, b) in enumerate(zip(c, c[1:])):
        d = (b - a) / np.linalg.norm(b - a)
        g, n = math.atan2(d[1], d[0]), np.array([-d[1], d[0]])
        if h is not None:
            w = math.atan2(math.sin(g - h), math.cos(g - h))
            P += [(*P[-1][:2], h + w * u) for u in np.arange(1, 7) / 6]
        P += [(*(a + d * s + n * side[i] * min(1, s / 5, (np.linalg.norm(b - a) - s) / 5)), g) for s in np.arange(0, np.linalg.norm(b - a), 0.4)]
        h = g
    T = np.tile(np.eye(4), (len(P), 1, 1))
    for t, (x, y, g) in zip(T, P):
        t[:2, :2], t[:3, 3] = [[math.cos(g), -math.sin(g)], [math.sin(g), math.cos(g)]], (x, y, 0.3145)
    return T


def main():
    from data import Log
    from slam import worsen
    folder, things, rate, seed = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
    log = Log(os.environ.get("RAYS", "data/r0a"))
    eye = log.T_bl[:3, 3]
    rays = [(lambda v: v / np.linalg.norm(v, axis=1)[:, None])(log.body(k)[0] - eye) for k in range(0, len(log), max(1, len(log) // 40))]
    r, (B, C), T, X = np.random.default_rng((seed, 7)), town(things, seed), way(seed), []
    for k, G in enumerate(T):
        d = rays[int(r.integers(len(rays)))]
        o = G[:3, :3] @ eye + G[:3, 3]
        near = B[(B[:, 0] < o[0] + 40) & (B[:, 3] > o[0] - 40) & (B[:, 1] < o[1] + 40) & (B[:, 4] > o[1] - 40)]
        t = cast(o, d @ G[:3, :3].T, near, C[np.hypot(C[:, 0] - o[0], C[:, 1] - o[1]) < 40])
        t += r.normal(0, 0.02, len(t))
        x = (d * t[:, None] + eye)[(t > 0.3) & (t < 39)]
        X.append(x[np.unique(np.floor(x / 0.12).astype(np.int64) @ [1, 4096, 4096 ** 2], return_index=True)[1]].astype(np.float32))
    os.makedirs(folder, exist_ok=True)
    t = 0.1 * np.arange(len(T))
    q = [math.atan2(G[1, 0], G[0, 0]) / 2 for G in T]
    np.save(os.path.join(folder, "truth_body.npy"), np.array([(s, *G[:3, 3], math.cos(a), 0, 0, math.sin(a)) for s, G, a in zip(t, T, q)]))
    np.savez_compressed(os.path.join(folder, "out.npz"), t=t, T=worsen(T, rate, seed), kf=np.arange(len(T)), kf_n=[len(x) for x in X], kf_x=np.concatenate(X))


if __name__ == "__main__":
    main()
