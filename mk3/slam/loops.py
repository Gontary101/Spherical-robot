"""Recognising a place seen before, in either direction and wherever the robot thinks it is.

The way is cut into pieces of about PIECE m; the keyframes of each are laid together in the frame of its middle keyframe (level, heading only). Seen from above, a cell of a piece is
    upright  a wall, post, tree, car: points of one scan more than 0.2 m apart in height stand in it
    free     only flat ground was seen there
Two pieces fit where upright meets upright AND nowhere upright meets free. The second half is what tells similar streets apart: rows of equal houses agree in their walls and betray
themselves by what stands in the one and not in the other. The fit is looked for over all shifts and headings (FFT), so nothing is missed and the second-best place is known too.
A place is taken only if it fits well, clearly better than any other place, and is confirmed by registration of the points themselves."""
import math

import numba as nb
import numpy as np
import scipy.fft as fft
import small_gicp
from scipy import ndimage as ndi

CELL, HALF, TURN = 0.25, 12.0, 3.0                                 # m, m, deg
N = int(2 * HALF / CELL)
PIECE, STEP = 10.0, 5.0                                            # m of way in a piece; from one piece to the next


@nb.njit(cache=True)
def votes(x, V, F):
    """Adds one scan (points in the frame of the piece): one vote per cell, upright or free."""
    n = V.shape[0]
    lo, hi, c = np.full((n, n), 1e9), np.full((n, n), -1e9), np.zeros((n, n), np.int32)
    for k in range(len(x)):
        i, j = int(math.floor((x[k, 1] + HALF) / CELL)), int(math.floor((x[k, 0] + HALF) / CELL))
        if 0 <= i < n and 0 <= j < n:
            lo[i, j], hi[i, j] = min(lo[i, j], x[k, 2]), max(hi[i, j], x[k, 2])
            c[i, j] += 1
    for i in range(n):
        for j in range(n):
            if c[i, j] >= 2:
                if hi[i, j] - lo[i, j] > 0.2:
                    V[i, j] += 1
                elif hi[i, j] - lo[i, j] < 0.08:
                    F[i, j] += 1


def flat(T):
    """Place and heading of a pose: the level frame a piece lives in."""
    a = math.atan2(T[1, 0], T[0, 0])
    A = np.eye(4)
    A[:2, :2], A[:3, 3] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]], T[:3, 3]
    return A


def inv(T):
    A = np.eye(4)
    A[:3, :3], A[:3, 3] = T[:3, :3].T, -T[:3, :3].T @ T[:3, 3]
    return A


VOXEL = 0.15
EYE_Z = 0.376                     # m, Mk3 deployed optical centre relative to body (spec.py)


def observed_side(cloud, tree, scans, eyes):
    """Orient the arbitrary PCA signs towards the sensors that saw each patch.
    One vote per contributing scan. Abstain on mixed evidence and grazing views."""
    z, n = cloud.points()[:, :3], cloud.normals()[:, :3]
    votes, count = np.zeros(len(z), int), np.zeros(len(z), int)
    for scan, eye in zip(scans, eyes):
        if not len(scan):
            continue
        j, d2 = map(np.asarray, tree.batch_nearest_neighbor_search(scan))
        # A centroid can be up to a voxel diagonal from its contributing points.
        k = np.unique(j[(j >= 0) & (d2 <= 3 * VOXEL ** 2)])
        side = np.einsum("ij,ij->i", n[k], eye - z[k])
        votes[k] += np.where(np.abs(side) > 2 * VOXEL, np.sign(side), 0).astype(int)
        count[k] += 1
    return np.where(4 * np.abs(votes) >= 3 * count, np.sign(votes), 0).astype(np.int8)


class Piece:
    def __init__(self, T, X, mid, at):
        """T: poses of the keyframes, X: their points (body frame), mid: which of them carries the piece, at: way driven until there (m)."""
        self.mid, self.at, A = mid, at, inv(flat(T[mid]))
        self.seen = at, at                                         # way driven at its first and last keyframe (slam.py sets it)
        self.B = A @ T[mid]                                        # the middle keyframe in the piece
        V, F, P = np.zeros((N, N), np.int32), np.zeros((N, N), np.int32), []
        eyes = []
        for t, x in zip(T, X):
            B = A @ t
            eyes.append(B[:3, 3] + EYE_Z * B[:3, 2])
            y = x.astype(np.float64) @ B[:3, :3].T + B[:3, 3]
            votes(y, V, F)
            P.append(y[(np.abs(y[:, :2]) < HALF).all(1)])
        self.up = (V >= 1) & (2 * V >= F)                          # (who walks by has the votes against him)
        self.wide = ndi.binary_dilation(self.up, np.ones((3, 3)))
        self.free = (F >= 1) & ~self.wide & (V == 0)
        self.cloud, self.tree = small_gicp.preprocess_points(np.concatenate(P), VOXEL, 12)
        self.side = observed_side(self.cloud, self.tree, P, eyes)
        self.thin, self.thin_tree = small_gicp.preprocess_points(np.asarray(self.cloud.points())[:, :3], 0.3, 12)
        c = lambda m: (np.argwhere(m)[:, ::-1] + 0.5) * CELL - HALF  # noqa: E731
        self.cu, self.cf = c(self.up), c(self.free)
        self.hat = [fft.rfft2(m.astype(np.float32), (2 * N, 2 * N)) for m in (self.wide, self.free, self.up)]
        self.rot = {}

    def turned(self, headings):
        """Transforms of the upright and free cells turned by these headings (numbers of steps of TURN); each is made once."""
        new = [h for h in headings if h not in self.rot]
        if new:
            im = np.zeros((len(new), 2, N, N), np.float32)
            for o, h in zip(im, new):
                a = math.radians(h * TURN)
                R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
                for m, c in zip(o, (self.cu, self.cf)):
                    k = np.floor((c @ R.T + HALF) / CELL).astype(int)
                    k = k[((k >= 0) & (k < N)).all(1)]
                    m[k[:, 1], k[:, 0]] = 1
            self.rot.update(zip(new, np.conj(fft.rfft2(im, (2 * N, 2 * N), axes=(2, 3)))))
        return np.stack([self.rot[h] for h in headings])


def halves(p):
    """A piece on cells twice as large, for the first look: transforms of upright (one cell wider), free and upright."""
    if not hasattr(p, "half"):
        up, free = [m.reshape(N // 2, 2, N // 2, 2) for m in (p.up, p.free)]
        up = up.any((1, 3))
        free = (free.sum((1, 3)) >= 3) & ~up
        p.half = [fft.rfft2(m.astype(np.float32), (N, N)) for m in (ndi.binary_dilation(up, np.ones((3, 3))), free & ~ndi.binary_dilation(up), up)]
        i = lambda m: (np.argwhere(m)[:, ::-1] + 0.5) * 2 * CELL - HALF  # noqa: E731
        p.hu, p.hf = i(up), i(free)
    return p.half


def anywhere(q, t, best):
    """First look over all headings (every 6 deg) and shifts on the large cells, then `fit` around the best places."""
    halves(q)
    T, m = halves(t), N // 2
    if getattr(q, "hrot", None) is None:
        im = np.zeros((60, 2, m, m), np.float32)
        for o, a in zip(im, np.radians(np.arange(0, 360, 6.0))):
            R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
            for g, c in zip(o, (q.hu, q.hf)):
                k = np.floor((c @ R.T + HALF) / (2 * CELL)).astype(int)
                k = k[((k >= 0) & (k < m)).all(1)]
                g[k[:, 1], k[:, 0]] = 1
        q.hrot = np.conj(fft.rfft2(im, (N, N), axes=(2, 3)))
    A = fft.irfft2(q.hrot[:, 0] * T[0], (N, N), axes=(1, 2))
    C = fft.irfft2(q.hrot[:, 0] * T[1] + q.hrot[:, 1] * T[2], (N, N), axes=(1, 2))
    S = A / (A + C + 15.0)
    S[A < 12] = 0
    s, h, out = np.fft.fftfreq(N, 1 / N) * 2 * CELL, np.radians(np.arange(0, 360, 6.0)), []
    for _ in range(best + 5):
        k, i, j = np.unravel_index(np.argmax(S), S.shape)
        if S[k, i, j] <= 0:
            break
        out += fit(q, t, (s[j], s[i], h[k], 1.1, math.radians(6)), 1)
        S = S * ((np.abs(np.angle(np.exp(1j * (h - h[k])))) > math.radians(20))[:, None, None] | ((s[None, :] - s[j]) ** 2 + (s[:, None] - s[i]) ** 2 > 1.0)[None])
    some = []
    for x in sorted(out, reverse=True):
        if all(math.hypot(x[1] - y[1], x[2] - y[2]) > 1.0 or abs(math.remainder(x[3] - y[3], 2 * math.pi)) > math.radians(20) for y in some):
            some.append(x)
    return some[:best]


def fit(q, t, near=None, best=3):
    """Places where piece q fits into piece t: list of (score, x, y, heading, upright cells that agree, cells against it), best first.
    near = (x, y, heading, r, dh): only within r metres and dh radians of that; None: anywhere."""
    if near is None:
        return anywhere(q, t, best)
    n = np.arange(int(round(360 / TURN)))
    h = np.radians(n * TURN)
    x, y, a, r, dh = near
    k = np.abs(np.angle(np.exp(1j * (h - a)))) <= dh + math.radians(TURN) / 2
    n, h = n[k], h[k]
    Q = q.turned(n.tolist())
    A = fft.irfft2(Q[:, 0] * t.hat[0], (2 * N, 2 * N), axes=(1, 2))
    C = fft.irfft2(Q[:, 0] * t.hat[1] + Q[:, 1] * t.hat[2], (2 * N, 2 * N), axes=(1, 2))
    S = A / (A + C + 40.0)
    s = np.fft.fftfreq(2 * N, 1 / (2 * N)) * CELL
    S = S * ((s[None, :] - x) ** 2 + (s[:, None] - y) ** 2 < r * r)
    S[A < 40] = 0
    out = []
    for _ in range(best):
        k, i, j = np.unravel_index(np.argmax(S), S.shape)
        if S[k, i, j] <= 0:
            break
        out.append((float(S[k, i, j]), s[j], s[i], h[k], float(A[k, i, j]), float(C[k, i, j])))
        far = (np.abs(np.angle(np.exp(1j * (h - h[k])))) > math.radians(20))[:, None, None] | ((s[None, :] - s[j]) ** 2 + (s[:, None] - s[i]) ** 2 > 1.0)[None]
        S = S * far
    return out


def lowest(z):
    """Lowest point of every cell of half a metre."""
    k = np.floor((z[:, :2] + HALF) / 0.5).astype(np.int64) @ [1, 4096]
    o = np.lexsort((z[:, 2], k))
    first = np.r_[True, np.diff(k[o]) > 0]
    return dict(zip(k[o][first].tolist(), z[o, 2][first].tolist()))


def neighbours(q, t, M):
    """The original upright-point denominator and nearest hits used by register."""
    n = q.cloud.normals()[:, :3]
    c = q.cloud.points()[:, :3] @ M[:3, :3].T + M[:3, 3]
    w = (np.abs(n[:, 2]) < 0.5) & (np.abs(c[:, :2]) < HALF).all(1)
    if w.sum() < 100:
        return None
    seen = t.up | t.free
    ij = np.floor((c[w][:, :2] + HALF) / CELL).astype(int).clip(0, N - 1)
    known = seen[ij[:, 1], ij[:, 0]]                               # only where t has looked at all
    if known.sum() < 80:
        return None
    i = np.flatnonzero(w)[known]
    j, d2 = map(np.asarray, t.tree.batch_nearest_neighbor_search(c[i]))
    return i, j, d2


def checked_hits(q, t, M):
    """A close hit on the back of an upright surface cannot support the loop."""
    i, j, d2 = neighbours(q, t, M)
    a = q.cloud.normals()[i, :3] @ M[:3, :3].T
    b = t.cloud.normals()[j, :3]
    dot = np.einsum("ij,ij->i", a, b) * q.side[i] * t.side[j]
    close = (j >= 0) & (d2 < 0.12 ** 2)
    opposed = close & (np.abs(b[:, 2]) < .5) & (dot < -.5)
    return i, j, close, opposed


def register(q, t, x, y, a):
    """Registration of the points from there. Returns the movement q -> t, its information, and how well it fits at the end: score as in fit, share of q's upright points with a neighbour
    of t within 0.12 m."""
    M = np.eye(4)
    M[:2, :2], M[:2, 3] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]], (x, y)
    P, R = q.cloud.points()[:, :3], t.cloud.points()[:, :3]
    c = P @ M[:3, :3].T + M[:3, 3]                                 # height: middle difference of the ground around common cells
    u, v = lowest(c), lowest(R)
    d = [v[i] - u[i] for i in u if i in v]
    if len(d) < 20:
        return None
    M[2, 3] = np.median(d)
    for c, tree, r in ((t.thin, t.thin_tree, 0.8), (t.cloud, t.tree, 0.3)):        # the right place is found within 3 to 6 steps; a wrong one wanders for as long as it is let (measured: 95 % of the time)
        m = small_gicp.align(c, q.thin, tree, M, registration_type="GICP", max_correspondence_distance=r, max_iterations=10)
        M = m.T_target_source
    pairs = neighbours(q, t, M)
    if pairs is None:
        return None
    d2 = pairs[2]
    share = float((d2 < 0.12 ** 2).mean())
    e = [np.floor((z @ M[:2, :2].T + M[:2, 3] + HALF) / CELL).astype(int) for z in (q.cu, q.cf)]
    e = [z[((z >= 0) & (z < N)).all(1)] for z in e]
    A, C = t.wide[e[0][:, 1], e[0][:, 0]].sum(), t.free[e[0][:, 1], e[0][:, 0]].sum() + t.up[e[1][:, 1], e[1][:, 0]].sum()
    return M, m.H, float(A / (A + C + 40.0)), share, int(A), int(C)


def pieces(T, X, way, size=PIECE, step=STEP):
    """T: poses of the keyframes, X: list of their points, way: metres driven at each."""
    out, s = [], way[0] + size / 2
    while s < way[-1]:
        k = np.flatnonzero(np.abs(way - s) <= size / 2)
        if len(k) > 0.5 * size:
            m = k[np.argmin(np.abs(way[k] - s))]
            p = Piece([T[i] for i in k], [X[i] for i in k], int(np.flatnonzero(k == m)[0]), float(way[m]))
            p.key = int(m)
            out.append(p)
        s += step
    return out
