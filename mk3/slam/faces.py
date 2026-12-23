"""Voxel map and registration that keep the two faces of a wall apart.

As the voxel map of small_gicp (every cell holds the mean of its points and of their covariances, a point is matched with the cell it falls into), but a cell can hold two such means, one for each side something has
been seen from. A wall of 20 cm seen first from one side and then from the other otherwise pulls the pose over by its thickness: measured 15 to 20 cm within two seconds on coming through a gate.
A point and a cell belong together unless they look in clearly opposite directions (`BACK`). With faces=False the results are those of small_gicp.align (test_slam.py)."""
import math

import numba as nb
import numpy as np

BACK = -0.5                                                        # cosine between the directions two patches face: below that they are two sides of something


@nb.njit(cache=True)
def _find(keys, k):
    """Slot of key k in the open hash table, or the free one where it belongs."""
    m = len(keys) - 1
    i = (k * 0x9E3779B97F4A7C1 >> 17) & m
    while keys[i] != -1 and keys[i] != k:
        i = (i + 1) & m
    return i


@nb.njit(cache=True)
def _key(x, y, z, size):
    return ((int(math.floor(x / size)) & 0xFFFFF) << 40) | ((int(math.floor(y / size)) & 0xFFFFF) << 20) | (int(math.floor(z / size)) & 0xFFFFF)


@nb.njit(cache=True)
def _mul(R, p, t):
    return (R[0, 0] * p[0] + R[0, 1] * p[1] + R[0, 2] * p[2] + t[0], R[1, 0] * p[0] + R[1, 1] * p[1] + R[1, 2] * p[2] + t[1], R[2, 0] * p[0] + R[2, 1] * p[1] + R[2, 2] * p[2] + t[2])


@nb.njit(cache=True)
def _turned(R, C):
    """R C R^T for a symmetric C: 00, 01, 02, 11, 12, 22."""
    a0, a1, a2 = [(R[i, 0] * C[0, 0] + R[i, 1] * C[0, 1] + R[i, 2] * C[0, 2], R[i, 0] * C[0, 1] + R[i, 1] * C[1, 1] + R[i, 2] * C[1, 2], R[i, 0] * C[0, 2] + R[i, 1] * C[1, 2] + R[i, 2] * C[2, 2]) for i in (0, 1, 2)]
    d = lambda a, i: a[0] * R[i, 0] + a[1] * R[i, 1] + a[2] * R[i, 2]  # noqa: E731
    return d(a0, 0), d(a0, 1), d(a0, 2), d(a1, 1), d(a1, 2), d(a2, 2)


@nb.njit(cache=True)
def _insert(keys, V, P, C, D, R, t, size, faces):
    """Adds points P with covariances C and directions D, seen at (R, t). V rows: number, 3 mean, 6 covariance (sums), 3 direction, for the one face and then for the other. Returns new cells."""
    new, o = 0, np.zeros(3)
    for n in range(len(P)):
        p, d, A = _mul(R, P[n], t), _mul(R, D[n], o), _turned(R, C[n])
        i = _find(keys, _key(p[0], p[1], p[2], size))
        if keys[i] == -1:
            keys[i] = _key(p[0], p[1], p[2], size)
            V[i] = 0.0
            new += 1
        v = V[i]
        f = 0
        if faces and v[0] > 0:
            a = d[0] * v[10] + d[1] * v[11] + d[2] * v[12]
            if a < BACK * math.sqrt(v[10] ** 2 + v[11] ** 2 + v[12] ** 2):
                f = 13
        v[f] += 1
        for j in range(3):
            v[f + 1 + j] += p[j]
            v[f + 10 + j] += d[j]
        for j in range(6):
            v[f + 4 + j] += A[j]
    return new


@nb.njit(cache=True)
def _grow(keys, V):
    k, W = np.full(2 * len(keys), -1, np.int64), np.empty((2 * len(keys), V.shape[1]))
    for i in range(len(keys)):
        if keys[i] != -1:
            j = _find(k, keys[i])
            k[j], W[j] = keys[i], V[i]
    return k, W


PARTS = 16                                                         # the points are gone through in so many parts, summed up in their order: the result does not depend on the number of threads


@nb.njit(cache=True)
def _match(keys, V, P, C, D, R, t, size, far, faces, q, M, ok, a0, a1):
    """For the points a0 to a1 the mean each belongs to (q) and the weight matrix (M: 00, 01, 02, 11, 12, 22); ok: has one."""
    o = np.zeros(3)
    for n in range(a0, a1):
        ok[n] = False
        p = _mul(R, P[n], t)
        i = _find(keys, _key(p[0], p[1], p[2], size))
        if keys[i] == -1:
            continue
        v, f = V[i], 0
        if faces:
            d, best = _mul(R, D[n], o), -2.0
            for g in (0, 13):
                if v[g] > 0:
                    a = (d[0] * v[g + 10] + d[1] * v[g + 11] + d[2] * v[g + 12]) / max(math.sqrt(v[g + 10] ** 2 + v[g + 11] ** 2 + v[g + 12] ** 2), 1e-9)
                    if a > best:
                        best, f = a, g
            if best < BACK:
                continue
        w = 1.0 / v[f]
        s = 0.0
        for j in range(3):
            q[n, j] = v[f + 1 + j] * w
            s += (q[n, j] - p[j]) ** 2
        if s > far * far:
            continue
        B = _turned(R, C[n])
        a, b, c, e, g_, h = B[0] + v[f + 4] * w, B[1] + v[f + 5] * w, B[2] + v[f + 6] * w, B[3] + v[f + 7] * w, B[4] + v[f + 8] * w, B[5] + v[f + 9] * w
        A0, A1, A2 = e * h - g_ * g_, c * g_ - b * h, b * g_ - c * e
        u = 1.0 / (a * A0 + b * A1 + c * A2)
        M[n, 0], M[n, 1], M[n, 2], M[n, 3], M[n, 4], M[n, 5] = A0 * u, A1 * u, A2 * u, (a * h - c * c) * u, (b * c - a * g_) * u, (a * e - b * b) * u
        ok[n] = True


@nb.njit(cache=True)
def _sums(P, q, M, ok, R, t, a0, a1, S):
    """Normal equations over the points a0 to a1: S[0] how many, 1 to 6 the vector, 7 to 27 the lower half of the matrix. Movement on the right: J = [R [p]x, -R], so all is done in the body, with N = R^T M R."""
    for n in range(a0, a1):
        if not ok[n]:
            continue
        x, y, z = P[n, 0], P[n, 1], P[n, 2]
        p, m = _mul(R, P[n], t), M[n]
        dx, dy, dz = q[n, 0] - p[0], q[n, 1] - p[1], q[n, 2] - p[2]
        W = _back(R, m)
        e0, e1, e2 = R[0, 0] * dx + R[1, 0] * dy + R[2, 0] * dz, R[0, 1] * dx + R[1, 1] * dy + R[2, 1] * dz, R[0, 2] * dx + R[1, 2] * dy + R[2, 2] * dz
        g0, g1, g2 = W[0] * e0 + W[1] * e1 + W[2] * e2, W[1] * e0 + W[3] * e1 + W[4] * e2, W[2] * e0 + W[4] * e1 + W[5] * e2
        S[0] += 1
        S[1] += -(y * g2 - z * g1)                                 # K^T g = -p x g, and K = [p]x
        S[2] += -(z * g0 - x * g2)
        S[3] += -(x * g1 - y * g0)
        S[4] -= g0
        S[5] -= g1
        S[6] -= g2
        # N K, columns 0 to 2: K = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
        a00, a01, a02 = W[1] * z - W[2] * y, -W[0] * z + W[2] * x, W[0] * y - W[1] * x
        a10, a11, a12 = W[3] * z - W[4] * y, -W[1] * z + W[4] * x, W[1] * y - W[3] * x
        a20, a21, a22 = W[4] * z - W[5] * y, -W[2] * z + W[5] * x, W[2] * y - W[4] * x
        S[7] += z * a10 - y * a20                                  # K^T N K
        S[8] += -z * a00 + x * a20
        S[9] += -z * a01 + x * a21
        S[10] += y * a00 - x * a10
        S[11] += y * a01 - x * a11
        S[12] += y * a02 - x * a12
        for j, v in enumerate((a00, a01, a02, a10, a11, a12, a20, a21, a22)):
            S[13 + j] -= v                                         # lower left: -N K
        for j in range(6):
            S[22 + j] += W[j]


@nb.njit(cache=True)
def _back(R, m):
    """R^T M R for a symmetric M given as 00, 01, 02, 11, 12, 22; the result likewise."""
    a = [(m[0] * R[0, j] + m[1] * R[1, j] + m[2] * R[2, j], m[1] * R[0, j] + m[3] * R[1, j] + m[4] * R[2, j], m[2] * R[0, j] + m[4] * R[1, j] + m[5] * R[2, j]) for j in (0, 1, 2)]
    d = lambda i, j: R[0, i] * a[j][0] + R[1, i] * a[j][1] + R[2, i] * a[j][2]  # noqa: E731
    return d(0, 0), d(0, 1), d(0, 2), d(1, 1), d(1, 2), d(2, 2)


@nb.njit(cache=True, parallel=True)
def _step(keys, V, P, C, D, R, t, size, far, faces, q, M, ok):
    S, n = np.zeros((PARTS, 28)), len(P)
    for k in nb.prange(PARTS):
        a, b = n * k // PARTS, n * (k + 1) // PARTS
        _match(keys, V, P, C, D, R, t, size, far, faces, q, M, ok, a, b)
        _sums(P, q, M, ok, R, t, a, b, S[k])
    for k in range(1, PARTS):
        S[0] += S[k]
    return S[0]


@nb.njit(cache=True, parallel=True)
def _error(P, q, M, ok, R, t):
    e, m_ = np.zeros(PARTS), len(P)
    for k in nb.prange(PARTS):
        s = 0.0
        for n in range(m_ * k // PARTS, m_ * (k + 1) // PARTS):
            if ok[n]:
                p, m = _mul(R, P[n], t), M[n]
                x, y, z = q[n, 0] - p[0], q[n, 1] - p[1], q[n, 2] - p[2]
                s += 0.5 * (m[0] * x * x + m[3] * y * y + m[5] * z * z) + m[1] * x * y + m[2] * x * z + m[4] * y * z
        e[k] = s
    r = 0.0
    for k in range(PARTS):
        r += e[k]
    return r


@nb.njit(cache=True)
def _exp(w):
    a = math.sqrt(w[0] ** 2 + w[1] ** 2 + w[2] ** 2)
    K = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
    if a < 1e-9:
        return np.eye(3) + K, np.eye(3)
    return np.eye(3) + math.sin(a) / a * K + (1 - math.cos(a)) / a ** 2 * K @ K, np.eye(3) + (1 - math.cos(a)) / a ** 2 * K + (a - math.sin(a)) / a ** 3 * K @ K


@nb.njit(cache=True)
def _align(keys, V, P, C, D, R, t, size, far, faces, most, eps_r, eps_t):
    """Levenberg-Marquardt as in small_gicp: movement on the right, order rotation, translation."""
    q, M, ok, lam, done, it = np.zeros((len(P), 3)), np.zeros((len(P), 6)), np.zeros(len(P), np.bool_), 1e-3, False, 0
    H, e, n_in = np.zeros((6, 6)), 0.0, 0
    for it in range(most):
        S = _step(keys, V, P, C, D, R, t, size, far, faces, q, M, ok)
        n_in, b = int(S[0]), S[1:7].copy()
        for i, j, k in ((0, 0, 7), (1, 0, 8), (1, 1, 9), (2, 0, 10), (2, 1, 11), (2, 2, 12), (3, 0, 13), (3, 1, 14), (3, 2, 15), (4, 0, 16), (4, 1, 17), (4, 2, 18), (5, 0, 19), (5, 1, 20), (5, 2, 21), (3, 3, 22), (4, 3, 23), (5, 3, 24), (4, 4, 25), (5, 4, 26), (5, 5, 27)):
            H[i, j] = H[j, i] = S[k]
        e, good = _error(P, q, M, ok, R, t), False
        for _ in range(10):
            d = np.linalg.solve(H + lam * np.eye(6), -b)
            E, U = _exp(d[:3])
            R1, t1 = R @ E, R @ (U @ d[3:]) + t
            if _error(P, q, M, ok, R1, t1) <= e:
                R, t, lam, good = R1, t1, lam / 10, True
                done = math.sqrt((d[:3] ** 2).sum()) <= eps_r and math.sqrt((d[3:] ** 2).sum()) <= eps_t
                break
            lam *= 10
        if done or not good:
            break
    return R, t, H, e, n_in, it, done


class Result:
    def __init__(self, R, t, H, e, n, it, done):
        self.T_target_source, self.H, self.error, self.num_inliers, self.iterations, self.converged = np.eye(4), H, e, n, it, done
        self.T_target_source[:3, :3], self.T_target_source[:3, 3] = R, t


def _parts(c):
    """Points, covariances and the directions they face (towards the sensor: small_gicp turns its normals that way), of a small_gicp.PointCloud."""
    return tuple(np.ascontiguousarray(a) for a in (c.points()[:, :3], np.asarray(c.covs())[:, :3, :3], c.normals()[:, :3]))


class Map:
    def __init__(self, voxel, faces=True, room=2 ** 15):
        self.size, self.faces, self.n, self.keys, self.V = voxel, faces, 0, np.full(room, -1, np.int64), np.empty((room, 26))

    def insert(self, c, T):
        P, C, D = _parts(c)
        while 2 * (self.n + len(P)) > len(self.keys):
            self.keys, self.V = _grow(self.keys, self.V)
        self.n += _insert(self.keys, self.V, P, C, D, T[:3, :3].copy(), T[:3, 3].copy(), self.size, self.faces)


@nb.njit(cache=True, parallel=True)
def _both(a, U, b, V, P, C, D, R, t, size, faces):
    n = np.zeros(2, np.int64)
    for k in nb.prange(2):
        n[k] = _insert(a, U, P, C, D, R, t, size, faces) if k == 0 else _insert(b, V, P, C, D, R, t, size, faces)
    return n


def insert(maps, c, T):
    """The same scan into two maps at once."""
    P, C, D = _parts(c)
    for m in maps:
        while 2 * (m.n + len(P)) > len(m.keys):
            m.keys, m.V = _grow(m.keys, m.V)
    a, b = maps
    for m, k in zip(maps, _both(a.keys, a.V, b.keys, b.V, P, C, D, T[:3, :3].copy(), T[:3, 3].copy(), a.size, a.faces)):
        m.n += int(k)


def align(m, c, T, far=1.0, most=20, eps_r=math.radians(0.1), eps_t=1e-3):
    P, C, D = _parts(c)
    return Result(*_align(m.keys, m.V, P, C, D, T[:3, :3].copy(), T[:3, 3].copy(), m.size, far, m.faces, most, eps_r, eps_t))
