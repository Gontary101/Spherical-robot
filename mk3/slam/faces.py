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


@nb.njit(cache=True)
def _match(keys, V, P, C, D, R, t, size, far, faces, q, M):
    """For every point the mean it belongs to (q) and the weight matrix (M). Returns which have one."""
    ok, o = np.zeros(len(P), np.bool_), np.zeros(3)
    for n in range(len(P)):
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
        M[n, 0, 0], M[n, 0, 1], M[n, 0, 2] = A0 * u, A1 * u, A2 * u
        M[n, 1, 0], M[n, 1, 1], M[n, 1, 2] = A1 * u, (a * h - c * c) * u, (b * c - a * g_) * u
        M[n, 2, 0], M[n, 2, 1], M[n, 2, 2] = A2 * u, (b * c - a * g_) * u, (a * e - b * b) * u
        ok[n] = True
    return ok


@nb.njit(cache=True)
def _error(P, q, M, ok, R, t):
    s = 0.0
    for n in range(len(P)):
        if ok[n]:
            p, m = _mul(R, P[n], t), M[n]
            x, y, z = q[n, 0] - p[0], q[n, 1] - p[1], q[n, 2] - p[2]
            s += 0.5 * (m[0, 0] * x * x + m[1, 1] * y * y + m[2, 2] * z * z) + m[0, 1] * x * y + m[0, 2] * x * z + m[1, 2] * y * z
    return s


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
    q, M, lam, done, it = np.zeros((len(P), 3)), np.zeros((len(P), 3, 3)), 1e-3, False, 0
    H, e, n_in = np.zeros((6, 6)), 0.0, 0
    for it in range(most):
        ok = _match(keys, V, P, C, D, R, t, size, far, faces, q, M)
        H[:] = 0.0
        b, J, W, n_in = np.zeros(6), np.zeros((3, 6)), np.zeros((6, 3)), 0
        J[:, 3:] = -R
        for n in range(len(P)):
            if ok[n]:
                n_in += 1
                x, y, z = P[n]
                for j in range(3):
                    J[j, 0], J[j, 1], J[j, 2] = R[j, 1] * z - R[j, 2] * y, R[j, 2] * x - R[j, 0] * z, R[j, 0] * y - R[j, 1] * x
                p, m = _mul(R, P[n], t), M[n]
                for i in range(6):
                    for j in range(3):
                        W[i, j] = J[0, i] * m[0, j] + J[1, i] * m[1, j] + J[2, i] * m[2, j]
                    b[i] += W[i, 0] * (q[n, 0] - p[0]) + W[i, 1] * (q[n, 1] - p[1]) + W[i, 2] * (q[n, 2] - p[2])
                    for j in range(i + 1):
                        H[i, j] += W[i, 0] * J[0, j] + W[i, 1] * J[1, j] + W[i, 2] * J[2, j]
        for i in range(6):
            for j in range(i):
                H[j, i] = H[i, j]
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


def align(m, c, T, far=1.0, most=20, eps_r=math.radians(0.1), eps_t=1e-3):
    P, C, D = _parts(c)
    return Result(*_align(m.keys, m.V, P, C, D, T[:3, :3].copy(), T[:3, 3].copy(), m.size, far, m.faces, most, eps_r, eps_t))
