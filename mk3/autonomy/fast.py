"""Compiled inner loops (numba, present on the Jetson too). Without numba, planner.py falls back on its numpy version."""
import numpy as np

try:
    from numba import njit
    HAVE = True
except ImportError:
    HAVE = False

    def njit(*a, **k):
        return a[0] if a and callable(a[0]) else (lambda f: f)


@njit(cache=True, fastmath=False)
def sweep(V, F, B, R, Rb, arc, DX, DY, maxit, tol):
    """Value iteration on (heading, y, x) with in-place updates in four alternating orders. V: (K, n, m), inf where unknown;
    F, B: cost of one step forward / back from each state; R, Rb: turning on the spot from k to k + 1 and back (same place); arc: extra for
    turning by one while driving. Returns the number of sweeps."""
    K, n, m = V.shape
    for it in range(maxit):
        change = 0.0
        yf, xf = it % 2 == 0, (it // 2) % 2 == 0
        for a in range(n):
            i = a if yf else n - 1 - a
            for b in range(m):
                j = b if xf else m - 1 - b
                for rep in range(2):                                 # headings, round and back
                    for q in range(K):
                        k = q if rep == 0 else K - 1 - q
                        kp, km = (k + 1) % K, (k - 1) % K
                        v0 = V[k, i, j]
                        v = v0
                        if rep == 0:
                            f = F[k, i, j]
                            if f < 1e8:
                                ii, jj = i + DY[k], j + DX[k]
                                if 0 <= ii < n and 0 <= jj < m:
                                    w = min(V[k, ii, jj], V[kp, ii, jj] + arc[k], V[km, ii, jj] + arc[km]) + f
                                    if w < v:
                                        v = w
                            f = B[k, i, j]
                            if f < 1e8:
                                ii, jj = i - DY[k], j - DX[k]
                                if 0 <= ii < n and 0 <= jj < m:
                                    w = min(V[k, ii, jj], V[kp, ii, jj] + arc[k], V[km, ii, jj] + arc[km]) + f
                                    if w < v:
                                        v = w
                        w = min(V[kp, i, j] + R[k, i, j], V[km, i, j] + Rb[km, i, j])
                        if w < v:
                            v = w
                        if v < v0:
                            V[k, i, j] = v
                            d = v0 - v
                            if d > change:
                                change = d
        if change < tol:
            return it + 1
    return maxit


@njit(cache=True)
def march(o, E, cx, cy, cell, n, g, tile, h, free, thru, up, hit, hb, ev, t, step, rmax, gap):
    """Walk the rays o -> E over the grid. Marks cells crossed at body height (free = t; thru: at which heights, one bit
    per 0.1 m, over again every 1.6 m), clears pending rises (up) and returns the cells whose stored height stands in the way of a ray although nothing
    was hit there for 0.45 s. The leg of a chair fills a third of its cell, and beneath a table there is air: a tall thing is gone only when more
    rays have passed than its returns weigh (ev), at every height at which it was hit (hb: these heights, and from bit 16 on those passed since)."""
    out = np.empty(4096, np.int64)
    k = 0
    for r in range(len(E)):
        dx, dy, dz = E[r, 0] - o[0], E[r, 1] - o[1], E[r, 2] - o[2]
        L = (dx * dx + dy * dy) ** 0.5
        if L < 0.4:
            continue
        s = 0.35
        end = min(L - gap, rmax)
        while s < end:
            q = s / L
            s += step
            fx, fy = (o[0] + dx * q - cx) / cell, (o[1] + dy * q - cy) / cell
            if fx < 0 or fy < 0 or fx >= n or fy >= n:
                break
            i, j = int(fy), int(fx)
            z = o[2] + dz * q
            zr = z - g[i // tile, j // tile]
            if 0.12 < zr < 1.1:
                free[i, j] = t
            if 0.12 < zr < 1.6:
                thru[i, j] |= 1 << (int(np.floor(z * 10.0)) & 15)
            if h[i, j] - z > 0.05:                                    # false for unknown cells (nan)
                up[i, j] = 0.0
                was = hb[i, j] & 0xFFFF
                if was and h[i, j] - g[i // tile, j // tile] > 0.30:
                    hb[i, j] |= 1 << (16 + (int(np.floor(z * 10.0)) & 15))
                    ev[i, j] -= 1.0
                    if ev[i, j] > 0 or was & ~(hb[i, j] >> 16) and ev[i, j] > -40:
                        continue
                if hit[i, j] < t - 0.45 and k < 4096:
                    out[k] = i * n + j
                    k += 1
    return out[:k]


@njit(cache=True)
def through_floor(o, E, cx, cy, cell, h, hb, deep=0.08, tol=0.04):
    """Returns whose ray had to pass under floor that this very scan has hit as well: reflections and dust, not a hole. They would pull the ground
    reference down, and the true floor round them would pass for something new standing on it. Of the stored floor above the ray nearly all must have
    been hit just now, or it may be a floor that is there no longer (a cover, a lift): then the ray is believed (tools/floortest.py)."""
    n, m = h.shape
    hit = np.zeros((n, m), np.bool_)
    for r in range(len(E)):
        i, j = int((E[r, 1] - cy) / cell), int((E[r, 0] - cx) / cell)
        if 1 <= i < n - 1 and 1 <= j < m - 1 and abs(h[i, j] - E[r, 2]) < tol and not hb[i, j] & 0xFFFF:
            hit[i, j] = True
    out = np.zeros(len(E), np.bool_)
    for r in range(len(E)):
        dx, dy, dz = E[r, 0] - o[0], E[r, 1] - o[1], E[r, 2] - o[2]
        L = (dx * dx + dy * dy) ** 0.5
        if dz > -0.2 or L < 0.1:
            continue
        s, k, near, a, b = L, 0, 0, -1, -1
        while s > 0.0 and s > L - 3.0:                              # back from the return, until the ray is above the floor again
            q = s / L
            i, j = int((o[1] + dy * q - cy) / cell), int((o[0] + dx * q - cx) / cell)
            s -= 0.5 * cell
            if i < 1 or j < 1 or i >= n - 1 or j >= m - 1 or (i == a and j == b):
                continue
            a, b = i, j
            z = o[2] + dz * q
            if h[i, j] == h[i, j] and not hb[i, j] & 0xFFFF:
                if z > h[i, j] + 0.02:
                    break
                if z < h[i, j] - deep:
                    k += 1
                    f = 0                                           # hit within a cell of it, on two sides at least
                    for u in range(i - 1, i + 2):
                        for v in range(j - 1, j + 2):
                            f += hit[u, v]
                    near += f >= 2
        out[r] = near >= 2 and near >= 0.8 * k
    return out


@njit(cache=True)
def seen_through(o, E, D, cx, cy, cell, h0, own, hb, votes, S, t_hole, t, rays, deep=0.08, tol=0.04, last=3.0, sure=24.0, new=16.0):
    """The other way round: a return from below the floor has gone through the floor where it crossed its height. Is the floor gone (a lid, a lift), or was
    it a mirror (a puddle, polish) or dust? Over a hole ALL rays that should end on the floor go through; from a wet floor some come back from it, and
    from still water most do not come back at all. S, for the 5 x 5 cells round each: 2 x (gone through) - 2 x (came back from the floor; the
    cameras count too) - (expected there from the LiDAR's `rays` per scan), never below 0: it rises over a hole and falls as long as fewer than half go through.
    From `sure` on the floor there is out of the map, and round it every cell that no ray came back from and that two went through or under.
    The same where nothing is known yet: lower ground behind an edge gets ALL rays that cross the height of the floor there; a few from below are a mirror.
    Until then that ground is unknown, and unknown ground is not driven on.
    Returns: the cells to take out; which returns must not get into the map as low ground yet."""
    n, m = h0.shape
    h = h0.copy()                                                   # with what this very scan shows at the height the robot stands on: `own`
    for Q in (E, D):
        for r in range(len(Q)):
            i, j = int((Q[r, 1] - cy) / cell), int((Q[r, 0] - cx) / cell)
            if 0 <= i < n and 0 <= j < m and h[i, j] != h[i, j] and abs(Q[r, 2] - own) < 0.06:
                h[i, j] = own
    came, went = np.zeros((n, m), np.float32), np.zeros((n, m), np.float32)
    at, F = np.full(len(E), -1), np.zeros(len(E))
    lo_i, hi_i, lo_j, hi_j = n, 0, m, 0
    for r in range(len(E)):
        dx, dy, dz = E[r, 0] - o[0], E[r, 1] - o[1], E[r, 2] - o[2]
        L = (dx * dx + dy * dy) ** 0.5
        if dz > -0.2 or L < 0.1:
            continue
        s, f = L, np.nan
        while s > 0.0:                                              # back from the return to the floor it came over
            q = s / L
            i, j = int((o[1] + dy * q - cy) / cell), int((o[0] + dx * q - cx) / cell)
            s -= 0.5 * cell
            if i < 0 or j < 0 or i >= n or j >= m or h[i, j] != h[i, j] or hb[i, j] & 0xFFFF:
                continue
            if o[2] + dz * q > h[i, j] - 0.02:
                f = h[i, j]
                break
        if f != f or E[r, 2] > f - deep:
            continue
        q = (f - o[2]) / dz                                         # there it crosses that height
        i, j = int((o[1] + dy * q - cy) / cell), int((o[0] + dx * q - cx) / cell)
        if i < 2 or j < 2 or i >= n - 2 or j >= m - 2:
            continue
        at[r], F[r] = i * m + j, f
        went[i, j] += 1.0
        lo_i, hi_i, lo_j, hi_j = min(lo_i, i), max(hi_i, i), min(lo_j, j), max(hi_j, j)
    for k, Q in enumerate((E, D)):
        for r in range(len(Q)):
            i, j = int((Q[r, 1] - cy) / cell), int((Q[r, 0] - cx) / cell)
            if 0 <= i < n and 0 <= j < m and abs(h[i, j] - Q[r, 2]) < tol and not hb[i, j] & 0xFFFF:
                votes[i, j] = -1.0                                  # the floor is there
                if at[r] < 0 if k == 0 else Q[r, 2] > own - deep:   # (not the lower ground itself)
                    came[i, j] += 1.0
    for i in range(2, n - 2):
        for j in range(2, m - 2):
            if S[i, j] > 0.0:
                lo_i, hi_i, lo_j, hi_j = min(lo_i, i), max(hi_i, i), min(lo_j, j), max(hi_j, j)
    A = np.zeros((n, m), np.int8)
    H = 0.0
    for i in range(max(lo_i - 2, 2), min(hi_i + 3, n - 2)):
        for j in range(max(lo_j - 2, 2), min(hi_j + 3, m - 2)):
            a = b = 0.0
            for u in range(i - 2, i + 3):
                for v in range(j - 2, j + 3):
                    a += came[u, v]
                    b += went[u, v]
            if a == 0.0 and b == 0.0 and S[i, j] == 0.0:
                continue
            H = o[2] - h[i, j] if h[i, j] == h[i, j] else (H if H > 0 else 0.7)
            x, y = cx + (j + 0.5) * cell - o[0], cy + (i + 0.5) * cell - o[1]
            d = max((x * x + y * y) ** 0.5, 0.1)
            e = rays * 25 * cell * cell * H / (1.03 * 2 * np.pi * d * (d * d + H * H)) if d > 0.78 * H else 0.0
            S[i, j] = min(max(S[i, j] + 2 * b - 2 * a - e, 0.0), 2 * sure)
            A[i, j] = 2 if S[i, j] >= sure else int(S[i, j] >= new)
    out = np.empty(4096, np.int64)
    c = 0
    held = np.zeros(len(E), np.bool_)
    for r in range(len(E)):
        if at[r] < 0:
            continue
        i, j, f = at[r] // m, at[r] % m, F[r]
        near, k = t_hole[i, j] > t - last, 1 + int(h[i, j] == h[i, j])
        for u in range(max(i - 3, 0), min(i + 4, n)):
            for v in range(max(j - 3, 0), min(j + 4, m)):
                near |= A[u, v] >= k
        if not near:
            held[r] = True
            continue
        dx, dy, dz = E[r, 0] - o[0], E[r, 1] - o[1], E[r, 2] - o[2]
        L = (dx * dx + dy * dy) ** 0.5
        s, a_, b_ = (f - o[2]) / dz * L, -1, -1                       # from where it crosses that height, on below it
        while s < L - 0.5 * cell:
            q = s / L
            i, j = int((o[1] + dy * q - cy) / cell), int((o[0] + dx * q - cx) / cell)
            s += 0.5 * cell
            if i < 0 or j < 0 or i >= n or j >= m or (i == a_ and j == b_):
                continue
            a_, b_ = i, j
            if (abs(h[i, j] - f) < 0.05 and not hb[i, j] & 0xFFFF or h[i, j] != h[i, j] and t_hole[i, j] > t - last) and votes[i, j] >= 0.0:
                votes[i, j] += 1.0
                if votes[i, j] >= 2.0 and c < 4096:
                    votes[i, j] = 2.0
                    out[c] = i * m + j
                    c += 1
    return out[:c], held


@njit(cache=True)
def alone(h, tol=0.15):
    """Known cells with no other within two cells that is as high: a return from dust or a reflection. They must not say where the ground is, or the
    true ground round them passes for something high above it, is not taken in, and stays unknown for ever."""
    n, m = h.shape
    out = np.zeros((n, m), np.bool_)
    for i in range(n):
        for j in range(m):
            z = h[i, j]
            if z != z:
                continue
            ok = False
            for a in range(max(i - 2, 0), min(i + 3, n)):
                for b in range(max(j - 2, 0), min(j + 3, m)):
                    if (a != i or b != j) and abs(h[a, b] - z) < tol:
                        ok = True
                        break
                if ok:
                    break
            out[i, j] = not ok
    return out


@njit(cache=True)
def fuse_patch(H, V, T_, P, s2, cell, x0, y0, t, W, G, NG, S, F, face):
    """Fold points into the fine height map (n x n ring buffer cells addressed modulo n): Kalman mean of what agrees within
    3 sigma; what disagrees replaces it when it is seen again at the same height (G, NG: the other hypothesis and its count). W: returns per cell;
    S: variance of its heights beyond the sensors' noise, over the last ten returns or so; F: returns while that was above face^2."""
    n = len(H)
    i0, j0 = int(np.floor(y0 / cell)), int(np.floor(x0 / cell))
    for k in range(len(P)):
        j, i = int(np.floor(P[k, 0] / cell)), int(np.floor(P[k, 1] / cell))
        if i < i0 or j < j0 or i >= i0 + n or j >= j0 + n:
            continue
        i, j, z, r = i % n, j % n, P[k, 2], s2[k]
        W[i, j] += 1.0
        if T_[i, j] < 0:
            H[i, j], V[i, j], T_[i, j], NG[i, j], S[i, j], F[i, j] = z, r, t, 0, 0.0, 0.0
            continue
        p = V[i, j] + 1e-6 * min(max((t - T_[i, j]) / 0.1, 0.0), 100.0)
        d = z - H[i, j]
        S[i, j] += (min(d * d, 0.01) - r - S[i, j]) / min(W[i, j], 10.0)
        F[i, j] += S[i, j] > face * face
        if d * d < 9.0 * (p + r) + 1e-4:
            K = p / (p + r)
            H[i, j] += K * d
            V[i, j] = max((1 - K) * p, 2e-6)
            T_[i, j] = t
            NG[i, j] = max(NG[i, j] - 1.0, 0.0)
        elif NG[i, j] > 0 and abs(z - G[i, j]) < 0.03:
            G[i, j] += (z - G[i, j]) / (NG[i, j] + 1)
            NG[i, j] += 1
            if NG[i, j] >= 3:
                H[i, j], V[i, j], T_[i, j], NG[i, j] = G[i, j], r / 3, t, 0
        else:
            G[i, j], NG[i, j] = z, 1


@njit(cache=True)
def fill_shadows(h, d, ci, cj, reach):
    """Cells without a return (d > 0) that lie between two levels, seen from the sensor at cell (ci, cj): the shadow behind a
    drop. Higher ground there would have been seen, so it takes the level of the first return behind it."""
    n, m = h.shape
    out = h.copy()
    for i in range(n):
        for j in range(m):
            if d[i, j] <= 0:
                continue
            y, x = i - ci, j - cj
            r = (y * y + x * x) ** 0.5
            if r < 1:
                continue
            y, x = y / r, x / r
            for k in range(1, reach):
                a, b = int(i + k * y + 0.5), int(j + k * x + 0.5)
                if a < 0 or b < 0 or a >= n or b >= m:
                    break
                if d[a, b] <= 0:
                    if h[a, b] < h[i, j]:
                        out[i, j] = h[a, b]
                    break
    return out


@njit(cache=True)
def steps(h, skip, gx, gy):
    """Height range within each cell's 3 x 3 neighbourhood that the slope there does not explain (gx, gy: rise per cell)."""
    n, m = h.shape
    out = np.zeros((n, m), np.float32)
    for i in range(n):
        for j in range(m):
            lo, hi = np.inf, -np.inf
            for a in range(max(i - 1, 0), min(i + 2, n)):
                for b in range(max(j - 1, 0), min(j + 2, m)):
                    if not skip[a, b]:
                        z = h[a, b] - (a - i) * gy[i, j] - (b - j) * gx[i, j]
                        lo, hi = min(lo, z), max(hi, z)
            out[i, j] = max(hi - lo, 0.0)
    return out


@njit(cache=True)
def edge_steps(h, skip, look, r=4, half=4.2, mid=1.3):
    """Height of the straight step through each cell where look is set: least squares of plane + step over a patch of (2 r + 1)
    cells along and 2 half across it, the best of eight directions. An edge is long: some 60 cells tell of it, not two. Within
    mid of the edge the sensors return its face: any height between the two."""
    n, m = h.shape
    out = np.zeros((n, m), np.float32)
    A, b = np.empty((4, 4)), np.empty(4)
    f = np.empty(4)
    for i in range(n):
        for j in range(m):
            if not look[i, j]:
                continue
            best = 0.0
            for q in range(8):
                c, s = np.cos(q * np.pi / 8), np.sin(q * np.pi / 8)
                A[:] = 0.0
                b[:] = 0.0
                lo, hi = 0, 0
                for k in range(-6, 7):
                    for l in range(-6, 7):
                        u, v = l * c + k * s, -l * s + k * c
                        y, x = i + k, j + l
                        if abs(u) > half or abs(v) > r or y < 0 or x < 0 or y >= n or x >= m or skip[y, x]:
                            continue
                        if abs(u) < mid:
                            continue
                        f[0], f[1], f[2], f[3] = 1.0, u, v, 0.5 if u > 0 else -0.5
                        lo += u < 0
                        hi += u > 0
                        z = h[y, x] - h[i, j]
                        for a in range(4):
                            b[a] += f[a] * z
                            for d in range(4):
                                A[a, d] += f[a] * f[d]
                if lo < 12 or hi < 12:
                    continue
                for a in range(4):
                    A[a, a] += 1e-3
                for a in range(3):                                 # elimination down to the step
                    for d in range(a + 1, 4):
                        w = A[d, a] / A[a, a]
                        for e in range(a, 4):
                            A[d, e] -= w * A[a, e]
                        b[d] -= w * b[a]
                if A[3, 3] > 0.5:
                    best = max(best, abs(b[3] / A[3, 3]))
            out[i, j] = best
    return out


@njit(cache=True)
def off_the_face(h, gap, F, steps=8):
    """Cells on the face of a step take the height of the tread on their side: away from where most of its returns are, to the first cell that is
    not on the face."""
    n, m = h.shape
    out = h.copy()
    for i in range(n):
        for j in range(m):
            if not gap[i, j]:
                continue
            a, b = i, j
            for _ in range(steps):
                best, p, q = F[a, b], a, b
                for u in range(max(a - 1, 0), min(a + 2, n)):
                    for v in range(max(b - 1, 0), min(b + 2, m)):
                        if F[u, v] < best:
                            best, p, q = F[u, v], u, v
                if p == a and q == b:
                    break
                a, b = p, q
                if not gap[a, b]:
                    break
            if not gap[a, b]:
                out[i, j] = h[a, b]
    return out


@njit(cache=True)
def kuwahara(A, out, r):
    """Edge-preserving smoothing: each cell takes the mean of the most even one of the nine windows that contain it. Ramps that
    range noise makes of a step become steps again."""
    n, m = A.shape
    S = np.zeros((n + 1, m + 1))
    Q = np.zeros((n + 1, m + 1))
    for i in range(n):
        a = b = 0.0
        for j in range(m):
            a += A[i, j]
            b += A[i, j] * A[i, j]
            S[i + 1, j + 1] = S[i, j + 1] + a
            Q[i + 1, j + 1] = Q[i, j + 1] + b
    for i in range(n):
        for j in range(m):
            best, val = 1e18, A[i, j]
            for a in range(3):
                i0 = i - r + (a * r) // 2
                i0, i1 = max(i0, 0), min(i0 + r + 1, n)
                for b in range(3):
                    j0 = j - r + (b * r) // 2
                    j0_, j1 = max(j0, 0), min(j0 + r + 1, m)
                    N = (i1 - i0) * (j1 - j0_)
                    s = (S[i1, j1] - S[i0, j1] - S[i1, j0_] + S[i0, j0_]) / N
                    q = (Q[i1, j1] - Q[i0, j1] - Q[i1, j0_] + Q[i0, j0_]) / N - s * s
                    q += 2e-7 * ((a - 1) ** 2 + (b - 1) ** 2)            # on even ground the centred one
                    if q < best:
                        best, val = q, s
            out[i, j] = val


@njit(cache=True)
def _near(A, x, y, cx, cy, cell, n, out):
    j, i = int(np.floor((x - cx) / cell)), int(np.floor((y - cy) / cell))
    if i < 0 or j < 0 or i >= n or j >= n:
        return out
    return A[i, j]


@njit(cache=True)
def _lin(A, x, y, cx, cy, cell, n):
    fx = min(max((x - cx) / cell - 0.5, 0.0), n - 1.001)
    fy = min(max((y - cy) / cell - 0.5, 0.0), n - 1.001)
    j, i = int(fx), int(fy)
    u, v = fx - j, fy - i
    return (1 - v) * ((1 - u) * A[i, j] + u * A[i, j + 1]) + v * ((1 - u) * A[i + 1, j] + u * A[i + 1, j + 1])


@njit(cache=True)
def hold(h, m, ci, cj):
    """The ground as it would go on without what is masked: walking outwards from the robot (cell ci, cj), the height in front of
    the first masked cell (m) is kept for everything behind it."""
    n = len(h)
    out = h.copy()
    for i in range(n):
        for j in range(n):
            L = int(np.ceil(max(abs(i - ci), abs(j - cj))))
            if L < 2:
                continue
            di, dj = (i - ci) / L, (j - cj) / L
            free, z = False, 0.0
            for q in range(L + 1):
                a, b = int(ci + di * q + 0.5), int(cj + dj * q + 0.5)
                a, b = min(max(a, 0), n - 1), min(max(b, 0), n - 1)
                if not m[a, b]:
                    free, z = True, h[a, b]                        # masked cells under the robot do not count yet
                elif free:
                    out[i, j] = z
                    break
    return out


@njit(cache=True)
def gentle(h, free, q):
    """h with no slope above q per cell except where free: the mean of the highest such surface below it and the lowest above."""
    n, m = h.shape
    lo, hi = h.copy(), h.copy()
    d = q * 2 ** 0.5
    for s in (1, -1):
        for i in (range(n) if s > 0 else range(n - 1, -1, -1)):
            for j in (range(m) if s > 0 else range(m - 1, -1, -1)):
                if free[i, j]:
                    continue
                for a, b, w in ((0, -s, q), (-s, -s, d), (-s, 0, q), (-s, s, d)):
                    k, l = i + a, j + b
                    if 0 <= k < n and 0 <= l < m and not free[k, l]:
                        lo[i, j] = min(lo[i, j], lo[k, l] + w)
                        hi[i, j] = max(hi[i, j], hi[k, l] - w)
    return 0.5 * (lo + hi)


@njit(cache=True)
def clearance(D, x, y, c, s, cx, cy, cell, n, ball, arms):
    """Air around the deployed robot at a pose."""
    d = _lin(D, x, y, cx, cy, cell, n) - ball
    for q in range(len(arms)):
        e = _lin(D, x + arms[q, 0] * c, y + arms[q, 0] * s, cx, cy, cell, n) - arms[q, 1]
        if e < d:
            d = e
    return d


@njit(cache=True)
def gap(x, y, c, s, px, py, r, ball, arms):
    """Air between the robot's outline and a round thing, and how far from the axle the nearest part is."""
    d, off = ((x - px) ** 2 + (y - py) ** 2) ** 0.5 - ball, 0.0
    for q in range(len(arms)):
        e = ((x + arms[q, 0] * c - px) ** 2 + (y + arms[q, 0] * s - py) ** 2) ** 0.5 - arms[q, 1]
        if e < d:
            d, off = e, abs(arms[q, 0])
    return d - r, off


@njit(cache=True)
def _roll(x0, U, dt, go, X):
    """What the robot does with the commands U (every tick s), of which only those before `go` s are given and then "stop": the brakes as weak
    as the weakest measured, the drive as strong as the strongest."""
    x, y, th, v, w = x0
    for i in range(len(X)):
        t = i * dt
        k = min(int(t / 0.1), len(U) - 1)
        uv, uw = (U[k, 0], U[k, 1]) if t < go - 1e-6 else (0.0, 0.0)
        up, dn = (4.5, 2.5) if v >= 0 else (2.5, 4.5)
        v += min(max((uv - v) / 0.12, -dn), up) * dt
        up, dn = (12.0, 4.0) if w >= 0 else (4.0, 12.0)
        w += min(max((uw - w) / 0.12, -dn), up) * dt
        a = th + 0.5 * w * dt
        x, y, th = x + v * np.cos(a) * dt, y + v * np.sin(a) * dt, th + w * dt
        X[i, 0], X[i, 1], X[i, 2], X[i, 3], X[i, 4] = x, y, th, v, w


@njit(cache=True)
def apart(x0, U, P, lead, free, quick, slow, sure, D, cx, cy, cell, n, ball, arms):
    """May the commands U be given? P (people and moving things): x, y, vx, vy, radius, seen `lead` s ago. Two ways of the robot are looked at, that
    of the commands over 2 s and that of stopping again after the first, against four of each person: walking on, standing, stopping short
    after half a second and after one. free: air to be kept (m) by what moves faster than `quick`, and by everything (`slow`). Nearer than that only
    what is not nearer than a robot that stops now, also if they are `sure` m to one side of where the tracker has them. After a standing robot would have been walked into, nothing is asked any more: they will stop.
    Returns 0 (yes), 1 (somebody), 2 (the map: the way of stopping ends at a wall), and who."""
    dt, N = 0.05, 40
    S, X = np.empty((N, 5)), np.empty((N, 5))
    zero = np.zeros((1, 2))
    _roll(x0, zero, dt, 0.0, S)
    c0 = clearance(D, x0[0], x0[1], np.cos(x0[2]), np.sin(x0[2]), cx, cy, cell, n, ball, arms)
    for way in range(2):
        _roll(x0, U, dt, 0.2 if way == 0 else 9.0, X)
        if way == 0:
            for i in range(N):
                if clearance(D, X[i, 0], X[i, 1], np.cos(X[i, 2]), np.sin(X[i, 2]), cx, cy, cell, n, ball, arms) < min(0.005, c0 - 0.005):
                    return 2, -1
        for p in range(len(P)):
            r = P[p, 4]
            if (P[p, 0] - x0[0]) ** 2 + (P[p, 1] - x0[1]) ** 2 > 49.0:
                continue
            moves = P[p, 2] != 0 or P[p, 3] != 0
            for q in range(4 if moves else 1):
                until, clear = (0.0, 0.5, 1.0, 9.0)[q], False
                for i in range(N):
                    t = min((i + 1) * dt + lead, until + lead) if q else 0.0
                    px, py = P[p, 0] + P[p, 2] * t, P[p, 1] + P[p, 3] * t
                    g0, _ = gap(S[i, 0], S[i, 1], np.cos(S[i, 2]), np.sin(S[i, 2]), px, py, r, ball, arms)
                    g, off = gap(X[i, 0], X[i, 1], np.cos(X[i, 2]), np.sin(X[i, 2]), px, py, r, ball, arms)
                    if g < (free if (X[i, 3] ** 2 + (off * X[i, 4]) ** 2) ** 0.5 > quick else slow):
                        ux, uy = px - X[i, 0], py - X[i, 1]          # wherever within `sure` they are
                        m = sure / max((ux * ux + uy * uy) ** 0.5, 0.1)
                        for e in (0.0, m, -m):
                            a, b = px - e * uy, py + e * ux
                            if (gap(X[i, 0], X[i, 1], np.cos(X[i, 2]), np.sin(X[i, 2]), a, b, r, ball, arms)[0]
                                    < gap(S[i, 0], S[i, 1], np.cos(S[i, 2]), np.sin(S[i, 2]), a, b, r, ball, arms)[0] - 0.004):
                                return 1, p
                    clear |= g0 > 0.02
                    if g0 < 0.02 and q and (clear or i > 10):
                        break
    return 0, -1


@njit(cache=True)
def value(V, ang, x, y, th, ox, oy, pc, vmax):
    """Time to go at a pose: bilinear over reachable cells, linear in heading."""
    K, n, m = V.shape
    fx = min(max((x - ox) / pc - 0.5, 0.0), m - 1.001)
    fy = min(max((y - oy) / pc - 0.5, 0.0), n - 1.001)
    j, i = int(fx), int(fy)
    u, v = fx - j, fy - i
    th = th % (2 * np.pi)
    k = K - 1
    for q in range(1, K):
        if ang[q] > th:
            k = q - 1
            break
    nxt = 2 * np.pi if k == K - 1 else ang[k + 1]
    a = (th - ang[k]) / (nxt - ang[k])
    num, den = 0.0, 0.0
    for r in range(2):
        kk = k if r == 0 else (k + 1) % K
        wk = 1 - a if r == 0 else a
        for di in range(2):
            for dj in range(2):
                f = V[kk, i + di, j + dj]
                if f < 1e8:
                    w = wk * (v if di else 1 - v) * (u if dj else 1 - u)
                    num += w * f
                    den += w
    return num / den if den > 0.02 else vmax


# weights of the trajectory cost, in seconds of travel time (per second, where it is a rate)
# How far from uphill the front may point on a slope (deg, deg). Facing downhill the weight rests on the front tip, whose wheels scrape
# sideways in a turn: on 10 deg it creeps, on 12 it stops, and driving down front first it cannot be steered either (measured in full
# physics). So: front uphill, down backwards, turn round before the slope.
FACE = np.array([[8.0, 10.0, 12.0, 15.0, 25.0], [180.0, 140.0, 90.0, 40.0, 30.0]])


@njit(cache=True)
def facing(g):
    """Cosine of the largest angle between heading and uphill on a slope g (rise over run)."""
    a = np.degrees(np.arctan(g))
    if a <= FACE[0, 0]:
        return -1.1
    for k in range(1, FACE.shape[1]):
        if a <= FACE[0, k]:
            f = (a - FACE[0, k - 1]) / (FACE[0, k] - FACE[0, k - 1])
            return np.cos(np.radians(FACE[1, k - 1] + f * (FACE[1, k] - FACE[1, k - 1])))
    return np.cos(np.radians(FACE[1, -1]))


# Which way to point on a slope: up to 5 deg any way; steeper only along the fall line, within 20 deg of it, and no turning there. A bump of
# 13 N s from the side topples the robot when it stands across 12 deg (22 across 8, 29 across 5, 44 on the level); straight up or down it
# withstands 100 on 16 deg (control's measurements). ACROSS: where the rule begins and where it counts fully, for the map errs by 1 deg
ACROSS, ALONG = (np.tan(np.radians(5.0)), np.tan(np.radians(6.5))), np.sin(np.radians(20.0))
ASKEW = 2.0, 4.0                              # price of pointing there: s per metre at 20 deg off the fall line, and as much more at 90; and per s in the rollout
W_MAX = 1.5                                   # rad/s, the fastest turn allowed
SPIN = 4.0                                    # price of turning there, s per radian


@njit(cache=True)
def shadow(seed, known, own, ci, cj, r1, rays=300):
    """The unseen cells that lie between the robot at (ci, cj) and a drop (seed): what hides them is its own hull, so nothing says that the ground
    goes on there. Unseen cells beside the drop, with no drop behind them, are not known, and no more than that."""
    n, m = seed.shape
    out = np.zeros((n, m), np.bool_)
    for q in range(rays):
        c, s = np.cos(2 * np.pi * q / rays), np.sin(2 * np.pi * q / rays)
        for e in range(2 * int(r1)):
            i, j = int(ci + 0.5 * e * s + 0.5), int(cj + 0.5 * e * c + 0.5)
            if i < 0 or j < 0 or i >= n or j >= m:
                break
            if seed[i, j]:
                for p in range(e + 1):
                    i, j = int(ci + 0.5 * p * s + 0.5), int(cj + 0.5 * p * c + 0.5)
                    out[i, j] |= not known[i, j] and not own[i, j]
                break
            if known[i, j] and not own[i, j]:
                break
    return out


@njit(cache=True)
def in_view(h, ci, cj, eye, z0, gx, gy, R, cell, r1, kerb=0.225):
    """Cells without a height (nan) within r1 cells whose ground, at the height z0 and with the slope (gx, gy) of the ground under the robot, the LiDAR at the height eye above (ci, cj) must see:
    nothing known stands before it, nor does the robot's own hull (attitude R), which covers what is nearer than 0.82 m ahead and behind
    and 1.04 m to the sides (measured on flat ground; margin for 2 deg of error in the slope). 1: in view. 2: not, because it lies in the
    shadow of an edge: lower ground, by no more than a kerb, is seen behind it, and from here the rim hides just this part of it."""
    n, m = h.shape
    out = np.zeros((n, m), np.int8)
    for i in range(max(int(ci - r1), 0), min(int(ci + r1) + 1, n)):
        for j in range(max(int(cj - r1), 0), min(int(cj + r1) + 1, m)):
            r = ((i - ci) ** 2 + (j - cj) ** 2) ** 0.5
            if h[i, j] == h[i, j] or r < 0.8 / cell or r > r1:
                continue
            dx, dy = (j - cj) * cell, (i - ci) * cell
            dz = z0 + gx * dx + gy * dy - eye
            bx, by, bz = R[0, 0] * dx + R[1, 0] * dy + R[2, 0] * dz, R[0, 1] * dx + R[1, 1] * dy + R[2, 1] * dz, R[0, 2] * dx + R[1, 2] * dy + R[2, 2] * dz
            b = (bx * bx + by * by) ** 0.5
            if -bz > b * (0.72 if abs(bx) > 0.96 * b else 0.57):
                continue
            L, free = int(r) + 1, True
            for q in range(2, L):
                f = q / L
                a, b = int(ci + (i - ci) * f + 0.5), int(cj + (j - cj) * f + 0.5)
                if h[a, b] > eye + dz * f + 0.03:
                    free = False
                    break
            if not free:
                continue
            out[i, j] = 1
            ux, uy = (j - cj) / r, (i - ci) / r
            for q in range(1, int(1.0 / cell)):                      # the first ground seen behind it on this ray
                a, b = int(ci + uy * (r + q) + 0.5), int(cj + ux * (r + q) + 0.5)
                if a < 0 or b < 0 or a >= n or b >= m:
                    break
                if h[a, b] == h[a, b]:
                    low = z0 + (gx * ux + gy * uy) * (r + q) * cell - h[a, b]
                    if 0.04 < low < kerb:
                        for p in range(1, int(0.8 / cell)):            # the last seen before it: the rim
                            a, b = int(ci + uy * (r - p) + 0.5), int(cj + ux * (r - p) + 0.5)
                            if r - p < 2 or a < 0 or b < 0 or a >= n or b >= m:
                                break
                            if h[a, b] == h[a, b]:
                                if eye + (dz - low) * (r - p) / r < h[a, b] + 0.03:
                                    out[i, j] = 2
                                break
                    break
    return out


@njit(cache=True)
def free_way(bad, x, y, c, s, k, cx, cy, cell, n, far=1.8, half=0.16, near=0.22):
    """How far the wheels can roll on the arc of curvature k from (x, y, heading c, s; signed: far < 0 backwards) before their tracks (half: to
    either side, 0.135 and half a cell) meet a bad cell. What lies within near of the axle is where the robot stands already."""
    th, px, py, ds = np.arctan2(s, c), x, y, 0.04 if far > 0 else -0.04
    for q in range(int(abs(far) / 0.04)):
        px += np.cos(th) * ds
        py += np.sin(th) * ds
        th += k * ds
        cc, ss = np.cos(th), np.sin(th)
        for m in range(-4, 5):
            o = half * m / 4
            a, b = px - ss * o, py + cc * o
            i, j = int((b - cy) / cell), int((a - cx) / cell)
            if i < 0 or j < 0 or i >= n or j >= n:
                return (q + 1) * 0.04
            if bad[i, j] and (a - x) ** 2 + (b - y) ** 2 > near * near:
                return (q + 1) * 0.04
    return abs(far)


W_SPEED, W_NEAR, W_HIT, W_TIP, W_BLIND, W_CORNER, W_PERSON, W_BUMP, W_BACK, W_STALL, W_ROOM = 3.0, 1.0, 60.0, 4.0, 4.0, 0.8, 5.0, 45.0, 0.25, 30.0, 2.0


@njit(cache=True)
def rollout(x0, U, DT, D, E, Ephi, vstep, tw0, tw45, bump, gx, gy, sx, sy, unseen, hidden, low, rim, cx, cy, cell, n, ball, arms, V, ang, ox, oy, pc, vmax, P, brake, react, prev,
            watch, v_climb, dt_people, X, up=4.0, down=4.5):
    """Roll the candidates U (K, T, 2) out and price them. x0: x, y, heading, v, w. D: distance to obstacles; E, Ephi: distance
    to edges and their normals; vstep: speed over low steps; tw0, tw45, bump: twist of the ground and what speed it allows (planner.Terrain, Caps); unseen / hidden: distance to unseen ground / to where somebody may stand unseen; V: time-to-go;
    up, down: how fast the speed may grow and fall, m/s^2.
    low: distance to drops (one cell: none near); rim: of a foot or tyre from the axle, what it keeps from them, below what it costs, s/m there, s and
    m/s^2 to stop with: as the last limit has it (stack._feet), or the plan is one that is not let through.
    sx, sy: slope of the ground, mean over a metre (gx, gy: over 0.4 m).
    P (people): x, y, vx, vy, position sigma, speed sigma, radius. X (K, T, 6) receives x, y, heading, v, w, gap to people.
    Returns the costs (s)."""
    K, T = U.shape[0], U.shape[1]
    J = np.zeros(K)
    r_ped, vp, G = 0.25, 1.0, 9.81
    c0 = clearance(D, x0[0], x0[1], np.cos(x0[2]), np.sin(x0[2]), cx, cy, cell, n, ball, arms)
    lim = min(0.01, c0 - 0.005)                                       # closer than that already: anything not worse is allowed
    np_, rims = len(P), len(low) > 1
    d0, dp = np.full(4, 9.0), np.full(4, 9.0)
    if rims:
        c, s = np.cos(x0[2]), np.sin(x0[2])
        for q in range(4):
            a, b = (rim[0] * (1 - 2 * q), 0.0) if q < 2 else (0.0, rim[1] * (5 - 2 * q))
            d0[q] = _lin(low, x0[0] + a * c - b * s, x0[1] + a * s + b * c, cx, cy, cell, n)
    for k in range(K):
        dp[:] = d0
        x, y, th, v, w = x0[0], x0[1], x0[2], x0[3], x0[4]
        cost, blind, trav, seen = 0.0, -1.0, 0.0, 9.0
        pv, pw = prev[0], prev[1]
        for i in range(T):
            uv, uw = U[k, i, 0], U[k, i, 1]
            # bumps that turn the axle: the low level will not go faster over them (control/ride.py)
            c, s = np.cos(th), np.sin(th)
            q = abs(_near(tw0, x, y, cx, cy, cell, n, 0.0) * (c * c - s * s) + _near(tw45, x, y, cx, cy, cell, n, 0.0) * 2 * c * s)
            q = bump[2] * q - bump[1]
            left = min(max(1 - np.arctan(abs(_near(gy, x, y, cx, cy, cell, n, 0.0) * c - _near(gx, x, y, cx, cy, cell, n, 0.0) * s)) / bump[3], 0.05), 1.0)
            vb = max(min(bump[0] * left / max(q, 1e-3), bump[4] * left * left if q > 0.1 else 9.0), 0.08)
            vb = min(vb, _near(vstep, x, y, cx, cy, cell, n, 9.0))
            uv = min(max(uv, -vb), vb)
            dn = down if abs(w) < 0.4 else min(down, 3.0)              # the front tip carries the brake moment, and its wheels do not roll sideways
            uw = min(max(uw, -W_MAX), W_MAX)
            v += min(max((uv - v) / 0.13, -dn if v > 0 else -up), up if v > 0 else dn) * DT
            w += min(max((uw - w) / 0.12, -12.0), 12.0) * DT
            tm = th + 0.5 * w * DT
            x += v * np.cos(tm) * DT
            y += v * np.sin(tm) * DT
            th += w * DT
            c, s, av = np.cos(th), np.sin(th), abs(v)
            trav += av * DT
            # walls: speed is bought with clearance, contact is out of the question
            cl = clearance(D, x, y, c, s, cx, cy, cell, n, ball, arms)
            q = av - (0.35 + 3.2 * max(cl, 0.0))
            if q > 0:
                cost += DT * W_SPEED * q
            if cl < 0.25:
                q = (0.25 - max(cl, 0.0)) / 0.25
                cost += DT * W_NEAR * q * q * (0.3 + av)
                if cl < 0.015:
                    cost += DT * W_HIT * (1.0 + 10.0 * (0.015 - cl))
            if av > vb:
                cost += DT * 0.8 * (av - vb)
            if rims:                                                 # drops: near them is dear, over the line no nearer than it is
                m = 9.0
                for q in range(4):
                    a, b = (rim[0] * (1 - 2 * q), 0.0) if q < 2 else (0.0, rim[1] * (5 - 2 * q))
                    d = _lin(low, x + a * c - b * s, y + a * s + b * c, cx, cy, cell, n)
                    r = (dp[q] - d) / DT
                    if r > 0.01:
                        over = rim[2] + r * (rim[5] + r / 2 / rim[6]) - d
                        if over > 0:
                            cost += DT * (10.0 * r + 20.0 * min(over, 0.3))
                    dp[q], m = d, min(m, d)
                if m < rim[3]:
                    q = min((rim[3] - m) / (rim[3] - rim[2]), 1.0)
                    cost += DT * rim[4] * q * q * (0.1 + av)
            # edges: only square on and slowly
            if _near(E, x, y, cx, cy, cell, n, 9.0) < 0.36:
                al = abs(np.cos(th - _near(Ephi, x, y, cx, cy, cell, n, 0.0)))
                mis = max(1.0 - al * al, 0.0) ** 0.5
                cost += DT * (40.0 * max(mis - 0.10, 0.0) + 4.0 * max(av - v_climb, 0.0) + 3.0 * abs(w))
            # tipping over a wheel: centrifugal force and the slope across the heading add up
            tip = abs(v * w + G * (-_near(gx, x, y, cx, cy, cell, n, 0.0) * s + _near(gy, x, y, cx, cy, cell, n, 0.0) * c))
            if tip > 1.6:
                cost += DT * W_TIP * (tip - 1.6) * (1.0 + 2.0 * max(tip - 2.4, 0.0))
            # stop within what is seen
            if blind < 0:
                sg = 0.25 if v >= 0 else -0.25
                if _near(unseen, x + sg * c, y + sg * s, cx, cy, cell, n, 0.0) < 0.20:
                    blind = trav
                    # price the way there backwards: at distance d before the unseen part the speed may be sqrt(2 a d)
                    for m in range(i + 1):
                        d = blind - X[k, m, 5]
                        va = ((brake * react) ** 2 + 2 * brake * max(d, 0.0)) ** 0.5 - brake * react
                        if m < i and abs(X[k, m, 3]) > va:
                            cost += DT * W_BLIND * (abs(X[k, m, 3]) - va)
                    seen = _near(unseen, x + sg * c, y + sg * s, cx, cy, cell, n, 0.0)
            else:                                                    # not onto it, not even slowly: it may be a drop. Away from it always
                sg = 0.25 if v >= 0 else -0.25
                u = _near(unseen, x + sg * c, y + sg * s, cx, cy, cell, n, 0.0)
                if u < 0.20 and u < seen - 0.002:
                    cost += DT * 5 * W_BLIND * av
                seen = u
            # ... and before whoever may step out of a hidden corner gets here
            dh = max(_near(hidden, x, y, cx, cy, cell, n, 3.0) - ball - r_ped, 0.0)
            if dh < 2.5 and av > 0.5:
                b = react + vp / brake
                va = brake * (-b + (b * b + 2 / brake * max(dh - vp * react, 0.0)) ** 0.5)
                if av > max(va, 0.5):
                    cost += watch * DT * W_CORNER * (av - max(va, 0.5))
            X[k, i, 0], X[k, i, 1], X[k, i, 2], X[k, i, 3], X[k, i, 4], X[k, i, 5] = x, y, th, v, w, trav
            # on a slope: along it, straight, and no stopping among people
            a, b = _near(sx, x, y, cx, cy, cell, n, 0.0), _near(sy, x, y, cx, cy, cell, n, 0.0)
            g = (a * a + b * b) ** 0.5
            ramp = min(max((g - ACROSS[0]) / (ACROSS[1] - ACROSS[0]), 0.0), 1.0)
            if ramp > 0:
                rise, off = (a * c + b * s) / g, (b * c - a * s) / g         # front uphill, and how fast a turn to the left brings it there
                if abs(off) > ALONG:                                 # less than the field asks for the same way, or standing still would pay
                    cost += DT * ramp * 0.7 * (ASKEW[0] + ASKEW[1] * (abs(off) - ALONG)) * av
                    if off * w * (1.0 if rise > -0.2 else -1.0) < 0:
                        cost += DT * ramp * 0.7 * SPIN * abs(w)
                else:
                    cost += DT * ramp * 0.7 * SPIN * max(abs(w) - 0.35, 0.0)
            # people: a line walked at constant speed, blurred by what is not known; the half second in front of somebody
            # belongs to them (pass behind, do not cut across)
            t = (i + 1) * DT + dt_people
            disc = np.exp(-t / 2.5)
            for p in range(np_):
                vx, vy = P[p, 2], P[p, 3]
                sp = (vx * vx + vy * vy) ** 0.5
                px, py = P[p, 0] + vx * t, P[p, 1] + vy * t
                if (x - px) ** 2 + (y - py) ** 2 > 9.0:
                    continue
                sig = 0.05 + min(P[p, 4], 0.3) + (0.16 + 0.35 * min(P[p, 5], 0.5)) * t
                near, gap = 9.0, 9.0
                for q in range(3):
                    off, rr = (0.0, ball) if q == 0 else (arms[2 * q - 1, 0], arms[2 * q - 1, 1])
                    dx, dy = x + off * c - px, y + off * s - py
                    d = (dx * dx + dy * dy) ** 0.5 - rr - P[p, 6]
                    near = min(near, d)
                    if sp > 0.2:
                        a = min(max((dx * vx + dy * vy) / sp, 0.0), 0.55 * sp)
                        d = min(d, ((dx - a * vx / sp) ** 2 + (dy - a * vy / sp) ** 2) ** 0.5 - rr - P[p, 6])
                    gap = min(gap, d)
                if ramp > 0 and near < 2.5:
                    cost += DT * ramp * 2.0 * disc * max(1.0 - av / 0.3, 0.0)
                cost += DT * W_ROOM * disc * max(0.0, 0.85 - near)     # moving or not, 0.8 m from everybody where there is room for it
                cost += DT * W_PERSON * np.exp(-max(gap, -0.2) / (0.10 + 0.55 * sig)) * disc * (0.6 + av)
                q = 0.02 + 0.35 * min(sig, 0.4) - near                 # overlap; what cannot be avoided is to happen standing
                if q > 0:
                    cost += DT * W_BUMP * disc * (0.5 + av) * (1.0 + 2.0 * min(q, 0.4))
            # comfort
            uv = U[k, i, 0]
            cost += 0.02 * min(abs(uv - pv), 1.0) + 0.012 * min(abs(uw - pw), 2.0)
            pv, pw = uv, uw
            cost += DT * (W_BACK * max(0.0, -v) + 0.03 * abs(w))
            a, b = _near(gx, x, y, cx, cy, cell, n, 0.0), _near(gy, x, y, cx, cy, cell, n, 0.0)
            g = (a * a + b * b) ** 0.5
            if g > 0.14 and a * c + b * s < facing(g) * g:          # front too far downhill: no turning, and out of it straight
                cost += DT * (0.5 * W_STALL * abs(w) + 2.0 * av)
            if i == 2:                                               # braking from here ends on free ground, whatever comes after
                L = (1.0 if v > 0 else -1.0) * (v * v / (2 * brake) + 0.05 * av)
                worst = cl
                for m in range(1, 5):
                    worst = min(worst, clearance(D, x + 0.25 * m * L * c, y + 0.25 * m * L * s, c, s, cx, cy, cell, n, ball, arms))
                for m in range(2):
                    worst = min(worst, clearance(D, X[k, m, 0], X[k, m, 1], np.cos(X[k, m, 2]), np.sin(X[k, m, 2]), cx, cy, cell, n, ball, arms))
                if worst < lim:
                    cost += 200.0 + 200.0 * (lim - worst)
            if i == 9 or i == 19 or i == T - 1:
                g = value(V, ang, x, y, th, ox, oy, pc, vmax)
                cost += g * (1.0 if i == T - 1 else 0.15 if i == 9 else 0.10)
        J[k] = cost + 0.05 * v * v
    return J


@njit(cache=True)
def follow(x0, Q, N, s, d0, face_end, vs, las, offs, T, DT, out):
    """Pure pursuit along the polyline Q (normals N, arc length s) at several speeds, look-aheads and side offsets, closed loop
    through a simple unicycle: writes the command sequences to out (K, T, 2)."""
    m = len(Q)
    for k in range(len(vs)):
        x, y, th, v, w = x0[0], x0[1], x0[2], x0[3], x0[4]
        prog = 0
        for i in range(T):
            best = 1e9
            b = prog
            for q in range(prog, min(prog + 12, m)):
                d = (Q[q, 0] + offs[k] * N[q, 0] - x) ** 2 + (Q[q, 1] + offs[k] * N[q, 1] - y) ** 2
                if d < best:
                    best, b = d, q
            prog = b
            la = prog
            while la < m - 1 and s[la] < s[prog] + las[k]:
                la += 1
            tx, ty = Q[la, 0] + offs[k] * N[la, 0] - x, Q[la, 1] + offs[k] * N[la, 1] - y
            dist = (tx * tx + ty * ty) ** 0.5
            if la == m - 1 and dist < 0.12:
                e = (face_end - th + np.pi) % (2 * np.pi) - np.pi
                vc, wc = 0.0, 2.0 * e
            else:
                e = np.arctan2(ty, tx) - th + (0.0 if d0 > 0 else np.pi)
                e = (e + np.pi) % (2 * np.pi) - np.pi
                ce = max(np.cos(e), 0.0)
                vc = min(vs[k] * ce * ce, (4.0 * (s[m - 1] - s[prog] + 0.05)) ** 0.5) * d0
                wc = 2.6 * e
            wc = min(max(wc, -W_MAX), W_MAX)
            out[k, i, 0], out[k, i, 1] = vc, wc
            v += min(max((vc - v) / 0.12, -4.0), 4.0) * DT
            w += min(max((wc - w) / 0.12, -12.0), 12.0) * DT
            th += w * DT
            x += v * np.cos(th) * DT
            y += v * np.sin(th) * DT
