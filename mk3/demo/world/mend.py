"""Last touches on the finished ground, after everything has found its place on it (litter, wind): what lies there lies where it lay, the physics (layout.py) is not touched.

    setts()   the band of setts between kerb and slabs once more, now with every stone and joint wherever a camera of the film comes near, and every row closed at
              its edges: a stone that stands higher than its neighbour shows a side, not a slit
    joints()  sand, grit and moss in all joints between the slabs of pavement and square, along the band of setts and behind the kerb, up to the edges of the stones,
              here washed out, there full and a little over the edge. Nowhere more than 1 mm above the stones."""
import bpy
import numpy as np

import bl
import layout as L
from bl import MB

NEAR = (-12.4, 9.0)                                          # y range in which the setts have their relief in the picture; in the physics it is L.CORRIDOR
Q = L.X_KERB + L.KERB_W + 0.004, L.X_BAND - 0.004            # the band's own edges


class Noise:
    """Smooth random numbers in the plane, about -1 .. 1, period 256 cells."""

    def __init__(self, seed):
        self.r = np.random.default_rng(seed)
        self.g = {}

    def __call__(self, x, y, d):
        if d not in self.g:
            self.g[d] = self.r.uniform(-1, 1, (256, 256)), float(self.r.uniform(0, 6.28))
        g, a = self.g[d]
        x, y = (x * np.cos(a) - y * np.sin(a)) / d, (x * np.sin(a) + y * np.cos(a)) / d
        i, j = np.floor(x).astype(int), np.floor(y).astype(int)
        u, v = x - i, y - j
        u, v = (3 - 2 * u) * u * u, (3 - 2 * v) * v * v
        q = lambda m, n: g[(i + m) % 256, (j + n) % 256]                                                              # noqa: E731
        return 1.5 * ((1 - u) * ((1 - v) * q(0, 0) + v * q(0, 1)) + u * ((1 - v) * q(1, 0) + v * q(1, 1)))


def sett_top(x, y):
    """Height of the setts as this picture has them."""
    near = (y > NEAR[0]) & (y < NEAR[1] - 0.2)
    return np.where(near, L.sett_z(x, y), L.sett_plane(x, y))


def setts(coll):
    import ground
    old = bpy.data.objects["setts"]
    was = lambda x, y: np.where((y > L.CORRIDOR[0] - 0.7) & (y < L.CORRIDOR[1] + 0.7), L.sett_z(x, y), L.sett_plane(x, y))      # noqa: E731
    me = old.data
    bpy.data.objects.remove(old)
    bpy.data.meshes.remove(me)
    ground.setts(coll, NEAR, closed=True)
    n = 0                                                     # what lay on the plane of the crowns lies on the stones or in the joint now
    for o in [o for o in coll.objects if o.type == "MESH" and o.name.startswith(("lit_", "cigarette", "fallen_leaves"))]:
        if len(o.modifiers) or not np.allclose(np.array(o.matrix_world), np.eye(4)):
            continue
        v, t = bl.arrays(o.data)
        v = v.astype(float)
        c = np.arange(len(v))
        while True:                                           # connected pieces
            m = c.copy()
            for a, b in ((0, 1), (1, 2), (2, 0)):
                np.minimum.at(m, t[:, a], c[t[:, b]])
                np.minimum.at(m, t[:, b], c[t[:, a]])
            m = m[m]
            if (m == c).all():
                break
            c = m
        inside = (v[:, 0] > Q[0]) & (v[:, 0] < Q[1]) & (v[:, 1] > NEAR[0]) & (v[:, 1] < NEAR[1])
        key, inv = np.unique(c, return_inverse=True)
        whole = np.ones(len(key), bool)
        np.logical_and.at(whole, inv, inside)
        a, b = np.full(len(key), 9.0), np.full(len(key), 9.0)
        np.minimum.at(a, inv, v[:, 2] - was(v[:, 0], v[:, 1]))
        np.minimum.at(b, inv, v[:, 2] - sett_top(v[:, 0], v[:, 1]))
        d = np.where(whole & (a < 0.02) & (b - a > 4e-4), b - a, 0.0)
        if d.any():
            v[:, 2] -= d[inv]
            o.data.vertices.foreach_set("co", v.astype(np.float32).ravel())
            o.data.update()
            n += int((d > 0).sum())
    print("  setts:", n, "small things let down into the joints")


def stones():
    """Every slab with its top: x, y, hx, hy, z, rx, ry, half the joint in x and y, bevel."""
    out = [(s["x"], s["y"], s["lx"] / 2, s["ly"] / 2, s["z"], s["rx"], s["ry"], *dict(pave=(0.003, 0.003, 0.0028), square=(0.00375, 0.00375, 0.0028), thr=(0.002, 0.003, 0.002))[s["region"]]) for s in L.slabs()]
    for y0, y1 in ((L.Y_S, L.STAIR_Y[0] - 0.2), (L.STAIR_Y[1] + 0.2, L.RAMP["y0"] - L.RWALL), (L.RAMP["y1"] + L.RWALL, L.Y_N)):               # the edging stones of ground.paving()
        n = max(1, int(round((y1 - y0) / 0.9)))
        out += [((L.X_SQ + 0.24 + L.X_NOSE) / 2, y0 + (y1 - y0) * (j + 0.5) / n, (L.X_NOSE - L.X_SQ - 0.246) / 2, ((y1 - y0) / n - 0.006) / 2, L.Z2, 0.0, 0.0, 0.003, 0.003, 0.002) for j in range(n)]
    return np.array(out)


def joints(coll):
    import ground
    S, N = stones(), Noise(808)
    x, y, hx, hy, z, rx, ry, jx, jy, bev = S.T
    top = lambda i, p: z[i] - ry[i] * (p[..., 0] - x[i]) + rx[i] * (p[..., 1] - y[i])                                 # noqa: E731
    floor = lambda p, i: ground.bed(p[..., 0], p[..., 1]) + (L.Z1 if z[i] < 0.6 else L.Z2) + 0.0034                   # noqa: E731  where the sides of the slabs end

    def depth(p):                                             # of the filling under the edge of the stones: washed out, full, grains
        a, b = p[..., 0], p[..., 1]
        d = 0.0030 + 0.0026 * N(a, b, 1.1) + 0.0021 * N(a, b, 0.21) + 0.0010 * N(a, b, 0.035) + 0.0007 * N(a, b, 0.009)
        return np.clip(d, -0.0009, 0.0085)

    def spill(p, d):                                          # how far it lies over the edge where it is full
        return 0.0004 + np.clip((0.0010 - d) / 0.0016, 0, 1) * (0.0025 + 0.010 * np.clip(N(p[..., 0], p[..., 1], 0.013) + 0.35, 0, 1.2))
    side = lambda yy: sett_top(np.full_like(yy, Q[1] - 0.006), yy)                                                    # noqa: E731
    b = MB(809)
    F, V, A, n = [], [], [], 0

    def strip(P, sign):
        nonlocal n
        k, m = P.shape[:2]
        i, j = np.meshgrid(np.arange(k - 1), np.arange(m - 1), indexing="ij")
        f = np.stack([i * m + j, (i + 1) * m + j, (i + 1) * m + j + 1, i * m + j + 1], -1).reshape(-1, 4) + n
        F.append(f if sign > 0 else f[:, ::-1])
        V.append(P.reshape(-1, 3))
        q = np.gradient(P, axis=0)
        w = np.gradient(P, axis=1)
        A.append((bl.unit(np.cross(q, w)) * sign).reshape(-1, 3))
        n += k * m
    near = np.abs(x[:, None] - x[None]) - hx[:, None] - hx[None] < 0.02
    near &= np.abs(y[:, None] - y[None]) - hy[:, None] - hy[None] < 0.02
    for i in range(len(S)):
        around = np.flatnonzero(near[i] & (np.abs(z - z[i]) < 0.03))
        step = 0.006 if -13.0 < y[i] < 10.5 or z[i] > 0.6 else 0.025
        for ax, sg in ((0, 1), (0, -1), (1, 1), (1, -1)):     # the edge that looks along +-x, +-y
            h, l, j, jl = (hx[i], hy[i], jx[i], jy[i]) if ax == 0 else (hy[i], hx[i], jy[i], jx[i])
            s = np.linspace(-1, 1, max(3, int(2 * l / step) + 1))
            c = np.array([x[i], y[i]])

            def at(off, ll):                                   # points `off` outside the edge, from -ll to ll along it
                p = np.empty((len(s), 2))
                p[:, ax], p[:, 1 - ax] = c[ax] + sg * (h + off), c[1 - ax] + s * ll
                return p
            o = at(j, l + jl)                                  # the middle of the joint, up to the middle of the crossing
            T = np.full(len(s), 9.0)
            for k in around:                                   # below the lowest stone that stands there
                q = np.stack([np.clip(o[:, 0], x[k] - hx[k], x[k] + hx[k]), np.clip(o[:, 1], y[k] - hy[k], y[k] + hy[k])], 1)
                T = np.where(np.hypot(*(o - q).T) < 1.5 * max(jx[k], jy[k]) + 1e-5, np.minimum(T, top(k, q)), T)
            if ax == 0 and sg < 0 and abs(o[0, 0] - L.X_BAND) < 1e-4:
                T = np.minimum(T, side(o[:, 1]))
            zo = np.maximum(T - depth(o), floor(o, i))
            e = at(0.0, l)
            d = depth(e)
            ze = np.maximum(top(i, e) - d, floor(e, i))
            d = top(i, e) - ze
            g = np.maximum(bev[i] - d, 0) + spill(e, d)
            g = np.minimum(g, 0.4 * min(hx[i], hy[i]))
            q = at(0.0, l)
            q[:, ax] -= sg * g
            q[:, 1 - ax] = c[1 - ax] + s * (l - np.minimum(g, 0.3 * l))
            zi = np.minimum(ze, top(i, q) - 0.0004)
            P = np.stack([np.column_stack([o, zo]), np.column_stack([e, ze]), np.column_stack([q, zi])], 1)
            strip(P, (-1 if ax else 1) * sg)
    # the band of setts: towards the slabs, towards the kerb
    yy = np.arange(L.Y_S - 11.99, L.Y_N + 11.4, 0.006)
    K = [k for k in L.kerbs()]
    k0, kz, kd = np.array([k["y0"] for k in K]), np.array([k["z"] for k in K]), np.array([k["dx"] for k in K])
    kk = np.clip(np.searchsorted(k0, yy, "right") - 1, 0, len(K) - 1)
    for sg in (1, -1):
        e = np.column_stack([np.full(len(yy), Q[1] if sg > 0 else Q[0]), yy])
        own = sett_top(e[:, 0] - sg * 0.006, yy)
        o = e.copy()
        o[:, 0] = L.X_BAND if sg > 0 else L.X_KERB + L.KERB_W + kd[kk] - 0.0006
        if sg > 0:
            T = own.copy()
            for i in np.flatnonzero(np.abs(x - hx - jx - L.X_BAND) < 1e-4):
                m = np.abs(yy - y[i]) < hy[i] + 1.5 * jy[i]
                T[m] = np.minimum(T[m], top(i, np.column_stack([np.full(m.sum(), x[i] - hx[i]), np.clip(yy[m], y[i] - hy[i], y[i] + hy[i])])))
            low = L.Z1 + ground.bed(o[:, 0], yy) + 0.0034
        else:
            T, low = np.minimum(own, kz[kk]), np.full(len(yy), L.Z1 - 0.012)
        zo, d = np.maximum(T - depth(o), low), depth(e)
        ze = np.maximum(own - d, L.sett_sand(e[:, 0] - sg * 0.001, yy) - 0.002)
        q = e.copy()
        q[:, 0] -= sg * spill(e, d)
        zi = np.minimum(ze, own - 0.0004)
        strip(np.stack([np.column_stack([o, zo]), np.column_stack([e, ze]), np.column_stack([q, zi])], 1), sg)
    V, A = np.concatenate(V), np.concatenate(A)
    b.raw(V, np.concatenate(F), "sett_sand", V[:, :2], A, uvoff=False)
    b.obj("trace_sand", coll)
    print("  sand in the joints:", len(V), "points, highest above a slab", round(1e3 * 0.0009, 2), "mm")


def build(coll):
    bpy.context.view_layer.update()
    setts(coll)
    joints(coll)
