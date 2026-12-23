"""The old retaining walls, stone by stone, and what rain, feet and years have done to them and to the ramp between them.

Plan (numpy alone; prep.py uses it for the stains, build_scene.py for the stones, so both know the same joints):
  LOOPS   outline of every wall of layout.WALLS and layout.CHEEKS, stood back L.WALL_IN below the coping
  plan()  the courses: real corner stones that show two faces (at the thin ends three), the others 0.38 to 0.85 m long, no joint above a joint
prep:     stains()  assets/derived/walls.png: every face unrolled, 4 mm a pixel: R crust below the joints of the coping, G splashed earth at the foot, B moss
          ramp()    assets/derived/ramp.png, 3 mm a pixel: R dirt (0.5 none, less: worn bright), G smooth (trowelled margin, soles), B mended
          relief()  assets/derived/relief.npz: heights of the scans
build:    walls()   the stones: each face its own piece of the scan with its relief of up to 15 mm, worn arrises, chips, mortar set back
Nothing stands out further than the coping: outer planes and heights, and so the physics, are those of layout.py."""
import math
import os

import numpy as np

import layout as L

HERE = os.path.dirname(os.path.abspath(__file__))
DER = os.path.join(HERE, "assets", "derived")
PX, ZB, ZT, WIDE = 0.004, 0.02, 1.42, 4096                     # stains: metres a pixel, lowest and highest place, width of the picture
COURSES = (1.4095, 1.115, 0.775, 0.475, 0.10, -0.05)          # upper edges of the courses, the same in all walls
UP = np.array([0, 0, 1.0])
# scans: size (m), relief (m from black to white), stones in it (left, right, upper, lower edge as parts of the picture; beyond 1: it repeats)
SCANS = {"wall_old_s": ("ph/sandstone_blocks_05_4k", 3.0, 0.034, (
    (0.030, 0.224, 0.018, 0.156), (0.240, 0.404, 0.018, 0.156), (0.418, 0.636, 0.018, 0.156), (0.650, 0.846, 0.018, 0.156), (0.860, 1.016, 0.018, 0.152), (-0.030, 0.290, 0.172, 0.312), (0.304, 0.752, 0.174, 0.310),
    (0.778, 0.968, 0.172, 0.312), (-0.060, 0.130, 0.328, 0.466), (0.144, 0.310, 0.328, 0.466), (0.324, 0.492, 0.328, 0.462), (0.504, 0.664, 0.328, 0.466), (0.678, 0.914, 0.328, 0.466), (-0.070, 0.122, 0.486, 0.622),
    (0.134, 0.346, 0.486, 0.622), (0.360, 0.426, 0.486, 0.620), (0.438, 0.618, 0.486, 0.622), (0.632, 0.888, 0.486, 0.620), (0.020, 0.190, 0.640, 0.736), (0.206, 0.402, 0.640, 0.736), (0.416, 0.570, 0.640, 0.738),
    (0.582, 0.730, 0.640, 0.738), (0.742, 1.000, 0.640, 0.738), (0.128, 0.340, 0.754, 0.850), (0.352, 0.408, 0.754, 0.846), (0.420, 0.806, 0.758, 0.852), (0.822, 1.112, 0.758, 0.850), (0.178, 0.496, 0.872, 1.000),
    (0.508, 0.720, 0.872, 1.000), (0.734, 0.892, 0.872, 1.000), (0.908, 1.166, 0.872, 1.000))),
         "wall_old_l": ("ph/large_sandstone_blocks_01_2k", 1.75, 0.012, (
    (0.905, 1.255, 0.072, 0.302), (0.265, 0.572, 0.072, 0.302), (0.590, 0.878, 0.076, 0.302), (0.206, 0.495, 0.318, 0.565), (0.510, 0.835, 0.318, 0.565), (0.852, 1.195, 0.318, 0.565), (0.440, 0.920, 0.585, 0.815),
    (0.935, 1.285, 0.585, 0.815), (0.138, 0.508, 0.838, 1.060), (0.735, 1.120, 0.838, 1.060)))}


def unit(v):
    v = np.asarray(v, float)
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


# ------------------------------------------------------------------ plan
class Loop:
    """Outline of a wall: corners against the clock seen from above, s the way round it, starting at the corner (x0, y1)."""

    def __init__(self, name, C, top, leaks, tight=()):
        self.name, self.top = name, top
        self.C = np.array(C, float)
        self.m = len(C)
        d = np.roll(self.C, -1, 0) - self.C
        self.ln = np.linalg.norm(d, axis=1)
        self.t = d / self.ln[:, None]
        self.n = np.stack([self.t[:, 1], -self.t[:, 0]], 1)
        self.at = np.concatenate([[0], np.cumsum(self.ln)])  # corners along s, the last one is the first again
        self.P = float(self.at[-1])
        self.leaks = leaks                                   # joints of the coping: coordinates on the sides along x, on the sides along y
        self.tight = tight                                   # corners that meet the mortar of the next wall: little worn
        self.r = np.random.default_rng(sum(map(ord, name)) + 9000)
        # how far the plain outline of every side stands behind the shape that a wheel touches (campus.py: WALL_IN behind the coping, as the outline here): the ends
        # and the walls along x 1 mm, the others not at all
        self.near = np.where((np.abs(self.n[:, 1]) > 0.5) & (not name.startswith("stair")), 0.001, 0.0)

    def side(self, s):
        return np.clip(np.searchsorted(self.at, np.mod(s, self.P), "right") - 1, 0, self.m - 1)

    def xy(self, s):
        s = np.mod(s, self.P)
        i = self.side(s)
        return self.C[i] + self.t[i] * (s - self.at[i])[..., None]

    def back(self, s, high):
        """Nothing that is seen lies in front of what is touched: (how far the stones are pushed back at s, high above the ground; the most they may come out).
        8.5 mm, less at the corners, which are dressed true, and at the foot, where the paving meets the wall."""
        s = np.mod(s, self.P)
        near = self.near[self.side(s)]
        c = np.min([np.abs(np.mod(s - a + self.P / 2, self.P) - self.P / 2) for a in self.at[:-1]], 0)
        soft = lambda x: (lambda t: t * t * (3 - 2 * t))(np.clip(x, 0, 1))                      # noqa: E731
        return 0.0085 * soft(c / 0.045) * soft((high - 0.02) / 0.12), -(near - 0.0004)

    def ztop(self, s):
        return self.top(self.xy(s)[..., 0])

    def ground(self, s, i=None):
        """height of the ground in front of the wall"""
        q = self.xy(s) + self.n[self.side(s) if i is None else np.full(np.shape(s), i)] * (L.WALL_IN + 0.035)
        g = L.ground(q[..., 0], q[..., 1])                    # that is the ground of the square; south of the terrace, in front of the pink house, the pavement goes on
        return np.where((q[..., 1] < L.WALLS[5][3] + 0.24 - 0.001) & (q[..., 0] < L.WALLS[5][2]), L.Z1, g)


def loops():
    out, g, h = [], L.WALL_IN, L.COPING
    W, leak = {w[0]: w for w in L.WALLS}, {}
    for n, x0, x1, y0, y1, _z0, z1 in L.WALLS:
        a, c = (y0, y1) if y1 - y0 > x1 - x0 else (x0, x1)
        k = max(1, int(round((c - a) / 1.15)))               # as ground.walls lays the coping
        leak[n] = [a + (c - a) * i / k for i in range(k + 1)]
    top = lambda x, z=L.WALLS[0][6] - h: np.full(np.shape(x), z)                               # noqa: E731
    four = lambda x0, x1, y0, y1: [(x0, y1), (x0, y0), (x1, y0), (x1, y1)]                      # noqa: E731
    for n, tight in (("terrace_wall1", (0, 3)), ("south_wall", (0,))):
        _, x0, x1, y0, y1, *_ = W[n]
        out.append(Loop(n, four(x0 + g, x1 - g, y0 + 0.001, y1 - 0.001), top, ([], leak[n]) if n[0] == "t" else (leak[n], []), tight))
    # the walls of the ramp are bonded into the terrace wall: one outline, stones that go round the corner, no straight joint between the two
    _, x0, x1, y0, _y, *_ = W["terrace_wall2"]
    _, _x, X1, Y0, Y1, *_ = W["rampwall3"]
    out.append(Loop("terrace_wall2", [(x0 + g, Y1 - 0.001), (x0 + g, y0 + 0.001), (x1 - g, y0 + 0.001), (x1 - g, Y0 + 0.001), (X1 - g, Y0 + 0.001), (X1 - g, Y1 - 0.001)], top, (leak["rampwall3"], leak["terrace_wall2"]), (1, 2)))
    _, x0, x1, _y, y1, *_ = W["terrace_wall3"]
    _, _x, X1, Y0, Y1, *_ = W["rampwall5"]
    out.append(Loop("terrace_wall3", [(x0 + g, y1 - 0.001), (x0 + g, Y0 + 0.001), (X1 - g, Y0 + 0.001), (X1 - g, Y1 - 0.001), (x1 - g, Y1 - 0.001), (x1 - g, y1 - 0.001)], top, (leak["rampwall5"], leak["terrace_wall3"])))
    C = L.CHEEKS
    x0, xs, x1, z0, z1 = C["x0"], L.X_SQ, C["x1"], C["z0"], C["z1"]
    k = (z1 - z0) / (xs - x0)
    f = lambda x: np.minimum(z1 - h, z0 + (x - x0) * k - h / math.cos(math.atan(k)))           # noqa: E731
    for j, (y0, y1) in enumerate(C["y"]):
        out.append(Loop(f"stair_cheek{j}", four(x0 + g, x1 - g, y0 + g, y1 - g), f, ([x0 + 0.03, (x0 + xs) / 2, xs], [])))
    return out


def plan(w):
    """[(course, from s, to s)] of one wall, s may run below 0 or beyond the length: the stone goes round the corner there."""
    r, out, above = np.random.default_rng(sum(map(ord, w.name)) + 500), [], []
    long = [i for i in range(w.m) if w.ln[i] >= 0.5]
    for c, (z1, z0) in enumerate(zip(COURSES[:-1], COURSES[1:])):
        cuts = []
        ends = {}                                             # how far the corner stones reach into the long sides
        for i in long:
            q = (0.46, 0.27) if (c + (i > 1)) % 2 else (0.27, 0.46)
            ends[i] = [q[0] + r.uniform(-0.05, 0.07), q[1] + r.uniform(-0.05, 0.07)]
        for i in long:
            a, b = w.at[i] + ends[i][0], w.at[i] + w.ln[i] - ends[i][1]
            if b - a < 0.25:
                m = w.at[i] + w.ln[i] * r.uniform(0.40, 0.60)
                cuts.append((i, [m]))
                continue
            best = None
            for _ in range(60):
                k = max(1, int(round((b - a) / r.uniform(0.50, 0.66))))
                g = r.uniform(0.66, 1.42, k)
                q = a + (b - a) * np.concatenate([[0], np.cumsum(g) / g.sum()])
                e = min([abs(u - v) for u in q for v in above] or [1.0])
                if best is None or e > best[0]:
                    best = (e, q)
                if e > 0.09:
                    break
            cuts.append((i, list(best[1])))
        above = [u for _, q in cuts for u in q]
        flat = [u for _, q in cuts for u in q]
        for a, b in zip(flat, flat[1:] + [flat[0] + w.P]):
            out.append((c, a, b))
    return out


def strips(W):
    """Where each face lies in walls.png: {(wall, side): (column, row of the lowest place)}, height of the picture. Rows counted from below."""
    high, at, x, y = int((ZT - ZB) / PX) + 6, {}, 3, 3
    for w in W:
        for i in range(w.m):
            n = int(w.ln[i] / PX) + 8
            m = 0
            while m < n:                                      # longer than the picture is wide: never the case with these walls
                if x + n > WIDE:
                    x, y = 3, y + high
                at[w.name, i] = (x, y)
                x, m = x + n, n
    return at, y + high


# ------------------------------------------------------------------ prep
def _cloud(r, shape, *s):
    from scipy import ndimage as nd
    g = nd.gaussian_filter(r.normal(0, 1, shape).astype(np.float32), s if len(s) > 1 else s[0], mode="reflect")
    return (g - g.mean()) / g.std()


def stains():
    from PIL import Image
    from scipy import ndimage as nd
    W = loops()
    at, high = strips(W)
    im = np.zeros((high, WIDE, 3), np.float32)
    sun = np.array([math.cos(math.radians(L.SUN["az"])), math.sin(math.radians(L.SUN["az"]))])
    for w in W:
        B = plan(w)
        for i in range(w.m):
            r = np.random.default_rng(sum(map(ord, w.name)) * 7 + i)
            n = int(w.ln[i] / PX) + 4
            rows = int((ZT - ZB) / PX) + 2
            s = np.clip((np.arange(n) - 1) * PX, 0.001, w.ln[i] - 0.001) + w.at[i]
            z = ZB + (np.arange(rows) - 1) * PX
            top, gr = w.ztop(s), np.asarray(w.ground(s, i), float)
            Z = z[:, None]
            hg, ht = Z - gr[None], top[None] - Z              # above the ground, below the coping
            big, mid, small = _cloud(r, hg.shape, 60), _cloud(r, hg.shape, 14), _cloud(r, hg.shape, 3)
            # water from the joints of the coping: drops that wander, meet, and leave their dirt where they dry up
            dep = np.zeros(hg.shape, np.float32)
            pot = nd.gaussian_filter(r.normal(0, 1, hg.shape), (30, 4))
            pull = -np.gradient(pot / pot.std(), axis=1)
            ax = 0 if abs(w.t[i][0]) > 0.5 else 1
            src = []
            if w.ln[i] > 0.5:
                for p in w.leaks[ax]:
                    k = (p - w.C[i][ax]) * w.t[i][ax]
                    if -0.02 < k < w.ln[i] + 0.02:
                        src.append((k, r.lognormal(0.0, 0.55)))
                for _ in range(int(w.ln[i] / 0.7)):           # a stone whose drip is worn away here and there
                    src.append((r.uniform(0, w.ln[i]), 0.30 * r.lognormal(0, 0.5)))
            else:
                src.append((w.ln[i] * r.uniform(0.3, 0.7), 0.6))
            for k, a in src:
                a = min(a, 2.4)
                m = int(700 * a)
                x = k / PX + 1 + r.normal(0, 2.0 + 4.5 * min(a, 1.5), m)
                v = np.zeros(m)
                left = r.exponential(0.16 + 0.30 * a, m) / PX
                j0 = int((np.interp(k + w.at[i], s, top) - ZB) / PX) + 1
                for j in range(min(j0, rows - 1), 0, -1):
                    c = np.clip(x.astype(int), 0, n - 1)
                    v = 0.82 * v + r.normal(0, 0.10, len(v)) + 0.9 * pull[j, c]
                    x = x + np.clip(v, -0.9, 0.9)
                    if any(abs(z[j] - q) < PX / 2 for q in COURSES):      # caught by a joint
                        u = r.random(len(x)) < 0.35
                        x = x + u * r.normal(0, 7, len(x))
                    left -= 1
                    ok = left > 0
                    if not ok.any():
                        break
                    x, v, left = x[ok], v[ok], left[ok]
                    np.add.at(dep[j], np.clip(x.astype(int), 0, n - 1), np.float32(1.0))
            thin = 1 - np.exp(-nd.gaussian_filter(dep, (2.0, 0.9)) / 7.0)
            broad = 1 - np.exp(-nd.gaussian_filter(dep, (10, 7)) / 6.0)
            dark = 0.62 * thin + 0.62 * broad * np.clip(0.75 + 0.45 * mid + 0.2 * small, 0, 1.4)
            dark += 0.75 * np.exp(-np.maximum(ht, 0) / np.clip(0.035 + 0.028 * _cloud(r, (1, n), 0.01, 18), 0.006, 0.2)) * np.clip(0.7 + 0.4 * small, 0, 1)      # never washed: right under the coping
            dark += 0.12 + 0.36 * np.clip(big - 0.15, 0, 1.6) * np.clip(0.8 + 0.5 * mid, 0, 1.6)
            dark -= 0.18 * np.clip(-big - 0.6, 0, 1)
            shade = 1.0 - max(0.0, float(w.n[i] @ sun))       # 0.23 .. 1
            wet = np.exp(-np.maximum(hg, 0) / np.clip(0.105 + 0.050 * _cloud(r, (1, n), 0.01, 35) + 0.022 * mid, 0.03, 0.3))      # splashes and damp from below
            line = np.clip(1.4 - np.maximum(hg, 0) / np.clip(0.016 + 0.012 * _cloud(r, (1, n), 0.01, 10), 0.004, 0.06), 0, 1)      # earth packed in the corner
            foot = np.maximum(1.05 * wet * np.clip(0.85 + 0.35 * mid + 0.25 * small, 0, 1.3), line)
            spots = _cloud(r, hg.shape, 1.1)
            foot = np.maximum(foot, 0.55 * np.clip((spots - 2.1 - hg / 0.25) / 0.5, 0, 1))                   # single splashes higher up
            jt = np.zeros(hg.shape, bool)                      # joints of the stones: moss holds on there
            for q in COURSES:
                jt[np.abs(z - q) < 0.007] = True
            for c, a, b in B:
                for q in (a, b):
                    k = np.mod(q, w.P) - w.at[i]
                    if 0 < k < w.ln[i]:
                        jt[(z < COURSES[c]) & (z > COURSES[c + 1]), max(0, int(k / PX)):int(k / PX) + 3] = True
            jt = nd.gaussian_filter(jt.astype(np.float32), 1.6) * 2.2
            damp = np.exp(-np.maximum(hg, 0) / (0.10 + 0.22 * shade))
            moss = np.clip((mid * 0.55 + small * 0.45 + 1.7 * damp * (0.30 + 0.70 * shade) + 1.5 * jt * damp - 1.95) / 0.9, 0, 1)
            x, y = at[w.name, i]
            im[y:y + rows, x:x + n] = np.clip(np.stack([dark, foot, moss], -1), 0, 1)
            im[y:y + rows, x - 1] = im[y:y + rows, x]
    Image.fromarray((im[::-1] * 255 + 0.5).astype(np.uint8)).save(os.path.join(DER, "walls.png"))
    print("walls", im.shape, "crust %.2f, earth %.2f, moss %.3f" % tuple(im[im.sum(-1) > 0].mean(0)))


def fields():
    """Joints of the ramp, which was cast in four pieces."""
    return [L.X_RAMP + 0.003] + [L.X_RAMP + 1.6 * i for i in range(1, 4)] + [L.X_RAMP + L.RAMP_RUN - 0.004]


def ramp():
    from PIL import Image
    from scipy import ndimage as nd
    d, y0, y1, x0, x1 = 0.003, L.RAMP["y0"], L.RAMP["y1"], L.X_RAMP, L.X_RAMP + L.RAMP_RUN
    W, H = int(round((x1 - x0) / d)), int(round((y1 - y0) / d))
    X, Y = np.meshgrid(x0 + (np.arange(W) + 0.5) * d, y0 + (np.arange(H) + 0.5) * d)
    r = np.random.default_rng(83)
    big, mid, small = _cloud(r, X.shape, 90), _cloud(r, X.shape, 22), _cloud(r, X.shape, 5)
    fine = _cloud(r, X.shape, 1.3)
    F = fields()
    jx = np.min([np.abs(X - q) for q in F], 0)                # to the next joint
    e = np.minimum(Y - y0, y1 - Y)                             # to the wall
    dirt = 0.10 * big + 0.05 * mid + 0.03 * small
    # trowelled margin round every field, the broom stops short of it, by hand
    m = 0.062 + 0.006 * nd.gaussian_filter1d(r.normal(0, 1, W), 70)[None] * 9 + 0.0022 * small
    smooth = np.clip((m - np.minimum(jx, e)) / 0.012 + 0.5, 0, 1)
    dirt += 0.07 * smooth * (1 + 0.4 * mid)
    # where feet go: up the middle, nearer to the rail on the way down
    way = np.exp(-((Y - 3.60 - 0.10 * np.sin(X * 0.9)) / 0.42) ** 2) + 0.55 * np.exp(-((Y - 4.32 - 0.05 * np.sin(X * 1.7 + 1)) / 0.22) ** 2)
    way = way * np.clip(0.9 + 0.20 * mid + 0.15 * big, 0, 1.3)
    dirt += 0.13 - 0.30 * np.clip(way, 0, 1)
    smooth = np.maximum(smooth, 0.55 * np.clip(way, 0, 1) * np.clip(0.7 + 0.3 * small, 0, 1))
    # earth and dust along the walls, thicker on the way down, washed into tongues
    rag = np.clip(1 + 0.38 * nd.gaussian_filter1d(_cloud(r, X.shape, 9, 30), 3, axis=0) + 0.22 * small, 0.35, 2.6)
    low = (1.25 - 0.55 * (X - x0) / (x1 - x0)) * np.where(X > L.X_SQ, 1.0, 0.0) + 1e-3
    dirt += 0.95 * np.exp(-(e * rag / (0.040 * low)) ** 1.5) + 0.36 * np.exp(-(e * rag / (0.17 * low)) ** 1.2)
    dirt += 0.55 * np.exp(-(jx / 0.007) ** 1.4) + 0.16 * np.exp(-jx * rag / 0.05)
    dirt += 0.22 * np.exp(-(X - x0) * rag / 0.25)
    dirt += np.where(X < L.X_SQ, 0.55 * np.exp(-(e * rag / 0.012) ** 1.5) - 0.12 * np.exp(-((e - 0.03) * rag / 0.05) ** 2), 0)      # the free edges below the walls: kicked, worn pale
    # water runs down the ramp: faint lines
    run = _cloud(r, X.shape, 3, 150)
    dirt += 0.07 * np.clip(run - 0.4, 0, 2)

    def track(P, w, a):
        t = np.linspace(0, len(P) - 1, 900)
        P = np.array(P, float)
        c = np.stack([np.interp(t, np.arange(len(P)), P[:, k]) for k in (0, 1)], 1)
        c[:, 0], c[:, 1] = nd.gaussian_filter1d(c[:, 0], 60, mode="nearest"), nd.gaussian_filter1d(c[:, 1], 60, mode="nearest")
        m = np.zeros(X.shape, np.float32)
        i, j = ((c[:, 0] - x0) / d).astype(int), ((c[:, 1] - y0) / d).astype(int)
        ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
        s = np.clip(0.80 + 0.35 * nd.gaussian_filter1d(r.normal(0, 1, 900), 45) * 9, 0.15, 1.2) * np.clip(np.minimum(t, len(P) - 1 - t) * 3, 0, 1)
        m[j[ok], i[ok]] = s[ok]
        k = max(1, int(round(w / d)))
        m = nd.maximum_filter(m, footprint=np.hypot(*np.mgrid[-k - 3:k + 4, -k - 3:k + 4]) <= k + 0.2)
        return a * nd.gaussian_filter(m, 2.2) * np.clip(0.70 + 0.35 * small + 0.35 * fine, 0, 1.4)
    for w, a, P in ((0.010, 0.15, [(7.9, 3.1), (9.4, 3.35), (11.2, 3.30), (12.9, 3.6), (14.5, 3.4)]), (0.010, 0.13, [(7.9, 3.85), (9.4, 4.05), (11.2, 4.02), (12.9, 4.28), (14.5, 4.1)]),       # a delivery trolley
                    (0.014, 0.17, [(14.5, 3.0), (12.6, 3.15), (10.9, 3.9), (9.2, 4.1), (7.9, 3.7)]), (0.008, 0.13, [(14.5, 3.95), (12.8, 3.5), (11.0, 3.45), (9.6, 2.95), (7.9, 2.9)])):       # a bicycle
        dirt += track(P, w, a)
    # a mug of coffee, long ago; oil drops
    for cx, cy, R0, s in ((12.35, 3.05, 0.085, 0.42), (9.05, 4.25, 0.045, 0.35), (10.25, 2.95, 0.03, 0.45), (13.4, 4.1, 0.06, 0.30)):
        q = np.hypot(X - cx, Y - cy) * (1 + 0.16 * mid + 0.05 * small) / R0
        dirt += s * (np.exp(-q ** 6) * 0.55 + 0.6 * np.exp(-((q - 0.97) / 0.10) ** 2))
        dirt += 0.5 * s * np.exp(-((Y - cy - 0.02 * np.sin((X - cx) * 9)) / 0.011) ** 2) * np.clip((cx - X) / 0.05, 0, 1) * np.exp(-np.maximum(cx - X, 0) / 0.28)
    gum = np.zeros(X.shape)
    for _ in range(34):                                       # chewing gum, black with age, a few still pale
        cx, cy = r.uniform(x0, x1), np.clip(r.normal(3.65, 0.5), y0 + 0.1, y1 - 0.1)
        q = np.hypot((X - cx) * r.uniform(0.8, 1.2), Y - cy) / r.uniform(0.008, 0.016) * (1 + 0.10 * small)
        gum += np.clip((1.05 - q) / 0.15, 0, 1) * (0.62 if r.random() < 0.8 else -0.38)
    # two hairline cracks, one along the way a van once took, and what was mended
    for P in ([(9.62, 2.6), (9.95, 3.0), (10.05, 3.45), (10.42, 3.9), (10.50, 4.35), (10.86, 4.8)], [(12.80, 4.8), (13.05, 4.42), (13.02, 4.05), (13.35, 3.8)]):
        t = np.linspace(0, len(P) - 1, 1600)
        c = np.stack([np.interp(t, np.arange(len(P)), np.array(P)[:, k]) for k in (0, 1)], 1)
        c += np.cumsum(r.normal(0, 0.0016, c.shape), 0) * np.sin(np.linspace(0, np.pi, len(t)))[:, None]
        i, j = np.clip(((c[:, 0] - x0) / d).astype(int), 0, W - 1), np.clip(((c[:, 1] - y0) / d).astype(int), 0, H - 1)
        m = np.zeros(X.shape, np.float32)
        m[j, i] = 1
        dirt += 0.75 * m + 0.35 * nd.gaussian_filter(m, 2.2) * 2
    mend = np.zeros(X.shape)
    for cx, cy, a, b, s in ((10.87, 3.98, 0.32, 0.20, 1.0), (9.775, 2.70, 0.17, 0.12, 0.8), (12.905, 3.30, 0.10, 0.24, 1.0)):
        q = np.maximum(np.abs(X - cx) / a, np.abs(Y - cy) / b) + 0.020 * small + 0.045 * mid
        k = np.clip((1 - q) / 0.05, 0, 1)
        mend = np.maximum(mend, s * k)
        dirt += 0.40 * np.exp(-((q - 1.0) / 0.035) ** 2) + 0.05 * k * mid
        smooth = np.maximum(smooth, 0.8 * k)
    dirt = np.where(gum != 0, gum + 0.3 * dirt, dirt)
    im = np.stack([0.5 + 0.5 * dirt, smooth, mend], -1)
    Image.fromarray((np.clip(im, 0, 1)[::-1] * 255 + 0.5).astype(np.uint8)).save(os.path.join(DER, "ramp.png"))
    print("ramp", im.shape)


def relief():
    from PIL import Image
    out = {}
    for k, (key, *_r) in SCANS.items():
        a = np.asarray(Image.open(os.path.join(HERE, "assets", key, "Displacement.jpg"))).astype(np.float32)
        a = a.reshape(*a.shape[:2], -1)[..., 0] / (65535.0 if a.max() > 255 else 255.0)
        n = a.shape[0] // 1024
        out[k] = (a.reshape(1024, n, 1024, n).mean((1, 3)) * 255 + 0.5).astype(np.uint8)
    np.savez_compressed(os.path.join(DER, "relief.npz"), **out)
    print("relief", {k: v.shape for k, v in out.items()})


def prep():
    relief()
    stains()
    ramp()


# ------------------------------------------------------------------ stones
def _grid(a, z, seed):
    """smooth noise at places (a, z), about -1..1: value noise on a lattice of 1"""
    i, j = np.floor(a).astype(int), np.floor(z).astype(int)
    u, v = a - i, z - j
    u, v = u * u * (3 - 2 * u), v * v * (3 - 2 * v)
    h = lambda p, q: np.mod(np.sin(p * 127.1 + q * 311.7 + seed * 74.7) * 43758.5453, 1.0) * 2 - 1              # noqa: E731
    return (h(i, j) * (1 - u) + h(i + 1, j) * u) * (1 - v) + (h(i, j + 1) * (1 - u) + h(i + 1, j + 1) * u) * v


def _place(w, S, D, R):
    """Points of the wall at s, set back by D, corners rounded by R (arrays of one shape); the normals of the plain outline."""
    s = np.mod(S, w.P)
    i = w.side(s)
    p = w.C[i] + w.t[i] * (s - w.at[i])[..., None]
    n = w.n[i].copy()
    for k in range(w.m):                                      # (at a corner that points inwards this carries the stone on behind the face of the next side)
        d = np.mod(S - w.at[k] + w.P / 2, w.P) - w.P / 2
        m = np.abs(d) < R
        if not m.any():
            continue
        f = (d[m] / R[m] + 1) * math.pi / 4
        a, b = w.n[k - 1], w.n[k]
        q = np.cos(f)[:, None] * a + np.sin(f)[:, None] * b
        p[m] = w.C[k] - R[m][:, None] * (a + b) + R[m][:, None] * q
        n[m] = q
    return p - D[..., None] * n, n


def broken(w, s, z):
    """How far the arris of a corner is broken off at height z, running out within some centimetres on both sides of it: one shape for stones and mortar."""
    s, z = np.asarray(s, float), np.asarray(z, float)
    out = np.zeros(np.broadcast(s, z).shape)
    for k in range(w.m):
        if k in w.tight or w.n[k - 1] @ np.array([-w.n[k][1], w.n[k][0]]) > 0.5:             # snug against the next wall; a corner that points inwards
            continue
        sd = float(sum(map(ord, w.name)) * 3 + 17 * k)
        g = lambda d, q: _grid(z / d, 0 * z + q, sd)                                                                # noqa: E731
        deep = 0.0040 + 0.0042 * g(0.11, 1) + 0.0030 * g(0.041, 2) + 0.0014 * g(0.014, 3) + 0.0045 * np.clip(g(0.19, 4) - 0.35, 0, 1)
        far = 0.030 + 0.016 * g(0.075, 5) + 0.006 * g(0.02, 6)
        d = np.abs(np.mod(s - w.at[k] + w.P / 2, w.P) - w.P / 2)
        out = np.maximum(out, np.clip(deep, 0.0004, 0.0105) * np.clip(1 - d / far, 0, 1) ** 1.35)
    return out


def _lines(a, b, step, marks=(), rim=(0.0, 0.0018, 0.0045, 0.009, 0.016, 0.026)):
    """places from a to b, dense at both ends and at the marks"""
    if b - a < 0.075:
        rim = tuple(q * (b - a) / 0.075 for q in rim)
    q = [a + k for k in rim] + [b - k for k in rim]
    for m in marks:
        q += [m + k for k in (-0.018, -0.011, -0.0065, -0.003, 0.0, 0.003, 0.0065, 0.011, 0.018) if a + 0.004 < m + k < b - 0.004]
    q = sorted(q)
    out = [q[0]]
    for k in q[1:]:
        if k - out[-1] < 0.0012:
            if any(abs(k - m) < 1e-9 for m in marks) or k == q[-1]:
                out[-1] = k
            continue
        n = int((k - out[-1]) / step)
        out += [out[-1] + (k - out[-1]) * u / (n + 1) for u in range(1, n + 1)] + [k]
    return np.array(out)


def stone(b, w, at, high, c, s0, s1, H, last, step):
    """One stone from s0 to s1 in course c: a skin of 20 mm depth, its faces with relief, its arrises worn, open behind."""
    r = w.r
    J = r.uniform(0.0026, 0.0052, 4)                            # half a joint: left, right, below, above
    marks = [k for k in np.concatenate([w.at[:w.m] - w.P, w.at[:w.m], w.at[:w.m] + w.P]) if s0 < k < s1]
    za, zb = COURSES[c + 1] + J[2], COURSES[c] - J[3]
    S = _lines(s0 + J[0], s1 - J[1], step, marks)
    top = np.minimum(zb, w.ztop(S) - 0.0008)
    ok = top - za > 0.03
    if not ok.any():
        return
    S, top = S[ok], top[ok]
    if S[-1] - S[0] < 0.04:
        return
    Q = _lines(0.0, zb - za, step)
    Q = np.concatenate([[0.0], Q, [Q[-1]]])                      # the first and the last line twice: from there the skin goes back into the wall
    k = np.concatenate([[0], np.arange(len(S)), [len(S) - 1]])
    S, top = S[k], top[k]
    f = Q / (zb - za)
    SS = np.repeat(S[:, None], len(Q), 1)
    ZZ = za + f[None] * (top - za)[:, None]
    sd = float(r.uniform(0, 1000))
    es, ez0, ez1 = np.minimum(SS - S[0], S[-1] - SS), ZZ - za, top[:, None] - ZZ
    # no edge is a straight line
    way = lambda x, q: 0.0024 + 0.0027 * _grid(x / 0.09, 0 * x + q, sd) + 0.0013 * _grid(x / 0.027, 0 * x + q + 1, sd) + 0.0006 * _grid(x / 0.010, 0 * x + q + 2, sd)          # noqa: E731
    SS2 = SS + way(ZZ, 3) * np.exp(-(SS - S[0]) / 0.02) - way(ZZ, 7) * np.exp(-(S[-1] - SS) / 0.02)
    ZZ2 = ZZ + way(SS, 11) * np.exp(-ez0 / 0.02) - np.maximum(way(SS, 17), 0) * np.exp(-ez1 / 0.02)
    rho = 0.0085 + 0.0040 * _grid(SS / 0.035, ZZ / 0.035, sd + 1)
    edge = lambda e: rho * (1 - np.sqrt(np.clip(1 - (1 - np.clip(e / rho, 0, 1)) ** 2, 0, 1)))                  # noqa: E731
    D = np.maximum(edge(es), np.maximum(edge(ez0), edge(ez1))) + 0.35 * np.minimum(edge(es), np.maximum(edge(ez0), edge(ez1)))
    for _ in range(r.poisson(1.6 + 2.0 * (s1 - s0))):            # chips, mostly at the edges
        if r.random() < 0.6:
            q = (r.uniform(S[0], S[-1]), r.choice([za, zb]))
        else:
            q = (r.choice([S[0], S[-1]] + marks * 2), r.uniform(za, zb))
        e = np.hypot((SS - q[0]) / r.uniform(0.010, 0.040), (ZZ - q[1]) / r.uniform(0.008, 0.024)) + 0.25 * _grid(SS / 0.012, ZZ / 0.012, sd + 5)
        D = D + r.uniform(0.003, 0.009) * np.clip(1 - e ** 2, 0, 1)
    corner = np.min([np.full(SS.shape, 1.0)] + [np.abs(SS - k) for k in marks], 0)
    snug = np.zeros(SS.shape)                                   # next to the mortar towards another wall: true to the line
    R = np.clip(0.0085 + 0.0045 * _grid(ZZ / 0.05, 0 * ZZ + 23, sd) + 0.004 * np.clip(_grid(ZZ / 0.017, 0 * ZZ + 29, sd) - 0.5, 0, 1), 0.004, 0.016)
    for q in w.tight:
        d = np.abs(np.mod(SS - w.at[q] + w.P / 2, w.P) - w.P / 2)
        snug = np.maximum(snug, np.clip((0.045 - d) / 0.03, 0, 1))
        R = np.where(d < 0.02, 0.006, R)
    back, tone = float(r.uniform(-0.002, 0.003)), float(np.clip(r.normal(0, 0.55), -1.3, 1.3))
    cut = [S[0] - 1] + [m for m in marks if S[0] < m < S[-1]] + [S[-1] + 1]
    pieces, rel = [], np.zeros(SS.shape)
    for a, e in zip(cut[:-1], cut[1:]):
        i = np.flatnonzero((S >= a - 1e-9) & (S <= e + 1e-9))
        if len(i) < 2:
            continue
        width, height = float(S[i[-1]] - S[i[0]]), zb - za
        m = "wall_old_s" if (sd % 1.0) < 0.86 else "wall_old_l"      # one quarry for the whole stone
        _key, size, amp, src = SCANS[m]
        fit = [j for j, q in enumerate(src) if (q[1] - q[0]) * size > 0.92 * width and (q[3] - q[2]) * size > 0.84 * height]
        fit = [j for j in fit if (m, j) not in last[-7:]] or fit or [int(np.argmax([(q[1] - q[0]) for q in src]))]
        j = int(r.choice(fit))
        last.append((m, j))
        q = src[j]
        k = max(1.0, width / ((q[1] - q[0]) * size), height / ((q[3] - q[2]) * size)) * size            # metres the whole picture takes here
        uw, vh = width / k, height / k
        u0, v0 = q[0] + r.uniform(0, max(q[1] - q[0] - uw, 0)), 1 - q[3] + r.uniform(0, max(q[3] - q[2] - vh, 0))
        U = (SS[i] - S[i[0]]) / k
        U = u0 + (uw - U if r.random() < 0.5 else U)
        V = v0 + (ZZ[i] - za) / k
        h = H[m]
        n = h.shape[0]
        x, y = np.mod(U, 1) * n - 0.5, np.mod(1 - V, 1) * n - 0.5
        xi, yi = np.floor(x).astype(int), np.floor(y).astype(int)
        fx, fy = x - xi, y - yi
        g = lambda p, q: h[np.mod(q, n), np.mod(p, n)] / 255.0            # noqa: E731
        z = (g(xi, yi) * (1 - fx) + g(xi + 1, yi) * fx) * (1 - fy) + (g(xi, yi + 1) * (1 - fx) + g(xi + 1, yi + 1) * fx) * fy
        rel[i] = np.clip((z - np.median(z)) * amp, -0.007, 0.0085)
        pieces.append((i, U, V, m))
    calm = np.clip(corner / 0.013, 0, 1) * (1 - snug)
    calm = calm * calm * (3 - 2 * calm)
    tilt = np.clip(r.normal(0, 0.003) * (SS - (S[0] + S[-1]) / 2) + r.normal(0, 0.004) * (ZZ - (za + zb) / 2), -0.002, 0.002)
    D = np.clip((back + tilt - rel) * calm + 0.0012 * (1 - calm), -0.0095, 0.0075) + D * (1 - 0.6 * snug)
    hg = ZZ - np.asarray(w.ground(np.repeat(np.clip(S, S[1] + 0.002, S[-1] - 0.002)[:, None], len(Q), 1)), float)
    D = np.maximum(D, -0.0095 * np.clip((hg - 0.035) / 0.05, 0, 1))                       # not in front of the plane near the ground: leaves lie there
    push, least = w.back(SS, hg)
    D = np.maximum(D + push + broken(w, SS, ZZ), least)
    D[[0, -1]] = 0.030
    D[:, [0, -1]] = 0.030
    P2, n2 = _place(w, SS2, D, R)
    P = np.concatenate([P2, ZZ2[..., None]], -1)
    core = P[1:-1, 1:-1]
    N = unit(np.cross(np.gradient(core, axis=0), np.gradient(core, axis=1)))
    N = np.pad(N, ((1, 1), (1, 1), (0, 0)), "edge")
    wear = np.maximum(np.exp(-np.minimum(es, np.minimum(ez0, ez1)) / 0.007), np.exp(-corner / 0.007))
    for i, U, V, m in pieces:
        j0, j1 = i[0], i[-1]
        ni, nj = len(i), len(Q)
        a, e = np.meshgrid(np.arange(ni - 1), np.arange(nj - 1), indexing="ij")
        F = np.stack([a * nj + e, (a + 1) * nj + e, (a + 1) * nj + e + 1, a * nj + e + 1], -1).reshape(-1, 4)
        side = int(w.side((S[j0] + S[j1]) / 2))
        x, y = at[w.name, side]
        su = np.clip(np.mod(SS2[i] - w.at[side] + 0.5, w.P) - 0.5, 0, w.ln[side])
        b.raw(P[i], F, m, np.stack([U, V], -1), N[i], tone, uvoff=False,
              extra=dict(wu=(x + 1.5 + su / PX) / WIDE, wv=(y + 1.5 + (ZZ2[i] - ZB) / PX) / high, wear=wear[i]))


def pointing(B, w, at, high, c, s0, s1):
    """The mortar in the joints round one stone, from the middle of the joint on to the stone: here flush and smeared over its edge, there washed out."""
    seed = float(sum(map(ord, w.name)))

    def skin(s, z):
        hg = z - np.asarray(w.ground(s), float)
        full = 0.0078 + 0.0040 * _grid(s / 0.33, z / 0.22, seed + 3) + 0.0021 * _grid(s / 0.06, z / 0.05, seed + 9) + 0.0010 * _grid(s / 0.013, z / 0.013, seed + 5)
        return np.clip(full, 0.0024, 0.0150) + w.back(s, hg)[0] + broken(w, s, z)

    def strip(s, z, flip):
        """s, z: arrays n x 5, the last line goes back behind the face of the stone"""
        D = skin(s, z)
        D[:, -1] += 0.018
        P, _ = _place(w, s, D, np.full(s.shape, 0.012))
        P = np.concatenate([P, z[..., None]], -1)
        n, m = s.shape
        a, e = np.meshgrid(np.arange(n - 1), np.arange(m - 1), indexing="ij")
        F = np.stack([a * m + e, (a + 1) * m + e, (a + 1) * m + e + 1, a * m + e + 1], -1).reshape(-1, 4)
        i = w.side(s)
        x, y = np.array([at[w.name, k] for k in range(w.m)], float)[i].reshape(*s.shape, -1)[..., :2].transpose(2, 0, 1)
        B.raw(P, F[:, ::-1] if flip else F, "wall_old_j", np.stack([s, z], -1), None, 0.0,
              extra=dict(wu=(x + 1.5 + (np.mod(s, w.P) - w.at[i]) / PX) / WIDE, wv=(y + 1.5 + (z - ZB) / PX) / high, wear=np.ones(s.shape)))
    inn = np.array([0.0, 0.004, 0.009, 0.015, 0.0165])
    marks = [k for k in np.concatenate([w.at[:w.m] - w.P, w.at[:w.m], w.at[:w.m] + w.P]) if s0 < k < s1]
    S = _lines(s0, s1, 0.011, marks)
    z0, z1 = COURSES[c + 1], COURSES[c]
    top = w.ztop(S)
    for z, up in ((z0, 1), (z1, -1)):
        ok = top - z > 0.004 if up < 0 else top - z > 0.03
        for a, e in _runs(ok):
            if e - a > 2 and (up > 0 or c > 0):
                q = S[a:e]
                strip(np.repeat(q[:, None], 5, 1), z + up * np.repeat(inn[None], len(q), 0), up < 0)
    for s, to in ((s0, 1), (s1, -1)):
        t = float(min(z1, w.ztop(np.array([s + 0.01 * to]))[0] - 0.0008))
        if t - z0 > 0.05:
            z = np.linspace(z0, t, int((t - z0) / 0.011) + 2)
            strip(s + to * np.repeat(inn[None], len(z), 0), np.repeat(z[:, None], 5, 1), to > 0)


def mortar(B, w, at, high):
    """Mortar between the stones, washed out here and there."""
    r = w.r
    S = [np.linspace(w.at[i], w.at[i + 1], max(3, int(w.ln[i] / 0.03))) for i in range(w.m)]
    z = np.linspace(min(COURSES), 0.0, 40)                      # as parts of the height
    z = np.linspace(0, 1, 46)
    for i in range(w.m):
        s = np.unique(np.round(np.concatenate([S[i], w.at[i] + np.array([0.004, 0.009, 0.014, 0.0205]), w.at[i + 1] - np.array([0.004, 0.009, 0.014, 0.0205])]), 6))
        SS = np.repeat(s[:, None], len(z), 1)
        ZZ = COURSES[-1] + z[None] * (w.ztop(np.clip(s, w.at[i] + 1e-6, w.at[i + 1] - 1e-6)) + 0.0002 - COURSES[-1])[:, None]
        D = 0.0125 + 0.0030 * _grid(SS / 0.30, ZZ / 0.20, w.at[i] + 3) + 0.0022 * _grid(SS / 0.05, ZZ / 0.04, w.at[i] + 9)
        mid = np.clip(SS, w.at[i] + 1e-5, w.at[i + 1] - 1e-5)
        D = D + w.back(mid, ZZ - np.asarray(w.ground(mid, i), float))[0] + broken(w, SS, ZZ)
        P, _ = _place(w, SS, D, np.full(SS.shape, 0.020))
        x, y = at[w.name, i]
        nj = len(z)
        a, e = np.meshgrid(np.arange(len(s) - 1), np.arange(nj - 1), indexing="ij")
        F = np.stack([a * nj + e, (a + 1) * nj + e, (a + 1) * nj + e + 1, a * nj + e + 1], -1).reshape(-1, 4)
        P = np.concatenate([P, ZZ[..., None]], -1)
        b = B(w.xy(np.array([(w.at[i] + w.at[i + 1]) / 2]))[0])
        b.raw(P, F, "wall_old_j", np.stack([SS, ZZ], -1), None, float(r.uniform(-0.3, 0.3)),
              extra=dict(wu=(x + 1.5 + (SS - w.at[i]) / PX) / WIDE, wv=(y + 1.5 + (ZZ - ZB) / PX) / high, wear=np.ones(SS.shape)))


def wall(B, w, at, high, H):
    """B(point): the mesh that what stands there goes into"""
    last = []
    for c, s0, s1 in plan(w):
        m = w.xy(np.array([(s0 + s1) / 2]))[0]
        g = float(np.max(w.ground(np.linspace(s0 + 0.01, s1 - 0.01, 9))))
        if COURSES[c] < float(np.min(w.ground(np.linspace(s0 + 0.01, s1 - 0.01, 9)))) - 0.02:      # below the ground: nobody sees it
            continue
        stone(B(m), w, at, high, c, s0, s1, H, last, 0.013 if m[1] > -8 and g < 1.5 else 0.022)
        pointing(B(m), w, at, high, c, s0, s1)
    mortar(B, w, at, high)


def rim(coll):
    """Earth that wind and rain have packed into the corner between ground and wall: a fillet 5 to 45 mm wide, interrupted, lumpy. Returns [(point, direction
    along the wall, direction away from it, width)] every 12 mm, for what lies in it."""
    from bl import MB
    b, out = MB(655), []
    for w in loops():
        for i in range(w.m):
            if w.ln[i] < 0.5:
                continue
            s = np.arange(0.02, w.ln[i] - 0.02, 0.012)
            q = w.C[i] + w.t[i] * s[:, None]
            g = np.asarray(w.ground(s + w.at[i], i), float)
            top = w.ztop(s + w.at[i])
            sd = float(sum(map(ord, w.name)) + 31 * i)
            a = 0.5 + 0.5 * _grid(s / 0.55, 0 * s, sd) + 0.35 * _grid(s / 0.14, 0 * s + 5, sd)
            wide = 0.004 + 0.036 * np.clip(a, 0, 1.15) ** 1.5 * (1 + 0.25 * _grid(s / 0.035, 0 * s + 9, sd))
            step = np.abs(np.gradient(g)) > 0.012             # stairs: nothing lies on the edge of a step
            wide = np.where(step | (top - g < 0.06), 0.0, wide)
            on = wide > 0.0065
            for r0, r1 in _runs(on):
                if r1 - r0 < 5:
                    continue
                k = np.arange(r0, r1)
                ww = wide[k] * np.sqrt(np.clip(np.minimum(k - r0, r1 - 1 - k) / 6.0, 0.02, 1))
                h = 0.42 * ww * (1 + 0.3 * _grid(s[k] / 0.05, 0 * k + 2.0, sd + 3))
                t = np.array([-1.0, 0.0, 0.18, 0.4, 0.65, 0.88, 1.06])
                d = np.where(t[None] < 0, -0.012, t[None] * ww[:, None])
                z = np.where(t[None] < 0, 1.0, np.clip(1 - np.clip(t[None], 0, 1), 0, 1) ** 1.6) * h[:, None]
                lump = 0.0016 * _grid(np.repeat(s[k][:, None], 7, 1) / 0.009, d / 0.007, sd + 7) * (t[None] >= 0) * (t[None] < 1)
                z = z + lump - np.where(t[None] > 1, 0.0025, 0.0) + 0.0012 * (t[None] < 1)
                P = np.concatenate([q[k][:, None] + w.n[i] * d[..., None], (g[k][:, None] + z)[..., None]], -1)
                b.sheet(P, "rim_soil", np.stack([np.repeat(s[k][:, None], 7, 1), d], -1), flip=False, tint=float(1.0 - max(0.0, float(w.n[i] @ np.array([-0.766, -0.643])))))
                out += [(np.array([*q[j], g[j]]), w.t[i], w.n[i], float(wide[j])) for j in k]
    b.obj("weed_rim", coll)
    return out


def _runs(on):
    e = np.flatnonzero(np.diff(np.concatenate([[0], np.asarray(on, int), [0]])))
    return list(zip(e[::2], e[1::2]))


# ------------------------------------------------------------------ looks
def materials():
    import bl
    from bl import MATS, Nodes

    def stain(n):
        im = bl.image(os.path.join(DER, "walls.png"), True)
        uv = n.new("ShaderNodeCombineXYZ", {0: n.attr("wu"), 1: n.attr("wv")})
        s = n.new("ShaderNodeSeparateColor", {0: n.new("ShaderNodeTexImage", {"Vector": uv}, image=im, extension="EXTEND").outputs[0]})
        return s.outputs[0], s.outputs[1], s.outputs[2]

    def weathered(n, c, pit, nn, spec=0.22):
        """What the years have added: pit 0..1, how deep the place lies in the relief of the stone."""
        crust, earth, moss = stain(n)
        q = n.noise(26, detail=6, rough=0.72)
        lay = lambda m, a, e: n.ramp(n.math("ADD", m, n.math("MULTIPLY_ADD", pit, 0.42, n.math("MULTIPLY_ADD", q, 0.55, -0.44))), a, e)                    # noqa: E731
        k = n.math("MULTIPLY", lay(crust, 0.16, 0.86), n.ramp(crust, 0.03, 0.22))
        c = n.mix(c, n.mix(n.mix(c, (0.17, 0.158, 0.142), 1.0, "MULTIPLY"), (0.030, 0.028, 0.025), 0.35), n.math("MULTIPLY", k, 0.90))
        g = n.math("MULTIPLY", lay(earth, -0.05, 0.52), n.ramp(earth, 0.02, 0.18))
        c = n.mix(c, n.mix(n.mix(c, (0.29, 0.235, 0.17), 1.0, "MULTIPLY"), (0.036, 0.028, 0.019), n.ramp(earth, 0.45, 0.95)), n.math("MULTIPLY", g, 0.94))
        m = n.math("MULTIPLY", n.ramp(n.math("ADD", moss, n.math("MULTIPLY_ADD", n.noise(75, detail=4, rough=0.7), 0.9, -0.45)), 0.34, 0.62), n.ramp(moss, 0.02, 0.15))
        c = n.mix(c, n.mix((0.026, 0.032, 0.011), (0.066, 0.070, 0.022), n.ramp(n.noise(140, detail=2), 0.35, 0.65)), n.math("MULTIPLY", m, 0.92))
        nn = n.bump(n.math("MULTIPLY", m, n.ramp(n.noise(260, detail=3), 0.2, 0.8, 0.5, 1.0)), 0.004, 0.9, nn)
        c, r, nn, sp = n.rain(c, 0.92, nn, porous=0.80, cavity=n.math("MULTIPLY", pit, 0.35), run=n.math("MAXIMUM", n.math("MULTIPLY", crust, 0.55), n.math("MULTIPLY", earth, 0.92)), spec=spec,
                              bias=n.math("MULTIPLY", n.attr("tint"), 0.16))
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)

    def old(key, val, sat, tone, low, nstr):
        def f(m):
            n = Nodes(m)
            q = bl.tex_files(key)
            v = n.uv(1.0)
            t = n.attr("tint")
            c = n.mix(n.img(q["color"], v), tone, 1.0, "MULTIPLY")
            odd = n.math("FRACT", n.math("MULTIPLY", t, 7.77))
            c = n.hsv(c, h=n.math("MULTIPLY_ADD", odd, 0.018, 0.491), s=n.math("MULTIPLY_ADD", odd, 0.34 * sat, 0.80 * sat), v=n.math("MULTIPLY", n.math("MULTIPLY_ADD", t, 0.15 * val, val), n.ramp(n.noise(5.0, detail=4), 0.3, 0.7, 0.93, 1.06)))
            c = n.hsv(c, v=n.math("MULTIPLY_ADD", n.attr("wear"), 0.10, 1.0))
            pit = n.ramp(n.img(q["disp"], v, True), low[1], low[0])
            nn = n.bump(n.noise(330, detail=3, rough=0.7), 0.0006, 0.6, n.normal(q["normal"], v, nstr))
            weathered(n, c, pit, nn)
        return f

    def lime(m):
        n = Nodes(m)
        q = bl.tex_files("acg/Concrete034_2K")
        v = n.uv(0.7)
        c = n.hsv(n.mix(n.img(q["color"], v), (1.0, 0.93, 0.80), 1.0, "MULTIPLY"), s=0.8, v=n.ramp(n.noise(3.5, detail=5), 0.3, 0.7, 0.42, 0.82))
        nn = n.bump(n.noise(420, detail=4, rough=0.7), 0.0012, 0.9, n.normal(q["normal"], v, 1.4))
        weathered(n, c, n.ramp(n.noise(9, detail=5), 0.35, 0.65, 0.25, 1.0), nn)

    MATS["wall_old_s"] = old("ph/sandstone_blocks_05_4k", 0.80, 0.86, (0.90, 0.915, 0.875), (0.46, 0.68), 1.0)
    MATS["wall_old_l"] = old("ph/large_sandstone_blocks_01_2k", 1.08, 0.62, (1.06, 0.97, 1.04), (0.25, 0.52), 1.0)
    MATS["wall_old_j"] = lime

    def cope(m):
        """Coping of cast stone: rained on for decades, lichen on top, the arrises worn pale, black in the joints."""
        n = Nodes(m)
        q = bl.tex_files("acg/Concrete047A_2K")
        v = n.uv(1.6)
        t = n.attr("tint")
        c = n.hsv(n.mix(n.img(q["color"], v), (1.0, 0.965, 0.89), 1.0, "MULTIPLY"), s=0.45, v=n.math("MULTIPLY_ADD", t, 0.13, 1.20))
        nz = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeNewGeometry").outputs["True Normal"]}).outputs[2]
        flat = n.ramp(nz, 0.5, 0.9)
        old_ = n.ramp(n.noise(2.6, detail=8, rough=0.70), 0.44, 0.70)
        c = n.mix(c, n.mix(c, (0.40, 0.375, 0.33), 1.0, "MULTIPLY"), n.math("MULTIPLY", old_, n.math("MULTIPLY_ADD", flat, 0.40, 0.45)))
        # lichen: pale grey and yellow rosettes of 5 to 40 mm, in colonies
        colony = n.ramp(n.noise(1.7, detail=3), 0.47, 0.62)
        for s, col, lim in ((26.0, (0.50, 0.49, 0.43), 0.62), (44.0, (0.42, 0.33, 0.085), 0.80), (90.0, (0.055, 0.052, 0.045), 0.55)):
            x = n.new("ShaderNodeTexVoronoi", {"Vector": n.pos(), "Scale": s})
            z = n.new("ShaderNodeSeparateColor", {0: x.outputs["Color"]})
            e = n.math("MULTIPLY_ADD", n.noise(s * 5, detail=3), 0.30, n.math("SUBTRACT", x.outputs["Distance"], 0.15))
            k = n.math("MULTIPLY", n.ramp(n.math("SUBTRACT", e, n.ramp(z.outputs[1], 0, 1, 0.12, 0.42)), 0.05, -0.05), n.math("GREATER_THAN", z.outputs[0], lim))
            c = n.mix(c, col, n.math("MULTIPLY", n.math("MULTIPLY", k, colony), 0.72))
        pit = n.ramp(n.noise(95, detail=4, rough=0.7), 0.50, 0.66)
        c = n.mix(c, n.mix(c, (0.30, 0.28, 0.245), 1.0, "MULTIPLY"), n.math("MULTIPLY", pit, 0.65))
        side = n.math("SUBTRACT", 1.0, flat)
        p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()}).outputs
        k = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", n.math("ADD", p[0], p[1]), 22.0), 1: n.math("MULTIPLY", p[2], 2.0)}).outputs[0]
        c = n.mix(c, n.mix(c, (0.26, 0.245, 0.215), 1.0, "MULTIPLY"), n.math("MULTIPLY", n.math("MULTIPLY", n.ramp(n.noise(1.0, k, 4), 0.48, 0.68), side), 0.75))
        nn = n.bump(n.noise(180, detail=5, rough=0.72), 0.0014, 0.8, n.normal(q["normal"], v, 1.2))
        c, r, nn, sp = n.rain(c, 0.88, nn, porous=0.85, cavity=n.math("MULTIPLY", pit, 0.6), run=n.math("MULTIPLY", old_, 0.35), spec=0.3, bias=n.math("MULTIPLY", t, 0.2))
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    MATS["coping"] = cope

    def packed(m):
        """Earth in the corner: washed-in dust and rotten leaves, dark while it is damp, cushions of moss where the sun does not come."""
        n = Nodes(m)
        q = n.noise(38, detail=6, rough=0.75)
        c = n.mix((0.030, 0.023, 0.015), (0.105, 0.083, 0.057), n.ramp(q, 0.35, 0.70))
        c = n.mix(c, (0.150, 0.095, 0.045), n.math("MULTIPLY", n.ramp(n.noise(130, detail=3), 0.60, 0.68), 0.7))              # crumbs of leaves
        g = n.math("MULTIPLY", n.ramp(n.noise(7.0, detail=4), 0.44, 0.56), n.ramp(n.attr("tint"), 0.2, 0.9, 0.35, 1.0))
        c = n.mix(c, n.mix((0.026, 0.033, 0.011), (0.085, 0.092, 0.028), n.ramp(n.noise(170, detail=2), 0.35, 0.65)), n.math("MULTIPLY", g, 0.9))
        nn = n.bump(n.math("ADD", n.noise(210, detail=5, rough=0.75), n.math("MULTIPLY", g, n.noise(420, detail=2))), 0.004, 1.0)
        c, r, nn, sp = n.rain(c, 0.95, nn, porous=0.9, spec=0.15)
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    MATS["rim_soil"] = packed

    def ramp_(m):
        """Concrete drawn with the broom across the way, a trowelled margin round every field; its history is in ramp.png."""
        n = Nodes(m)
        f, g = bl.tex_files("ph/concrete_floor_03_2k"), bl.tex_files("ph/brushed_concrete_2k")
        v, u = n.uv(1.7, math.pi / 2), n.uv(1.5)
        p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()}).outputs
        w = n.new("ShaderNodeCombineXYZ", {0: n.ramp(p[0], L.X_RAMP, L.X_RAMP + L.RAMP_RUN), 1: n.ramp(p[1], L.RAMP["y0"], L.RAMP["y1"])})
        s = n.new("ShaderNodeSeparateColor", {0: n.new("ShaderNodeTexImage", {"Vector": w}, image=bl.image(os.path.join(DER, "ramp.png"), True), extension="EXTEND").outputs[0]})
        d, smooth, mend = n.math("MULTIPLY_ADD", s.outputs[0], 2.0, -1.0), s.outputs[1], s.outputs[2]
        t = n.attr("tint")
        c = n.hsv(n.mix(n.img(f["color"], v), (0.80, 1.0, 1.18), 1.0, "MULTIPLY"), s=0.62, v=n.math("MULTIPLY_ADD", t, 0.10, 0.98))
        c2 = n.hsv(n.img(g["color"], u), s=0.62, v=n.math("MULTIPLY_ADD", t, 0.10, 1.52))
        c = n.mix(c, c2, n.math("MULTIPLY", smooth, 0.72))
        c = n.mix(c, n.hsv(n.img(g["color"], n.uv(0.9, 0.7)), s=0.30, v=1.42), n.math("MULTIPLY", mend, 0.85))
        low = n.ramp(n.img(f["disp"], v, True), 0.58, 0.42)
        q = n.noise(60, detail=5, rough=0.72)
        k = n.math("ADD", d, n.math("MULTIPLY", n.math("MULTIPLY_ADD", low, 0.30, n.math("MULTIPLY_ADD", q, 0.50, -0.38)), n.ramp(d, 0.0, 0.25)))
        c = n.mix(c, n.mix(c, (0.185, 0.160, 0.128), 1.0, "MULTIPLY"), n.ramp(k, 0.02, 0.80, 0.0, 0.88))
        c = n.mix(c, (0.042, 0.034, 0.025), n.ramp(k, 0.62, 1.0, 0.0, 0.80))
        c = n.hsv(c, v=n.math("MULTIPLY_ADD", n.math("MINIMUM", d, 0.0), -0.75, 1.0))
        nn = n.normal(f["normal"], v, n.math("MULTIPLY_ADD", smooth, -0.85, 1.15))
        nn = n.bump(n.noise(210, detail=4, rough=0.7), 0.0007, 0.6, nn)
        r = n.math("SUBTRACT", 0.90, n.math("MULTIPLY", n.math("MAXIMUM", n.math("MULTIPLY", d, -1.0), 0.0), 0.9))
        c, r, nn, sp = n.rain(c, r, nn, porous=0.75, cavity=n.math("MULTIPLY", low, 0.45), run=n.ramp(k, 0.45, 0.95, 0.0, 0.65), spec=0.32)
        n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
    MATS["ramp"] = ramp_


if __name__ == "__main__":
    prep()
