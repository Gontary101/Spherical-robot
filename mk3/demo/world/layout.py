"""
Layout of the demo world: one set of numbers for the picture (build_scene.py, Blender) and for the physics (../campus.py, MuJoCo).
Metres, x forward, y left, z up. numpy only, so that both interpreters can read it.

    street  x < 2.70, z = 0          gutter 2.70 .. 3.00, falls 20 mm to the kerb
    kerb    x = 3.00, 120 mm         setts to 4.00, slabs to the stairs
    stairs  x = 8.00 .. 9.50, six risers of 150 mm, treads 300 mm, y -3.2 .. 0.6
    ramp    x = 8.00 .. 14.40, 8 deg, y 2.6 .. 4.8
    square  z = 1.02                 building front x = 20.0, doorway y = -1.2 +- 0.5, lobby behind it
"""
import json
import math
import os

import numpy as np

NSTEP, RUN = 7, 0.32                                        # stairs: number of risers, depth of a tread; everything near the foot follows
KERB, CLIMB = 0.12, 0.90
RISE = CLIMB / NSTEP
X_KERB, X_SQ, X_RAMP = 3.0, 9.5, 8.0                        # kerb, last riser of the stairs, foot of the ramp
X_STAIR = round(X_SQ - (NSTEP - 1) * RUN, 6)                # first riser
Z1 = KERB
Z2 = round(KERB + CLIMB, 6)                                 # square: 1.02 m
X_WALL = 20.0
RAMP = dict(y0=2.6, y1=4.8, deg=8.0)
RWALL = 0.122                                               # walls beside the ramp, 120 mm, and a 2 mm joint
RAMP_RUN = (Z2 - Z1) / math.tan(math.radians(RAMP["deg"]))
DOOR = dict(y=-1.2, w=1.0, h=2.15)
STAIR_Y = (-3.2, 0.6)

GUT_X, GUT_D = 2.70, 0.020                                  # gutter: from here to the kerb, this deep at the kerb
KERB_W, KERB_R, KERB_L = 0.15, 0.014, 1.0                   # kerb stones: width, edge radius, length
STEP_R = 0.009                                              # step edge radius
X_BAND = 4.0                                                # setts from the kerb to here
SLAB = 0.50                                                 # pavement slabs
ROW = 0.80                                                  # rows of natural stone on the square
X_NOSE = 9.85                                               # the landing's stone 9.50 .. 9.85
X_DRAIN = (19.45, 19.60)                                    # channel in front of the building
X_THR = 19.60                                               # threshold stones to the building
Y_S, Y_N = -12.5, 13.0                                      # south edge, north edge of the square
CORRIDOR = (-3.6, 5.0)                                      # y range where every stone is its own collision box
SUN = dict(el=27.0, az=-140.0)                                # degrees: direction the light comes from (azimuth from +x, counter-clockwise)
SKY_U = (0.5 - SUN["az"] / 360.0) % 1.0                       # where the sun stands in the sky picture (share of its width)
EXPOSURE, LOOK = -0.25, "AgX - Medium High Contrast"               # camera for this light (direct sun 9.0 facing it, open sky 2.0 on the ground)

X_WEST, X_NSIDE = -6.5, 8.6                                 # building line across the street; front of the north block on the street
X_OPP = -4.2                                                # kerb across the street
LOBBY = dict(x0=X_WALL + 0.25, x1=X_WALL + 6.0, y0=-5.0, y1=2.6, h=3.4)
PORTAL = dict(y0=-3.15, y1=0.75, h=2.85)                    # glazed entrance in the stone front, door in the middle


# Stones in the scanned paving textures (left, right, top, bottom as fractions of the image): every slab shows one real stone, joint to joint
_u, _v = (0.0, 0.181, 0.3856, 0.589, 0.7956, 0.998), (0.0, 0.199, 0.398, 0.597, 0.798, 0.998)
PAVE_SRC = [(_u[i], _u[i + 1], _v[j], _v[j + 1]) for j in range(5) for i in range(5)]                    # PavingStones112
_rows = ((0.0111, 0.3456, (0.069, 0.443, 0.701, 1.069)), (0.3456, 0.6767, (0.0867, 0.399, 0.7256, 1.0867)), (0.6767, 1.0111, (0.0056, 0.338, 0.629, 1.0056)))
FLAG_SRC = [(a, b, v0, v1) for v0, v1, c in _rows for a, b in zip(c[:-1], c[1:])]                         # large_grey_tiles, 3 m
FLAG_TILE = 3.0


def rng(k):
    return np.random.default_rng(4100 + k)


# ------------------------------------------------------------------ ground
def undulation(x, y):
    """Settlement of the paving, +-4 mm over a few metres."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    return 0.0016 * np.sin(1.31 * x + 0.7 * y + 0.3) + 0.0014 * np.sin(-0.83 * x + 1.57 * y + 1.9) + 0.0010 * np.sin(2.9 * x + 0.4 * y) \
        * np.sin(2.3 * y + 0.8)


def _stone(region, x0, x1, y0, y1, z, r, sd, tilt, joint, src, **k):
    xc, yc = (x0 + x1) / 2, (y0 + y1) / 2
    e = 0.05
    gx = float(undulation(xc + e, yc) - undulation(xc - e, yc)) / (2 * e)
    gy = float(undulation(xc, yc + e) - undulation(xc, yc - e)) / (2 * e)
    lx, ly = x1 - x0, y1 - y0
    dz = float(np.clip(r.normal(0, sd), -2 * sd, 2 * sd))
    if not k["phys"]:                                       # away from the route the ground is level, in the picture as in the physics
        return dict(region=region, x=xc, y=yc, lx=lx - joint, ly=ly - joint, z=z, rx=0.0, ry=0.0, src=int(r.integers(0, src)) if isinstance(src, int) else src[0],
                    rot=int(r.integers(0, 2)), tint=float(r.uniform(-1, 1)), tint2=float(r.uniform(-1, 1)), **k)
    return dict(region=region, x=xc, y=yc, lx=lx - joint, ly=ly - joint, z=z + float(undulation(xc, yc)) + dz,
                rx=gy + float(np.clip(r.normal(0, tilt), -2 * tilt, 2 * tilt)) / ly,       # rotation about x, about y (rad)
                ry=-gx + float(np.clip(r.normal(0, tilt), -2 * tilt, 2 * tilt)) / lx,
                src=int(r.integers(0, src)) if isinstance(src, int) else src[0], rot=int(r.integers(0, 2)), tint=float(r.uniform(-1, 1)), tint2=float(r.uniform(-1, 1)), **k)


def in_planter(x, y, m=0.0):
    return any(abs(x - px) < 0.45 + m and abs(y - py) < 0.45 + m for px, py in PLANTERS)


def slabs():
    """Every slab of the pavement and of the square: a rectangle with its own height and tilt."""
    out, r = [], rng(1)
    ny = int(round((Y_N - Y_S + 24) / SLAB))
    cut = rng(21)
    fy0, fy1 = STAIR_Y[0] - 0.2, STAIR_Y[1] + 0.2                            # stairs and cheeks
    rest = (X_STAIR - X_BAND) % SLAB                                         # what is left over before the stairs: less than a third of a slab is not laid,
    thin = 1e-6 < rest < SLAB / 3                                            # the last slab and it become two pieces of the same width
    for i in range(int(round((X_RAMP - X_BAND) / SLAB))):                    # concrete slabs, square grid; cut where the stairs begin
        for j in range(ny):
            y0, x0 = Y_S - 12 + j * SLAB, X_BAND + i * SLAB
            ph = CORRIDOR[0] - 0.4 <= y0 <= CORRIDOR[1] + 0.2
            q = _stone("pave", x0, x0 + SLAB, y0, y0 + SLAB, Z1, r, 0.0009, 0.0010, 0.006, 25, phys=ph)
            beside = y0 + SLAB <= fy0 + 1e-6 or y0 >= fy1 - 1e-6
            if thin and not beside and abs(X_STAIR - rest - SLAB - x0) < 1e-6:
                w = (SLAB + rest) / 2
                out += [_stone("pave", x0 + e * w, x0 + (e + 1) * w, y0, y0 + SLAB, Z1, cut, 0.0009, 0.0010, 0.006, 25, phys=ph) for e in (0, 1)]
                continue
            if x0 + SLAB <= X_STAIR + 1e-6 or beside:
                out.append(q)
                continue
            for a, b, c, d in ((x0, x0 if thin else X_STAIR, y0, y0 + SLAB), (max(x0, X_STAIR), x0 + SLAB, y0, fy0), (max(x0, X_STAIR), x0 + SLAB, fy1, y0 + SLAB)):
                if b - a > 0.04 and d - c > 0.04:
                    out.append(_stone("pave", a, b, c, d, Z1, cut, 0.0009, 0.0010, 0.006, 25, phys=ph))
    for i in range(3):                                                       # pavement beside the stairs and the ramp, up to the terrace wall
        for lo, hi in ((-14.0, STAIR_Y[0] - 0.2), (STAIR_Y[1] + 0.2, RAMP["y0"]), (RAMP["y1"], Y_N)):
            n = max(1, int(round((hi - lo) / SLAB)))
            for j in range(n):
                y0, y1 = lo + (hi - lo) * j / n, lo + (hi - lo) * (j + 1) / n
                out.append(_stone("pave", X_RAMP + i * SLAB, X_RAMP + (i + 1) * SLAB, y0, y1, Z1, r, 0.0009, 0.0010, 0.006, 25, phys=False))
    r = rng(2)
    nrow = int(round((X_DRAIN[0] - X_NOSE) / ROW))
    p = (X_DRAIN[0] - X_NOSE) / nrow
    ramp_end = X_RAMP + RAMP_RUN
    for i in range(nrow):                                                    # square: natural stone in rows, random lengths
        x0, x1 = X_NOSE + i * p, X_NOSE + (i + 1) * p
        if x0 < ramp_end:
            spans = [(Y_S, RAMP["y0"] - RWALL), (RAMP["y1"] + RWALL, Y_N)]
            if x1 > ramp_end:
                spans.append((RAMP["y0"] - RWALL, RAMP["y1"] + RWALL))
        else:
            spans = [(Y_S, Y_N)]
        for lo, hi in spans:
            y, last, first = lo, -1, True
            while y < hi - 1e-6:
                k = int(r.choice([q for q in range(len(FLAG_SRC)) if q != last]))
                last = k
                w = (FLAG_SRC[k][1] - FLAG_SRC[k][0]) * FLAG_TILE * ROW / 1.0 * float(r.uniform(0.96, 1.04)) * (0.62 if first and i % 2 else 1.0)
                first = False
                y1 = y + w
                if hi - y1 < 0.45:
                    y1 = hi if hi - y < 1.15 else (y + hi) / 2
                in_ramp = lo == RAMP["y0"] - RWALL
                a0 = max(x0, ramp_end) if in_ramp else x0
                if x1 - a0 > 0.03:
                    out.append(_stone("square", a0, x1, y, y1, Z2, r, 0.0010, 0.0012, 0.0075, [k], phys=y1 > CORRIDOR[0] and y < CORRIDOR[1]))
                y = y1
    n = 18                                                                   # threshold stones along the building
    for j in range(n):
        y0, y1 = Y_S + (Y_N - Y_S) * j / n, Y_S + (Y_N - Y_S) * (j + 1) / n
        out.append(dict(region="thr", x=(X_THR + X_WALL) / 2, y=(y0 + y1) / 2, lx=X_WALL - X_THR - 0.004, ly=y1 - y0 - 0.006, z=Z2, rx=0.0, ry=0.0,
                        src=j % 9, rot=0, tint=float(r.uniform(-1, 1)), tint2=float(r.uniform(-1, 1)), phys=False))
    return out


def sett_chunks():
    """Sett band behind the kerb: half-metre patches with a common height and tilt, the plane of the crowns; sett_z() adds the stones."""
    r = rng(3)
    out = []
    n = 2
    for i in range(n):
        for j in range(int((Y_N + 12 - Y_S + 12) / 0.5)):
            y0 = Y_S - 12 + j * 0.5
            w = (X_BAND - X_KERB - KERB_W) / n
            out.append(_stone("sett", X_KERB + KERB_W + i * w, X_KERB + KERB_W + (i + 1) * w, y0, y0 + 0.5, Z1 - 0.001, r, 0.0008, 0.0010, 0.0, 1,
                              phys=CORRIDOR[0] - 0.4 <= y0 <= CORRIDOR[1] + 0.2))
    return out


SETT_TILE, SETT_DEPTH = 1.15, 0.0075                        # metres the scan of the setts covers; depth of its relief (joints reach 1.2 x this)
_SETT, _SAND = {}, []


def sett_scan():
    """Relief of the scanned setts (0 on the stones, down to -1.2 in the joints) and the borders of its twelve rows; written by prep.py."""
    if not _SETT:
        with np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "setts.npz")) as f:
            _SETT.update(relief=f["relief"] / 255 * -1.2, rows=f["rows"].tolist())
    return _SETT["relief"], _SETT["rows"]


def sett_rows():
    """Rows of the sett band from south to north: y of the row, its depth h, row k of the scan, offset along the row, tint."""
    if "band" not in _SETT:
        J, r = sett_scan()[1], np.random.default_rng(9)
        out, y, k = [], Y_S - 12.0, 0
        while y < Y_N + 11.5:
            k = int(r.choice([q for q in range(12) if q != k]))
            h = ((J[(k + 1) % 12] + (1 if k == 11 else 0)) - J[k]) * SETT_TILE
            out.append((y, h, k, float(r.uniform(0, 9)), float(r.uniform(-1, 1))))
            y += h
        _SETT["band"] = out
    return _SETT["band"]


def sett_uv(x, vf, k, off):
    """Place in the scan of a point x along the row, vf across it (0 = far side)."""
    J = sett_scan()[1]
    e = J[(k + 1) % 12] + (1 if k == 11 else 0)
    return np.stack(np.broadcast_arrays((x + off) / SETT_TILE, 1.0 - (J[k] + (e - J[k]) * vf)), -1)


def _sett_patch(x, y):
    """x, y, z, rx, ry of the half-metre patch (sett_chunks) at a point."""
    x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
    if "tab" not in _SETT:
        C = sett_chunks()
        n = len(C) // 2
        _SETT["tab"] = np.array([[(c["x"], c["y"], c["z"], c["rx"], c["ry"]) for c in C[i * n:(i + 1) * n]] for i in range(2)])
    T = _SETT["tab"]
    return T[np.clip(((x - X_KERB - KERB_W) / ((X_BAND - X_KERB - KERB_W) / 2)).astype(int), 0, 1), np.clip(((y - (Y_S - 12)) / 0.5).astype(int), 0, T.shape[1] - 1)]


def sett_plane(x, y):
    """Plane through the crowns of the setts."""
    c = _sett_patch(x, y)
    return c[..., 2] - c[..., 4] * (x - c[..., 0]) + c[..., 3] * (y - c[..., 1])


def sett_relief(uv):
    S = sett_scan()[0]
    n = len(S)
    q = uv[..., 0] % 1.0 * n - 0.5, (1 - uv[..., 1]) % 1.0 * n - 0.5
    i0, j0 = np.floor(q[1]).astype(int), np.floor(q[0]).astype(int)
    fi, fj = q[1] - i0, q[0] - j0
    g = lambda a, c: S[a % n, c % n]                          # noqa: E731
    return SETT_DEPTH * ((1 - fi) * ((1 - fj) * g(i0, j0) + fj * g(i0, j0 + 1)) + fi * ((1 - fj) * g(i0 + 1, j0) + fj * g(i0 + 1, j0 + 1)))


def sett_sand(x, y):
    """Top of the sand in the joints of the setts: 4.5 mm below the crowns in the middle, uneven, washed out here and there."""
    if not _SAND:
        r = np.random.default_rng(77)
        _SAND.extend((d, r.uniform(-1, 1, (64, 64))) for d in (0.43, 0.11, 0.024))
    x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
    v = []
    for d, g in _SAND:
        i, j = np.floor(x / d).astype(int), np.floor(y / d).astype(int)
        a, b = x / d - i, y / d - j
        a, b = (3 - 2 * a) * a * a, (3 - 2 * b) * b * b
        v.append((1 - a) * ((1 - b) * g[i % 64, j % 64] + b * g[i % 64, (j + 1) % 64]) + a * ((1 - b) * g[(i + 1) % 64, j % 64] + b * g[(i + 1) % 64, (j + 1) % 64]))
    return sett_plane(x, y) - np.clip(0.0045 + 0.0024 * v[0] + 0.0020 * v[1] + 0.0007 * v[2] + 0.004 * np.clip(-0.45 - v[1], 0, 1), 0.0022, 0.0085)


def sett_z(x, y):
    """Height of the setts with every stone and joint: what the wheels roll over, in the picture and in the physics. (ground() gives the
    plane of the crowns there: what a flat sole stands on.)"""
    x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
    R = sett_rows()
    y0 = np.array([q[0] for q in R])
    i = np.clip(np.searchsorted(y0, y, "right") - 1, 0, len(R) - 1)
    h, k, off = np.array([q[1] for q in R])[i], np.array([q[2] for q in R])[i], np.array([q[3] for q in R])[i]
    J = np.array(sett_scan()[1])
    e = J[(k + 1) % 12] + (k == 11)
    vf = 1 - (y - y0[i]) / h
    return np.maximum(sett_sand(x, y), sett_plane(x, y) + sett_relief(np.stack([(x + off) / SETT_TILE, 1.0 - (J[k] + (e - J[k]) * vf)], -1)))


def setts():
    """The setts near the route, stone by stone (box, height and tilt of its top fitted to the scan by prep.py): the physics of sett_z()."""
    if "stones" not in _SETT:
        J, T = sett_scan()[1], SETT_TILE
        with np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "setts.npz")) as f:
            F = f["stones"]                                  # row, left, right, top, bottom (shares of the scan), height at the middle (mm), slopes
        e0, e1 = X_KERB + KERB_W + 0.004, X_BAND - 0.004
        out = []
        for y, h, k, off, tint in sett_rows():
            if not CORRIDOR[0] - 0.7 < y < CORRIDOR[1] + 0.7:
                continue
            for _, u0, u1, v0, v1, z, su, sv in F[F[:, 0] == k]:
                yb, ya = y + h - (v0 - J[k]) * T, y + h - (v1 - J[k]) * T                # the picture's rows run from the far side to the near one
                for m in range(int((e0 + off) / T) - 1, int((e1 + off) / T) + 2):
                    xa, xb = (u0 + m) * T - off, (u1 + m) * T - off
                    a, b = max(xa, e0), min(xb, e1)
                    if b - a < 0.012:
                        continue
                    xc, yc = (a + b) / 2, (ya + yb) / 2
                    q = _sett_patch(xc, yc)
                    out.append(dict(region="sett", x=xc, y=yc, lx=b - a, ly=yb - ya, z=float(sett_plane(xc, yc)) + z / 1e3 + su * (xc - (xa + xb) / 2),
                                    ry=float(q[4]) - su, rx=float(q[3]) - sv, phys=True))
        _SETT["stones"] = out
    return _SETT["stones"]


def kerbs():
    """Granite kerb stones, 1 m long."""
    r = rng(4)
    out = []
    n0 = int(Y_S - 12) - 8
    for j in range(n0, int(Y_N + 32)):
        out.append(dict(y0=j * KERB_L, y1=(j + 1) * KERB_L, z=Z1 + float(np.clip(r.normal(0, 0.0012), -0.0025, 0.0025)), rx=float(r.normal(0, 0.0008)),
                        dx=float(np.clip(r.normal(0, 0.0012), -0.0025, 0.0025)), seed=int(r.integers(1 << 30)), phys=-4.0 <= j <= 5.0))
    return out


def steps():
    """Solid granite steps: three blocks across, joints staggered."""
    r = rng(5)
    out = []
    for i in range(NSTEP):
        y0, y1 = STAIR_Y
        cuts = [y0, y0 + 1.28, y0 + 2.52, y1] if i % 2 else [y0, y0 + 0.92, y0 + 2.12, y0 + 3.02, y1]
        depth = (X_NOSE - X_SQ) if i == NSTEP - 1 else RUN + 0.05
        for a, b in zip(cuts[:-1], cuts[1:]):
            out.append(dict(i=i, x0=X_STAIR + i * RUN, x1=X_STAIR + i * RUN + depth, y0=a, y1=b, z=Z1 + (i + 1) * RISE,
                            dx=float(r.uniform(-0.001, 0.001)), dz=float(r.uniform(-0.0008, 0.0008)), seed=int(r.integers(1 << 30))))
    return out


_RASTER = {}


def raster(d=0.02):
    """True ground height on a grid of 20 mm cells: (x0, y0, d, z[ix, iy]). Steps and kerb fall on cell borders."""
    if d in _RASTER:
        return _RASTER[d]
    x0, y0, x1, y1 = -8.0, -14.0, 27.0, 14.0
    X = x0 + d * (np.arange(int(round((x1 - x0) / d))) + 0.5)
    Y = y0 + d * (np.arange(int(round((y1 - y0) / d))) + 0.5)
    z = np.zeros((len(X), len(Y)), np.float32)
    ix = lambda v: int(np.clip(round((v - x0) / d), 0, len(X)))      # noqa: E731
    iy = lambda v: int(np.clip(round((v - y0) / d), 0, len(Y)))      # noqa: E731
    z[:ix(X_OPP)] = Z1
    g = slice(ix(GUT_X), ix(X_KERB))
    z[g] = -GUT_D * np.clip((X[g] - GUT_X) / 0.22, 0, 1)[:, None]
    z[ix(X_KERB):] = Z1
    j0, j1 = iy(STAIR_Y[0]), iy(STAIR_Y[1])
    for i in range(NSTEP - 1):
        z[ix(X_STAIR + i * RUN):, j0:j1] = Z1 + (i + 1) * RISE
    z[ix(X_SQ):] = Z2
    a, b = ix(X_RAMP), ix(X_RAMP + RAMP_RUN)
    z[a:b, iy(RAMP["y0"]):iy(RAMP["y1"])] = (Z1 + (X[a:b] - X_RAMP) * math.tan(math.radians(RAMP["deg"])))[:, None]
    for s in slabs() + sett_chunks():
        i0, i1, k0, k1 = ix(s["x"] - s["lx"] / 2), ix(s["x"] + s["lx"] / 2), iy(s["y"] - s["ly"] / 2), iy(s["y"] + s["ly"] / 2)
        if i1 > i0 and k1 > k0:
            z[i0:i1, k0:k1] = s["z"] - s["ry"] * (X[i0:i1, None] - s["x"]) + s["rx"] * (Y[None, k0:k1] - s["y"])
    for k in kerbs():
        z[ix(X_KERB):ix(X_KERB + KERB_W), iy(k["y0"]):iy(k["y1"])] = k["z"]
    for s in steps():
        if s["i"] == NSTEP - 1:
            z[ix(s["x0"]):ix(s["x1"]), iy(s["y0"]):iy(s["y1"])] = Z2
    _RASTER[d] = (x0, y0, d, z)
    return _RASTER[d]


def ground(x, y):
    """True ground height, any shape of arrays."""
    x0, y0, d, z = raster()
    i = np.floor((np.asarray(x, float) - x0) / d + 1e-6).astype(np.int64)
    j = np.floor((np.asarray(y, float) - y0) / d + 1e-6).astype(np.int64)
    return z[np.clip(i, 0, z.shape[0] - 1), np.clip(j, 0, z.shape[1] - 1)].astype(float)


# ------------------------------------------------------------------ fixed things
MARKS = dict(pave=(4.0, 9.5, -13.0, 13.0), square=(9.5, 20.0, -12.5, 13.0), street=(-4.0, 2.72, -13.0, 13.0))          # x0, x1, y0, y1; history of the paving, prep.marks -> ground.marks
POOLS = ((12.68, 0.98, 1.15, -2.6), (13.50, -3.05, 0.55, -3.0), (19.30, 4.55, 0.70, -2.7), (5.35, -3.90, 0.95, -2.4), (7.15, 1.70, 0.60, -2.3), (4.75, 4.85, 1.25, None), (8.55, -6.10, 0.95, None), (8.75, 7.90, 0.90, None), (16.30, -8.10, 1.10, None),
         (15.10, 7.40, 1.00, None), (10.45, 6.10, 0.80, None), (18.60, -7.00, 0.75, None), (6.60, -9.00, 1.10, None),
         (1.95, 4.30, 1.10, 0.9), (2.10, -4.10, 1.30, 1.0), (-0.40, 7.60, 1.20, 0.8), (-2.90, 1.90, 1.00, 0.7), (1.20, -9.00, 1.50, 0.9), (2.25, 7.40, 0.70, 1.1))          # low places of the ground: x, y, reach, water level (mm against the nominal height, None = 0.8 mm over the lower third of the stones there); none within 0.9 m of the robot's way
WAYS = (((-3.0, -0.6), (3.0, -0.6), (7.0, -1.0), (9.9, -1.3), (12.0, -1.0), (15.0, -1.6), (19.0, -1.2), (24.0, -1.2)),
        ((5.0, -0.8), (6.8, 3.6), (14.6, 3.7), (16.8, 1.0), (18.8, -1.0)))                  # where the robot goes: street, stairs, door; and round over the ramp
PLANTERS = ((5.6, -5.2), (5.8, 7.2), (11.7, -5.9), (17.6, -5.2), (17.8, 1.6))
PLANTER = dict(half=0.45, h=0.55, t=0.006)
SILLS = ((-10.121, -8.174), (-6.746, -4.789), (5.379, 7.336), (8.764, 10.711))      # window sills of the library: from, to (y); town.py draws them
BOLLARDS = tuple((X_KERB + 0.55, y) for y in (-9.6, -8.0, -6.4, -4.8, -3.2, -1.6, 1.6, 3.2, 4.8, 6.4, 8.0, 9.6))
BOLLARD = dict(r=0.06, h=0.95)
LAMPS = ((3.62, -11.2), (3.62, 11.2), (10.6, 8.6), (18.8, -9.4))

# walls: name, x0, x1, y0, y1, z0, z1 (top includes the 60 mm coping)
WALLS = [("terrace_wall1", X_SQ, X_SQ + 0.24, Y_S, STAIR_Y[0] - 0.2, 0.0, Z2 + 0.45),
         ("terrace_wall2", X_SQ, X_SQ + 0.24, STAIR_Y[1] + 0.2, RAMP["y0"] - RWALL, 0.0, Z2 + 0.45),
         ("terrace_wall3", X_SQ, X_SQ + 0.24, RAMP["y1"] + RWALL, Y_N, 0.0, Z2 + 0.45),
         ("rampwall3", X_SQ, X_RAMP + RAMP_RUN, RAMP["y0"] - 0.12, RAMP["y0"], 0.0, Z2 + 0.45),
         ("rampwall5", X_SQ, X_RAMP + RAMP_RUN, RAMP["y1"], RAMP["y1"] + 0.12, 0.0, Z2 + 0.45),
         ("south_wall", X_SQ + 0.24, 13.5, Y_S - 0.24, Y_S, 0.0, Z2 + 0.45)]
CHEEKS = dict(y=((STAIR_Y[0] - 0.2, STAIR_Y[0]), (STAIR_Y[1], STAIR_Y[1] + 0.2)), x0=X_STAIR + 0.004, x1=X_SQ + 0.24, z0=Z1 + 0.42, z1=Z2 + 0.45)


def lamp_z(x, y, r=0.17):
    """Foot plate of a lamp post: on the highest stone under it."""
    a = np.linspace(0, 2 * math.pi, 24, endpoint=False)
    return float(max(ground(x + q * np.cos(a), y + q * np.sin(a)).max() for q in (0.0, r / 2, r))) + 2e-4


def planter_z(i, h=0.45):
    """A planter stands on the highest stone under it."""
    x, y = PLANTERS[i]
    u, v = np.meshgrid(np.linspace(-h, h, 46), np.linspace(-h, h, 46))
    return round(float(ground(x + u, y + v).max()) + 2e-4, 5)


RAIL_R = 0.021
COPING, WALL_IN = 0.06, 0.015                                # coping stones: thickness, how far the wall stands back below them
# rails: polylines of the top tube, posts under them (x, y, foot z, top z)


def rails():
    c, s = CHEEKS, []
    for y0, y1 in c["y"]:
        y = (y0 + y1) / 2
        za, zb = c["z0"] + 0.50, c["z1"] + 0.50
        k = (zb - za) / (X_SQ - c["x0"])                   # the rail runs parallel to the coping
        foot = max(ground(X_SQ + 0.62 + q * np.cos(t), y + q * np.sin(t)).max() for q in (0.0, 0.025, 0.045) for t in [np.linspace(0, 6.3, 24)])
        s.append(dict(line=[(c["x0"] + 0.14, y, za + 0.14 * k), (X_SQ, y, zb), (X_SQ + 0.62, y, zb)], ends=True,
                      posts=[(c["x0"] + 0.20, y, c["z0"] + 0.20 * k, za + 0.20 * k), (X_SQ + 0.05, y, c["z1"], zb), (X_SQ + 0.62, y, float(foot), zb)]))
    x1 = X_RAMP + RAMP_RUN
    for y in (RAMP["y0"] - 0.06, RAMP["y1"] + 0.06):
        zt, xs = Z2 + 0.95, np.linspace(X_SQ + 0.15, x1 - 0.12, 4)
        s.append(dict(line=[(xs[0], y, zt), (xs[-1], y, zt)], ends=True, posts=[(float(x), y, Z2 + 0.45, zt) for x in xs]))
    return s


# neighbouring buildings as solids: name, x0, x1, y0, y1, z0, height above z0
BLOCKS = [("block_main_s", X_WALL, X_WALL + 10, Y_S, LOBBY["y0"] - 0.15, Z2, 11.4), ("block_main_n", X_WALL, X_WALL + 10, LOBBY["y1"] + 0.15, Y_N, Z2, 11.4),
          ("block_north", X_NSIDE, X_WALL + 10, Y_N, Y_N + 11, 0.0, 11.5), ("block_south", 13.52, X_WALL + 10, Y_S - 11.5, Y_S, 0.0, 10.4),
          ("block_north2", X_NSIDE, X_NSIDE + 10, Y_N + 11, 47, 0.0, 9.6), ("block_south2", X_NSIDE, X_NSIDE + 12, -47, Y_S - 11.5, 0.0, 9.0),
          ("block_west", X_WEST - 9, X_WEST, -3.5, 47, 0.0, 9.0), ("park_wall", X_WEST - 0.3, X_WEST, -47, -3.5, 0.0, 0.95)]

# ------------------------------------------------------------------ furniture and loose things
# SHAPES: collision primitives per kind in the object's own frame (origin on the floor under its middle, front +x), fitted to the visible
# meshes by shapes.py: [type box | cyl | ball, centre, size, quaternion or null, weight]
SHAPES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "shapes.json")
SHAPES = {k: v for k, v in json.load(open(SHAPES_FILE)).items() if k != "note"} if os.path.exists(SHAPES_FILE) else {}


def dressing():
    """Small fixed things measured from the finished picture (build_scene.dressing)."""
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dressing.json")
    return json.load(open(p)) if os.path.exists(p) else []


MASS = dict(chair=4.6, cone=1.9, carton=3.2, parcel=1.6, ball=0.43, crate=1.4, wetsign=1.1, board=7.0)
FRICTION = dict(chair=0.45, cone=0.8, carton=0.45, parcel=0.45, ball=0.6, crate=0.4, wetsign=0.4, board=0.5)
# laid over a thing: mass, boxes in its own frame (centre, half sizes, turn about y in radians); measured by props.jacket()
WORN = dict(chair21=(0.9, (((-0.3210, 0.0025, 0.5577), (0.0457, 0.2375, 0.2783), 0.0), ((-0.1664, 0.0017, 0.6650), (0.0165, 0.1998, 0.1815), -0.3812),
                           ((-0.2659, 0.0031, 0.8582), (0.0452, 0.1979, 0.0217), 0.0))))

_deg = math.radians
# name, shape, x, y, z, yaw (deg), movable
THINGS = [
    # cafe
    ("table0", "table", 12.6, -2.95, Z2, -80.1, 0), ("chair00", "chair", 11.989, -3.084, Z2, 8.5, 1), ("chair01", "chair", 13.215, -2.881, Z2, -175.3, 1),
    ("table1", "table", 13.9, 0.52, Z2, 22.0, 0), ("chair10", "chair", 13.695, 1.137, Z2, -68.8, 1), ("chair11", "chair", 14.579, 0.766, Z2, -151.6, 1),
    ("table2", "table", 15.4, -3.62, Z2, -46.2, 0), ("chair20", "chair", 14.974, -4.07, Z2, 46.4, 1), ("chair21", "chair", 15.825, -3.192, Z2, -133.8, 1),
    ("table3", "table", 16.1, -0.06, Z2, -83.1, 0), ("chair30", "chair", 16.694, 0.044, Z2, -166.9, 1), ("chair31", "chair", 15.87, 0.98, Z2, -36.0, 1),
    ("table4", "table", 14.1, -6.6, Z2, -52.3, 0), ("chair40", "chair", 14.628, -6.246, Z2, -155.2, 0), ("chair41", "chair", 13.608, -6.98, Z2, 32.4, 0),
    ("table5", "table", 16.0, -7.9, Z2, 71.6, 0), ("chair50", "chair", 15.408, -7.73, Z2, -22.3, 0), ("chair51", "chair", 15.79, -8.591, Z2, 78.5, 0),
    ("table6", "table", 11.6, -8.9, Z2, -61.7, 0), ("chair60", "chair", 12.171, -8.611, Z2, -153.0, 0), ("chair61", "chair", 11.062, -9.191, Z2, 19.6, 0),
    ("parasol0", "parasol", 14.55, -5.05, Z2, 12, 0), ("parasol1", "parasol", 13.2, -8.55, Z2, 30, 0), ("board0", "board", 11.52, -4.24, Z2, 152, 0),
    # square, by the building
    ("bench0", "bench", 19.1, 6.9, Z2, 180, 0), ("bin0", "bin", 19.1, 4.6, Z2, 20, 0), ("bench1", "bench", 10.25, -11.0, Z2, 0, 0),
    ("carton0", "carton", 19.02, -3.35, Z2, 8, 1), ("carton1", "carton", 18.86, -3.90, Z2, -24, 1), ("parcel0", "parcel", 19.05, -3.32, Z2 + 0.342, 21, 1),
    ("crate0", "crate", 19.12, -2.52, Z2, 86, 1), ("tubplant0", "tubplant", 19.35, 1.35, Z2, 0, 0), ("tubplant1", "tubplant", 19.35, -5.5, Z2, 70, 0),
    # pavement
    ("ball0", "ball", 5.72, 0.66, Z1, 40, 1), ("bin1", "bin", 7.6, -5.4, Z1, -40, 0), ("bench2", "bench", 7.45, -7.9, Z1, 180, 0),
    ("cabinet1", "cabinet1", 7.72, 6.2, Z1, 180, 0), ("cabinet2", "cabinet2", 7.72, 7.15, Z1, 180, 0), ("sign0", "sign", 3.42, 7.1, Z1, 0, 0), ("sign1", "sign", 3.42, -12.6, Z1, 0, 0),
    ("stand0", "stand", 6.2, 9.0, Z1, 0, 0), ("stand1", "stand", 6.2, 9.9, Z1, 0, 0), ("stand2", "stand", 6.2, 10.8, Z1, 0, 0),
    ("bike0", "bike", 6.15, 9.13, Z1, 4, 0), ("bike1", "bike_b", 6.28, 10.62, Z1, 183, 0),
    # street: a small patch under repair with cones round it, a car under a cover
    ("cone0", "cone", 0.10, 1.40, 0.0, 12, 1), ("cone1", "cone", 1.62, 1.38, 0.0, 47, 1), ("cone2", "cone", 1.66, 3.10, 0.0, 80, 1), ("cone3", "cone", 0.02, 3.16, 0.0, 30, 1),
    ("car0", "car", -2.95, 8.2, 0.0, 1.0, 0), ("car1", "car", -2.90, 15.4, 0.0, 181.0, 0),
    # lobby
    ("armchair0", "armchair", 21.05, -3.92, Z2, 18, 0), ("armchair1", "armchair", 23.35, -3.95, Z2, 155, 0), ("coffeetable0", "coffeetable", 22.2, -3.85, Z2, 3, 0),
    ("tubplant2", "tubplant", 20.85, 2.05, Z2, 0, 0), ("tubplant3", "tubplant_b", 21.92, 2.12, Z2, 120, 0), ("tubplant4", "tubplant", 25.4, -4.45, Z2, 200, 0),
    ("wetsign0", "wetsign", 22.35, 0.35, Z2, 200, 1), ("parcel1", "parcel", 24.25, 0.15, Z2, 12, 1), ("carton2", "carton", 24.75, 0.28, Z2, 95, 1)]
DESK = dict(x0=24.6, x1=25.3, y0=-3.2, y1=-0.6, h=1.05)
SHELF = dict(x0=20.55, x1=24.55, d=0.26, h=2.25)                           # book shelf along the south wall of the lobby
MAT = dict(x0=20.42, x1=21.92, y0=-2.05, y1=-0.35)                         # door mat, flush with the floor
HATCH = dict(x=0.86, y=2.28, sx=1.10, sy=1.30)                             # the street patch between the cones
MANHOLE = dict(x=1.35, y=-0.25, s=0.70)                                    # square cover, flush with the asphalt
CRACKED = dict(x0=0.46, x1=GUT_X - 0.0008, y0=-3.62, y1=1.63)                # here the cracks of the road are real grooves, prep.cracks()
GULLY = dict(x=2.845, y=2.55, sx=0.29, sy=0.50)                              # drain grate, lies in the slope of the gutter
DOOR_LEAF = dict(x=X_WALL + 0.166, y=DOOR["y"] + DOOR["w"] / 2 + 0.012, t=0.045, w=0.985, h=2.13, open=97.0, mass=31.0, lo=-12.0, hi=14.0)   # hinge axis; open angle from closed

HINGES = (0.25, 1.05, 1.90)                                 # heights of the three hinges
HANDLE = dict(d=0.060, z0=0.62, z1=1.52, r=0.0125)                          # bar handles of the door leaf, on both sides
START = (-1.0, -0.6, 0.0)
GOAL = (23.0, -1.2)
# people: waypoint loops (x, y), walking speed
PEOPLE = [dict(path=[(4.55, -8.5), (4.5, 9.0)], v=1.25, start=0.45), dict(path=[(6.9, 8.1), (6.9, 1.0), (6.7, -5.2), (6.5, -8.8)], v=1.05, start=0.55),
          dict(path=[(17.3, -10.9), (17.5, -7.2), (16.55, -5.3), (16.75, -2.1), (10.9, -1.6), (10.5, -3.2), (10.45, -7.9)], v=1.15, start=0.2),
          dict(path=[(15.3, 9.5), (15.3, 2.6), (14.6, 1.98), (12.3, 1.9), (11.2, -0.6), (10.6, -3.3)], v=1.2, start=0.35),
          dict(path=[(18.0, 9.2), (18.1, 3.6), (18.63, 2.3), (18.66, 1.2), (18.5, -1.0), (17.7, -2.7), (18.12, -3.9), (18.55, -4.6), (18.57, -5.8), (18.4, -6.6), (17.7, -10.6)], v=1.3, start=0.5)]


def stamp(names=("layout.py", "shapes.json", "setts.npz", "settled.json", "dressing.json")):
    """Which state the numbers of picture and physics come from: {file: hash}. build_scene writes it into the scene, export_visible hands it on,
    check_overlap refuses to compare meshes of one state with collision shapes of another."""
    import hashlib
    d = os.path.dirname(os.path.abspath(__file__))
    return {n: hashlib.sha256(open(os.path.join(d, n), "rb").read()).hexdigest()[:12] for n in names}


SETTLED = os.path.join(os.path.dirname(os.path.abspath(__file__)), "settled.json")


def settled():
    """Rest poses of the movable things: {name: ((x, y, z), (w, x, y, z))}, written by campus.settle()."""
    return {k: (tuple(v[0]), list(v[1])) for k, v in json.load(open(SETTLED)).items()} if os.path.exists(SETTLED) else {}


FIXED = ("bench", "parasol", "cabinet1", "cabinet2", "car", "stand", "sign", "bike", "bike_b")          # bolted down or too heavy to matter: on the highest stone


def rest_z(name, kind, x, y, yaw):
    """Highest ground under the feet of a fixed thing (lowest 20 mm of its collision shapes)."""
    z, a = [], _deg(yaw)
    for t, c, size, q, _ in SHAPES[kind]:
        if t == "box" and c[2] - size[2] < 0.02:
            u, v = np.meshgrid(np.linspace(-1, 1, 9) * size[0] + c[0], np.linspace(-1, 1, 9) * size[1] + c[1])
        elif t == "cyl" and c[2] - size[1] < 0.02:
            r, w = np.meshgrid(np.linspace(0, 1, 5) * size[0], np.linspace(0, 6.283, 13))
            u, v = c[0] + r * np.cos(w), c[1] + r * np.sin(w)
        else:
            continue
        z.append(ground(x + math.cos(a) * u - math.sin(a) * v, y + math.sin(a) * u + math.cos(a) * v).max())
    return round(float(max(z)) + 2e-4, 5)


def rot(yaw, p):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * p[0] - s * p[1], s * p[0] + c * p[1], p[2])


def _mat(q):
    if q is None:
        return np.eye(3)
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def footprint(zmax=1.0):
    """Discs and boxes that a robot 0.64 m wide and 0.7 m tall has to stay out of: [(kind, x, y, half x, half y or None, yaw)]."""
    F = []
    for n, k, x, y, z, yaw, mv in THINGS:
        a = _deg(yaw)
        for t, c, size, q, _ in SHAPES[k]:
            p = rot(a, c)
            if t == "box":
                R = _mat(q)
                E = np.abs(R[:, None, :] * np.array(size)[None, None, :]).sum(2)[:, 0]
                if c[2] - E[2] > zmax:
                    continue
                u = R[:2] * np.array(size)                                   # the box's axes in plan: a rectangle along the longest one
                j = int(np.argmax(np.hypot(u[0], u[1])))
                b = math.atan2(u[1, j], u[0, j])
                w = np.array([[math.cos(b), math.sin(b)], [-math.sin(b), math.cos(b)]]) @ u
                F.append(("box", x + p[0], y + p[1], float(np.abs(w[0]).sum()), float(np.abs(w[1]).sum()), a + b))
            elif c[2] - size[-1] < zmax:
                F.append(("disc", x + p[0], y + p[1], size[0], None, 0))
    F += [("box", x, y, 0.45, 0.45, 0) for x, y in PLANTERS] + [("disc", x, y, BOLLARD["r"], None, 0) for x, y in BOLLARDS]
    F += [("disc", x, y, 0.13, None, 0) for x, y in LAMPS]
    F += [("box", (a + b) / 2, (c + d) / 2, (b - a) / 2, (d - c) / 2, 0) for _, a, b, c, d, _, _ in WALLS]
    F += [("box", (CHEEKS["x0"] + CHEEKS["x1"]) / 2, (a + b) / 2, (CHEEKS["x1"] - CHEEKS["x0"]) / 2, (b - a) / 2, 0) for a, b in CHEEKS["y"]]
    F += [("box", (a + b) / 2, (c + d) / 2, (b - a) / 2, (d - c) / 2, 0) for _, a, b, c, d, _, _ in BLOCKS]
    d0, d1 = DOOR["y"] - DOOR["w"] / 2, DOOR["y"] + DOOR["w"] / 2
    L = LOBBY
    F += [("box", X_WALL + 0.125, (Y_S + d0) / 2, 0.125, (d0 - Y_S) / 2, 0), ("box", X_WALL + 0.125, (Y_N + d1) / 2, 0.125, (Y_N - d1) / 2, 0),
          ("box", (L["x0"] + L["x1"]) / 2, L["y0"], (L["x1"] - L["x0"]) / 2, 0.1, 0), ("box", (L["x0"] + L["x1"]) / 2, L["y1"], (L["x1"] - L["x0"]) / 2, 0.1, 0),
          ("box", L["x1"], (L["y0"] + L["y1"]) / 2, 0.1, (L["y1"] - L["y0"]) / 2, 0), ("box", (DESK["x0"] + DESK["x1"]) / 2, (DESK["y0"] + DESK["y1"]) / 2, 0.35, 1.3, 0)]
    a = _deg(DOOR_LEAF["open"] - 90)
    F.append(("box", DOOR_LEAF["x"] + math.cos(a) * DOOR_LEAF["w"] / 2, DOOR_LEAF["y"] + math.sin(a) * DOOR_LEAF["w"] / 2, DOOR_LEAF["w"] / 2, DOOR_LEAF["t"] / 2, a))
    return F
