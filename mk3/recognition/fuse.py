"""
From a box in the picture to a place on the ground, with the depth picture and the LiDAR scan.

    q = position(cls, box, depth, lidar, pitch, ground)   ->   dict(xyz=(x, y, z) of the middle, near=distance to the front of it, size=(l, w, h), how=..., sd=..., fit=...) or None

fit: True if a thing of that class can have the size that the box has at that distance and stands on the ground, False if not, None if nothing was measured in the box.
Frame here: robot upright (turned level), origin on the ground under the axle, x forward, y left, z up. The robot's pose in the odometry frame is applied by the caller.
Points on the ground are left out; what remains in the box falls into groups one behind the other (the thing, what hides it, the background seen past
it). Which group is the thing decides its share of the points and how well its distance fits what the picture alone says: where the lower edge of the box
meets the ground, and for a ball its size.
"""
import math

import numpy as np

import camera as C

HALF = dict(person=0.09, ball=0.05, dog=0.10, suitcase=0.06, chair=0.18, bicycle=0.10, car=0.6)       # m from the middle distance of the seen surface to the middle of the thing
BALL = 0.22                                                 # m, diameter
SIZE = dict(person=(0.5, 0.5, 1.7), ball=(BALL,) * 3, dog=(0.8, 0.3, 0.6), suitcase=(0.5, 0.3, 0.6), chair=(0.5, 0.5, 0.9), bicycle=(1.75, 0.6, 1.1), car=(4.4, 1.8, 1.45), bench=(1.8, 0.6, 0.85))
# what a thing of the class can measure (m): width of the box, height of its upper edge over the ground, height of its lower edge at most. Wide on purpose: a child, somebody
# sitting, a cow among the animals, a van among the cars. Upper limits always hold; the lower ones not where the box is cut by the edge of the picture.
FIT = dict(person=(.12, 1.3, .5, 2.2, .6), ball=(.10, .34, .10, .45, .15), bicycle=(.25, 2.3, .65, 1.6, .35), car=(.8, 7.0, .8, 3.8, .6), dog=(.12, 2.4, .12, 1.9, .3),
           suitcase=(.12, 1.1, .15, 1.15, .35), chair=(.25, 2.4, .45, 1.45, .35), bench=(.4, 3.5, .35, 1.3, .5), umbrella=(.5, 6, .5, 4, 9), plant=(.1, 5, .1, 9, 9))
BEHIND = 4.0                                                # m: somebody that near behind a post of the map would show as points that are not in the map
FAR_DEPTH = 4.0                                             # m, beyond this the depth picture is not used
SD_DEPTH, SD_LIDAR = 0.007, 0.02                            # noise: 7 mm x distance squared (simworld.Glass), 2 cm


def eye(pitch, m="built"):
    """Camera axes and lens in the frame of this file."""
    lens, tilt = C.mount(m)[:2]
    B = C.rot(0, pitch)
    return B @ C.lens_axes(tilt), np.array([0, 0, C.R_WHEEL]) + B @ lens


def sim_depth(z, seed, gone=None):
    """True depth picture -> what the camera measures: the error model of autonomy/simworld.Glass, up to FAR_DEPTH."""
    r = np.random.default_rng([seed, 435])
    h, w = z.shape
    gone = r.uniform(.10, .30) if gone is None else gone
    ok = (z > 0.28) & (z < FAR_DEPTH) & (r.random(z.shape) > gone)
    P = np.pad(z, 1, mode="edge")
    n = np.stack([P[1:-1, :-2], P[1:-1, 2:], P[:-2, 1:-1], P[2:, 1:-1]])
    e = (np.abs(2 / z - 1 / n[0] - 1 / n[1]) * z > .06) | (np.abs(2 / z - 1 / n[2] - 1 / n[3]) * z > .06)
    q = r.random(z.shape)
    ok &= ~(e & (q < .6))
    far = np.minimum(n.max(0), 2 * FAR_DEPTH)
    z = np.where(e & (q > .85), z + (far - z) * r.random(z.shape), z)
    k = 8                                                   # patches of common error: 4 of the 48 rays of the simulation = 8 % of the width; here the matching window, 16 colour pixels
    m = np.kron(r.normal(0, 1, (h // k + 1, w // k + 1)), np.ones((k, k)))[:h, :w]
    return np.where(ok, z * (1 + r.normal(0, .005)) + SD_DEPTH * z * z * math.sqrt(.5) * (m + r.normal(0, 1, z.shape)), np.nan)


def scan_from_depth(z, R, o, eye, B, seed, m="built", k=2, n=20000):
    """The part of a scan of 0.1 s of the Mid-360 (20,000 points over 360 x 59 deg) in the camera's field, taken from the true depth picture: each ray goes
    out until it passes a visible surface from the front; what only the LiDAR sees, 14 cm over the camera, is missing. World points in and out."""
    r = np.random.default_rng([seed, 360])
    q = int(n * 50 / 360)
    az, el = np.radians(r.uniform(-25, 25, q)), np.radians(r.uniform(-52, 7, q))
    return march(z, R, o, eye, np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1) @ B.T, m, k)


def march(z, R, o, eye, D, m="built", k=2):
    t = np.geomspace(.25, 20, 700)
    u, v, zc = C.project(eye + D[:, None] * t[None, :, None], R, o, m)
    i, j = np.floor(v / k).astype(int), np.floor(u / k).astype(int)
    ok = (zc > .1) & (i >= 0) & (j >= 0) & (i < z.shape[0]) & (j < z.shape[1])
    d = np.where(ok, zc - z[np.where(ok, i, 0), np.where(ok, j, 0)], np.nan)          # > 0: behind the visible surface
    hit = (d[:, :-1] <= 0) & (d[:, 1:] > 0) & (d[:, 1:] - d[:, :-1] < .06 + .06 * t[1:])
    a, first = hit.any(1), hit.argmax(1)
    x = np.arange(len(D))
    s = np.clip(-d[x, first] / np.where(a, d[x, first + 1] - d[x, first], 1), 0, 1)
    return np.where(a[:, None], eye + D * (t[first] + s * (t[first + 1] - t[first]))[:, None], np.nan)


def prior(cls, box, R, o, ground, m="built"):
    """(distance, its standard error) from the picture alone, or None: lower edge on the ground; a ball also from its size."""
    _, _, w, h, f = C.mount(m)
    h = min(w, h)                                           # the network sees the upper square
    u0, v0, u1, v1 = box
    est = []
    if v1 < h - 4:
        d = R @ C.ray((u0 + u1) / 2, v1, m)
        if d[2] < -0.01:
            s = (ground - o[2]) / d[2]
            g = s * math.hypot(d[0], d[1])
            if 0.1 < g < 25:
                est.append((g, max(0.10, g * g * 5 / f / (o[2] - ground) + .05 * g)))
    if cls == "ball" and u0 > 2 and u1 < w - 2:
        d = max(u1 - u0, v1 - v0)
        est.append((f * BALL / d, .10 * f * BALL / d + .05))
    if not est:
        return None
    W = [1 / s ** 2 for _, s in est]
    return sum(g * a for (g, _), a in zip(est, W)) / sum(W), math.sqrt(1 / sum(W)) + (abs(est[0][0] - est[-1][0]) / 2 if len(est) > 1 else 0)


def extent(box, r, R, o, ground, m="built"):
    """Width of a box and heights of its upper and lower edge over the ground, if the thing stands r metres away; and which edges the picture cuts (left/right, top, bottom)."""
    _, _, w, h, _ = C.mount(m)
    h = min(w, h)
    u0, v0, u1, v1 = box
    um, vm = (u0 + u1) / 2, (v0 + v1) / 2
    D = C.ray(np.array([u0, u1, um, um]), np.array([vm, vm, v0, v1]), m) @ R.T
    n = np.hypot(D[:, 0], D[:, 1])
    a = math.atan2(D[2, 1], D[2, 0])
    g = float(ground(o[0] + r * math.cos(a), o[1] + r * math.sin(a)))
    t = np.arctan2(D[:, 1], D[:, 0])
    return r * abs(math.remainder(t[1] - t[0], 2 * math.pi)), o[2] + r * D[2, 2] / n[2] - g, o[2] + r * D[3, 2] / n[3] - g, (u0 < 4 or u1 > w - 4, v0 < 4, v1 > h - 4)


def fits(cls, box, r, R, o, ground, m="built", px=6):
    """Can a thing of this class at distance r fill this box? (True/False, True if only the lower edge speaks against it)."""
    if cls not in FIT:
        return True, False
    a, b, c, d, e = FIT[cls]
    w, top, bot, cut = extent(box, r, R, o, ground, m)
    t = px / C.mount(m)[4] * r                              # inaccuracy of the box
    size = w < 1.1 * b + t and top < 1.1 * d + t and (cut[0] or w > .8 * a - t) and (cut[1] or top > .8 * c - t)
    low = cut[2] or bot < e + t + .02 * r
    return size and low, size and not low


def position(cls, box, depth, lidar, pitch=0.0, ground=None, m="built", k=2, known=None):
    """known(points, tolerance) -> for each point whether the map has a fixed surface there (wall, post, planter). If everything measured in the box is that,
    the box shows what always stands there: fit False. A single point that is not in the map is enough to keep a candidate."""
    R, o = eye(pitch, m)
    ground = ground or (lambda x, y: np.zeros(np.shape(x)))
    u0, v0, u1, v1 = box
    du, dv = .1 * (u1 - u0), (.15 if cls == "ball" else .04) * (v1 - v0)
    a, b, c, d = u0 + du, v0 + dv, u1 - du, v1 - dv
    P, S, src, below = [], [], [], None
    if depth is not None:
        st = max(1, int(math.sqrt(max(1.0, (c - a) * (d - b) / k / k / 2500))))
        v, u = np.mgrid[max(0, int(b / k)):min(depth.shape[0], int(d / k) + 1):st, max(0, int(a / k)):min(depth.shape[1], int(c / k) + 1):st]
        z = depth[v, u]
        q = np.isfinite(z)
        n_px = max(1, q.size)
        if q.sum() >= 5:
            P.append(o + (C.ray(u[q] * k + k / 2, v[q] * k + k / 2, m) * z[q][:, None]) @ R.T)
            S.append(np.full(q.sum(), 1.0 / n_px)), src.append(np.zeros(q.sum()))
    if lidar is not None and len(lidar):
        uu, vv, zz = C.project(lidar, R, o, m)
        q = (uu > u0) & (uu < u1) & (vv > v1) & (vv < v1 + .5 * (v1 - v0)) & (zz > .1)
        below = np.hypot(lidar[q, 0] - o[0], lidar[q, 1] - o[1])               # what stands under the box: does it hide the feet?
        q = (uu > a) & (uu < c) & (vv > b) & (vv < d) & (zz > .1)
        if q.any():
            P.append(lidar[q]), S.append(np.full(q.sum(), 1.0 / max(q.sum(), 6))), src.append(np.ones(q.sum()))
    mid = C.ray((u0 + u1) / 2, (v0 + v1) / 2, m)
    aim = R @ mid
    g0 = float(ground(*(o[:2] + 3 * aim[:2] / np.hypot(*aim[:2]))))
    pr = prior(cls, box, R, o, g0, m)
    if pr:                                                  # once more with the ground at that place
        g0 = float(ground(*(o[:2] + pr[0] * aim[:2] / np.hypot(*aim[:2]))))
        pr = prior(cls, box, R, o, g0, m) or pr
    best, mapped = None, False
    if P:
        P, S, src = np.concatenate(P), np.concatenate(S), np.concatenate(src)
        up = P[:, 2] - ground(P[:, 0], P[:, 1])
        q = up > (.03 if cls == "ball" else .06)
        P, S, src = P[q], S[q], src[q]
        r = np.hypot(P[:, 0] - o[0], P[:, 1] - o[1])
        i = np.argsort(r)
        P, S, src, r = P[i], S[i], src[i], r[i]
        P0, r0, src0 = P, r, src
        if known is not None and len(r) >= 5:
            q = src == 1 if (src == 1).sum() >= 5 else np.ones(len(r), bool)
            j = np.flatnonzero(q)[:: max(1, int(q.sum() / 60))]
            mapped = bool(known(P[j], .10 + .01 * r[j] + np.where(src[j] == 0, 1.5 * SD_DEPTH * r[j] ** 2, 0)).mean() > (.97 if cls == "person" else .9))
        if len(r):                                          # single points between two things (false depth at edges) would tie them together
            g = .5 * (.12 + .02 * r + np.where(src == 0, 1.5 * SD_DEPTH * r ** 2, 0))
            c = np.r_[0, np.cumsum(S)]
            q = c[np.searchsorted(r, r + g, "right")] - c[np.searchsorted(r, r - g, "left")] > np.minimum(.04, .25 * S.sum())
            P, S, src, r = P[q], S[q], src[q], r[q]
        if len(r):
            gap = np.diff(r) > .12 + .02 * r[1:] + np.where(src[1:] == 0, 1.5 * SD_DEPTH * r[1:] ** 2, 0)
            lab = np.r_[0, np.cumsum(gap)]
            for j in range(lab[-1] + 1):
                q = lab == j
                w = S[q].sum()
                if q.sum() < 3 or w < .06:
                    continue
                rm = float(np.median(r[q]))
                s = math.log(w) + .25 * math.log(1 + q.sum()) - .15 * rm
                if pr:
                    s -= .5 * min(3.5, abs(rm - pr[0]) / (pr[1] + .10)) ** 2
                ok, low = fits(cls, box, rm, R, o, ground, m)
                if low and (below is None or len(below) == 0 or (below < rm - .25).mean() > .3):
                    ok = True                               # something nearer hides the lower part, or nobody knows
                s -= 0 if ok else 4.0
                if best is None or s > best[0]:
                    best = (s, q, rm, ok)
    if best:
        q, rm = best[1], best[2]
        Q = P[q]
        li = src[q] == 1
        n_l, n_d = int(li.sum()), int((~li).sum())
        r_l, r_d = (float(np.median(r[q][x])) if x.any() else None for x in (li, ~li))
        w_l, w_d = n_l and 1 / (SD_LIDAR ** 2 / min(n_l, 4) + .02 ** 2), n_d and 1 / ((SD_DEPTH * r_d ** 2) ** 2 / 4 + .02 ** 2)
        rm = ((r_l or 0) * w_l + (r_d or 0) * w_d) / (w_l + w_d)
        near, sd, how = float(np.percentile(r[q], 10)), math.sqrt(1 / (w_l + w_d)) + .03, "lidar+depth" if n_l and n_d else "lidar" if n_l else "depth"
        t = Q[:, :2] - o[:2]
        lat = math.atan2(aim[1], aim[0]) if cls in ("ball", "person", "dog", "suitcase") else float(np.median(np.arctan2(t[:, 1], t[:, 0])))
        if known is not None and not mapped and cls == "person":        # the thing itself is a post of the map, and what else the box holds is far behind it (or mapped too)
            tol = lambda r, src: .10 + .01 * r + np.where(src == 0, 1.5 * SD_DEPTH * r ** 2, 0)            # noqa: E731
            i, j = np.flatnonzero(q)[:: max(1, int(q.sum() / 30))], np.flatnonzero(r0 < rm + BEHIND)
            j = j[:: max(1, int(len(j) / 60))]
            mapped = known(P[i], tol(r[i], src[i])).mean() > .9 and known(P0[j], tol(r0[j], src0[j])).mean() > .9
        fit = bool(best[3]) and not mapped
    elif pr:
        rm, near, sd, how, fit = pr[0], pr[0], pr[1], "picture", None
        if cls == "ball" and v1 < C.W - 4:                  # nothing measured, but where it touches the ground its size shows: leaves are smaller
            d = R @ C.ray((u0 + u1) / 2, v1, m)
            if d[2] < -.01:
                g = (g0 - o[2]) / d[2] * math.hypot(d[0], d[1])
                fit = None if fits(cls, box, g, R, o, ground, m, px=3)[0] else False
        lat = math.atan2(aim[1], aim[0])
    else:
        return None
    rr = rm + HALF.get(cls, .1)
    x, y = o[0] + rr * math.cos(lat), o[1] + rr * math.sin(lat)
    L = SIZE.get(cls, (.5, .5, .5))
    return dict(xyz=(x, y, float(ground(x, y)) + L[2] / 2), near=near, bearing=lat, size=L, how=how, sd=sd, fit=fit)
