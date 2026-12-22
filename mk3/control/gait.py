"""
Contact planning over edges the wheels cannot simply roll over (kerbs, steps, stairs, rubble), up and down.

The wheels follow the terrain dilated by the wheel, so the axle's path along the heading line is known; what is free is the
body's pitch and which tips stand where. For every 10 mm of that path the planner asks a statics question of each posture: can
contact forces inside the friction cones (wheels on their contact normals; the front tip, which can also pull because its
clutch locks; the rear tip, an omni-wheel, along its normal only) carry the weight within the arms' torque? Dynamic programming
over (axle position, front tip's place or pitch, which tips stand) then gives the cheapest schedule: when to stop, which arm to
swing, where to put it, how to pitch. It returns a policy for every state, not one trajectory, so a disturbed robot simply
continues from where it is. Stretches without any static support cost extra and are crossed with momentum (climb.py).

A plan is built piecewise, a bounded amount of work per control step, on a fresh piece of the elevation map each time.
"""
import math

import numpy as np

import wbc as W
from wbc import G, HO, L, PX, R, STOW, TR, njit

S = W.S
MM = 1e-3
DX = 0.005                                 # terrain samples along the heading line
H = 0.010                                  # planning step of the axle and of the front tip's place
KA = 0.18                                  # front tip's place: from KA to KA + KN H ahead of the axle
KN = int((PX + L - KA) / H) + 3
PHI0, DPHI, PN = math.radians(-60), math.radians(3), 41    # pitch grid of the postures with the front tip lifted (nose up +)
A_MIN = math.radians(S.MIN_DEG) + 0.02
GAP, GAP_B, SWING, BAD = 25.0, 80.0, 5.0, 1e6    # costs: 10 mm without static support, the same during a swing, one swing, impossible
MU_W, MU_T = 0.66, 0.56                    # friction the plan counts on (the force control may use more)
PLUMB = math.radians(86)                   # steepest arm that carries, below horizontal in the world
ARM_T = 95.0                               # N m, below the peak
ARM_F, ARM_R = 0.020, 0.045                # m, axis of an arm (14 mm thick) above an edge; the rear one leans over the edge just climbed, which may be
                                           # 20 mm further back than the map says
RISE = 0.035                               # m, higher than this is a step
PUSH = 0.05                                # g, acceleration along the path every posture has to allow
DCOM = 0.008                               # m, error of the centre of mass every posture has to survive

# lines the terrain is sampled on: (y, radius of what touches it there); the ball's shoulder counts too
_sh = [0.165, 0.225]
WHEEL_LINES = [(s * y, R) for y in (S.WHEEL_IN * MM + 0.006, HO) for s in (1, -1)] + \
              [(s * y, math.sqrt((S.R_SPHERE * MM) ** 2 - y * y) - (S.R_FREE - S.R) * MM) for y in _sh for s in (1, -1)]
LINES = np.array([y for y, _ in WHEEL_LINES] + [S.TIP_Y[0] * MM, S.TIP_Y[1] * MM, -S.TIP_Y[0] * MM, -S.TIP_Y[1] * MM])
RADII = np.array([r for _, r in WHEEL_LINES])
NW = len(RADII)


@njit(cache=True)
def dilate(h, r, dx, off, out):
    """out[i] = height of the centre of a disc of radius r resting on profile h at i; off: x offset of the touching point."""
    n, m = len(h), int(r / dx)
    for i in range(n):
        best, u = -1e9, 0
        for j in range(max(0, i - m), min(n, i + m + 1)):
            d = (j - i) * dx
            v = h[j] + math.sqrt(max(r * r - d * d, 0.0))
            if v > best:
                best, u = v, j - i
        if best > out[i]:
            out[i], off[i] = best, u * dx


@njit(cache=True)
def at(z, x0, dx, x):
    f = (x - x0) / dx
    i = int(f)
    if i < 0:
        return z[0]
    if i >= len(z) - 1:
        return z[-1]
    return z[i] + (f - i) * (z[i + 1] - z[i])


@njit(cache=True)
def wheel_contacts(h, x0, dx, x, z, eps):
    """Contact angles (towards +x, an edge ahead: positive) of a tyre at (x, z) on the profile: where it is nearest, and a second
    place if it touches there too (within eps), else nan."""
    n = int(R / dx)
    i0 = int(round((x - x0) / dx))
    g = np.full(2 * n + 3, 9.0)
    b = 1
    for j in range(-n, n + 1):
        i, k = i0 + j, j + n + 1
        if 0 <= i < len(h):
            g[k] = math.hypot(x0 + i * dx - x, z - h[i]) - R if z > h[i] else -1.0
            if g[k] < g[b]:
                b = k
    if g[b] > 8.0:
        return 0.0, math.nan
    c = -1
    for k in range(1, 2 * n + 2):
        if abs(k - b) * dx > 0.06 and g[k] < g[b] + eps and g[k] <= g[k - 1] and g[k] <= g[k + 1] and (c < 0 or g[k] < g[c]):
            c = k
    lo, hi = b, b                                               # on the flat: the middle of what is equally near
    while g[lo - 1] < g[b] + 0.001 and b - lo < 8 and lo > 1:
        lo -= 1
    while g[hi + 1] < g[b] + 0.001 and hi - b < 8 and hi < 2 * n + 1:
        hi += 1
    u1 = x0 + (i0 + 0.5 * (lo + hi) - n - 1) * dx - x
    a1 = math.asin(max(-0.98, min(0.98, u1 / R)))
    if c < 0:
        return a1, math.nan
    a2 = math.asin(max(-0.98, min(0.98, (x0 + (i0 + c - n - 1) * dx - x) / R)))
    return min(a1, a2), max(a1, a2)


@njit(cache=True)
def touch(z, raw, x0, dx, X, Z, phi, front, a_from, a_to, n):
    """First contact of a tip lowered along its arc from a_from to a_to (body angles) at axle (X, Z), nose-up pitch phi.
    Returns (arm angle, x of the tip from the axle, z, slope of the ground there, whether the link clears the terrain)."""
    s = 1.0 if front else -1.0
    c, sn = math.cos(phi), math.sin(phi)
    pa = a_from
    a_to = max(a_to, -PLUMB - s * phi)                        # past plumb a millimetre of height moves the tip by centimetres
    for k in range(n + 1):
        a = a_from + (a_to - a_from) * k / n
        bx, bz = s * (PX + L * math.cos(a)), L * math.sin(a)
        x, zt = c * bx - sn * bz, sn * bx + c * bz
        d = Z + zt - at(z, x0, dx, X + x)
        if d <= 0:
            if k == 0:
                return math.nan, 0.0, 0.0, 0.0, False
            for _ in range(7):                                # (bisection: next to a riser the distance jumps)
                m = 0.5 * (pa + a)
                bx, bz = s * (PX + L * math.cos(m)), L * math.sin(m)
                x, zt = c * bx - sn * bz, sn * bx + c * bz
                if Z + zt - at(z, x0, dx, X + x) > 0:
                    pa = m
                else:
                    a = m
            bx, bz = s * (PX + L * math.cos(pa)), L * math.sin(pa)
            x, zt = c * bx - sn * bz, sn * bx + c * bz
            sl = (at(z, x0, dx, X + x + 0.006) - at(z, x0, dx, X + x - 0.006)) / 0.012
            return pa, x, zt, math.atan(sl), arm_clear(raw, x0, dx, X, Z, phi, s, pa)
        pa = a
    return math.nan, 0.0, 0.0, 0.0, False


@njit(cache=True)
def link_clear(raw, x0, dx, X, Z, phi, s, a):
    c, sn = math.cos(phi), math.sin(phi)
    for f in (0.3, 0.45, 0.6, 0.75, 0.87):
        bx, bz = s * (PX + f * L * math.cos(a)), f * L * math.sin(a)
        if Z + sn * bx + c * bz - at(raw, x0, dx, X + c * bx - sn * bz) < 0.018:
            return False
    return True


@njit(cache=True)
def arm_clear(raw, x0, dx, X, Z, phi, s, a, less=0.0):
    """The same for climbing: every 20 mm of the arm, square to it, because it leans steeply over edges."""
    c, sn, ca, sa = math.cos(phi), math.sin(phi), math.cos(a), math.sin(a)
    room = ((ARM_F if s > 0 else ARM_R) - less) / max(abs(c * s * ca - sn * sa), 0.4)
    for k in range(11):
        f = (0.3 + 0.05 * k) * L
        bx, bz = s * (PX + f * ca), f * sa
        if Z + sn * bx + c * bz - at(raw, x0, dx, X + c * bx - sn * bz) < room:
            return False
    return True


@njit(cache=True)
def det3(ax, az, am, bx, bz, bm, cx, cz, cm):
    return ax * (bz * cm - bm * cz) - az * (bx * cm - bm * cx) + am * (bx * cz - bz * cx)


@njit(cache=True)
def carry(gx, gz, gm, cost, use, n, bx, bz, bm):
    """Cheapest non-negative combination of the contact generators that gives the force (bx, bz) and moment bm (per unit weight;
    moment: centre of mass ahead of the axle); returns (cost, wheel share) or (BAD, 0). A linear programme with three
    equations: its optimum is one of the triples."""
    best, share = BAD, 0.0
    for i in range(n):
        if not use[i]:
            continue
        for j in range(i + 1, n):
            if not use[j]:
                continue
            for k in range(j + 1, n):
                if not use[k]:
                    continue
                det = det3(gx[i], gz[i], gm[i], gx[j], gz[j], gm[j], gx[k], gz[k], gm[k])
                if abs(det) < 1e-7:
                    continue
                fi = det3(bx, bz, bm, gx[j], gz[j], gm[j], gx[k], gz[k], gm[k]) / det
                fj = det3(gx[i], gz[i], gm[i], bx, bz, bm, gx[k], gz[k], gm[k]) / det
                fk = det3(gx[i], gz[i], gm[i], gx[j], gz[j], gm[j], bx, bz, bm) / det
                if fi < -1e-6 or fj < -1e-6 or fk < -1e-6:
                    continue
                v = fi * cost[i] + fj * cost[j] + fk * cost[k]
                if v < best:
                    best = v
                    share = (fi if i < 4 else 0.0) + (fj if j < 4 else 0.0) + (fk if k < 4 else 0.0)
    return best, share


@njit(cache=True)
def statics(a1, a2, F, Fon, B, Bon, phi, M, drop, d, use, out):
    """Cost of standing in a posture for (rear lifted, rear standing) x (front rolls, front may pull). F, B: x, z, slope of the
    ground at the front and rear tips (from the axle); drop: centre of mass of the whole robot below the axle;
    d: direction of travel. A posture also has to be able to speed up a little (PUSH), or the robot could stand but not go on."""
    gx, gz, gm, cost = np.zeros(7), np.zeros(7), np.zeros(7), np.ones(7)
    n2 = not math.isnan(a2)
    for m in range(2):
        a = a1 if m == 0 else a2
        if m == 1 and not n2:
            a = a1
        s, c = math.sin(a), math.cos(a)
        for e in range(2):
            mu = MU_W if e == 0 else -MU_W
            x, z = -s + mu * c, c + mu * s
            i = 2 * m + e
            gx[i], gz[i], gm[i] = x, z, R * s * z + R * c * x
    cp, sp = math.cos(phi), math.sin(phi)
    if Fon:
        s, c = math.sin(F[2]), math.cos(F[2])
        xc, zc, lev = F[0] + TR * s, F[1] - TR * c, F[0] - PX * cp
        for e in range(2):
            x, z = -s + e * MU_T * c, c + e * MU_T * s
            gx[4 + e], gz[4 + e], gm[4 + e] = x, z, xc * z - zc * x
            cost[4 + e] = 1.0 + 1.2 * abs(lev) + 0.5 * e if abs(lev * z - (F[1] - PX * sp) * x) * M * G < 2.0 * ARM_T else BAD
    if Bon:
        s, c = math.sin(B[2]), math.cos(B[2])
        xc, zc, lev = B[0] + TR * s, B[1] - TR * c, B[0] + PX * cp
        gx[6], gz[6], gm[6] = -s, c, xc * c + zc * s
        cost[6] = 1.0 + 1.2 * abs(lev)
    for r in range(2):
        for p in range(2):
            out[r, p] = BAD
            if (r == 1 and not Bon) or (p == 1 and not Fon):
                continue
            for i in range(7):
                use[i] = i < 2 or (i < 4 and n2) or (i == 4 and Fon) or (i == 5 and p == 1) or (i == 6 and r == 1)
            # on the flat the body hangs from the axle like a pendulum and finds its balance itself
            flat = abs(a1) < 0.045 and not n2
            shift = 0.0 if flat else DCOM
            al = a1 if not n2 or d < 0 else a2
            bx, bz = d * PUSH * math.cos(al), 1.0 + max(d * PUSH * math.sin(al), 0.0)
            v1, w1 = carry(gx, gz, gm, cost, use, 7, bx, bz, drop * sp + shift)
            if v1 >= BAD and flat and abs(phi) < 0.08:
                v1, w1 = carry(gx, gz, gm, cost, use, 7, 0.0, 1.0, 0.0)
                v2, w2 = v1, w1
                out[r, p] = v1 - 1.0 if v1 < BAD else BAD
                continue
            if v1 >= BAD:
                continue
            v2, w2 = carry(gx, gz, gm, cost, use, 7, bx, bz, drop * sp - shift)
            if v2 < BAD:
                out[r, p] = max(v1, v2) - 1.0 + 3.0 * max(0.0, 0.18 - min(w1, w2))


@njit(cache=True)
def plan_slices(i0, i1, x0, dx, hw, zw, zf, zr, rf, rr, X0, M, zc, d, CA, FA, XA, CB, XB, LB, zi, ai, slope):
    """Statics of all postures for axle positions X0 + i H. CA[i, k, r, p], CB[i, j, r]: cost; FA: nose-up pitch; XA, XB: rear tip's
    x; LB: front tip's place when it is lowered at that pitch (-1: none)."""
    out, use = np.zeros((2, 2)), np.zeros(7, np.bool_)
    F, B = np.zeros(3), np.zeros(3)
    top, none = math.radians(75), math.nan
    for i in range(i0, i1):
        X = X0 + i * H
        Z = at(zw, x0, dx, X)
        zi[i] = Z
        a1, a2 = wheel_contacts(hw, x0, dx, X, Z, 0.002)
        ai[i, 0], ai[i, 1] = a1, a2
        sl = math.atan((at(zw, x0, dx, X + 0.35) - at(zw, x0, dx, X - 0.35)) / 0.7)
        slope[i] = sl
        for k in range(KN):
            CA[i, k] = BAD
            FA[i, k], XA[i, k] = 0.0, none
            fx = KA + k * H
            fz = at(zf, x0, dx, X + fx) - Z
            be = math.atan((at(zf, x0, dx, X + fx + 0.006) - at(zf, x0, dx, X + fx - 0.006)) / 0.012)
            if abs(be) > 0.75:
                continue
            d = math.hypot(fx, fz)
            cg = (d * d + PX * PX - L * L) / (2 * d * PX)
            if abs(cg) > 0.9995:
                continue
            phi = math.atan2(fz, fx) + math.acos(cg)
            a = math.atan2(fz - PX * math.sin(phi), fx - PX * math.cos(phi)) - phi
            if phi < -1.05 or phi > 1.05 or a < max(A_MIN, -PLUMB - phi) or not arm_clear(rf, x0, dx, X, Z, phi, 1.0, a):
                continue
            FA[i, k] = phi
            F[0], F[1], F[2] = fx, fz, be
            b = touch(zr, rr, x0, dx, X, Z, phi, False, top, A_MIN, 40)
            Bon = not math.isnan(b[0]) and b[4] and abs(b[3]) < 0.75
            B[0], B[1], B[2] = b[1], b[2], b[3]
            XA[i, k] = b[1] if Bon else none
            statics(a1, a2, F, True, B, Bon, phi, M, zc, d, use, out)
            w = 1.2 * abs(phi - sl) + 1.5 * max(0.0, abs(phi) - 0.6)
            if a > -0.30:                                        # arm almost in line with its pivot and the axle: cannot pull forward
                out[0, 1], out[1, 1] = out[0, 0], out[1, 0]
            for r in range(2):
                for p in range(2):
                    CA[i, k, r, p] = (out[r, p] + w if out[r, p] < BAD else GAP + w) if (r == 0 or Bon) else BAD
        for j in range(PN):
            phi = PHI0 + j * DPHI
            b = touch(zr, rr, x0, dx, X, Z, phi, False, top, A_MIN, 40)
            Bon = not math.isnan(b[0]) and b[4] and abs(b[3]) < 0.75
            B[0], B[1], B[2] = b[1], b[2], b[3]
            XB[i, j] = b[1] if Bon else none
            LB[i, j] = -1
            t = touch(zf, rf, x0, dx, X, Z, phi, True, top, A_MIN, 40)
            if not math.isnan(t[0]) and t[4] and abs(t[3]) < 0.45:       # not on the very nose of a tread
                k = int(round((t[1] - KA) / H))
                if 0 <= k < KN and CA[i, k, 0, 0] < BAD:
                    LB[i, j] = k
            statics(a1, a2, F, False, B, Bon, phi, M, zc, d, use, out)
            w = 1.2 * abs(phi - sl) + 1.5 * max(0.0, abs(phi) - 0.6) + 0.05
            for r in range(2):
                CB[i, j, r] = (out[r, 0] + w if out[r, 0] < BAD else GAP_B + w) if (r == 0 or Bon) else BAD
            CB[i, j, 0] += GAP                                  # both in the air: only if nothing else goes


@njit(cache=True)
def calm(raw, m, small):
    """The map's own noise (4 mm from cell to cell) looks like a floor full of small steps that the front tip would hop over: median
    over 2 m + 1 samples wherever that changes less than `small`; edges stay where they are."""
    n, w, new = raw.shape[1], np.zeros(2 * m + 1), np.zeros(raw.shape[1])
    for h in raw:
        for i in range(n):
            c = 0
            for j in range(max(i - m, 0), min(i + m + 1, n)):
                v, k = h[j], c
                while k > 0 and w[k - 1] > v:
                    w[k] = w[k - 1]
                    k -= 1
                w[k] = v
                c += 1
            v = 0.5 * (w[(c - 1) // 2] + w[c // 2])
            new[i] = v if abs(v - h[i]) < small else h[i]
        h[:] = new


@njit(cache=True)
def near_edge(zf, x0, dx, x):
    """Cost of putting a tip down less than 30 mm from an edge down: the map may show the edge 20 mm from where it is."""
    return 25.0 if at(zf, x0, dx, x) - min(at(zf, x0, dx, x - 0.06), at(zf, x0, dx, x + 0.06)) > 0.012 else 0.0


@njit(cache=True)
def rolls(zf, x0, dx, x, xn):
    """Can a tip roll from x to xn? Not over a step of more than about 25 mm: it would run into the face."""
    n = max(int(round(abs(xn - x) / DX)), 1)
    a = at(zf, x0, dx, x)
    for m in range(1, n + 1):
        b = at(zf, x0, dx, x + (xn - x) * m / n)
        if abs(b - a) > 0.010:
            return False
        a = b
    return True


@njit(cache=True)
def seen(zf, x0, dx, x, z, a, d):
    """May the front tip come down at x? On a step the wheels are not on yet only when they stand against it: that touch says where its edge is."""
    return d < 0 or at(zf, x0, dx, x) - TR < z - R + RISE or max(abs(a[0]), 0.0 if math.isnan(a[1]) else abs(a[1])) > 0.25


# policy codes: what to do next in a state (a move's argument: index in the next slice, + 100 with the rear tip standing there)
END, MOVE_A, MOVE_B, LIFT_F, LAND_F, LIFT_R, LAND_R, TURN, ROLL = 0, 1, 2, 3, 4, 5, 6, 7, 8


@njit(cache=True)
def solve(N, d, i0, i1, zf, x0, dx, X0, CA, FA, XA, CB, XB, LB, zi, ai, slope, VA, VB, PA, PB):
    """Backward dynamic programming over slices i0 (robot side) ... i1 for travel direction d. V: cost to go; P: (action, argument)."""
    wp = 5.0                                                   # cost per rad of pitch change
    SB, UP = np.zeros((PN, 2), np.bool_), np.zeros(PN, np.int64)
    for i in range(i1, i0 - d, -d):
        last = i == i1
        n = i + d
        for j in range(PN):                                    # the front tip lifts off only where its arc clears the riser ahead by 50 mm,
            UP[j] = LB[i, j]                                   # a rise by 110 mm: the map may be 20 mm wrong, and the robot rolls on
            for m in range(1, 6):
                if UP[j] >= 0 and 0 <= i + m * d < N and abs(LB[i + m * d, j] - UP[j]) > 1:
                    UP[j] = -1
            z = at(zf, x0, dx, X0 + i * H + KA + UP[j] * H) + RISE
            for m in range(6, 12):
                k = LB[i + m, j] if UP[j] >= 0 and d > 0 and i + m < N else -1
                if k >= 0 and at(zf, x0, dx, X0 + (i + m) * H + KA + k * H) > z:
                    UP[j] = -1
        for k in range(KN):
            for r in range(2):
                VA[i, k, r], PA[i, k, r, 0] = BAD, END
                if CA[i, k, r, 1] >= BAD:
                    continue
                if last:
                    VA[i, k, r] = 4.0 * abs(FA[i, k] - slope[i])
                    continue
                best, arg = BAD, 0
                for dk in range(-1, 3):                         # the tip's place on the ground: planted (dk = -d) or rolling
                    kk = k + dk
                    if kk < 0 or kk >= KN:
                        continue
                    mv = dk + d                                 # x travel of the tip on the ground / H
                    if d > 0 and mv < 0 or d < 0 and mv > 0:
                        continue
                    p = 1 if mv == 0 or d < 0 else 0
                    if mv != 0:
                        x = X0 + i * H + KA + k * H
                        if not rolls(zf, x0, dx, x, x + mv * H):
                            continue
                    for rr in range(2):                         # the rear tip may touch down or leave on the way
                        if VA[n, kk, rr] >= BAD or CA[n, kk, rr, p] >= BAD:
                            continue
                        if r == 1 and rr == 1 and not abs(XA[n, kk] + d * H - XA[i, k]) < 0.045:
                            continue
                        c = VA[n, kk, rr] + CA[n, kk, rr, p] + wp * abs(FA[n, kk] - FA[i, k]) + (0.25 * abs(mv) if d < 0 else 0.0)
                        if rr != r:
                            c += SWING / 2 + 0.3
                        if c < best:
                            best, arg = c, kk + (100 if rr else 0)
                for j in range(PN):                             # the front tip lifts on the way
                    if UP[j] == k and VB[n, j, r] < BAD and (r == 0 or abs(XB[n, j] + d * H - XA[i, k]) < 0.045):
                        c = VB[n, j, r] + CB[n, j, r] + SWING / 2 + 0.3 + abs(PHI0 + j * DPHI - FA[i, k])
                        if c < best:
                            best, arg = c, j + 1000 + (100 if r else 0)
                if best < BAD:
                    VA[i, k, r], PA[i, k, r, 0], PA[i, k, r, 1] = best, MOVE_A if arg < 1000 else MOVE_B, arg % 1000
        for j in range(PN):
            for r in range(2):
                VB[i, j, r], PB[i, j, r, 0] = BAD, END
                if CB[i, j, r] >= BAD:
                    continue
                if last:
                    VB[i, j, r] = 4.0 * abs(PHI0 + j * DPHI - slope[i]) + SWING
                    continue
                best, arg = BAD, 0
                for jj in range(max(0, j - 1), min(PN, j + 2)):
                    for rr in range(2):
                        if VB[n, jj, rr] >= BAD or (r == 1 and rr == 1 and not abs(XB[n, jj] + d * H - XB[i, j]) < 0.045):
                            continue
                        c = VB[n, jj, rr] + CB[n, jj, rr] + wp * DPHI * abs(jj - j) + (SWING / 2 + 0.3 if rr != r else 0.0)
                        if c < best:
                            best, arg = c, jj + (100 if rr else 0)
                kk = LB[n, j]                                   # the front tip touches down on the way
                if kk >= 0 and VA[n, kk, r] < BAD and seen(zf, x0, dx, X0 + n * H + KA + kk * H, zi[n], ai[n], d) and (r == 0 or abs(XA[n, kk] + d * H - XB[i, j]) < 0.045):
                    c = VA[n, kk, r] + CA[n, kk, r, 0] + SWING / 2 + 0.3 + abs(PHI0 + j * DPHI - FA[n, kk]) \
                        + (GAP_B if CA[n, kk, r, 1] >= GAP else 0.0) + near_edge(zf, x0, dx, X0 + n * H + KA + kk * H)
                    if c < best:
                        best, arg = c, kk + 1000 + (100 if r else 0)
                if best < BAD:
                    VB[i, j, r], PB[i, j, r, 0], PB[i, j, r, 1] = best, MOVE_B if arg < 1000 else MOVE_A, arg % 1000
        # changes on the spot: only between postures that stand by themselves, also a centimetre to either side
        lo, hi = max(i - 1, 0), min(i + 1, len(zi) - 1)
        for j in range(PN):
            for r in range(2):
                SB[j, r] = max(CB[lo, j, r], CB[i, j, r], CB[hi, j, r]) < GAP
        for it in range(3):
            for k in range(KN - 1, -1, -1):
                for r in range(2):
                    if CA[i, k, r, 1] >= GAP:
                        continue
                    if k + 1 < KN and d > 0 and CA[i, k + 1, r, 0] < GAP and (r == 0 or abs(XA[i, k + 1] - XA[i, k]) < 0.045):
                        x = X0 + i * H + KA + k * H
                        if rolls(zf, x0, dx, x, x + H):
                            c = VA[i, k + 1, r] + 0.15 + wp * abs(FA[i, k + 1] - FA[i, k])
                            if c < VA[i, k, r] - 1e-9:
                                VA[i, k, r], PA[i, k, r, 0], PA[i, k, r, 1] = c, ROLL, k + 1
                    q = 1 - r                                   # the rear tip up or down
                    if CA[i, k, q, 1] < GAP:
                        c = VA[i, k, q] + SWING / 2
                        if c < VA[i, k, r] - 1e-9:
                            VA[i, k, r], PA[i, k, r, 0], PA[i, k, r, 1] = c, LIFT_R if r else LAND_R, k
            for j in range(PN):                                 # lift or land the front tip
                k = LB[i, j]
                if k < 0:
                    continue
                for r in range(2):
                    if CA[i, k, r, 1] < GAP and SB[j, r]:
                        e = SWING / 2 + abs(PHI0 + j * DPHI - FA[i, k])
                        if UP[j] == k and VB[i, j, r] + e < VA[i, k, r] - 1e-9:
                            VA[i, k, r], PA[i, k, r, 0], PA[i, k, r, 1] = VB[i, j, r] + e, LIFT_F, j
                        else:
                            e += near_edge(zf, x0, dx, X0 + i * H + KA + k * H)
                            if VA[i, k, r] + e < VB[i, j, r] - 1e-9 and seen(zf, x0, dx, X0 + i * H + KA + k * H, zi[i], ai[i], d):
                                VB[i, j, r], PB[i, j, r, 0], PB[i, j, r, 1] = VA[i, k, r] + e, LAND_F, k
            for sw in range(2):
                for jj in range(1, PN):
                    j, o = (jj, jj - 1) if sw == 0 else (PN - 1 - jj, PN - jj)
                    for r in range(2):
                        if not SB[j, r]:
                            continue
                        if SB[o, r] and (r == 0 or abs(XB[i, o] - XB[i, j]) < 0.045):
                            c = VB[i, o, r] + 0.1 + wp * DPHI
                            if c < VB[i, j, r] - 1e-9:
                                VB[i, j, r], PB[i, j, r, 0], PB[i, j, r, 1] = c, TURN, o
                        q = 1 - r
                        if SB[j, q]:
                            c = VB[i, j, q] + SWING / 2
                            if c < VB[i, j, r] - 1e-9:
                                VB[i, j, r], PB[i, j, r, 0], PB[i, j, r, 1] = c, LIFT_R if r else LAND_R, j


class Plan:
    """Policy for the stretch of the heading line around one place. `build` is a generator: advance it once per control step."""
    BACK, AHEAD = 0.35, 1.05

    def __init__(self, line, x, d, mass):
        self.line, self.d, self.mass = line, d, mass          # line: (x0, y0, yaw) of the heading line; x: along it;
                                                               # mass: (kg, centre of mass below the axle)
        back, ahead = (self.BACK, self.AHEAD) if d > 0 else (self.AHEAD, self.BACK)
        self.N = int((back + ahead) / H) + 1
        self.X0 = round((x - back) / H) * H
        self.x0 = self.X0 - 0.80
        self.n = int((back + ahead + 1.6) / DX) + 1
        self.ready = False

    def build(self, height, cols=60, slices=1):
        N, n = self.N, self.n
        x0, y0, yaw = self.line
        c, s = math.cos(yaw), math.sin(yaw)
        raw = np.zeros((len(LINES), n))
        xs = self.x0 + DX * np.arange(n)
        for a in range(0, n, cols):
            X, Y = xs[None, a:a + cols], LINES[:, None]
            raw[:, a:a + cols] = height(x0 + c * X - s * Y, y0 + s * X + c * Y)
            yield
        for a in range(len(raw)):
            calm(raw[a:a + 1], int(0.03 / DX), 0.012)
            yield
        self.set_terrain(raw)
        yield
        Z = lambda *sh: np.zeros(sh)  # noqa: E731
        self.CA, self.FA, self.XA = Z(N, KN, 2, 2), Z(N, KN), Z(N, KN)
        self.LB = np.full((N, PN), -1, np.int64)
        self.CB, self.XB, self.zi, self.ai, self.slope = Z(N, PN, 2), Z(N, PN), Z(N), Z(N, 2), Z(N)
        for i in range(0, N, slices):
            plan_slices(i, min(i + slices, N), self.x0, DX, self.hw, self.zw, self.zf, self.zr, self.rf, self.rr, self.X0, self.mass[0], self.mass[1], self.d,
                        self.CA, self.FA, self.XA, self.CB, self.XB, self.LB, self.zi, self.ai, self.slope)
            yield
        self.VA, self.VB = Z(N, KN, 2), Z(N, PN, 2)
        self.PA, self.PB = np.zeros((N, KN, 2, 2), np.int16), np.zeros((N, PN, 2, 2), np.int16)
        i, end = (N - 1, 0) if self.d > 0 else (0, N - 1)
        solve(N, self.d, end, i, self.zf, self.x0, DX, self.X0, self.CA, self.FA, self.XA, self.CB, self.XB, self.LB, self.zi, self.ai, self.slope,
              self.VA, self.VB, self.PA, self.PB)
        self.ready = True

    def set_terrain(self, raw):
        self.raw, n = raw, self.n
        self.zw, off = np.full(n, -1e9), np.zeros(n)
        for h, r in zip(raw[:NW], RADII):
            dilate(h, r, DX, off, self.zw)
        # what the tyres stand on, as one profile for the crown radius
        self.hw = raw[:4].max(0)
        self.rf, self.rr = raw[NW:NW + 2].max(0), raw[NW + 2:].max(0)
        self.zf, self.zr = np.full(n, -1e9), np.full(n, -1e9)
        dilate(self.rf, TR, DX, off, self.zf)
        dilate(self.rr, TR, DX, off, self.zr)
