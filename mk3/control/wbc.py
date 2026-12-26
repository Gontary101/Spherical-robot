"""
Whole-body force control of GYRA Mk3 (500 Hz).

Every step it solves one small force problem in the heading plane: which contact forces at the wheels and at the two
arm tips, each inside its friction cone, give the wanted acceleration along the ground, carry the weight and hold the
body's pitch? The cones are written as non-negative combinations of their edges, so the whole problem is a 9 x 6
non-negative least squares. Flat driving, full braking, slopes, kerbs and stairs are all the same problem with a
different ground normal under each contact; nothing is switched. Actuator torques follow from the forces by the
Jacobian transpose.

Mk2 could only balance drive torque with a hanging mass (torque capped at m g L, first response the wrong way). Here
the reaction goes into the ground through the tips.

Drive builds the force problem's references for driving: friction-aware shaping of speed and turn rate, and a hold of
position and heading that does not trust the wheels alone.
"""
import hashlib
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(1, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sim"))
import spec as S  # noqa: E402

try:
    import numba

    def njit(cache=True):
        """Compiled code has the dimensions of spec.py built in: its cache is kept per version of spec.py."""
        def deco(f):
            old, numba.config.CACHE_DIR = numba.config.CACHE_DIR, CACHE
            try:
                return numba.njit(cache=cache)(f)
            finally:
                numba.config.CACHE_DIR = old
        return deco
    _dims = repr([(k, v) for k, v in sorted(vars(S).items()) if k.isupper()])
    CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "__pycache__", "spec_" + hashlib.md5(_dims.encode()).hexdigest()[:8])
except ImportError:                       # same results, slower
    def njit(cache=True):
        return lambda f: f

MM = 1e-3
R, PX, L, TR, HW = S.R * MM, S.PIVOT_X * MM, S.ARM_L * MM, S.TIP_R * MM, S.WHEEL_Y * MM
HO = S.CROWN_Y * MM                                   # the robot leans about the outer edge of its crowns
STOW, QMAX = math.radians(S.STOW_DEG), math.radians(S.STOW_DEG - S.MIN_DEG)
G = 9.81


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class Body:
    """Masses the controller counts on, from the same source as the simulator (CAD table when it exists)."""

    def __init__(self, mass=None, up=0.0):
        """mass (kg) and up (m, centre of mass of the whole robot higher than in the table) where they are known better."""
        import model
        T, ar = model.load_masses(), 0.030                         # ar: rotor inertia at the output
        both = lambda f, k: (f(T[k[0]]) + f(T[k[1]])) / 2          # (front and rear arm differ by a few grams)
        m, Iy, arm, tip = (lambda e: e["mass"]), (lambda e: e["I"][1][1]), ("armF", "armR"), ("tip", "tipR")
        mb, zb, Ib, mw, Iw = m(T["base"]), T["base"]["com"][2], Iy(T["base"]), m(T["wheelL"]), Iy(T["wheelL"])
        ma, lc, Ia, t = both(m, arm), both(lambda e: math.hypot(e["com"][0], e["com"][2]), arm), both(Iy, arm), both(m, tip)
        self.nominal = mb + 2 * mw + 2 * (ma + t)
        self.M = mass or self.nominal
        self.Iw = 2 * (Iw + ar)
        self.arm_g = ma * lc + t * L                               # first moment of an arm about its pivot (kg m)
        self.p1_folded = -(mb * zb + 2 * self.arm_g * math.sin(STOW))  # first moment below the axle with the arms folded (kg m)
        a0 = math.asin((R - TR) / L)                               # standing on level ground
        x, z = PX + lc * math.cos(a0), -lc * math.sin(a0)
        xt, zt = PX + L * math.cos(a0), -(R - TR)
        self.mb = mb + 2 * (ma + t) + (self.M - self.nominal)      # stationary part; a payload counts as body
        self.cz = (mb * zb + 2 * ma * z + 2 * t * zt + up * self.M) / self.mb
        self.zc = -self.cz * self.mb / self.M                     # centre of mass of the whole robot below the axle
        self.Ib = Ib + mb * zb ** 2 + 2 * (Ia + ma * (x * x + z * z) + t * (xt * xt + zt * zt))


@njit(cache=True)
def nnls(H, g, n, x, P):
    """Lawson-Hanson active set for min x'Hx/2 - g'x, x >= 0 (H = A'A + regularisation, positive definite)."""
    Lc, idx, z = np.zeros((n, n)), np.zeros(n, np.int64), np.zeros(n)
    x[:] = 0.0
    P[:] = False
    for _ in range(4 * n):
        j, best = -1, 1e-9
        for i in range(n):
            if not P[i]:
                w = g[i]
                for k in range(n):
                    w -= H[i, k] * x[k]
                if w > best:
                    j, best = i, w
        if j < 0:
            return
        P[j] = True
        while True:
            m = 0
            for i in range(n):
                if P[i]:
                    idx[m] = i
                    m += 1
            if m == 0:
                break
            for a in range(m):                               # Cholesky solve on the free set
                for b in range(a + 1):
                    v = H[idx[a], idx[b]]
                    for c in range(b):
                        v -= Lc[a, c] * Lc[b, c]
                    Lc[a, b] = math.sqrt(max(v, 1e-14)) if a == b else v / Lc[b, b]
            for a in range(m):
                v = g[idx[a]]
                for c in range(a):
                    v -= Lc[a, c] * z[c]
                z[a] = v / Lc[a, a]
            for a in range(m - 1, -1, -1):
                v = z[a]
                for c in range(a + 1, m):
                    v -= Lc[c, a] * z[c]
                z[a] = v / Lc[a, a]
            al = 1.0
            for a in range(m):
                if z[a] <= 0:
                    al = min(al, x[idx[a]] / max(x[idx[a]] - z[a], 1e-12))
            for a in range(m):
                x[idx[a]] += al * (z[a] - x[idx[a]])
            if al >= 1.0:
                break
            for a in range(m):
                if x[idx[a]] <= 1e-10:
                    x[idx[a]], P[idx[a]] = 0.0, False


@njit(cache=True)
def distribute(alpha, alpha2, mu_w, ft, fz, my, tips, w, reg, f0, Iw_R, at):
    """Contact forces for the wanted net force (ft along the ground tangent, fz normal to it, N) and pitch moment my on
    the body (N m, nose down positive) at the axle. alpha2: a second place where the tyres touch, or nan. tips: per arm x, z of the tip's centre from the axle, angle of the
    ground under it, friction it may use along its rolling direction (0: rolls), 1 if it stands. Returns f[8] = wheel cone
    edges (forward, backward), then per tip its normal force and its forward-push edge, then the second wheel contact."""
    ca, sa = math.cos(alpha), math.sin(alpha)
    A, b = np.zeros((3, 8)), np.zeros(3)
    F = np.zeros((2, 8))
    F[0, 0], F[1, 0], F[0, 1], F[1, 1] = -sa + mu_w * ca, ca + mu_w * sa, -sa - mu_w * ca, ca - mu_w * sa
    mom = np.zeros(8)
    mom[0], mom[1] = -R * mu_w, R * mu_w
    if not math.isnan(alpha2):
        c2, s2 = math.cos(alpha2), math.sin(alpha2)
        F[0, 6], F[1, 6], F[0, 7], F[1, 7] = -s2 + mu_w * c2, c2 + mu_w * s2, -s2 - mu_w * c2, c2 - mu_w * s2
        mom[6], mom[7] = -R * mu_w, R * mu_w
    for k in range(2):
        x, z, be, mu, on = tips[k]
        if on < 0.5:
            continue
        cb, sb = math.cos(be), math.sin(be)
        xc, zc = x + TR * sb, z - TR * cb
        for e in range(2):
            if e == 1 and mu <= 0:
                continue
            gx, gz = -sb + e * mu * cb, cb + e * mu * sb
            F[0, 2 + 2 * k + e], F[1, 2 + 2 * k + e] = gx, gz
            mom[2 + 2 * k + e] = zc * gx - xc * gz
    for i in range(8):
        A[0, i] = w[0] * (ca * F[0, i] + sa * F[1, i])
        A[1, i] = w[1] * (-sa * F[0, i] + ca * F[1, i])
        A[2, i] = w[2] * mom[i]
    b[0], b[1], b[2] = w[0] * ft, w[1] * fz, w[2] * (my + Iw_R * at)
    H, g = np.zeros((8, 8)), np.zeros(8)
    for i in range(8):
        for j in range(8):
            H[i, j] = A[0, i] * A[0, j] + A[1, i] * A[1, j] + A[2, i] * A[2, j]
        H[i, i] += reg[i] ** 2
        g[i] = A[0, i] * b[0] + A[1, i] * b[1] + A[2, i] * b[2] + reg[i] ** 2 * f0[i]
        if F[0, i] == 0.0 and F[1, i] == 0.0:
            g[i] = -1.0
    x, P = np.zeros(8), np.zeros(8, np.bool_)
    nnls(H, g, 8, x, P)
    return x, F


@njit(cache=True)
def climb_forces(alpha, alpha2, mu_w, tips, M, a0, bm, ka, Ib, planted, reg, f0, w_a, w_th):
    """Contact forces while climbing. Unlike in `distribute` the balance is exact and the accelerations give way, because here
    they are tied together: an excess of force away from the edge would lift the tyres off it, and a planted front tip leaves
    the body one freedom only, along the wheels' path with the pitch following. a0: wanted acceleration along the path; bm: moment
    the contacts have to give then, ka: its change per m/s^2, Ib: per rad/s^2 of pitch. Returns f[8], cone edges, change of a0."""
    ca, sa = math.cos(alpha), math.sin(alpha)
    F, mom = np.zeros((2, 8)), np.zeros(8)
    for m in range(2):
        al = alpha if m == 0 else alpha2
        if math.isnan(al):
            continue
        c, s = math.cos(al), math.sin(al)
        for e in range(2):
            i, mu = 6 * m + e, mu_w if e == 0 else -mu_w
            F[0, i], F[1, i], mom[i] = -s + mu * c, c + mu * s, -R * mu
    for k in range(2):
        x, z, be, mu, on = tips[k]
        if on < 0.5:
            continue
        cb, sb = math.cos(be), math.sin(be)
        xc, zc = x + TR * sb, z - TR * cb
        for e in range(2 if mu > 0 else 1):
            i = 2 + 2 * k + e
            F[0, i], F[1, i] = -sb + e * mu * cb, cb + e * mu * sb
            mom[i] = zc * F[0, i] - xc * F[1, i]
    A, b, n = np.zeros((3, 12)), np.zeros(3), 12
    wt = np.array([3.0, 3.0, 9.0])
    for i in range(8):
        A[0, i], A[1, i], A[2, i] = ca * F[0, i] + sa * F[1, i], -sa * F[0, i] + ca * F[1, i], mom[i]
    A[0, 8], A[0, 9], A[2, 8], A[2, 9], A[2, 10], A[2, 11] = -M, M, -ka, ka, -Ib, Ib
    b[0], b[1], b[2] = M * (a0 + G * sa), M * G * ca, bm
    H, g = np.zeros((n, n)), np.zeros(n)
    for i in range(n):
        for j in range(n):
            for r in range(3):
                H[i, j] += wt[r] ** 2 * A[r, i] * A[r, j]
        for r in range(3):
            g[i] += wt[r] ** 2 * A[r, i] * b[r]
        w = reg[i] if i < 8 else w_a * M if i < 10 else w_th * Ib
        H[i, i] += w * w
        if i < 8:
            g[i] += w * w * f0[i]
            if F[0, i] == 0.0 and F[1, i] == 0.0:
                g[i] = -1.0
        elif i > 9 and planted:
            g[i] = -1e9
    x, P = np.zeros(n), np.zeros(n, np.bool_)
    nnls(H, g, n, x, P)
    return x[:8], F, x[8] - x[9]


def tip_xz(q, front):
    """Tip-wheel centre in the body frame (x, z) for an arm angle."""
    a = STOW - q
    s = 1.0 if front else -1.0
    return s * (PX + L * math.cos(a)), L * math.sin(a)


def tip_jac(q, front):
    a = STOW - q
    s = 1.0 if front else -1.0
    return s * L * math.sin(a), -L * math.cos(a)          # d(x, z)/dq


def q_for_height(z_body):
    """Arm angle that puts the tip-wheel centre at body-frame height z (deployed side)."""
    return STOW - math.asin(clamp(z_body / L, -math.sin(math.radians(-S.MIN_DEG)), 0.95))


class Ref:
    """What the force problem is asked for in one step."""
    __slots__ = ("v", "a", "w", "aw", "alpha", "th", "thd", "lift", "tip_alpha", "pull", "ride", "n0", "yaw", "kv", "w_th", "dq", "hover", "alpha2", "climbing", "planted", "boost", "damp", "coast", "gap", "floor")

    def __init__(self, v=0.0, a=0.0, w=0.0, aw=0.0, alpha=0.0, th=0.0):
        self.v, self.a, self.w, self.aw, self.alpha, self.th, self.thd = v, a, w, aw, alpha, th, 0.0
        self.lift = [None, None]          # arm angle of a swinging arm; None: it stands on the ground
        self.dq = [0.0, 0.0]              # and its rate
        self.gap = [0.0, 0.0]             # climbing: how far a standing arm still has to turn until its tip touches, says the map (rad)
        self.floor = [-9.0, -9.0]         # driving: ground under each tip above the axle, says the map (m)
        self.tip_alpha = [0.0, 0.0]       # angle of the ground under each tip
        self.pull = 0.0                   # friction the front tip may use to pull (its clutch locks; only while it is planted)
        self.ride = [None, None]          # arm angle at which a standing arm would carry the planned posture
        self.alpha2 = math.nan            # second place where the tyres touch (the notch between two treads)
        self.climbing = False             # the arms carry: a spinning wheel says nothing about friction
        self.planted = False              # climbing: the front tip stays where it is and pulls
        self.boost = False                # climbing: use all the friction there may be
        self.coast = False                # going over sideways: the tips stand beside the crown that carries and would lever the robot over
        self.damp = 0.0                   # force with which both tips slow a crown that comes down (N each)
        self.hover = None                 # height (m) at which the front tip is held above the ground whenever it has nothing to carry
        self.n0, self.yaw, self.kv, self.w_th = None, None, None, 1.0


class Params:
    kp_th, kd_th, ki_th = 90.0, 14.0, 60.0         # pitch acceleration per rad, rad/s, rad s
    kv, ki = 9.0, 14.0                    # acceleration per m/s of speed error, per m of position error
    kw, kyaw = 26.0, 90.0                 # yaw torque per rad/s, per rad (wheel pair)
    n0 = 14.0                             # preload of a standing tip (N)
    scrape = 0.9
    mu_t = 0.60                           # friction of the tips the controller counts on
    w = np.array([1.0, 0.35, 2.2])        # weights: along the ground, normal, pitch
    reg = np.array([0.010, 0.010, 0.045, 0.10, 0.045, 0.10, 0.012, 0.012])    # regularisation of wheel, tip and tip-push forces
    press, reg_climb = 90.0, np.array([0.05, 0.05, 0.045, 0.10, 0.045, 0.10, 0.012, 0.012])
    d_arm, n_min = 3.0, 8.0               # arm damping, least force that looks for the ground (N)
    v_land, v_down, v_fall, d_land = 0.22, 0.28, 0.45, 20.0      # m/s a tip comes down with: landing, at most, from which on it cannot be standing; N m s/rad
    turn_landing = False                 # optional normal descent shaping in low-speed turns
    landing_slide = None                   # optional front skate slip target during normal driving (m/s)
    k_fall = 12.0                         # 1/s, coming down from higher than 12 mm it is that much faster
    v_swing = 5.0                         # rad/s of an arm in the air
    k_ride, d_ride, t_ride = 300.0, 8.0, 12.0    # arm stiffness about the planned posture while climbing, its torque limit
    v_slip = 0.20                         # how much faster or slower than the ground a wheel may turn


def steer_for_slide(torque, reach, speed, vy, yaw_rate):
    """Shape differential torque before the normal traction and slip limits.

    The front skate cannot roll along its axle. With the arm in support
    mode, aim for |vy + reach * yaw_rate| <= speed in a 40 ms first-order
    response. Include zero rate even when vy alone exceeds the target.
    This is a steering request, never a hard bound on actual skate speed.
    """
    lo = min(0., (-speed - vy) / reach)
    hi = max(0., (speed - vy) / reach)
    k = 0.45 / 0.04  # same equivalent steering inertia as the acceleration term
    return clamp(torque, k * (lo - yaw_rate), k * (hi - yaw_rate))


def turn_approach(fall, landing, slip):
    """Scale normal approach by the normal fraction of the landing velocity.

    The skate cannot roll along its axle. Reduce normal impact speed with
    increasing lateral slip, while retaining at least half the usual descent
    speed to recover the support. No change to traction or motor limits.
    """
    return fall * max(.5, landing / math.hypot(slip, landing))


class WBC:
    MU0 = 0.72                            # friction assumed until a slip says otherwise

    def __init__(self, mass=None, up=0.0, params=None):
        self.b = Body(mass, up)
        self.p = params or Params()
        self.reset()

    def reset(self):
        self.ex = self.ith = 0.0
        self.mu, self.quiet = self.MU0, 0.0
        self.f = np.zeros(8)
        self.slip, self.tw, self.load, self.shift = [0.0, 0.0], [0.0, 0.0], (130.0, 130.0), 0.0
        self.ft = 0.0
        self.t_slip, self.wi, self.dw, self.push = [0.0, 0.0], [None, None], [0.0, 0.0], [0.0, 0.0]
        self.held, self.t_air, self.air = [0.0, 0.0], [1.0, 1.0], [False, False]
        self.brake = False                                     # rolling away: both wheels brake with all they have, whatever the load share is thought to be
        self.roll_acc = 0.0                                    # rad/s^2, set by whoever knows it
        self.hovering = False
        self.vn = [0.0, 0.0]
        self.touch, self.t_touch, self.q_air = [True, True], [0.0, 0.0], [None, None]
        self.hit, self.fast, self.told = [False, False], [False, False], [0.0, 0.0]     # it bounced on its way down; it was moving; speed it was told (m/s)
        self.t_stuck, self.down = [0.0, 0.0], [0.0, 0.0]       # s an arm on its way down does not get there, the rate it is told (rad/s)

    def friction(self, s, vt, dt, frozen=False):
        """Load share of each wheel (side slope, turning) and the friction estimate. A slip counts only if the tyre also behaves like
        a slipping one: for a while the wheel runs ahead of the ground in the direction in which it pushes, and most of its torque
        reaches the ground (a wheel that hops over a dent does neither). Then friction is what the tyre carried per newton
        of its load. Without a slip the estimate rises quickly while a tyre works near it, slowly otherwise."""
        # (never more than it weighs: asked for more braking than there is friction the plan leans on the ground harder than the robot can)
        nw = clamp(self.f[0] + self.f[1] + self.f[6] + self.f[7], 20.0, 1e9 if frozen else 1.1 * self.b.M * G)
        # roll balance about the ground: what the lean, the turn and the roll acceleration (gyro) leave to each tyre
        h = R - self.b.zc
        left = 0.5 - h / (2 * HO) * (math.tan(clamp(s["roll"], -1, 1)) + s["v"] * s["w"] / G)
        left += self.b.M * (0.034 + h * h) * self.roll_acc / (2 * HO * nw)
        # on an edge that is not quite square to the robot one tyre carries and the other runs free: the slip tells which
        d = clamp((abs(self.slip[1]) - abs(self.slip[0])) / 0.3, -1.0, 1.0) if frozen else 0.0
        self.shift += min(dt / 0.06, 1.0) * (0.45 * d - self.shift)
        left += self.shift
        self.air = [left < 0.02 and not frozen, left > 0.98 and not frozen]
        lo = 0.3 if self.brake else 0.04
        left = clamp(left, lo, 1 - lo)
        self.load = (left * nw, (1 - left) * nw)
        slipping, busy, mu0, use = False, 0.0, self.mu, [0.0, 0.0]
        for i, (wi, y) in enumerate(((s["wl"], HW), (s["wr"], -HW))):
            vg = vt - s["w"] * y
            self.slip[i] = sl = R * (wi + s["pitch_rate"]) - vg
            if self.wi[i] is not None:
                self.dw[i] += min(dt / 0.012, 1.0) * ((wi - self.wi[i]) / dt - self.dw[i])
            self.wi[i] = wi
            self.push[i] += min(dt / 0.012, 1.0) * ((self.tw[i] - 0.5 * self.b.Iw * self.dw[i]) / R - self.push[i])     # force on the ground
            self.t_air[i] = 0.0 if self.air[i] else self.t_air[i] + dt
            self.held[i] += min(dt / 0.04, 1.0) * (self.push[i] - self.held[i])
            use[i] = abs(self.push[i]) / self.load[i]
            busy = max(busy, abs(self.tw[i]) / R / self.load[i])
            slips = abs(sl) > 0.15 + 0.13 * abs(vg) and sl * self.push[i] > 0 and use[i] > max(0.12, 0.35 * abs(self.tw[i]) / R / self.load[i])
            slips = slips and self.held[i] / self.push[i] > 0.6 and self.t_air[i] > 0.08       # it was pushing before (not landing from a hop)
            self.t_slip[i] = max(self.t_slip[i], 0.0) + dt if slips else 0.0
        for i in (0, 1):
            if self.t_slip[i] > (0.030 if abs(self.slip[i]) < 0.5 else 0.016):
                slipping = True
                self.mu += min(clamp(0.95 * max(use), 0.18, 1.0) - self.mu, 0.0) * min(20.0 * dt, 1.0)      # what the other tyre holds, this ground holds
        self.quiet = 0.0 if slipping else self.quiet + dt
        if self.quiet > 0.15 and busy > 0.8 * self.mu:         # carried near the estimate without slipping: there is more
            self.mu = min(0.95, self.mu + (1.5 if abs(vt) < 0.6 else 0.4) * dt)
        elif not slipping:
            self.mu += clamp(self.MU0 - self.mu, -0.5 * dt, 0.10 * dt)
        if frozen or self.brake:
            self.mu = max(mu0, 0.6)

    def step(self, s, r, dt):
        """s: state, r: Ref. Returns (wheelL, wheelR, armF, armR) torques."""
        p, b = self.p, self.b
        ca, sa = math.cos(r.alpha), math.sin(r.alpha)
        vt = s["v"] * ca + s["vz"] * sa
        self.friction(s, vt, dt, r.climbing)
        e = r.v - vt
        lim = 0.06 if r.climbing else 0.15
        self.ex = clamp(self.ex + e * dt, -lim, lim)
        at = clamp(r.a + (r.kv or p.kv) * e + p.ki * self.ex, -10.0, 10.0)
        if r.coast:                                           # so nothing that needs them: no braking, no pushing off
            at = clamp(at, -0.5, 0.5)
        th, thd = s["pitch"], s["pitch_rate"]
        eth = r.th - th
        self.ith = clamp(self.ith + eth * dt, -0.05, 0.05) if abs(eth) < 0.2 else self.ith
        thdd = clamp(p.kp_th * eth + p.kd_th * (r.thd - thd) + p.ki_th * self.ith, -40, 40)
        c, sn = math.cos(th), math.sin(th)
        cbx, cbz = sn * b.cz, c * b.cz
        M, ax, az = b.M, at * ca, at * sa
        # body pitch about the axle: I thdd = -T_wheel + sum of tip moments + gravity and inertia of the body's offset
        m_want = b.Ib * thdd - (cbx * b.mb * (G + az) - cbz * b.mb * ax)
        lift = list(r.lift)
        if r.hover is not None and lift[0] is None:
            need = m_want + R * M * (at + G * sa)                      # > 0: the rear tip and the wheels do it alone
            spin = 1.0 * min(abs(s["w"]), 6.0)                         # (turning fast it hangs askew rather than scraping)
            self.hovering = need > (-9.0 if self.hovering else -3.0) - spin
            if self.hovering:
                lift[0] = _q_above(s["qF"], th, r.alpha, r.hover, True)
        else:
            self.hovering = False
        if not r.climbing and not self.brake:                  # no push or brake that needs a tip which is not down yet: the body would go over
            # (the acceleration that balances the body without tips; a small lean is no reason to stop, it is hardly unstable: it hangs)
            lean = math.copysign(max(abs(eth) - 0.12, 0.0), eth)
            ka, a0 = b.mb * (cbz * ca - cbx * sa), at          # moment per m/s^2: the hanging body swings ahead when the robot brakes
            alone = (cbx * b.mb * G - b.Ib * clamp(p.kp_th * lean - p.kd_th * thd, -40, 40) - R * M * G * sa) / (R * M + ka)
            # (and the less, the further it already leans over the missing tip)
            if lift[0] is not None or not self.touch[0]:
                at = max(at, alone - 0.5 * clamp(1 + eth / 0.04, 0.0, 1.0))
            if lift[1] is not None or not self.touch[1]:
                at = min(at, alone + 0.5 * clamp(1 - eth / 0.04, 0.0, 1.0))
            m_want += ka * (at - a0)
        self.lifted = lift
        tips, J, stand = np.zeros((2, 5)), [], []
        for k, q in enumerate((s["qF"], s["qR"])):
            x, z = tip_xz(q, k == 0)
            jx, jz = tip_jac(q, k == 0)
            on = lift[k] is None and (self.touch[k] or not r.climbing)
            tips[k] = (c * x + sn * z, -sn * x + c * z, r.tip_alpha[k], r.pull if k == 0 else 0.0, on)
            J.append((c * jx + sn * jz, -sn * jx + c * jz))
            stand.append(lift[k] is None)
        n0 = p.n0 if r.n0 is None else r.n0
        # across a slope the front tip's side grip holds the heading, but tips also unload the uphill wheel
        room = 0.35 * min(self.load) if not r.coast else 3.0
        f0 = np.array([0.0, 0.0, min(n0 + (0.8 * abs(self.ft * math.sin(s["roll"])) if n0 > 4.0 else 0.0), max(room, 3.0)), 0.0, min(n0, max(room, 3.0)), 0.0, 0.0, 0.0])
        if r.damp > 0 and lift[0] is None and lift[1] is None and self.touch[0] and self.touch[1]:      # (one alone would pitch the body)
            f0[2] = f0[4] = r.damp
        w, reg = p.w * np.array([1.0, 1.0, r.w_th]), p.reg
        if r.climbing:                                        # the tyres stay pressed on their edge
            f0[0] = f0[1] = p.press / 2
            reg = p.reg_climb
        if r.climbing:
            ka = b.Iw / R - b.mb * (cbx * sa - cbz * ca)      # moment per m/s^2 along the path at constant pitch
            grav, K = -cbx * b.mb * G, 0.0
            if r.planted:
                K = -_turn(tips[0], th, r.alpha)
            mu = self.mu
            if r.boost:
                mu, tips[0, 3] = self.mu + 0.13, 1.25 * tips[0, 3]
            f, F, da = climb_forces(r.alpha, r.alpha2, mu, tips, M, at, b.Ib * (K * at if r.planted else thdd) + grav + ka * at,
                                    ka + b.Ib * K, b.Ib, r.planted, reg, f0, 0.15, 1.2)
            at += da
        else:
            f, F = distribute(r.alpha, r.alpha2, self.mu, M * (at + G * sa), M * G * ca, m_want, tips, w, reg, f0, b.Iw / R, at)
        self.f = f
        self.ft = (mu if r.climbing else self.mu) * (f[0] - f[1] + f[6] - f[7])
        Tw = R * self.ft + b.Iw / R * at
        ey = 0.0 if r.yaw is None else math.atan2(math.sin(r.yaw - s["yaw"]), math.cos(r.yaw - s["yaw"]))
        Td = p.kw * (r.w - s["w"]) + p.kyaw * clamp(ey, -0.35, 0.35) + 0.45 * r.aw
        # each tyre gives what its load allows; where one of them cannot, the other one serves the drive and the turn as a compromise
        # (standing or braking the drive counts more: it holds the robot on a slope)
        cap = [max(0.95 * self.mu * n * R, 1.0) for n in self.load]
        if not r.climbing and lift[0] is None:                 # the front tip's wheels scrape sideways in a turn: help with what the
            x = p.scrape * self.mu * f[2] * tips[0, 0] * R / HW                     # drive leaves (or the robot slides down the slope)
            Td += clamp(r.w / 0.05, -1.0, 1.0) * clamp(1.8 * min(cap) - abs(Tw) - abs(Td), 0.0, x)
        if (p.landing_slide is not None and r.hover is not None and lift[0] is None
                and not r.climbing and not self.brake and tips[0, 0] > 0.1):
            Td = steer_for_slide(Td, tips[0, 0], p.landing_slide, s["vy"], s["w"])
        wy = 0.1 if r.climbing else 1.0 if abs(vt) > 0.4 and Tw * vt > 0 else 0.35
        tau = [Tw / 2 - Td / 2, Tw / 2 + Td / 2, 0.0, 0.0]
        i = 0 if abs(tau[0]) - cap[0] > abs(tau[1]) - cap[1] else 1
        if abs(tau[i]) > cap[i]:
            j, sg = 1 - i, 1.0 if i == 0 else -1.0
            tau[i] = clamp(tau[i], -cap[i], cap[i])
            tau[j] = clamp((Tw - tau[i] + wy * (sg * Td + tau[i])) / (1 + wy), -cap[j], cap[j])
        self.tw = tau[:2]
        lim = p.v_slip + 0.15 * abs(vt)
        for i in (0, 1):                                      # traction control: a wheel that runs away from the ground is caught
            over = self.slip[i]
            if self.air[i] and not self.air[1 - i]:           # in the air: turn with the ground, ready to land
                tau[i] = clamp(-3.0 * over, -8.0, 8.0)
            elif abs(over) > lim:
                tau[i] -= 30.0 * (over - math.copysign(lim, over))
        T = tau[0] + tau[1]
        if abs(T - Tw) > 1.0 and not r.climbing:              # the arms carry the reaction of what the wheels really do
            f, F = distribute(r.alpha, r.alpha2, max(self.mu, 0.5), (T - b.Iw / R * at) / R, M * G * ca, m_want, tips, w * np.array([3.0, 1.0, 1.0]), reg, f0, b.Iw / R, at)
        for k, (q, qd) in enumerate(((s["qF"], s["dF"]), (s["qR"], s["dR"]))):
            a = STOW - q
            grav = -G * b.arm_g * math.cos(a - (th if k == 0 else -th))
            # does it touch? (how fast the tip goes into the ground: s and the arm tell)
            jx, jz = J[k]
            sa_, ca_ = math.sin(r.tip_alpha[k]), math.cos(r.tip_alpha[k])
            jn = ca_ * jz - sa_ * jx
            v0 = ca_ * (s["vz"] - thd * tips[k, 0]) - sa_ * (s["v"] + thd * tips[k, 1])
            vn = v0 + jn * qd
            self.vn[k] = vn
            # above the slope it knows, or above what the map shows there; after a bounce it goes on slowly
            high = 0.0 if r.climbing or self.hit[k] else min(tips[k, 1] + (R - TR) / ca - tips[k, 0] * sa / ca, tips[k, 1] - TR - r.floor[k] + 0.004)
            # (climbing, a tip also moves fast with the ground: there the map has to say so too)
            falls = vn < -p.v_fall - 0.15 * abs(vt) if not r.climbing else vn < -0.6 * p.v_land and r.gap[k] > 0.05
            self.t_touch[k] = self.t_touch[k] + dt if (falls if self.touch[k] else vn > -0.4 * p.v_land) else 0.0
            # it also touches when the arm does not get down as fast as it is told to (that does not depend on the slope)
            self.t_stuck[k] = self.t_stuck[k] + dt if stand[k] and not (self.touch[k] or r.climbing) and self.down[k] - qd > 0.15 + 0.15 * abs(self.down[k]) else 0.0
            self.down[k] = 0.0
            if self.t_stuck[k] > 0.030:
                self.touch[k], self.t_touch[k] = True, 0.0
            if not stand[k]:
                self.touch[k], self.t_touch[k] = False, 0.0
            elif self.t_touch[k] > (0.003 if self.touch[k] else 0.012 + clamp(high - 0.010, 0.0, 0.04)):
                self.touch[k], self.t_touch[k] = not self.touch[k], 0.0
            self.hit[k] = stand[k] and not self.touch[k] and (self.hit[k] or self.told[k] > 0.3 and vn > -0.3 * self.told[k] and self.fast[k])
            self.fast[k] = stand[k] and not self.touch[k] and (self.fast[k] or vn < -0.2)       # (it was already on its way down)
            self.told[k] = 0.0
            if stand[k] and not self.touch[k]:                 # down to the ground at a walking pace, whatever it has to carry there
                self.q_air[k] = None
                if r.climbing:                                 # (faster while the map says it is still high)
                    fall = min(p.v_land + 3.0 * max(r.gap[k] * abs(jn) - 0.035, 0.0), 0.8)
                else:                                          # (or its own posture on the slope it knows)
                    fall = self.told[k] = 1.0 if self.brake else min(p.v_land + p.k_fall * max(high - 0.012, 0.0), 1.2)
                if (p.turn_landing and k == 0 and not (self.brake or r.climbing)
                        and r.hover is not None and abs(vt) <= .30):
                    slip = s["vy"] + tips[0, 0] * s["w"]
                    fall = self.told[k] = turn_approach(fall, p.v_land, slip)
                want = (-fall - v0) / jn if abs(jn) > 0.08 else 0.0
                self.down[k] = clamp(want, -6.0, 6.0)
                tt = clamp(p.d_land * (self.down[k] - qd), -40, 40) + grav
            elif stand[k]:
                self.q_air[k] = None
                i = 2 + 2 * k
                n = max(f[i], p.n_min if r.climbing else min(p.n_min, n0 + 2.0))         # always enough to find the ground
                x_over = 1.0
                if lift[1 - k] is not None and not r.climbing and f[i] < p.n_min:        # (but it must not push the body over the other, lifted one)
                    x_over = clamp(1 - (-eth if k else eth) / 0.03, 0.0, 1.0)
                    n = max(f[i], n * x_over)
                fx, fz = n * F[0, i] + f[i + 1] * F[0, i + 1], n * F[1, i] + f[i + 1] * F[1, i + 1]
                tt = -(jx * fx + jz * fz) + grav
                if r.ride[k] is not None:
                    x = clamp((n - p.n_min) / 60.0, 0.0, 1.0)  # (a tip that carries little stays on the ground first of all)
                    rate = x * r.dq[k] - (1 - x) * v0 / jn if abs(jn) > 0.08 else r.dq[k]
                    tt += clamp(p.k_ride * (r.ride[k] - q), -x * p.t_ride, x * p.t_ride) - p.d_ride * (qd - rate)
                else:                                          # (the body's own motion takes the tip along: damp only what is left)
                    tt -= p.d_arm * (qd + clamp(v0 / jn, -3.0, 3.0) if abs(jn) > 0.08 else qd)
                fall = p.v_down + 0.15 * abs(vt)
                if vn < -fall and abs(jn) > 0.08:              # never faster down than this, even while the plan believes it stands
                    tt -= 2 * p.d_land * (qd - (-fall - v0) / jn)
                tt = grav + x_over * (tt - grav)
                if q > QMAX - 0.05:
                    tt -= 300 * (q - QMAX + 0.05)
            else:
                q0 = q if self.q_air[k] is None else self.q_air[k]
                self.q_air[k] = q0 + clamp(lift[k] - q0, -p.v_swing * dt, p.v_swing * dt)
                rate = r.dq[k] if r.climbing else (self.q_air[k] - q0) / dt
                lim = 20.0 if k == 0 and self.hovering else 90.0          # (hovering low it may touch something: it must not lean on it)
                tt = clamp(140.0 * (self.q_air[k] - q) + 9.0 * (rate - qd), -lim, lim) + grav
            tau[2 + k] = clamp(tt, -120, 120)
        return np.array(tau)


def _q_above(q, th, alpha, h, front):
    """Arm angle (from q, two Newton steps) that holds a tip h above the ground, however the body leans."""
    c, sn, t = math.cos(th), math.sin(th), math.tan(alpha)
    for _ in range(2):
        (x, z), (jx, jz) = tip_xz(q, front), tip_jac(q, front)
        e = -sn * x + c * z - (-R + TR) / math.cos(alpha) - h - t * (c * x + sn * z)
        J = -sn * jx + c * jz - t * (c * jx + sn * jz)
        q = clamp(q - clamp(e / min(J, -0.1), -0.3, 0.3), 2.0, QMAX)
    return q


def _turn(tip, th, alpha):
    """Nose-up pitch per metre of the wheels' path while the front tip stays where it is (rad/m)."""
    ux, uz = PX * math.cos(th) - tip[0], -PX * math.sin(th) - tip[1]
    un = -math.sin(-th) * ux + math.cos(th) * uz
    ut = math.cos(alpha) * ux + math.sin(alpha) * uz
    return clamp(-ut / (PX * un), -14.0, 14.0) if abs(un) > 0.02 else 0.0


def motor_limit(v, n=[None]):
    """Peak torque of a wheel actuator at a ground speed (N m), from the vendor's constants."""
    if n[0] is None:
        n[0] = np.array([S.torque_limit(x * 60 / (2 * math.pi * R)) for x in np.arange(0, 8, 0.05)])
    i = min(abs(v) / 0.05, len(n[0]) - 1.001)
    j = int(i)
    return float(n[0][j] + (i - j) * (n[0][j + 1] - n[0][j]))


V_TOP = max(v for v in np.arange(3.0, 7.0, 0.05) if motor_limit(v) > 9.0)     # leaves torque to hold the body up


class Drive:
    """Speed and heading references for driving on whatever slope the robot stands on."""
    JERK, ALPHA = 60.0, 14.0
    W_MAX = 2.0                           # rad/s: faster, the front tip's wheels scrape sideways with more than the arm stands (80 N)
    W_FAST = 1.5                          # the same from 0.8 m/s on: when it stops in the turn, the front tip comes down to brake while it still moves sideways
    J_LAT, SHARE = 7.0, 0.6               # m/s^3: sideways acceleration builds up over half a period of roll on the tread (2.5 Hz), or it overshoots
    A_TURN = 3.0                          # m/s^2: braking in a turn (harder, the front tip gets more than 90 N sideways)
    STEEP, ACROSS = math.radians(14), math.radians(11)
    LEASH = 0.06                          # m: standing, it goes back by no more than that, whatever has pushed it away
    CREEP, CREEP_TURN = 0.02, 1.0         # m/s, times the sine of the slope: tyres creep downhill and the wheels do not feel it (4 mm/s on 20 deg, 8 mm/s while
                                          # it turns on 8 deg). Only that much is believed of a localisation that says "you moved"; on level ground nothing

    def __init__(self, wbc):
        self.c = wbc
        self.lean = HO / (R - wbc.b.zc)                       # tangent of the lean at which it tips over a crown
        self.reset()

    def reset(self, s=None):
        self.v = s["v"] if s else 0.0
        self.a = self.w = 0.0
        self.yaw = s["yaw"] if s else None
        self.anchor, self.roll, self.off = None, 0.0, None
        self.slope = -s["pitch"] / 0.85 if s and min(s["qF"], s["qR"]) > 2.6 else 0.0

    def grip(self):
        """Friction-limited acceleration, with what the front tip takes off the wheels when it carries the brake moment."""
        mu = 0.85 * self.c.mu
        return mu * G / (1 + 0.6 * mu)

    def limits(self, turn=0.0):
        """Acceleration, turn rate, sideways acceleration allowed now. The last one is SHARE of what would lift the inner wheel from the lean
        the robot will have in 0.25 s; turn: direction (0: the worse one)."""
        x = math.tan(clamp(self.roll, -1.0, 1.0))             # > 0: leans to the right, where a left turn pushes it too
        x = abs(x) if turn == 0 else x * turn
        lat = self.SHARE * G * clamp(self.lean - max(x, 0.0), 0.05, 1.0)
        w = self.W_MAX - (self.W_MAX - self.W_FAST) * clamp((abs(self.v) - 0.4) / 0.4, 0.0, 1.0)
        return self.grip(), min(w, 9.0 * self.c.mu), min(lat, 0.7 * self.c.mu * G)

    def slope_from_tips(self, s, dt, ground=(True, True)):
        """Slope under the wheels from the robot's own legs: the tangents to the points where the tips touch. Where the two differ, a step
        lies between a tip and the wheels: then the flatter one is the ground they stand on."""
        c, sn = math.cos(s["pitch"]), math.sin(s["pitch"])
        P = []
        for q, fr in ((s["qF"], True), (s["qR"], False)):
            x, z = tip_xz(q, fr)
            P.append((c * x + sn * z, -sn * x + c * z))
        (xf, zf), (xr, zr) = P
        if ground[0] and ground[1]:
            f, b = self._tangent(xf, zf), -self._tangent(-xr, zr)
            low = 0.0 if f * b < 0 else min(f, b, key=abs)
            a = 0.5 * (f + b) + clamp((abs(f - b) - 0.05) / 0.05, 0.0, 1.0) * (low - 0.5 * (f + b))
        elif ground[0]:                                       # tangent from the wheel to the tip that stands
            a = self._tangent(xf, zf)
        elif ground[1]:
            a = -self._tangent(-xr, zr)
        else:
            return self.slope
        self.slope += clamp(clamp(a, -0.6, 0.6) - self.slope, -0.7 * dt, 0.7 * dt)
        return self.slope

    def slope_ahead(self, s):
        """Slope from the wheels to the front tip that stands."""
        x, z = tip_xz(s["qF"], True)
        c, sn = math.cos(s["pitch"]), math.sin(s["pitch"])
        return clamp(self._tangent(c * x + sn * z, -sn * x + c * z), -0.6, 0.6)

    @staticmethod
    def _tangent(x, z):
        d = math.hypot(x, z)
        return math.atan2(z, x) + math.asin(clamp((R - TR) / max(d, 0.1), -1, 1))

    def update(self, s, v_cmd, w_cmd, dt, hold=False, a_max=None):
        """References for WBC.step. hold: stand still here."""
        if hold:
            v_cmd = w_cmd = 0.0
        off = s["yaw"] - s["turned"]                          # place and heading are held on the ground, not in the map
        if self.off is not None and self.yaw is not None:
            self.yaw += math.remainder(off - self.off, 2 * math.pi)
        self.off = off
        a = min(dt / 0.05, 1.0)
        self.roll += a * (s["roll"] + 0.25 * s["roll_rate"] - self.roll)
        # on a steep slope no turn that brings the robot further across it (it would tip over sideways)
        if math.hypot(self.slope, self.roll) > self.STEEP and abs(self.roll) > self.ACROSS and w_cmd * self.slope * self.roll < 0:
            w_cmd = 0.0
        ag, w_max, lat = self.limits(math.copysign(1.0, w_cmd))
        v_cmd = clamp(v_cmd, -V_TOP, V_TOP)
        # tight turns only at speeds that keep all four contacts down, whichever is asked first
        w_lim = min(w_max, lat / max(abs(self.v), 0.05))
        w_cmd = clamp(w_cmd, -w_lim, w_lim)
        T = max(motor_limit(self.v) - 6.0, 2.0) * 0.85
        acc = 2 * T / R / (self.c.b.M + self.c.b.Iw / R ** 2)
        e = v_cmd - self.v
        used = abs(self.v * self.w)
        lim = math.sqrt(max((ag * 1.02) ** 2 - used ** 2, 0.6))
        am = min(lim, 5.0 if a_max is None else a_max)
        if e * self.v >= 0:
            am = min(am, acc)                                 # braking is helped by the back-EMF, accelerating is not
        elif max(abs(s["w"]), abs(self.w)) > 0.4:             # the front tip carries the brake moment, and its wheels do not roll sideways
            am = min(am, self.A_TURN)
        des = clamp(math.copysign(math.sqrt(2 * self.JERK * abs(e)) * 0.9, e), -am, am)
        self.a += clamp(des - self.a, -self.JERK * dt, self.JERK * dt)
        nv = self.v + self.a * dt
        if (v_cmd - self.v) * (v_cmd - nv) <= 0 and abs(e) < 0.06:
            nv, self.a = v_cmd, 0.0
        self.v = nv
        al = min(self.ALPHA, 20 * self.c.mu, self.J_LAT / max(abs(self.v), 0.1))
        dw = clamp(w_cmd - self.w, -al * dt, al * dt)
        self.w += dw
        if self.yaw is None:
            self.yaw = s["yaw"]
        self.yaw += self.w * dt
        ey = math.atan2(math.sin(self.yaw - s["yaw"]), math.cos(self.yaw - s["yaw"]))
        if abs(ey) > 0.25:                                    # do not wind up what friction does not give
            self.yaw = s["yaw"] + math.copysign(0.25, ey)
        r = Ref(self.v, self.a, self.w, dw / dt)
        r.yaw = self.yaw
        # hold: position error along the heading; while turning on the spot the other component comes round by itself
        if v_cmd == 0 and self.v == 0 and self.a == 0:
            if self.anchor is None and abs(s["v"]) < 0.05:
                self.anchor, self.map0 = s["ground"].copy(), None
            if self.anchor is not None:
                turn = w_cmd != 0 or self.w != 0
                if self.map0 is None or turn != self.map0[2]:                 # (what was not believed until now is forgotten)
                    self.map0, self.crept = (np.array(s["pos"][:2]), s["ground"].copy(), turn), np.zeros(2)
                c, sn = math.cos(off), math.sin(off)
                m = s["pos"][:2] - self.map0[0]
                e = np.array([c * m[0] + sn * m[1], c * m[1] - sn * m[0]]) - (s["ground"] - self.map0[1]) - self.crept
                e *= min(1.0, (self.CREEP_TURN if turn else self.CREEP) * math.sin(min(math.hypot(self.slope, self.roll), 1.0)) * dt / max(math.hypot(*e), 1e-9))
                self.crept += e
                d = self.anchor - e - s["ground"]
                d *= min(1.0, self.LEASH / max(math.hypot(*d), 1e-6))
                self.anchor = s["ground"] + d
                r.v += 3.0 * (d[0] * math.cos(s["turned"]) + d[1] * math.sin(s["turned"]))
        else:
            self.anchor = None
        return r
