"""
Whole-body controller of GYRA Mk3 (500 Hz).

Every step it solves one small force problem in the heading plane: which contact forces at the wheels and at the two
arm tips, each inside its friction cone, give the wanted acceleration along the ground, carry the weight and hold the
body's pitch? The cones are written as non-negative combinations of their edges, so the whole problem is a 9 x 6
non-negative least squares. Flat driving, full braking, slopes, kerbs and stairs are all the same problem with a
different ground normal under the wheels; nothing is switched. Actuator torques follow from the forces by the
Jacobian transpose.

Mk2 could only balance drive torque with a hanging mass (torque capped at m g L, first response the wrong way). Here
the reaction goes into the ground through the tips.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import spec as S  # noqa: E402

MM = 1e-3
R, PX, L, TR, HW = S.R * MM, S.PIVOT_X * MM, S.ARM_L * MM, S.TIP_R * MM, S.WHEEL_Y * MM
STOW, QMAX = math.radians(S.STOW_DEG), math.radians(S.STOW_DEG - S.MIN_DEG)
G = 9.81


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def nnls(A, b, it=30):
    """Lawson-Hanson active set for min |A x - b|, x >= 0 (tiny dense problems)."""
    n = A.shape[1]
    AtA, Atb = A.T @ A, A.T @ b
    x, P = np.zeros(n), np.zeros(n, bool)
    w = Atb.copy()
    for _ in range(it):
        if P.all():
            break
        w_ = np.where(P, -1.0, w)
        j = int(np.argmax(w_))
        if w_[j] <= 1e-9:
            break
        P[j] = True
        while True:
            idx = np.flatnonzero(P)
            z = np.zeros(n)
            z[idx] = np.linalg.solve(AtA[np.ix_(idx, idx)], Atb[idx])
            if z[idx].min() > 0:
                x = z
                break
            neg = idx[z[idx] <= 0]
            al = np.min(x[neg] / np.maximum(x[neg] - z[neg], 1e-12))
            x = x + al * (z - x)
            P &= x > 1e-10
            x[~P] = 0.0
            if not P.any():
                break
        w = Atb - AtA @ x
    return x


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


class Params:
    kp_th, kd_th = 90.0, 14.0             # pitch acceleration per rad, rad/s
    kv, ki = 9.0, 14.0                    # acceleration per m/s of speed error, per m of position error
    kw, kiw = 26.0, 60.0                  # yaw torque per rad/s, per rad (wheel pair)
    n0 = 14.0                             # preload of a standing tip (N)
    mu_w, mu_t = 0.75, 0.60               # friction the controller counts on
    mu_yaw = 0.60
    w_t, w_n, w_th = 1.0, 0.35, 2.2       # weights: along the ground, normal, pitch
    r_wheel, r_tip, r_push = 0.010, 0.045, 0.10   # regularisation of wheel, tip and tip-push forces
    d_arm = 3.0
    k_ride, d_ride = 900.0, 22.0          # arm stiffness while the body rides on the arms
    v_ride = 30.0                         # wheel torque limit (each) while riding
    k_ride_v, push_ride, v_slip = 40.0, 0.15, 0.25


class WBC:
    def __init__(self, mass=26.1, a_max=5.0, body_mass=17.3, body_com=(0.0, -0.026), I_body=0.40, params=None):
        self.M, self.a_max = mass, a_max
        self.mb, self.cb, self.Ib = body_mass, body_com, I_body
        self.p = params or Params()
        self.reset()

    def reset(self):
        self.vr = self.wr = self.ar = 0.0
        self.ex = self.eyaw = 0.0
        self.f = np.zeros(6)
        self.slip = 0.0
        self.q_hover = STOW - math.asin((-R + TR + 0.018) / L)     # front tip 18 mm above level ground

    def shape(self, v_cmd, w_cmd, dt, a_max=None, jerk=60.0, alpha=14.0):
        """Acceleration- and jerk-limited speed reference that lands on the command without overshoot."""
        am = a_max or self.a_max
        e = v_cmd - self.vr
        a_des = clamp(math.copysign(math.sqrt(2 * jerk * abs(e)) * 0.9, e), -am, am)
        self.ar += clamp(a_des - self.ar, -jerk * dt, jerk * dt)
        nv = self.vr + self.ar * dt
        if (v_cmd - self.vr) * (v_cmd - nv) <= 0 and abs(e) < 0.06:
            nv, self.ar = v_cmd, 0.0
        self.vr = nv
        self.wr += clamp(w_cmd - self.wr, -alpha * dt, alpha * dt)

    def step(self, s, v_cmd, w_cmd, dt, alpha=0.0, th_ref=0.0, lift=(None, None), n0=None, tip_alpha=(0.0, 0.0), g_x=0.0, ride=None, hold=False):
        """alpha: angle of the ground tangent at the wheels' contact (rad, + = uphill ahead; ~64 deg when the wheel meets
        a 170 mm edge). lift: arm angles for swinging arms (None = standing on the ground). g_x: gravity along the
        level frame's x (slopes in the test rig). Returns (wheelL, wheelR, armF, armR) torques."""
        p = self.p
        self.shape(0.0 if hold else v_cmd, w_cmd, dt)
        ca, sa = math.cos(alpha), math.sin(alpha)
        # speed along the contact tangent from the wheels
        wl, wr = s["wl"] + s["pitch_rate"], s["wr"] + s["pitch_rate"]
        v = 0.5 * (wl + wr) * R
        yaw = s["w"]
        e = self.vr - v
        self.ex = clamp(self.ex + e * dt, -0.12, 0.12)
        at = self.ar + p.kv * e + p.ki * self.ex
        at = clamp(at, -9.0, 9.0)
        th, thd = s["pitch"], s["pitch_rate"]
        thdd = clamp(p.kp_th * (th_ref - th) - p.kd_th * thd, -40, 40)
        c, sn = math.cos(th), math.sin(th)
        cbx, cbz = c * self.cb[0] + sn * self.cb[1], -sn * self.cb[0] + c * self.cb[1]
        tips = []
        for q, fr in ((s["qF"], True), (s["qR"], False)):
            x, z = tip_xz(q, fr)
            jx, jz = tip_jac(q, fr)
            tips.append(((c * x + sn * z, -sn * x + c * z), (c * jx + sn * jz, -sn * jx + c * jz)))
        # generators: wheel cone edges, then for each tip its normal and its forward-push edge
        t, n = np.array([ca, sa]), np.array([-sa, ca])
        gw1, gw2 = n + p.mu_w * t, n - p.mu_w * t
        cols, mom, tq = [gw1, gw2], [-R * p.mu_w, R * p.mu_w], None
        for k in range(2):
            (x, z), _ = tips[k]
            b = tip_alpha[k]
            nt, tt = np.array([-math.sin(b), math.cos(b)]), np.array([math.cos(b), math.sin(b)])
            zc = z - TR * math.cos(b)
            xc = x + TR * math.sin(b)
            for gf in (nt, nt + p.mu_t * tt):
                cols.append(gf)
                mom.append(zc * gf[0] - xc * gf[1])
        F = np.array(cols).T                                 # 2 x 6
        MT = self.M * 1.0
        ax, az = at * ca, at * sa
        want = np.array([MT * (ax - g_x), MT * (az + G)])
        # body pitch about the axle: I thdd = -T_wheel + sum tip moments + gravity and inertia of the body's offset
        m_off = cbx * self.mb * (G + az) - cbz * self.mb * (ax - g_x)
        m_want = self.Ib * thdd - m_off
        n0 = p.n0 if n0 is None else n0
        # the front tip has grip (it pulls the robot up edges); while turning it hovers unless it has to carry
        if lift[0] is None and ride is None and abs(self.wr) > 0.08 and m_want > -4.0:
            lift = (s["qF"] + clamp(self.q_hover - s["qF"], -0.3, 0.3), lift[1])
        up = [lift[0] is None, lift[1] is None]
        A = np.zeros((9, 6))
        b_ = np.zeros(9)
        A[0], b_[0] = p.w_t * (t @ F), p.w_t * (t @ want)
        A[1], b_[1] = p.w_n * (n @ F), p.w_n * (n @ want)
        A[2], b_[2] = p.w_th * np.array(mom), p.w_th * m_want
        reg = [p.r_wheel, p.r_wheel, p.r_tip, p.r_push, p.r_tip, p.r_push]
        for i in range(6):
            A[3 + i, i] = reg[i]
        for i in (5, 7):
            if up[(i - 5) // 2]:
                b_[i] = p.r_tip * n0
        # the tips roll forward (their clutches only lock backward), so neither can push along while the robot moves
        A[:3, 3] = A[:3, 5] = 0.0
        for k in range(2):
            if not up[k]:
                A[:3, 2 + 2 * k] = A[:3, 3 + 2 * k] = 0.0
                b_[5 + 2 * k] = 0.0
        f = nnls(A, b_)
        self.f = f
        Tw = R * p.mu_w * (f[0] - f[1])
        # yaw: differential torque
        ew = self.wr - yaw
        self.eyaw = clamp(self.eyaw + ew * dt, -0.35, 0.35)
        # the friction left over after holding / driving goes to turning: each wheel has mu N_w / 2 in total
        free = max(p.mu_yaw * (f[0] + f[1]) / 2 - abs(Tw) / (2 * R), 6.0)
        Td = clamp(p.kw * ew + p.kiw * self.eyaw, -2 * R * free, 2 * R * free)
        if ride is not None:                                  # the arms carry: the wheels follow at the commanded speed
            # (body speed, not wheel speed: a lightly loaded wheel that spins up says nothing about progress; the
            # wheels may run at most v_slip faster than the ground)
            vb = s["v"] * ca + s["vz"] * sa
            Tw = 2 * p.k_ride_v * (self.vr - vb) + p.push_ride * self.M * G * R * (1.0 if self.vr >= 0 else -1.0)
            over = v - vb - math.copysign(p.v_slip, self.vr)
            if over * self.vr > 0:
                Tw -= 2 * 14.0 * over
            Tw = clamp(Tw, -2 * p.v_ride, 2 * p.v_ride)
            self.ex = 0.0
        tau = [Tw / 2 - Td / 2, Tw / 2 + Td / 2, 0.0, 0.0]
        for k, (q, qd) in enumerate(((s["qF"], s["dF"]), (s["qR"], s["dR"]))):
            a = STOW - q
            grav = -0.75 * G * 0.21 * math.cos(a - (th if k == 0 else -th))
            if up[k] and ride is not None and ride[k] is not None:
                # riding on the arms (climb.py): the tip is held where it touches for the wanted axle height and pitch;
                # the share of the weight the force problem gave it is the feedforward
                fv = f[2 + 2 * k] * cols[2 + 2 * k]
                jx, jz = tips[k][1]
                tt = -(jx * fv[0] + jz * fv[1]) + clamp(p.k_ride * (ride[k] - q), -110, 110) - p.d_ride * qd + grav
            elif up[k]:
                fv = f[2 + 2 * k] * cols[2 + 2 * k] + f[3 + 2 * k] * cols[3 + 2 * k]
                jx, jz = tips[k][1]
                tt = -(jx * fv[0] + jz * fv[1]) - p.d_arm * qd + grav
                if q > QMAX - 0.05:
                    tt -= 300 * (q - QMAX + 0.05)
            else:
                tt = clamp(110.0 * (lift[k] - q) - 7.0 * qd, -80, 80) + grav
            tau[2 + k] = clamp(tt, -120, 120)
        return np.array(tau)
