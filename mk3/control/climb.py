"""
Terrain-aware posture: where the arms' tips go, how high the body rides and how it pitches, from the height map.

Climbing principle - lift, then roll. A wheel can only roll over an edge whose contact angle lies inside its friction
cone (~42 deg at mu 0.9: an edge of 75 mm for a 295 mm wheel). Instead of asking the wheels for more, the arms raise
the axle ahead of time along the path a wheel centre has to take over the terrain (the terrain dilated by the wheel),
a little in front of where the wheel is now, so the wheels only ever meet slopes they can grip. The arms are strong
enough to carry the whole robot (120 N m peak at 0.3 - 0.4 m), the wheels keep it pressed against the edge.
"""
import math

import numpy as np

import wbc as W


class Footing:
    CLEAR = 0.045                         # tip clearance over an edge while swinging (m)
    LOOK = 0.10                           # start lifting a tip this far before an edge
    AHEAD = 0.075                         # the body rides the wheel-centre path this far ahead of the wheel (m)
    U = np.linspace(-0.29, 0.29, 59)
    CAP = np.sqrt(W.R ** 2 - U ** 2)

    def __init__(self, height):
        """height(xs, ys) -> ground heights (world), vectorised."""
        self.h = height
        self.reset()

    def reset(self):
        self.swing = [False, False]
        self.pitch_ref = 0.0
        self.z_ref = None
        self.alpha = 0.0
        self.active = False
        self.t_swing = [0.0, 0.0]

    # ---------------------------------------------------------------- terrain queries in the heading frame
    def heights(self, s, xs, y):
        cy, sy = math.cos(s["yaw"]), math.sin(s["yaw"])
        xs = np.asarray(xs, float)
        return self.h(s["pos"][0] + cy * xs - sy * y, s["pos"][1] + sy * xs + cy * y)

    def axle_path(self, s, x):
        """Height the axle needs at heading-frame position x for the tyres to just touch (dilation by the wheel)."""
        xs = x + self.U
        h = np.maximum(self.heights(s, xs, 0.12), self.heights(s, xs, -0.12))
        return float((h + self.CAP).max())

    def tip_world(self, s, front, q=None, z=None, th=None):
        q = (s["qF"] if front else s["qR"]) if q is None else q
        x, zb = W.tip_xz(q, front)
        th = s["pitch"] if th is None else th
        c, sn = math.cos(th), math.sin(th)
        return c * x + sn * zb, (s["pos"][2] if z is None else z) - sn * x + c * zb

    # ---------------------------------------------------------------- main update
    def update(self, s, v_ref, dt):
        dirn = 1.0 if v_ref >= 0 else -1.0
        lift, under_ = [None, None], []
        for k, front in enumerate((True, False)):
            y = 0.046 if front else -0.046
            xt, zt = self.tip_world(s, front)
            under = float(self.heights(s, xt + np.linspace(-W.TR, W.TR, 7) * 0.5, y).max())
            ahead = float(self.heights(s, xt + dirn * np.linspace(0, W.TR + self.LOOK, 9), y).max())
            bottom = zt - W.TR
            if self.swing[k]:
                self.t_swing[k] += dt
                if (ahead - under < 0.012 and bottom > under - 0.005):
                    self.swing[k] = False
            elif ahead - min(bottom, under + 0.03) > 0.022:
                self.swing[k], self.t_swing[k] = True, 0.0
            if self.swing[k]:
                lift[k] = self._q_for_world_z(s, ahead + W.TR + self.CLEAR, front)
            under_.append((xt, under))
        (xf, hf), (xr, hr) = under_
        zg = self.axle_path(s, 0.0)
        # terrain ahead of the wheel that it cannot simply roll over -> ride on the arms
        need = self.axle_path(s, dirn * self.AHEAD) - zg
        rise = max(self.axle_path(s, dirn * 0.03) - zg, need)
        steep = rise > 0.020
        if steep and not self.swing[0 if dirn > 0 else 1]:
            self.active = True
        elif self.active and rise < 0.004:
            self.active = False
        slope = math.atan2(hf - hr, max(xf - xr, 0.3))
        tgt = -W.clamp(0.85 * slope, -0.55, 0.55)            # nose up = negative pitch
        rate = 1.6 if self.active else 0.9
        self.pitch_ref += W.clamp(tgt - self.pitch_ref, -rate * dt, rate * dt)
        out = dict(lift=tuple(lift), th_ref=self.pitch_ref, alpha=self.contact_angle(s, dirn))
        if self.active:
            z_t = max(self.axle_path(s, dirn * self.AHEAD), zg) + 0.004
            if self.z_ref is None:
                self.z_ref = s["pos"][2]
            self.z_ref += W.clamp(z_t - self.z_ref, -0.35 * dt, 0.35 * dt)
            q = [None, None]
            for k, front in enumerate((True, False)):
                if lift[k] is None:
                    q[k] = self._q_touch(s, front, self.z_ref, self.pitch_ref)
            out["ride"] = tuple(q)
        else:
            self.z_ref = None
        return out

    def contact_angle(self, s, dirn):
        """Direction of the ground tangent where the wheels touch: the foremost ground point touching the tyre."""
        xs = np.linspace(-0.295, 0.295, 119)
        h = np.maximum(self.heights(s, xs, 0.12), self.heights(s, xs, -0.12))
        dz = s["pos"][2] - h
        gap = np.hypot(xs, dz) - W.R
        gap[dz < 0] = 1.0
        touch = np.flatnonzero(gap < min(gap.min(), 0.0) + 0.012)
        i = int(touch[np.argmax(dirn * xs[touch])]) if len(touch) else int(np.argmin(gap))
        a = math.asin(W.clamp(xs[i] / W.R, -0.95, 0.95))
        tgt = a if abs(a) > 0.30 or h[i] > h[len(h) // 2] + 0.01 else 0.0
        self.alpha += W.clamp(tgt - self.alpha, -0.08, 0.08)
        return self.alpha

    # ---------------------------------------------------------------- arm geometry
    def _q_for_world_z(self, s, z_target, front):
        """Arm angle whose tip axle is at world height z_target now (bisection on the deployed branch)."""
        lo, hi = math.radians(40), W.QMAX
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            if self.tip_world(s, front, mid)[1] > z_target:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)

    def _q_touch(self, s, front, z, th, q0=None):
        """Arm angle at which the tip wheel first meets the ground when it is lowered from a raised pose (from q0, default
        well above the ground), for a wanted axle height and pitch."""
        y = 0.046 if front else -0.046
        u = np.linspace(-0.9, 0.9, 7) * W.TR
        cap = np.sqrt(W.TR ** 2 - u ** 2)
        lo0 = math.radians(95) if q0 is None else q0
        q = np.linspace(lo0, W.QMAX, 48)
        a = W.STOW - q
        sg = 1.0 if front else -1.0
        xb, zb = sg * (W.PX + W.L * np.cos(a)), W.L * np.sin(a)
        c, sn = math.cos(th), math.sin(th)
        xt, zt = c * xb + sn * zb, z - sn * xb + c * zb
        clr = (zt[:, None] - cap[None, :] - self.heights(s, (xt[:, None] + u[None, :]).ravel(), y).reshape(len(q), -1)).min(1)
        hit = np.flatnonzero(clr <= 0)
        if len(hit) == 0:
            return W.QMAX
        i = hit[0]
        if i == 0:
            return float(q[0])
        f = clr[i - 1] / max(clr[i - 1] - clr[i], 1e-9)
        return float(q[i - 1] + f * (q[i] - q[i - 1]))


class Climber(Footing):
    """Explicit climbing gait over one edge after another (kerbs, stairs). Per edge:

        PLACE   the wheels rest against the edge, held; first the front tip, then the rear tip swing to their next stand
        PULL    the front tip is planted beyond the edge (its clutch locks when the arm pulls); the axle is led on the
                circle of radius R around the edge, the wheels pressed against it; the body's pitch follows from the
                planted tip, the rear arm pushes from below
        ROLL    over the top: back to the ordinary force control

    The wheels keep a horizontal press on the edge all the way, which is what holds the robot upright sideways while
    the arms carry it."""
    PRESS = 0.016                          # how far ahead of the contact the axle is led (m): the press on the edge
    V_ARC = 0.24                           # speed along the arc (m/s)
    MAXUP = math.radians(40)

    def reset(self):
        super().reset()
        self.phase, self.t_ph = "ROLL", 0.0
        self.edge = None
        self.P = None
        self.a = 0.0
        self.q_goal = [None, None]
        self.stage = 0

    def find_edge(self, s, dirn=1.0):
        """Next edge the wheels cannot roll over: (distance of the edge, its top height), from the axle path."""
        x = dirn * np.linspace(0.02, 0.32, 61)
        cur = s["pos"][2] - W.R
        h = np.maximum(self.heights(s, x, 0.12), self.heights(s, x, -0.12))
        # an edge: height jump within 2 cm that the tyre meets above 0.28 R
        j = np.flatnonzero((h[4:] - h[:-4] > 0.035) & (h[4:] - cur > 0.055))
        if len(j) == 0:
            return None
        k = j[0] + 4
        while k > 0 and h[k - 1] > h[k] - 0.01:
            k -= 1
        return float(x[k]), float(h[k])

    def update(self, s, v_ref, dt):
        self.t_ph += dt
        e = self.find_edge(s) if v_ref > 0.02 else None
        X = self.odo(s)
        if self.phase == "ROLL":
            if e is not None and math.hypot(e[0], s["pos"][2] - e[1]) < W.R + 0.018 and e[0] > 0.12:
                self.phase, self.t_ph, self.stage = "PLACE", 0.0, 0
                self.edge = (X + e[0], e[1])
                self.active = False
                self.swing = [False, False]
            else:
                out = super().update(s, v_ref, dt)
                out.pop("ride", None)
                return out
        if self.phase == "PLACE":
            return self._place(s, X, dt)
        return self._pull(s, X, dt)

    def odo(self, s):
        return s["pos"][0] * math.cos(s["yaw"]) + s["pos"][1] * math.sin(s["yaw"])

    # ------------------------------------------------------------ PLACE
    def _place(self, s, X, dt):
        """Hold the wheels against the edge; swing the front tip, then the rear tip, to where they stand next."""
        th = s["pitch"]
        want = [self._q_touch(s, True, s["pos"][2], th), self._q_touch(s, False, s["pos"][2], th)]
        lift = [None, None]
        front, k = (self.stage == 0), 0 if self.stage == 0 else 1
        if self.stage < 2:
            q = s["qF"] if front else s["qR"]
            sub = getattr(self, "sub", 0)
            if self.t_ph < dt * 1.5:
                self.sub = sub = 0
                # already standing where it should? (a kerb: the front tip was put on top while approaching)
                xt, zt = self.tip_world(s, front)
                if front and self._under(s, True) > self.edge[1] - 0.02 and abs(q - want[0]) < 0.12:
                    self.sub = sub = 2
                if not front and abs(q - want[1]) < 0.12:
                    self.sub = sub = 2
            up = (self._q_for_world_z(s, self._max_ahead(s, front) + W.TR + 0.05, front))
            if sub == 0:
                lift[k] = up
                if abs(q - up) < 0.06 or self.t_ph > 0.6:
                    self.sub = 1
            elif sub == 1:
                want_k = want[k]
                lift[k] = min(q + 0.10, want_k + 0.02)
                if abs(q - want_k) < 0.03 or self.t_ph > 1.2:
                    self.sub = 2
            else:
                self.stage += 1
                self.t_ph = 0.0
        else:
            xt, zt = self.tip_world(s, True)
            self.P = [X + xt, zt]
            dx, dz = self.edge[0] - X, s["pos"][2] - self.edge[1]
            self.a = math.atan2(dx, dz)                    # angle of the axle around the edge (0 = on top)
            self.phase, self.t_ph = "PULL", 0.0
            return self._pull(s, X, dt)
        self.pitch_ref += W.clamp(th * 0.98 - self.pitch_ref, -1.5 * dt, 1.5 * dt)
        return dict(lift=tuple(lift), th_ref=self.pitch_ref, alpha=0.0, hold=True)

    def _under(self, s, front):
        xt, _ = self.tip_world(s, front)
        return float(self.heights(s, xt + np.linspace(-0.02, 0.02, 5), 0.046 if front else -0.046).max())

    def _max_ahead(self, s, front):
        xt, _ = self.tip_world(s, front)
        y = 0.046 if front else -0.046
        # what the tip may meet while it swings: ahead of it for the front tip, up to the wheels for the rear one
        r = np.linspace(-0.05, 0.16, 15) if front else np.linspace(-0.03, 0.16, 13)
        return float(self.heights(s, xt + r, y).max())

    # ------------------------------------------------------------ PULL
    def _pull(self, s, X, dt):
        self.a = max(self.a - self.V_ARC / W.R * dt, -0.05)
        # do not run away from the robot: the lead over the actual angle is bounded
        a_now = math.atan2(self.edge[0] - X, s["pos"][2] - self.edge[1])
        self.a = max(self.a, a_now - 0.22)
        rr = W.R - 0.003
        xt = self.edge[0] - rr * math.sin(self.a) + self.PRESS * math.sin(max(self.a, 0.0))
        zt = self.edge[1] + rr * math.cos(self.a) + 0.004
        rx, rz = xt - X, zt
        th = self._pitch_for_tip(self.P[0] - xt, self.P[1] - zt)
        if th is None or th < -self.MAXUP:
            th = -self.MAXUP                               # beyond that the tip rolls on (its clutch lets it)
        self.pitch_ref += W.clamp(th - self.pitch_ref, -2.5 * dt, 2.5 * dt)
        th = self.pitch_ref
        s2 = dict(s, pos=s["pos"] + np.array([rx * math.cos(s["yaw"]), rx * math.sin(s["yaw"]), 0.0]))
        # front arm angle from the planted tip, or from the ground when it has to roll on
        c, sn = math.cos(th), math.sin(th)
        pvx, pvz = xt + c * W.PX, zt - sn * W.PX
        d = math.hypot(self.P[0] - pvx, self.P[1] - pvz)
        if abs(d - W.L) < 0.02:
            ang = math.atan2(self.P[1] - pvz, self.P[0] - pvx) + th
            qF = W.clamp(W.STOW - ang, 0.5, W.QMAX)
        else:
            qF = self._q_touch(s2, True, zt, th, q0=max(s["qF"] - 0.12, 1.0))
            tx, tz = self.tip_world(s, True)
            self.P = [X + tx, tz]
        qR = self._q_touch(s2, False, zt, th, q0=max(s["qR"] - 0.12, 1.0))
        if self.a <= 0.12 and a_now < 0.20 or X > self.edge[0] - 0.02:
            self.phase, self.t_ph, self.alpha = "ROLL", 0.0, 0.0
        # the next edge comes into contact first (stairs: the notch between two treads)
        e = self.find_edge(s)
        if e is not None and X + e[0] > self.edge[0] + 0.10 and math.hypot(e[0], s["pos"][2] - e[1]) < W.R + 0.012:
            self.phase, self.t_ph, self.stage = "PLACE", 0.0, 0
            self.edge = (X + e[0], e[1])
        return dict(lift=(None, None), th_ref=th, alpha=max(a_now, 0.0), ride=(qF, qR))

    def _pitch_for_tip(self, px, pz):
        """Pitch (nose up = negative) that keeps the front pivot at arm's length from a planted tip at (px, pz)
        relative to the axle: |P - PX (cos a, sin a)| = L."""
        d = math.hypot(px, pz)
        c = (d * d + W.PX ** 2 - W.L ** 2) / (2 * d * W.PX)
        if abs(c) > 1:
            return None
        return W.clamp(-(math.atan2(pz, px) + math.acos(c)), -0.95, 0.35)
