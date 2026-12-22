"""
Terrain under and ahead of the robot: small edges are rolled over with the tips lifted (Footing); anything the wheels cannot
grip is climbed, up or down, by following the contact plan of gait.py (Climber).

Climber turns the plan's policy into references for the force control, step by step: where the axle goes next, how the body
pitches, which tip stands, which one swings and where it lands. It stops for a swing that needs the robot to stand, holds the
wheels where they are and moves on when the tip carries; before a stretch without static support it gathers just the speed that
carries it across. A new plan is prepared in the background all the time from the newest map, so nothing depends on how the last
edge went.
"""
import math

import numpy as np

import gait as P
import wbc as W
from wbc import clamp

ROLL = math.radians(27)                    # contact angle a tyre rolls over without help (an edge of 32 mm)


def _over(z, k):
    """z[i + k/2] - z[i - k/2], as long as z."""
    p = np.concatenate([np.full(k // 2, z[0]), z, np.full(k - k // 2, z[-1])])
    return p[k:k + len(z)] - p[:len(z)]


def _smooth(z):
    p = np.concatenate([np.full(3, z[0]), z, np.full(3, z[-1])])
    return np.convolve(p, np.full(7, 1 / 7), "valid")


def _rise(z):
    """Height change over 40 mm between the means of two samples on either side."""
    p = np.concatenate([[z[0]], z, [z[-1], z[-1]]])
    return 0.5 * (p[2:-1] + p[3:] - p[1:-2] - p[:-3])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Footing:
    """Driving over small edges: a tip is lifted before an edge its little wheel cannot roll over. Also looks out for the edges
    that need the climber."""
    AHEAD = 1.5
    XS = np.arange(-0.70, 1.55, 0.02)
    YS = np.array([W.HO, 0.078, -0.078, -W.HO, P.S.TIP_Y[0] * 1e-3, P.S.TIP_Y[1] * 1e-3, -P.S.TIP_Y[0] * 1e-3, -P.S.TIP_Y[1] * 1e-3])
    U = np.arange(-14, 15) * 0.02
    CAP = np.sqrt(W.R ** 2 - U ** 2)
    TIP, TRAIL = 0.012, 0.030              # step the tip ahead, the tip behind (its arm trails: it is pulled up) roll over by themselves (m)

    def __init__(self):
        self.reset()

    def reset(self):
        self.k, self.up = 0, [False, False]
        self.zt, self.dist, self.edge_yaw = [None, None], None, 0.0

    def look(self, s, height, d):
        """Sample the ground (every 5th step); d: direction of travel."""
        self.k += 1
        if self.k % 5 != 1 and self.zt[0] is not None:
            return
        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        X, Y = self.XS[None, :], self.YS[:, None]
        h = height(s["pos"][0] + c * X - sn * Y, s["pos"][1] + sn * X + c * Y)
        w = h[:4].max(0)
        n = len(w)
        pad = np.concatenate([np.full(14, w[0]), w, np.full(14, w[-1])])
        win = np.lib.stride_tricks.sliding_window_view(pad, 29) + self.CAP
        z = win.max(1)                                        # axle height along the line, and its steepest places ahead
        gap = np.abs(np.diff(z)) / 0.02                       # (over 40 mm as well: a noisy map is steep everywhere)
        steep = (gap > math.tan(ROLL)) & (np.abs(_over(z, 2))[:-1] / 0.04 > 0.8 * math.tan(ROLL))
        ahead = (self.XS[:-1] * d > -0.02) & (self.XS[:-1] * d < self.AHEAD - 0.3)
        i = np.flatnonzero(steep & ahead)
        # a steady slope is not an edge
        if len(i):
            i = i[[abs(z[min(j + 8, n - 1)] - z[max(j - 8, 0)] - (z[j + 1] - z[j]) * (min(j + 8, n - 1) - max(j - 8, 0))) > 0.02 for j in i]]
        self.dist = float(np.abs(self.XS[i]).min()) if len(i) else None
        if self.dist is not None:
            self.edge_yaw = self._square(h, d)
        for k, (rows, (qk, fr)) in enumerate(((h[4:6], ("qF", True)), (h[6:8], ("qR", False)))):
            x, zb = W.tip_xz(s[qk], fr)
            cp, sp = math.cos(s["pitch"]), math.sin(s["pitch"])
            xt = cp * x + sp * zb
            a, row = 0.06 + 0.22 * abs(s["v"]), rows.mean(0)
            near = np.abs(self.XS - xt - d * a / 2) < a / 2 + 0.03
            # a step up in the direction of travel, against the slope around it
            step = float((d * (_rise(row) - 0.111 * _over(_smooth(row), 18)))[near].max())
            self.up[k] = step > (self.TIP if fr == (d > 0) else self.TRAIL) * (0.6 if self.up[k] else 1.0)
            self.zt[k] = float(rows.max(0)[near].max()) + W.TR + 0.03
        if self.up[0] and self.up[1]:                          # the body needs one of them: the tip ahead goes first
            self.up[1 if d > 0 else 0] = False

    def _square(self, h, d):
        """Angle between the heading and the normal of the next edge, from where the outer lines meet it."""
        x = []
        for row in (h[0], h[3]):
            j = np.flatnonzero((np.abs(np.diff(row)) > 0.03) & (self.XS[:-1] * d > 0.10))
            if len(j) == 0:
                return 0.0
            x.append(self.XS[j[0 if d > 0 else -1]])
        a = math.atan2(x[1] - x[0], 2 * W.HO)                  # left line meets it first: turn left ... the normal lies there
        return a if abs(a) < 0.6 else 0.0

    def lifts(self, s, th):
        """Arm angles of the tips that have to be off the ground now. th: pitch the body should have."""
        out = [None, None]
        for k, fr in enumerate((True, False)):
            if self.up[k] and abs(s["pitch"] - th) < 0.10:     # (the body goes over: it needs both tips now)
                out[k] = self._q_for_world_z(s, self.zt[k], fr)
        return out

    @staticmethod
    def _q_for_world_z(s, z, front):
        lo, hi = math.radians(100), W.QMAX
        c, sn = math.cos(s["pitch"]), math.sin(s["pitch"])
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            x, zb = W.tip_xz(mid, front)
            if s["pos"][2] - sn * x + c * zb > z:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)


class Climber:
    V = 0.32                               # m/s along the wheels' path
    LIFT = 0.17                            # rad above the first touch while a tip is in the air (70 mm)
    T_MIN = 0.12
    KICK, SPIN = 0.12, 2.5                 # s before such a stretch, rad/s nose down
    RUN = 0.20                             # m before a stretch without support where the robot starts to speed up

    def __init__(self, mass):
        self.mass = mass
        self.reset()

    def reset(self):
        self.plan = self.next = self.work = None
        self.line, self.d = None, 1
        self.on = [True, True]                                 # tips standing
        self.t_sw, self.t_on = [0.0, 0.0], [1.0, 1.0]
        self.low = [False, False]                              # tips being put down
        self.q_ref = [None, None]
        self.ride, self.dride = [None, None], [0.0, 0.0]
        self.phi = 0.0
        self.v = 0.0
        self.x_hold = None
        self.dz = 0.0
        self.blocked = False
        self.why = ""
        self.gap = False
        self.t_lost = self.t_stuck = 0.0
        self.al = 0.0
        self.f_wheel = 1.0

    # ---------------------------------------------------------------- start, planning in the background
    def start(self, s, d, edge_yaw):
        self.reset()
        self.d = d
        self.line = (float(s["pos"][0]), float(s["pos"][1]), s["yaw"] + clamp(edge_yaw, -0.5, 0.5))
        self.phi = -s["pitch"]
        self.v = abs(s["v"])

    def along(self, s):
        dx, dy, c, sn = s["pos"][0] - self.line[0], s["pos"][1] - self.line[1], math.cos(self.line[2]), math.sin(self.line[2])
        return c * dx + sn * dy, -sn * dx + c * dy

    def _background(self, x, height):
        if self.work is None:
            self.next = P.Plan(self.line, x, self.d, self.mass)
            self.work = self.next.build(height)
        try:
            next(self.work)
        except StopIteration:
            self.work = None
            if self.next.d == self.d:
                self.plan = self.next

    # ---------------------------------------------------------------- one control step
    def update(self, s, v_cmd, dt, height):
        """References (wbc.Ref) for this step."""
        x, y = self.along(s)
        if v_cmd * self.d < -0.01 and not self.gap and self.on[0] and self.on[1]:
            self.d = -self.d
            self.plan = self.work = None
        self._background(x, height)
        pl = self.plan
        r = W.Ref()
        r.climbing = True
        r.yaw = self.line[2] - clamp(1.5 * y * self.d, -0.12, 0.12)
        if pl is None or not (pl.X0 + 0.02 < x < pl.X0 + (pl.N - 3) * P.H):
            return self._stand(s, r, x, dt, height)
        fi = (x - pl.X0) / P.H
        i = int(clamp(round(fi), 0, pl.N - 1))
        path = self._rollout(pl, i, s)
        return self._follow(s, r, pl, x, fi, path, v_cmd, dt)

    def _stand(self, s, r, x, dt, height):
        """No plan yet: stay."""
        self.x_hold = x if self.x_hold is None else self.x_hold
        r.v = clamp(2.0 * (self.x_hold - x), -0.1, 0.1)
        r.th = -self.phi
        r.lift = [None if self.on[k] else self.q_ref[k] for k in (0, 1)]
        self.v = 0.0
        return r

    def _state(self, pl, i, s):
        """The robot's posture as a state of the plan: (front tip stands, index, rear tip stands)."""
        r = 1 if self.on[1] else 0
        if self.on[0]:
            k0 = int(round((self.tip_x(s, True) - P.KA) / P.H))
            best = None
            for dk in (0, 1, -1, 2, -2, 3, -3, 5, -5):
                k = k0 + dk
                if 0 <= k < P.KN and pl.VA[i, k, r] < P.BAD:
                    best = k
                    break
            if best is not None:
                return True, best, r
        j = int(clamp(round((self.phi - P.PHI0) / P.DPHI), 0, P.PN - 1))
        for dj in (0, 1, -1, 2, -2, 3, -3, 4, -4):
            if 0 <= j + dj < P.PN and pl.VB[i, j + dj, r] < P.BAD:
                return False, j + dj, r
        return None

    def _rollout(self, pl, i, s, n=26):
        """What the policy does from here: list of (slice, front stands, index, rear stands, cost, action)."""
        st = self._state(pl, i, s)
        if st is None:
            return []
        f, a, r = st
        out = []
        for _ in range(n):
            act, arg = (pl.PA if f else pl.PB)[i, a, r]
            c = pl.CA[i, a, r].min() if f else pl.CB[i, a, r]
            out.append((i, f, a, r, c, int(act)))
            if act == P.END:
                break
            if act in (P.MOVE_A, P.MOVE_B):
                i, f, r, a = i + pl.d, act == P.MOVE_A, int(arg >= 100), arg % 100
            elif act == P.LIFT_F:
                f, a = False, arg
            elif act == P.LAND_F:
                f, a = True, arg
            elif act in (P.LIFT_R, P.LAND_R):
                r = 1 - r
            else:
                a = arg
        return out

    @staticmethod
    def phi_of(pl, n):
        return pl.FA[n[0], n[2]] if n[1] else P.PHI0 + n[2] * P.DPHI

    def tip_x(self, s, front):
        x, z = W.tip_xz(s["qF" if front else "qR"], front)
        return math.cos(s["pitch"]) * x + math.sin(s["pitch"]) * z

    def _touch(self, pl, x, z, phi, front, top=75.0):
        zz, raw = (pl.zf, pl.rf) if front else (pl.zr, pl.rr)
        return P.touch(zz, raw, pl.x0, P.DX, x, z, phi, front, math.radians(top), P.A_MIN, 40)

    def _follow(self, s, r, pl, x, fi, path, v_cmd, dt):
        d = self.d
        go = abs(v_cmd) > 0.01
        self.t_lost = 0.0 if path else self.t_lost + dt
        self.blocked, self.why = (True, "no posture") if self.t_lost > 1.0 else (False, "")
        if not path:                                          # a posture the plan has no answer for: stand on all fours
            path = [(int(clamp(round(fi), 0, pl.N - 1)), self.on[0], 0, int(self.on[1]), 0.0, P.END)]
            phi_t = self.phi
        else:
            phi_t = None
        z_here = P.at(pl.zw, pl.x0, P.DX, x)
        # ---- pitch: a little ahead on the policy's path
        if phi_t is None:
            for n, b in zip(path, path[1:] + path[-1:]):       # not beyond a change of contact still to come
                if abs(n[0] - path[0][0]) >= 2 or n[1] != b[1] and b[1] != self.on[0] or b[3] > n[3] and not self.on[1]:
                    break
            phi_t = self.phi_of(pl, n)
        lead = 0 if d > 0 else 1                               # the leading tip on its way up must not meet the next riser: wait for it
        free = 0.08 if self.on[lead] else self._free(pl, s, x, lead == 0)
        rising = free < 0.055 and self.t_sw[lead] < 0.6
        if rising and self.on[1 - lead]:
            phi_t = self.phi
        self.phi_goal = phi_t
        # ---- events: the first changes of contact and the first stretch without support on this path
        ev = [None, None]                                     # per arm: distance to the next change, slice, new state, on the spot, pitch reached
        gap, stop = None, None
        for a, b, c in zip(path, path[1:], path[2:] + path[-1:]):
            dist = max((a[0] - fi) * d * P.H, 0.0)
            for k, now, new in ((0, a[1], b[1]), (1, a[3], b[3])):
                if now != new and ev[k] is None:              # (one after the other, in the plan's order)
                    ok = abs(self.phi_of(pl, a) + s["pitch"]) < 0.12 or k == 1 and not new
                    ev[k] = (dist, b, bool(new), a[0] == b[0], ok and (ev[1 - k] is None or self.on[1 - k] == ev[1 - k][2]))
            if a[0] == b[0] and stop is None and (a[5] in (P.LIFT_F, P.LAND_F, P.LIFT_R, P.LAND_R) or b[0] == c[0] and b[5] in (P.TURN, P.ROLL)):
                stop = dist
            top = b[4] >= P.GAP and abs(pl.ai[b[0]][0 if d < 0 or math.isnan(pl.ai[b[0]][1]) else 1]) < 0.55   # (steeper: momentum is no help)
            if top and gap is None:
                gap = [b[0], b[0]]
            if top and gap is not None and abs(b[0] - gap[1]) <= 3:
                gap[1] = b[0]
        if self.t_lost > 0.2:
            ev = [None if on else (0.0, path[0], True, True, True) for on in self.on]
        self.gap = gap is not None and (gap[0] - fi) * d * P.H < 0.03
        # ---- swings
        c1, c2 = P.wheel_contacts(pl.hw, pl.x0, P.DX, x, z_here, 0.003)
        level, notch = min(abs(c1), 9.0 if math.isnan(c2) else abs(c2)) < 0.05, not math.isnan(c2)
        busy, short = False, False
        self.t_stuck = self.t_stuck + dt if go and self.v > 0.08 and abs(s["v"]) < 0.04 and self.on[0] else 0.0
        if self.t_stuck > 0.8 and level:                       # the front tip does not pull from where it is
            self.on[0], self.t_sw[0], self.t_stuck = False, 0.0, 0.0
        for k in (0, 1):                                       # a tip on the nose of a tread instead of behind it: once more
            if self.on[k] and self.t_on[k] > 0.1 and not self.gap:
                flat, xt = level and k == 0 and d > 0, x + self.tip_x(s, k == 0)
                if self.on[1 - k] and abs(self._place(s, pl, x, k == 0)) > 0.6 or flat and not P.level(pl.zf, pl.x0, P.DX, xt, 0.012):
                    self.on[k], self.t_sw[k] = False, 0.0
        for k, front in enumerate((True, False)):
            e, low = ev[k], False
            if self.low[k] or e is not None and e[0] < 0.012 and e[4] and self.on[k] != e[2] and (go or self.t_sw[k] > 0):
                if self.on[k]:                                 # lift off, both at once only where the plan has seen to it
                    if self.on[1 - k] and self.t_on[1 - k] > 0.08 or self.gap or not self.on[1 - k] and e[1][4] < P.GAP:
                        self.on[k], self.t_sw[k] = False, 0.0
                elif self.t_sw[k] > self.T_MIN and not self._level(s, pl, x, z_here, front):
                    busy = short = True                        # not far enough yet
                    self.low[k] = False
                elif self.t_sw[k] > self.T_MIN:                # touch down
                    done = self._land(s, pl, x, z_here, k, dt)
                    busy, low, self.low[k] = not done, True, not done
                    short = short or front == (d > 0)
                    if done:
                        self.on[k], self.t_sw[k], self.t_on[k] = True, 0.0, 0.0
                        continue
            self.t_on[k] += dt
            if not self.on[k]:
                self.t_sw[k] += dt
                if not low:
                    r.lift[k], r.dq[k] = self._hover(s, pl, x, z_here, phi_t, k, e, dt)
                else:
                    r.lift[k], r.dq[k] = self.q_ref[k], 0.0
                if self.t_sw[k] < 0.16:
                    busy = busy or (e is not None and e[3])
        # ---- speed along the wheels' path
        now = d * (s["v"] * math.cos(self.al) + s["vz"] * math.sin(self.al))
        v = min(self.V, abs(v_cmd)) if go else 0.0
        if stop is not None:
            v = min(v, math.sqrt(2 * 0.5 * max(stop - 0.004, 0.0)))
        for k in (0, 1):                                      # a swing takes time: arrive when it is over
            if not self.on[k] and ev[k] is not None and ev[k][2] and not ev[k][3]:
                v = min(v, max(ev[k][0], 0.0) / max(0.40 - self.t_sw[k], 0.05) + 0.02)
        near = [q for q in path if abs(q[0] - path[0][0]) <= 3]
        turn = abs(self.phi_of(pl, near[-1]) - self.phi) / max(abs(near[-1][0] - fi) * P.H, 0.01)
        run = gap is not None and (gap[0] - fi) * d * P.H < self.RUN and abs(self.al) < 0.75
        v = min(v, max((4.0 if run else 1.5) / max(turn, 0.1), 0.08))        # no faster than the body can pitch
        boost, kick = 0.0, False
        if gap is not None and go or self.gap:
            z0, z1 = pl.zi[int(clamp(gap[0] - d, 0, pl.N - 1))], pl.zi[int(clamp(gap[1] + d, 0, pl.N - 1))]
            rise = max(pl.zi[min(gap):max(gap) + 1].max() - z0, 0.0) if z1 > z0 else 0.0
            if rise > 0.05:
                self.blocked, self.why = True, "no support for %.0f mm" % (1e3 * rise)
            z_now = s["pos"][2] - self.dz
            need = 1.25 * 2 * W.G * 0.85 * max(rise - max(z_now - z0, 0.0), 0.0) + 0.16 ** 2
            # a wheel that grips its edge lifts the robot itself, only the pitch must not have time to run away
            boost = max(math.sqrt(need), 0.45 if rise > 0.0 else 0.0)
            da = (gap[0] - fi) * d * P.H
            # the rear tip's last push turns the nose down: that spin is what the wheels push against where nothing else holds the body
            kick = go and rise > 0.0 and d > 0 and self.on[1] and da < self.KICK * max(now, 0.15) and self.al < 0.6
            if self.gap or not busy and (stop is None or stop > da):
                v = max(min(v, 10.0), min(boost, boost if run else 0.0))
        if (busy or self.blocked) and not self.gap:
            v = 0.06 if short and not (notch or self.blocked) else 0.0       # (up to the riser, but not against it: that lifts the nose)
        if not self.on[lead]:                                 # (the other one backs away as its arm rises)
            v = min(v, 0.0 if rising else 8.0 * free)
        acc = 4.0 if boost > self.V else 1.2
        dv = clamp(v - self.v, -2.5 * dt, acc * dt)
        dv = min(dv, max(now + (0.30 if run else 0.15) - self.v, -0.02))          # the reference waits for the robot
        dv = max(dv, -self.v)
        self.v += dv
        if v == 0.0 and self.v < 0.03:
            self.x_hold = x if self.x_hold is None else self.x_hold
            r.v = clamp(3.0 * (self.x_hold - x), -0.1, 0.1)
        else:
            self.x_hold = None
            r.v, r.a = d * self.v, d * max(dv / dt, -2.5)
        # ---- where the tyres touch
        xa, eps = (x + 0.004 * d, 0.003) if self.x_hold is None else (x, 0.006)
        a1, a2 = P.wheel_contacts(pl.hw, pl.x0, P.DX, xa, P.at(pl.zw, pl.x0, P.DX, xa), eps)
        if math.isnan(a2):
            r.alpha = a1
        else:
            if self.x_hold is None:                            # leaving the notch: only what lies ahead will still be there
                r.alpha = a2 if d > 0 else a1
            else:                                              # standing in it: along the tread, both carry
                r.alpha, r.alpha2 = (a1, a2) if abs(a1) < abs(a2) else (a2, a1)
        # ---- posture
        self.phi += clamp(phi_t - self.phi, -1.6 * dt, 1.6 * dt)
        if kick:
            self.phi, r.thd = -s["pitch"], self.SPIN
        if self.gap and not self.on[1]:                        # nothing holds it there: go on from where it is
            self.phi = clamp(self.phi, -s["pitch"] - 0.1, -s["pitch"] + 0.1)
        r.th = -self.phi
        if self.f_wheel > 0.3:
            self.dz += clamp(s["pos"][2] - z_here - self.dz, -0.06 * dt, 0.06 * dt)
        look = x + (0.004 * d if self.x_hold is None else 0.0)
        zl = P.at(pl.zw, pl.x0, P.DX, look) + self.dz + 0.002
        for k, front in enumerate((True, False)):
            if not self.on[k]:
                self.ride[k], self.dride[k] = None, 0.0
                continue
            t = self._touch(pl, look, zl, self.phi, front, math.degrees(W.STOW - s["qF" if front else "qR"]) + 14.0)
            if not math.isnan(t[0]):
                r.ride[k], r.tip_alpha[k] = W.STOW - t[0], t[3]
                if self.ride[k] is not None and abs(r.ride[k] - self.ride[k]) < 0.03:
                    self.dride[k] += 0.08 * ((r.ride[k] - self.ride[k]) / dt - self.dride[k])
                r.dq[k] = self.dride[k]
            else:
                self.dride[k] = 0.0
            self.ride[k] = r.ride[k]
        # the front tip stays put and pulls, or rolls along and only carries
        mv = 0
        for a, b in zip(path, path[1:]):
            if a[1] and b[1] and b[0] != a[0]:
                mv = b[2] - a[2] + d
                if pl.CA[b[0], b[2], b[3], 0] >= P.GAP > pl.CA[b[0], b[2], b[3], 1]:
                    mv = 0                                     # only a pull carries it
                break
        if self.gap and path[0][1] and abs(W.STOW - s["qF"]) > 0.3 and self.phi < 0.9:
            mv = 0                                             # across a gap the pull helps, whatever the pitch does
        r.planted = self.on[0] and mv == 0
        r.pull = W.Params.mu_t if self.on[0] and (mv == 0 or d < 0) else 0.0
        self.al = r.alpha
        r.n0 = 12.0
        r.boost = run
        r.free = self.gap and not self.on[1] and d * r.alpha > 0.05 and -s["pitch"] - 0.10 * s["pitch_rate"] < 1.05   # (on the tread the wheels' torque goes to the pitch again)
        if kick or r.free:
            r.planted, r.pull = False, 0.0
        if not self.on[0] and not self.on[1] and abs(r.alpha) < 0.3:
            # the body swings down by its own weight: driving it down would take the wheels off the tread, catching it pushes them on
            r.free = -s["pitch"] - 0.12 * s["pitch_rate"] > self.phi_goal + 0.03
            if r.free:
                self.phi = clamp(self.phi, -s["pitch"] - 0.05, -s["pitch"] + 0.05)
                r.th = -self.phi
        self.info = dict(path=path[:3], ev=ev, stop=stop, gap=gap, v=v, busy=busy, kick=kick)
        return r

    def _free(self, pl, s, x, front):
        """How far a tip in the air can go on in the direction of travel before it meets the terrain (m, up to 0.08)."""
        xb, zb = W.tip_xz(s["qF" if front else "qR"], front)
        c, sn = math.cos(s["pitch"]), math.sin(s["pitch"])
        xt, zt, z = x + c * xb + sn * zb, s["pos"][2] - self.dz - sn * xb + c * zb, pl.zf if front else pl.zr
        for u in (0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07):
            if P.at(z, pl.x0, P.DX, xt + self.d * u) > zt - 0.004 and P.at(z, pl.x0, P.DX, xt + self.d * u) > P.at(z, pl.x0, P.DX, xt) + 0.01:
                return max(u - 0.02, 0.0)
        return 0.08

    def _level(self, s, pl, x, z, front):
        """Would the tip come down on a tread, not on its nose?"""
        t = self._touch(pl, x, z + self.dz, -s["pitch"], front)
        return math.isnan(t[0]) or P.level(pl.zf if front else pl.zr, pl.x0, P.DX, x + t[1], 0.006)

    def _place(self, s, pl, x, front):
        """Slope of the ground under a tip where it stands now."""
        xt, z = x + self.tip_x(s, front), pl.zf if front else pl.zr
        return math.atan((P.at(z, pl.x0, P.DX, xt + 0.004) - P.at(z, pl.x0, P.DX, xt - 0.004)) / 0.008)

    def _hover(self, s, pl, x, z, phi, k, e, dt):
        """Arm angle of a tip in the air: over what lies under its arc from here to where it lands."""
        front = k == 0
        top = -10.0
        far = 0.05 if e is None or not e[2] else min(max(e[0], 0.0) + 0.01, 0.08)
        for f in (0.0, 0.5, 1.0):
            X = x + self.d * far * f
            t = self._touch(pl, X, P.at(pl.zw, pl.x0, P.DX, X) + self.dz, self.phi, front)
            if not math.isnan(t[0]):
                top = max(top, t[0])
        a = max(top + self.LIFT, math.radians(-62)) if top > -10 else math.radians(-45)
        if e is not None and e[2]:
            # over everything between here and the place where it lands
            zz, xt = pl.zf if front else pl.zr, x + self.tip_x(s, front)
            to = pl.X0 + (e[1][0] + (e[1][2] if front else 0)) * P.H + P.KA if front else x + t[1]
            i0, i1 = [int((q - pl.x0) / P.DX) for q in (min(xt, to), max(xt, to))] if to == to else (0, 0)
            if i1 > i0 >= 0 and i1 < len(zz):
                need, ph = zz[i0:i1 + 1].max() + 0.025 - z - self.dz, -s["pitch"] + 0.08 * -s["pitch_rate"]
                b = math.asin(clamp((need - math.sin(ph) * (W.PX if front else -W.PX)) / W.L, -1.0, 1.0))
                a = max(a, min(b - ph if front else b + ph, math.radians(75)))
            if e[0] < 0.03 and self.t_sw[k] > 0.2 and abs(self.phi_of(pl, e[1]) + s["pitch"]) < 0.12:
                a = min(a, top + 0.06) if top > -10 else a      # about to land: just above the ground
        q0, q = s["qF" if front else "qR"] if self.q_ref[k] is None or self.t_sw[k] <= dt else self.q_ref[k], W.STOW - a
        rate = 7.0
        dq = clamp(q - q0, -rate * dt, rate * dt)
        self.q_ref[k] = q0 + dq
        return self.q_ref[k], dq / dt if abs(q - q0) > 0.05 else 0.0

    def _land(self, s, pl, x, z, k, dt):
        """Lower a tip to the ground; True once it stands."""
        front = k == 0
        q, dq = s["qF" if front else "qR"], s["dF" if front else "dR"]
        t = self._touch(pl, x, z + self.dz, -s["pitch"], front)
        goal = W.STOW - t[0] if not math.isnan(t[0]) else W.QMAX
        q0 = self.q_ref[k] if self.q_ref[k] is not None else q
        self.q_ref[k] = min(q0 + 2.6 * dt, goal + 0.03)
        near = goal - q
        return near < 0.025 or (near < 0.14 and abs(dq) < 0.12 and self.q_ref[k] - q > 0.05)

    # ---------------------------------------------------------------- done?
    def clear(self, s):
        """Nothing left to climb within reach, both tips stand and the posture is that of driving."""
        pl = self.plan
        if pl is None or not (self.on[0] and self.on[1]):
            return False
        x, _ = self.along(s)
        i0 = int((x - pl.X0) / P.H)
        a, b = sorted((i0 - int(0.12 / P.H) * self.d, i0 + int(0.55 / P.H) * self.d))
        ang = pl.ai[max(a, 0):b + 1]
        dz = np.abs(np.diff(pl.zi[max(a, 0):b + 1])).max() if b > max(a, 0) else 0.0
        return b < pl.N and a >= 0 and dz < P.H * math.tan(ROLL) and np.nanmax(np.abs(ang)) < 0.6 and abs(-s["pitch"] - pl.slope[min(i0, pl.N - 1)]) < 0.25
