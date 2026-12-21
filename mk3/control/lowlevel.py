"""
Low-level control of GYRA Mk3, one class used by everything above it (autonomy, benches, demo):

    ll = LowLevel(); ll.reset()
    tau = ll.step(s, v_cmd, w_cmd, dt, height, hold=False, request=None)     # wheelL, wheelR, armF, armR (N m)

s: Robot.state() or the estimator's version of it. height(xs, ys): ground heights in world coordinates (vectorised).
request: None, "fold" or "unfold". Attributes: mode ("ball", "getup", "unfold", "drive", "climb", "fold"), busy (do not
interrupt), limits() -> (v_min, v_max, w_max) allowed now.
"""
import math

import numpy as np

import climb as C
import recover as RC
import wbc as W

LEAD = 0.28                               # rad, front arm ahead of the rear one while they cross over the top (110 mm of tip)
Q_FREE = 2.0                              # beyond this arm angle both tips are past the crossing


FLAT = lambda x, y: np.zeros(np.broadcast(np.asarray(x, float), np.asarray(y, float)).shape)  # noqa: E731


class LowLevel:
    ARM_RATE = 2.4                        # rad/s of the folding arms

    def __init__(self, mass=None):
        self.wbc = W.WBC(mass)
        self.drive = W.Drive(self.wbc)
        self.reset()

    def reset(self):
        self.wbc.reset()
        self.foot = None
        self.get = RC.GetUp()
        self.mode, self.busy = None, False
        self.qr = [0.0, 0.0]
        self.want = "unfold"

    def limits(self):
        if self.mode == "drive":
            a, w, lat = self.drive.limits()
            return -W.V_TOP, W.V_TOP, min(w, lat / max(abs(self.drive.v), 0.05))
        if self.mode == "climb":
            return 0.0, 0.35, 0.3
        if self.mode == "ball":
            return -0.3, 0.3, 0.8
        return 0.0, 0.0, 0.0

    def _enter(self, mode, s):
        self.mode = mode
        self.busy = mode in ("getup", "unfold", "fold")
        if mode in ("unfold", "fold"):
            self.qr = [s["qF"], s["qR"]]
        if mode == "getup":
            self.get = RC.GetUp()
        if mode == "drive":
            self.wbc.reset()
            self.drive.reset(s)

    def step(self, s, v_cmd, w_cmd, dt, height, hold=False, request=None):
        if request:
            self.want = request
        if height is None:
            height = FLAT
        if self.foot is None:
            self.foot = C.Climber(height)
        self.foot.h = height
        fallen = abs(s["lean"]) > 0.6 or abs(s["swing"]) > 1.25
        if self.mode is None:
            self._enter("getup" if fallen else "drive" if min(s["qF"], s["qR"]) > Q_FREE else "ball", s)
        if fallen and self.mode != "getup":
            self._enter("getup", s)
        if self.mode == "getup":
            tau, ok = self.get.step(s, dt)
            if ok:
                self._enter("ball", s)
            return tau
        if self.mode == "ball" and self.want == "unfold":
            self._enter("unfold", s)
        if self.mode in ("drive", "climb") and self.want == "fold" and abs(s["v"]) < 0.1 and self.foot.phase == "ROLL":
            self._enter("fold", s)
        if self.mode in ("ball", "unfold", "fold"):
            return self._arms_free(s, v_cmd, w_cmd, dt)
        out = self.foot.update(s, v_cmd, dt)
        climbing = self.foot.phase != "ROLL"
        if self.mode == "climb" and not climbing:
            self.drive.reset(s)
        self.mode = "climb" if climbing else "drive"
        self.busy = climbing
        slope = self.drive.slope_from_tips(s, dt, (out["lift"][0] is None and not self.wbc.hovering, out["lift"][1] is None))
        r = self.drive.update(s, v_cmd, w_cmd, dt, hold or out.get("hold", False), 1.5 if climbing else None)
        r.alpha, r.th, r.tip_alpha, r.lift = slope, -0.9 * slope, [slope, slope], list(out["lift"])
        if climbing or abs(out["alpha"]) > 0.3:
            r.alpha, r.th, r.tip_alpha, r.pull = out["alpha"], out["th_ref"], [0.0, 0.0], self.wbc.p.mu_t
            r.ride = list(out.get("ride", (None, None)))
        elif abs(r.w) > 0.08 or r.v < -0.05:
            r.hover = self.drive.q_hover
        return self.wbc.step(s, r, dt)

    def _arms_free(self, s, v_cmd, w_cmd, dt):
        """Arms off the ground: the body hangs between the wheels; they keep it upright and still."""
        r, c = self.ARM_RATE * dt, W.clamp
        touch = [self.foot._q_touch(s, f, s["pos"][2], s["pitch"], q0=1.6) for f in (True, False)]
        f, b = self.qr
        if self.mode == "unfold":
            f = c(touch[0], f - r, f + r)
            b = c(min(touch[1], f - LEAD if f < Q_FREE else touch[1]), b - r, b + r)
            if abs(s["qF"] - touch[0]) < 0.05 and abs(s["qR"] - touch[1]) < 0.05:
                self._enter("drive", s)
        else:
            b = c(0.0, b - r, b + r)
            f = c(max(0.0, b + LEAD if 0.1 < b < Q_FREE else 0.0), f - r, f + r) if b < Q_FREE else f
            if self.mode == "fold" and max(s["qF"], s["qR"]) < 0.06:
                self._enter("ball", s)
        self.qr = [f, b]
        v = 0.5 * (s["wl"] + s["wr"]) * W.R
        vref = c(v_cmd, -0.3, 0.3) if self.mode == "ball" else 0.0
        T = c(9.0 * s["swing"] + 1.6 * s["pitch_rate"] + 6.0 * (vref - v), -9, 9)
        Td = c(5.0 * ((w_cmd if self.mode == "ball" else 0.0) - s["w"]), -6, 6)
        tau = [T - Td, T + Td]
        for q, qd, ref in ((s["qF"], s["dF"], f), (s["qR"], s["dR"], b)):
            tau.append(c(90.0 * (ref - q) - 6.0 * qd - 0.75 * W.G * 0.21 * math.cos(W.STOW - q), -40, 40))
        return np.array(tau)
