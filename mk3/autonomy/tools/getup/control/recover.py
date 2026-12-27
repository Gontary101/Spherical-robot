"""
Getting up after a fall, whatever the attitude. lean: elevation of the axle (+: left side down), swing: rotation of the
body about the axle from hanging upright. Both come from the IMU's gravity vector.

The outline (spec.py) makes the robot roll upright by itself on a hard floor. What is left to do actively:
 1. leaning > 25 deg (soft ground, slope, wedged): drive the low wheel gently. The robot rolls around in a circle about the
    point where its axle meets the ground, and the centrifugal moment raises it. The high wheel, in the air, is the
    reaction wheel that keeps the body from spinning (gravity could hold only m g l cos(lean) ~ 4 N m);
 2. on both tyres: turn the body upright about the axle with the wheels, stop, and hand over to the arms. The hanging body holds
    the robot on 4 to 5 deg at most: on more the arms go down at once (lowlevel.py). Where it lies across a slope on which it
    would tip over sideways, it first turns down the slope (which the wheels do against each other, without the body).
"""
import math

import numpy as np

import arms as AM
import wbc as W

LEAN = math.radians(25)
# On the flat, leaning more than NEAR: torque of the low and the high wheel as a sum of 1, (rising speed - what it should be), lean, speed, turn rate away
# from the low side, swing, pitch rate. Found by random search (bench/tools/rise.py) on 10 new cases a round (side, attitude, grip 0.3 to 0.9, 4 kg, noisy
# late sensors): gravity raises the robot by itself and slams the other wheel down; this one drives a curve whose centrifugal force holds it back.
RISE = np.array([4.22, -1.14, -0.91, -14.07, 0.01, 1.31, 3.06, -10.25, 1.00, -6.19, 5.62, -0.62, 1.94, 2.11])
FAST, SOFT, NEAR = 1.04, 0.89, 0.203       # rad/s it rises at most, rad/s per rad of lean, rad
KP, KD, TB = 20.0, 4.0, 20.0               # each wheel, N m per rad and rad/s of the body on a slope, N m
FOLD = 6.0                                 # rad/s, arms in


V_STEER, KW, LEAD_T, W_ST = 0.8, 10.0, 0.12, 3.0       # m/s from which steering keeps it upright; N m per rad/s; s; rad/s


def steer(s, dlean, grad):
    """Turn rate (rad/s) of a robot that rolls down a slope: into the fall line, and at speed into the side it leans to, as on a bicycle."""
    e = math.atan(math.tan(math.atan2(grad[1], grad[0]) - s["yaw"]))
    if abs(s["v"]) < V_STEER:
        return W.clamp(4.0 * e, -3.0, 3.0)
    return W.clamp(W.G * (s["lean"] + LEAD_T * dlean) / s["v"], -W_ST, W_ST) + W.clamp(3.0 * e, -0.5, 0.5)


class GetUp:
    def __init__(self, v=1.6, acc=1.0, k=4.0, tmax=8.0, kb=3.0):
        self.v, self.acc, self.k, self.tmax, self.kb = v, acc, k, tmax, kb
        self.q, self.up = None, False
        self.t = self.quiet = self.dlean = 0.0
        self.side = self.lean = None

    def aside(self, s, dt, way):
        """Lying: the low wheel drives it along (way: +1 or -1), away from what it lies against; the high one takes the moment."""
        self.t += dt
        low = 0 if s["lean"] > 0 else 1
        w = (s["wl"], s["wr"])
        T = [0.0, 0.0, -40.0 * s["qF"] - 6.0 * s["dF"], -40.0 * s["qR"] - 6.0 * s["dR"]]
        T[low] = W.clamp(self.k * (way * min(0.6, self.t) / W.R - w[low]), -12, 12)
        T[1 - low] = W.clamp(-T[low] + self.kb * s["pitch_rate"], -20, 20)
        return np.clip(T, -40, 40)

    def step(self, s, dt, grad=(0.0, 0.0), w_away=None, way=1.0, gentle=True):
        """Torques for (wheelL, wheelR, armF, armR), and True once upright and quiet for 0.3 s; 1 s where it lies
        with one wheel higher (a slope, a step): it will not get any more level there. grad: slope of the ground (x, y), from the map; way: +1 or -1, it
        rolls the other way along its heading, 0.6 to 1.9 m; gentle: there is room for that. Without, the raised wheel lands with up to 2,500 N."""
        self.t += dt
        f, b = self.q or (s["qF"], s["qR"])                    # arms in, the rear one first
        # Keep the arms inside the safe folded corridor and off the stops
        # while the axle goes through vertical during surveyed recovery.
        folded = 0.22 if getattr(self, "lift_sign", 0) or hasattr(self, "rotation") else 0.
        f, b = AM.order(max(f - FOLD * dt, folded), max(b - FOLD * dt, folded), s["qF"], s["qR"], s.get("mast", 0.0))
        self.q = f, b
        # At engagement the two plungers take about 20 N m to break free.
        # Keep the original torque and speed limits on the way out.
        kp, kd = (140., 8.5) if folded else (90., 6.)
        T = [0.0, 0.0, *(W.clamp(kp * (r - s[q]) - kd * s[dq], -40, 40) for r, q, dq in ((f, "qF", "dF"), (b, "qR", "dR")))]
        w = (s["wl"], s["wr"])
        lean, swing, rate = s["lean"], s["swing"], s["pitch_rate"]
        self.dlean += min(dt / 0.02, 1.0) * ((lean - (lean if self.lean is None else self.lean)) / dt - self.dlean)
        self.lean = lean
        self.up = abs(lean) < NEAR + 0.15 * self.up
        if s.get("mast", 0.0) > AM.MAST and not self.up:       # the mast comes down first (2.5 s): only then can the arms get past its head
            T[0], T[1] = (W.clamp(-1.5 * x, -10, 10) for x in w)
            return np.array(T), False
        if getattr(self, "lift_sign", 0):
            if abs(lean) < .10 or math.hypot(*grad) > .05:
                self.lift_sign = 0
                if hasattr(self, "rotation") and abs(lean) < .10:
                    self.escape_t, self.ve = self.t, 0.
            else:
                # Fast roll about an axle passing vertical. Integrate the gyro about
                # that axle instead of differentiating the singular swing angle.
                T[:2] = [W.clamp(-2. * x, -20., 20.) for x in w]
                if math.cos(lean) < .12 and not hasattr(self, "rotation"):
                    self.rotation = 0.
                if hasattr(self, "rotation") and abs(lean) >= .45:
                    low = int(lean < 0)
                    high = 1 - low
                    self.rotation += dt * rate
                    u = 22. * (self.rotation - self.lift_sign * 2.35) + 7. * rate - 7. * math.sin(swing) * math.cos(lean)
                    T[high] = 0. if abs(w[high]) > 17. and u * w[high] > 0 else W.clamp(u, -15., 15.)
                    T[low] = W.clamp(-2. * (w[low] + rate), -15., 15.)
                return np.array(T), False
        if gentle and not self.up and math.hypot(*grad) < 0.05:
            sg = math.copysign(1.0, lean)
            low = 0 if lean > 0 else 1
            f = np.array([1.0, -self.dlean * sg - min(FAST, SOFT * abs(lean)), abs(lean), way * s["v"], -sg * way * s["w"], way * swing, way * rate])
            T[low], T[1 - low] = (W.clamp(way * float(RISE[i:i + 7] @ f), -20, 20) for i in (0, 7))
            self.quiet, self.side = 0.0, None
            return np.array(T), False
        if abs(lean) < LEAN:
            self.side = None
            # rolling: the body leans back against it (0.5 m/s^2 at most), that is all the wheels can push against
            # (the slower wheel tells how fast: across a slope the upper one carries little and spins)
            ref = W.clamp(0.25 * min(w, key=abs) if w[0] * w[1] > 0 else 0.0, -0.9, 0.9)
            for i in (0, 1):
                T[i] = W.clamp(9.0 * (swing - ref) + 1.6 * rate - 3.5 * math.sin(ref) - 0.2 * w[i], -18, 18)        # torque on the body is -T
            steep = math.hypot(*grad)
            if steep > 0.05:                                   # it rolls away: the body upright and still at once, so that the arms can go down
                T[0] = T[1] = W.clamp(KP * swing + KD * rate, -TB, TB)
            if steep > 0.03:                                   # to the nearer of the two ways across, or up and down where it is too steep for that
                e = math.atan(math.tan(math.atan2(grad[1], grad[0]) + (math.pi / 2 if steep < 0.2 else 0.0) - s["yaw"]))
                most = min(3.0, 1.5 / max(abs(s["v"]), 0.1))   # (turning fast while it rolls throws it over)
                d = W.clamp(10.0 * (W.clamp(4.0 * e, -most, most) - s["w"]), -18, 18) * min(steep / 0.05, 1.0)
                d = d if w_away is None else W.clamp(KW * (w_away - s["w"]), -18, 18)
                T[0], T[1] = T[0] - d, T[1] + d
            if hasattr(self, "escape_t") and self.t - self.escape_t > .10 and steep < .03:
                # On level ground, steer the eccentric body to dissipate the pitch
                # momentum about the ground. The lower wheel estimates rolling speed.
                spin = w[0] if lean > 0 else w[1]
                self.ve += min(1., dt / .08) * (.295 * (spin + 1.20 * rate) - self.ve)
                ref = W.clamp(2.6 * self.ve, -1.20, 1.20)
                T[0] = T[1] = W.clamp(12. * (swing - ref) + 2.5 * rate - 3.5 * math.sin(swing), -18., 18.)
            ok = abs(swing) < 0.12 and abs(rate) < 0.4 and abs(lean) < 0.3 and abs(w[0]) + abs(w[1]) < 1.0
            self.quiet = self.quiet + dt if ok else 0.0
        else:
            self.quiet = 0.0
            if self.side is None:
                self.side, self.t = (0 if lean > 0 else 1), 0.0
            low, high = self.side, 1 - self.side
            ref = min(self.v, self.acc * self.t) / W.R
            T[low] = W.clamp(self.k * (ref - w[low]), -self.tmax, self.tmax)
            T[high] = W.clamp(-T[low] + self.kb * rate, -20, 20)
        return np.array(T), self.quiet > (0.3 if abs(lean) < 0.1 else 1.0)
