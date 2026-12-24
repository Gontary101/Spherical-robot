"""
State estimation from what the robot can measure: IMU, encoders and, 20 times a second and 50 ms late, the pose from the
LiDAR localisation. Produces the same dictionary as Robot.state(), so the controllers cannot tell the difference.

Velocity: the accelerometer is integrated (right within milliseconds, drifts over seconds) and pulled towards the wheels'
odometry (right over seconds, wrong while a wheel slips). The pull fades with the disagreement, wheel by wheel, so a spinning
or locked wheel is outvoted by the other one and by the inertia.
"""
import math

import numpy as np

import wbc as W

G = np.array([0.0, 0.0, -9.81])


class Estimator:
    K_ODO, K_SIDE, K_NORMAL = 14.0, 6.0, 5.0      # 1/s: pull along the wheels' path, across it, off the ground
    SLIP = 0.10                                   # m/s of disagreement at which the odometry has lost half its weight
    K_FIX, KV_FIX, K_YAW = 0.25, 0.5, 0.2         # per localisation fix
    JUMP = 0.08                                   # m

    def __init__(self):
        self.reset()

    def reset(self, pos=None, yaw=None):
        self.v, self.p, self.dyaw, self.t = np.zeros(3), None if pos is None else np.array(pos, float), 0.0, None
        self.hist, self.slip = [], 0.0

    def update(self, z, alpha=0.0, contact=True):
        """z: Sensors.read(). alpha: slope of the wheels' path (rad, from the controller); contact: wheels on the ground."""
        R0, w = z["R"], z["gyro"]
        dt = 0.0 if self.t is None else max(z["t"] - self.t, 0.0)
        self.t = z["t"]
        cy, sy = math.cos(self.dyaw), math.sin(self.dyaw)
        R = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]]) @ R0
        yaw = math.atan2(R[1, 0], R[0, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        wz = float(R[2] @ w)
        if self.p is None:
            if z["fix"] is None:
                self.p = np.array([0.0, 0.0, W.R])
            else:
                self.p = np.array(z["fix"][1])
        if dt > 0:
            self.v += (R @ z["acc"] + G) * dt
            ca, sa = math.cos(alpha), math.sin(alpha)
            t = np.array([c * ca, s * ca, sa])
            if contact:
                vt, num, den = float(self.v @ t), 0.0, 0.0
                for wi, y in ((z["wl"], W.HW), (z["wr"], -W.HW)):
                    e = W.R * (wi + w[1]) + wz * y - vt
                    g = 1.0 / (1.0 + (e / self.SLIP) ** 2)
                    num, den = num + g * e, den + g
                self.slip = abs(num) / max(den, 1e-3)
                self.v += t * (self.K_ODO * dt * num / 2)
                n, side = np.array([-c * sa, -s * sa, ca]), np.array([-s, c, 0.0])
                for d, k in ((side, self.K_SIDE), (n, self.K_NORMAL)):
                    e = -float(self.v @ d)
                    self.v += d * (k * dt * e / (1.0 + (e / 0.25) ** 2))
            self.p += self.v * dt
            self.hist.append((z["t"], self.p.copy()))
            if len(self.hist) > 80:
                self.hist.pop(0)
        if z["fix"] is not None and self.hist:
            tf, pf, yf = z["fix"]
            old = min(self.hist, key=lambda h: abs(h[0] - tf))[1]
            e = pf - old
            far = np.abs(e).max()
            k = 1.0 if far > 0.25 else self.K_FIX          # lost: take it as it is
            self.p += k * e
            if far < self.JUMP:                            # (more is a new opinion about the place, not a speed)
                self.v += self.KV_FIX * e
            for i, h in enumerate(self.hist):
                self.hist[i] = (h[0], h[1] + k * e)
            self.dyaw += self.K_YAW * math.atan2(math.sin(yf - yaw), math.cos(yf - yaw)) if abs(wz) < 0.5 else 0.0
        v = self.v
        return dict(lean=math.asin(max(-1.0, min(1.0, -R[2, 1]))), swing=math.atan2(-R[2, 0], R[2, 2]), pos=self.p.copy(), yaw=yaw,
                    pitch=math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0])), roll=math.atan2(R[2, 1], R[2, 2]),
                    v=float(v[0] * c + v[1] * s), vy=float(-v[0] * s + v[1] * c), vz=float(v[2]), w=wz, pitch_rate=float(w[1]),
                    roll_rate=float(w[0]), acc=float(np.linalg.norm(z["acc"])), force=z["acc"], R=R, wl=z["wl"], wr=z["wr"], qF=z["qF"], qR=z["qR"], dF=z["dF"], dR=z["dR"], mast=z.get("mast", 0.0), t=z["t"])
