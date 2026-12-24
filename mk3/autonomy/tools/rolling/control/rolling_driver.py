"""Straight run on a reserved, level strip. Only IMU and encoder data enter the controller."""

import math

import numpy as np
import arms
import estimator
import free_roll
import model
import wbc

DT = 0.002
SPEED, ACC, BRAKE = 2.0, 0.08, 0.28
BEGIN = 5.0
CRUISE = BEGIN + SPEED / ACC + 2.0
SLOW = CRUISE + 3.0
STOP = SLOW + SPEED / BRAKE + 2.0
DURATION = 52.0
MODES = (
    (0.0, "supported"),
    (1.0, "lift"),
    (4.0, "balance"),
    (BEGIN, "accelerate"),
    (CRUISE, "cruise"),
    (SLOW, "brake"),
    (STOP, "balance"),
)
FIELDS = "t gx gy gz wx wy wz ax ay az wl wr qF qR dF dR mast".split()


def packet(z):
    return np.array([z["t"], *z["R"][2], *z["gyro"], *z["acc"], *(z[k] for k in FIELDS[10:])], float)


def ramp(t, duration):
    """Integral and instantaneous value of a ramp with two-second shoulders."""
    t = max(t, 0.0)
    if t < 2.0:
        return t * t / 4.0, t / 2.0
    if t < duration:
        return t - 1.0, 1.0
    left = max(0.0, duration + 2.0 - t)
    return duration - left * left / 4.0, left / 2.0


def profile(t):
    up, du = ramp(t - BEGIN, SPEED / ACC)
    down, dd = ramp(t - SLOW, SPEED / BRAKE)
    return ACC * up - BRAKE * down, ACC * du - BRAKE * dd


class Driver:
    def __init__(self):
        # Private, fixed design plant. No access to the trial's dynamics or pose.
        design = model.Robot(model.build_xml())
        self.drive = free_roll.FreeRoll(design)
        self.stand = wbc.WBC(mass=design.mass, up=0.06 / design.mass)
        self.est = estimator.Estimator()
        self.prev = 0.0
        self.heading = 0.0
        self.i = 0

    def step(self, sample):
        t = self.i * DT
        if sample.shape != (17,) or not np.isfinite(sample).all() or not 0.99 < np.linalg.norm(sample[1:4]) < 1.01:
            raise ValueError("invalid IMU or encoder sample")
        stamp = sample[0]
        if stamp < self.prev or not -1e-8 <= t - stamp <= 0.01200001:
            raise ValueError("stale or unordered IMU packet")
        gx, gy, gz = sample[1:4]
        self.heading += (stamp - self.prev) * float(sample[1:4] @ sample[4:7])
        self.prev = stamp
        # Horizontal axis in the survey-free, gyro-integrated heading frame.
        cs, sn = math.cos(self.heading), math.sin(self.heading)
        roll, pitch = math.atan2(gy, gz), math.atan2(-gx, math.hypot(gy, gz))
        c, s = math.cos(roll), math.sin(roll)
        a, b = math.cos(pitch), math.sin(pitch)
        R = np.array(
            [
                [cs * a, cs * b * s - sn * c, cs * b * c + sn * s],
                [sn * a, sn * b * s + cs * c, sn * b * c - cs * s],
                [-b, a * s, a * c],
            ]
        )
        z = dict(zip(FIELDS[10:], sample[10:]))
        z.update(t=stamp, R=R, gyro=sample[4:7], acc=sample[7:10], fix=None)
        s = self.est.update(z)
        v, acc = profile(t)
        if t < 4.0:
            ref = wbc.Ref()
            if t >= 1.0:
                if self.i == 500:
                    self.q = np.array([s["qF"], s["qR"]])
                u = min(1.0, (t - 1.0) / 2.0)
                lift = self.q + (free_roll.Q0 - self.q) * u * u * (3 - 2 * u)
                ref.lift = arms.order(*lift, s["qF"], s["qR"], s["mast"])
            tau = self.stand.step(s, ref, DT)
        else:
            tau = self.drive.step(s, v, acc, 0.0)
        self.i += 1
        self.observed = [s["v"], s["pitch"], s["roll"], s["w"], s["swing"], s["pitch_rate"], self.heading]
        self.reference = [v, acc, 0.0]
        return tau
