"""Sensor-only estimator for the surveyed fold, release and recovery probe."""

import math

import numpy as np
from scipy.spatial.transform import Rotation
from spec import CROWN_Y, R_FREE, R_SPHERE

KEYS = "t gx gy gz wx wy wz ax ay az wl wr qF qR dF dR mast".split()


def pack(z):
    # The simulated Sensors interface may also carry a localisation fix.
    # No fix or absolute azimuth is copied into this packet.
    return np.array([z["t"], *z["R"][2], *z["gyro"], *z["acc"], *(z[k] for k in KEYS[10:])], float)


class RollingIMU:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.p = np.array([x, y, 0.001 * R_SPHERE, yaw], float)
        self.U = None
        self.v = np.zeros(3)

    def step(self, packet):
        if packet.shape != (len(KEYS),) or not np.isfinite(packet).all():
            raise ValueError("bad inertial sample")
        t = packet[0]
        g = packet[1:4].copy()
        g /= np.linalg.norm(g)
        gyro = packet[4:7]
        force = packet[7:10]
        wl, wr, qF, qR, dF, dR, mast = packet[10:]
        lean = math.asin(-g[1])
        swing = math.atan2(-g[0], g[2])
        pitch = math.asin(-g[0])
        roll = math.atan2(g[1], g[2])
        if self.U is None:
            self.U = Rotation.from_euler("xyz", [roll, pitch, self.p[3]]).as_matrix()
            self.t = t
        dt = t - self.t
        if not 0 <= dt < 0.010:
            raise ValueError("bad IMU sample age")
        self.t = t
        if dt:
            # Update by the body gyro, then align vertical using the measured
            # direction of gravity. Azimuth has no absolute observation here.
            U = self.U @ Rotation.from_rotvec(gyro * dt).as_matrix()
            self.U = U @ Rotation.from_rotvec(np.cross(g, U[2])).as_matrix()
            self.p[3] = math.atan2(self.U[1, 0], self.U[0, 0])
            axis = self.U[:, 1]
            a = abs(axis[2])
            side = -1.0 if axis[2] > 0 else 1.0
            spin = wl if side > 0 else wr
            if a < 0.02:
                spin = 0.5 * (wl + wr)
            if a > CROWN_Y / R_SPHERE:
                arm = np.array([0.0, 0.0, -0.001 * R_SPHERE])
                sink = 0.00024
            else:
                n = np.array([0.0, 0.0, 1.0]) - axis[2] * axis
                arm = 0.001 * (CROWN_Y * side * axis - R_FREE * n / np.linalg.norm(n))
                sink = 0.0025
            v0 = np.cross(arm, self.U @ gyro + axis * spin)
            self.v += (self.U @ force - [0.0, 0.0, 9.81]) * dt
            err = v0 - self.v
            # The wheel estimate is unreliable in flight, sliding or during a
            # one-sided blow. Fuse only when consistent with the accelerometer.
            if np.linalg.norm(force) > 4.0:
                gain = dt / 0.045 / (1.0 + (np.linalg.norm(err) / 0.18) ** 2)
                self.v += gain * err
            self.p[:2] += self.v[:2] * dt
            self.p[2] = -arm[2] - sink
        yaw = self.p[3]
        c, s = math.cos(yaw), math.sin(yaw)
        vx, vy, vz = self.v
        return dict(
            t=t,
            pos=self.p[:3].copy(),
            yaw=float(yaw),
            R=self.U.copy(),
            roll=roll,
            pitch=pitch,
            lean=lean,
            swing=swing,
            v=float(c * vx + s * vy),
            vy=float(-s * vx + c * vy),
            vz=float(vz),
            roll_rate=float(gyro[0]),
            pitch_rate=float(gyro[1]),
            w=float(g @ gyro),
            force=force.copy(),
            acc=float(np.linalg.norm(force)),
            wl=wl,
            wr=wr,
            qF=qF,
            qR=qR,
            dF=dF,
            dR=dR,
            mast=mast,
        )
