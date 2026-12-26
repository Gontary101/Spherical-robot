"""Experimental level-ground two-wheel mode. SI units, pitch positive nose down.

The arms move the centre of mass while the wheels drive. The linear regulator
is local. Its offline design uses a known mass distribution and a fixed mast.
See handoff/free_roll.md for scope and exclusions. No default mode switch.
"""
import math

import mujoco as mj
import numpy as np
from scipy.linalg import solve_continuous_are

import spec

R = spec.R * .001
Q0 = 1.96
SPAN = .76                    # leave 0.05 rad above the 1.15 mast guard
JOINTS = ("wheelL", "wheelR", "armF", "armR")


def projection(robot):
    """Map [v, pitch rate, qF rate, qR rate] to generalized velocities at zero heading."""
    p = np.zeros((robot.m.nv, 4))
    p[0, 0] = p[4, 1] = p[robot.jv["armF"], 2] = p[robot.jv["armR"], 3] = 1.
    p[[robot.jv[n] for n in JOINTS[:2]], :2] = (1/R, -1)
    return p


class FreeRoll:
    def __init__(self, robot):
        # Use private data for the upright operating points, never reset the plant.
        m = robot.m
        d = mj.MjData(m)
        self.dt = m.opt.timestep
        self.drag = robot.mass * 9.81 * m.geom_friction[robot.gid["wheelL"], 2]
        self.friction = m.dof_frictionloss[[robot.jv[n] for n in JOINTS]].copy()
        self.damping = m.dof_damping[[robot.jv[n] for n in JOINTS]].copy()
        p = projection(robot)
        mass = np.empty((m.nv, m.nv))

        def plant(split, theta=0.):
            d.qpos[3:7] = [math.cos(theta/2), 0., math.sin(theta/2), 0.]
            d.qpos[robot.jq["armF"]] = Q0 + split
            d.qpos[robot.jq["armR"]] = Q0 - split
            mj.mj_forward(m, d)
            mj.mj_fullM(m, d, mass)
            return p.T @ mass @ p, p.T @ d.qfrc_bias

        # Steady accelerating solutions along the antisymmetric shape coordinate.
        self.grid = np.linspace(-SPAN, SPAN, 153)
        self.table = np.array([np.stack((g, h[:, 0])) for h, g in map(plant, self.grid)])
        # Gravity and the pitch-dependent part of the forward inertia column are first harmonics.
        def quadrant(angle):
            return np.array([np.stack((g, h[:, 0])) for h, g in (plant(x, angle) for x in self.grid)])
        plus, minus = quadrant(math.pi/2), quadrant(-math.pi/2)
        self.offset = .5*(plus+minus)
        self.sine = .5*(plus-minus)
        self.cosine = self.table-self.offset
        h, _ = plant(0.)
        x0 = d.qpos.copy()

        def bias(tangent, eps):
            d.qpos[:] = x0
            mj.mj_integratePos(m, d.qpos, tangent, eps)
            mj.mj_forward(m, d)
            return p.T @ d.qfrc_bias

        grad = np.column_stack([(bias(t, 1e-5)-bias(t, -1e-5))/2e-5 for t in p[:, 1:].T.copy()])
        # State [pitch,qF,qR,v,pitch rate,dF,dR,integrated speed error].
        # Inputs [total wheel torque, arm F torque, arm R torque] after friction.
        a, b = np.zeros((8, 8)), np.zeros((8, 3))
        a[:3, 4:7] = np.eye(3)
        a[3:7, :3] = np.linalg.solve(h, -grad)
        a[7, 3] = 1.
        b[3:7] = np.linalg.solve(h, p[[robot.jv[n] for n in ("wheelL", "armF", "armR")]].T)
        # Relative quadratic penalties, not safety limits.
        cost = np.diag(np.array([.035, .48, .48, .12, .35, 1., 1., .4])**-2)
        effort = np.diag(np.array([6., 8., 8.])**-2)
        self.gain = np.linalg.solve(effort, b.T @ solve_continuous_are(a, b, cost, effort))
        self.poles = np.linalg.eigvals(a - b @ self.gain)
        if max(self.poles.real) >= 0:
            raise ValueError("unstable linear model")
        self.distance_error = self.heading_error = 0.

    def trim(self, speed, acceleration, pitch=0.):
        # Eliminate drive torque from the longitudinal and pitch equations.
        # The rolling moment acts on absolute wheel spin, hence only row 0.
        table = self.offset + math.cos(pitch)*self.cosine + math.sin(pitch)*self.sine if pitch else self.table
        f = table[:, 0] + acceleration * table[:, 1]
        moment = -f[:, 1] - R * f[:, 0]
        drag = self.drag * math.tanh(speed/.07)
        if not (np.all(np.diff(moment) > 0) and moment[0] <= drag <= moment[-1]):
            raise ValueError("reference outside upright trim range")
        d = np.interp(drag, moment, self.grid)
        return d, np.array([R*np.interp(drag, moment, f[:, 0]) + drag,
                            np.interp(drag, moment, f[:, 2]), np.interp(drag, moment, f[:, 3])])

    def step(self, s, speed, acceleration, yaw_rate, pitch=0.):
        split, u = self.trim(speed, acceleration, pitch)
        v = R * (.5*(s["wl"]+s["wr"]) + s["pitch_rate"])
        dv, dw = v-speed, yaw_rate-s["w"]
        self.distance_error += self.dt * dv
        self.heading_error += self.dt * dw
        state = [s["swing"]-pitch, s["qF"]-Q0-split, s["qR"]-Q0+split, dv,
                 s["pitch_rate"], s["dF"], s["dR"], self.distance_error]
        total, front, rear = u - self.gain @ state
        turn = 15*dw + 14*self.heading_error
        rates = np.array([s["wl"], s["wr"], s["dF"], s["dR"]])
        loss = self.friction*np.tanh(rates/[.2, .2, .035, .035])
        loss[:2] += self.damping[:2]*rates[:2]
        return np.array([total/2-turn, total/2+turn, front, rear]) + loss
