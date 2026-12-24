"""Experimental reference governor on the reserved level street. Never drives the film take."""

import argparse
import math
from pathlib import Path

import mujoco as mj
import numpy as np
from take import (
    MOTORS,
    TIPS,
    WHEELS,
    X,
    Y,
    campus,
    contacts,
    drive,
    model,
    require,
    sources,
    wbc,
    write,
)

DT, SPEED, free_roll = drive.DT, drive.SPEED, drive.free_roll

R = free_roll.R
MIN_MOMENT = 0.48
TILT = math.radians(1.55)
BIAS = math.radians(0.35)


class Limits:
    """Moment available at either end of FreeRoll's commanded arm split."""

    def __init__(self, regulator):
        self.drag = regulator.drag
        vectors = [regulator.offset, regulator.cosine, regulator.sine]
        self.coeff = np.array(
            [v[[0, -1], :, 1] + R * v[[0, -1], :, 0] for v in vectors]
        )
        self.coeff[:, :, 0] *= -1

    def margin(self, theta, acc, speed):
        a, b, c = self.coeff
        f = a + math.cos(theta) * b + math.sin(theta) * c
        g, h = f.T
        drag = self.drag * math.tanh(speed / 0.07)
        return np.array([-1.0, 1.0]) * (g - h * acc - drag)

    def capacity(self, theta, side, speed):
        i = int(side > 0)
        a, b, c = self.coeff[:, i]
        g = a[0] + math.cos(theta) * b[0] + math.sin(theta) * c[0]
        h = a[1] + math.cos(theta) * b[1] + math.sin(theta) * c[1]
        drag = self.drag * math.tanh(speed / 0.07)
        return (side * (g - drag) - MIN_MOMENT) / h


class Governor:
    def __init__(self, inner):
        self.inner = inner
        self.limits = Limits(inner)
        self.v = self.a = 0.0
        self.cruise = self.brake = self.stop = None
        self.ref = [0.0, 0.0, 0.0]

    def update(self, t, s):
        if (
            t < 5.0
            or self.stop is not None
            or self.cruise is not None
            and t < self.brake
        ):
            self.a = 0.0
            return self.v, 0.0, 0.0
        side = 1 if self.cruise is None else -1
        limit, shoulder = (0.091, 1.50) if side > 0 else (0.305, 1.50)
        goal = SPEED if side > 0 else 0.0
        remaining = abs(goal - self.v)
        jerk = limit / shoulder
        want = min(
            limit,
            abs(self.a) + DT * jerk,
            math.sqrt(2 * jerk * remaining),
            remaining / DT,
        )
        pitch = -side * TILT * (want / limit)
        observed = s["swing"]
        uncertainty = BIAS + 0.012 * abs(s["pitch_rate"])
        speed = SPEED if side > 0 else max(0.0, min(self.v, s["v"]) - 0.025)
        allowed = min(
            self.limits.capacity(a, side, speed)
            for a in (observed - uncertainty, observed + uncertainty, pitch)
        )
        self.a = side * min(want, max(0.0, allowed))
        if abs(self.a) * DT >= remaining - 1.0e-12:
            self.v = goal
            if side > 0:
                self.cruise = t
                self.brake = t + 3.0
            else:
                self.stop = t
        else:
            self.v += self.a * DT
        return self.v, self.a, pitch

    def step(self, s, v, a, w):
        self.ref = self.update(self.t, s)
        speed, acc, pitch = self.ref
        return self.inner.step(s, speed, acc, 0.0, pitch)


def payload(mass, z):
    return [(mass, (0.0, 0.0, z))] if mass else 0.0


def run(
    street,
    out,
    name,
    govern=False,
    mu=0.9,
    seed=1,
    delay=0.005,
    mass=0.0,
    height=0.24,
    bias=0.3,
    shift=0.0,
    road_drag=0.0,
    full=False,
    driver_factory=None,
):
    cfg = {
        "name": name,
        "govern": govern,
        "mu": mu,
        "seed": seed,
        "delay": delay,
        "mass": mass,
        "height": height,
        "bias": bias,
        "shift": shift,
        "road_drag": road_drag,
        "full": full,
    }
    xml = model.build_xml(
        world=street,
        floor=False,
        mu=mu,
        pos=(X, Y, 0.001 * model.S.R_FREE),
        payload=payload(mass, height),
        com_shift=(0, 0, shift),
    )
    diagnostic = model.Robot(xml)
    if full:
        from take import scene

        require(
            mu == 0.9 and not mass and not shift,
            "full case uses the standard empty guided plant",
        )
        _, r, _, _, _ = scene()
    else:
        r = diagnostic
    d, m = r.d, r.m
    d.qpos[3:7] = [math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)]
    for arm in MOTORS[2:]:
        d.qpos[r.jq[arm]] = wbc.STOW + math.asin((wbc.R - wbc.TR) / wbc.L)
    mj.mj_forward(m, d)
    floor = m.geom("street").id
    index = {r.gid[g]: i for i, g in enumerate(WHEELS + TIPS)}
    root = m.body_rootid[m.geom_bodyid] == r.bid["base"]
    tips = [r.gid[g] for g in TIPS]
    sensor = model.Sensors(r, seed=seed, delay=delay, att_bias_deg=bias)
    pilot = (driver_factory or drive.Driver)()
    # Dynamics of the selected mass are used for scoring only. Both drivers assume the empty robot.
    truth = Limits(free_roll.FreeRoll(diagnostic))
    if govern:
        governor = Governor(pilot.drive)
        pilot.drive = governor
    fields = "t x y v pitch roll qF qR left_N right_N tips_N gap_m clipped_Nm vref aref target_pitch slo shi observed_pitch"
    a = np.empty((round(52.0 / DT), len(fields.split())))
    failed = None
    for i in range(len(a)):
        t = i * DT
        if govern:
            governor.t = t
        cmd = pilot.step(drive.packet(sensor.read()))
        target = governor.ref if govern else pilot.reference
        if road_drag:
            # Opposing longitudinal load through the axle, ramped with actual speed.
            d.xfrc_applied[r.bid["base"], 1] = -road_drag * math.tanh(d.qvel[1] / 0.07)
            torque = (d.qpos[2] - d.xipos[r.bid["base"], 2]) * d.xfrc_applied[
                r.bid["base"], 1
            ]
            d.xfrc_applied[r.bid["base"], 3] = -torque
        r.apply(cmd)
        r.step()
        f = contacts(r, index, floor, root)
        s = r.state()
        cap = truth.margin(s["pitch"], target[1], s["v"])
        if road_drag:
            cap += np.array([1.0, -1.0]) * R * road_drag * math.tanh(s["v"] / 0.07)
        a[i] = [
            t,
            *s["pos"][:2],
            s["v"],
            s["pitch"],
            s["roll"],
            s["qF"],
            s["qR"],
            *f[:2, 3],
            f[2:, 3].sum(),
            (d.geom_xpos[tips, 2] - m.geom_size[tips, 0]).min(),
            abs(cmd - r.tau).max(),
            *target,
            *cap,
            pilot.observed[1],
        ]
        if t >= 4:
            if min(a[i, 6:8]) < 1.15:
                failed = "arm guard"
            elif max(abs(a[i, 4:6])) >= math.radians(3.0):
                failed = "attitude"
            elif a[i, 10] > 0 or min(a[i, 8:10]) <= 0 or a[i, 11] <= 0:
                failed = "contact"
            elif a[i, 12] > 0:
                failed = "clipping"
            elif r.arms_meet():
                failed = "interference"
            elif s["pos"][1] > -0.63:
                failed = "reserved lane"
            if failed:
                a = a[: i + 1]
                break
    require(
        np.isfinite(a).all() and not any(w.number for w in d.warning),
        "invalid simulation",
    )
    if full:
        require(not r.refined, "subdivided contacts need a separate audit")
    t = a[:, 0]
    free = a[t >= 4.0]
    cruise, brake, stop = (
        (governor.cruise, governor.brake, governor.stop)
        if govern
        else (drive.CRUISE, drive.SLOW, drive.STOP)
    )
    report = {
        "cfg": cfg,
        "failed": failed,
        "last_s": float(t[-1]),
        "cruise": cruise,
        "brake": brake,
        "stop": stop,
        "peak_pitch_deg": float(np.degrees(abs(free[:, 4]).max())),
        "peak_roll_deg": float(np.degrees(abs(free[:, 5]).max())),
        "phase_guard_rad": float(free[:, 6:8].min()),
        "min_tyre_N": float(free[:, 8:10].min()),
        "min_tip_m": float(free[:, 11].min()),
        "max_observed_pitch_deg": float(np.degrees(abs(free[:, -1]).max())),
        "peak_clip": float(abs(a[:, 12]).max()),
        "last_v": float(a[-1, 3]),
    }
    accel = free[free[:, 14] > 0.001]
    if len(accel):
        report["min_accel_equiv_N"] = float(accel[:, 17].min() / R)
    if not failed and (cruise is None or brake is None or stop is None):
        report["failed"] = "incomplete profile"
    elif not failed and report["peak_clip"] > 0.0:
        report["failed"] = "clipping"
    elif not failed:
        b = a[t >= brake]
        braking = b[b[:, 14] < -0.001]
        report.update(
            mean_cruise_mps=float(a[(t >= cruise) & (t < brake), 3].mean()),
            peak_lateral_m=float(abs(a[:, 1] - X).max()),
            path_m=float(np.linalg.norm(np.diff(a[:, 1:3], axis=0), axis=1).sum()),
            min_brake_equiv_N=float(braking[:, 16].min() / R),
            brake_excursion_m=float(
                np.linalg.norm(b[:, 1:3] - b[0, 1:3], axis=1).max()
            ),
            reverse_m=float(-DT * np.minimum(b[:, 3], 0.0).sum()),
            last_second_mps=float(abs(a[-500:, 3]).max()),
            last_second_planar_mps=float(
                np.linalg.norm(np.diff(a[-501:, 1:3], axis=0), axis=1).max() / DT
            ),
        )
        if (
            abs(report["mean_cruise_mps"] - SPEED) >= 0.05
            or max(report["last_second_mps"], report["last_second_planar_mps"]) >= 0.02
        ):
            report["failed"] = "tracking or settling"
    np.savez_compressed(out / (name + ".npz"), samples=a, fields=fields)
    write(out / (name + ".json"), report)
    print(report, flush=True)


CASES = {
    "governed": {"govern": True},
    "route": {"govern": True, "full": True},
    "heavy": {"mass": 4.0},
    "nominal": {},
    "half": {"mass": 2.0},
    "overtop": {"mass": 4.0, "height": 0.12},
    "governed_half": {"govern": True, "mass": 2.0},
    "governed_heavy": {"govern": True, "mass": 4.0},
    "governed_extra": {"govern": True, "road_drag": 1.5},
    "lowcg": {"mass": 4.0, "height": -0.12},
    "raised": {"shift": 0.010},
    "grip": {"mu": 0.5},
    "poor": {"mu": 0.3},
    "delay": {"delay": 0.009},
    "bias": {"seed": 42},
    "imu": {"mu": 0.5, "seed": 42, "delay": 0.009},
    "extra": {"road_drag": 1.5},
    "governed_imu": {"govern": True, "mu": 0.5, "seed": 42, "delay": 0.009},
    "governed_grip": {"govern": True, "mu": 0.5, "seed": 7, "delay": 0.009},
}
if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path)
    args.add_argument("cases", nargs="+", choices=CASES)
    opt = args.parse_args()
    opt.out.mkdir(exist_ok=True, parents=True)
    sources()
    road = campus.xml(
        [g for g in campus.geoms() if g["name"] == "street"], part="fixed"
    )
    for name in opt.cases:
        run(road, opt.out, name, **CASES[name])
