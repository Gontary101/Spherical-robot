"""Private service brake, unladen. Sensitivity tests on the isolated street."""
import argparse
import hashlib
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

import brake

# delta is a fraction of the *nominal launch* lever reserve. These perturbations
# are design probes, not measured production tolerances or confidence intervals.
CASES = {
    # name: seed, configured delay (s), tyre friction, change in rolling resistance
    "nominal": (1, .005, .9, 0.),
    "imu7": (7, .009, .5, 0.),
    "imu42": (42, .009, .5, 0.),
    "low_grip": (1, .005, .3, 0.),
    "low_drag": (1, .005, .9, -.5),
    "high_drag": (1, .005, .9, .5),
    "lower_limit": (1, .005, .9, -1.),
    "upper_limit": (1, .005, .9, 1.),
}


def run(street, half, lever, case):
    from take import MOTORS, WHEELS, TIPS, X, Y, contacts, drive, model, require, sources, wbc
    import audit
    import audit_power
    from envelope import Limits

    seed, delay, mu, delta = CASES[case]
    inputs = sources()
    require(inputs["bench/rolling/control/rolling_driver.py"] == brake.DRIVER, "wrong driver")
    xml = model.build_xml(world=street, floor=False, mu=mu, pos=(X, Y, .001 * model.S.R_FREE))
    r = model.Robot(xml)
    d, m, dt = r.d, r.m, drive.DT
    # Change only the physical rolling-friction coefficient in metres. Leave
    # the private controller model and vertical tread law strictly nominal.
    for wheel in WHEELS:
        m.geom_friction[r.gid[wheel], 2] += delta * lever
    resistance = float(m.geom_friction[r.gid["wheelL"], 2])
    require(resistance > 0. and r.mass == 35.686, "rolling resistance or inertia")
    d.qpos[3:7] = [math.sqrt(.5), 0., 0., math.sqrt(.5)]
    for arm in MOTORS[2:]:
        d.qpos[r.jq[arm]] = wbc.STOW + math.asin((wbc.R - wbc.TR) / wbc.L)
    mj.mj_forward(m, d)
    street_id = m.geom("street").id
    idx = {r.gid[g]: i for i, g in enumerate(WHEELS + TIPS)}
    root = m.body_rootid[m.geom_bodyid] == r.bid["base"]
    tips = [r.gid[g] for g in TIPS]
    shaft = [r.jv[g] for g in MOTORS]
    joint = [r.jq[g] for g in MOTORS]
    sensor = model.Sensors(r, seed=seed, delay=delay)
    pilot = drive.Driver()
    nominal = Limits(pilot.drive)
    actual = Limits(drive.free_roll.FreeRoll(r))
    require(abs(actual.drag - r.mass*9.81*resistance) < 1e-10, "physical drag")
    require(abs(nominal.drag - r.mass*9.81*.00382) < 1e-10, "private design changed")
    n = round(drive.DURATION / dt)
    z = {name: np.zeros((n, k)) for name, k in dict(imu=17, observed=7, reference=3, command=4, applied=4,
         position=11, velocity=10, post_speed=4, tip_gap=4, checks=4).items()}
    z["force"] = np.zeros((n, 6, 4))
    for i in range(n):
        sample = drive.packet(sensor.read())
        tau = pilot.step(sample)
        z["imu"][i], z["observed"][i], z["reference"][i] = sample, pilot.observed, pilot.reference
        z["command"][i] = tau
        z["position"][i] = np.r_[d.qpos[:7], d.qpos[joint]]
        z["velocity"][i] = np.r_[d.qvel[:6], d.qvel[shaft]]
        r.apply(tau)
        r.step()
        require(m.opt.timestep == dt and abs(d.time-(i+1)*dt) < 1e-8, "integration clock")
        z["applied"][i], z["post_speed"][i] = r.tau, d.qvel[shaft]
        z["force"][i] = contacts(r, idx, street_id, root)
        z["tip_gap"][i] = d.geom_xpos[tips, 2] - m.geom_size[tips, 0]
        # Only the fixed street is present, so there is no loose-body drift.
        z["checks"][i] = [r.energy, r.arms_meet(), 0., r.mast]
    require(type(r) is model.Robot and not any(w.number for w in d.warning), "integration warnings")
    require(inputs == sources(), "inputs changed")
    p, rate = z["position"], z["velocity"]
    _, pitch, yaw = Rotation.from_quat(np.roll(p[:, 3:7], -1, axis=1)).as_euler("xyz").T
    v = np.cos(yaw)*rate[:, 0] + np.sin(yaw)*rate[:, 1]
    a = z["reference"][:, 1]
    bounds = np.asarray([actual.margin(theta, acc, speed) for theta, acc, speed in zip(pitch, a, v)])
    j = round(drive.SLOW/dt)
    measured = dict(kg=r.mass, seed=seed, configured_delay_s=delay, mu=mu, drag_mm=resistance*1000,
        drive_margin_Nm=bounds[a > .001, 1].min(), brake_margin_Nm=bounds[a < -.001, 0].min(),
        brake_peak_mps=np.linalg.norm(rate[j:, :2], axis=1).max(), min_joint_rad=p[:, -2:].min(),
        min_braking_joint_rad=p[j:, -2:].min(), last_second_peak_mps=np.linalg.norm(rate[-500:, :2], axis=1).max(),
        excursion_m=np.linalg.norm(p[j:, :2]-p[j, :2], axis=1).max(),
        sources=inputs, street_sha256=hashlib.sha256(street.encode()).hexdigest(),
        samples_sha256={k: hashlib.sha256(u.tobytes()).hexdigest() for k,u in z.items()})
    measured["electrical"] = audit_power.screen(*audit_power.trace(z))
    failures = []
    for key, test in (("motion", lambda: audit.measure(z, dict(street_lane=[X, Y, 0., half], mu=mu))),
                      ("commands", lambda: audit.replay(z)), ("motors", lambda: audit.electrical(z))):
        try:
            measured[key] = test()
        except ValueError as exc:
            failures.append(key+" / "+str(exc))
    if measured["electrical"]["violation"] or measured["electrical"]["envelope_changed_steps"]:
        failures.append("electrical")
    measured["failures"] = failures
    return measured


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mk3", type=Path)
    parser.add_argument("folder", type=Path)
    parser.add_argument("cases", nargs="+", choices=CASES)
    args = parser.parse_args()
    sys.path.insert(0, str(args.mk3.resolve() / "bench/rolling"))
    import take
    import reserve
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "cad"))
    street = take.campus.xml([g for g in take.campus.geoms() if g["name"] == "street"], part="fixed")
    half = take.scene()[-1]
    lever = .001 * reserve.limits("empty")["drive"]["shift_mm"]
    args.folder.mkdir(parents=True, exist_ok=True)
    failed = []
    for case in args.cases:
        path = args.folder / (case + ".json")
        take.require(not path.exists(), "trial already exists")
        result = run(street, half, lever, case)
        take.write(path, result)
        print(case, result["excursion_m"], result["drive_margin_Nm"], result["brake_margin_Nm"],
              result["min_joint_rad"], result["failures"], flush=True)
        if result["failures"]:
            failed.append(case)
    if failed:
        raise SystemExit("failed diagnostic cases: " + ", ".join(failed))


if __name__ == "__main__":
    main()
