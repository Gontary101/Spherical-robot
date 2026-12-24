"""One continuous stand, lift, accelerate, turn and brake test on the stock plane."""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root), str(root / "control")]
import arms, free_roll, wbc
import model


def ramp(t, duration, blend=2.):
    """Integral of a unit plateau with linear acceleration transitions."""
    if duration == 0.:
        return 0., 0.
    if duration < blend:
        raise ValueError("speed change too short")
    t = max(t, 0)
    if t < blend:
        return .5*t*t/blend, t/blend
    if t < duration:
        return t-.5*blend, 1.
    left = max(0., duration+blend-t)
    return duration-.5*left*left/blend, left/blend


def yaw_advance(yaw):
    """Signed turn at physics rate. Each increment is strictly smaller than pi."""
    unwrapped = np.unwrap(yaw)
    return float(unwrapped[-1] - unwrapped[0])


def run(masses, payload, acc, mu, speed, yaw_rate, path, kick=0., brake=.20, tilt=0.):
    robot = model.Robot(model.build_xml(masses=model.load_masses(masses), mu=mu, payload=payload, pos=(0, 0, .297)))
    m, d = robot.m, robot.d
    dt = m.opt.timestep
    for name in ("armF", "armR"):
        d.qpos[robot.jq[name]] = wbc.STOW + math.asin((wbc.R-wbc.TR)/wbc.L)
    mj.mj_forward(m, d)
    drive = free_roll.FreeRoll(robot)
    stand = wbc.WBC(mass=robot.mass, up=(.06+.24*payload)/robot.mass)
    begin = 5.
    cruise = begin+speed/acc+2.
    slow = cruise+12.
    stop = slow+speed/brake+2.
    rows = []
    tips = [robot.gid[n] for n in ("tipF", "tipFi", "tipR", "tipRi")]
    floor = m.geom("floor").id
    wheels = [robot.gid[n] for n in ("wheelL", "wheelR")]
    for i in range(math.ceil((stop+9)/dt)):
        s = robot.state()
        t = i*dt
        up, du = ramp(t-begin, speed/acc)
        down, dd = ramp(t-slow, speed/brake)
        target = acc*up - brake*down
        yaw = yaw_rate*max(0., min(1., t-cruise-2., cruise+7.-t))
        if t < 4.:
            ref = wbc.Ref()
            if t >= 1.:
                if i == round(1./dt):
                    q = np.array([s["qF"], s["qR"]])
                u = min(1., (t-1.)/2.)
                lift = q+(free_roll.Q0-q)*u*u*(3-2*u)
                ref.lift = arms.order(*lift, s["qF"], s["qR"], s["mast"])
            tau = stand.step(s, ref, dt)
        else:
            tau = drive.step(s, target, acc*du-brake*dd, yaw, math.radians(tilt)*(dd-du))
        d.xfrc_applied[robot.bid["base"], 4] = kick if cruise+8 <= t < cruise+8.1 else 0.
        robot.apply(tau)
        robot.step()
        # MuJoCo contacts and geom_xpos correspond to the pre-integration state.
        pairs = d.contact.geom
        hits = pairs[pairs[:, 0] == floor, 1].tolist() + pairs[pairs[:, 1] == floor, 0].tolist()
        air = min(d.geom_xpos[tips, 2]) - .001*free_roll.spec.TIP_R
        rows.append([t, target, yaw, s["v"], s["w"], s["yaw"], *np.degrees([s["pitch"], s["roll"]]),
                     s["qF"], s["qR"], air, robot.arms_meet(), any(g not in wheels for g in hits),
                     not all(g in hits for g in wheels), *robot.loads(), *robot.tau, max(abs(tau-robot.tau))])
    data = np.array(rows)
    if not np.isfinite(data).all() or any(w.number for w in d.warning):
        raise RuntimeError("invalid plant integration")
    keys = "time v_cmd w_cmd v w yaw pitch_deg roll_deg qF qR gap_m collision_m extra missing wheel_N front_N rear_N side_N TL TR TF TB clip"
    np.savez_compressed(path, **dict(zip(keys.split(), data.T, strict=True)))
    z = dict(zip(keys.split(), data.T))
    t = z["time"]
    drive_mask = t >= 4
    level = (t >= cruise) & (t < slow)
    braking = t >= slow
    peak = lambda k: float(abs(z[k][drive_mask]).max())
    last = t[z["extra"] > 0]
    result = dict(masses_sha256=hashlib.sha256(Path(masses).read_bytes()).hexdigest(), kg=robot.mass, payload=payload,
                  mu=mu, acc=acc, brake=brake, tilt=tilt, speed=speed, turn=yaw_rate, kick_Nm=kick, samples=len(t), dt=dt, cruise_s=cruise,
                  brake_s=slow, stop_s=stop, last_extra_s=float(last[-1]) if last.size else None,
                  extra_steps=int(z["extra"][drive_mask].sum()), missing_steps=int(z["missing"][drive_mask].sum()),
                  min_gap_m=float(z["gap_m"][drive_mask].min()), collision_m=float(z["collision_m"].max()),
                  primary_N=peak("wheel_N"), tip_N=max(peak(n) for n in ("front_N", "rear_N", "side_N")),
                  min_joint_rad=float(data[drive_mask, 8:10].min()), peak_pitch_deg=peak("pitch_deg"),
                  peak_roll_deg=peak("roll_deg"), peak_v=peak("v"), cruise_v=float(z["v"][level].mean()),
                  cruise_range=[float(f(z["v"][level])) for f in (min, max)], yaw_rad=float(z["yaw"][-1]),
                  turn_rad=yaw_advance(z["yaw"]),
                  braking_forward_m=float(np.maximum(z["v"][braking], 0.).sum()*dt),
                  reverse_m=float(np.maximum(-z["v"][braking], 0.).sum()*dt),
                  last_second_mps=float(abs(z["v"][t >= t[-1]-1]).max()),
                  peak_clip_Nm=float(z["clip"].max()), peak_arm_Nm=max(peak("TF"), peak("TB")),
                  peak_drive_Nm=max(peak("TL"), peak("TR")), Wh=robot.energy/3600)
    # Development screens only, including a declared 3 degree upright objective.
    checks = dict(clear=result["extra_steps"] == result["missing_steps"] == result["tip_N"] == 0
                  and result["min_gap_m"] > 0, mast=result["collision_m"] == 0 and result["min_joint_rad"] >= arms.WAIT_OUT,
                  attitude=max(result["peak_pitch_deg"], result["peak_roll_deg"]) < 3,
                  commands=result["peak_clip_Nm"] == 0, speed=abs(result["cruise_v"]-speed) < .05,
                  heading=abs(result["turn_rad"]-4*yaw_rate) < .05, stop=result["last_second_mps"] < .02)
    result["failed"] = [name for name, ok in checks.items() if not ok]
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("masses")
    p.add_argument("path", help="output trace .npz")
    for option, default in dict(payload=0., acc=.085, mu=.9, speed=2., yaw_rate=.45, kick=0., brake=.20).items():
        p.add_argument("--"+option.replace("_", "-"), type=float, default=default)
    p.add_argument("--tilt", type=float, default=0.,
                   help="signed nose-up degrees during launch, opposite when braking. "
                        "A tilted trial still reports failure of the 3 degree upright objective.")
    result = run(**vars(p.parse_args()))
    print(json.dumps(result, indent=2, allow_nan=False))
    sys.exit(int(bool(result["failed"])))
