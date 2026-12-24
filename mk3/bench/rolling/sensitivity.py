"""Separate diagnostic runs with only the flat street box. Never feed these to the film."""

import argparse
import math
from pathlib import Path
import mujoco as mj
import numpy as np
from take import X, Y, TIPS, WHEELS, drive, model, contacts, wbc, require, write, campus, sources

CASES = (("best", 0.9, 1, 0.005), ("low", 0.5, 42, 0.009), ("high", 0.5, 7, 0.009))


def bounds():
    """Solve the zero-pitch trim at the limiting splits while already rolling."""
    r = model.Robot(model.build_xml())
    regulator = drive.free_roll.FreeRoll(r)
    table = regulator.table[[0, -1]]
    R = drive.free_roll.R
    g = -table[:, 0, 1] - R * table[:, 0, 0]
    h = table[:, 1, 1] + R * table[:, 1, 0]
    require(np.all(h > 0), "nonpositive forward inertia")
    a = (g - regulator.drag) / h
    # Extra opposing force at axle height for steady translation, fixed shape.
    force = (g - regulator.drag - h * np.array([-drive.BRAKE, drive.ACC])) / R
    return dict(
        trim_mps2=a.tolist(),
        remaining_force_N=force.tolist(),
        axle_height_m=R,
        drag_Nm=regulator.drag,
        residual_moment_Nm=(force * R).tolist(),
    )


def trial(street, tread, mu, seed, delay):
    model.set_tread(tread)
    # Static road from the campus model. Drop the other objects for this sensitivity study only.
    xml = model.build_xml(world=street, floor=False, mu=mu, pos=(X, Y, 0.001 * model.S.R_FREE))
    r = model.Robot(xml)
    d, m = r.d, r.m
    d.qpos[3:7] = [math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)]
    for arm in ("armF", "armR"):
        d.qpos[r.jq[arm]] = wbc.STOW + math.asin((wbc.R - wbc.TR) / wbc.L)
    mj.mj_forward(m, d)
    street = m.geom("street").id
    index = {r.gid[g]: i for i, g in enumerate(WHEELS + TIPS)}
    root = m.body_rootid[m.geom_bodyid] == r.bid["base"]
    tips = [r.gid[g] for g in TIPS]
    sensor = model.Sensors(r, seed=seed, delay=delay)
    controller = drive.Driver()
    dt = drive.DT
    n = round(drive.DURATION / dt)
    a = np.empty((n, 13))
    for i in range(n):
        cmd = controller.step(drive.packet(sensor.read()))
        r.apply(cmd)
        r.step()
        f = contacts(r, index, street, root)
        s = r.state()
        a[i] = [
            i * dt,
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
        ]
        require(not r.arms_meet(), "mast collision")
    require(np.isfinite(a).all() and not any(w.number for w in d.warning), "invalid integration")
    t = a[:, 0]
    free = a[t >= 4.0]
    brake = a[t >= drive.SLOW]
    cruise = a[(t >= drive.CRUISE) & (t < drive.SLOW)]
    report = dict(
        tread=tread,
        mu=mu,
        seed=seed,
        delay_ms=delay * 1000,
        static_pitch_bias_deg=math.degrees(sensor.B[0, 2]),
        mean_cruise_mps=float(cruise[:, 3].mean()),
        peak_pitch_deg=float(np.degrees(abs(free[:, 4]).max())),
        peak_roll_deg=float(np.degrees(abs(free[:, 5]).max())),
        peak_command_clip_Nm=float(a[:, 12].max()),
        min_joint_rad=float(a[:, 6:8].min()),
        min_tyre_N=float(free[:, 8:10].min()),
        peak_tip_N=float(free[:, 10].max()),
        min_tip_m=float(free[:, 11].min()),
        stop_excursion_m=float(np.linalg.norm(brake[:, 1:3] - brake[0, 1:3], axis=1).max()),
        lateral_m=float(np.abs(a[:, 1] - X).max()),
        last_second_peak_mps=float(np.abs(a[-500:, 3]).max()),
    )
    return a, report


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path)
    folder = args.parse_args().out
    folder.mkdir(parents=True)
    inputs = sources()
    report = dict(
        sources=inputs,
        bounds=bounds(),
        cases=[],
        columns="t x y v pitch roll qF qR left_N right_N tips_N gap_m clipped_Nm",
    )
    print(report["bounds"], flush=True)
    road = campus.xml([g for g in campus.geoms() if g["name"] == "street"], part="fixed")
    for args in CASES:
        trace, result = trial(road, *args)
        np.savez_compressed(folder / (args[0] + ".npz"), samples=trace)
        print(result, flush=True)
        report["cases"].append(result)
    write(folder / "sensitivity.json", report)
