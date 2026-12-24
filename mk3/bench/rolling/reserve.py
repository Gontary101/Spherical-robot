"""Cross-check steady trim by taking moments about the rolling contact line."""

import argparse
import math
from pathlib import Path

import mujoco as mj
import numpy as np
from envelope import TILT, Limits, R, free_roll, model, payload
from scipy.optimize import brentq
from take import require, write


def limits(label, mass=0.0, height=0.24, shift=0.0):
    r = model.Robot(
        model.build_xml(payload=payload(mass, height), com_shift=(0.0, 0.0, shift))
    )
    m, d = r.m, r.d
    regulator = free_roll.FreeRoll(r)
    check = Limits(regulator)
    b = regulator.drag / (9.81 * r.mass)
    states = {}
    for side, phase, nominal, trial in (
        (1, "drive", 0.08, 0.091),
        (-1, "brake", -0.28, -0.305),
    ):
        d.qpos[r.jq["armF"]] = free_roll.Q0 + side * free_roll.SPAN
        d.qpos[r.jq["armR"]] = free_roll.Q0 - side * free_roll.SPAN
        mj.mj_forward(m, d)
        x, _, z = d.subtree_com[r.bid["base"]] - d.xpos[r.bid["base"]]
        inertia = sum(
            np.dot(m.body_inertia[i], d.ximat[i].reshape(3, 3)[1] ** 2)
            for i in [r.bid["wheelL"], r.bid["wheelR"]]
        )

        def moment(a, tilt=0.0, grade=0.0, x=x, z=z, side=side, inertia=inertia):
            c, s = math.cos(tilt), math.sin(tilt)
            u, v = c * x + s * z, c * z - s * x
            c, s = math.cos(grade), math.sin(grade)
            gravity = r.mass * 9.81 * (u - R * s - b * c)
            return side * (gravity - a * (r.mass * (R + v * c - u * s) + inertia / R))

        for tilt in (0.0, -side * TILT, 0.04):
            require(
                abs(
                    moment(nominal, tilt)
                    - check.margin(tilt, nominal, 2.0)[int(side > 0)]
                )
                < 1.0e-6,
                "inertia mismatch",
            )
        rem = moment(nominal)
        states[phase] = {
            "cg_x_mm": float(x * 1000),
            "cg_z_mm": float(z * 1000),
            "roll_inertia_kgm2": float(inertia),
            "nominal_N": float(rem / R),
            "pitch_range_N": [
                float(moment(nominal, math.radians(p)) / R) for p in (-0.35, 0.35)
            ],
            "trial_N": float(moment(trial, -side * TILT) / R),
            "shift_mm": float(1000 * rem / (r.mass * 9.81)),
            "grade_deg": math.degrees(
                brentq(lambda g, nominal=nominal: moment(nominal, grade=g), -0.25, 0.25)
            ),
            "limit_mps2": brentq(lambda a: moment(a), -2.0, 2.0),
        }
    return dict(label=label, kg=r.mass, drag_lever_mm=b * 1e3, **states)


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path)
    reports = []
    for args_ in (
        ("empty",),
        ("half", 2.0),
        ("heavy", 4.0),
        ("overtop", 4.0, 0.12),
        ("lowcg", 4.0, -0.12),
        ("raised", 0.0, 0.0, 0.01),
        ("lowered", 0.0, 0.0, -0.01),
    ):
        rec = limits(*args_)
        print(
            rec["label"],
            *(
                round(float(rec[p][k]), 4)
                for p in ("drive", "brake")
                for k in ("cg_z_mm", "nominal_N", "trial_N", "grade_deg")
            ),
            flush=True,
        )
        reports.append(rec)
    write(args.parse_args().out, reports)
