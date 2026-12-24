"""One-sided centroidal transfer tests and an offline impulse audit.

Coordinates, signs and limitations are in ../handoff/stair_viability.md.
No controller imports, and no "safe" decision. SI units throughout.
"""

import argparse
import csv
import gzip
from itertools import groupby, product
from math import exp, isfinite, sqrt
from pathlib import Path

import numpy as np


G = 9.81
DT = 0.002


def reserve(mass, b, h, vx, vz, K, floor):
    """S = angular momentum about the anchor minus the divergent component."""
    return K + mass * (h * vx + b * (vz - sqrt(G * floor**3) / h))


def assistance_range(mass, b, h, vx, vz, K, *, floor, k_min, deadline, speed,
                     db=0., dvx=0., dvz=0., dK=0.):
    """Extrema of necessary positive angular impulse over an initial error box.

    h, mass and future envelope are fixed. The lower endpoint excludes the whole
    box if it exceeds available assistance. Zero is inconclusive. The upper
    endpoint is the largest lower bound, never a sufficient impulse.
    """
    args = (mass, b, h, vx, vz, K, floor, k_min, deadline, speed, db, dvx, dvz, dK)
    if (not all(map(isfinite, args)) or mass <= 0 or not 0 < floor <= h or b <= db
            or deadline <= 0 or min(speed, db, dvx, dvz, dK) < 0):
        raise ValueError("Invalid transfer envelope or initial box")
    goal = k_min + mass * floor * speed * exp(-sqrt(G / floor) * deadline)
    # The unrectified deficit is multi-affine, including the b*vz term.
    bounds = [(x-d, x+d) if d else (x,) for x, d in ((b, db), (vx, dvx), (vz, dvz), (K, dK))]
    deficits = [goal - reserve(mass, x, h, u, v, k, floor)
                for x, u, v, k in product(*bounds)]
    return max(0., min(deficits)), max(0., max(deficits))


def audit(data, floor, dt=DT):
    """Integrate up to and including a terminal sample (no force past it)."""
    h = data["h_m"]
    if len(h) < 2 or not (dt > 0 and 0 < floor <= h[0] and np.all(h > 0)):
        raise ValueError("Expected a positive height and at least one interval")
    b, K = -data["x_m"], data["K_Nms"]
    m = data["mass_kg"][0]
    L = K + m * (h * data["vx_m_s"] + b * data["vz_m_s"])
    lam = sqrt(G * floor**3)
    S = L - lam * m * b / h
    # Match the semi-implicit integrator. Position increments use *new*
    # velocities while the contact wrench belongs to the old configuration.
    alpha = dt * lam / (h[:-1] * h[1:])
    if np.any(alpha >= 1):
        raise ValueError("Time step too large for the discrete weight")
    w = np.r_[1., np.cumprod(1. - alpha)]
    weight = dt * w[:-1]
    moments = np.stack([data[c + "_Nm"][:-1] for c in ("wheel", "front", "rear", "other")])
    wheel, front, rear, other = moments @ weight
    tau = moments.sum(axis=0)
    K_mean = (w[:-1] * alpha) @ K[1:] + w[-1] * K[-1]
    elevation = G * m * (weight @ (b[:-1] - b[1:] * floor**3 / (h[:-1] * h[1:]**2)))
    terminal = w[-1] * (S[-1] - K[-1])
    residual = S[0] + weight @ tau - K_mean - elevation - terminal
    balance = L[-1] - L[0] - dt * (tau - m * G * b[:-1]).sum()
    return dict(
        S_Nms=S[0], L_Nms=L[0], min_h_m=h.min(), min_K_Nms=K.min(),
        wheel_Nms=wheel, front_Nms=front, rear_Nms=rear, other_Nms=other,
        positive_Nms=weight @ np.maximum(tau, 0), K_mean_Nms=K_mean,
        elevation_Nms=elevation, terminal_Nms=terminal, residual_Nms=residual,
        balance_Nms=balance,
    )


def evaluate(samples):
    """Event-aligned retrospective sensitivity cases, never a release trigger."""
    if not np.all(np.isfinite(samples.view(np.float64))):
        raise ValueError("Non-finite samples")
    for (seed, step, command), rows in groupby(samples, lambda x: (x["seed"], x["step"], x["command_s"])):
        group = np.array(list(rows))
        if (not np.array_equal(group["tick"], np.arange(len(group))-50)
                or len(group) < 52 or np.ptp(group["mass_kg"]) or np.ptp(group["retreat"])):
            raise ValueError("Broken or incomplete command window")
        crossings = np.flatnonzero(group["x_m"] >= 0)
        end = int(crossings[0]) if len(crossings) else len(group)-1
        starts = {"lead100": 0, "command": 50}
        off = np.flatnonzero(group["rear_N"][50:end] < 1.)
        if len(off):
            starts["unloaded"] = int(50 + off[0])
        for stage, start in starts.items():
            segment = group[start:end+1]
            p = segment[0]
            floor = p["h_m"]
            state = (p["mass_kg"], -p["x_m"], p["h_m"], p["vx_m_s"], p["vz_m_s"], p["K_Nms"])
            envelope = dict(floor=floor, k_min=0., deadline=.300, speed=.25)
            low, high = assistance_range(*state, **envelope, db=.005, dvx=.03, dvz=.03, dK=.10)
            need, _ = assistance_range(*state, **envelope)
            yield dict(
                seed=int(seed), step=int(step), command_s=command, retreat=int(p["retreat"]),
                stage=stage, offset_ms=int(p["tick"]*2), crossed=int(len(crossings)>0),
                duration_ms=(end-start)*2, max_com_mm=1e3*group["x_m"].max(),
                max_axle_mm=1e3*group["axle_x_m"].max(), final_vx_m_s=segment[-1]["vx_m_s"],
                floor_m=floor, need_Nms=need, low_Nms=low, high_Nms=high, **audit(segment, floor),
            )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path, help="centroidal samples from stair_viability_replay.py")
    parser.add_argument("output", type=Path, help="one CSV row per lift and start time")
    args = parser.parse_args()
    with gzip.open(args.samples, "rt") as file:
        data = np.genfromtxt(file, names=True, delimiter=",")
    rows = list(evaluate(data))
    if not rows:
        parser.error("No lift samples found")
    with args.output.open("x", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
