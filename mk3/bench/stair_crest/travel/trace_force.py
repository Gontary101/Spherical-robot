"""Reconstruct the physical support and nominal geometry of one unloaded interval."""

import math

import numpy as np


def example(scan, original):
    long = max(scan["traces"], key=lambda t: t["stop"] - t["start"])
    a, z = long["start"], long["stop"]
    all_samples = np.array(long["samples"])
    samples = all_samples[(all_samples[:, 0] >= a) & (all_samples[:, 0] < z)]
    assert np.array_equal(samples[:, 0], np.arange(a, z))
    assert np.all(samples[:, 2] <= 0.0) and np.all(samples[:, 15] == 1.0)
    assert np.allclose(samples[:, 1:4].sum(axis=1), samples[:, 4])
    assert np.allclose(all_samples[:, 5:9].sum(axis=1), all_samples[:, 9])
    (before,) = all_samples[all_samples[:, 0] == a - 1]
    (after,) = all_samples[all_samples[:, 0] == z]
    peak = samples[np.argmax(samples[:, 9])]

    # Resolve the elevation change between the prior sample and gap maximum.
    # Average the two evaluation orders of pitch and joint angle.
    def terms(row):
        h, p, q, rim = row[5], row[10], row[11], row[8]
        # Select the larger lever to avoid division by sin(p) near level.
        pivot = 0.185 * math.sin(p)
        projected = height(p, q) - pivot
        c = row[6] / pivot if abs(pivot) > abs(projected) else row[7] / projected
        return h, p, q, rim, c

    def height(p, q):
        angle = math.radians(154.4)
        return (
            0.185 * math.sin(p)
            + round(0.4 * math.cos(angle), 5) * math.sin(p - q)
            + round(0.4 * math.sin(angle), 5) * math.cos(p - q)
        )

    h0, p0, q0, r0, c0 = terms(before)
    h1, p1, q1, r1, c1 = terms(peak)

    def mean(a, b):
        return 0.5 * (a + b)

    contrib = {
        "axle": h1 - h0,
        "pitch": mean(c0, c1)
        * mean(height(p1, q0) - height(p0, q0), height(p1, q1) - height(p0, q1)),
        "link": mean(c0, c1)
        * mean(height(p0, q1) - height(p0, q0), height(p1, q1) - height(p1, q0)),
        "roll": r1 - r0 + (c1 - c0) * mean(height(p0, q0), height(p1, q1)),
    }
    assert abs(sum(contrib.values()) + before[9] - peak[9]) < 1e-10

    def desc(x):
        return {"minimum": x.min(), "mean": x.mean(), "maximum": x.max()}

    duration = 0.002 * len(samples)
    m = scan["mass_kg"]
    # Traces include four samples on each side. The absence can outlast
    # the dual command, so record whether both ends were observed.
    preceding = all_samples[(all_samples[:, 0] < a) & (all_samples[:, 2] > 0)]
    following = all_samples[(all_samples[:, 0] >= z) & (all_samples[:, 2] > 0)]
    left = int(preceding[-1, 0] + 1 if len(preceding) else all_samples[0, 0])
    right = int(following[0, 0] if len(following) else all_samples[-1, 0] + 1)
    out = {
        "tag": f"{scan['label']}/{scan['seed']}",
        "window_s": [a * 0.002, z * 0.002],
        "duration_ms": 2 * len(samples),
        "peak_time_s": peak[0] * 0.002,
        "dual_no_front_ms": original["audit"]["dual_no_front_ms"],
        "releases_s": [x["command_s"] for x in original["audit"]["transfers"]],
        "longer_window_s": [left * 0.002, right * 0.002],
        "observed_front_absence_ms": 2 * (right - left),
        "left_censored": not len(preceding),
        "right_censored": not len(following),
        "next_front_N": float(following[0, 2]) if len(following) else None,
        "delay_ms": scan["delay_ms"],
        "weight_N": m * 9.81,
        "front_N_before_and_after": [before[2], after[2]],
        "load_N": {
            k: desc(samples[:, i])
            for i, k in enumerate(["wheels", "front", "rear", "sum"], 1)
        },
        "impulse_Ns": {
            k: 0.002 * sum(samples[:, i])
            for i, k in enumerate(["wheels", "front", "rear", "sum"], 1)
        },
        "weight_impulse_Ns": m * 9.81 * duration,
        "net_vertical_impulse_Ns": duration * (samples[:, 4].mean() - m * 9.81),
        "before_peak_after_clearance_mm": [1000 * r[9] for r in (before, peak, after)],
        "clear_ms": 2 * int((samples[:, 9] > 0.0).sum()),
        "changes_to_peak_mm": {k: 1000 * v for k, v in contrib.items()},
        "front_effort_Nm": desc(samples[:, 13]),
        "front_velocity_rad_s": desc(samples[:, 12]),
        "front_delta_mrad": 1e3 * (q1 - q0),
        "pitch_delta_mrad": 1e3 * (p1 - p0),
    }
    return out
