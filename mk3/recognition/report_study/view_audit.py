"""Exploratory geometry diagnostic after the pilot. Does not change the frozen decision."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import ball_report as gate
import capture


def angular_margin(a, x, y, radius, alpha):
    """Minimum of cross*cos(alpha)-dot*sin(alpha) over a disk in the chord frame.

    Lenses at (-a,0), (a,0). Cross means the absolute 2-D cross product.
    A nonnegative answer certifies angle >= alpha for the whole disk when
    neither lens is inside. Alpha is in radians, strictly between 0 and pi.
    """
    s, c = math.sin(alpha), math.cos(alpha)
    answer = math.inf
    # In each half-plane orient y toward the interior. On the circular arc,
    # the quadratic reduces to a constant and a linear form in cos and sin.
    for q in (y, -y):
        if q < -radius:
            continue
        length = math.hypot(x * s, q * s - a * c)
        if length == 0.0 or q + radius * (q * s - a * c) / length >= 0.0:
            minimum = (
                2 * a * q * c - (x * x + q * q + radius * radius - a * a) * s - 2 * radius * length
            )
        else:
            # The unconstrained extremum lies outside this half-plane.
            # Only the endpoints of the arc remain as candidates.
            far = abs(x) + math.sqrt(max(0.0, radius * radius - q * q))
            minimum = (a * a - far * far) * s
        answer = min(answer, minimum)
    return answer


def disk_minimum(lens1, lens2, centre, radius=gate.RADIUS):
    """Infimum of the angular separation in degrees. Return zero at a singularity."""
    if not math.isfinite(radius) or radius < 0.0:
        raise ValueError("invalid radius")
    d = math.dist(lens1, lens2)
    if d == 0.0 or min(math.dist(centre, p) for p in (lens1, lens2)) <= radius:
        return 0.0
    u, v = ((b - a) / d for a, b in zip(lens1, lens2, strict=True))
    dx, dy = (p - (a + b) / 2 for a, b, p in zip(lens1, lens2, centre, strict=True))
    x, y = dx * u + dy * v, dy * u - dx * v
    lo, hi = 0.0, math.pi
    for _ in range(50):
        alpha = (lo + hi) / 2
        if angular_margin(d / 2, x, y, radius, alpha) >= 0.0:
            lo = alpha
        else:
            hi = alpha
    return math.degrees(lo)


def lens_budget(angle_deg, lens1, lens2, centre):
    """Sufficient equal radius of independent lens-position errors for 5 degrees."""
    margin = math.radians(angle_deg - gate.MIN_ANGLE)
    distances = [math.dist(centre, lens) - gate.RADIUS for lens in (lens1, lens2)]
    if min(distances) <= 0.0 or margin < 0.0:
        return None
    lo, hi = 0.0, min(distances)
    for _ in range(50):
        mid = (lo + hi) / 2
        if sum(math.asin(mid / d) for d in distances) <= margin:
            lo = mid
        else:
            hi = mid
    return lo


def probe(window):
    """Keep terminal checks and admissible exposure pairs fixed."""
    frozen = gate.decide(window)
    if frozen.reason not in ("report", "insufficient_parallax"):
        return {"frozen": frozen.reason, "pair_count": 0}
    pictures = gate.frames(window["pictures"], window["anchors"][0], window["now"])
    previous, current = (matches[0] for _, matches in pictures[-2:])
    pairs = []
    for stamp, matches in pictures[:-2]:
        if (
            stamp < window["start"] - gate.EPS
            or window["now"] - stamp > 6.0 + gate.EPS
            or len(matches) != 1
            or not matches[0].eligible()
        ):
            continue
        early = matches[0]
        if max(math.dist(early.at, h.at) for h in (current, previous)) > gate.PAIR_RADIUS:
            continue
        baseline = math.dist(early.axle, current.axle)
        if baseline < gate.MIN_BASELINE:
            continue
        args = early.lens, current.lens, current.at
        angle = disk_minimum(*args)
        pairs.append(
            {
                "time": stamp,
                "baseline_m": baseline,
                "nominal_deg": gate.angle_bound(*args, 0.0),
                "triangle_deg": gate.angle_bound(*args),
                "disk_deg": angle,
                "sufficient_lens_radius_m": lens_budget(angle, *args),
            }
        )
    if not pairs or any(
        p["triangle_deg"] > p["disk_deg"] + 1e-7 or p["disk_deg"] > p["nominal_deg"] + 1e-7
        for p in pairs
    ):
        raise ValueError("angle audit mismatch")
    if frozen.report != any(p["triangle_deg"] >= gate.MIN_ANGLE for p in pairs):
        raise ValueError("different admissible pairs")
    passes = any(p["disk_deg"] >= gate.MIN_ANGLE for p in pairs)
    return {
        "frozen": frozen.reason,
        "pair_count": len(pairs),
        "pairs": pairs,
        "best": max(pairs, key=lambda p: p["disk_deg"]),
        "terminal_scores": [previous.score, current.score],
        "passes_disk": passes,
        "exploratory_xy": gate.mapped(window["final"], current.at) if passes else None,
    }


def run(folder):
    result = []
    for seed in capture.DEV_SEEDS:
        path = folder / f"day{seed}.json"
        data = json.loads(path.read_bytes())
        if data["seed"] != seed or data["horizon"] != capture.HORIZON:
            raise ValueError("unknown prefix")
        records = [probe(w) for w in data["windows"]]
        for record in records:
            if record.get("passes_disk"):
                record["exploratory_error_m"] = math.dist(
                    record["exploratory_xy"], data["evaluation_only"]["at"]
                )
        result.append(
            {
                "seed": seed,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "attempts": records,
            }
        )
    return {"scope": "post hoc diagnostic only, original policy unchanged", "runs": result}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    report = run(a.folder)
    with a.out.open("x") as out:
        json.dump(report, out, allow_nan=False, indent=2)
        out.write("\n")
