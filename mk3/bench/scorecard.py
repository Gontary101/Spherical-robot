"""Scorecard Mk2 -> Mk3: every front with its measured ratio, the ones that got worse too.

Each Mk3 number comes from a file that a check or benchmark wrote (mk3/out/score_*.json: {key: value}); nothing is typed in
here for Mk3, and a front without a result prints as "not measured". Mk2 numbers are the results published in this repository.

    python mk3/bench/scorecard.py          # table on screen and docs/13_mk3_scorecard.md
"""
import glob
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# key, front, unit, which way is better, Mk2 value, what sets the limit (why a ratio cannot be larger)
FRONTS = [
    ("Build", None),
    ("mass_kg", "Mass", "kg", "low", 52.7, "four 1.42 kg actuators, battery, tread"),
    ("width_mm", "Width", "mm", "low", 790, "stance needed to stand up by itself"),
    ("parts", "Pieces to assemble, screws included", "", "low", 659, ""),
    ("made_parts", "Pieces made to drawing", "", "low", 157, ""),
    ("fasteners", "Fasteners", "", "low", 411, ""),
    ("drawings", "Drawings", "", "low", 46, ""),
    ("interferences", "Interferences in the build CAD", "", "low", 0, "already zero"),
    ("Driving", None),
    ("stop2_m", "Stopping distance from 2 m/s", "m", "low", 1.49, "tyre friction: v²/(2 µ g) = 0.23 m at µ 0.9"),
    ("surge_mps", "Surge the wrong way after a stop command", "m/s", "low", 0.53, ""),
    ("creep_m", "Creep after standing still", "m", "low", 0.255, ""),
    ("turn_drift8_m", "Drift while turning in place on 8°", "m", "low", 0.31, ""),
    ("grade_deg", "Steepest grade climbed", "°", "high", 14, "tyre friction: atan µ = 42° at µ 0.9"),
    ("step_mm", "Highest kerb climbed", "mm", "high", 8, "arm length"),
    ("stairs_to_end_pct", "Climbs of a 7-step staircase of 128.6 / 320 mm that get to the end", "%", "high", None, "not proven: 0 falls wanted, see the next row"),
    ("stairs_falls", "Falls in 500 such climbs", "", "low", None, "a roll-back over several steps"),
    ("stairs", "Steps of a 170 / 290 mm staircase climbed", "", "high", 0, "steeper than what the climber was made for"),
    ("top_speed_mps", "Top speed", "m/s", "high", 8.5, "actuator speed at 48 V"),
    ("yaw_dps", "Turning in place", "°/s", "high", 176, "lift-off of the inner wheel"),
    ("wh_per_km", "Energy at walking speed", "Wh/km", "low", 16, "rolling resistance, computer and sensors"),
    ("range_km", "Range at walking speed", "km", "high", 23, "battery mass"),
    ("righting", "Upright by itself after a random fall, motors off", "of 100", "high", None, ""),
    ("Autonomy", None),
    ("nav_ok", "Missions completed, unseen worlds", "%", "high", 97.6, "100 %"),
    ("nav_collisions", "Collisions per 416 missions", "", "low", 3, ""),
    ("nav_timeouts", "Time-outs per 416 missions", "", "low", 10, ""),
]


def ratio(a, b, better):
    """Improvement of b (Mk3) over a (Mk2) as text."""
    if a is None:
        return "not measured on Mk2"
    if a == b:
        return "same"
    if better == "low":
        a, b = b, a
    if a == 0:
        return "from impossible" if better == "high" else "to none"
    if b == 0:
        return "**worse: Mk2 had none**" if better == "low" else "**lost**"
    k = b / a
    return f"{k:.3g} × better" if k > 1 else f"**{1 / k:.3g} × worse**"


def main():
    got = {}
    for f in sorted(glob.glob(os.path.join(ROOT, "mk3", "out", "score_*.json"))):
        for k, v in json.load(open(f)).items():
            got[k] = (v, os.path.basename(f))
    known = {f[0] for f in FRONTS}
    L = ["# Scorecard: Mk2 to Mk3", "", "Written by `mk3/bench/scorecard.py` from result files. Mk2 and Mk3 numbers are both simulated, on models with the masses of",
         "their build CAD. Neither robot has been built.", "", "| front | Mk2 | Mk3 | change | what limits it |", "|---|---|---|---|---|"]
    fmt = lambda v, u: "not measured" if v is None else f"{v:g}{'' if u in ('', '°', '°/s') else ' '}{u}"
    for f in FRONTS:
        if f[1] is None:
            L.append(f"| **{f[0]}** | | | | |")
            continue
        k, name, u, better, a, why = f
        b = got.get(k, (None,))[0]
        L.append(f"| {name} | {fmt(a, u)} | {fmt(b, u)} | {'' if b is None else ratio(a, b, better)} | {why} |")
    open(os.path.join(ROOT, "docs", "13_mk3_scorecard.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))
    if set(got) - known:
        print("not in the table:", sorted(set(got) - known))


if __name__ == "__main__":
    main()
