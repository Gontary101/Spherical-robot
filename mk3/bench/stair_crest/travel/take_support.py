"""Cross-check a completed 33001 campus replay against signed vertical support."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "stair_take"))
from prepare import DT, activate, need, sha


def spans(mask):
    """Return half-open intervals in simulator ticks."""
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return edges.reshape(-1, 2)


def longest_ms(mask):
    return int(np.diff(spans(mask), axis=1).max(initial=0)) * 2


def upward(raw):
    """Sum force on the robot in world z. This includes tangential components."""
    loads = np.zeros((len(raw["phase"]), 3))
    points = raw["contact"]
    actors = raw["names"][points[:, 1].astype(int)]
    groups = (("wheelL", "wheelR"), ("tipF", "tipFi"), ("tipR", "tipRi"))
    for j, pair in enumerate(groups):
        contact = np.isin(actors, pair)
        np.add.at(loads[:, j], points[contact, 0].astype(int), points[contact, 12])
    return loads


def phase_evidence(raw, load):
    m = raw["phase"]
    wheels, front, rear = load.T
    active = (m[:, 0] == 1) & (m[:, 12] == 0) & (m[:, 32] == 0)
    no_force = np.all(load <= 0, axis=1)
    steps = []
    for i in range(1, 8):
        crossing = active & (m[:, 1] == i)
        dual = crossing & (m[:, 2] == 2) & (m[:, 3] == 2)
        need(dual.any(), f"missing support command for riser {i}")
        steps.append(
            {
                "riser": i,
                "first_crossing_s": float(np.flatnonzero(crossing)[0] * DT),
                "dual_no_front_ms": longest_ms(dual & (front <= 0)),
                "no_wheels_ms": longest_ms(crossing & (wheels <= 0)),
                "no_support_ms": longest_ms(crossing & no_force),
                "min_total_upward_N": float(load[crossing].sum(axis=1).min()),
            }
        )
    # This take has no retries on the last riser. Keep the report specific
    # to its uninterrupted hand-off, and reject incompatible trajectories.
    need(
        len(spans(crossing)) == len(spans(dual)) == 1,
        "expected a single final crossing",
    )
    start, release = spans(dual)[0]
    end = spans(crossing)[0, 1]
    need(release < end and m[release, 3] == 0, "missing rear release")
    need(
        m[start, 111] == 0 and m[release, 111] == DT,
        "stale history on entry or release",
    )
    s = raw["estimate"][release]
    angle = m[release, 14]
    slip = 0.2945 * (0.5 * (s[16] + s[17]) - s[7]) - (
        s[3] * np.cos(angle) + s[5] * np.sin(angle)
    )
    need(
        abs(m[release, 112] - np.clip((slip - 0.18) / 0.10, 0, 1)) < 1e-10,
        "stale slip latch",
    )

    def endpoint(mask):
        indices = np.flatnonzero(mask[start:end])
        return int(2 * (start + indices[-1] + 1 - release)) if len(indices) else None

    return {
        "no_upward_support_s": (spans(no_force) * DT).tolist(),
        "steps": steps,
        "final": {
            "release_s": float(release * DT),
            "wheel_force_N": float(wheels[release]),
            "front_end_ms": endpoint(front > 0),
            "rear_end_ms": endpoint(rear > 0),
            "sustained_wheel_start_ms": endpoint(wheels <= 0),
            "min_force_first_100ms_N": float(
                load[release : min(end, release + 50)].sum(axis=1).min()
            ),
            "slip_m_s": float(slip),
        },
    }


def score_excerpt(folder, take, load):
    """The selected excerpt starts earlier than the default campus audit cut."""
    import filmspec as fs
    import unseen

    fs.REC = str(take)
    rec = fs.rec("stairs")
    shot = {
        "scene": "campus",
        "id": "stairs",
        "rec": "stairs",
        "driver": str(folder / "driver"),
        "speed": 1.0,
        "n": 240,
        "dur": 10.0,
        "from": 19.0,
        "claim": {"climbed": {"last": [0.88, 0.92]}, "step": {"most": [0.12, 0.14]}},
    }
    need(rec["t"][-1] >= 29.0, "short recording")
    for problem in (
        fs.other_driver(shot, rec),
        fs.load_limits(rec),
        fs.claims(shot, rec),
        unseen.touches(shot, rec),
    ):
        need(not problem, str(problem))
    q = fs.quantities(shot, rec)
    in_shot = load[round(19.0 / DT) : round(29.0 / DT)]
    return {
        "window_s": [19.0, 29.0],
        "frames": 240,
        "max_step_m": float(q["step"].max()),
        "climbed_last_frame_m": float(q["climbed"][-1]),
        "min_total_upward_N": float(in_shot.sum(axis=1).min()),
    }


def evaluate(folder, take):
    activate(folder)
    import campus
    import mujoco

    rec = json.loads((take / "stairs.json").read_text())
    audit = json.loads((take / "audit.json").read_text())
    need(
        audit["seed"] == 33001
        and not audit["issues"]
        and audit["dynamics_replay"].startswith("byte-identical"),
        "complete campus audit required",
    )
    need(
        audit["source"]
        == {name: sha(take / name) for name in ("stairs.json", "raw.npz")},
        "take differs from audit",
    )
    need(
        rec["info"]["manifest_sha256"] == sha(folder / "manifest.json"),
        "pilot mismatch",
    )
    with np.load(take / "raw.npz", allow_pickle=False) as data:
        raw = {
            name: data[name]
            for name in (
                "phase",
                "contact",
                "names",
                "estimate",
                "qpos",
                "final_qpos",
                "dt",
            )
        }
    need(raw["dt"] == DT == 0.002, "expected one two-millisecond interval per sample")
    load = upward(raw)
    result = phase_evidence(raw, load)
    result["excerpt"] = score_excerpt(folder, take, load)
    result["total_force_below_10N_s"] = (spans(load.sum(axis=1) < 10.0) * DT).tolist()
    result["source"] = audit["source"]
    robot = campus.robot(campus.geoms(), mu=rec["info"]["friction"])
    model = robot.m
    need(
        raw["names"].tolist() == [model.geom(i).name for i in range(model.ngeom)],
        "contact labels changed",
    )
    result["stops_mrad"] = {}
    for key in ("armF", "armR"):
        joint = model.joint(key)
        j = int(joint.qposadr[0])
        q = np.r_[raw["qpos"][:, j], raw["final_qpos"][j]]
        lo, hi = joint.range
        result["stops_mrad"][key] = {
            "lower": float(1000 * (q.min() - lo)),
            "upper": float(1000 * (hi - q.max())),
        }
    # Measure distance over the actual two rollers and top surfaces.
    # This is a geometric check separate from the vertical force test.
    state = raw["phase"]
    dual = (
        (state[:, 0] == 1)
        & (state[:, 1] == 7)
        & (state[:, 2] == 2)
        & (state[:, 3] == 2)
        & (state[:, 12] == 0)
        & (state[:, 32] == 0)
    )
    surfaces = [
        i
        for i, name in enumerate(raw["names"])
        if name.startswith(("stair5", "stair6", "square"))
        and abs(model.geom_pos[i, 1] + 1.3) < 1.9 + model.geom_size[i, 1]
        and abs(model.geom_pos[i, 0] - 9.5) < 2 + model.geom_size[i, 0]
    ]
    gaps = []
    for i in np.flatnonzero(dual):
        robot.d.qpos[:] = raw["qpos"][i]
        mujoco.mj_fwdPosition(model, robot.d)
        gaps.append(
            min(
                mujoco.mj_geomDistance(
                    model, robot.d, robot.gid[tip], surface, 2.0, None
                )
                for tip in ("tipF", "tipFi")
                for surface in surfaces
            )
        )
    need(max(gaps) < 2.0, "distance search truncated")
    result["final"]["dual_max_front_gap_mm"] = max(0.0, 1000 * max(gaps))
    result["final"]["dual_front_clear_ms"] = longest_ms(np.array(gaps) > 0.0)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("take", type=Path)
    args = parser.parse_args()
    print(
        json.dumps(
            evaluate(args.work.resolve(), args.take.resolve()),
            allow_nan=False,
            indent=2,
        )
    )
