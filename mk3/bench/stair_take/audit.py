"""Reproduce the controls and the campus trajectory and locate every loaded contact."""

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import capture
import numpy as np
from prepare import DT, MK3, activate, need, sha, write


def verify_commands(raw, screen):
    c = capture.driver(raw["first"], screen)
    looks = iter(raw["views"])
    seen = 0
    command = raw["command"]
    lag = int(screen["errors"][4])
    delayed = raw["delayed"]
    need(
        np.array_equal(command[:-lag], delayed[lag:]) and not delayed[:lag].any(),
        "delay mismatch",
    )
    for k, row in enumerate(raw["packet"]):
        if c.wants_view:
            look = next(looks, None)
            need(
                look is not None and (look[0], look[1]) == (k, c.i),
                "view time or riser mismatch",
            )
            c.look(*look[2:])
            seen += 1
        u = c.step(capture.state(row))
        need(np.array_equal(u, command[k]), f"changed command {k}")
        need(
            np.array_equal(c.mem, raw["phase"][k])
            and np.array_equal(c.s, raw["estimate"][k]),
            f"changed phase {k}",
        )
    need(
        next(looks, None) is None and c.done and not c.refused and not c.gave_up,
        "incomplete control replay",
    )
    return {
        "commands": len(command),
        "views": seen,
        "delay_ms": 1000 * lag * DT,
        "max_output_change_Nm": 0.0,
    }


def longest(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return float((edges[1::2] - edges[::2]).max(initial=0) * DT)


def surface(points, geom):
    """Signed distance to the nominal box or nosing cylinder of campus.geoms()."""
    d = points - np.array(geom["pos"])
    size = np.array(geom["size"])
    if geom["type"] == "box":
        u = np.abs(d) - size
    else:
        need(geom["type"] == "cylinder", "unknown stair primitive")
        u = np.column_stack((np.hypot(d[:, 0], d[:, 2]), np.abs(d[:, 1]))) - size
    return np.linalg.norm(np.maximum(u, 0.0), axis=1) + np.minimum(u.max(axis=1), 0.0)


def support(raw, rec, out):
    geoms = {g["name"]: g for g in rec["geoms"]}
    names = raw["names"]
    phase = raw["phase"]
    points = raw["contact"]
    points = points[points[:, 13] > 0]
    need(len(points) > 0, "no supports")
    terrain = points[:, 2].astype(int)
    actor = points[:, 1].astype(int)
    normal = points[:, 7:10]
    need(
        np.allclose(np.linalg.norm(normal, axis=1), 1.0, atol=1.0e-7, rtol=0),
        "invalid normals",
    )
    need(
        np.allclose(
            np.sum(normal * points[:, 10:13], axis=1),
            points[:, 13],
            atol=1.0e-7,
            rtol=0,
        ),
        "normal force mismatch",
    )
    on_world = points[:, 4:7] - 0.5 * points[:, 3, None] * normal
    pads = ["wheelL", "wheelR", "tipF", "tipFi", "tipR", "tipRi"]
    loads = np.zeros((len(phase), len(pads)))
    for i, name in enumerate(pads):
        mask = names[actor] == name
        expected = (
            min(rec["info"]["friction"], 0.85) if i >= 2 else rec["info"]["friction"]
        )
        need(
            np.allclose(points[mask, 14], expected, atol=1e-8, rtol=0),
            "different contact friction",
        )
        np.add.at(loads[:, i], points[mask, 0].astype(int), points[mask, 13])
    rows = []
    for i in np.unique(terrain):
        name = str(names[i])
        if not name.startswith("stair"):
            need(name.startswith(("pave", "square")), f"unexpected object {name}")
            continue
        need(name in geoms and name[5].isdigit(), "unexpected sidewall")
        idx = np.flatnonzero(terrain == i)
        depth = surface(on_world[idx], geoms[name])
        rows.append(
            [name, len(idx), float(abs(depth).max()), float(points[idx, 13].max())]
        )
    need(rows, "no stair contacts")
    profile = []
    wheels = loads[:, 0] + loads[:, 1]
    front = loads[:, 2] + loads[:, 3]
    rear = loads[:, 4] + loads[:, 5]
    for j in range(7):
        relevant = [i for i in np.unique(terrain) if names[i].startswith(f"stair{j}")]
        hit = np.isin(terrain, relevant) & np.isin(names[actor], pads[:2])
        need(hit.any(), f"missing wheel load on riser {j + 1}")
        ids = points[hit, 0].astype(int)
        crossing = (phase[:, 1] == j + 1) & (phase[:, 0] == 1) & (phase[:, 12] == 0)
        dual = crossing & (phase[:, 2] == 2) & (phase[:, 3] == 2)
        need(crossing.any(), f"missing crossing {j + 1}")
        profile.append(
            {
                "step": j + 1,
                "cross_s": [float(v * DT) for v in np.flatnonzero(crossing)[[0, -1]]],
                "tyre_contact_s": [float(ids.min() * DT), float(ids.max() * DT)],
                "dual_s": float(dual.sum() * DT),
                "front_unloaded_dual_s": longest(dual & (front <= 0)),
                "front_unloaded_cross_s": longest(crossing & (front <= 0)),
                "rear_unloaded_cross_s": longest(crossing & (rear <= 0)),
                "both_wheels_unloaded_s": longest(crossing & (wheels <= 0)),
                "all_unloaded_s": longest(crossing & (front + rear + wheels <= 0)),
                "peak_edge_N": float(raw["edge"][crossing].max()),
            }
        )
    np.savetxt(
        out / "supports.csv",
        np.column_stack(
            [np.arange(len(phase)) * DT, phase[:, [1, 0, 2, 3, 12]], loads]
        ),
        fmt="%.9g",
        delimiter=",",
        header="time_s,riser,cross,front,rear,retreat," + ",".join(pads),
    )
    return {
        "contacts": len(points),
        "primitives": sorted(rows),
        "steps": profile,
        "max_primitive_error_mm": 1000 * max(row[2] for row in rows),
    }


def verify(folder, out):
    manifest = activate(folder)
    import filmspec as fs
    import layout as L
    import steps
    import unseen

    checks = json.loads((out / "checksums.json").read_text())
    need(
        checks == {n: sha(out / n) for n in ("stairs.json", "raw.npz")},
        "broken raw file binding",
    )
    rec = json.loads((out / "stairs.json").read_text())
    info = rec["info"]
    seed = info["seed"]
    path = folder / f"screen-{seed}.json"
    screen = json.loads(path.read_text())
    need(
        sha(path) == info["screen_sha256"] and info["raw_sha256"] == checks["raw.npz"],
        "wrong proof",
    )
    need(
        info["capture_sha256"] == sha(Path(capture.__file__))
        and info["prepare_sha256"]
        == sha(Path(capture.__file__).with_name("prepare.py")),
        "changed harness",
    )
    with np.load(out / "raw.npz", allow_pickle=False) as data:
        raw = {n: data[n] for n in data.files}
    need(
        raw["dt"] == DT
        and raw["phase"].shape[1] == manifest["mem"]
        and capture.CHANNELS == raw["channels"].tolist(),
        "channel mismatch",
    )
    need(
        all(
            np.isfinite(v).all()
            for n, v in raw.items()
            if n not in ("views", "names", "channels")
        ),
        "nonfinite data",
    )
    need(
        info["end"] == "completed"
        and info["steps"] == 7
        and raw["final_qpos"][0] > L.X_SQ + 0.9,
        "incomplete ascent",
    )
    command = verify_commands(raw, screen)
    contacts = support(raw, rec, out)
    times = np.asarray(rec["t"])
    qpos = np.vstack([raw["qpos"], raw["final_qpos"]])
    recorded = np.asarray(rec["bodies"]["base"]).reshape(-1, 7)
    idx = np.rint(times / DT).astype(int)
    need(np.allclose(times, idx * DT, atol=1e-9, rtol=0), "outside simulator grid")
    error = np.abs(recorded - qpos[idx, :7]).max(axis=0)
    need(
        (error[:3] <= 5.001e-6).all() and (error[3:] <= 5.001e-7).all(), "pose mismatch"
    )
    need(
        rec["forces"]["samples"] == len(qpos) - 1 and not rec["control"],
        "incomplete Recorder data",
    )
    fs.REC = str(out)
    r = fs.rec("stairs")
    path = folder / "driver"
    shot = {
        "scene": "campus",
        "id": "stairs",
        "rec": "stairs",
        "driver": os.path.relpath(path, MK3),
        "speed": 1.0,
        "n": 240,
        "dur": 10.0,
        "from": math.floor((times[-1] - 0.5) * 24) / 24 - 10.0,
        "claim": {"climbed": {"last": [0.88, 0.92]}, "step": {"most": [0.12, 0.14]}},
    }
    why = [fs.other_driver(shot, r), fs.load_limits(r), fs.claims(shot, r)]
    why.extend(
        [f"trajectory {n}: {v}" for n, v, limit, _ in steps.recording(r) if v > limit]
    )
    if rec["scrapes"] or unseen.touches(shot, r):
        why.append("body scrape or forbidden contact")
    for name, value in rec["touch"].items():
        if not name.startswith(("wheel", "cap")) and value[2] > (
            fs.TIP_GIVES if name.startswith("tip") else 0.001
        ):
            why.append(f"excessive overlap {name} {value[2]}")
    if (
        fs.solids(r["geoms"])
        not in json.loads(Path(fs.SCENES).read_text())["campus"]["solids"]
    ):
        why.append("campus solids mismatch")
    if contacts["max_primitive_error_mm"] > 1.0:
        why.append("contact surface residual exceeds 1 mm")
    report = {
        "seed": seed,
        "replay": command,
        "max_pose_error": error.tolist(),
        "support": contacts,
        "solids": fs.solids(r["geoms"]),
        "duration_s": info["elapsed_s"],
        "energy_J": float(raw["energy"][-1]),
        "max_torque_Nm": np.abs(raw["torque"]).max(axis=0).tolist(),
        "window_s": [shot["from"], shot["from"] + 10],
        "climbed_m": float(fs.quantities(shot, r)["climbed"][-1]),
        "issues": [w for w in why if w],
        "source": checks,
    }
    print(json.dumps(report, indent=2), flush=True)
    with tempfile.TemporaryDirectory() as tmp:
        target = Path(tmp) / "repeat"
        subprocess.run(
            [
                sys.executable,
                str(Path(capture.__file__).resolve()),
                str(folder),
                str(seed),
                str(target),
            ],
            check=True,
        )
        need(
            checks == json.loads((target / "checksums.json").read_text()),
            "full dynamics or contacts changed",
        )
    report["dynamics_replay"] = (
        "byte-identical recording, sensor, actuator and contact archives"
    )
    write(out / "audit.json", report)
    need(not report["issues"], "diagnostic take only")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    verify(args.directory.resolve(), args.output.resolve())
