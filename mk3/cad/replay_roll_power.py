"""Re-integrate the complete rolling take in closed loop at its minimum bus voltage."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np


def repeat(mk3, source, output):
    sys.path.insert(0, str(mk3 / "bench/rolling"))
    import take
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import audit_power

    need = take.require
    take.snapshot(source / "candidate")
    rec = json.loads((source / "rolling.json").read_text())
    info = rec["info"]
    inputs = take.sources()
    checksums = json.loads((source / "checksums.json").read_text())
    for name in ("rolling.json", "raw.npz"):
        need(checksums[name] == take.digest(source / name), "changed " + name)
    need(info["source_sha256"] == inputs and info["raw_sha256"] == checksums["raw.npz"], "source changed")
    with np.load(source / "raw.npz", allow_pickle=False) as archive:
        z = {k: archive[k] for k in archive.files}
    need(np.array_equal(z["command"], z["applied"]), "nominal clipping")
    check = audit_power.screen(*audit_power.trace(z))
    need(check["samples"] == 26000 and not check["final_post_speed_missing"], "incomplete run")

    G, r, boxes, names, free = take.scene()
    r.vbus = check["minimum_V"]
    m, d = r.m, r.d
    need(r.mass == info["kg"] and free == info["street_lane"][3], "changed setup")
    need(m.opt.timestep == take.drive.DT == .002, "sampling time")
    need(np.array_equal(boxes, z["boxes"]) and np.array_equal(names, z["names"]), "changed obstacle")
    index = {r.gid[g]: i for i, g in enumerate(take.WHEELS + take.TIPS)}
    root = m.body_rootid[m.geom_bodyid] == r.bid["base"]
    tips = [r.gid[g] for g in take.TIPS]
    street = m.geom("street").id
    shaft = [r.jv[g] for g in take.MOTORS]
    joint = [r.jq[g] for g in take.MOTORS]
    bodies = np.asarray(sorted({m.body(g["body"]).id for g in G if g.get("dyn")}))
    anchor, axes = d.xpos[bodies].copy(), d.xmat[bodies].copy()
    radius = np.array([max(np.linalg.norm(m.geom_pos[i]) + m.geom_rbound[i]
                           for i in np.flatnonzero(m.geom_bodyid == b)) for b in bodies])
    out = take.record.Recorder(r, G, info=info)
    out.tick(mast=r.mast)
    sensor = take.model.Sensors(r, info["seed"])
    driver = take.drive.Driver()
    n = round(take.drive.DURATION / take.drive.DT)
    need(n == 26000 and not d.qvel.any(), "not the full release from rest")

    def same(k, value):
        if not np.array_equal(z[k][i], value):
            raise ValueError(f"{k} differs at sample {i}")

    for i in range(n):
        need(not d.xfrc_applied.any() and not d.qfrc_applied.any(), "external intervention")
        packet = take.drive.packet(sensor.read())
        tau = driver.step(packet)
        same("imu", packet)
        same("observed", driver.observed)
        same("reference", driver.reference)
        same("command", tau)
        same("position", np.r_[d.qpos[:7], d.qpos[joint]])
        same("velocity", np.r_[d.qvel[:6], d.qvel[shaft]])
        r.apply(tau)
        r.step()
        same("applied", r.tau)
        same("post_speed", d.qvel[shaft])
        same("force", take.contacts(r, index, street, root))
        same("tip_gap", d.geom_xpos[tips, 2] - m.geom_size[tips, 0])
        drift = np.linalg.norm(d.xpos[bodies] - anchor, axis=1) + np.linalg.norm(
            d.xmat[bodies] - axes, axis=1) * radius
        same("checks", [r.energy, r.arms_meet(), float(drift.max()), r.mast])
        out.tick(mast=r.mast)
        if (i + 1) % 5000 == 0:
            print("re-integrated", i + 1, flush=True)
    need(r.vbus == check["minimum_V"] and not any(w.number for w in d.warning)
         and not r.refined, "voltage, warnings or subdivisions")
    for key in ("press", "touch", "scrapes", "forces", "bodies", "t", "tau", "masses", "law"):
        need(json.loads(json.dumps(out.out[key])) == rec[key], "replay differs: " + key)
    need(inputs == take.sources(), "changed inputs")
    with output.open("x") as stream:
        json.dump(dict(checksums=checksums, low_bus_V=r.vbus, kg=r.mass, steps=n,
                       identical_samples=True, electrical=check), stream, indent=2, allow_nan=False)
    return int(check["violation"] or check["envelope_changed_steps"] > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mk3", type=Path, required=True)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.exit(repeat(args.mk3.resolve(), args.source.resolve(), args.output.resolve()))
