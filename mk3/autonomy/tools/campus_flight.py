"""Diagnose a ball flight on a raw camera cut, independently of the film verdict.

A change in velocity near a surface suggests a rebound. Neither a gap at
60 Hz nor an interpolated crossing proves the presence or absence of an
impact between frames. Consult the contact history and the physics replay.
"""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from scipy.spatial.transform import Rotation
from campus_replay import sha


def trajectory(rec, t0, replay, horizon=5.):
    """Report the changing velocity, energy and surroundings of the football."""
    from campus_contacts import candidates
    m, d = replay.model, replay.data
    # Ground contacts matter here. Keep the floor and all solid obstacles.
    replay.kept = np.flatnonzero(m.geom_contype | m.geom_conaffinity)
    center, extent, lo, hi, pos, rot, kind, hidden = replay.tracks(rec)
    t = np.asarray(rec["t"])
    i = m.geom("ball0_0").id
    mass = float(m.body_mass[m.geom_bodyid[i]])
    xyz = pos[i]
    if len(xyz) != len(t) or abs(mass-.43) > 1e-6 or np.any(np.diff(t) <= 0):
        raise ValueError("invalid football data")
    # Discard the launch jump. Do not mix it into flight speed.
    first = int(np.searchsorted(t, t0+.003))
    last = int(np.searchsorted(t, t0+horizon))
    if first < 1 or last-first < 3 or abs(t[first-1]-t0) > .00201:
        raise ValueError("missing launch")
    probes = [[] for _ in t]
    near = {}
    checks = 0
    margin = .18
    keep = replay.kept
    mask = ((hi[i]+margin >= lo[keep]) & (lo[i]-margin <= hi[keep])).all(axis=1)
    for j in keep[mask]:
        if i == j:
            continue
        name = replay.names[j]
        for k in candidates(center, extent, i, j, margin):
            if k < first or k >= last or (kind[j] == "actor" and hidden[name][k]):
                continue
            for g in (i, j):
                d.geom_xpos[g] = pos[g][k if len(pos[g]) > 1 else 0]
                d.geom_xmat[g] = rot[g][k if len(rot[g]) > 1 else 0].reshape(9)
            gap = mj.mj_geomDistance(m, d, i, int(j), margin, None)
            checks += 1
            if gap < margin:
                probes[k].append(dict(name=name, kind=kind[j], gap_m=gap))
                if gap < near.get(name, {}).get("gap_m", margin):
                    near[name] = dict(t=float(t[k]), kind=kind[j], gap_m=gap)
    report = dict(mass_kg=mass, launch_s=t0, checks=checks, closest=near, history=[], changes=[])
    base = np.reshape(rec["bodies"]["base"], (-1, 7))[:, :3]
    vel = np.diff(xyz, axis=0)/np.diff(t)[:,None]
    for k in range(first, last-1):
        v = vel[k]
        row = dict(t=float(t[k]), xyz_m=xyz[k].tolist(), velocity_m_s=v.tolist(),
                   dt_s=float(t[k+1]-t[k]), base_xyz_m=base[k].tolist(), base_v_m_s=rec["v"][k],
                   translational_J=float(.5*mass*(v @ v)), nearby=probes[k])
        if k > first:
            impulse = v - vel[k-1] + [0., 0., 9.81*.5*(t[k+1]-t[k-1])]
            change = float(np.linalg.norm(impulse))
            if change > .2:
                report["changes"].append(dict(t=float(t[k]), delta_v_m_s=change, nearby=probes[k]))
        report["history"].append(row)
    return report


def fine_motion(rec, event, start, duration=5.):
    """Use moving-ball poses on the integration clock for velocity estimates.

    Dents are collision geometry readings after a step. They do not measure
    forces. Gaps in the fine track indicate that the recorder stopped
    following the ball when it slowed down. Do not fit through such gaps.
    """
    g, = [g for g in rec["geoms"] if g.get("name") == "ball0_0"]
    f = np.asarray(rec["fine"]["ball0"])
    times = np.round(start+f[:, 0], 6)
    keep = (times > event) & (times <= event+duration)
    t, f = times[keep], f[keep]
    dt = np.diff(t)
    if len(t) < 3 or np.any(dt <= 0.) or t[0] > event+.00201 or dt[0] > .00201:
        raise ValueError("incomplete integration poses at launch")
    offset = Rotation.from_quat(np.roll(g["body_quat"], -1)).inv().apply(
        np.array(g["pos"]) - g["body_pos"])
    xyz = f[:, 1:4] + Rotation.from_quat(f[:, [5, 6, 7, 4]]).apply(offset)
    velocities = np.diff(xyz, axis=0)/dt[:, None]

    def interval(j):
        v = velocities[j]
        return dict(interval_s=t[j:j+2].tolist(), initial_xyz_m=xyz[j].tolist(),
                    velocity_m_s=v.tolist(), translational_J=float(.5*g["mass"]*(v @ v)))

    valid = dt <= .00201
    indices = np.flatnonzero(valid)
    peak = indices[np.argmax(np.linalg.norm(velocities[indices], axis=1))]
    result = dict(samples=len(t), gaps=int((~valid).sum()), first=interval(0),
                  peak_speed=interval(peak), incoming={}, dents=[])
    for name, rows in rec["onsets"].items():
        if not name.endswith(" / ball0_0"):
            continue
        for onset, _, _, _ in rows:
            at = round(start+onset, 6)
            if not event < at <= event+duration:
                continue
            j = int(np.searchsorted(t, at))-2
            incoming = interval(j) if j >= 0 and valid[j] and at-t[j+1] <= .00201 else None
            result["incoming"].setdefault(name, []).append(dict(contact_s=at, before=incoming))

    for row in rec["dents"].get("ball0", []):
        at = round(start+row[0], 6)
        if not event < at <= event+duration:
            continue
        result["dents"].append(dict(time_s=at, point_m=row[1:4], normal=row[4:7], depth_m=row[7]))
    return result


def diagnose(root):
    from campus_contacts import CollisionReplay
    clip, metrics = root/"throw.json", root/"metrics.json"
    rec, score = json.loads(clip.read_bytes()), json.loads(metrics.read_bytes())["score"]
    info, audit = rec["info"], json.loads((root/"audit.json").read_bytes())
    if (info["metrics_sha256"] != sha(metrics) or info["source_sha256"] != audit["source_sha256"]
            or audit["clips"]["throw"]["sha256"] != sha(clip) or info["mission"] != "daily_round"):
        raise ValueError("diagnostic cut differs from the original audit")
    event, = [e for e in score["events"] if e["event"] == "ball_hits"]
    start, end = info["cut"]["mission_s"]
    if not start < event["t"] < event["t"]+5. <= end:
        raise ValueError("provide a diagnostic cut through five seconds of flight")
    rec["t"] = [round(start+t, 6) for t in rec["t"]]
    report = trajectory(rec, event["t"], CollisionReplay("daily_round"))
    report["fine"] = fine_motion(rec, event["t"], start)
    report.update(source_sha256=info["source_sha256"], clip_sha256=sha(clip), metrics_sha256=sha(metrics),
                  touches=score["touches"], ways_mm=score["ways_mm"], event=event,
                  onsets={k: [[start+a, start+b, f, j] for a, b, f, j in events]
                          for k, events in rec["onsets"].items() if k.endswith(" / ball0_0")})
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="directory with throw.json, audit.json and metrics.json")
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    report = diagnose(opt.folder)
    with opt.out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(report["event"], report["touches"], report["ways_mm"])
    print("first interval", report["history"][0])
    print("onsets", report["onsets"])
    print("integration poses", {k: v for k, v in report["fine"].items() if k != "dents"})
    print("deepest dent", max(report["fine"]["dents"], default=None, key=lambda x:x["depth_m"]))
    for row in report["changes"]:
        print(row)
