"""Measure all forces between successive shell strikes in a campus25 replay.

A supplemental physics report only. The original contact list and the
single-impact review are preserved, even if the impulse balance closes.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

import campus_balance
from campus_rebound import MANIFEST, WINDOW_S, sha


def series(trace, stop):
    """Check time, coordinate frames and linear momentum on each accepted step."""
    mass, event = trace["mass_kg"], trace["event_s"]
    offset, gravity = np.array(trace["offset_m"]), np.array(trace["gravity"])
    if (mass != .43 or trace["offset_m"] != [0., 0., .11002] or trace["geometry_m"] != trace["offset_m"]
            or trace["gravity"] != [0., 0., -9.81] or any(trace["damping"]+trace["armature"])):
        raise ValueError("unexpected ball model")
    rows = trace["steps"]
    h = np.array([s["h"] for s in rows])
    t = np.array([s["t"] for s in rows])
    if (len(rows) < 2 or not (np.isfinite(t).all() and np.isfinite(h).all())
            or min(h) <= 0. or max(h) > .002 or abs(t[-1]-event-WINDOW_S) > 1.e-6
            or abs(t[0]-event-h[0]) > 1.e-7 or max(abs(np.diff(t)-h[1:])) > 1.1e-10
            or not event < stop <= t[-1]):
        raise ValueError("incomplete accepted time series")
    end = int(np.searchsorted(t, stop+1.e-7, side="right"))
    rows = rows[:end]
    if not rows or rows[0]["contacts"] or rows[-1]["contacts"]:
        raise ValueError("incomplete collision window")
    if any(any(s["passive"]+s["applied"]) for s in rows):
        raise ValueError("unaccounted external force")
    q, v = (np.array([s[key] for s in rows]) for key in ("q", "v"))
    if not (np.isfinite(q).all() and np.isfinite(v).all()):
        raise ValueError("nonfinite state")
    rotation = Rotation.from_quat(q[:, [4, 5, 6, 3]])
    u = v[:, :3] + rotation.apply(np.cross(v[:, 3:], offset))
    xyz = q[:, :3] + rotation.apply(offset)
    episodes = []
    error = bound = 0.
    eps = np.finfo(float).eps
    for i, row in enumerate(rows[1:], 1):
        net = np.zeros(3)
        active = []
        for c in row["contacts"]:
            n, f = np.asarray(c["normal"]), c["normal_N"]
            tangent, force = np.asarray(c["tangential_N"]), np.asarray(c["force_N"])
            tol = 64*eps*(1.+np.linalg.norm(force))
            if not (np.isfinite(c["depth_m"]) and f >= 0. and abs(np.linalg.norm(n)-1.) <= 64*eps
                    and abs(n @ tangent) <= tol and np.linalg.norm(force - n*f - tangent) <= tol):
                raise ValueError("inconsistent contact frame")
            net += force
            if f > 0. or c["depth_m"] > 0.:
                active.append(c)
        local = campus_balance._bound(mass, np.linalg.norm(offset), h[i], v[i-1, 3:], v[i, 3:])
        numeric = 256*eps*(1.+mass*(np.linalg.norm(u[i])+np.linalg.norm(u[i-1])
                                    +h[i]*np.linalg.norm(gravity))+h[i]*np.linalg.norm(net))
        delta = np.linalg.norm(mass*(u[i]-u[i-1]-h[i]*gravity)-h[i]*net)
        if not delta <= local + numeric:
            raise ValueError(f"unbalanced impulse at {t[i]} s")
        error += delta
        bound += local+numeric
        if not active:
            continue
        names = sorted({c["other"] for c in active})
        if not episodes or names != episodes[-1]["other"] or episodes[-1]["last"] != i-1:
            episodes.append(dict(first=i, other=names, normal_Ns=0., peak_N=0., impulse_Ns=np.zeros(3)))
        hit = episodes[-1]
        force = sum(c["normal_N"] for c in active)
        hit["normal_Ns"] += h[i]*force
        hit["impulse_Ns"] += h[i]*net
        hit["peak_N"] = max(hit["peak_N"], force)
        hit["last"] = i
    for hit in episodes:
        a, b = hit.pop("first"), hit.pop("last")
        hit.update(interval_s=[t[a-1], t[b]], centre_m=xyz[a].tolist(), incoming_m_s=u[a-1].tolist(),
                   outgoing_m_s=u[b].tolist(), impulse_Ns=hit["impulse_Ns"].tolist())
    return dict(interval_s=[t[0], t[end-1]], steps=end, episodes=episodes,
                sum_residual_norm_Ns=error, sum_bound_Ns=bound)


def audit(folder):
    added = folder/"rebound.json"
    extended = json.loads(added.read_bytes())
    original = folder/"impact.json"
    trace = json.loads(original.read_bytes())
    metrics, source = folder/"metrics.json", folder/"daily_round.json"
    if (extended["manifest_sha256"] != MANIFEST or extended["window_s"] != WINDOW_S
            or extended["impact_sha256"] != sha(original)
            or extended["observer_sha256"] != sha(Path(__file__).with_name("campus_rebound.py"))
            or trace["recording_sha256"] != sha(source) or trace["metrics_sha256"] != sha(metrics)
            or extended["samples"] != trace["samples"] or extended["event_s"] != trace["event_s"]
            or extended["primary_steps"] != len(trace["steps"]) or not trace["steps"]
            or extended["steps"][:len(trace["steps"])] != trace["steps"]):
        raise ValueError("different source files or inconsistent observers")
    result = json.loads(metrics.read_bytes())
    score = result["score"]
    with source.open() as stream:
        rec = json.load(stream)
    if rec["info"] != result["info"] or rec["info"]["manifest_sha256"] != MANIFEST:
        raise ValueError("different metadata")
    launch, = (e for e in score["events"] if e["event"] == "ball_hits")
    if launch["t"] != trace["event_s"] or launch["zone"] != "square":
        raise ValueError("different launch")
    ledger = campus_balance.ledger(trace, rec, score)
    hits = [record for e in ledger if e["thing"] == "ball0_0" for record in e["records"]]
    if len(hits) < 2:
        raise ValueError("the recording does not contain two shell strikes")
    stop = max(r["last_s"] for r in hits)+.01
    trace["steps"] = extended["steps"]
    motion = series(trace, stop)
    fine = campus_balance.poses(trace, stop, rec)
    return dict(launch=launch, accepted_contacts=ledger, official_contacts=score["touches"],
                original_concerns=result["concerns"], fine=fine, motion=motion,
                file_sha256={f.name: sha(f) for f in (source, metrics, original, added)})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    report = audit(opt.folder)
    with opt.out.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    print(report["motion"]["steps"], "accepted samples,", len(report["motion"]["episodes"]), "episodes")
