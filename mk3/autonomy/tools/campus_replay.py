"""Read-only comparison of daily-round recordings on the producing host.

The first invocation reports the original. A second invocation compares
an independently recorded fresh run on the same host. Only the recorded
channels can be checked. These include four applied torques at 60 Hz
rounded to 0.1 N m, not every internal command of the 500 Hz controller.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

import campus_balance


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def canonical(obj):
    """SHA-256 of compact, ASCII, sorted JSON. Keep large image lists bounded."""
    d = hashlib.sha256()
    if isinstance(obj, list) and len(obj) > 1024:
        d.update(b"[")
        for i in range(0, len(obj), 1024):
            if i:
                d.update(b",")
            d.update(encoded(obj[i:i+1024])[1:-1])
        d.update(b"]")
    else:
        d.update(encoded(obj))
    return d.hexdigest()


def encoded(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("ascii")


def verdict(metrics):
    score = {k: v for k, v in metrics["score"].items() if k not in ("ms", "wall")}
    return canonical(dict(metrics, score=score))


def ball_contacts(score, touch, onsets, mission):
    """Classify the single scripted throw, including a possible miss. Retain all original contacts and attribution."""
    launch = [x for x in mission["on"] if x["event"] == "ball_hits"]
    if len(launch) != 1 or launch[0]["speed"] != 5. or launch[0]["mass"] != .43:
        raise ValueError("unexpected football scenario")
    events = [x for x in score["events"] if x["event"] == "ball_hits"]
    hits = [x for x in score["touches"] if x["thing"] == "ball0_0"]
    detail = {k: v for k, v in touch.items() if k.endswith(" / ball0_0")}
    pulses = {k: v for k, v in onsets.items() if k.endswith(" / ball0_0")}
    # PlaySim.throw starts 4 m to the side and aims at the predicted
    # position after 4/speed seconds. Only the compact robot's first
    # encounter within one metre of that flight distance is classified.
    fired = len(events) == 1 and events[0]["zone"] == launch[0]["zone"] == "square"
    ok = fired and not (hits or detail or pulses)
    only = bool(detail and not hits)
    if fired and len(detail) == 1 and detail.keys() == pulses.keys() and len(hits) <= 1:
        key, = detail
        first, last, depth = detail[key]
        t = events[0]["t"]
        ok = (t+.6 <= first <= last <= t+1. and depth > 0. and len(pulses[key]) == 1
              and pulses[key][0][:2] == [first, last] and min(pulses[key][0][2:]) > 0.)
        # If telemetry at 100 Hz did not see penetration, all accepted
        # penetrating steps must fall strictly between its samples.
        clock = ((round(first*1.e6)+9999)//10000)*.01
        if hits:
            h, = hits
            ok = (ok and h["kind"] == "loose" and key == h["part"]+" / ball0_0"
                  and abs(h["t"]-clock) < 1.e-7 and h["t"] <= last)
        else:
            ok = ok and clock > last+1.e-7
    unintended = [x for x in score["touches"] if not ok or x["thing"] != "ball0_0"]
    return dict(events=events, touches=hits, touch=detail, onsets=pulses,
                mass_kg=.43, speed_m_s=5., refined_only=only, verified=ok), unintended


def ball_geometry(rec, strike):
    """60 Hz sphere and vertical cylinders. Preserve the staged launch discontinuity."""
    g, = [g for g in rec["geoms"] if g.get("name") == "ball0_0"]
    if (g["type"] != "sphere" or g["body"] != "ball0" or g["mass"] != strike["mass_kg"]
            or not .109 <= g["size"][0] <= .111):
        raise ValueError("unexpected ball")
    f = np.reshape(rec["dyn"]["ball0"], (-1, 7))
    t = np.asarray(rec["t"])
    if len(f) not in (1, len(t)):
        raise ValueError("missing ball poses")
    offset = Rotation.from_quat(np.roll(g["body_quat"], -1)).inv().apply(
        np.array(g["pos"]) - g["body_pos"])
    xyz = f[:, :3] + Rotation.from_quat(f[:, [4, 5, 6, 3]]).apply(offset)
    people = np.asarray(rec["people"])
    nearest = {}
    for j, (name, kind) in enumerate(zip(rec["info"]["actors"], rec["info"]["who"], strict=True)):
        if kind != "person":
            continue
        p = people[:, j, :3]
        radial = np.linalg.norm(p[:, :2]-xyz[:, :2], axis=1)-.24
        z = np.abs(p[:, 2]+.87-xyz[:, 2])-.87
        gap = (np.hypot(np.maximum(radial, 0), np.maximum(z, 0))
               + np.minimum(np.maximum(radial, z), 0)-g["size"][0])
        k = int(gap.argmin())
        nearest[name] = dict(time_s=float(t[k]), distance_m=float(gap[k]))
    if len(nearest) != 8:
        raise ValueError("missing walker")
    result = dict(nearest=nearest)
    if len(strike["events"]) == 1 and len(f) == len(t):
        # The pose at event time may be the last held sample before the
        # launch. Fit a free-flight segment using the next two samples.
        event = strike["events"][0]["t"]
        j = int(np.searchsorted(t, event+.003))
        if 1 <= j < len(t)-1:
            vel = (xyz[j+1]-xyz[j])/(t[j+1]-t[j])
            vel[2] += 9.81*(.5*(t[j]+t[j+1])-event)
            base = np.reshape(rec["bodies"]["base"], (-1, 7))[j-1, :2]
            side = xyz[j, :2] - vel[:2]*(t[j]-event) - base
            radius = float(np.linalg.norm(side))
            # 4 m lateral offset, 0.3 m above the axial target, 0.8 s
            # flight. Forward lead is orthogonal to the lateral direction.
            match = bool(abs(t[j-1]-event) <= .00201 and abs(radius-4.) < .1
                         and abs(vel[:2] @ side / radius + 5.) < .15
                         and abs(vel[2] - (9.81*.4 - .3/.8)) < .15)
            result["launch"] = dict(event_s=event, interval_s=t[j:j+2].tolist(),
                                    velocity_m_s=vel.tolist(), range_m=radius, verified=match,
                                    translational_J=float(.5*strike["mass_kg"]*(vel @ vel)))
    if strike["verified"] and strike["touch"] and len(f) == len(t):
        # Last two recorded frames strictly before the first refined contact.
        first = min(v[0] for v in strike["touch"].values())
        k = int(np.searchsorted(t, first)-1)
        if k >= 1:
            vel = (xyz[k]-xyz[k-1])/(t[k]-t[k-1])
            result.update(interval_s=t[k-1:k+1].tolist(), incoming_m_s=vel.tolist(),
                          incoming_translational_J=float(.5*strike["mass_kg"]*(vel @ vel)))
    return result


def attest(rec, score, mission, impact, replay=None):
    """Attach full accepted-step evidence to the provisional launch classification."""
    if impact is None:
        raise ValueError("the independent replay impact.json is required for a daily proof")
    ball, other = ball_contacts(score, rec["touch"], rec["onsets"], mission)
    geom = ball_geometry(rec, ball)
    trace = json.loads(impact.read_bytes())
    if replay is not None and (trace["recording_sha256"] != replay["source_sha256"]
                               or trace["metrics_sha256"] != replay["metrics_sha256"]):
        raise ValueError("observer belongs to a different replay")
    rows = campus_balance.ledger(trace, rec, score)
    geom["trace_sha256"] = sha(impact)
    extra = rows
    if len(ball["events"]) != 1 or trace["event_s"] != ball["events"][0]["t"]:
        ball["verified"] = False
    if ball["verified"] and ball["touch"]:
        if len(rows) == 1 and rows[0]["thing"] == "ball0_0":
            geom["impact"] = campus_balance.balance(trace, geom["trace_sha256"], ball, rec)
            extra = []
        else:
            ball["verified"] = False
    if extra:
        ball["verified"] = False
    return ball, geom, other, extra


def paired_impacts(first, second, original, replay=None):
    """Match both passive observers, excluding only their file references.

    At the first check the replay source hash is not yet available. The
    second check and clip extraction require both sets of file references.
    """
    if first.samefile(second):
        raise ValueError("the two impact observations must be separate files")
    a, b = [json.loads(p.read_bytes()) for p in (first, second)]
    if a["metrics_sha256"] == b["metrics_sha256"]:
        raise ValueError("same benchmark in both impact observations")
    for record, report in ((a, original), (b, replay)):
        recording = record.pop("recording_sha256")
        metrics = record.pop("metrics_sha256")
        if report is not None and (recording != report["source_sha256"] or metrics != report["metrics_sha256"]):
            raise ValueError("impact observation belongs to another run")
    if canonical(a) != canonical(b):
        raise ValueError("different accepted impact samples")
    return sha(first)


def needs_two_traces(start):
    return any(item["event"] == "reverse support" for item in start.get("options", []))


def compare(original, replay):
    keys = ("case", "manifest_sha256", "reference_sha256", "columns", "verdict_sha256",
            "official_touches", "ball_hits", "unintended_touches", "unintended_refined",
            "actor_overlaps", "ball_geometry", "issues")
    errors = [k for k in keys if original[k] != replay[k]]
    if original.get("original_impact_sha256") != replay.get("original_impact_sha256"):
        errors.append("original_impact_sha256")
    if original["metrics_sha256"] == replay["metrics_sha256"]:
        errors.append("identical benchmark timing file")
    for key in ("recording_file", "metrics_file"):
        if (original[key]["path"] == replay[key]["path"]
                or original[key]["inode"] == replay[key]["inode"]):
            errors.append("same "+key)
    return errors


def identify(path):
    stat = path.stat()
    return dict(path=str(path.resolve()), inode=[stat.st_dev, stat.st_ino], bytes=stat.st_size)


def verified(proof, source_hash, metrics_hash, master, metrics):
    """Check all proof links before classifying a prescribed strike in a cut."""
    reference, first, second = [proof / (k+".json") for k in ("manifest", "original", "replay")]
    ref, original, replay = (json.loads(p.read_bytes()) for p in (reference, first, second))
    start = ref["starts"][original["case"]]
    info = master["info"]
    if (original["source_sha256"] != source_hash or original["metrics_sha256"] != metrics_hash
            or original["verdict_sha256"] != verdict(metrics) or original["reference_sha256"] != sha(reference)
            or original["manifest_sha256"] != start["manifest_sha256"]
            or any(info[k] != v for k, v in start.items())
            or original["replay_exact"] is not None or original["original_sha256"] is not None
            or replay["original_sha256"] != source_hash or replay["replay_exact"] is not True
            or replay["differences"] or compare(original, replay) or original["issues"]
            or original["unintended_touches"] or original["actor_overlaps"]
            or original["columns"] != {k:canonical(v) for k,v in master.items()}):
        raise ValueError("unverified daily replay")
    if needs_two_traces(start):
        initial = paired_impacts(proof/"original_impact.json", proof/"impact.json", original, replay)
        if original.get("original_impact_sha256") != initial:
            raise ValueError("original impact trace changed")
    ball, geom, other, extra = attest(master, metrics["score"], ref["mission"], proof/"impact.json", replay)
    if (not ball["verified"] or other or extra or original["unintended_refined"] or original["ball_hits"] != ball
            or original["official_touches"] != len(ball["touches"]) or original["ball_geometry"] != geom
            or not geom.get("launch", {}).get("verified")
            or ("incoming_m_s" in geom) != bool(ball["touch"])):
        raise ValueError("unverified ball event")
    return dict(manifest_sha256=sha(reference), original_sha256=sha(first), replay_sha256=sha(second),
                metrics_sha256=metrics_hash, ball_hits=ball)


def review(args):
    ref = json.loads(args.reference.read_bytes())
    start = ref["starts"][args.case]
    manifest = start["manifest_sha256"]
    package = ref["packages"][manifest]
    if package["files"]["SHA256SUMS"] != manifest:
        raise ValueError("invalid package index")
    for key, expected in package["files"].items():
        if sha(args.root/key) != expected:
            raise ValueError("source changed: "+key)
    for key, expected in ref["files"].items():
        if package["files"]["mk3/"+key] != expected:
            raise ValueError("different release: "+key)
    if json.loads((args.run/"start.json").read_bytes()) != start:
        raise ValueError("different initial settings or environment")
    src, result = args.run/"daily_round.json", args.run/"metrics.json"
    metrics = json.loads(result.read_bytes())
    score, info = metrics["score"], metrics["info"]
    if any(info[k] != v for k, v in start.items()):
        raise ValueError("metadata changed since start")
    with src.open("rb") as f:
        rec = json.load(f)
    if rec["info"] != info or not metrics["recording_saved"] or "cut" in info:
        raise ValueError("not the complete original recording")
    if any(rec[k] != metrics[k] for k in ("forces", "press", "touch", "scrapes")):
        raise ValueError("loads or contacts changed")
    if (rec["law"] != ref["law"] or rec["masses"] != ref["masses"] or rec["control"] != info["controller"]
            or not {"wbc.py", "lowlevel.py"}.issubset(rec["control"])
            or any(ref["control"][k] != v for k, v in rec["control"].items())):
        raise ValueError("invalid model or controller")
    n = metrics["frames"]
    if (rec["hz"] != 60 or n < 2 or any(len(rec[k]) != n for k in ("t", "tau", "v", "w", "pitch", "mast", "people"))
            or np.asarray(rec["tau"]).shape != (n, 4)
            or np.max(np.abs(np.asarray(rec["t"])-np.arange(n)/60)) > .00201
            or abs(rec["t"][-1]-score["seconds"]) > .02):
        raise ValueError("clock or command coverage")
    # Use the load criteria packaged with this trial and retain their result.
    sys.path.insert(0, str(args.root/"mk3/demo/film"))
    from filmspec import load_limits
    issues = list(metrics["concerns"])
    if score["events"] != info["events"] or score["loads"] != info["loads"]:
        raise ValueError("event or load log differs")
    if (load_limits(rec) or score["recorded_load_error"] or rec["scrapes"]
            or rec["forces"]["samples"] < round(score["seconds"]*500)):
        issues.append("load coverage, criterion or body scrape")
    steps = [(s["do"], s["place"]) for s in ref["mission"]["steps"]]
    if (not score["passed"] or score["falls"] or score["physics"] != "full"
            or [(s["do"], s["place"]) for s in score["steps"] if s["ok"]] != steps
            or len(score["steps"]) != len(steps)):
        issues.append("mission")
    links = dict(source_sha256=sha(src), metrics_sha256=sha(result))
    if needs_two_traces(start):
        first = json.loads(args.original.read_bytes()) if args.original else links
        initial = args.impact.with_name("original_impact.json")
        links["original_impact_sha256"] = paired_impacts(initial, args.impact, first, links if args.original else None)
    ball, geom, other, extra = attest(rec, score, ref["mission"], args.impact, links if args.original else None)
    if not (other or extra) and ball["verified"] and "impact" in geom:
        issues = [s for s in issues if s != "contact"]
    if (not ball["verified"] or other or extra or score["score"]["touches"] != len(score["touches"])
            or not geom.get("launch", {}).get("verified")
            or ("incoming_m_s" in geom) != bool(ball["touch"])):
        issues.append("unverified throw or additional contacts")
    if score["ways_mm"] or any(v["distance_m"] < 0 for v in geom["nearest"].values()):
        issues.append("actor overlap")
    air = info["substep_air"]
    if air["samples"] != round(score["seconds"]*500)+1 or air["chord_bound_m"] <= 0.:
        issues.append("pedestrian margin or coverage")
    return dict(case=args.case, recording_file=identify(src), metrics_file=identify(result),
                reference_sha256=sha(args.reference), **links, verdict_sha256=verdict(metrics),
                manifest_sha256=manifest, unintended_refined=extra,
                columns={k:canonical(v) for k,v in rec.items()}, frames=n, force_samples=rec["forces"]["samples"],
                official_touches=score["score"]["touches"], ball_hits=ball, ball_geometry=geom,
                unintended_touches=other, actor_overlaps=score["ways_mm"], original_sha256=None,
                replay_exact=None, issues=sorted(set(issues)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--case", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--original", type=Path)
    parser.add_argument("--impact", type=Path, required=True, help="observer output from the independent replay")
    args = parser.parse_args()
    report = review(args)
    if args.original:
        original = json.loads(args.original.read_bytes())
        if original["original_sha256"] is not None or original["replay_exact"] is not None:
            raise ValueError("compare against the first report only")
        report["original_sha256"] = original["source_sha256"]
        report["differences"] = compare(original, report)
        report["replay_exact"] = not report["differences"]
    with args.out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(args.case, report["source_sha256"], report["issues"], report["replay_exact"])
    return int(bool(report["issues"]) or report["replay_exact"] is False)


if __name__ == "__main__":
    sys.exit(main())
