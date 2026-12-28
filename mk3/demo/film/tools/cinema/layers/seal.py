"""Reconcile saved volume audits and shot receipts after the raw caches are removed.

This is a release-time consistency check. audit.py must first measure the
paired CPU and GPU composites from the original EXRs on the same beauty pass.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re

import combine as m

HERE = Path(__file__).resolve().parent
LIMIT_HASH = "73f6f010df0d1a2f08a83ed07f3e889a24062ac8a9af0027b16eaf66526ce75f"
LIMITS = m.read(HERE / "limits.json")
FIELDS = ("ssim", "de00_mean", "de00_p95", "de00_p99")
TEMPORAL = ("temporal_rms", "temporal_p99")


def fingerprint(data):
    # atmosphere.py writes a canonical sorted object, with no trailing newline.
    return hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def valid_hash(value):
    return isinstance(value, str) and re.fullmatch("[a-f0-9]{64}", value) is not None


def metric_check(row, movement):
    keys = FIELDS + (TEMPORAL if movement else ())
    m.need(set(row) == {*keys, "fail"} and row["fail"] == [], "metric coverage")
    for field in keys:
        v = row[field]
        m.need(type(v) in (float, int) and math.isfinite(v) and v >= 0, "invalid score")
        ok = LIMITS["ssim_min"] <= v <= 1.0 if field == "ssim" else v <= LIMITS[field + "_max"]
        m.need(ok, "failed limit " + field)
    m.need(row["de00_p95"] <= row["de00_p99"], "invalid quantile order")


def reconcile(sid, clip, cpu, pair, evaluation, source_hash):
    schedule = m.due(sid)
    picked = m.WITNESSES[sid]
    meta = clip["source"]
    m.need(clip["shot"] == sid and clip["frames"] == len(clip["images"]) == m.COUNTS[sid], "clip")
    m.need(meta["index"] == clip["first"] and valid_hash(clip["sha256"]), "timeline")
    m.verify_recipe(sid, meta, cpu["layers"], cpu["meta"])
    m.need(cpu["recipe"] == fingerprint(cpu["layers"]) and cpu["layers"]["threads"] == 8,
           "recipe fingerprint")
    m.need(cpu["count"] == len(schedule) and [x["k"] for x in cpu["items"]] == schedule, "CPU cadence")
    m.need([x["k"] for x in pair["images"]] == schedule, "GPU cadence")
    archive = pair["archive"]
    consumer = m.sha(HERE / "combine.py")
    m.need(archive["shot"] == sid and archive["consumer"] == consumer and valid_hash(archive["sha"])
           and list(archive["witnesses"]) == list(picked)
           and archive["files"] == len(schedule) + len(picked), "pair manifest")
    m.need(evaluation["shot"] == sid and evaluation["passed"] is True
           and evaluation["cadence"] == schedule and evaluation["manifest"] == source_hash
           and evaluation["recipe"] == cpu["recipe"], "audit provenance")
    m.need(evaluation["limits"] == LIMITS and evaluation["limits_sha256"] == LIMIT_HASH
           and m.sha(HERE / "limits.json") == LIMIT_HASH, "evaluation limits")
    m.need(evaluation["edition"] == m.EDITION and evaluation["producer"] == m.PRODUCER
           and evaluation["consumer"] == consumer and evaluation["validator"] == m.sha(HERE / "audit.py")
           and evaluation["metric_code"] == m.sha(HERE / "metrics.py"), "program fingerprints")
    witnesses = evaluation["witnesses"]
    m.need(set(witnesses) == set(map(str, picked)), "pair count")
    m.need([note["k"] for note in clip["images"]] == list(range(clip["frames"])), "full frame order")
    m.need([note["k"] for note in clip["images"] if "_mist.exr" in note["sha256"]] == schedule,
           "volume layer mismatch")
    maximum = [0.0, 0.0]
    scores = []
    for k, item, rec in zip(schedule, cpu["items"], pair["images"], strict=True):
        m.verify_receipt(sid, meta, cpu["recipe"], item, k)
        image = clip["images"][k]
        m.need(rec["k"] == rec["seed"] == image["frame"] == image["seed"] == k, "frame or seed")
        m.need(rec["shot"] == image["shot"] == sid and rec["rooms"] == image["rooms"] == item["rooms"]
               and image["time"] == item["time"] and image["start"] == clip["first"], "camera clock")
        m.need(rec["recipe"] == cpu["recipe"] and rec["producer"] == m.PRODUCER
               and rec["consumer"] == consumer and rec["pass_script"] == meta["pass_script"],
               "render provenance")
        m.need(valid_hash(rec["cpu_sha256"]) and rec["seconds_cpu"] == item["seconds"] > 0
               and image["sha256"]["_mist.exr"] == item["sha256"] == rec["cpu_sha256"],
               "mist fingerprint")
        for i, (name, tolerance) in enumerate((("pose_error", 2e-6), ("optical_error", 1e-5))):
            m.need(math.isfinite(rec[name]) and 0 <= rec[name] <= tolerance, name)
            maximum[i] = max(maximum[i], rec[name])
        if k not in picked:
            m.need("gpu_sha256" not in rec and "seconds_gpu" not in rec, "unplanned comparison")
            continue
        m.need(valid_hash(rec["gpu_sha256"]) and rec["seconds_gpu"] > 0, "missing GPU control")
        evidence = witnesses[str(k)]
        m.need(evidence["settings"]["n"] == k + clip["first"]
               and evidence["beauty_sha256"] == image["sha256"][".exr"], "reference frame")
        m.need(all(valid_hash(evidence[device + "_rgb_sha256"]) for device in ("gpu", "cpu")), "grade")
        m.need(set(evidence["scores"]) == set(LIMITS["zones"]), "regions")
        for measure in evidence["scores"].values():
            metric_check(measure, k == picked[1])
            scores.append(measure)
    m.need(maximum == [evaluation["pose_error_max"], evaluation["optical_error_max"]],
           "pose statistics")
    return dict(shot=sid, frames=clip["frames"], layers=len(schedule), compared=list(picked),
                mp4=clip["sha256"], minimum_ssim=min(x["ssim"] for x in scores),
                maxima={f: max(x[f] for x in scores if f in x) for f in (*FIELDS[1:], *TEMPORAL)},
                maximum_pose_error=maximum[0], maximum_optics_error=maximum[1])


def seal(cuts, proofs, shots):
    m.need(m.sha(HERE.parent / "edition.json") == m.EDITION
           and m.sha(HERE / "atmosphere.py") == m.PRODUCER
           and m.sha(HERE / "cadence.json") == m.SCHEDULE, "edition")
    m.need(shots and len(shots) == len(set(shots)) and set(shots) <= set(m.COUNTS), "selection")
    results = []
    for sid in shots:
        cut = cuts / (sid + ".json")
        render, pairs, report = [proofs / (sid + "." + k + ".json") for k in ("render", "witnesses", "audit")]
        paths = (cut, render, pairs, report)
        row = reconcile(sid, *(m.read(p) for p in paths), m.sha(render))
        row["reports"] = {p.name: m.sha(p) for p in paths}
        results.append(row)
    return dict(edition=m.EDITION, shots=results, full_set=set(shots) == set(m.COUNTS),
                complete_layers=sum(r["layers"] for r in results),
                measured_pairs=sum(len(r["compared"]) for r in results))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cuts", type=Path)
    parser.add_argument("proofs", type=Path)
    parser.add_argument("--shot", action="append", choices=m.COUNTS)
    opts = parser.parse_args()
    result = seal(opts.cuts, opts.proofs, opts.shot or list(m.COUNTS))
    if not opts.shot:
        m.need(result["full_set"] and result["complete_layers"] == 497 and result["measured_pairs"] == 12,
               "full split inventory")
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
