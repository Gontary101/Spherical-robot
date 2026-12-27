"""Score frozen decisions on six historical development prefixes. No simulation or downloads."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from collections import Counter
from dataclasses import asdict
from pathlib import Path

import ball_report as gate
import capture
import scenarios


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def support(path):
    data = json.loads(path.read_bytes())
    # sensor.Eyes._false stores and reuses the table's confidence unchanged.
    scores = [r[2] for r in data["false"] if r[0] == 0 and r[1] == "ball"]
    return {
        "day_ball_false_scores": sorted(scores),
        "above_report_threshold": sum(s > gate.REPORT for s in scores),
        "sha256": sha(path),
    }


def assess(window):
    """No evaluation labels enter this call."""
    result = gate.decide(window)
    return {
        **asdict(result),
        "done": window["done"],
        "start": round(window["start"], 3),
        "end": round(window["now"], 3),
        "candidates": len(window["anchors"]),
    }


def row(data):
    windows = data["windows"]
    ratings = [assess(w) for w in windows]
    labels = data["evaluation_only"]
    truth, legacy = labels["at"], labels["baseline"]
    stops = [s for s in legacy["steps"] if s[0] == "_ball"]
    if (
        len(stops) != len(windows)
        or any(s[1] != w["done"] for s, w in zip(stops, windows, strict=True))
        or not 0 <= legacy["looked_at"] - len(windows) <= 1
    ):
        raise ValueError("inconsistent attempt log")
    # These are distances to the proposed position at the start of the inspection,
    # even when no object can be measured at its end.
    for w, r in zip(windows, ratings, strict=True):
        if len(w["anchors"]) == 1 and w["source"] is not None:
            at = gate.mapped(w["source"], w["anchors"][0])
            r["initial_error_m"] = round(math.dist(at, truth), 6)
        if r["xy"] is not None:
            error = math.dist(r["xy"], truth)
            r.update(error_m=round(error, 6), within_1m=error < 1.0, within_25cm=error <= 0.25)
    first = next((r for r in ratings if r["xy"] is not None), None)
    old = legacy["found"]
    return {
        "seed": data["seed"],
        "seconds": legacy["seconds"],
        "finished": legacy["finished"],
        "nearest_m": legacy["nearest"],
        "touches": len(legacy["touches"]),
        "less": legacy["less"],
        "legacy": "matched" if old else "wrong" if old is False else "silent",
        "legacy_match": old or None,
        "legacy_false": legacy["false"],
        "shadow": "silent" if first is None else "matched" if first["within_1m"] else "wrong",
        "within_25cm": bool(first and first["within_25cm"]),
        "incomplete": legacy["looked_at"] - len(windows),
        "completed_attempts": ratings,
    }


def evaluate(directory, sensor):
    result = []
    versions = files = None
    hashes = {}
    for seed in capture.DEV_SEEDS:
        path = directory / f"day{seed}.json"
        data = json.loads(path.read_bytes())
        if data["seed"] != seed or data["horizon"] != capture.HORIZON:
            raise ValueError("unknown prefix")
        if files is not None and (data["source"] != files or data["versions"] != versions):
            raise ValueError("mixed development versions")
        versions, files = data["versions"], data["source"]
        result.append(row(data))
        hashes[path.name] = sha(path)
    measured = support(sensor)
    if measured["sha256"] != files["recognition/sensor.json"]:
        raise ValueError("sensor table differs from the simulator input")
    code = Path(__file__).parent
    attempts = [r for s in result for r in s["completed_attempts"]]
    return {
        "scope": "daytime development, 120 s or earlier completion, shadow only",
        "code": {
            k: sha(code / k)
            for k in ("ball_report.py", "scenarios.py", "capture.py", "evaluate.py", "PROTOCOL.md")
        },
        "versions": versions,
        "prefix_files": hashes,
        "score_support": measured,
        "synthetic": scenarios.challenge(),
        "geometry": scenarios.geometry(),
        "runs": result,
        "summary": {
            "legacy": dict(Counter(s["legacy"] for s in result)),
            "shadow": dict(Counter(s["shadow"] for s in result)),
            "shadow_within_25cm": sum(s["within_25cm"] for s in result),
            "ended_inspections": len(attempts),
            "failed_inspections": sum(not r["done"] for r in attempts),
            "incomplete": sum(s["incomplete"] for s in result),
            "reasons": dict(Counter(r["reason"] for r in attempts)),
            "touches": sum(s["touches"] for s in result),
            "less": sum(s["less"] for s in result),
        },
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    p.add_argument("sensor", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    report = evaluate(args.directory, args.sensor)
    with args.output.open("x") as out:
        json.dump(report, out, allow_nan=False, indent=2)
        out.write("\n")
    print(json.dumps(report["summary"], sort_keys=True))
