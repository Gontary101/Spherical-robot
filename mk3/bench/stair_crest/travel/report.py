"""Audit one worker's seven-riser results, preserving refusals and failures."""

import argparse
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
LIMITS = {
    "body": 0,
    "tipwheel": 383,
    "tip": 515,
    "side": 80,
    "edge": 600,
    "tread": 1440,
    "over": 0.15,
    "rootF": 600,
    "rootR": 570,
    "rearwheel": 383,
    "across": 300,
    "never": 1,
    "again": 1,
}
MARGINS = tuple(f"arm{arm}_{side}_mrad" for arm in "FR" for side in ("hi", "lo"))
CONTACT = ("all_absent_ms", "front_main_absence_ms", "dual_no_front_ms")


def checked(data, jobs, *, partial=False):
    """Check the draw list and independently recompute the frozen cl.judge flags."""
    expected = {(label, seed): opt for label, seed, opt in jobs}
    if len(expected) != len(jobs):
        raise ValueError("duplicate expected job")
    rows = {}
    for number, line in enumerate(data.splitlines(), 1):
        row = json.loads(line)
        key = row["label"], row["seed"]
        if key in rows or key not in expected or row["opt"] != expected[key]:
            raise ValueError(f"duplicate or unexpected job at line {number}: {key}")
        # Reject NaNs, infinity and overflow even in auxiliary telemetry.
        json.dumps(row, allow_nan=False)
        issues = [name for name, limit in LIMITS.items() if row[name] > limit + 1e-6]
        if issues != row["issues"]:
            raise ValueError(f"inconsistent judge flags for {key}")
        if row["reason"] not in (0, 1, 2, 3, 4, 5, 6, 9, 10, 11, 12, 13):
            raise ValueError(f"unexpected stop reason for {key}")
        audit = row["audit"]
        if not all(math.isfinite(audit[name]) for name in MARGINS):
            raise ValueError(f"incomplete joint telemetry for {key}")
        if row["dual"] and any(name not in audit for name in CONTACT):
            raise ValueError(f"incomplete transfer telemetry for {key}")
        if row["reason"] == 0 and row["steps"] == 7 and not audit.get("transfers"):
            raise ValueError(f"missing release event for {key}")
        rows[key] = row
    if not partial and len(rows) != len(jobs):
        raise ValueError(f"incomplete campaign, received {len(rows)} of {len(jobs)}")
    return [rows[key] for key in expected if key in rows]


def tag(row):
    return f"{row['label']}/{row['seed']}"


def summarize(rows):
    starts = [r for r in rows if r["reason"] != 12]
    arrived = [r for r in starts if r["reason"] == 0 and r["steps"] == 7]
    observed = [r for r in starts if r["dual"]]
    result = {
        "draws": len(rows),
        "refused": len(rows) - len(starts),
        "started": len(starts),
        "arrived": len(arrived),
        "within_limits": sum(not r["issues"] for r in arrived),
        "falls": [tag(r) for r in starts if r["reason"] in (1, 2, 4)],
        "retries": sum(r["tries"] > 0 for r in starts),
        "problems": [
            {
                "draw": tag(r),
                "reason": r["reason"],
                "steps": r["steps"],
                "issues": r["issues"],
            }
            for r in rows
            if r["issues"]
            or r["reason"] not in (0, 12)
            or (r["reason"] == 0 and r["steps"] != 7)
        ],
        "transfer_observed": len(observed),
    }
    if starts:
        result["minimum_mrad"] = {
            k: min(r["audit"][k] for r in starts) for k in MARGINS
        }
        result["nonpositive_margin"] = [
            tag(r) for r in starts if min(r["audit"][k] for k in MARGINS) <= 0
        ]
        result["peaks"] = {k: max(r[k] for r in starts) for k in (*LIMITS, "miss_mm")}
    if observed:
        result["longest_ms"] = {
            k: max(r["audit"][k] for r in observed) for k in CONTACT
        }
        result["unsupported"] = {
            tag(r): r["audit"]["all_absent_ms"]
            for r in observed
            if r["audit"]["all_absent_ms"]
        }
    return result


def report(path, *, partial=False):
    lock = json.loads((HERE / "lock.json").read_text())
    manifest = (HERE / "jobs.json").read_bytes()
    if hashlib.sha256(manifest).hexdigest() != lock["jobs.json"]:
        raise ValueError("changed reference jobs")
    jobs = json.loads(manifest)
    data = path.read_bytes()
    rows = checked(data, jobs, partial=partial)
    return {
        "complete": len(rows) == len(jobs),
        "sha256": hashlib.sha256(data).hexdigest(),
        "expected": len(jobs),
        "total": summarize(rows),
        "panels": {
            label: summarize([r for r in rows if r["label"] == label])
            for label in sorted({job[0] for job in jobs})
        },
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    parser.add_argument(
        "--partial",
        action="store_true",
        help="allow a partial log, with explicit coverage",
    )
    args = parser.parse_args()
    print(
        json.dumps(
            report(args.results, partial=args.partial), indent=2, allow_nan=False
        )
    )
