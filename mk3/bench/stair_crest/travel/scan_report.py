"""Pair a complete or partial support replay with the corresponding crest30 campaign."""

import argparse
import collections
import gzip
import hashlib
import json
import statistics
from pathlib import Path

import report
import trace_force


def read(p):
    data = p.read_bytes()
    if data.startswith(b"\x1f\x8b"):
        return gzip.decompress(data)
    return data


def key(r):
    return r["label"], r["seed"]


def tag(k):
    return f"{k[0]}/{k[1]}"


def q(vals):
    if not vals:
        return {}
    return {
        "n": len(vals),
        "positive": sum(v > 0 for v in vals),
        "minimum": min(vals),
        "maximum": max(vals),
        "median": statistics.median(vals),
        "p95_nearest": sorted(vals)[round(0.95 * (len(vals) - 1))],
    }


def validate(original, replay, supplement, partial):
    jobs = (report.HERE / "jobs.json").read_bytes()
    if (
        hashlib.sha256(jobs).hexdigest()
        != json.loads((report.HERE / "lock.json").read_bytes())["jobs.json"]
    ):
        raise ValueError("unrecognized cohort")
    j = json.loads(jobs)
    main = read(original)
    repeat = read(replay)
    extra = read(supplement)
    before = {key(r): r for r in report.checked(main, j, partial=partial)}
    after = {key(r): r for r in report.checked(repeat, j, partial=partial)}
    logs = {}
    for line in extra.splitlines():
        r = json.loads(line)
        json.dumps(r, allow_nan=False)
        k = key(r)
        if k in logs or k not in before:
            raise ValueError(f"{k} duplicate or unknown result")
        logs[k] = r
    if logs.keys() != after.keys():
        raise ValueError("incomplete paired support files")
    if any(before[k].keys() != after[k].keys() for k in after):
        raise ValueError("result schema mismatch")
    changes = [
        [k, [field for field in after[k] if after[k][field] != before[k][field]]]
        for k in after
        if after[k] != before[k]
    ]
    verdict_changes = [
        k
        for k in after
        if any(
            after[k][field] != before[k][field]
            for field in ("reason", "issues", "steps")
        )
    ]
    rows = {k: logs[k] for k, r in after.items() if r["reason"] != 12}
    counts = collections.Counter()
    phase = collections.Counter()
    gaps = []
    long = []
    for k, r in rows.items():
        ref = after[k]
        if abs(0.002 * (r["ticks"] - 1) - ref["time"]) > 1e-8:
            raise ValueError(f"ticks {k}")
        if r["delay_ms"] not in (4, 6) or r["mass_kg"] <= 0:
            raise ValueError(f"mass or delay {k}")
        if ref["reason"] == 0 and [x["step"] for x in r["steps"]] != list(range(1, 8)):
            raise ValueError(f"missing crossing {k}")
        if any(
            before[k][field] != ref[field] for field in ("mass", "mu", "load", "opt")
        ):
            raise ValueError(f"unmatched initial conditions {k}")
        for t in r["steps"]:
            if not 0 <= t["dual"] <= t["cross"] <= r["ticks"]:
                raise ValueError(f"invalid crossing length {k}")
            if any(not 0 <= a < z <= r["ticks"] for a, z, *_ in t["unloads"]):
                raise ValueError(f"invalid unload interval {k}")
            if t["front_ms"] != 2 * max([z - a for a, z, *_ in t["unloads"]] + [0]):
                raise ValueError(f"incomplete unloads {k}")
            if t["step"] == 7:
                for ours, base in [
                    ("off_ms", "all_absent_ms"),
                    ("front_ms", "dual_no_front_ms"),
                    ("front_wheels_ms", "front_main_absence_ms"),
                ]:
                    if t[ours] != ref["audit"][base]:
                        raise ValueError(f"mismatch {k} {ours}")
                if 2 * t["dual"] != ref["dual"]:
                    raise ValueError(f"dual {k}")
        for a, z, step, mode, back, retreat, up, both in r["off"]:
            if not (0 <= a < z <= r["ticks"] and 0 <= both <= up <= z - a):
                raise ValueError(f"invalid interval {k}")
            if up:
                gaps.append([tag(k), a, z, step, up, both])
                phase["crossing"] += 1
                if up != z - a:
                    phase["straddled_boundary"] += 1
            elif back or retreat:
                phase["retreat"] += 1
            elif a == 0:
                phase["initial"] += 1
            elif a < 150:
                phase["under_300ms"] += 1
            else:
                phase["other"] += 1
        off_ticks = sum(interval[7] for interval in r["off"])
        unloaded_ticks = sum(event[10] for t in r["steps"] for event in t["unloads"])
        if off_ticks != unloaded_ticks:
            raise ValueError(f"inconsistent dual support loss {k}")
        counts[r["delay_ms"]] += 1
        if any(t["step"] == 7 and t["front_ms"] >= 18 for t in r["steps"]) != bool(
            r["traces"]
        ):
            raise ValueError(f"missing or incompatible traces {k}")
        if r["traces"]:
            info = trace_force.example(r, ref)
            if info["duration_ms"] != ref["audit"]["dual_no_front_ms"]:
                raise ValueError(f"missing trace {k}")
            long.append(info)
    by_step = {}
    for step in range(1, 8):
        group = [
            (k, t) for k, r in rows.items() for t in r["steps"] if t["step"] == step
        ]
        events = [
            (2 * (z - a), tag(k), a, z, rest)
            for k, t in group
            for a, z, *rest in t["unloads"]
        ]
        by_step[step] = {
            "n": len(group),
            "measures": {
                s: q([t[s] for k, t in group])
                for s in ("min_sum", "off_ms", "front_ms", "front_wheels_ms")
            },
            "front_events": len(events),
            "longest_front_event": max(events, default=None),
            "off_cases": [[tag(k), t["off_ms"]] for k, t in group if t["off_ms"]],
            "minimum_sum": min(
                [(t["min_sum"], tag(k)) for k, t in group], default=None
            ),
        }
    return {
        "complete": len(after) == len(j),
        "sha256": [hashlib.sha256(b).hexdigest() for b in (main, repeat, extra)],
        "repeated": len(after),
        "starts": len(rows),
        "changed_rows": changes,
        "verdict_changes": verdict_changes,
        "delays_ms": dict(counts),
        "intervals_by_phase": dict(phase),
        "affected_draws": len({r[0] for r in gaps}),
        "events_by_riser": dict(collections.Counter(r[3] for r in gaps)),
        "events_by_duration_ms": dict(collections.Counter(2 * r[4] for r in gaps)),
        "steps": by_step,
        "longest_seventh_unloads": sorted(
            long, key=lambda x: (-x["duration_ms"], x["tag"])
        ),
        "unsupported_intervals": gaps,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("replay", type=Path)
    parser.add_argument("supplement", type=Path)
    parser.add_argument("--partial", action="store_true")
    print(json.dumps(validate(**vars(parser.parse_args())), indent=2, allow_nan=False))
