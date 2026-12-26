"""Audit the native actor clock on both complete daily recordings.

Reversals are reported for motion review. Invalid time, duplicate or
velocity samples, or differences between runs, fail the proof.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

import campus_cadence as cadence


def compare(first, second, proof):
    if first.samefile(second):
        raise ValueError("the actor replay needs an independent recording")
    reports = {}
    sources = {}
    for key, path in (("original", first), ("replay", second)):
        raw = (proof/(key+".json")).read_bytes()
        reports[key] = hashlib.sha256(raw).hexdigest()
        report = json.loads(raw)
        names, t, people, base, digest = cadence.columns(path)
        if digest != report["source_sha256"] or len(t) != report["frames"]:
            raise ValueError("actor clock source or frame count differs from replay report")
        result = cadence.inspect(names, t, people, base)
        if key == "original":
            initial = (names, t, people, base)
            audit = result
        elif (result != audit or names != initial[0] or
              any(not np.array_equal(a, b) for a, b in zip(initial[1:], (t, people, base)))):
            raise ValueError("different actor telemetry on replay")
        sources[key] = digest
    turns = {k: v["reversals"] for k, v in audit["pedestrians"].items() if v["reversals"]}
    return dict(actor_clock="simworld-50Hz", recording_hz=60, sources_sha256=sources, reports_sha256=reports,
                cadence_sha256=hashlib.sha256(Path(cadence.__file__).read_bytes()).hexdigest(),
                duplicate_rows=audit["frames"]-audit["actor_ticks"], review_reversals=turns, **audit)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("replay", type=Path)
    parser.add_argument("proof", type=Path)
    args = parser.parse_args()
    evidence = compare(args.original, args.replay, args.proof)
    with (args.proof/"actor_clock.json").open("x") as f:
        json.dump(evidence, f, indent=2, allow_nan=False)
    print("actor ticks", evidence["actor_ticks"], "repeated rows", evidence["duplicate_rows"],
          "reversals for review", evidence["review_reversals"])


if __name__ == "__main__":
    main()
