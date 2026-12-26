"""Read one 60 Hz campus take and extract raw candidate windows for review.

Use on the recording host. The full parent is decoded once in memory.
A failed mission stays flagged on every clip. No frame is synthesized.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import re
import sys

import cutrec
from campus_report import load_limits
import filmspec


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def parent(master, metrics, *, replay=None):
    info, score = master["info"], metrics["score"]
    if replay:
        from campus_replay import verified
        info["daily_proof"] = verified(*replay, master, metrics)
    if (master["hz"] != 60 or "cut" in info or score["physics"] != "full"
            or score["mission"] != info["mission"] or abs(master["t"][-1] - score["seconds"]) > .02
            or not 0 <= master["t"][0] <= .00201):
        raise ValueError("use a complete 60 Hz parent recording beginning at mission time zero")
    if any(master[k] != metrics[k] for k in ("forces", "press")):
        raise ValueError("parent loads disagree with metrics")
    if "loads" in info and info["loads"] != score["loads"]:
        raise ValueError("mission loads disagree with metrics")
    concerns = list(metrics.get("concerns", []))
    if "info" in metrics:
        if not metrics["recording_saved"] or any(info[k] != v for k, v in metrics["info"].items()):
            raise ValueError("wrong recording metadata")
        if info["controller"] != master["control"]:
            raise ValueError("recording controller changed")
    else:
        if metrics["start"] != 0. or abs(metrics["end"] - score["seconds"]) > 1e-6:
            raise ValueError("resumed window or wrong clock")
        concerns.append("legacy recording without package manifest")
    if replay:
        # The verifier ties this one planned launch to its full recording,
        # scenario, score, refined contacts and a distinct exact replay.
        if (len(score["touches"]) > 1 or score["touches"] != info["daily_proof"]["ball_hits"]["touches"]
                or score["mission"] != "daily_round" or "info" not in metrics):
            raise ValueError("unexpected contacts during the scripted throw")
        if info["daily_proof"]["ball_hits"]["touch"]:
            concerns = [s for s in concerns if s != "contact"]
    if not score["passed"] or score["falls"] or ((score["touches"] or score.get("refined_touches"))
                                                  and not replay) or score["ways_mm"]:
        concerns.append("mission, loads, contacts or actor overlaps")
    info["loads"] = score["loads"]
    if "who" not in info and info["mission"] == "follow_me":
        # Before explicit actor types, film.stage assumed everyone was a person.
        actors = ["person" + str(i) for i in range(5)] + ["lane0", "lane1", "lane2",
                                                           "car", "barrier", "dogball", "guide"]
        if info.get("actors") != actors or any(len(p) != len(actors) for p in master["people"]):
            raise ValueError("ambiguous actor order")
        info["who"] = ["person"] * 8 + ["car", "barrier", "ball", "person"]
    if reason := load_limits(master):
        concerns.append(reason)
    if master["scrapes"]:
        concerns.append("body scrape")
    return concerns


def extract(source, metrics_path, output, windows, *, slim_except=None, proof=None):
    output.mkdir(parents=True, exist_ok=False)
    metrics = json.loads(metrics_path.read_bytes())
    with (gzip.open if source.suffix == ".gz" else open)(source, "rb") as f:
        master = json.load(f)
    source_hash = digest(source)
    replay = (proof, source_hash, digest(metrics_path)) if proof else None
    concerns = parent(master, metrics, replay=replay)
    master["info"]["source_sha256"] = source_hash
    master["info"]["metrics_sha256"] = digest(metrics_path)
    master["info"]["parent_concerns"] = concerns
    report = dict(source_sha256=source_hash, concerns=concerns, clips={})
    if replay:
        report["daily_proof"] = master["info"]["daily_proof"]
    if callable(windows):
        windows = windows(master, metrics, report)
    for name, start, end in windows:
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", name) or name in report["clips"]:
            raise ValueError("give each window a distinct simple filename")
        start, end = float(start), float(end)
        label = master["info"].get("manifest_sha256") or "unverified source " + source_hash
        clip = cutrec.cut(master, start, end, 0., label, source,
                          slim=slim_except is not None and name not in slim_except)
        if clip["forces"] != master["forces"] or bool(load_limits(clip)) != bool(load_limits(master)):
            raise ValueError("clipping changed the parent's load verdict")
        path = output / (name + ".json")
        with path.open("x") as f:
            json.dump(clip, f, separators=(",", ":"), allow_nan=False)
        issues = []
        try:
            view = filmspec.load(str(path))
            if name == "round_sense":
                # Stale point overlays must never stand in for missing scans.
                for k, dt in (("points", .2), ("grid", .6)):
                    times = [i/60. for i, v in clip[k] if v]
                    if (not times or max(b-a for a, b in zip([0., *times], [*times, len(clip["t"])/60])) > dt):
                        issues.append("incomplete " + k)
            people = len(view["people"][0])
        except SystemExit as exc:
            issues.append(str(exc))
            people = None
        report["clips"][name] = dict(sha256=digest(path), interval=clip["info"]["cut"]["mission_s"],
                                      people=people, frames=len(clip["t"]), concerns=issues)
    (output / "audit.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return int(bool(concerns or any(v["concerns"] for v in report["clips"].values())))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("metrics", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cut", metavar=("NAME", "START", "END"), action="append", nargs=3, required=True)
    opt = parser.parse_args()
    sys.exit(extract(opt.source, opt.metrics, opt.output, opt.cut))
