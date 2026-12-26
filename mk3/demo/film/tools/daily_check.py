"""Read-only admission checks for the eight daily-round recording extracts.

Compare released code to the compiled plant, both capture reports to one
another and each clip to the measured mission. No geometry authorization.
"""
import hashlib
import json
import math
from pathlib import Path
import runpy
import re


NAME = "daily_guided"
SHOTS = ("wide", "zebra", "kerb_low", "people", "sense", "cafe", "desk", "lane")


def need(test, why):
    if not test:
        raise ValueError(why)


def sha(path):
    need(path.is_file() and not path.is_symlink(), f"missing or linked {path.name}")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    need(path.is_file() and not path.is_symlink(), f"missing or linked {path.name}")
    return json.loads(path.read_bytes())


def digest(value):
    return isinstance(value, str) and bool(re.fullmatch("[0-9a-f]{64}", value))


def inventory(root):
    files = {}
    for p in root.rglob("*"):
        rel = p.relative_to(root)
        if rel.parts[0] == "proof" or "__pycache__" in rel.parts:
            continue
        need(not p.is_symlink(), f"linked control source {rel}")
        if p.is_file():
            files[rel.as_posix()] = sha(p)
    return files


def plant(root, compiled):
    manifest = read(root / "proof/manifest.json")
    files = inventory(root)
    need(files == manifest["files"], "daily controller files differ from their manifest")
    baseline = inventory(root.parent / "c6_guided")
    need(set(baseline) <= set(files), "incomplete daily controller")
    need(all(files[k] == v for k, v in baseline.items() if k != "control/wbc.py"),
         "unexpected change outside the daily WBC")
    need(set(files) - set(baseline) <= {"control/free_roll.py"}, "extra control modules")
    if "control/free_roll.py" in files:
        need(files["control/free_roll.py"] == sha(root.parents[2] / "control/free_roll.py"), "different free roll source")
    need(compiled["control"]["wbc.py"] == "ccaf3d38cbd0", "wrong WBC revision")
    need("lowlevel.py" in compiled["control"], "missing low-level module")
    for field in ("masses", "law", "table"):
        need(manifest[field] == compiled[field], f"different daily controller {field}")
    need(compiled["control"] == manifest["control"],
         "different daily control module")
    return manifest


def mission(score, report):
    need(score["mission"] == "daily_round" and score["physics"] == "full" and score["camera"] == "final",
         "different mission, physics or sensors")
    need(score["passed"] is True and score["finished"] is True, "unfinished or failed daily round")
    need(score["steps"] and all(s["ok"] is True for s in score["steps"]), "incomplete route")
    need(not score["falls"] and not score["loads"]["beyond"] and not score["recorded_load_error"],
         "fall or force limit exceeded")
    need(not score["ways_mm"] and not report["actor_overlaps"], "non-robot actors overlap")
    need(not report["unintended_touches"] and report["unintended_refined"] == [], "unplanned contact")
    need(not report["issues"], "unresolved mission findings")
    ball = report["ball_hits"]
    need(ball["verified"] is True and len(ball["events"]) == 1, "missing evidence for the scheduled football launch")
    need(ball["events"] == [e for e in score["events"] if e["event"] == "ball_hits"], "different football event")
    event = ball["events"][0]
    need(event["zone"] == "square" and ball["mass_kg"] == .43 and ball["speed_m_s"] == 5.,
         "different football launch")
    need(ball["touches"] == score["touches"] and all(t["thing"] == "ball0_0" for t in ball["touches"]),
         "unexpected contact outside the scheduled football event")
    count = len(ball["touches"])
    need(count == score["score"]["touches"] == report["official_touches"] and count <= 1,
         "unexpected number of football impacts")
    geometry = report["ball_geometry"]
    near = geometry["nearest"]
    need(len(near) == 8 and all(math.isfinite(v["distance_m"]) and v["distance_m"] >= 0 for v in near.values()),
         "football and pedestrian overlap")

    def energy(velocity, measured):
        return (len(velocity) == 3 and math.isfinite(measured) and measured > 0
                and math.isclose(.5 * ball["mass_kg"] * sum(v * v for v in velocity), measured, rel_tol=1e-10))

    launch = geometry["launch"]
    first, last = launch["interval_s"]
    need(launch["verified"] is True and launch["event_s"] == event["t"] and abs(launch["range_m"] - 4.) < .1
         and event["t"] < first < last and energy(launch["velocity_m_s"], launch["translational_J"])
         and abs(launch["velocity_m_s"][2] - (9.81 * .4 - .3 / .8)) < .15, "unconfirmed football motion")
    # An uncounted strike can happen between the mission's 100 Hz checks.
    # Treat its complete force history exactly like a counted strike.
    need(ball["refined_only"] is (bool(ball["touch"]) and count == 0), "inconsistent official counter")
    if count or ball["refined_only"]:
        need(len(ball["touch"]) == 1 and ball["onsets"].keys() == ball["touch"].keys(),
             "missing or extra football force history")
        key, = ball["touch"]
        part, thing = key.split(" / ")
        a, b, depth = ball["touch"][key]
        need(part and thing == "ball0_0" and event["t"]+.6 <= a <= b <= event["t"]+1. and depth > 0
             and len(ball["onsets"][key]) == 1, "inconsistent football force history")
        first, last, peak, impulse = ball["onsets"][key][0]
        need((a, b) == (first, last) and peak > 0 and impulse > 0, "inconsistent football force history")
        tick = (round(a * 1e6) + 9999) // 10000
        need(count == int(tick * 10000 <= round(b * 1e6)), "100 Hz counter disagrees with contact interval")
        if count:
            target = ball["touches"][0]
            need(target["kind"] == "loose" and target["part"] == part
                 and .6 <= target["t"] - event["t"] <= 1. and target["t"] == tick/100,
                 "off-schedule football impact")
        need(energy(geometry["incoming_m_s"], geometry["incoming_translational_J"]), "inconsistent incident energy")
    else:
        need(ball["touch"] == {} and ball["onsets"] == {} and "incoming_m_s" not in geometry
             and "incoming_translational_J" not in geometry and "impact" not in geometry, "unreported football impact")
    need(report["force_samples"] >= round(score["seconds"] * 500), "missing load samples")


def replay(original, repeat):
    need(original["replay_exact"] is None and original["original_sha256"] is None,
         "unexpected parent on initial capture")
    need(repeat["replay_exact"] is True and repeat["original_sha256"] == original["source_sha256"],
         "no exact replay of this recording")
    for row in (original, repeat):
        for key in ("source_sha256", "metrics_sha256", "verdict_sha256", "manifest_sha256"):
            need(digest(row[key]), f"invalid {key}")
        need({"tau", "t", "v", "w", "bodies", "way", "onsets", "touch", "forces", "press"} <= row["columns"].keys(),
             "incomplete recording fingerprints")
        need(all(digest(v) for v in row["columns"].values()), "invalid recording digest")
    need(original["metrics_sha256"] != repeat["metrics_sha256"], "same run receipt supplied twice")
    need(repeat["differences"] == [], "daily replay reports differences")
    for key in ("case", "reference_sha256", "frames", "force_samples", "official_touches", "ball_geometry",
                "columns", "verdict_sha256", "manifest_sha256", "ball_hits",
                "unintended_touches", "unintended_refined", "actor_overlaps", "issues"):
        need(original[key] == repeat[key], f"daily replay differs at {key}")
    for key in ("recording_file", "metrics_file"):
        a, b = original[key], repeat[key]
        need(a["path"] != b["path"] and a["inode"] != b["inode"] and min(a["bytes"], b["bytes"]) > 0,
             f"same file or empty input for {key}")


def clip(path, shot, recording, audit, manifest):
    sid = shot["id"]
    name = "round_" + sid
    need(sid in SHOTS and shot["scene"] == "campus" and shot["controller"] == NAME
         and not shot.get("driver") and shot["rec"] == name, "daily clip or controller substitution")
    need(sha(path) == audit["clips"][name]["sha256"], f"different recording {name}")
    need(not audit["clips"][name]["concerns"], "open clip findings")
    info = recording["info"]
    need(info["mission"] == "daily_round" and not info["parent_concerns"], "unconfirmed parent")
    need(info["source_sha256"] == audit["source_sha256"], "wrong original recording")
    need(info["daily_proof"] == audit["daily_proof"], "wrong daily proof in clip")
    need(info["cut"]["mission_s"] == audit["clips"][name]["interval"], "wrong time window")
    need(info["cut"]["recording_s"] == info["cut"]["mission_s"], "different mission clock")
    need(info["actor_clock"] == "simworld-50Hz" and recording["hz"] == 60, "wrong sample clock")
    need(len(recording["t"]) == audit["clips"][name]["frames"], "truncated clip")
    for field in ("law", "masses", "control"):
        need(recording[field] == audit[field], f"clip {field} changed")
    need({"wbc.py", "lowlevel.py"} <= recording["control"].keys(), "missing driving modules")
    need(all(manifest["control"].get(k) == v for k, v in recording["control"].items()),
         "clip was driven by other files")


def packages(manifest):
    for ref, package in manifest["packages"].items():
        files = package["files"]
        need(digest(ref) and files["SHA256SUMS"] == ref, "wrong list of package files")
        need(digest(package["archive_sha256"]) and files["mass_properties.json"] == manifest["mass_sha256"],
             "different daily mass source")
        need(all(files["mk3/" + k] == v for k, v in manifest["files"].items()), "package has different driver")
    for start in manifest["starts"].values():
        need(start["mission"] == "daily_round" and start["manifest_sha256"] in manifest["packages"],
             "unconfirmed daily launch")
        need(start["recording"] and start["mass_sha256"] == manifest["mass_sha256"], "wrong launch options")
        need(all(manifest["control"].get(k) == v for k, v in start["controller"].items()), "wrong launch driver")
        need({"event": "landing slide target", "m_s": .4, "t": 0.0} in start["options"], "wrong steering target")


def canonical(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def verdict(metrics):
    score = {k: v for k, v in metrics["score"].items() if k not in ("ms", "wall")}
    return canonical(dict(metrics, score=score))


def clearance(info, score, geometry):
    """The measured minimum must belong to one of this run's walkers."""
    walkers = {name for name, kind in zip(info["actors"], info["who"], strict=True) if kind == "person"}
    air = info["substep_air"]
    distances = air["per_person"]
    need(walkers and walkers == set(distances) == set(geometry["nearest"]), "different pedestrian coverage")
    need(air["samples"] == round(score["seconds"] * 500) + 1 and
         all(math.isfinite(x) and x > 0. for x in (*distances.values(), air["endpoint_m"])) and
         air["chord_bound_m"] == min(distances.values()) == distances.get(air["bound_person"]),
         "incomplete pedestrian clearance")


def impact(proof, original, repeat, metrics):
    """Check the accepted substeps against the archived replay and recompute the vector balance."""
    checker = runpy.run_path(str(Path(__file__).resolve().parents[3] / "autonomy/tools/campus_balance.py"))
    path = proof / "impact.json"
    raw = read(path)
    strike, geometry = original["ball_hits"], original["ball_geometry"]
    trace = sha(path)
    need(trace == geometry["trace_sha256"] and raw["recording_sha256"] == repeat["source_sha256"]
         and raw["metrics_sha256"] == repeat["metrics_sha256"], "different replay trace")
    need(raw["start_s"] == 0 and raw["event_s"] == strike["events"][0]["t"]
         and raw["samples"] == repeat["force_samples"] and raw["observer_sha256"] == checker["OBSERVER"]
         and checker["digest"](raw["obstacles"]) == checker["OBSTACLES"], "different observer, world or clock")
    rows = raw["contacts"]
    obstacles = set(raw["obstacles"])
    physical = {k: v for k, v in metrics["touch"].items() if k.split(" / ")[-1] in obstacles}
    need(physical == strike["touch"], "unexpected obstacle contact in mission measurements")
    score = metrics["score"]
    need(score.get("refined_touches", rows) == rows
         and score["score"].get("refined_touches", len(rows)) == len(rows), "contact log differs")
    if not strike["touch"]:
        need(rows == [] and "impact" not in geometry, "unreported replay contact")
        # A miss still needs observations covering launch and the full flight.
        steps = raw["steps"]
        last = raw["event_s"]
        for i, step in enumerate(steps):
            need(0 < step["h"] <= .002 and abs(step["t"] - last - step["h"]) <= (1e-7 if not i else 1.1e-10),
                 "missing accepted steps for missed ball")
            last = step["t"]
        need(last >= raw["event_s"] + 1.099999, "incomplete flight of missed ball")
        return
    need(len(rows) == 1 and rows[0]["thing"] == "ball0_0" and len(rows[0]["records"]) == 1,
         "unexpected physical contact")
    result = checker["balance"](raw, trace, strike)
    need(result == geometry["impact"] and result["verified"] is True, "different impulse proof")
    # Accepted times in the touch and onset columns are rounded to microseconds.
    part = rows[0]["records"][0]["part"]
    sampled = [round(s["t"], 6) for s in raw["steps"] if round(s["t"] * 1e6) % 10000 == 0
               and any(c["other"] == part and c["depth_m"] > 0 for c in s["contacts"])]
    official = strike["touches"]
    need(bool(sampled) == bool(official) and (not sampled or sampled[0] == official[0]["t"]),
         "100 Hz contact count or time differs from the accepted trace")


def release(root, compiled):
    manifest = plant(root, compiled)
    packages(manifest)
    proof = root / "proof"
    audit = read(proof / "audit.json")
    original, repeat = (read(proof / f"{name}.json") for name in ("original", "replay"))
    replay(original, repeat)
    metrics = read(proof / "metrics.json")
    need(original["reference_sha256"] == sha(proof / "manifest.json"), "different source manifest")
    need(original["frames"] == metrics["frames"] and metrics["recording_saved"] is True, "missing recording")
    need(original["force_samples"] == metrics["forces"]["samples"], "different load coverage")
    touched = metrics["score"]["touches"] or metrics["score"].get("refined_touches")
    expected_concerns = ["contact"] if touched else []
    need(not metrics["scrapes"] and metrics["concerns"] == expected_concerns, "unresolved parent findings")
    contact = {k: v for k, v in metrics["touch"].items() if k.endswith(" / ball0_0")}
    need(contact == original["ball_hits"]["touch"], "mission football contact history changed")
    for field in ("forces", "press", "touch", "scrapes", "info"):
        need(original["columns"][field] == canonical(metrics[field]), f"changed mission column {field}")
    expected = {name + "_sha256": sha(proof / (name + ".json")) for name in ("manifest", "original", "replay", "metrics")}
    need(audit["daily_proof"] == dict(expected, ball_hits=original["ball_hits"]), "audit refers to different proofs")
    need(original["source_sha256"] == audit["source_sha256"], "audit of another mission")
    need(original["metrics_sha256"] == sha(proof / "metrics.json") and original["verdict_sha256"] == verdict(metrics),
         "mission metrics changed")
    need(not audit["missing"] and not audit["concerns"] and not audit["parent_load_error"] and audit["onsets"],
         "incomplete audit or unresolved findings")
    need(set(audit["clips"]) == {"round_" + name for name in SHOTS}, "missing or extra daily clips")
    need(compiled["law"] == audit["law"] and compiled["masses"] == audit["masses"], "different physics")
    mission(metrics["score"], original)
    impact(proof, original, repeat, metrics)
    def route(rows):
        return [(s["do"], s["place"]) for s in rows]

    need(route(metrics["score"]["steps"]) == route(manifest["mission"]["steps"]), "wrong mission route")
    ball, = [e for e in manifest["mission"]["on"] if e["event"] == "ball_hits"]
    need(ball["mass"] == original["ball_hits"]["mass_kg"] and ball["speed"] == original["ball_hits"]["speed_m_s"],
         "wrong football launch")
    key = original["manifest_sha256"]
    package = manifest["packages"][key]
    sources = read(proof / "sources.json")
    need(sources["archive_sha256"] == package["archive_sha256"], "wrong mission package")
    need(package["files"] == sources["files"], "different set of source files")
    need(all(sources["files"].get("mk3/" + k) == v for k, v in manifest["files"].items()), "missing controller sources")
    start = manifest["starts"][original["case"]]
    need(all(metrics["info"][k] == v for k, v in start.items()), "changed launch data")
    need(all(metrics["info"][k] == metrics["score"][k] for k in ("events", "loads")), "different mission log")
    clearance(metrics["info"], metrics["score"], original["ball_geometry"])
    need(start["manifest_sha256"] == key and start["controller"] == audit["control"]
         and start["geometry"] == audit["solids"], "no matching launch")


def check(root, *, compiled=None, shot=None, path=None, recording=None):
    """Return a blocker for missing or inconsistent mission evidence."""
    try:
        if compiled is not None:
            release(root, compiled)
        else:
            proof = root / "proof"
            manifest, audit = (read(proof / f"{name}.json") for name in ("manifest", "audit"))
            clip(path, shot, recording, audit, manifest)
            need(recording["info"]["metrics_sha256"] == sha(proof / "metrics.json"), "different metrics in clip")
            metrics = read(proof / "metrics.json")
            need(recording["forces"] == metrics["forces"], "different force record in clip")
            need(all(recording["press"][k][1:] == v[1:] for k, v in metrics["press"].items()),
                 "different peak wheel loads in clip")
    except (OSError, KeyError, TypeError, ValueError, AttributeError, IndexError) as exc:
        return f"daily round not admitted: {exc}"
