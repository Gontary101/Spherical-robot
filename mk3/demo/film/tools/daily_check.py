"""Read-only admission checks for the eight daily-round recording extracts.

Compare released code to the compiled plant, both capture reports to one
another and each clip to the measured mission. No geometry authorization.
"""
import hashlib
import json
import math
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
    need(not report["unintended_touches"], "unplanned contact")
    need(not report["issues"], "unresolved mission findings")
    ball = report["ball_hits"]
    need(ball["verified"] is True and ball["events"] and ball["touches"] and ball["onsets"] and ball["touch"],
         "missing evidence for the scheduled football impact")
    need(ball["touches"] == score["touches"] and all(t["thing"] == "ball0_0" for t in ball["touches"]),
         "unexpected contact outside the scheduled football impact")
    need(len(ball["events"]) == len(ball["touches"]) == score["score"]["touches"] == report["official_touches"] == 1,
         "unexpected number of football impacts")
    need(ball["events"] == [e for e in score["events"] if e["event"] == "ball_hits"], "different football event")
    need(ball["mass_kg"] == .43 and ball["speed_m_s"] == 5., "different football mass or launch speed")
    target = ball["touches"][0]
    key = target["part"] + " / ball0_0"
    need(key in ball["touch"] and key in ball["onsets"] and ball["onsets"][key], "missing football force history")
    need(abs(target["t"] - ball["touch"][key][0]) <= .01, "impact time changed")
    geometry = report["ball_geometry"]
    near = geometry["nearest"]
    need(len(near) == 8 and all(v["distance_m"] >= 0 for v in near.values()), "football and pedestrian overlap")
    velocity = geometry["incoming_m_s"]
    need(len(velocity) == 3 and math.isclose(.5 * ball["mass_kg"] * sum(v * v for v in velocity),
                                           geometry["incoming_translational_J"], rel_tol=1e-10),
         "inconsistent incident energy")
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
                "unintended_touches", "actor_overlaps", "issues"):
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
    need(not metrics["scrapes"] and set(metrics["concerns"]) == {"contact"}, "unresolved parent findings")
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
    air = metrics["info"]["substep_air"]
    need(air["samples"] == round(metrics["score"]["seconds"] * 500) + 1 and air["chord_bound_m"] > 0
         and air["per_person"], "incomplete pedestrian clearance")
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
    except (OSError, KeyError, TypeError, ValueError, AttributeError) as exc:
        return f"daily round not admitted: {exc}"
