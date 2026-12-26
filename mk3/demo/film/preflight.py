"""Read-only inventory of planned film shots and existing simulation evidence.

Run python mk3/demo/film/preflight.py. JSON to stdout, exit 0 for no known
blockers, 1 for blockers, 3 for an incomplete check. No render, recording,
asset generation, archive extraction or hardware validation.
"""
import json
import math
import os
from pathlib import Path
import sys
import tarfile

import filmspec as FS


def archived(folder):
    """Inspect one JSON at a time. An archive is never a live recording."""
    evidence = {}
    for path in sorted(folder.glob("*.tar.xz")):
        with tarfile.open(path, "r|xz") as files:
            for entry in files:
                name = Path(entry.name)
                if entry.isfile() and name.suffix == ".json" and len(name.parts) == 1:
                    if name.stem in evidence:
                        raise ValueError(f"duplicate archive entry {name}")
                    with files.extractfile(entry) as stream:
                        evidence[name.stem] = FS.load_limits(json.load(stream))
    return evidence


def planned(film, live, archive):
    """Follow filmspec.film's choices, retaining missing shots in the intended order."""
    rows = []
    for s in film["shots"]:
        sid = s["id"]
        group = s.get("instead_of", sid)
        if film.get("choice", {}).get(group, group) != sid:
            continue
        names = (f"round_{sid}", f"{s['rec']}_{sid}", s["rec"])
        rec = next((name for source in (live, archive) for name in names if name in source), s["rec"])
        source = "live" if rec in live else "archive" if rec in archive else "missing"
        rows.append(dict(s, rec=rec, source=source, n=round(film["fps"] * s["dur"])))
    ids = {s["id"] for s in rows}
    if len(ids) != len(rows) or not ids or not set(film.get("choice", {}).values()) <= ids:
        raise ValueError("empty plan, duplicate shot ID or unavailable choice")
    # A fallback is used only when its preferred recording is absent.
    present = {s["id"] for s in rows if s["source"] == "live"}
    replaced = {s["only_without"] for s in rows if "only_without" in s and s["id"] in present} - present
    return [s for s in rows if s["id"] not in replaced
            and ("only_without" not in s or s["only_without"] in replaced)]


def duration(shots, fps, omit=()):
    frames = sum(s["n"] for s in shots if s["id"] not in omit)
    return dict(frames=frames, seconds=round(frames / fps, 3), in_range=80 * fps <= frames <= 130 * fps)


def controller(name):
    """Check the released model independently, even before a recording exists."""
    home = Path(FS.RELEASED, name)
    if name in ("rolling", "getup"):
        # Match the inventory required by the guided replay itself. The free
        # rolling controller enters through rolling_driver.py.
        from tools import guided
        required = guided.files(name)
    else:
        required = ("control/lowlevel.py", "sim/model.py", "spec.py")
    if not all((home / f).is_file() for f in required):
        return f"missing controller or simulation for {name}"
    files = sorted(p for folder in ("control", "sim", ".") for p in (home / folder).glob("*.py"))
    snapshot = FS._released(str(home), tuple(FS._stamp(str(p)) for p in files))
    active = FS._released(FS.MK3, tuple(FS._stamp(os.path.join(FS.MK3, p)) for p in ("sim/model.py", "spec.py")))
    if snapshot["table"] != active["table"] or snapshot["masses"] != active["masses"]:
        return f"{name} mass table or compiled body data differ from current simulation"
    if name == "daily_guided":
        from tools import daily_check
        return daily_check.check(home, compiled=snapshot)


def motion(receipt, samples=None):
    """Both the mesh and the independent controller table must cover a moving shot."""
    if receipt is None:
        return "no motion proof in joints.json"
    def metrics(record):
        if not isinstance(record, dict) or type(record.get("looks")) is not int or record["looks"] <= 0:
            return "missing mesh checks in joints.json"
        values = record.get("air")
        if (not isinstance(values, list) or len(values) != 2 or
                not all(type(v) in (float, int) and math.isfinite(v) for v in values) or
                values[0] <= 0 or values[1] < 0):
            return "missing or invalid arm clearance in joints.json"
    if why := metrics(receipt):
        return why
    if receipt.get("checker") != FS.sha(str(Path(__file__).with_name("joints.py"))) or not receipt.get("checker"):
        return "different motion checker in joints.json"
    if (type(receipt.get("samples")) is not int or receipt["samples"] < 2 or
            (samples is not None and receipt["samples"] != samples)):
        return "incomplete sample coverage in joints.json"
    if receipt.get("timeline") != FS.sha(FS.__file__) or not receipt.get("timeline"):
        return "different film timeline in joints.json"
    tracks = receipt.get("tracks")
    if not isinstance(tracks, dict) or set(tracks) != {"source", "film"}:
        return "missing source or film trajectory in joints.json"
    for record in tracks.values():
        if why := metrics(record):
            return why
        if type(record.get("samples")) is not int or record["samples"] != receipt["samples"]:
            return "incomplete sample coverage in joints.json"
        if record.get("bad") != []:
            return "unchecked or colliding trajectory in joints.json"
    if (receipt.get("bad") != [] or receipt["looks"] != sum(t["looks"] for t in tracks.values())
            or receipt["air"] != min(t["air"] for t in tracks.values())):
        return "inconsistent trajectory summary in joints.json"


def coverage(shot, receipt):
    """Every selected frame must be covered by the appropriate geometry check."""
    method = "pairs" if {"layout", "build"} & set(shot.get("show") or {}) else (
        "exploded" if shot.get("explode") is not None else "meshes")
    data = receipt.get("coverage") if isinstance(receipt, dict) else None
    if (not isinstance(data, dict) or type(data.get("frames")) is not int
            or data["frames"] != shot["n"] or data.get("method") != method
            or (method != "pairs" and data.get("shutter") != shot["camera"].get("shutter", .5))
            or receipt.get("steps") is not True or type(receipt.get("every")) is not int
            or receipt["every"] != 1):
        return "missing or incomplete geometry coverage in verified.json"


def inspect(path=None):
    f = FS.plan(path)
    fps = f["fps"]
    issues, errors = {}, []

    def note(reason, sid=None):
        if reason:
            targets = issues.setdefault(reason, [])
            if (sid or "*") not in targets:
                targets.append(sid or "*")

    def check(label, fn, default=None):
        try:
            return fn()
        except (Exception, SystemExit) as exc:
            errors.append(f"{label}: {type(exc).__name__} {str(exc)[:180]}")
            return default

    archive = check("recording archives", lambda: archived(Path(FS.HERE).parent / "recordings"), {})
    live = {p.stem for p in Path(FS.REC).glob("*.json") if p.is_file()}
    shots = planned(f, live, archive)
    # Use the renderer's actual timing and camera evaluation for live data, never
    # let its omission of unavailable shots shorten the planned timeline.
    active = check("recording selection", lambda: FS.film(path), {"shots": [], "missing": {}})
    resolved = {s["id"]: s for s in active["shots"]}
    freeze = check("freeze", FS.frozen)
    note(freeze)
    if f.get("test"):
        note("test plan, not eligible for final frames")
    if os.environ.get("LIGHT") or os.environ.get("SCENE") in ("any", "boxes"):
        note("scene override intended for drafts or checks")
    home, robot, out = Path(FS.HERE), Path(FS.ROBOT), Path(FS.OUT)

    def require(p, sid=None):
        if not (p.is_file() and p.stat().st_size):
            note("missing or empty " + p.name, sid)

    for name in ("robot.glb", "robot.json"):
        require(robot / name)
    require(Path(FS.MK3, "out", "pad_on_edge.json"))
    for weight in ("Regular", "Light", "Medium", "SemiBold"):
        require(home / "fonts" / f"Poppins-{weight}.ttf")
    for name in ("people.blend", "gaits.npz"):  # render.py syncs both with every shot
        require(home / "assets" / name)

    def results(name):
        p = out / (name + ".json")
        return check(name, lambda: json.loads(p.read_text()), {}) if p.is_file() else {}

    verified, joints = results("verified"), results("joints")
    controls, worlds, timeline = {}, {}, []
    start = 0
    for s in shots:
        sid, name, scene = s["id"], s["rec"], s.get("scene", "campus")
        timeline.append(dict(id=sid, start=start, frames=s["n"], rec=name, source=s["source"]))
        start += s["n"]
        if scene not in worlds:
            asset = Path(FS.world(s))
            worlds[scene] = (check(scene, lambda: FS.pinned(s)) if asset.is_file() and asset.stat().st_size
                             else f"missing or empty {scene} scene ({asset.name})")
        note(worlds[scene], sid)
        if sid not in verified:
            note("no every-frame verification in verified.json", sid)
        else:
            note(coverage(s, verified[sid]), sid)
        if not FS.posed(s):
            note(motion(joints.get(name)), sid)
            c = s["controller"]
            if c not in controls:
                controls[c] = check(c, lambda: controller(c))
            note(controls[c], sid)
        show = s.get("show", {})
        if show:
            require(robot / "parts.json", sid)
            if set(show) & {"build", "until"}:
                for key in ("sequence.json", "robot_build.json"):
                    require(robot / key, sid)
            if set(show) & {"layout", "build"}:
                require(robot / "robot_layout.json", sid)
                if not (robot / "robot_proof.json").is_file():
                    note("missing robot_proof.json", sid)
                else:
                    from tools import robot_build
                    for kind in (["layout", "build"] if "build" in show else ["layout"]):
                        if check(f"{sid} {kind}", lambda: robot_build.proven(kind)):
                            note(f"{kind} collision proof has faults", sid)
        if scene == "campus":
            require(home.parent / "world" / "fall_out.json", sid)
            if sid not in resolved:
                note("leaf clearance unconfirmed without selected take", sid)
        if s["source"] != "live":
            note("archived only" if s["source"] == "archive" else "no recording", sid)
            continue
        if sid not in resolved or resolved[sid]["rec"] != name:
            note(active["missing"].get(sid, "could not resolve recording"), sid)
            continue
        shot = resolved[sid]

        def validate():
            r = FS.rec(name)
            if not FS.posed(shot):
                note(motion(joints.get(name), len(r["t"])), sid)
            if shot["controller"] == "daily_guided" or name.startswith("round_"):
                from tools import daily_check
                note(daily_check.check(Path(FS.RELEASED, daily_check.NAME), shot=shot,
                                       path=Path(FS.REC, name + ".json"), recording=r), sid)

            if scene == "campus":
                distance, frame = FS.nearest(f, shot)
                if distance < FS.NEAR:
                    note(f"person {distance:.3f} m from camera in frame {frame}, minimum {FS.NEAR:g} m", sid)
            if not FS.posed(shot):
                note(FS.load_limits(r), sid)
                if r["info"].get("candidate_mass_file") or r["info"].get("assumed_recovery_clearance"):
                    note("diagnostic take or assumed recovery clearance", sid)
                if shot["from"] < 0 or FS.rec_time(f, shot, shot["n"] - 1) > (len(r["t"]) - 1) / r["hz"]:
                    note("shot runs beyond recorded samples", sid)
            if not freeze:
                note(FS.fit(shot), sid)
            note(FS.leaves(shot), sid)
            if sid in verified:
                note(FS.proven(shot), sid)
                if show and verified[sid]["made_of"].get("section") != FS.inputs(shot)["section"]:
                    note("verification used different robot section inputs", sid)
        check(sid, validate)

    full = duration(shots, fps)
    if not full["in_range"]:
        note("duration outside 80–130 s")
    stale = {}
    for name, why in archive.items():
        stale.setdefault(why or "loads present, archive only", []).append(name)
    return dict(status="incomplete" if errors else "blocked" if issues else "clear", fps=fps, planned=full,
                live_frames=active.get("total"),  # availability only, even rejected takes can resolve
                without_getup_stairs=duration(shots, fps, {"getup", "stairs"}),
                without_getup_stairs_lane=duration(shots, fps, {"getup", "stairs", "lane"}),
                shots=timeline, archives=stale, blockers=issues, errors=errors)


def main():
    try:
        report = inspect()
    except (Exception, SystemExit) as exc:
        report = dict(status="incomplete", errors=[f"{type(exc).__name__}: {exc}"])
    print(json.dumps(report, separators=(",", ":"), ensure_ascii=False))
    return {"clear": 0, "blocked": 1, "incomplete": 3}[report["status"]]


if __name__ == "__main__":
    sys.exit(main())
