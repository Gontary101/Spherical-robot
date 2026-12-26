"""Find campus film takes by mission leg on one continuous daily round.

On the recording host, use the same archive that produced the simulation.
No trajectory fitting, resampling, loads reset or camera changes. Preserves
incomplete and failed parent status, including all unused portions of the run.
The optional archive comparison proves only which source files are present.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import numpy as np

from campus_extract import digest, extract
import filmspec as F


def sources(archive, root):
    files = {}
    with zipfile.ZipFile(archive) as source:
        for entry in source.infolist():
            if entry.is_dir():
                continue
            path = (root / entry.filename).resolve()
            if not path.is_relative_to(root.resolve()) or entry.filename in files:
                raise ValueError(f"unsafe or duplicate entry: {entry.filename}")
            checksum = hashlib.sha256(source.read(entry)).hexdigest()
            if digest(path) != checksum:
                raise ValueError(f"source differs: {entry.filename}")
            files[entry.filename] = checksum
    if not {"mk3/control/wbc.py", "mk3/sim/model.py", "mk3/demo/record.py",
            "mk3/autonomy/play.py", "mk3/demo/world/quarter.json"}.issubset(files):
        raise ValueError("incomplete source archive")
    return dict(archive_sha256=digest(archive), files=files)


def intervals(xy, hz, score, shots):
    """Stop at a missing leg, never substitute a crossing in the opposite direction."""
    if score["mission"] != "daily_round":
        raise ValueError("daily_round required")
    steps = score["steps"]
    if [q["step"] for q in steps] != list(range(len(steps))):
        raise ValueError("missing or reordered mission steps")
    t, (x, y) = np.arange(len(xy)) / hz, xy.T
    result, missing = {}, {}

    def add(name, leg, place, where, lead=0., before=2., after=2.):
        s = shots[name]
        if len(steps) <= leg or steps[leg]["place"] != place or not steps[leg]["ok"]:
            missing[name] = f"leg {leg + 1} to {place} incomplete"
            return
        start, stop = steps[leg-1]["t"], steps[leg]["t"]
        indices = np.flatnonzero((t >= start) & (t < stop) & where)
        if not len(indices):
            missing[name] = "route misses the camera cue"
            return
        cue = t[indices[0]]
        # Fixed in-points in film.json already specify the left margin.
        a = cue - lead - (before if isinstance(s["from"], dict) else s["from"])
        b = cue - lead + s["dur"] * s.get("speed", 1.) + after
        if a < 0 or b > len(t) / hz:
            missing[name] = "missing head or tail frames"
            return
        result[name] = dict(start=round(a, 1), stop=round(b, 1), cue=cue,
                            leg=leg+1, place=place)

    add("zebra", 6, "crossing_east", (x > -5.31) & (x < -4.) & (y < -17.75), .2, 3., 4.)
    add("kerb_low", 6, "crossing_east", (x > F.number("X_KERB - 0.24")) & (y < -15), .7, 3.5, 3.)
    add("people", 7, "bookshop", (y > -11.2) & (x > 4.) & (x < 9.), after=4.)
    add("wide", 7, "bookshop", (y > -5.) & (x > 4.) & (x < 9.), after=4.)
    # Southbound after bookshop. The x-only criterion in film.json is
    # already satisfied here. Clip starts as the robot leaves the shop.
    add("sense", 8, "stairs", (y < 12.2) & (x > F.number("X_BAND + 1.5")), -.6, 0., 4.)
    add("cafe", 10, "library_desk", x > F.number("X_SQ + 4.1"), before=3., after=3.)
    arrival = steps[10]["t"] if len(steps) > 10 else np.inf
    add("desk", 10, "library_desk", t >= arrival - shots["desk"]["dur"] - .4, after=2.)
    add("lane", 17, "lane_west", (y > 24.2) & (x < 19.), before=2., after=4.)
    return result, missing


def select(master, metrics, report):
    plan = json.loads((Path(F.HERE) / "film.json").read_bytes())
    shots = {s["id"]: s for s in plan["shots"] if s["rec"] == "round"}
    xy = np.reshape(master["bodies"]["base"], (-1, 7))[:, :2]
    selected, missing = intervals(xy, master["hz"], metrics["score"], shots)
    report.update(selected=selected, missing=missing, law=master["law"], masses=master["masses"],
                  control=master["control"], solids=F.solids(master["geoms"]),
                  onsets="onsets" in master, parent_load_error=F.load_limits(master))
    if missing:
        report["concerns"].append("missing shots")
    return [("round_" + name, v["start"], v["stop"]) for name, v in selected.items()]


def guide_windows(master, metrics, report):
    score, info = metrics["score"], master["info"]
    if score["mission"] != "follow_me":
        raise ValueError("follow_me required")
    hz = master["hz"]
    xy = np.reshape(master["bodies"]["base"], (-1, 7))[:, :2]
    guide = np.asarray(master["people"])[:, info["actors"].index("guide"), :3]
    if np.min(guide[:, 2]) < -5.:
        raise ValueError("guide off stage")
    t = np.arange(len(xy))/hz
    v = np.asarray(master["v"])
    axle_range = np.linalg.norm(xy-guide[:, :2], axis=1)
    report.update(law=master["law"], masses=master["masses"], control=master["control"],
                  solids=F.solids(master["geoms"]), onsets="onsets" in master, legs=[])
    windows = []
    a = 0.
    for j, st in enumerate(score["steps"]):
        b = st["t"]
        take = (a <= t) & (t < b)
        if b == a and st["ok"] is False:
            # If a blocked guide cannot enter a connected route, later
            # steps can terminate immediately at this same simulation time.
            report["legs"].append(dict(leg=j+1, start=a, end=b, goal=st["place"], ok=False,
                                       travelled_xy_m=0., mean_ground_m_s=None))
            report["concerns"].append(f"leg {j+1} failed before motion")
            continue
        if b <= a or not take.any():
            raise ValueError("invalid step timing")
        length = np.linalg.norm(np.diff(xy[take], axis=0), axis=1).sum()
        report["legs"].append(dict(leg=j+1, start=a, end=b, goal=st["place"], ok=st["ok"],
                                    travelled_xy_m=length, mean_ground_m_s=length/(b-a),
                                    v_m_s=np.percentile(v[take], [0, 5, 50, 95, 100]).tolist(),
                                    in_motion_s=float((np.abs(v[take]) >= .05).sum()/hz),
                                    forward_045_s=float((v[take] >= .45).sum()/hz),
                                    reverse_s=float((v[take] <= -.05).sum()/hz),
                                    axle_to_guide_m=np.percentile(axle_range[take], [0, 50, 100]).tolist()))
        if b - a >= 10:
            windows.append((f"follow_leg{j+1}", b-10., b))
        a = b
    return windows


def include_proof(root, proof):
    """Attach the exact reference and reports whose digests travel with every cut."""
    expected = json.loads((root / "audit.json").read_bytes())["daily_proof"]
    files = {name: (proof / (name+".json")).read_bytes() for name in ("manifest", "original", "replay")}
    for name in (*files, "metrics"):
        data = files[name] if name in files else (root / "metrics.json").read_bytes()
        if hashlib.sha256(data).hexdigest() != expected[name+"_sha256"]:
            raise ValueError(f"{name} changed after the replay check")
    trace = (proof/"impact.json").read_bytes()
    if any(hashlib.sha256(trace).hexdigest() != json.loads(files[k])["ball_geometry"]["trace_sha256"]
           for k in ("original", "replay")):
        raise ValueError("impact trace changed after the replay check")
    files["impact"] = trace
    first = [json.loads(files[k]).get("original_impact_sha256") for k in ("original", "replay")]
    if any(first):
        data = (proof/"original_impact.json").read_bytes()
        if first != [hashlib.sha256(data).hexdigest()]*2:
            raise ValueError("original impact trace changed after the replay check")
        files["original_impact"] = data
    for name, data in files.items():
        with (root / (name+".json")).open("xb") as stream:
            stream.write(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("metrics", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--guide", action="store_true")
    parser.add_argument("--proof", type=Path, help="directory with the daily manifest, original and replay reports")
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--root", type=Path, default=Path.cwd())
    args = parser.parse_args()
    evidence = sources(args.archive, args.root)
    if args.proof:
        package = json.loads((args.proof / "manifest.json").read_bytes())["packages"]
        current = evidence["files"].get("SHA256SUMS")
        if (args.guide or current not in package
                or any(package[current][k] != v for k, v in evidence.items())):
            raise ValueError("source archive differs from the frozen daily release")
    # Both inspected versions of Sim.advance update actors on the first
    # 2 ms integration step of every 20 ms. Keep whole 100 ms periods.
    known = {"017864a5aab897e0da9fcb076cfb7de848fc4d9da650a3590e7e4eb8aae2a2fa",
             "7b2742073e5241859efeb5377be44ac346fd1446184d677392fe9812cd924560"}

    def cuts(master, metrics, report):
        if evidence["files"].get("mk3/autonomy/simworld.py") in known:
            master["info"]["actor_clock"] = "simworld-50Hz"
        windows = (guide_windows if args.guide else select)(master, metrics, report)
        if any(round(t*60) % 6 for _, a, b in windows for t in (a, b)):
            raise ValueError("use complete actor clock periods")
        return windows

    status = extract(args.source, args.metrics, args.output, cuts, slim_except={"round_sense"}, proof=args.proof)
    (args.output / "sources.json").write_text(json.dumps(evidence, indent=2))
    (args.output / "metrics.json").write_bytes(args.metrics.read_bytes())
    if args.proof:
        include_proof(args.output, args.proof)
    with zipfile.ZipFile(str(args.output)+".zip", "x", zipfile.ZIP_DEFLATED, compresslevel=3) as z:
        for p in sorted(args.output.glob("*.json")):
            z.write(p, p.name)
    return status


if __name__ == "__main__":
    sys.exit(main())
