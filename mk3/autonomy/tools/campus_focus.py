"""Cross-check daily-round camera candidates with the film team's own code.

Report diagnostic mismatches before the Blender review. Does not issue a
release or update the film plan. Never patches out the CAD freeze requirement.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import numpy as np


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def mismatch(clip, released):
    changed = [name for name, value in clip["control"].items() if value != released["control"].get(name)]
    if not clip["control"].get("lowlevel.py"):
        changed.append("missing lowlevel.py")
    if clip["law"] != released["law"]:
        changed.append("tyre law")
    if clip["masses"] != released["masses"]:
        changed.append("body masses or inertia")
    return changed


def shot_checks(F, plan, s, r, out):
    import steps
    import unseen

    t = s["from"]
    times = (t, t + s["dur"] * s["speed"])
    margins = [times[0], (len(r["t"])-1)/r["hz"]-times[1]]
    parent = r["info"]["cut"]["mission_s"][0]
    q = F.quantities(s, r)
    jumps = [row for row in steps.recording(r) if row[1] > row[2]]
    deep = {k: v for k, v in r["touch"].items()
            if not k.startswith(("wheel", "cap")) and v[2] > (F.TIP_GIVES if k.startswith("tip") else .001)}
    result = dict(local_s=times, absolute_s=[parent+t for t in times], margin_s=margins, people=len(r["people"][0]),
                  offstage=list(r["offstage"]), controller=s["controller"], speed_max_m_s=float(max(q["speed"])),
                  step_max_m=float(max(q["step"])), force_error=F.load_limits(r), claims=F.claims(s, r),
                  speed_error=F.hasty(s, r), jumps=jumps, deep=deep, scrapes=r["scrapes"],
                  old_wall=unseen.touches(s, r), missing_overlay=[k for k in s["overlays"] if not r.get(k)],
                  onset_count=sum(map(len, r.get("onsets", {}).values())), fit=F.fit(s))
    if "onsets" not in r:
        result["missing_onsets"] = True
    # In-frame means projected by the camera. Occlusions and meshes need Blender.
    pixels = []
    for k in range(s["n"]):
        cam = F.camera(plan, s, k)
        p, _ = F.pose(r["B"]["base"], r["hz"], float(F.rec_time(plan, s, k)))
        uv, depth = F.project(cam, plan, p)
        pixels.append([*uv[0], depth[0]])
    a = np.asarray(pixels)
    result["base_pixels_depth"] = [a.min(axis=0).tolist(), a.max(axis=0).tolist()]
    result["base_outside"] = int(np.sum((a[:, 0]<0) | (a[:, 0]>plan["width"])
                                        | (a[:, 1]<0) | (a[:, 1]>plan["height"]) | (a[:, 2]<=0)))
    out.update(result)


def focus(root, archive, film, output):
    sys.path.insert(0, str(film.resolve()))
    import filmspec as F
    src = read(root / "sources.json")
    audit = read(root / "audit.json")
    metrics = read(root / "metrics.json")
    if src["archive_sha256"] != sha(archive):
        raise ValueError("unexpected archive")
    with zipfile.ZipFile(archive) as z:
        if src["files"] != {k: hashlib.sha256(z.read(k)).hexdigest() for k in z.namelist() if not k.endswith("/")}:
            raise ValueError("archived source mismatch")
    F.REC = str(root.resolve())
    plan = F.film()
    evidence = dict(archive_sha256=sha(archive), metrics_sha256=sha(root / "metrics.json"),
                    source_sha256=audit["source_sha256"], film_sha256=sha(film / "film.json"),
                    filmspec_sha256=sha(film / "filmspec.py"), controls={}, parent_concerns=audit["concerns"],
                    mission_passed=metrics["score"]["passed"], parent_load_error=audit.get("parent_load_error"),
                    recorded=metrics["score"]["seconds"], shots={})
    valid = not evidence["parent_concerns"]
    for name, meta in audit["clips"].items():
        item = evidence["shots"][name] = dict(sha256=meta["sha256"], concerns=meta["concerns"])
        path = root / (name+".json")
        if sha(path) != meta["sha256"]:
            raise ValueError("changed clip "+name)
        r = F.rec(name)
        info = r["info"]
        if (info["source_sha256"] != evidence["source_sha256"] or info["metrics_sha256"] != evidence["metrics_sha256"]
                or r["forces"] != metrics["forces"] or r["control"] != audit["control"]
                or r["masses"] != audit["masses"] or r["law"] != audit["law"] or F.solids(r["geoms"]) != audit["solids"]
                or info["cut"]["mission_s"] != meta["interval"] or info["loads"] != metrics["score"]["loads"]):
            raise ValueError("mismatch with parent take for "+name)
        if audit["solids"] not in read(Path(F.SCENES))["campus"]["solids"]:
            item["concerns"].append("different town")
        sid = name.removeprefix("round_")
        s = next((s for s in plan["shots"] if s["id"] == sid and s["rec"] == name), None)
        if not s:
            item["concerns"].append(plan["missing"].get(sid, "no matching film shot"))
        else:
            c = s["controller"]
            if c not in evidence["controls"]:
                home = Path(F.RELEASED) / c
                released = F._released(str(home), ())
                files = [p for pat in ("*.py", "control/*.py", "sim/*.py", "control/*.npz", "sim/*.json")
                         for p in home.glob(pat)]
                evidence["controls"][c] = dict(released, files={str(f.relative_to(home)): sha(f) for f in files})
            released = evidence["controls"][c]
            item["concerns"] += mismatch(r, released)
            for k in [*("control/" + f for f in r["control"]), "sim/arm_shapes.json", "sim/model.py",
                      "control/arm_air.npz", "spec.py"]:
                if k not in released["files"] or released["files"][k] != src["files"].get("mk3/" + k):
                    item["concerns"].append("archive controller mismatch: "+k)
            shot_checks(F, plan, s, r, item)
            if min(item["margin_s"]) <= 0.:
                item["concerns"].append("no exposure margin")
            keys = ("claims", "force_error", "speed_error", "jumps", "deep", "scrapes", "old_wall",
                    "missing_overlay", "missing_onsets", "base_outside", "fit")
            item["concerns"].extend(k for k in keys if item.get(k))
        valid &= not item["concerns"]
        print(name, item["concerns"], flush=True)
        F._recs.clear()
    output.write_text(json.dumps(evidence, indent=2, allow_nan=False, default=float))
    return int(not valid or not evidence["shots"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--archive", required=True, type=Path)
    p.add_argument("--film", required=True, type=Path, help="directory containing filmspec.py")
    p.add_argument("--out", required=True, type=Path)
    opts = p.parse_args()
    sys.exit(focus(opts.folder, opts.archive, opts.film, opts.out))
