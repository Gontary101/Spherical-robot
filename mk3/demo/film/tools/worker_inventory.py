"""Read-only preflight on an assigned Blender machine. No image generation.

Use the same checkout, environment, GPU and Blender interpreter as the worker.
    FILM_DEVICE=GPU python tools/worker_inventory.py edit.json shot
"""
from pathlib import Path
import os
import shutil
import subprocess
import sys

from frame_batches import contract, digest, need, read


def inspect(edit, sid):
    home = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(home))
    import filmspec as fs
    plan = fs.film()
    s = fs.shot(plan, sid)
    row, = [x for x in edit["shots"] if x["id"] == sid]
    need([v["id"] for v in plan["shots"]] == [v["id"] for v in edit["shots"]], "different shot list")
    need(plan["total"] == edit["frames"] and (s["n"], s["start"]) == (row["n"], row["start"]), "different timeline")
    for path, sha in edit["sources"].items():
        if path == "fonts":
            for name, value in sha.items():
                need(digest(home / "fonts" / name) == value, f"wrong font {name}")
        elif path == "film":
            need(digest(Path(os.environ.get("FILM") or home / "film.json")) == sha, "wrong film plan")
        elif path == "robot.json":
            need(digest(Path(fs.ROBOT) / path) == sha, "wrong robot metadata")
        elif path == "freeze":
            need(digest(Path(fs.FROZEN)) == sha, "wrong freeze report")
        else:
            need(digest(home / path) == sha, f"changed source {path}")
    need(not os.environ.get("SCENE") and not os.environ.get("LIGHT"), "scene override")
    need(os.environ.get("FILM_WIND") != "0" and os.environ.get("FILM_AIR") != "0", "disabled effects")
    need(os.environ.get("FILM_DEVICE") == "GPU", "wrong device")
    need(not fs.frozen(), "local CAD does not match the freeze")
    need(not fs.pinned(s) and not fs.leaves(s), "unconfirmed scene or leaves")
    expected = dict(row["made_of"], world=row["scene"])
    need(fs.inputs(s) == expected, f"worker inputs differ for {sid}")
    result = Path(fs.OUT) / "raw/final" / sid
    if result.exists():
        if (result / "inputs.json").exists():
            need(read(result / "inputs.json") == expected, "incompatible prior frames")
        else:
            need(not any(result.glob("f*.json")), "prior frames without identity")
    output = Path(fs.OUT).resolve()
    while not output.exists():
        output = output.parent
    need(output.is_dir() and os.access(output, os.W_OK), "unwritable output")
    import blender_film as bf
    need(bf.bpy.app.version == (5, 0, 1), "different Blender version")
    need(not bf.DIET and bf.Q["final"] == dict(w=1920, h=1080, spp=192, noise=.03), "wrong final profile")
    need(bf.gpu() == "GPU", "no compatible GPU")
    prefs = bf.bpy.context.preferences.addons["cycles"].preferences
    devices = [d for d in prefs.devices if d.use]
    need(len(devices) == 1 and devices[0].type in ("OPTIX", "CUDA"), "expected one active Cycles GPU per worker")
    need(bf.card_status()[1], "cannot confirm a single GPU and read its memory use")
    summary = subprocess.check_output(["nvidia-smi", "--query-gpu=name,memory.total,memory.free,driver_version",
                                       "--format=csv,noheader"], text=True).strip()
    print("Edit", edit["sha256"], "shot", sid, "engine", devices[0].type, flush=True)
    print(summary, "free GiB on output volume", round(shutil.disk_usage(output).free / 2**30, 2))
    print("Entry point", "robot_shots.py" if "show" in s else "blender_film.py")


if __name__ == "__main__":
    inspect(contract(Path(sys.argv[1])), sys.argv[2])
