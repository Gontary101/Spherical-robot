"""Build the isolated recovery controller with the live guided plant and unmodified C7 sources."""

import hashlib
import json
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
MK3 = HERE.parents[1]
C7 = MK3 / "autonomy/tools/c7"
# The guided model at 30a80e1. Pin the complete source, including the inertia table.
PLANT = {
    "sim/model.py": "976d8630e31e06911fccfe7f4522036804fa685550e297dc1772b928aa375459",
    "sim/worlds.py": "3f0f432f46c5ee29025fbf98797f01ce55d9e81709738a5ca55c77023139fa0d",
    "sim/arm_shapes.json": "d1410e9e055d680ad6e4472f99e91dc0e9d76931a2acdc1a52daf1040e54afd2",
    "spec.py": "4ea7093bf23029f0ffe464902ce3667cdc4f9965006351ded30f714303ae72a3",
}
AUTONOMY = "fast health local_planner match paths perception planner play simworld stack".split()
WORLD = "demo/record.py demo/campus.py demo/film/takes.py demo/film/mapped.py demo/film/steps.py demo/film/filmspec.py demo/world/layout.py demo/world/quarter.py demo/world/quarter.json".split()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inventory(path):
    return {
        p.relative_to(path).as_posix(): digest(p)
        for p in sorted(path.rglob("*"))
        if p.is_file() and "__pycache__" not in p.parts and p.name != "manifest.json"
    }


def sources():
    plant = {k: digest(MK3 / k) for k in PLANT}
    if plant != PLANT:
        raise ValueError("the active simulation differs from the guided release under test")
    if digest(C7 / "spec.py") != PLANT["spec.py"]:
        raise ValueError("C7 electrical specification differs from the active model")
    files = WORLD + [f"autonomy/{k}.py" for k in AUTONOMY]
    return dict(
        plant=plant,
        c7=inventory(C7),
        driver=inventory(HERE / "control"),
        patch=digest(HERE / "braked.patch"),
        harness=digest(HERE / "take.py"),
        dependencies={k: digest(MK3 / k) for k in files},
    )


def check(home):
    manifest = json.loads((home / "manifest.json").read_text())
    if manifest["inputs"] != sources() or manifest["files"] != inventory(home):
        raise ValueError("candidate or source changed")
    if any(manifest["files"][k] != v for k, v in PLANT.items()):
        raise ValueError("candidate plant mismatch")
    return digest(home / "manifest.json")


def build(home):
    home = Path(home).resolve()
    if home.exists():
        raise FileExistsError(home)
    source = sources()
    with tempfile.TemporaryDirectory(dir=home.parent) as tmp:
        stage = Path(tmp) / "snapshot"
        shutil.copytree(C7 / "control", stage / "control", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        (stage / "sim").mkdir()
        for k in PLANT:
            shutil.copyfile(MK3 / k, stage / k)
        subprocess.run(
            ["patch", "--batch", "--fuzz=0", "-p1", "-i", str(HERE / "braked.patch")], cwd=stage, check=True
        )
        for f in (HERE / "control").glob("*.py"):
            dest = stage / "control" / f.name
            if dest.exists():
                raise FileExistsError(dest)
            shutil.copyfile(f, dest)
        manifest = dict(inputs=source, files=inventory(stage))
        (stage / "manifest.json").write_text(json.dumps(manifest, sort_keys=True, indent=2) + "\n")
        check(stage)
        stage.rename(home)
    return check(home)
