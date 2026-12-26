"""Reproduce the delay-aware controller and its 2 ms telemetry in a private bench."""

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent))
from stair_crest import build as crest
from stair_crest.travel import meter

LOCK = json.loads((HERE / "lock.json").read_text())
# The published 27 bench, then the delay estimator, wheel-load transfer
# and slip-sensitive force reserve. Pin each intermediate implementation.
STAGES = {
    27: ("pending", LOCK["ctlb.py"]),
    28: ("delay", "8e2a7edf2176a5b7e67fbcaa145cb8f461e0d4990651ead2ee37e8836d61d614"),
    29: ("radial", "87229a703870232edabe3e5fda31f737fda37e39f5a342585b34cc64f595240a"),
    30: (
        "traction",
        "d55f89637c2b2bd91547b2058968dd82b61703b1c71476602651aa789a8e470c",
    ),
    31: (
        "reserve",
        "986d0db5897288c58bf3579bbd247929f258e4ac57dccc3b0e1243620a934513",
    ),
    32: (
        "braking",
        "e6127cb429e64e464d7c209264be287b073bd3a26f9e1c32b7193a31dca62c90",
    ),
    33: (
        "windowed",
        "d01156841f347bebea1ef2426471a29cb966629606a59402077af5a142300f33",
    ),
    34: (
        "headroom",
        "4e85e5c7b0006c365b238cc3f8a3dfd612e2791e5a47ce16cec7a0f1d0e13e9e",
    ),
    35: (
        "braked",
        "9e0d624c2e10571f6ff00ab6fa8ae63a33de2814e75a1454be4362d9c01c28f8",
    ),
}
DEFAULT = 30


def verify(dest, revision=DEFAULT):
    if json.loads((dest / "manifest.json").read_text()) != crest.MANIFEST:
        raise ValueError("base manifest changed")
    files = crest.MANIFEST["reference"] | crest.MANIFEST["changes"] | LOCK
    files["ctlb.py"] = STAGES[revision][1]
    files["crest.patch"] = crest.MANIFEST["patch"]
    crest.check_files(dest, files)
    return dest


def apply(work, change):
    src = (HERE / (change + ".patch.in")).read_text().replace("@SPACE@", " ")
    subprocess.run(
        ["patch", "--batch", "--forward", "--fuzz=0", "--silent", "-p1"],
        input=src.encode(),
        cwd=work,
        check=True,
    )


def build(dest, revision=DEFAULT):
    if revision not in STAGES:
        raise ValueError(f"unknown crest revision {revision}")
    dest = dest.resolve()
    if dest.exists():
        raise FileExistsError(dest)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        work = crest.build(Path(tmp) / "bench")
        for change in ("dual", "project", "rear"):
            apply(work, change)
        for stage, (change, digest) in STAGES.items():
            apply(work, change)
            crest.check_files(work, {"ctlb.py": digest})
            if stage == revision:
                break
        roll = work / "roll.py"
        roll.write_text(meter.instrument(roll.read_text()))
        for name in ("meter.py", "worker.py", "jobs.json"):
            shutil.copyfile(HERE / name, work / name)
        verify(work, revision)
        work.replace(dest)
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--revision", type=int, choices=STAGES, default=DEFAULT)
    args = parser.parse_args()
    print((verify if args.verify else build)(args.directory, args.revision))
