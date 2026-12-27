"""Rebuild one saved get-up case and repeat the two independent audits.

The archive can share the central survey across runs. Sensor packets and
positions are always read from the selected run. No archived code is loaded.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys

from case import check


def recover(mk3, source, target, survey):
    bench = mk3 / "bench/getup"
    sys.path.insert(0, str(bench))
    from snapshot import build

    if (source / "demo/rec/getup.json").is_file():
        rec = source / "demo/rec/getup.json"
        source = source / "autonomy/tools/getup/proof"
    else:
        rec = source / "getup.json"
    files = {"getup.json": rec, "survey.npz": survey or source / "survey.npz",
             "recovery.npz": source / "recovery.npz", "actual.npy": source / "actual.npy"}
    evidence = source / "evidence.json"
    info = json.loads(evidence.read_text())
    for name, path in files.items():
        if hashlib.sha256(path.read_bytes()).hexdigest() != info["files"][name]:
            raise ValueError(f"{name} does not match the recorded take")
    target.mkdir(parents=True, exist_ok=False)
    run = target / "run"
    run.mkdir()
    if build(run / "snapshot") != info["manifest"]:
        raise ValueError("the controller or its dependencies differ from the recording")
    for name, path in files.items():
        shutil.copyfile(path, run / name)
    shutil.copyfile(evidence, run / evidence.name)
    return check(mk3, target)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mk3", type=Path, required=True, help="prepared simulator")
    parser.add_argument("--survey", type=Path, help="path to shared survey.npz")
    parser.add_argument("source", type=Path, help="saved run or staged mk3 directory")
    parser.add_argument("target", type=Path, help="new directory outside the release")
    opt = parser.parse_args()
    sys.exit(recover(opt.mk3.resolve(), opt.source.resolve(), opt.target.resolve(), opt.survey))
