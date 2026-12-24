"""Reproduce the crest21C stair experiment in an isolated C6 bench."""

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from hashlib import sha256
from pathlib import Path

HERE = Path(__file__).resolve().parent
BENCH = HERE.parent
sys.path.insert(0, str(BENCH))
import stair_transfer

MANIFEST = json.loads((HERE / "manifest.json").read_text())


def check_files(directory, hashes):
    for name, digest in hashes.items():
        path = directory / name
        if not path.is_file() or sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"missing or changed file {path}")


def unified_patch():
    """Restore the exact one-line profile and whitespace of the evaluated sources."""
    profile = json.loads((HERE / "profile.json").read_text())
    text = (HERE / "crest.patch.in").read_text()
    text = text.replace("@PROFILE@", json.dumps(profile, allow_nan=False))
    patch = text.replace("@SPACE@", " ").encode()
    if sha256(patch).hexdigest() != MANIFEST["patch"]:
        raise ValueError("the patch or trajectory table differs from crest21C")
    return patch


def verify(directory):
    """Check all locked inputs of a built bench, independently of its run logs."""
    directory = Path(directory)
    if json.loads((directory / "manifest.json").read_text()) != MANIFEST:
        raise ValueError("unexpected crest manifest")
    check_files(directory, MANIFEST["reference"] | MANIFEST["changes"])
    check_files(directory, {"crest.patch": MANIFEST["patch"]})
    return directory


def build(directory):
    """Start from stair_transfer --reference. Publish only after all hashes match."""
    dest = Path(directory).resolve()
    if dest.exists() and (not dest.is_dir() or any(dest.iterdir())):
        raise FileExistsError("use an empty directory")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        work = stair_transfer.build(Path(tmp) / "bench", reference=True)
        check_files(work, MANIFEST["reference"])
        (work / "crest.patch").write_bytes(unified_patch())
        subprocess.run(
            ["patch", "--batch", "--forward", "--fuzz=0", "--silent", "-p1", "-i", "crest.patch"],
            cwd=work,
            check=True,
        )
        shutil.copyfile(BENCH / "stair_guided_mass.json", work / "mass_properties.json")
        shutil.copyfile(HERE / "manifest.json", work / "manifest.json")
        verify(work)
        work.replace(dest)
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--verify", action="store_true", help="check an existing build")
    args = parser.parse_args()
    print((verify if args.verify else build)(args.directory))
