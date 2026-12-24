"""Reproduce the experimental rear-arm timing in a separate C6 simulation.

Use an empty target directory. Frozen source, tables and proof outputs are read
only. No physical commands, mission switches or modification of archived claims.
"""
import argparse
from hashlib import sha256
from pathlib import Path
import shutil
import subprocess

MK3 = Path(__file__).resolve().parents[1]
FROZEN = MK3 / "stairs/next"
PATCH = Path(__file__).with_suffix(".patch")
BASE = "512e6f1e7fb71d41da87fe76139a260cae925739df4c55de8c848d55c759f690"
TRIAL = "719366968ead527bf1742ede4739d9c3982e9cb7811eacfa80d17d997b4085a3"


def build(dest, reference=False):
    """Materialize an isolated experiment with the same diagnostic limits on both arms."""
    if sha256((FROZEN / "ctl.py").read_bytes()).hexdigest() != BASE:
        raise ValueError("unexpected controller revision")
    dest = Path(dest).resolve()
    dest.mkdir(parents=True, exist_ok=True)
    if any(dest.iterdir()):
        raise FileExistsError("use an empty directory")
    (dest / "tables").mkdir()
    for name in ("cl.py", "fast.py", "roll.py", "ctl.py", "ctlb.py", "ctld.py", "grip.py",
                 "stairs.py", "params.json", "tables/cma1.npy", "tables/back.npy"):
        shutil.copyfile(FROZEN / name, dest / name)
    shutil.copytree(MK3 / "autonomy/tools/c6", dest / "mk3",
                    ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    if not reference:
        subprocess.run(["patch", "--batch", "--fuzz=0", "-p4", "-i", str(PATCH)], cwd=dest, check=True)
    if sha256((dest / "ctl.py").read_bytes()).hexdigest() != (BASE if reference else TRIAL):
        raise RuntimeError("controller differs from the evaluated variant")
    # Change only the diagnostic ratios. Keep the impact counter itself.
    path = dest / "roll.py"
    source = path.read_text()
    if source.count("/260.") != 3 or source.count("/520.") != 1:
        raise ValueError("unexpected impact checks")
    path.write_text(source.replace("/260.", "/250.").replace("/520.", "/500."))
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dest", type=Path)
    parser.add_argument("--reference", action="store_true")
    args = parser.parse_args()
    print(build(args.dest, args.reference))
