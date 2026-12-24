"""Reproduce stair transfer, retreat, pitch and front support experiments in separate C6 simulations.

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
RETREAT = "a19c4fc6340faa570269cb155a778587862c469195b3e7bad2f47b2b7f8872b6"
PITCH = "1045ace35eb863dedf29950e32c92d7b3964238fed7d64a88f4194dfca122aad"
SUPPORT = "70732278f58b4222fc0950400a91dddc1189411b097bcf72b49fb7c526f2fcc6"
DATUM = "b67cc2ccba69e45f0014b9bc327cd5dfba7bce7f36c771df2abb6c4042329c67"


def build(dest, reference=False, retreat=False, datum=False, pitch=False, support=False):
    """Materialize an isolated experiment with the same diagnostic limits on both arms."""
    if sum((reference, retreat, datum, pitch, support)) > 1:
        raise ValueError("select one isolated variant, use datum for pitch plus retreat")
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
    for enabled, name, digest in ((retreat or datum or support, "retreat", RETREAT),
                                  (pitch, "pitch", PITCH), (datum or support, "datum", DATUM),
                                  (support, "support", SUPPORT)):
        if enabled:
            patch = PATCH.with_name(f"stair_{name}.patch")
            subprocess.run(["patch", "--batch", "--fuzz=0", "-p1", "-i", str(patch)], cwd=dest, check=True)
            if sha256((dest / "ctlb.py").read_bytes()).hexdigest() != digest:
                raise RuntimeError(f"{name} guard differs from the evaluated variant")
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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--reference", action="store_true")
    mode.add_argument("--retreat", action="store_true", help="also test front descent control in retreat")
    mode.add_argument("--pitch", action="store_true", help="first-notch pitch calibration alone")
    mode.add_argument("--datum", action="store_true", help="retreat guard plus first-notch pitch calibration")
    mode.add_argument("--support", action="store_true", help="datum plus reach control and surveyed approach")
    args = parser.parse_args()
    print(build(args.dest, args.reference, args.retreat, args.datum, args.pitch, args.support))
