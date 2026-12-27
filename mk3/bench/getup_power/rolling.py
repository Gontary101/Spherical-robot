"""Reproduce the separate closed-course trial with the pinned CAD inertias."""
import argparse
from pathlib import Path
import shutil

import inertia
import prepare

DRIVER = "e812aabe0e058830c33d5d38d7915c748711a84b4b528969ef32ee4fe4f83315"
TAKE = "74d9ed33154fdf4141f91910fa4990b575be1fa620b2ef3711434bb4a09bc747"
AUDIT = "ce282eaa1cfc44a62a755aafc67a34f1db293094679c7883f15e3b8fe4661b3c"


def build(src, masses, target, fixed=False):
    base = src / "bench/rolling"
    take = prepare.expected(base / "take.py", TAKE)
    prepare.expected(base / "audit.py", AUDIT)
    prepare.expected(base / "control/rolling_driver.py", DRIVER)
    if take.count(inertia.GUIDED_MODEL) != 1:
        raise ValueError("unexpected guided simulation reference")
    inertia.build(src, masses, target)
    # WBC directs its JIT cache to the source directory. Use a private copy.
    control = target / "control"
    if not control.is_symlink() or control.resolve() != (src / "control").resolve():
        raise ValueError("unexpected control tree")
    control.unlink()
    shutil.copytree(src / "control", control, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    folder = target / "bench/rolling"
    shutil.copytree(base, folder, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    take = take.replace(inertia.GUIDED_MODEL, inertia.CAD_MODEL)
    if fixed:
        # Keep FreeRoll's private design model and WBC's nominal inertia
        # on the old film table. Preserve both source files in the manifest.
        driver = folder / "control/rolling_driver.py"
        wbc = control / "wbc.py"
        original = prepare.expected(wbc, "0517caacfe9644a686228ce511c69cd239db6093d119f453422ec729601d91ee")
        wbc.write_text(original.replace("        import model\n", "        import design as model\n"))
        driver.write_text(driver.read_text().replace("\nimport model\n", "\nimport design as model\n"))
        shutil.copyfile(src / "sim/model.py", target / "sim/design.py")
        prepare.expected(target / "sim/design.py", inertia.GUIDED_MODEL)
        take = take.replace(" sim/model.py sim/worlds.py", " sim/model.py sim/design.py sim/worlds.py")
        take = take.replace("    return files\n", f'    require(files["sim/design.py"] == "{inertia.GUIDED_MODEL}", '
                            '"unexpected private design model")\n    return files\n')
    (folder / "take.py").write_text(take)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mk3", type=Path, help="pristine guided b30959c")
    parser.add_argument("masses", type=Path, help="b30959c mass_properties.json from to_sim")
    parser.add_argument("dest", type=Path, help="new directory outside the guided tree")
    parser.add_argument("--fixed", action="store_true", help="keep the original controller design inertias")
    args = parser.parse_args()
    build(args.mk3.resolve(), args.masses.resolve(), args.dest.resolve(), args.fixed)
