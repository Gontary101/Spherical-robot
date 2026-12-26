"""Pack a reproducible campus simulation using explicit source commits.

The fixed mass table in the chosen simulator must already match the CAD
export. Do not edit the mass table when packing a take. Run the package
with bash run.sh in a newly extracted directory. No remote access needed.
"""
import argparse
import hashlib
from importlib.metadata import distribution
from pathlib import Path
import subprocess
import zipfile


ROOT = Path(__file__).resolve().parents[3]
NAV = ("mk3/autonomy/*.py", "mk3/autonomy/tools/cutrec.py",
       "mk3/autonomy/tools/campus_*.py", "mk3/autonomy/tools/campus_panel.sh")
CONTROL = ("mk3/control/*.py", "mk3/control/*.npz")
WORLD = ("mk3/sim/*.py", "mk3/sim/*.json", "mk3/spec.py", "mk3/demo/campus.py",
         "mk3/demo/world/*.py", "mk3/demo/world/*.json", "mk3/demo/world/*.npz",
         "mk3/demo/record.py", "mk3/demo/film/filmspec.py", "mk3/demo/film/film.json",
         "mk3/demo/film/tools/film_robot.json", "mk3/demo/film/unseen.py",
         "sim/*.py", "rl/*.py", "mk3/requirements.txt")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def collect(revision, patterns):
    from pathlib import PurePosixPath
    commit = git("rev-parse", "--verify", revision + "^{commit}").decode().strip()
    keys = git("ls-tree", "-r", "--name-only", commit).decode().splitlines()
    files = {k: git("show", commit + ":" + k) for k in keys
             if any(PurePosixPath(k).full_match(pattern) for pattern in patterns)}
    return commit, files


def package(args):
    selected = getattr(args, "climb", None)
    if selected and not args.control:
        raise ValueError("--climb needs an explicit base --control revision")
    cad = args.table.read_bytes()
    if digest(cad) != args.sha256:
        raise ValueError("unverified CAD mass export")
    nav, files = collect(args.nav, NAV)
    world, base = collect(args.world, WORLD)
    control, controller = collect(args.control or nav, CONTROL)
    if not {"mk3/control/wbc.py", "mk3/control/lowlevel.py", "mk3/control/arm_air.npz"}.issubset(controller):
        raise ValueError("incomplete controller revision")
    # A front-roller trial needs the terrain estimator from the development
    # commit while keeping the previous WBC and arm table byte-identical.
    if selected:
        path = "mk3/control/climb.py"
        climb, module = collect(selected, (path,))
        if path not in controller or set(module) != {path}:
            raise ValueError("missing climb.py in the base or selected revision")
        controller[path] = module[path]
    files.update(base)
    files.update(controller)
    if args.checkpoints:
        lib = distribution("cloudpickle")
        if lib.version != "3.1.2":
            raise ValueError("use the pinned cloudpickle version")
        for entry in lib.files:
            if str(entry).startswith("cloudpickle/") and entry.suffix == ".py":
                files["mk3/autonomy/" + str(entry)] = entry.read_binary()
            if entry.name == "LICENSE":
                files["mk3/autonomy/cloudpickle/LICENSE"] = entry.read_binary()
        if "mk3/autonomy/cloudpickle/LICENSE" not in files:
            raise ValueError("missing cloudpickle licence")
    files["mass_properties.json"] = cad
    files["sources.txt"] = f"navigation {nav}\nworld {world}\n".encode()
    if args.control:
        files["sources.txt"] += f"control {control}\n".encode()
    if selected:
        files["sources.txt"] += f"mk3/control/climb.py {climb}\n".encode()
    files["run.sh"] = ("""#!/bin/bash
set -eu
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1 OPENBLAS_CORETYPE=Haswell
export PYTHONPATH=$PWD/mk3/autonomy
sha256sum --quiet -c SHA256SUMS
exec "${PYTHON:-python}" -u mk3/autonomy/campus_take.py --table mass_properties.json --sha256 """ + args.sha256 + ' "$@"\n').encode()
    files["SHA256SUMS"] = "".join(digest(v) + "  " + k + "\n" for k, v in sorted(files.items())).encode()
    with zipfile.ZipFile(args.output, "x") as archive:
        for name, payload in sorted(files.items()):
            archive.writestr(zipfile.ZipInfo(name), payload, compress_type=zipfile.ZIP_DEFLATED)
    print(files["sources.txt"].decode(), end="")
    print(digest(args.output.read_bytes()), args.output)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path)
    ap.add_argument("--nav", required=True, help="navigation and controller commit")
    ap.add_argument("--control", help="explicit control revision including its arm table, defaults to --nav")
    ap.add_argument("--climb", help="explicit source of climb.py in a terrain comparison with --control")
    ap.add_argument("--world", required=True, help="simulation, spec and demo commit")
    ap.add_argument("--table", type=Path, required=True)
    ap.add_argument("--sha256", required=True)
    ap.add_argument("--checkpoints", action="store_true", help="bundle pinned cloudpickle with its licence")
    package(ap.parse_args())
