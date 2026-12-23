"""One independent CAD calculation on a high-memory CPU runtime.

    colab run --high-mem --timeout 7200 mk3/handoff/tools/colab_cad.py $(git rev-parse HEAD) room

The official CLI streams stdout and releases the VM on exit. Only published commits
are fetched. No local paths, account files, or uncommitted changes are uploaded.
These diagnostics do not replace the complete freeze on a single revision.
"""
import argparse
import os
from pathlib import Path
import platform
import re
import subprocess
import tempfile


REPO = "https://github.com/Gontary101/Spherical-robot.git"
JOBS = {
    "room": ["calc_room.py"],
    "ring": ["calc_ring.py"],
    "front": ["calc_drop.py", "--only=front"],
    "rear": ["calc_drop.py", "--only=rear"],
    "frame": ["calc_drop.py", "--only=frame"],
    "finer": ["calc_drop.py", "--finer"],
}


def checkout(root, revision):
    if not re.fullmatch("[0-9a-f]{40}", revision):
        raise ValueError("use the full commit ID from git rev-parse HEAD")

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, text=True).strip()

    git("init", "--quiet")
    git("remote", "add", "origin", REPO)
    git("fetch", "--quiet", "--depth=1", "--filter=blob:none", "origin", revision)
    if git("rev-parse", "FETCH_HEAD") != revision:
        raise RuntimeError("unexpected revision")
    git("checkout", "--quiet", "FETCH_HEAD", "--", "cad/build/lib.py", "mk3/cad", "mk3/spec.py",
        "mk3/sim", "mk3/handoff/tools/cad_setup.sh")
    (root / "mk3/out").mkdir()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revision")
    parser.add_argument("job", choices=JOBS)
    args = parser.parse_args()
    cpu = next((line.split(":", 1)[1].strip() for line in Path("/proc/cpuinfo").read_text().splitlines()
                if line.startswith("model name")), platform.machine())
    mem = Path("/proc/meminfo").read_text().splitlines()[0]
    cores = min(8, len(os.sched_getaffinity(0)))
    print(args.revision, args.job, cpu, cores, mem, flush=True)
    env = dict(os.environ, PYTHONHASHSEED="0", MPLBACKEND="Agg", OPENBLAS_NUM_THREADS="1",
               OMP_NUM_THREADS="1", MKL_NUM_THREADS=str(cores), JOBS=str(cores))
    with tempfile.TemporaryDirectory(dir="/content") as folder:
        root = Path(folder)
        checkout(root, args.revision)
        subprocess.run(["bash", "mk3/handoff/tools/cad_setup.sh"], cwd=root, env=env, check=True)
        python = "/content/venv_cad/bin/python"
        subprocess.run([python, "-V"], check=True)
        tool, *options = JOBS[args.job]
        subprocess.run([python, "-u", "mk3/cad/" + tool, *options], cwd=root, env=env, check=True)


if __name__ == "__main__":
    main()
