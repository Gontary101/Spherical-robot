"""Use the verified Mk3 CAD inertias for a new mission or navigation benchmark.

Keep the film's plant immutable. Use the same checked conversion as the stair
replay, then let the existing controller and simulator load that one table.
"""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from bench.stair_take import compare_inertias as replay

MK3 = Path(__file__).resolve().parent
TABLE = MK3 / "evidence/mechanics/mass_properties.json"


def prepare(target):
    """Populate an unused snapshot for autonomy/paths.py. No original files change."""
    text = (MK3 / "sim/model.py").read_text(encoding="utf-8")
    converted = replay.patched(text, TABLE.read_bytes())
    target.mkdir()
    shutil.copyfile(MK3 / "spec.py", target / "spec.py")
    shutil.copytree(MK3 / "control", target / "control",
                    ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    sim = target / "sim"
    sim.mkdir()
    for name in ("worlds.py", "arm_shapes.json"):
        shutil.copyfile(MK3 / "sim" / name, sim / name)
    (sim / "model.py").write_bytes(converted.encode())


def check(target):
    """Compile the unloaded model, including its mesh, with no simulation steps."""
    sys.path[:0] = [str(target / "sim"), str(target / "control"), str(target)]
    import model
    import mujoco

    data = json.loads(TABLE.read_bytes())
    robot = data.pop("robot")
    if model.load_masses() != data:
        raise ValueError("Loaded masses differ from the checked CAD export")
    compiled = mujoco.MjModel.from_xml_string(model.build_xml())
    mass = math.fsum(compiled.body_mass)
    # build_xml writes each inertial mass to the nearest 0.0001 kg.
    if abs(mass - robot["mass"]) > len(data) * 0.00005:
        raise ValueError(f"Unexpected compiled mass {mass} kg")
    print(f"GYRA Mk3 · {2 * model.S.R_SPHERE:.1f} mm · CAD {robot['mass']:.6f} kg · "
          f"MuJoCo {mujoco.__version__} {mass:.4f} kg")
    print(f"CAD table SHA-256  {replay.CAD}")
    print(f"Simulator SHA-256  {replay.CAD_MODEL}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", nargs="?", choices=("check", "play", "bench"), default="check")
    parser.add_argument("arguments", nargs=argparse.REMAINDER, help="forwarded to play.py or bench.py")
    args = parser.parse_args()
    if args.command == "check" and args.arguments:
        parser.error("check takes no arguments")
    # play accepts abbreviated options. A pickled trial can replace both
    # controller and simulator, bypassing the verified snapshot entirely.
    if args.command == "play" and any(
        flag.startswith("--g") and "--go-on".startswith(flag)
        for flag in (arg.split("=", 1)[0] for arg in args.arguments)
    ):
        parser.error("start a fresh mission here. Resume saved trials with their original play.py")
    if any(os.getenv(name) for name in ("GYRA_MK3_SNAPSHOT", "GYRA_MK3_MASSES")):
        parser.error("unset GYRA_MK3_SNAPSHOT and GYRA_MK3_MASSES to use the current CAD model")
    with tempfile.TemporaryDirectory(prefix="gyra-") as directory:
        target = Path(directory) / "mk3"
        prepare(target)
        if args.command == "check":
            check(target)
            return 0
        print(f"GYRA Mk3 · CAD b30959c · simulator {replay.CAD_MODEL}", file=sys.stderr)
        script = MK3 / "autonomy" / (args.command + ".py")
        env = dict(os.environ, GYRA_MK3_SNAPSHOT=str(target))
        return subprocess.run([sys.executable, "-B", str(script), *args.arguments], env=env).returncode


if __name__ == "__main__":
    sys.exit(main())
