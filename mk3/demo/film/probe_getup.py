"""Sensitivity of the simulated side release around the film's 100 degree start.
Run with the mass_properties.json produced by cad/to_sim.py. No hardware evidence.
Every angle uses a fresh process, the c7 snapshot and the original eight second window.
The separate 12 s trace answers when the nominal run reaches drive. It cannot change the exit status to success.
"""
import math
import os
from pathlib import Path
import subprocess
import sys


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: probe_getup.py path/to/mass_properties.json")
    masses = Path(sys.argv[1]).resolve(strict=True)
    failed = []
    for angle, duration in [(99, 8), (100, 8), (101, 8), (100, 12)]:
        cmd = [sys.executable, __file__, str(masses), str(angle), str(duration)]
        rc = subprocess.run(cmd).returncode
        if rc not in (0, 10):
            raise SystemExit(f"{angle} deg, {duration} s: incomplete (exit {rc})")
        if rc:
            failed.append((angle, duration))
    print("Failed cases (deg, s):", failed)
    return int(bool(failed))


if __name__ == "__main__":
    if len(sys.argv) == 4:
        os.environ["GYRA_MK3_SNAPSHOT"] = str(Path(__file__).resolve().parents[2] / "autonomy/tools/c7")
        os.environ["GYRA_MK3_MASSES"] = str(Path(sys.argv[1]).resolve(strict=True))
        import takes

        angle, duration = map(int, sys.argv[2:])
        case = dict(takes.TAKES["getup"], roll=math.radians(angle), T=duration)
        sys.exit(0 if takes.run(f"probe_{angle}_{duration}", case) else 10)
    sys.exit(main())
