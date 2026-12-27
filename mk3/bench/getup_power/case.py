"""One isolated get-up case, retaining any rejection and its diagnostics."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys


def check(mk3, target, setup=None):
    """Run both checks independently, including diagnostic runs that fail one."""
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    if env.get("GYRA_MK3_MASSES"):
        raise ValueError("use the pinned mass table")
    env.update(PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1",
               OMP_NUM_THREADS="1", NUMBA_NUM_THREADS="1")
    bench = mk3 / "bench/getup"
    cad = Path(__file__).resolve().parents[2] / "cad"
    source = target / "run"
    codes = {}

    def execute(key, *args):
        with (target / (key + ".log")).open("w") as log:
            result = subprocess.run([sys.executable, "-B", "-u", *args], env=env,
                                    stdout=log, stderr=subprocess.STDOUT)
        codes[key] = result.returncode
        print(key, result.returncode, flush=True)

    if setup is None:
        info = json.loads((source / "getup.json").read_text())["info"]
        roll = info["release_roll_deg"]
        seed, lag_ms = (info["survey"][k] for k in ("seed", "lag_ms"))
    else:
        roll, seed, lag_ms = setup
        if roll in (99, 100, 101):
            execute("take", bench / "take.py", source, "--roll", str(int(roll)), "--seed", str(seed),
                    "--lag-ms", str(lag_ms))
        else:
            # Supplemental poses use the existing function with a signed angle,
            # without altering the preflight, height solve or force checks.
            execute("take", "-c", "import sys,pathlib; sys.path.insert(0,sys.argv[1]); import take; "
                    "take.run(pathlib.Path(sys.argv[2]),float(sys.argv[3]),int(sys.argv[4]),int(sys.argv[5]))",
                    str(bench), str(source), str(roll), str(seed), str(lag_ms))
    if (source / "evidence.json").is_file():
        execute("sensors", bench / "audit.py", source)
        execute("physics", cad / "replay_getup_power.py", "--mk3", mk3, source, target / "physics")
    expected = {"sensors": 0, "physics": 0}
    if setup is not None:
        expected["take"] = 0
    passed = codes == expected
    if passed:
        data = json.loads((target / "physics/replay.json").read_text())
        passed = data["electrical"]["envelope_changed_steps"] == 0
    report = dict(roll_deg=roll, seed=seed, lag_ms=lag_ms, return_codes=codes, passed=passed)
    (target / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))
    return int(not passed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mk3", required=True, type=Path)
    parser.add_argument("--roll", type=float, required=True)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--lag-ms", type=int, choices=range(0, 200, 2), default=150)
    parser.add_argument("target", type=Path)
    args = parser.parse_args()
    if not 99. <= abs(args.roll) <= 101.:
        parser.error("signed inclination outside the test interval")
    args.target.mkdir(parents=True, exist_ok=False)
    sys.exit(check(args.mk3.resolve(), args.target.resolve(), (args.roll, args.seed, args.lag_ms)))
