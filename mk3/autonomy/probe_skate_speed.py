"""Run a diagnostic driving window in MuJoCo with the real film load counters.

Start at zero, or resume a trusted Play checkpoint. In the latter case the
load filters and counters start afresh. Results from resumed windows are
never eligible as a continuous take. No access to future world events.
"""
import argparse
import json
from pathlib import Path
import sys
import tempfile

import play

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "demo" / "film"))
import filmspec


def drive(job, limit, until, recording):
    if not job.full or until <= job.sim.t:
        raise ValueError("use a full-physics state strictly before the stop time")
    start = job.sim.t
    job.nav.local.skate_speed = limit
    initial = job.sim.path_len
    step = job.i
    score = job.run(until=until, rec=str(recording))
    r = json.loads(recording.read_text())
    return dict(start=start, end=job.sim.t, skate_speed=limit,
                distance=job.sim.path_len-initial, steps=[step,job.i],
                forces=r["forces"], press=r["press"], error=filmspec.load_limits(r),
                score=score)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, help="trusted local Play state only")
    parser.add_argument("--until", type=float, required=True)
    parser.add_argument("--mission", default="daily_round")
    parser.add_argument("--limit", type=float, help="m/s, omit for the control")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.checkpoint:
        job = play.Play.load(args.checkpoint)
        if job.m["id"] != args.mission:
            parser.error("checkpoint is from a different mission")
    else:
        job = play.Play(args.mission, full=True, seed=0)
    with tempfile.TemporaryDirectory() as d:
        result = drive(job, args.limit, args.until, Path(d)/"diagnostic.json")
    args.out.write_text(json.dumps(result, indent=2))
    print("Window load check", result["error"] or "passed")
    return int(bool(result["error"]))


if __name__ == "__main__":
    raise SystemExit(main())
