"""Run a diagnostic driving window in MuJoCo with the real film load counters.

Start at zero, or resume a trusted Play checkpoint. In the latter case the
load filters and counters start afresh. Results from resumed windows are
never eligible as a continuous take. No access to future world events.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import tempfile

import play

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "demo" / "film"))
import filmspec


def drive(job, limit, until, recording, *, actor_clearance=False):
    if not job.full or not math.isfinite(until) or until <= job.sim.t:
        raise ValueError("use a full-physics state strictly before the stop time")
    if limit is not None and (not math.isfinite(limit) or limit <= 0):
        raise ValueError("use a positive finite speed")
    start = job.sim.t
    if actor_clearance:
        job.stage.enable_actor_clearance(start)
    traffic = getattr(job.stage.actors, "aisle_event", None)
    job.nav.local.skate_speed = limit
    initial = job.sim.path_len
    step = job.i
    score = job.run(until=until, rec=str(recording))
    r = json.loads(recording.read_text())
    return dict(start=start, end=job.sim.t, skate_speed=limit,
                traffic=traffic, distance=job.sim.path_len-initial, steps=[step,job.i],
                forces=r["forces"], press=r["press"], error=filmspec.load_limits(r),
                score=score)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, help="trusted local Play state only")
    parser.add_argument("--until", type=float, required=True)
    parser.add_argument("--mission", default="daily_round")
    parser.add_argument("--limit", type=float, help="m/s, omit for the control")
    parser.add_argument("--inspect-drops", action="store_true", help="experimentally revisit contradictory ground measurements")
    parser.add_argument("--actor-clearance", action="store_true", help="enable experimental café traffic")
    parser.add_argument("--recording", type=Path, help="retain the raw recording for clearance checks")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    paths = [p.resolve() for p in (args.out, args.recording, args.checkpoint) if p]
    if len(set(paths)) != len(paths):
        parser.error("keep checkpoint, recording and measurements in distinct files")
    if args.checkpoint:
        job = play.Play.load(args.checkpoint)
        if job.m["id"] != args.mission:
            parser.error("checkpoint is from a different mission")
    else:
        job = play.Play(args.mission, full=True, seed=0)
    if args.inspect_drops:
        job.enable_drop_inspection()
    with tempfile.TemporaryDirectory() as d:
        result = drive(job, args.limit, args.until, args.recording or Path(d)/"diagnostic.json",
                       actor_clearance=args.actor_clearance)
    result["inspect_drops"] = getattr(job.nav, "inspect_drops", False)
    args.out.write_text(json.dumps(result, indent=2))
    print("Window load check", result["error"] or "passed")
    return int(bool(result["error"]))


if __name__ == "__main__":
    raise SystemExit(main())
