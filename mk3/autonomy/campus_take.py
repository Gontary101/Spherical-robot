"""Fresh MuJoCo campus runs. The recording and the observer never drive.

Use one process per trial and an unused output directory. Film checks on
the actual recording remain necessary even when all screens here pass.
"""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys

import mujoco
import numpy as np
import scipy

import contact_log
import play
import model
from follow_air import KinematicAir
from quarterworld import fingerprint

play.sys_path_record()
import record  # noqa: E402


def checked_table(path, expected):
    """Check the CAD export against the fixed table of this simulator."""
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError("mass table SHA-256 mismatch")
    table = json.loads(data)
    kg = table.pop("robot")["mass"]
    if table != model.load_masses() or not math.isclose(sum(row["mass"] for row in table.values()), kg, abs_tol=1e-8):
        raise ValueError("CAD and simulator mass tables disagree")
    return dict(model=model.MASSES, cad_kg=kg, mass_sha256=expected)


def guide_scan(trial, report):
    """Score only after sending the command. No feedback to the controller."""
    sim, nav, actors = trial.sim, trial.nav, trial.stage.actors
    t, q = sim.t, trial.mis.person
    report["scans"] += 1
    report["max_gap_s"] = max(report["max_gap_s"], t - report["last_s"])
    report["smooth_scans"] += int(bool(sim.ll.smooth))
    if not q or q["t"] != t:
        return
    if not any(row[0] == q["id"] and row[8] == 0 for row in nav.people):
        report["stale"] += 1
        return
    report["last_s"] = t
    report["fresh"] += 1
    angle = sim.s["yaw"] - nav.yaw
    c, s = math.cos(angle), math.sin(angle)
    centre = sim.plane_xy() + np.array([[c, -s], [s, c]]) @ (q["x"] - nav.pos[:2])
    candidates = [a["name"] for a, o in zip(actors.specs, actors.dyn)
                  if a["kind"] == "person" and o["here"] and math.dist(centre, o["p"]) < .5]
    if candidates != ["guide"]:
        report["ambiguous" if len(candidates) != 1 else "wrong"] += 1
        report["exceptions"].append(dict(t=t, id=int(q["id"]), candidates=candidates))


class Trial(play.Play):
    def _judge_follow(self, dt):
        super()._judge_follow(dt)
        if self.identity is not None:
            guide_scan(self, self.identity)

    def _end(self, ok, why=""):
        if self.identity is not None:
            self.identity["arrival_age_s"].append(round(self.sim.t - self.identity["last_s"], 3)
                                                   if self.identity["fresh"] else None)
        super()._end(ok, why)


def diagnostic_depth(seed):
    """An independent depth-camera draw. Leave all other noise streams untouched."""
    from simworld import Glass, Sim
    if type(seed) is not int or seed < 0:
        raise ValueError("use a non-negative camera seed")
    camera = Glass(seed, Sim.CAM_W, Sim.CAM_H)
    return camera, dict(event="diagnostic depth cameras", t=0., glass_seed=seed,
                        scale=camera.scale.tolist(), dropout=camera.gone, sun=camera.sun)


def prepare(mission, seed):
    guide = mission == "follow_me"
    trial = Trial(mission, full=True, seed=seed, cooperative_guide=guide)
    trial.stage.enable_actor_clearance(0.)
    trial.identity = None
    if guide:
        trial.enable_follow_policy("confirmed")
        trial.enable_continuous_follow()
        trial.enable_split_guard()
        trial.set_landing_slide(.4)
        trial.identity = dict(scans=0, fresh=0, stale=0, ambiguous=0, wrong=0, last_s=0.,
                              max_gap_s=0., smooth_scans=0, exceptions=[], arrival_age_s=[])
    else:
        trial.enable_drop_inspection()
        trial.nav.local.skate_speed = .25
    return trial


def actor_types(specs):
    """The guide follows the non-human actors in this recording's table."""
    types = {"guide": "person", "car": "car", "dogball": "ball", "barrier": "barrier"}
    return ["person" if a["kind"] == "person" else types[a["name"]] for a in specs]


def observe(trial, meter, air, scans, scan_steps):
    """Meter every accepted integration step, keeping overlays at camera times."""
    sim = trial.sim
    actors = trial.stage.actors

    def tick():
        if sim.r.d.time + 1e-9 >= meter.next:
            people = [(*o["p"], float(trial.w.ground(*o["p"])), math.atan2(o["v"][1], o["v"][0]),
                       float(np.hypot(*o["v"]))) if o["here"] else (0, 0, play.AWAY, 0, 0)
                      for o in actors.dyn]
            overlays = trial._seen() if meter.hz == 60 else {}
            if not scans and trial.i + 1 not in scan_steps:
                overlays.pop("points", None)
                overlays.pop("grid", None)
            meter.tick(mast=sim.mast, say=trial.text, people=people, s=sim.s, **overlays)
        else:
            meter.tick(mast=sim.mast, s=sim.s)
        if abs(sim.t - meter._forces.elapsed) > 1e-6 or "forces" not in meter.out:
            raise RuntimeError("load observer missed an integration step")
        air()
        if sim.k % 10000 == 0:
            print("audit", sim.t, "completed", len(trial.done), "loads", meter.out["forces"]["over"],
                  "air", air.summary["endpoint_m"], "contacts", len(sim.touches),
                  "identity", trial.identity, flush=True)

    return tick


def concerns(score, air, identity):
    reasons = []
    if not score["passed"] or score["recorded_load_error"] is not None:
        reasons.append("mission or loads")
    if score["touches"] or score.get("refined_touches"):
        reasons.append("contact")
    if score["ways_mm"]:
        reasons.append("actor overlap")
    if not math.isfinite(air["chord_bound_m"]) or air["chord_bound_m"] <= 0. or not air["per_person"]:
        reasons.append("pedestrian separation")
    if identity is not None:
        if not identity["fresh"] or any(identity[k] for k in ("stale", "wrong", "ambiguous")):
            reasons.append("identity")
        if any(t is None or t > 0. for t in identity["arrival_age_s"]):
            reasons.append("no fresh detection at arrival")
    return reasons


def execute(args):
    for key in ("GYRA_OLD_WALKERS", "GYRA_KERB_MM", "GYRA_NORULES"):
        if key in os.environ:
            raise ValueError(f"{key} would change the fixed protocol")
    manifest = Path(__file__).resolve().parents[2] / "SHA256SUMS"
    if manifest.is_file() and "GYRA_MK3_SNAPSHOT" in os.environ:
        raise ValueError("the bundle must use its own controller and simulator")
    proof = checked_table(args.table, args.sha256)
    args.output.mkdir(parents=True, exist_ok=False)
    trial = prepare(args.mission, args.seed)
    if args.depth_seed is not None:
        trial.sim.glass, event = diagnostic_depth(args.depth_seed)
        trial.stage.log.append(event)
    if args.guard_merge:
        trial.enable_merge_guard()
    if args.hold_merge:
        trial.nav.hold_merged = True
        if trial.nav.tracker is not None:
            trial.nav.tracker.hold_merged = True
        trial.stage.log.append(dict(event="hold merged pair", t=0.))
    if args.shadow_search:
        trial.nav.shadow_search = True
        if trial.nav.tracker is not None:
            trial.nav.tracker.shadow_search = True
        trial.stage.log.append(dict(event="shadow search", t=0.))
    if args.protect_sightline:
        trial.nav.protect_sightline = True
        if trial.nav.tracker is not None:
            trial.nav.tracker.protect_sightline = True
        trial.stage.log.append(dict(event="protect sightline", t=0.))
    if args.guide_detour:
        trial.nav.guide_detour = True
        trial.stage.log.append(dict(event="guide detour", t=0.))
    if args.guide_departure:
        trial.nav.guide_departure = True
        trial.stage.log.append(dict(event="guide departure", t=0.))
    if args.yield_progress:
        trial.nav.yield_progress = True
        trial.stage.log.append(dict(event="yield progress", t=0.))
    if args.yield_front:
        trial.nav.yield_front = dict(event="front crossing", t=0., resets_s=[])
        trial.stage.log.append(trial.nav.yield_front)
    if args.visible_bend:
        trial.nav.visible_bend = True
        trial.stage.log.append(dict(event="visible bend", t=0.))
    if args.turn_landing:
        trial.enable_turn_landing()
    if args.guide_stride:
        event = dict(event="guide stride", t=0., pauses=0, held=0)
        trial.stage.actors.guide_plan.stride = event
        trial.stage.log.append(event)
    if args.guide_skate:
        trial.nav.local.skate_speed = .25
        trial.stage.log.append(dict(event="guide skate proposals", t=0., m_s=.25))
    if args.guide_pass:
        trial.enable_guide_pass()
    if args.guide_wait:
        trial.enable_guide_wait()
    if args.reverse_support:
        trial.enable_reverse_support()
        if args.paved_support:
            trial.sim.ll.foot.descent_guard["paved_vetoes"] = 0
    if args.guide_approach:
        event = dict(event="guide roller approach", t=0., checks=0, lift_samples=0)
        trial.sim.ll.foot.approach_guard = event
        trial.stage.log.append(event)
    if args.roller_edge:
        event = dict(event="roller edge", t=0., checks=0, lift_samples=0)
        trial.sim.ll.foot.roller_guard = event
        trial.stage.log.append(event)
    if args.slide_round:
        trial.set_landing_slide(.4)
    if args.yield_ball:
        trial.enable_ball_clearance()
    if args.wait_throw:
        trial.enable_throw_wait()
    if args.lane_clearance:
        trial.enable_lane_clearance()
    if args.barrier_clearance:
        from barrier_clearance import BarrierGuard
        BarrierGuard(trial.stage)
    if args.guide_traffic:
        actors = trial.stage.actors
        actors.overtake = dict(event="overtaking patience", t=0., holds=0)
        actors.lane_yield = dict(event="guide alternate side", t=0., steers=0, holds=0)
        trial.stage.log.extend([actors.overtake, actors.lane_yield])
    if args.lane_yield:
        event = dict(event="lane yielding", t=0., holds=0, steers=0)
        trial.stage.actors.lane_yield = event
        trial.stage.log.append(event)
    if args.lane_queue:
        event = dict(event="turnaround queue", t=0., holds=0)
        trial.stage.actors.lane_queue = event
        trial.stage.log.append(event)
    if args.lane_pass:
        event = dict(event="lane passing", t=0., proposals=0)
        trial.stage.actors.lane_pass = event
        trial.stage.log.append(event)
    if args.street_clearance:
        trial.enable_street_clearance()
    if args.aisle_priority:
        trial.enable_aisle_priority()
    sim = trial.sim
    if any(not 1 <= i <= len(trial.steps) for i in args.scan_step):
        raise ValueError("scan step outside this mission")
    if not (hasattr(sim.r, "sample_contacts") and hasattr(sim.r, "refined_samples")):
        raise RuntimeError("missing refined contact samples")
    cpu = Path("/proc/cpuinfo")
    name = next((line.split(":", 1)[1].strip() for line in cpu.read_text().splitlines()
                 if line.startswith("model name")), None) if cpu.exists() else platform.processor()
    info = dict(proof, mission=args.mission, seed=args.seed, geometry=fingerprint(trial.w.G, trial.w.q),
                until=args.until, cpu=name, python=platform.python_version(), mujoco=mujoco.__version__,
                numpy=np.__version__, scipy=scipy.__version__, openblas=os.getenv("OPENBLAS_CORETYPE"),
                controller=record.controller(), actors=[a["name"] for a in trial.stage.actors.specs],
                who=actor_types(trial.stage.actors.specs), scan_steps=sorted(set(args.scan_step)),
                skate_speed=trial.nav.local.skate_speed, recording=args.record, scans=args.scans,
                options=copy.deepcopy(trial.stage.log))
    if manifest.is_file():
        info["manifest_sha256"] = hashlib.sha256(manifest.read_bytes()).hexdigest()
    print(json.dumps(info), flush=True)
    (args.output / "start.json").write_text(json.dumps(info, indent=2))
    air = KinematicAir(trial)
    air()
    with trial._without_recorder():
        meter = record.Recorder(sim.r, trial.w.G, hz=60 if args.record else 1, info=info)
        contact_log.observe_legacy(sim, meter)
        sim.tick = observe(trial, meter, air, args.scans, args.scan_step)
        score = trial.run(until=args.until, keep=str(args.output / "states") if args.keep else None,
                          every=20. if args.mission == "follow_me" else 100.)
    if air.summary["samples"] != sim.k + 1 or abs(sim.t - meter._forces.elapsed) > 1e-6:
        raise RuntimeError("incomplete integration history")
    info.update(loads=score["loads"], identity=trial.identity, substep_air=air.summary,
                finished=score["finished"], events=score["events"])
    out = meter.out
    play.check_recorded_loads(score, out)
    contact_log.attach(score, sim, meter)
    warnings = concerns(score, air.summary, trial.identity)
    if args.wait_throw and sum(e["event"] == "ball_hits" for e in score["events"]) != 1:
        warnings.append("missing or repeated throw")
    if args.barrier_clearance:
        closure = [e["event"] for e in score["events"] if e["event"] in ("way_blocked", "way free again")]
        if closure != ["way_blocked", "way free again"]:
            warnings.append("market closure absent, repeated or unreleased")
    result = dict(info=info, score=score, concerns=warnings, frames=len(out["t"]),
                  forces=out["forces"], press=out["press"], touch=out["touch"], scrapes=out["scrapes"],
                  recording_saved=False)
    path = args.output / "metrics.json"
    path.write_text(json.dumps(result, indent=2))
    if args.record:
        temp = args.output / "take.partial"
        meter.save(str(temp))
        temp.replace(args.output / (args.mission + ".json"))
        result["recording_saved"] = True
        path.write_text(json.dumps(result, indent=2))
    print("summary", score["seconds"], score["finished"], score["recorded_load_error"], warnings, flush=True)
    return int(bool(warnings))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mission", choices=("follow_me", "daily_round"))
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--table", type=Path, required=True)
    parser.add_argument("--sha256", required=True, help="trusted SHA-256 of the CAD mass export")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--until", type=float)
    parser.add_argument("--guard-merge", action="store_true", help="reject a centroid shared by two close tracks")
    parser.add_argument("--barrier-clearance", action="store_true", help="deploy the closure on clear floor and queue walkers along its whole width")
    parser.add_argument("--lane-yield", action="store_true", help="walkers check both sides of a constricted pass after waiting")
    parser.add_argument("--lane-queue", action="store_true", help="lane walkers wait for occupied turnarounds")
    parser.add_argument("--guide-approach", action="store_true", help="check for a corroborated lip and roller approach speed")
    parser.add_argument("--guide-traffic", action="store_true", help="lane walkers assess short overtakes and alternate passing space")
    parser.add_argument("--depth-seed", type=int, help="diagnostic draw of depth-camera errors only")
    parser.add_argument("--guide-detour", action="store_true", help="consider the next measured bend when stalled behind a fence")
    parser.add_argument("--guide-departure", action="store_true", help="require a single departing track with LiDAR evidence of free space")
    parser.add_argument("--yield-front", action="store_true", help="exclude a measured close oncoming pause from the progress timer")
    parser.add_argument("--yield-progress", action="store_true", help="exclude a pause between walkers from the progress timer")
    parser.add_argument("--lane-pass", action="store_true", help="lane walkers steer toward passing clearance before turning sharply")
    parser.add_argument("--guide-stride", action="store_true", help="pause a walking guide before reversing a moving stride")
    parser.add_argument("--hold-merge", action="store_true", help="keep vetoing a shared return while the same pair coasts")
    parser.add_argument("--visible-bend", action="store_true", help="use measured turns around tall obstacles as intermediate goals")
    parser.add_argument("--protect-sightline", action="store_true", help="yield before a crossing and reject stationary background edges")
    parser.add_argument("--shadow-search", action="store_true", help="seek a standing pedestrian behind a nearer walker")
    parser.add_argument("--turn-landing", action="store_true", help="moderate normal approach in a slow turn")
    parser.add_argument("--guide-skate", action="store_true", help="use the same 0.25 m/s proposal bound as the round")
    parser.add_argument("--guide-pass", action="store_true", help="cooperative guide detour at occupied route points")
    parser.add_argument("--guide-wait", action="store_true", help="cooperative guide waits at blind corners")
    parser.add_argument("--slide-round", action="store_true", help="target 0.4 m/s landing slide on the round")
    parser.add_argument("--paved-support", action="store_true", help="check the measured grade before lifting for a small paving edge")
    parser.add_argument("--roller-edge", action="store_true", help="check for a corroborated lip under one leading roller")
    parser.add_argument("--reverse-support", action="store_true", help="confirm a long-span rise before releasing rear support on descent")
    parser.add_argument("--yield-ball", action="store_true", help="pedestrians avoid the football on the ground")
    parser.add_argument("--wait-throw", action="store_true", help="throw only when pedestrians have room")
    parser.add_argument("--lane-clearance", action="store_true", help="market walkers check the furniture map")
    parser.add_argument("--aisle-priority", action="store_true", help="yield at the bookshop footpath turn")
    parser.add_argument("--street-clearance", action="store_true", help="check the next step beside street furniture")
    parser.add_argument("--keep", action="store_true", help="diagnostic checkpoints, not film continuations")
    parser.add_argument("--record", action="store_true", help="save full 60 Hz recording for further checks")
    parser.add_argument("--scans", action="store_true", help="include LiDAR and grid overlays in recording")
    parser.add_argument("--scan-step", type=int, action="append", default=[],
                        help="include scan overlays during this one-based mission step only, repeatable")
    args = parser.parse_args()
    if args.aisle_priority and (args.mission != "follow_me" or not args.street_clearance):
        parser.error("--aisle-priority requires follow_me and --street-clearance")
    if args.paved_support and not args.reverse_support:
        parser.error("--paved-support requires --reverse-support")
    if args.wait_throw and not args.yield_ball:
        parser.error("--wait-throw requires --yield-ball")
    if args.street_clearance and not args.lane_clearance:
        parser.error("--street-clearance requires --lane-clearance")
    if args.barrier_clearance and (not args.lane_clearance or args.mission != "daily_round"):
        parser.error("--barrier-clearance requires daily_round and --lane-clearance")
    if args.lane_yield and (not args.lane_clearance or args.mission != "daily_round"):
        parser.error("--lane-yield requires daily_round and --lane-clearance")
    if args.guide_approach and (args.mission != "follow_me" or not args.guide_skate):
        parser.error("--guide-approach requires follow_me and --guide-skate")
    if args.guide_traffic and not (args.lane_pass and args.lane_queue):
        parser.error("--guide-traffic requires --lane-pass and --lane-queue")
    if args.lane_queue and (not args.lane_clearance or args.mission != "follow_me"):
        parser.error("--lane-queue requires follow_me and --lane-clearance")
    if args.depth_seed is not None and (args.depth_seed < 0 or args.mission != "follow_me"):
        parser.error("--depth-seed requires follow_me and a non-negative integer")
    if args.guide_detour and not args.visible_bend:
        parser.error("--guide-detour requires --visible-bend")
    if args.yield_front and not args.yield_progress:
        parser.error("--yield-front requires --yield-progress")
    if args.yield_progress and not args.protect_sightline:
        parser.error("--yield-progress requires --protect-sightline")
    if args.lane_pass and (not args.lane_clearance or args.mission != "follow_me"):
        parser.error("--lane-pass requires follow_me and --lane-clearance")
    if args.hold_merge and not args.guard_merge:
        parser.error("--hold-merge requires --guard-merge")
    if (args.guide_stride or args.guide_pass or args.guide_wait or args.guide_skate or args.guard_merge or args.turn_landing or args.shadow_search or args.protect_sightline or args.visible_bend or args.guide_departure) and args.mission != "follow_me":
        parser.error("guide options require follow_me")
    if (args.slide_round or args.yield_ball or args.reverse_support or args.roller_edge) and args.mission != "daily_round":
        parser.error("--slide-round, --reverse-support, --roller-edge and --yield-ball require daily_round")
    if args.until is None:
        args.until = 230. if args.mission == "follow_me" else 1700.
    if not math.isfinite(args.until) or args.until <= 0 or args.seed < 0 or (args.scans or args.scan_step) and not args.record:
        parser.error("use positive duration, non-negative seed and --record with --scans")
    return execute(args)


if __name__ == "__main__":
    # Use an importable class in every diagnostic checkpoint.
    import campus_take
    sys.exit(campus_take.main())
