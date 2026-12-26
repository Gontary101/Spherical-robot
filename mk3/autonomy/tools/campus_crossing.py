"""Diagnostic 160–166 s crossing restart. Only the recorded development state is accepted.

Run as an external script from an extracted package with its autonomy
directory in PYTHONPATH. A checkpoint is executable. Trust its source.
"""
import argparse
import hashlib
import json
from pathlib import Path


INDEX = "c0bf1e6609ef73a77c334b301a9d170119fb8f2b3fe5b303dd87adeb0030f9d4"
CHECKPOINT = "bbad56cf42ac3f7542568fcef491630506809a08883151d1664d409f06d4cf09"


def check(path, expected):
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError(f"unverified {path}")


def run(state, shadow):
    check(Path("SHA256SUMS"), INDEX)
    check(state, CHECKPOINT)
    import campus_take
    import contact_log
    from follow_air import KinematicAir
    import play
    import record

    trial = play.Play.load(state)
    sim, nav = trial.sim, trial.nav
    if not trial.full or sim.t != 160. or nav.local.skate_speed != .25 or nav.shadow_search:
        raise ValueError("unexpected restart configuration")
    trial.enable_turn_landing()
    trial.enable_merge_guard()
    nav.shadow_search = nav.tracker.shadow_search = shadow
    air = KinematicAir(trial)
    air()
    scans = []
    judge = campus_take.guide_scan

    def trace(trial, report):
        judge(trial, report)
        q = trial.mis.person
        track = next((k for k in nav.tracker.tracks if k.id == q["id"]), None) if q else None
        scans.append(dict(t=sim.t, identifier=int(q["id"]) if q else None, accepted=q["t"] if q else None,
                          tracked=track.seen if track else None, shadow=getattr(track, "shadow_seen", None)))

    try:
        campus_take.guide_scan = trace
        with trial._without_recorder():
            meter = record.Recorder(sim.r, trial.w.G, hz=1)
            contact_log.observe_legacy(sim, meter)

            def tick():
                meter.tick(mast=sim.mast, s=sim.s)
                air()
                if abs(sim.t - 160. - meter._forces.elapsed) > 1.e-6:
                    raise RuntimeError("missed load samples")

            sim.tick = tick
            score = trial.run(until=166.)
    finally:
        campus_take.guide_scan = judge
    play.check_recorded_loads(score, meter.out)
    contact_log.attach(score, sim, meter)
    if len(scans) != 60 or score["contact_window_s"] != [160., 166.]:
        raise RuntimeError("short diagnostic")
    return dict(diagnostic=True, shadow_search=shadow, checkpoint_sha256=CHECKPOINT, manifest_sha256=INDEX,
                scans=scans, identity=trial.identity, score=score,
                air=air.summary, forces=meter.out["forces"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--shadow-search", action="store_true")
    args = parser.parse_args()
    result = run(args.checkpoint, args.shadow_search)
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print("diagnostic", result["shadow_search"], result["identity"]["last_s"], result["forces"]["over"])
