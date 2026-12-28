"""Recheck a complete panel of campus result files against one frozen package.

A green result here is a navigation screen. It is not a frame, mechanical
or pedestrian safety release. Simulated poses and loads only.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

BASE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(BASE / "demo" / "film"))
from filmspec import load_limits  # noqa: E402


def row(result, manifest, mission, seed, guide_pass=False, slide_round=False, yield_ball=False, lane_clearance=False,
        guide_wait=False, street_clearance=False, aisle_priority=False, guide_skate=False, wait_throw=False, reverse_support=False,
        guard_merge=False, turn_landing=False, shadow_search=False, hold_merge=False, guide_stride=False, roller_edge=False, lane_pass=False, paved_support=False, lane_yield=False, barrier_clearance=False, protect_sightline=False, visible_bend=False,
        lane_queue=False, yield_progress=False, guide_departure=False, guide_detour=False, depth_seed=None,
        guide_approach=False, guide_traffic=False, yield_front=False):
    info, score, air = result["info"], result["score"], result["info"]["substep_air"]
    seconds = score["seconds"]
    guide = mission == "follow_me"
    n = 4 if guide else 20
    issues = list(result["concerns"])
    camera = []
    if depth_seed is not None:
        # Reconstruct the camera parameters independently of the simulator.
        import numpy as np
        rng = np.random.default_rng([depth_seed, 435])
        camera.append(dict(event="diagnostic depth cameras", t=0., glass_seed=depth_seed,
                           scale=(1 + rng.normal(0, .005, 2)).tolist(), dropout=rng.uniform(.10, .30),
                           sun=rng.uniform(-math.pi, math.pi) if rng.random() < .25 else None))
    if guide_approach and not (guide and guide_skate):
        issues.append("guide roller approach")
    if guide_traffic and not (guide and lane_clearance and lane_queue and lane_pass):
        issues.append("guide traffic")
    if guide_detour and not visible_bend:
        issues.append("guide detour requires visible bend")
    if yield_progress and not protect_sightline:
        issues.append("yield progress requires sightline protection")
    if hold_merge and not guard_merge:
        issues.append("hold requires merge guard")
    for log in (info.get("options", []), score.get("events", [])):
        depth = [item for item in log if item["event"] == "diagnostic depth cameras"]
        if depth != camera or (depth and not guide):
            issues.append("depth camera scenario")
        lane = [item["t"] for item in log if item["event"] == "lane clearance"]
        if lane != ([0.] if lane_clearance else []):
            issues.append("lane clearance scenario")
        street = [item["t"] for item in log if item["event"] == "street clearance"]
        if street != ([0.] if street_clearance else []) or (street_clearance and not lane_clearance):
            issues.append("street clearance scenario")
        proposals = [(item["t"], item["m_s"]) for item in log if item["event"] == "guide skate proposals"]
        if (proposals != ([(0., .25)] if guide_skate else []) or guide_skate and not guide
                or guide and info["skate_speed"] != (.25 if guide_skate else None)):
            issues.append("guide skate proposal bound")
        for name, enabled in (("merge guard enabled", guard_merge), ("turn landing", turn_landing),
                              ("shadow search", shadow_search), ("hold merged pair", hold_merge),
                              ("protect sightline", protect_sightline), ("visible bend", visible_bend),
                              ("yield progress", yield_progress), ("guide departure", guide_departure),
                              ("guide detour", guide_detour)):
            flags = [item["t"] for item in log if item["event"] == name]
            if flags != ([0.] if enabled else []) or (enabled and not guide):
                issues.append(name)
        priority = [item["t"] for item in log if item["event"] == "bookshop priority"]
        if priority != ([0.] if aisle_priority else []) or (aisle_priority and not (street_clearance and guide)):
            issues.append("bookshop priority scenario")
        wait = [(item["t"], item["range_m"]) for item in log if item["event"] == "guide corner wait"]
        if wait != ([(0., 2.1)] if guide_wait else []) or (guide_wait and not guide):
            issues.append("guide corner scenario")
    running = [item["event"] for item in info.get("options", [])].count("guide passing")
    ended = [item["event"] for item in score.get("events", [])].count("guide passing")
    if running != int(guide_pass) or ended != running or (guide_pass and not guide):
        issues.append("cooperative guide scenario")
    for prefix, log in ((True, info.get("options", [])), (False, score.get("events", []))):
        closures = [item for item in log if item["event"] == "barrier clearance"]
        if len(closures) != int(barrier_clearance) or barrier_clearance and (guide or not lane_clearance):
            issues.append("barrier clearance")
        elif closures:
            mode, = closures
            lane = [item for item in log if item["event"] == "lane clearance"]
            if (mode["t"] != 0. or mode["standoff_m"] != .05 or mode["stride_m"] != .35
                    or any(type(mode[k]) is not int or mode[k] < 0 or prefix and mode[k]
                           for k in ("delays", "holds"))
                    or len(lane) != 1 or mode["holds"] > lane[0]["holds"]):
                issues.append("barrier clearance")
            if not prefix:
                appearances = [item["event"] for item in log if item["event"] in ("way_blocked", "way free again")]
                if appearances != ["way_blocked", "way free again"]:
                    issues.append("market closure absent, repeated or unreleased")
        yielding = [item for item in log if item["event"] == "lane yielding"]
        if len(yielding) != int(lane_yield) or lane_yield and (guide or not lane_clearance):
            issues.append("lane yielding")
        elif yielding:
            event, = yielding
            lane = [item for item in log if item["event"] == "lane clearance"]
            if (event["t"] != 0. or len(lane) != 1
                    or any(type(event[k]) is not int or not 0 <= event[k] <= lane[0][k]
                           or (prefix and event[k]) for k in ("holds", "steers"))):
                issues.append("lane yielding")
        queued = [item for item in log if item["event"] == "turnaround queue"]
        if len(queued) != int(lane_queue) or lane_queue and not (guide and lane_clearance):
            issues.append("turnaround queue")
        elif queued:
            event, = queued
            lane = [item for item in log if item["event"] == "lane clearance"]
            count = event["holds"]
            if (event["t"] != 0. or len(lane) != 1 or type(count) is not int
                    or not 0 <= count <= lane[0]["holds"] or prefix and count):
                issues.append("turnaround queue")
        crossing = [item for item in log if item["event"] == "front crossing"]
        if len(crossing) != int(yield_front) or yield_front and not (guide and yield_progress):
            issues.append("front crossing")
        elif yield_front:
            stamps = crossing[0].get("resets_s")
            if (crossing[0]["t"] != 0. or not isinstance(stamps, list) or prefix and stamps
                    or any(type(t) not in (float, int) or not 0. <= t < seconds or t != round(t, 1)
                           for t in stamps)
                    or any(b <= a for a, b in zip(stamps, stamps[1:]))):
                issues.append("front crossing")
        waiting = [item for item in log if item["event"] == "overtaking patience"]
        alternate = [item for item in log if item["event"] == "guide alternate side"]
        if len(waiting) != int(guide_traffic) or len(alternate) != int(guide_traffic):
            issues.append("guide traffic")
        elif guide_traffic:
            lane = [item for item in log if item["event"] == "lane clearance"]
            counts = ((waiting[0], "holds"), (alternate[0], "holds"), (alternate[0], "steers"))
            if (len(lane) != 1 or len(queued) != 1
                    or any(item["t"] != 0. or type(item.get(k)) is not int or item[k] < 0
                           or prefix and item[k] for item, k in counts)
                    or alternate[0]["steers"] > lane[0].get("steers", -1)
                    or type(queued[0]["holds"]) is not int
                    or waiting[0]["holds"] + alternate[0]["holds"] + queued[0]["holds"] > lane[0]["holds"]):
                issues.append("guide traffic")
        passing = [item for item in log if item["event"] == "lane passing"]
        if len(passing) != int(lane_pass) or lane_pass and not (guide and lane_clearance):
            issues.append("lane passing")
        elif passing:
            event, = passing
            count = event["proposals"]
            if event["t"] != 0. or type(count) is not int or count < 0 or prefix and count:
                issues.append("lane passing")
        stride = [item for item in log if item["event"] == "guide stride"]
        if len(stride) != int(guide_stride) or guide_stride and not guide:
            issues.append("guide stride")
        elif stride:
            event, = stride
            pauses, held = event["pauses"], event["held"]
            if (event["t"] != 0. or type(pauses) is not int or type(held) is not int or pauses < 0
                    or not max(0, 15*pauses - 14) <= held <= 15*pauses or (prefix and held != 0)):
                issues.append("guide stride")
        for name, enabled, key in (("reverse support", reverse_support, "veto_samples"),
                                   ("roller edge", roller_edge, "lift_samples"),
                                   ("guide roller approach", guide_approach, "lift_samples")):
            support = [item for item in log if item["event"] == name]
            if len(support) != int(enabled):
                issues.append(name)
            elif support:
                event, = support
                checks, changed = event["checks"], event[key]
                if (event["t"] != 0. or type(checks) is not int or type(changed) is not int
                        or not 0 <= changed <= checks or (checks == 0) != prefix):
                    issues.append(name)
                if name == "reverse support":
                    count = event.get("paved_vetoes")
                    if ("paved_vetoes" in event) != paved_support or (paved_support and (
                            type(count) is not int or not 0 <= count <= checks)):
                        issues.append("paved support")
    if paved_support and not reverse_support:
        issues.append("paved support")
    if guide and (slide_round or yield_ball or wait_throw or reverse_support or roller_edge):
        issues.append("round options used in a guide trial")
    if not guide:
        if wait_throw and (not yield_ball or sum(e["event"] == "ball_hits" for e in score.get("events", [])) != 1):
            issues.append("throw absent, repeated or without ground clearance")
        for log in (info.get("options", []), score.get("events", [])):
            targets = [(item["t"], item["m_s"]) for item in log if item["event"] == "landing slide target"]
            clear = [(item["t"], item["margin_m"]) for item in log if item["event"] == "ground ball clearance"]
            waiting = [(item["t"], item["margin_m"], item.get("geometry_margin_m"))
                       for item in log if item["event"] == "flight clearance"]
            if waiting != ([(0., .10, .02)] if wait_throw else []):
                issues.append("flight clearance scenario")
            if targets != ([(0., .4)] if slide_round else []):
                issues.append("round landing target")
            if clear != ([(0., .10)] if yield_ball else []):
                issues.append("ground ball scenario")
    if (info["mission"] != mission or score["mission"] != mission or info["seed"] != seed
            or info.get("manifest_sha256") != manifest or score["physics"] != "full"
            or info["until"] != (230. if guide else 1700.)):
        issues.append("protocol")
    if not (math.isfinite(seconds) and 0 < seconds <= info["until"]):
        raise ValueError("invalid duration")
    ok = [s["step"] for s in score["steps"] if s["ok"]]
    if ok != list(range(n)) or len(score["steps"]) != n or not score["finished"] or not score["passed"]:
        issues.append("mission or loads")
    if "refined_touches" in score and (score.get("contact_window_s") != [0., seconds]
                                       or score["score"].get("refined_touches") != len(score["refined_touches"])):
        issues.append("accepted contact history")
    if score["touches"] or score.get("refined_touches") or score["ways_mm"] or score["falls"]:
        issues.append("contact, actor overlap or fall")
    if (not math.isfinite(air["chord_bound_m"]) or not air["per_person"] or air["chord_bound_m"] <= 0
            or air["samples"] != round(seconds * 500) + 1):
        issues.append("pedestrian separation or coverage")
    if info["recording"] and (not result["recording_saved"] or abs(result["frames"]-seconds*60) > 1.01):
        issues.append("recording")
    error = load_limits(dict(info={"loads": score["loads"]}, forces=result["forces"],
                             press=result["press"], t=[seconds]))
    if error or score["recorded_load_error"] or info["loads"] != score["loads"]:
        issues.append("load history")
    if result["scrapes"]:
        issues.append("body scrape")
    deep = [k for k, (_, _, d) in result["touch"].items()
            if not k.startswith(("wheel", "cap")) and d > (.0025 if k.startswith("tip") else .001)]
    if deep:
        issues.append("deep contact")
    identity = info["identity"]
    if guide:
        if not score["follow"] or score["follow"]["longest_wrong_s"] != 0.:
            issues.append("missing or incorrect official guide tracking")
        if (identity["scans"] != round(seconds * 10) or not 0 < identity["fresh"] <= identity["scans"]
                or identity["stale"] or identity["wrong"] or identity["ambiguous"]
                or identity["smooth_scans"] or identity["exceptions"] or identity["arrival_age_s"] != [0.] * n):
            issues.append("identity, coverage or speed permission")
    return dict(seed=seed, mission=mission, cpu=info["cpu"], model=info["model"], geometry=info["geometry"],
                mass_sha256=info["mass_sha256"], seconds=seconds, achieved=len(ok), expected=n,
                official=score["passed"], follow=score["follow"], identity=identity, air_m=air["chord_bound_m"],
                contacts=len(score["touches"]), overlaps=score["ways_mm"], falls=score["falls"], deep=deep,
                loads=error, over=result["forces"]["over"], concerns=sorted(set(issues)))


def panel(folder, mission, seeds, manifest, guide_pass=False, slide_round=False, yield_ball=False, lane_clearance=False,
          guide_wait=False, street_clearance=False, aisle_priority=False, guide_skate=False, wait_throw=False, reverse_support=False,
          guard_merge=False, turn_landing=False, shadow_search=False, hold_merge=False, guide_stride=False, roller_edge=False, lane_pass=False, paved_support=False, lane_yield=False, barrier_clearance=False, protect_sightline=False, visible_bend=False,
          lane_queue=False, yield_progress=False, guide_departure=False, guide_detour=False, depth_seed=None,
          guide_approach=False, guide_traffic=False, yield_front=False):
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("supply each expected seed once")
    rows = []
    for seed in seeds:
        path = folder / f"{mission}-{seed}" / "metrics.json"
        try:
            raw = path.read_bytes()
            entry = row(json.loads(raw), manifest, mission, seed, guide_pass, slide_round, yield_ball,
                        lane_clearance, guide_wait, street_clearance, aisle_priority, guide_skate, wait_throw, reverse_support,
                        guard_merge, turn_landing, shadow_search, hold_merge, guide_stride, roller_edge, lane_pass, paved_support, lane_yield, barrier_clearance, protect_sightline, visible_bend,
                        lane_queue, yield_progress, guide_departure, guide_detour, depth_seed, guide_approach, guide_traffic, yield_front)
            entry["metrics_sha256"] = hashlib.sha256(raw).hexdigest()
        except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError) as exc:
            entry = dict(seed=seed, concerns=["missing or invalid result"], reason=str(exc))
        rows.append(entry)
    same = {tuple(r[k] for k in ("geometry", "model", "mass_sha256")) for r in rows if "geometry" in r}
    if len(same) > 1:
        for entry in rows:
            entry["concerns"].append("different simulation models")
    return dict(mission=mission, guide_pass=guide_pass, slide_round=slide_round, yield_ball=yield_ball, wait_throw=wait_throw,
                reverse_support=reverse_support, guard_merge=guard_merge, turn_landing=turn_landing, shadow_search=shadow_search, hold_merge=hold_merge,
                guide_stride=guide_stride, roller_edge=roller_edge, lane_pass=lane_pass, paved_support=paved_support, lane_yield=lane_yield, barrier_clearance=barrier_clearance,
                protect_sightline=protect_sightline, visible_bend=visible_bend, lane_queue=lane_queue, yield_progress=yield_progress,
                guide_departure=guide_departure, guide_detour=guide_detour, depth_seed=depth_seed,
                guide_approach=guide_approach, guide_traffic=guide_traffic, yield_front=yield_front,
                lane_clearance=lane_clearance, guide_wait=guide_wait, street_clearance=street_clearance, aisle_priority=aisle_priority, guide_skate=guide_skate,
                manifest_sha256=manifest, expected=len(seeds),
                screened=sum(not r["concerns"] for r in rows), rows=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("mission", choices=("daily_round", "follow_me"))
    parser.add_argument("--manifest-sha256", required=True, help="frozen SHA-256 of SHA256SUMS")
    parser.add_argument("--seeds", nargs="+", type=int, required=True)
    parser.add_argument("--guide-pass", action="store_true")
    parser.add_argument("--slide-round", action="store_true")
    parser.add_argument("--paved-support", action="store_true")
    parser.add_argument("--roller-edge", action="store_true")
    parser.add_argument("--reverse-support", action="store_true")
    parser.add_argument("--yield-ball", action="store_true")
    parser.add_argument("--wait-throw", action="store_true")
    parser.add_argument("--lane-clearance", action="store_true")
    parser.add_argument("--guide-wait", action="store_true")
    parser.add_argument("--guard-merge", action="store_true")
    parser.add_argument("--barrier-clearance", action="store_true")
    parser.add_argument("--lane-yield", action="store_true")
    parser.add_argument("--lane-pass", action="store_true")
    parser.add_argument("--guide-stride", action="store_true")
    parser.add_argument("--hold-merge", action="store_true")
    parser.add_argument("--lane-queue", action="store_true")
    parser.add_argument("--guide-approach", action="store_true")
    parser.add_argument("--guide-traffic", action="store_true")
    parser.add_argument("--depth-seed", type=int)
    parser.add_argument("--guide-detour", action="store_true")
    parser.add_argument("--guide-departure", action="store_true")
    parser.add_argument("--yield-front", action="store_true")
    parser.add_argument("--yield-progress", action="store_true")
    parser.add_argument("--visible-bend", action="store_true")
    parser.add_argument("--protect-sightline", action="store_true")
    parser.add_argument("--shadow-search", action="store_true")
    parser.add_argument("--turn-landing", action="store_true")
    parser.add_argument("--guide-skate", action="store_true")
    parser.add_argument("--aisle-priority", action="store_true")
    parser.add_argument("--street-clearance", action="store_true")
    opt = parser.parse_args()
    result = panel(opt.folder, opt.mission, opt.seeds, opt.manifest_sha256, opt.guide_pass,
                   opt.slide_round, opt.yield_ball, opt.lane_clearance, opt.guide_wait, opt.street_clearance, opt.aisle_priority, opt.guide_skate,
                   opt.wait_throw, opt.reverse_support, opt.guard_merge, opt.turn_landing, opt.shadow_search, opt.hold_merge, opt.guide_stride, opt.roller_edge, opt.lane_pass, opt.paved_support, opt.lane_yield, opt.barrier_clearance, opt.protect_sightline, opt.visible_bend,
                   opt.lane_queue, opt.yield_progress, opt.guide_departure, opt.guide_detour, opt.depth_seed,
                   opt.guide_approach, opt.guide_traffic, opt.yield_front)
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(result["screened"] != result["expected"])


if __name__ == "__main__":
    sys.exit(main())
