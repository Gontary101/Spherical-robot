"""Cut a full-physics recording from play.py --rec.

    cutrec.py IN OUT FROM TO MISSION_START CODE [slim]

FROM and TO are seconds on IN's recording clock, snapped to the nearest
camera frames. TO is exclusive. MISSION_START is IN's origin in the mission.
Use slim to omit the map points and grid (keep both for the sensor shot).

Forces are summaries of the entire parent recording. A cut cannot recover
local peaks or reset the load filters. Keep the samples, counts, peaks and
event recording_s together on the original clock. info.cut.recording_s
locates the clip on that clock. Wheel pressure maxima are also retained,
with their times relative to the clip as expected by filmspec.load_limits.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
import tempfile


def cut(d, a, b, t0, code, source, slim=False):
    """Return a clip without changing d, so several clips can share one read."""
    n, hz = len(d["t"]), d["hz"]
    if not all(map(math.isfinite, (a, b, t0, hz))) or hz <= 0 or a < 0:
        raise ValueError("invalid cut time or sample rate")
    i, j = round(a * hz), round(b * hz)
    if not 0 <= i < j <= n:
        raise ValueError(f"empty or out-of-range cut [{i}, {j}) in {n} frames")
    if any(not math.isfinite(t) for t in d["t"]) or any(x >= y for x, y in zip(d["t"], d["t"][1:])):
        raise ValueError("invalid time samples")
    start, end = i / hz, j / hz
    def local(t):
        return round(t - start, 6)
    info = dict(d["info"])
    origin = info.get("cut", {}).get("recording_s", [0.])[0]
    if "forces" in d:
        # A short clip must not turn a parent with incomplete coverage into a pass.
        loads = d["forces"]
        samples = loads.get("samples") if isinstance(loads, dict) else None
        if type(samples) is not int or samples < 1 or .002 * samples + 1e-6 < origin + d["t"][-1]:
            raise ValueError("integration samples do not cover the parent recording")
    clip = dict(d)
    for key in ("t", "mast", "tau", "v", "w", "pitch", "people"):
        if len(d[key]) != n:
            raise ValueError(f"{key} must have {n} rows")
        clip[key] = d[key][i:j]
    clip["t"] = [local(t) for t in clip["t"]]
    for key, width in (("bodies", 7), ("way", 5), ("dyn", 7)):
        clip[key] = {}
        for name, row in d[key].items():
            if key == "dyn" and len(row) == 7:  # Recorder.save compresses stationary objects.
                clip[key][name] = row
            elif len(row) == n * width:
                clip[key][name] = row[i*width:j*width]
            else:
                raise ValueError(f"{key}.{name} has {len(row)} values, expected {n*width}")

    for key in ("say", "path", "points", "grid", "goal"):
        rows = d[key]
        first = max(0, bisect.bisect_right(rows, i, key=lambda x: x[0]) - 1)
        last = bisect.bisect_left(rows, j, key=lambda x: x[0])
        clip[key] = [[max(0, frame-i), value] for frame, value in rows[first:last]]
    if slim:
        clip["points"], clip["grid"] = [], []

    # Physics-rate tracks need the adjacent samples for interpolation at a
    # cut. A dent affects pictures up to 2.1 ms away (blender_film.dent).
    for key, width in (("fine", 13), ("dents", 8)):
        clip[key] = {}
        for name, rows in d.get(key, {}).items():
            if any(len(row) != width for row in rows):
                raise ValueError(f"invalid {key}.{name} row width")
            if any(x[0] > y[0] for x, y in zip(rows, rows[1:])):
                raise ValueError(f"unordered {key}.{name} rows")
            if key == "fine" and rows and (rows[0][0] >= end or rows[-1][0] < start):
                continue
            pad = .0021 if key == "dents" else 0.
            lo = bisect.bisect_left(rows, start-pad, key=lambda x: x[0])
            hi = bisect.bisect_right(rows, end+pad, key=lambda x: x[0])
            if key == "fine":
                lo, hi = max(0, lo-1), hi+1
            if selected := rows[lo:hi]:
                clip[key][name] = [[local(t), *v] for t, *v in selected]

    # Retain contacts at the first instant, including submillisecond impacts.
    # The depth is the conservative maximum over the parent's whole interval.
    for key in ("touch", "scrapes"):
        clip[key] = {k: [local(max(first, start)), local(min(last, end)), depth]
                     for k, (first, last, depth) in d[key].items() if first < end and last >= start}
    if "onsets" in d:
        # A continuing contact is not a new impact at the cut. The start
        # selects the event and the initial 40 ms of the parent determine
        # its force and impulse even when the edit ends during that window.
        clip["onsets"] = {}
        for pair, events in d["onsets"].items():
            rows = []
            previous = -math.inf
            for first, last, peak, impulse in events:
                if (not all(map(math.isfinite, (first, last, peak, impulse)))
                        or first <= previous or first > last or min(peak, impulse) < 0):
                    raise ValueError(f"invalid contact onset for {pair}")
                previous = last
                if start <= first < end:
                    rows.append([local(first), local(min(last, end)), peak, impulse])
            if rows:
                clip["onsets"][pair] = rows
    clip["press"] = {k: [local(t), *loads] for k, (t, *loads) in d["press"].items()}
    if "hit" in info:
        info["hit"] = local(info["hit"])
    if "modes" in info:
        info["modes"] = [[local(t), mode] for t, mode in info["modes"] if t < end]
    def interval(offset):
        return [round(offset + t, 6) for t in (start, end)]

    info.update(autonomy=code, cut=dict(of=Path(source).name, mission_s=interval(t0),
                                        recording_s=interval(origin)))
    clip["info"] = info
    return clip


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path)
    parser.add_argument("out", type=Path)
    for key in ("start", "end", "mission_start"):
        parser.add_argument(key, type=float)
    parser.add_argument("code")
    parser.add_argument("mode", nargs="?", choices=("slim",))
    args = parser.parse_args()
    with args.src.open() as stream:
        clip = cut(json.load(stream), args.start, args.end, args.mission_start,
                   args.code, args.src, slim=args.mode == "slim")
    with tempfile.TemporaryDirectory(dir=args.out.parent) as folder:
        tmp = Path(folder, args.out.name)
        with tmp.open("w") as stream:
            json.dump(clip, stream, separators=(",", ":"), allow_nan=False)
        tmp.replace(args.out)
    print(args.out, len(clip["t"]), "frames")


if __name__ == "__main__":
    main()
