"""Audit the decoded pictures of a GYRA cut and flag visual events for review.

Use alongside deliver.py. All indices and inclusive frame ranges start at zero.
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import itertools
import json
import subprocess as sp
import sys
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import numpy as np


class IntegrityError(ValueError):
    """The input could not be decoded or does not meet the picture contract."""


def load_delivery(path):
    if path is None:
        here = Path(__file__).resolve().parent
        path = next(
            (p / "deliver.py" for p in (here, here.parent) if (p / "deliver.py").is_file()), None
        )
    if path is None or not path.is_file():
        raise FileNotFoundError("Pass --delivery pointing to the project’s deliver.py")
    spec = importlib.util.spec_from_file_location("gyra_delivery", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if sum(module.LENGTHS.values()) != module.FRAMES or module.FPS != 24:
        raise ValueError("Inconsistent deliver.py timeline")
    return module


def decode(path, width, height):
    # One buffer per frame in presentation order. '+' forbids implicit pixel conversion.
    # No -r, frame-rate filter, trimming or frame limit, including on the last shot.
    size = width * height * 3 // 2
    command = [
        "ffmpeg",
        "-nostdin",
        "-v",
        "error",
        "-xerror",
        "-threads",
        "1",
        "-noautorotate",
        "-i",
        str(path.resolve()),
        "-map",
        "0:v:0",
        "-an",
        "-sn",
        "-dn",
        "-fps_mode",
        "passthrough",
        "-c:v",
        "rawvideo",
        "-pix_fmt",
        "+yuv420p",
        "-threads:v",
        "1",
        "-f",
        "rawvideo",
        "pipe:1",
    ]
    with sp.Popen(command, stdout=sp.PIPE, stdin=sp.DEVNULL, stderr=sp.DEVNULL) as proc:
        try:
            while raw := proc.stdout.read(size):
                if len(raw) != size:
                    raise IntegrityError(f"{path.name} partial decoded picture")
                yield raw
            if proc.wait():
                raise IntegrityError(f"{path.name} ffmpeg decode failure")
        finally:
            if proc.poll() is None:
                proc.kill()


@dataclass
class Sample:
    digest: str
    y: np.ndarray
    uv: np.ndarray
    dark: float
    bright: float


def measure(raw, digest, width, height):
    # 120 x 60 area means of the native code values, with the same cells on all planes.
    pixels = width * height
    y = np.frombuffer(raw, np.uint8, count=pixels)
    uv = np.frombuffer(raw, np.uint8, offset=pixels)
    return Sample(
        digest,
        y.reshape(60, height // 60, 120, width // 120).mean((1, 3), dtype=np.float32).ravel(),
        uv.reshape(2, 60, height // 120, 120, width // 240).mean((2, 4), dtype=np.float32).ravel(),
        np.count_nonzero(y <= 24) / pixels,
        np.count_nonzero(y >= 235) / pixels,
    )


def scan(path, n, delivery, *, visual):
    before = path.stat()
    try:
        (stream,) = [v for v in delivery.probe(path)["streams"] if v["codec_type"] == "video"]
        delivery.stream_video(stream, n)
    except (ValueError, KeyError, TypeError, sp.CalledProcessError) as err:
        raise IntegrityError(f"{path.name} bad video stream or count ({err})") from err
    w, h = stream["width"], stream["height"]
    hashes, samples = [], []
    for raw in decode(path, w, h):
        digest = hashlib.sha256(raw).hexdigest()
        hashes.append(digest)
        if visual:
            samples.append(measure(raw, digest, w, h))
    if len(hashes) != n:
        raise IntegrityError(f"{path.name} decoded {len(hashes)} frames, expected {n}")
    source = delivery.sha(path)
    after = path.stat()
    if (before.st_ino, before.st_size, before.st_mtime_ns) != (
        after.st_ino,
        after.st_size,
        after.st_mtime_ns,
    ):
        raise IntegrityError(f"{path.name} changed while decoding")
    return source, hashes, samples


def rolling_hash(digests):
    return hashlib.sha256(b"".join(bytes.fromhex(d) for d in digests)).hexdigest()


def runs(values):
    """Yield inclusive spans of truthy elements."""
    first = None
    for i, flag in enumerate(values):
        if flag and first is None:
            first = i
        elif not flag and first is not None:
            yield first, i - 1
            first = None
    if first is not None:
        yield first, i


def rounded(x):
    return round(float(x), 4)


def pulse_strength(before, entry, last, after):
    """Minimum edge magnitude only for cells that return towards their initial value."""
    up = entry - before
    down = after - last
    strength = np.minimum(np.abs(up), np.abs(down))
    return np.where((up * down < 0) & (np.abs(after - before) <= 0.45 * strength), strength, 0.0)


def flicker_areas(samples, step):
    """Area sharing four reversals across six samples, using the same spatial cells."""
    edges = [b.y - a.y for a, b in zip(samples, samples[step:], strict=False)]
    area = []
    for i in range(len(samples) - 5 * step):
        direction = np.sign(edges[i])
        minimum = np.abs(edges[i])
        for j in range(1, 5):
            direction *= -1
            np.minimum(minimum, direction * edges[i + j * step], out=minimum)
        area.append(float(np.mean(minimum >= 3)))
    return area


def review(samples, first):
    """Visual heuristics within one shot. No flags here affect integrity."""
    flags = []
    means = np.array([s.y.mean() for s in samples])
    dark = [s.dark for s in samples]
    bright = [s.bright for s in samples]

    def event(kind, lo, hi, **evidence):
        flags.append(
            {
                "kind": kind,
                "local": [lo, hi],
                "film": [first + lo, first + hi],
                "evidence": {k: rounded(v) for k, v in evidence.items()},
            }
        )

    for name, fractions in (("black", dark), ("white", bright)):
        for lo, hi in runs(x >= 0.99 for x in fractions):
            event(name, lo, hi, fraction=max(fractions[lo : hi + 1]))

    exact, still, mad, jump = [], [], [], []
    for earlier, later in itertools.pairwise(samples):
        delta = later.y - earlier.y
        average = float(delta.mean())
        distance = np.abs(delta)
        mad.append(float(distance.mean()))
        exact.append(earlier.digest == later.digest)
        still.append(
            mad[-1] <= 0.35
            and np.mean(distance > 1.0) <= 0.02
            and np.mean(np.abs(later.uv - earlier.uv)) <= 0.35
        )
        same = np.mean(np.sign(average) * delta >= 3)
        jump.append(abs(average) >= 9 and same >= 0.65)
    for a, b in runs(exact):
        event("identical", a, b + 1, frames=b - a + 2)
    for a, b in runs(still):
        if b - a + 1 >= 8 and not all(exact[a : b + 1]):
            event("near_static", a, b + 1, peak_mad=max(mad[a : b + 1]))
    for a, b in runs(jump):
        event(
            "exposure_step",
            a,
            b + 1,
            change=means[b + 1] - means[a],
            largest_step=max(abs(np.diff(means[a : b + 2]))),
        )

    # A sustained shift over half a second. Pans and fades can legitimately trigger it.
    drift = []
    for a, b in zip(samples, samples[12:], strict=False):
        delta = b.y - a.y
        average = float(delta.mean())
        drift.append(abs(average) >= 35 and np.mean(np.sign(average) * delta >= 12) >= 0.65)
    for a, b in runs(drift):
        event("exposure_drift", a, b + 12, change=means[b + 12] - means[a])

    for i, value in enumerate(mad):
        neighbors = mad[max(i - 6, 0) : i] + mad[i + 1 : i + 7]
        if neighbors:
            reference = float(np.median(neighbors))
            if value >= max(14.0, 3.5 * reference):
                event("abrupt_change", i, i + 1, mae=value, neighborhood=reference)

    # A pulse returns towards the previous picture after one to three frames.
    # Reject long ramps and look for changes shared by the same area.
    for i in range(1, len(samples) - 1):
        for j in range(i + 1, min(i + 4, len(samples))):
            points = samples[i - 1], samples[i], samples[j - 1], samples[j]
            y_strength = pulse_strength(*(frame.y for frame in points))
            local = np.mean(y_strength >= 40)
            broad = np.mean(y_strength >= 12)
            uv_strength = pulse_strength(*(frame.uv for frame in points))
            chroma = np.mean(np.any(uv_strength.reshape(2, -1) >= 32, axis=0))
            if local >= 0.08 or broad >= 0.5 or chroma >= 0.1:
                event("pulse", i, j - 1, local_area=local, broad_area=broad, chroma_area=chroma)
                break

    largest = 0.0
    for step in range(1, 7):
        areas = flicker_areas(samples, step)
        largest = max(largest, max(areas, default=0.0))
        for a, b in runs(x >= 0.12 for x in areas):
            event("flicker", a, b + 5 * step, lag=step, reversing_area=max(areas[a : b + 1]))

    return {
        "mean_Y_range": [rounded(min(means)), rounded(max(means))],
        "max_dark_fraction": rounded(max(dark)),
        "max_bright_fraction": rounded(max(bright)),
        "max_abs_mean_Y_step": rounded(max(abs(np.diff(means)), default=0)),
        "max_tile_mae": rounded(max(mad, default=0)),
        "max_flicker_area": rounded(largest),
        "largest_change_at": first + 1 + int(np.argmax(mad)) if mad else None,
        "flags": sorted(flags, key=lambda x: (x["local"][0], x["kind"])),
    }


def compare(shots, actual):
    """Compare by exact index. Keep frame ranges and identify misplaced frames."""
    expected = [x for shot in shots for x in shot["pixels_sha256"]]
    if len(expected) != len(actual):
        raise IntegrityError("decoded programme count and reference count differ")
    origins = {}
    for i, d in enumerate(expected):
        origins.setdefault(d, i)
    errors = []
    for shot in shots:
        start = shot["first"]
        wanted = shot["pixels_sha256"]
        got = actual[start : start + len(wanted)]
        different = [a != b for a, b in zip(wanted, got, strict=True)]
        shot["final_sequence_sha256"] = rolling_hash(got)
        shot["different_frames"] = sum(different)
        for a, b in runs(different):
            errors.append(
                {
                    "shot": shot["id"],
                    "local": [a, b],
                    "film": [start + a, start + b],
                    "expected_at_start": wanted[a],
                    "received_at_start": got[a],
                    "first_matching_reference": origins.get(got[a]),
                }
            )
    return errors


def analyse(delivery, video, selected=None, final=None):
    if final is not None and selected is not None:
        raise ValueError("Comparing the final MP4 requires all shots")
    names = list(delivery.LENGTHS) if selected is None else selected
    if not names or len(set(names)) != len(names) or not set(names) <= delivery.LENGTHS.keys():
        raise ValueError("Unknown, empty or repeated shot selection")
    shots, cuts, total, first = [], [], 0, 0
    previous = None
    end = -1
    counts = Counter()
    for sid, n in delivery.LENGTHS.items():
        if sid in names:
            source, hashes, samples = scan(video / (sid + ".mp4"), n, delivery, visual=True)
            metrics = review(samples, first)
            counts.update(x["kind"] for x in metrics["flags"])
            if previous is not None and first == end:
                boundary = {
                    "at": first,
                    "before": shots[-1]["id"],
                    "after": sid,
                    "identical": previous.digest == samples[0].digest,
                    "delta_mean_Y": rounded((samples[0].y - previous.y).mean()),
                    "tile_mae": rounded(np.abs(samples[0].y - previous.y).mean()),
                }
                if boundary["identical"]:
                    counts["identical_at_cut"] += 1
                cuts.append(boundary)
            previous, end = samples[-1], first + n
            shots.append(
                {
                    "id": sid,
                    "first": first,
                    "frames": n,
                    "file_sha256": source,
                    "sequence_sha256": rolling_hash(hashes),
                    "pixels_sha256": hashes,
                    "visual": metrics,
                }
            )
            total += n
            del samples
        first += n
    expected = [x for shot in shots for x in shot["pixels_sha256"]]
    report = {
        "schema": "gyra-picture-qa/1",
        "fps": delivery.FPS,
        "frames": total,
        "format": "raw yuv420p, Y/U/V",
        "delivery_sha256": delivery.sha(delivery.__file__),
        "checker_sha256": delivery.sha(__file__),
        "ffmpeg": sp.check_output(["ffmpeg", "-version"], text=True).splitlines()[0],
        "numpy": np.__version__,
        "segments_sequence_sha256": rolling_hash(expected),
        "shots": shots,
        "cuts": cuts,
        "inspect": dict(counts),
        "mismatches": [],
        "final": None,
        "integrity": "segments_decoded",
    }
    if final is not None:
        source, actual, _ = scan(final, delivery.FRAMES, delivery, visual=False)
        errors = compare(shots, actual)
        report.update(
            final={
                "file_sha256": source,
                "sequence_sha256": rolling_hash(actual),
                "compared_frames": len(actual),
                "different_frames": sum(s["different_frames"] for s in shots),
            },
            mismatches=errors,
            integrity="different_pixels" if errors else "exact_pixels",
        )
    return report


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path, help="directory of <shot>.mp4 segments")
    parser.add_argument(
        "--delivery",
        type=Path,
        help="trusted project deliver.py, by default beside or above this script",
    )
    parser.add_argument(
        "--report", type=Path, required=True, help="new JSON output, refuses overwrite"
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--shots", nargs="+", help="inspect listed segments in timeline order")
    mode.add_argument(
        "--all-segments", action="store_true", help="inspect all segments without a final master"
    )
    mode.add_argument(
        "--final", type=Path, help="compare every frame of this MP4 against every segment"
    )
    opts = parser.parse_args(args)
    if opts.report.exists() or opts.report.is_symlink() or not opts.report.parent.is_dir():
        parser.error("Choose an unused report path in an existing directory")
    try:
        delivery = load_delivery(opts.delivery)
        report = analyse(delivery, opts.video, opts.shots, opts.final)
    except IntegrityError as e:
        report = {"schema": "gyra-picture-qa/1", "integrity": "decode_error", "error": str(e)}
    except (OSError, ValueError, sp.SubprocessError) as e:
        print(e, file=sys.stderr)
        return 2
    with opts.report.open("x", encoding="utf-8") as f:
        json.dump(report, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")
    print(
        json.dumps(
            {
                k: report[k]
                for k in ("integrity", "frames", "inspect", "final", "error")
                if k in report
            }
        )
    )
    return int(report["integrity"] not in ("segments_decoded", "exact_pixels"))


if __name__ == "__main__":
    raise SystemExit(main())
