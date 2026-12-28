"""Re-encode the supplied master and three deliberate faults in temporary audio-only files.

No video is checked. No temporary audio is retained. Success describes the test,
never a release decision for the film.
"""

import argparse
from pathlib import Path
import subprocess as sp
import tempfile

import audioqa as qa


def encode(wave, out, altered=None):
    cmd = [*qa.FFMPEG, "-v", "error", "-n"]
    if altered is None:
        cmd.extend(["-i", str(wave.resolve())])
    else:
        cmd.extend(["-f", "f32le", "-ar", str(qa.RATE), "-ac", "2", "-i", "pipe:0"])
    cmd.extend(["-map", "0:a:0", "-c:a", "aac", "-threads:a", "1", "-b:a", "320k",
                "-ar", str(qa.RATE), "-movie_timescale", str(qa.RATE), "-movflags", "+faststart",
                str(out)])
    sp.run(cmd, check=True, input=None if altered is None else memoryview(altered).cast("B"))


def inspect(x, shots, path):
    clock = qa.audio_clock(path, qa.probe(path, "-show_streams")["streams"])
    y, levels = qa.decode(path)
    report = qa.compare(x, y, shots, levels)
    sync = report["synchronization"]
    report.pop("shots")
    joins = sync.pop("joins")
    sync["joins_checked"] = len(joins)
    sync["getup_cut"] = joins.get("getup")
    return dict(audio=clock, **report)


def exercise(wave, journal, folder):
    x, master_levels, shots = qa.reference(wave, journal)
    at = {name: a for name, a, _ in shots}
    frame = qa.RATE // qa.FPS
    cases = {}
    report = dict(schema="gyra-audio-rehearsal/1", scope="audio_only_no_film",
                  ffmpeg=qa.run(["ffmpeg", "-version"]).stdout.decode().splitlines()[0],
                  numpy=qa.np.__version__, script_sha256=qa.sha(Path(__file__)),
                  audioqa_sha256=qa.sha(Path(qa.__file__)), wave_sha256=qa.WAV_SHA,
                  journal_sha256=qa.JOURNAL_SHA, master_levels=master_levels, cases=cases)

    def check(name, data, change):
        path = folder / (name + ".m4a")
        print(name, flush=True)
        encode(wave, path, data)
        case = cases[name] = dict(change=change, **inspect(x, shots, path))
        path.unlink()
        return case

    control = check("control", None, {})
    control["expected"] = not control["issues"] and control["audio"]["matches_control"]

    y = x.copy()
    y[frame:] = x[:-frame]
    y[:frame] = 0
    delay = check("one_frame", y, dict(start=0, end=len(y), lag=frame))
    delay["expected"] = ("sync" in delay["issues"] and
                         delay["synchronization"]["getup_cut"]["lag"] == frame)

    # Keep the same duration, leave the rest of the waveform at its original time.
    cut = at["getup"]
    a, b = cut - qa.RATE // 4, cut + qa.RATE // 4
    lag = qa.RATE // 200
    y[:] = x
    y[a:b] = x[a-lag:b-lag]
    local = check("local_5ms", y, dict(start=a, end=b, lag=lag))
    local["expected"] = ("sync" in local["issues"] and
                         local["synchronization"]["getup_cut"]["lag"] == lag)

    a = at["rolling"] + 8 * qa.RATE
    b = a + qa.RATE // 50
    y[:] = x
    y[a:b, 1] = 0
    hole = check("right_gap_20ms", y, dict(start=a, end=b, channel="R", gain=0))
    witness = hole["continuity"]["failures"].get("hole", {}).get("first", {})
    hole["expected"] = (witness.get("channel") == "R" and
                        a - qa.BLOCK < witness["pair"] < b)
    # Check that the negatives really test more than the global meter.
    report["all_meet_meter"] = all("loudness_or_peak" not in case["issues"] for case in cases.values())
    report["passed"] = report["all_meet_meter"] and all(case["expected"] for case in cases.values())
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wave", type=Path)
    parser.add_argument("--journal", type=Path)
    parser.add_argument("--report", type=Path, required=True)
    opts = parser.parse_args()
    if opts.report.exists() or opts.report.is_symlink() or not opts.report.parent.is_dir():
        parser.error("Choose an unused report path in an existing directory")
    with tempfile.TemporaryDirectory() as tmp:
        report = exercise(opts.wave, opts.journal or opts.wave.with_suffix(".json"), Path(tmp))
    qa.save(opts.report, report)
    for name, case in report["cases"].items():
        print(name, case["expected"], case["issues"])
    return int(not report["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
