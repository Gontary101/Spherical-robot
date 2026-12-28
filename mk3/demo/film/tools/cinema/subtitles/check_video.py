"""Optional clock check for an assembled film. Does not decode, render or modify media."""
import argparse
from fractions import Fraction
import json
from pathlib import Path
import subprocess

from subtitles import CHAPTERS, FRAMES, HERE, JOURNAL, RATE, read, require, timeline


def verify(meta, packets, score):
    timeline(score, read(HERE / "cues.json"))
    streams = meta["streams"]
    video, = [s for s in streams if s["codec_type"] == "video"]
    audio, = [s for s in streams if s["codec_type"] == "audio"]
    require((video["width"], video["height"]) == (1920, 1080), "video size")
    require(Fraction(video["avg_frame_rate"]) == RATE, "frame rate")
    require(int(audio["sample_rate"]) == 48000 and int(audio["channels"]) == 2,
            "stereo audio")
    require(Fraction(audio["start_time"]) == 0, "audio offset")
    pts = sorted(int(p["pts"]) for p in packets)
    base = Fraction(video["time_base"])
    require(len(pts) == FRAMES and all(p * base == Fraction(i, RATE) for i,p in enumerate(pts)),
            "presentation clock")
    chapters = [(s["start"], CHAPTERS[s["id"]][0]) for s in score["shots"] if s["id"] in CHAPTERS]
    require(len(meta["chapters"]) == len(chapters), "chapter count")
    for marker, (frame, title) in zip(meta["chapters"], chapters, strict=True):
        time = int(marker["start"]) * Fraction(marker["time_base"])
        require(marker["tags"]["title"] == title and abs(time-Fraction(frame, RATE)) <= Fraction(1,1000),
                "chapter " + title)
    return dict(video_pts=len(pts), fps=RATE, chapters=len(chapters), audio_rate=48000)


def probe(video, *args):
    return json.loads(subprocess.check_output(
        ["ffprobe", "-v", "error", *args, "-of", "json", str(video.resolve(strict=True))]
    ))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("journal", type=Path)
    cli.add_argument("video", type=Path)
    args = cli.parse_args()
    score = read(args.journal, JOURNAL)
    report = verify(
        probe(args.video, "-show_streams", "-show_chapters"),
        probe(args.video, "-select_streams", "v:0", "-show_packets", "-show_entries", "packet=pts")["packets"],
        score,
    )
    print(json.dumps(report, indent=2))
