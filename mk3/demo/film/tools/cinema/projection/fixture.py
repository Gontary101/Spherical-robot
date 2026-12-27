"""Generate a silent, 24 fps binary frame counter with FFmpeg for local UI tests."""

import argparse
import subprocess
from pathlib import Path


def build(dest: Path, count: int):
    # White squares on a dark background encode frame n, least significant
    # bit first. Decoding the pixels checks the actual seek result.
    vf = [
        "drawbox=x=0:y=0:w=1920:h=8:color=0xffab61:t=fill",
        "drawtext=text=TEST     /     24 IPS:fontsize=42:fontcolor=0xffab61:x=195:y=313",
        "drawtext=text=%{n}:fontsize=156:fontcolor=white:x=190:y=420",
    ]
    vf.extend(
        f"drawbox=x={200 + 128 * j}:y=780:w=96:h=96:color=white:t=fill:enable='bitand(n,{1 << j})'"
        for j in range(12)
    )
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-n",
            "-threads",
            "1",
            "-filter_threads",
            "1",
            "-f",
            "lavfi",
            "-i",
            "color=0x101419:size=1920x1080:rate=24",
            "-an",
            "-vf",
            ",".join(vf),
            "-frames:v",
            str(count),
            "-threads",
            "1",
            "-c:v",
            "libx264",
            "-preset",
            "ultrafast",
            "-crf",
            "19",
            "-g",
            "24",
            "-pix_fmt",
            "yuv420p",
            "-video_track_timescale",
            "24000",
            "-movflags",
            "+faststart",
            dest,
        ],
        check=True,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("destination", type=Path)
    cli.add_argument("--atelier", action="store_true")
    args = cli.parse_args()
    build(args.destination, 727 if args.atelier else 3043)
