"""Small integration exercise on two real, equally long segments. Never edits the originals."""

import argparse
import json
import subprocess as sp
import tempfile
from pathlib import Path

import pictureqa as qa


def remux(tmp, order):
    queue = tmp / "shots.txt"
    queue.write_text("".join(f"file '{sid}.mp4'\n" for sid in order))
    out = tmp / ("then".join(order) + ".mp4")
    sp.run(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-xerror",
            "-n",
            "-f",
            "concat",
            "-safe",
            "1",
            "-i",
            queue,
            "-map",
            "0:v:0",
            "-c:v",
            "copy",
            "-video_track_timescale",
            "24000",
            "-movflags",
            "+faststart",
            out,
        ],
        check=True,
    )
    return out


def checks(video, path):
    d = qa.load_delivery(path)
    order = ("r_parts", "end")
    if d.LENGTHS["r_parts"] != d.LENGTHS["end"]:
        raise ValueError("This demonstration requires equal-length source shots")
    # A private copy of deliver imported for this process only. The demonstration
    # timeline has two shots. It can never count as a full programme verification.
    d.LENGTHS = {k: d.LENGTHS[k] for k in order}
    d.FRAMES = sum(d.LENGTHS.values())
    result = {"scope": "two-shot demonstration only", "pair": list(order), "frames": d.FRAMES}
    with tempfile.TemporaryDirectory() as root:
        tmp = Path(root)
        for sid in order:
            (tmp / (sid + ".mp4")).symlink_to((video / (sid + ".mp4")).resolve(strict=True))
        for mode, sequence in [("correct", order), ("swapped", order[::-1])]:
            final = remux(tmp, sequence)
            r = qa.analyse(d, video, final=final)
            result[mode] = {
                k: r[k]
                for k in (
                    "checker_sha256",
                    "delivery_sha256",
                    "ffmpeg",
                    "segments_sequence_sha256",
                    "final",
                    "integrity",
                    "mismatches",
                )
            }
            result[mode]["input_sha256"] = {s["id"]: s["file_sha256"] for s in r["shots"]}
    if (
        result["correct"]["integrity"] != "exact_pixels"
        or result["swapped"]["integrity"] != "different_pixels"
        or result["correct"]["input_sha256"] != result["swapped"]["input_sha256"]
    ):
        raise qa.IntegrityError("Unexpected demonstration results")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("--delivery", type=Path)
    args = parser.parse_args()
    print(json.dumps(checks(args.video, args.delivery), indent=2))
