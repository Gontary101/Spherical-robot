"""Plan final frame transfers or encode already completed Cycles batches.

    python tools/final_stream.py seal /tmp/edit.json
    python tools/final_stream.py encode /tmp/edit.json /tmp/incoming /tmp/film.mp4

A single H.264 stream in edit order. Only temporary files in the incoming
spool can be consumed with --consume. Keep originals on the source machines.
No Blender, network access, falling back to stills, or audio processing.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace

import numpy as np
from frame_batches import batches, contract, digest, identity, label, need, read, unpack

HOME = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HOME))
import filmspec as fs  # noqa: E402
import preflight  # noqa: E402


def mist_schedule(film, shot):
    import air
    rooms = [[] for _ in range(shot["n"])]
    mist = []
    if shot["scene"] != "campus" or not fs.mist(shot) or shot.get("air", {}) is False:
        return rooms, mist
    for k in range(shot["n"]):
        c = fs.camera(film, shot, k)
        mat = np.eye(4)
        mat[:3, :3], mat[:3, 3] = c["R"], c["pos"]
        camera = SimpleNamespace(matrix_world=mat)
        rooms[k] = list(air.rooms(camera))
        if rooms[k] and air.due(k, shot["n"], camera):
            mist.append(k)
    return rooms, mist


def catalogue(block):
    import unseen
    need(not any(os.environ.get(k) for k in ("SKIP", "SCENE", "LIGHT")), "temporary scene or edit override")
    report = preflight.inspect()
    need(report["status"] == "clear", json.dumps(report, ensure_ascii=False))
    film = fs.film()
    need([s["id"] for s in film["shots"]] == [s["id"] for s in report["shots"]], "incomplete edit")
    need(film["total"] == report["planned"]["frames"], "different timeline lengths")
    need((film["width"], film["height"], film["fps"]) == (1920, 1080, 24), "not the final profile")
    need(1 <= block <= 24, "bad transfer size")
    verified = read(Path(fs.OUT) / "verified.json")
    worlds = {}
    shots = []
    for s in film["shots"]:
        sid = s["id"]
        v = verified[sid]
        if v["world"]:
            need(worlds.setdefault(s["scene"], v["world"]) == v["world"], "mixed worlds")
        values = fs.inputs(s)
        scene = values.pop("world")
        # Flying leaves are checked separately by leaves.py. Pin the exact
        # shipped leaf mask for the worker instead of the verification copy.
        need(all(v["made_of"].get(k) == val for k, val in values.items() if k != "leaves"), f"stale proof {sid}")
        r = fs.rec(s["rec"])
        if not fs.posed(s):
            need(not fs.claims(s, r) and not fs.hasty(s, r), f"incorrect claim or speed in {sid}")
        if s["scene"] == "campus":
            need(not unseen.touches(s, r) and fs.nearest(film, s)[0] >= fs.NEAR, f"campus contact or camera distance in {sid}")
        rooms, mist = mist_schedule(film, s)
        shots.append(dict(id=sid, n=s["n"], start=s["start"], made_of=values, scene=scene, rooms=rooms, mist=mist))
    for row, s in zip(shots, film["shots"]):
        row["world"] = worlds[s["scene"]]
    inputs = ["filmspec.py", "finish.py", "blender_film.py", "robot_shots.py", "tools/film_robot.json",
              "tools/frame_batches.py", "tools/final_stream.py", "tools/worker_inventory.py",
              "../world/air.py", "../world/layout.py", "../world/wind.py", "../world/quarter.py", "../world/quarter.json",
              "tools/robot_build.py", "assets/gaits.npz", "robot_materials.py", "touch.py", "people.py",
              "actor_clock.py", "../../spec.py", "scenes.json"]
    sources = {i: digest(HOME / i) for i in inputs}
    sources["fonts"] = {p.name: digest(p) for p in (HOME / "fonts").glob("*.ttf")}
    sources["film"] = digest(Path(os.environ.get("FILM") or HOME / "film.json"))
    sources["robot.json"] = digest(Path(fs.ROBOT) / "robot.json")
    sources["freeze"] = digest(Path(fs.FROZEN))
    plan = dict(format=1, gate="clear", fps=film["fps"], width=film["width"], height=film["height"],
                frames=film["total"], shots=shots, sources=sources, block=block)
    return dict(plan, sha256=identity(plan))


def await_archive(archive, timeout):
    end = time.monotonic() + timeout
    while not archive.is_file() or not archive.with_suffix(".sha256").is_file():
        if time.monotonic() >= end:
            raise TimeoutError(archive.name)
        time.sleep(2)


def accept(info, cards, seen):
    """Anchor a shot to one GPU kind and its overlapping frames to identical bytes."""
    sid = info["id"]
    device = (info["gpu"], info["backend"])
    need(cards.setdefault(sid, device) == device, f"changed GPU kind or backend for {sid}")
    for name, sha in info["files"].items():
        need(seen.setdefault((sid, name), sha) == sha, f"conflicting context in {sid}/{name}")


def inspect_video(path, release):
    command = ["ffprobe", "-v", "error", "-count_frames", "-show_streams", "-of", "json", str(path)]
    stream, = json.loads(subprocess.check_output(command))["streams"]
    expected = dict(codec_name="h264", width=release["width"], height=release["height"], pix_fmt="yuv420p",
                    avg_frame_rate=f"{release['fps']}/1", nb_read_frames=str(release["frames"]),
                    color_space="bt709", color_transfer="bt709", color_primaries="bt709")
    for field, value in expected.items():
        need(stream.get(field) == value, f"unexpected {field}: {stream.get(field)}")
    return stream


def inspect_pixels(root, files):
    """Reject unreadable, preview-sized and nonfinite frames before grading can resize or clip them."""
    import air
    import finish
    for name in files:
        p = str(root / name)
        if name.endswith("_mist.exr"):
            rgb, z = air.read(p)
            need(z.shape == (540, 960) and np.isfinite(z).all(), f"bad mist depth at {name}")
            shape = (540, 960, 3)
        elif name.endswith(".exr"):
            rgb = finish.exr(p)
            shape = (1080, 1920, 3)
        else:
            continue
        need(rgb.shape == shape and np.isfinite(rgb).all(), f"bad scene pixels at {name}")


def encode(release, spool, output, timeout, consume):
    import finish
    import PyOpenColorIO as ocio
    need(output.suffix == ".mp4", "use an MP4 destination")
    need(not output.exists() and not output.with_suffix(".audit.json").exists(), "choose a fresh output")
    need(spool.is_dir(), "missing spool")
    need(catalogue(release["block"]) == release, "active edit changed since sealing")
    ocio.Config.CreateFromFile(finish.OCIO_CONFIG)
    finish.cv2.setNumThreads(1)
    film = fs.film()
    live = {s["id"]: s for s in film["shots"]}
    cards, seen, history = {}, {}, []
    total = 0
    original = fs.OUT
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        tmp = Path(tmp)
        stage = tmp / "film.mp4"
        command = ["ffmpeg", "-nostdin", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080",
                   "-r", "24", "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p",
                   "-color_primaries", "bt709", "-color_trc", "bt709", "-colorspace", "bt709", "-movflags", "+faststart", str(stage)]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as pipe:
            try:
                for s, a, b in batches(release):
                    need(total == s["start"] + a, "non-contiguous output")
                    archive = spool / (label(s, a, b) + ".tar")
                    print("Awaiting", archive.name, flush=True)
                    await_archive(archive, timeout)
                    with tempfile.TemporaryDirectory(dir=tmp) as folder:
                        fs.OUT = folder
                        root = Path(folder) / "raw/final" / s["id"]
                        info = unpack(archive, root, release, s, a, b)
                        accept(info, cards, seen)
                        inspect_pixels(root, info["files"])
                        for k in range(a, b):
                            image = finish.compose(film, live[s["id"]], k, "final")
                            need(image.shape == (1080, 1920, 3) and image.dtype == np.uint8, "wrong final pixels")
                            need(pipe.stdin.write(image.tobytes()) == image.nbytes, "short encoder write")
                            total += 1
                        history.append(dict(info, archive_sha256=digest(archive)))
                    if consume:
                        archive.unlink()
                        archive.with_suffix(".sha256").unlink()
                    print("Accepted", archive.name, total, flush=True)
                pipe.stdin.close()
                need(pipe.wait() == 0 and total == release["frames"], "incomplete encode")
            except BaseException:
                if pipe.poll() is None:
                    pipe.kill()
                raise
            finally:
                fs.OUT = original
        stream = inspect_video(stage, release)
        need(catalogue(release["block"]) == release, "source changed during encode")
        log = dict(edit=release["sha256"], output=digest(stage), frames=total, stream=stream, cards=cards,
                   config=digest(Path(finish.OCIO_CONFIG)), batches=history)
        (tmp / "audit.json").write_text(json.dumps(log, indent=2))
        (tmp / "audit.json").replace(output.with_suffix(".audit.json"))
        stage.replace(output)
    print("Verified", total, "frames", output)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    modes = p.add_subparsers(dest="action", required=True)
    spec = modes.add_parser("seal")
    spec.add_argument("edit", type=Path)
    spec.add_argument("--block", type=int, default=24)
    video = modes.add_parser("encode")
    video.add_argument("edit", type=Path)
    video.add_argument("spool", type=Path)
    video.add_argument("output", type=Path)
    video.add_argument("--timeout", type=int, default=0, help="seconds to await each missing transfer")
    video.add_argument("--consume", action="store_true", help="delete accepted transfer copies from the spool")
    args = p.parse_args()
    if args.action == "seal":
        need(not args.edit.exists(), "choose a new edit file")
        data = catalogue(args.block)
        args.edit.write_text(json.dumps(data, indent=2))
        print(data["sha256"], len(list(batches(data))), "batches")
    else:
        encode(contract(args.edit), args.spool, args.output, args.timeout, args.consume)
