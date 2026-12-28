"""Supply registered Cycles mist and depth layers during a full-resolution camera pass.

The original launcher, beauty render, motion, and frame receipt code run unchanged.
A separate receipt records the origin and use of every offloaded layer.
"""
from pathlib import Path
import hashlib
import json
import math
import os
import runpy
import sys
import time

EDITION = "4a5c28866ebe16c8b18a86141e1bb3e9680e871ba1ee970e55e568ffea74a97e"
AIR = "0e7313482577f2333fc992ae3b42ae4155929bb1357f01a1ba9ddf0eef12ff2e"
PRODUCER = "ed5ab437c598107c0fbbd4c8f5d740eebc7b937605b937b74fa0c3997866b6e6"
SCHEDULE = "c62433653854b0b2d5f666b3ecff6440dbfd3437932383149bfe302c941ba205"
COUNTS = {"desk": 149, "lane": 144, "rolling": 384, "zebra": 192}
# Two adjacent volume samples plus one later in each shot, before inspecting any candidate.
WITNESSES = {"desk": (0, 1, 100), "lane": (0, 2, 94), "rolling": (0, 2, 278), "zebra": (0, 2, 130)}


def need(ok, msg):
    if not ok:
        raise ValueError(msg)


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as fp:
        for part in iter(lambda: fp.read(1 << 20), b""):
            h.update(part)
    return h.hexdigest()


def due(sid):
    if sid == "desk":
        return list(range(149))
    if sid == "rolling":
        return list(range(0, 355, 2))
    n = COUNTS[sid]
    return [*range(0, n, 2), n - 1]


def cpu_due(sid):
    # As the square fades out the last direct-scattering image rounds to
    # zero in half precision. Ask native Cycles for it on the beauty GPU.
    return [k for k in due(sid) if (sid, k) != ("rolling", 354)]


def consumer_hash(sid, value):
    # The first two shots were submitted with the original, all-CPU layer
    # adapter at commit d0b7796. Their CPU schedules and optics are unchanged.
    return value == sha(__file__) or (
        sid in ("lane", "desk") and
        value == "8c3264dbee4181b256e0a5c6e1ab25a5f1ea96570e1bdaf87e92a8acdf081da7")


def verify_recipe(sid, meta, config, body):
    need(sid in COUNTS and meta["shot"] == sid and meta["frames"] == COUNTS[sid], "shot")
    need(body == meta and meta["mist"] == 10 and not meta["no_mist"], "shot inputs")
    dev = config["device"]
    need((config["air"], config["edition"], config["script"], config["cadence"], config["program"]) ==
         (AIR, EDITION, PRODUCER, SCHEDULE, meta["pass_script"]), "producer")
    need(dev["device"] == "CPU" and dev["version"] == [5, 0, 1] and dev["engine"] == "CYCLES"
         and not dev["diet"] and dev["resolution"] == [1920, 1080, 100]
         and dev["quality"] == meta["quality"] and dev["minimum"] == meta["minimum"], "scene")
    need(config["layer"] == dict(sample_count=10, seed="frame", percent=50, depth_m=100)
         and config["planned"] == due(sid), "volume parameters")


def verify_receipt(sid, meta, recipe, item, k):
    need(k in due(sid) and (item["shot"], item["recipe"], item["k"], item["frame"], item["seed"]) ==
         (sid, recipe, k, k, k), "frame")
    need(abs(item["time"] - (meta["start"] + k * meta["speed"] / 24)) < 1e-7, "recording time")
    need(item["rooms"] == {"lane": ["lane"], "desk": ["lobby", "square"]}.get(sid, ["square"]), "rooms")
    need(item["bytes"] > 0 and item["mist"] > 0 and item["seconds"] >= item["mist"]
         and 0 <= item["z_range"][0] <= item["z_range"][1] <= 101 and item["light"][2] > 0, "layer content")


def pose(camera):
    return [list(row) for row in camera.matrix_world], [
        camera.data.lens, camera.data.dof.focus_distance, camera.data.dof.aperture_fstop]


def verify_camera(item, model, optics):
    def max_error(a, b):
        need(len(a) == len(b) and all(math.isfinite(x) and math.isfinite(y) for x, y in zip(a, b)), "values")
        return max(abs(x - y) for x, y in zip(a, b))
    # Float32 transforms. The 2 µm allowance also applies to the rotation matrix in dimensionless units.
    need(len(model) == len(item["camera"]) == 4 and len(optics) == 3, "camera")
    e = max(max_error(x, y) for x, y in zip(item["camera"], model))
    f = max_error(item["optical"], optics)
    need(e <= 2e-6 and f <= 1e-5, "camera alignment")
    return e, f


def publish(dst, data):
    tmp = dst.with_suffix(".writing")
    tmp.write_text(json.dumps(data, sort_keys=True, allow_nan=False))
    os.replace(tmp, dst)


def hook(base, sid, program, air, make_witnesses):
    raw = base / "out/raw"
    cache = raw / "atmosphere" / sid
    view = raw / "cinema" / sid
    log = raw / "layer-audit" / sid
    log.mkdir(exist_ok=True, parents=True)
    spec = read(raw / "preflight" / sid / "meta.json")
    config = read(cache / "layers.json")
    recipe = sha(cache / "layers.json")
    verify_recipe(sid, spec, config, read(cache / "meta.json"))
    need(sha(program) == spec["pass_script"] and sha(air.__file__) == AIR, "pass")
    expected = {"layers.json", "meta.json"} | {
        f"f{k:04d}" + suffix for k in cpu_due(sid) for suffix in (".air", "_mist.exr")}
    need({f.name for f in cache.iterdir()} == expected and
         all(f.is_file() and not f.is_symlink() for f in cache.iterdir()), "cache inventory")
    # Reject stale inputs before opening a large scene.
    for k in cpu_due(sid):
        item = read(cache / f"f{k:04d}.air")
        verify_receipt(sid, spec, recipe, item, k)
        path = cache / f"f{k:04d}_mist.exr"
        need(path.stat().st_size == item["bytes"] and sha(path) == item["sha256"], "cache checksum")
    render = air.mist
    consumer = sha(__file__)

    def consume(scene, camera, path, samples=16, seed=0, percent=50):
        k = seed
        frame = f"f{k:04d}"
        dst = Path(path)
        src = cache / (frame + "_mist.exr")
        need(scene.camera == camera and (scene.frame_current, scene.cycles.seed) == (k, k)
             and scene.cycles.device == "GPU" and scene.render.engine == "CYCLES", "beauty pass")
        need(dst.resolve() == view / src.name and not dst.exists() and not dst.is_symlink(), "destination")
        need(read(view / "meta.json") == spec and (view / (frame + ".exr")).is_file(), "base frame")
        need(samples == 10 and percent == 50 and air.DEPTH == 100, "volume settings")
        rooms = air.rooms(camera)
        need(k in due(sid) and air.due(k, spec["frames"], camera), "volume timing")
        if (sid, k) == ("rolling", 354):
            need(list(rooms) == ["square"], "native room")
            reported = render(scene, camera, str(dst), samples=samples, seed=k, percent=percent)
            need(reported == rooms and dst.is_file() and not dst.is_symlink() and
                 dst.stat().st_size > 0, "native volume")
            print("VOLUME_NATIVE", sid, k, sha(dst), flush=True)
            return rooms
        item = read(cache / (frame + ".air"))
        verify_receipt(sid, spec, recipe, item, k)
        need(list(rooms) == item["rooms"], "volume timing")
        e, f = verify_camera(item, *pose(camera))
        record = dict(shot=sid, k=k, recipe=recipe, producer=PRODUCER, consumer=consumer,
                      seed=k, seconds_cpu=item["seconds"], pose_error=e, optical_error=f,
                      pass_script=spec["pass_script"], cpu_sha256=item["sha256"], rooms=item["rooms"])
        if make_witnesses and k in WITNESSES[sid]:
            witness = log / src.name
            start = time.monotonic()
            reported = render(scene, camera, str(witness), samples=samples, seed=k, percent=percent)
            need(reported == rooms and witness.stat().st_size > 0, "witness")
            record.update(seconds_gpu=time.monotonic() - start, gpu_sha256=sha(witness))
        need(sha(src) == item["sha256"], "layer checksum")
        os.link(src, dst)
        publish(log / (frame + ".json"), record)
        print("VOLUME", sid, k, e, f, record.get("gpu_sha256", "-"), flush=True)
        return rooms
    return consume


def main():
    # The script at argv[1] has already been selected and signed by produce.py.
    program = Path(sys.argv[1]).absolute()
    sid = sys.argv[2]
    base = Path(sys.argv[sys.argv.index("--root") + 1]).resolve()
    home = base / "mk3/demo"
    need(os.environ.get("FILM_DEVICE") == "GPU" and sid in COUNTS and "--no-mist" not in sys.argv, "scope")
    sys.path[:0] = [str(home / "film"), str(home / "world")]
    import air
    need((home / "world/air.py").samefile(air.__file__), "import path")
    canonical = (base / "out").resolve().parent
    air.mist = hook(canonical, sid, program, air, True)
    sys.argv = sys.argv[1:]
    runpy.run_path(str(program), run_name="__main__")


if __name__ == "__main__":
    main()
