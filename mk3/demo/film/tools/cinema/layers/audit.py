"""Audit the receipt chain, then compare CPU and GPU volume layers on the very same beauty EXR."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import tempfile

import numpy as np

import combine as m
import metrics

HERE = Path(__file__).resolve().parent
CINEMA = HERE.parent
sys.path.insert(0, str(CINEMA))
import produce as p

LIMIT_HASH = "73f6f010df0d1a2f08a83ed07f3e889a24062ac8a9af0027b16eaf66526ce75f"


def digest(x):
    return hashlib.sha256(x.tobytes()).hexdigest()


def compare(rgb, split, alternate, config, post, air, fade):
    """Apply the registered scene response, before typography. No change of seed, exposure or camera."""
    outputs = []
    signals = []
    for path in (split, alternate):
        light, z = air.read(str(path))
        m.need(light.shape == (540, 960, 3) and z.shape == (540, 960) and
               np.isfinite(light).all() and np.isfinite(z).all(), "volume shape or data")
        signals.append((light, z))
        hdr = np.asarray(air.apply(rgb, str(path), config["gain"], attenuation=fade), np.float32)
        pic = post.grade(hdr, config["n"], (1920, 1080), config["stops"], scene="campus")
        m.need(np.isfinite(pic).all(), "post")
        outputs.append(np.uint8(np.clip(pic, 0, 1) * 255 + .5))
    delta = {}
    for i, channel in enumerate(("light", "depth_m")):
        diff = np.abs(signals[0][i] - signals[1][i])
        delta[channel] = dict(mean=float(diff.mean(dtype=np.float64)), p99=float(np.percentile(diff, 99)),
                              maximum=float(diff.max()))
    return outputs, delta


def review(data, frames, base, audit, sid, expected):
    m.need(data["count"] == len(data["items"]) == len(m.cpu_due(sid)), "incomplete CPU manifest")
    m.verify_recipe(sid, expected, data["layers"], data["meta"])
    m.need([item["k"] for item in data["items"]] == m.cpu_due(sid), "cadence")
    m.need(set(frames) == set(m.WITNESSES[sid]), "missing witness")
    consumer = m.read(audit / "f0000.json")["consumer"]
    m.need(m.consumer_hash(sid, consumer), "consumer identity")
    largest = [0., 0.]
    for i, item in enumerate(data["items"]):
        k = m.cpu_due(sid)[i]
        m.verify_receipt(sid, expected, data["recipe"], item, k)
        record = m.read(audit / f"f{k:04d}.json")
        note = m.read(base / f"f{k:04d}.json")
        m.need(record["producer"] == m.PRODUCER and record["consumer"] == consumer
               and record["pass_script"] == expected["pass_script"] and record["recipe"] == data["recipe"],
               "phase signature")
        m.need(record["k"] == record["seed"] == note["k"] == note["seed"] == k and
               record["shot"] == note["shot"] == sid and record["rooms"] == note["rooms"] == item["rooms"],
               "phase alignment")
        m.need(record["cpu_sha256"] == item["sha256"] == note["sha256"]["_mist.exr"] ==
               m.sha(base / f"f{k:04d}_mist.exr"), "phase checksum")
        m.need(record["seconds_cpu"] == item["seconds"] and
               0 <= record["pose_error"] <= 2e-6 and 0 <= record["optical_error"] <= 1e-5, "phase geometry")
        largest[0] = max(largest[0], record["pose_error"])
        largest[1] = max(largest[1], record["optical_error"])
        if k in frames:
            m.need(record["gpu_sha256"] == m.sha(audit / f"f{k:04d}_mist.exr")
                   and record["seconds_gpu"] > 0, "witness checksum")
    return largest


def run(root, sid, audit, manifest):
    import edit
    m.need(m.sha(CINEMA / "edition.json") == m.EDITION and m.sha(HERE / "limits.json") == LIMIT_HASH,
           "changed edition or acceptance limits")
    metrics.test_formula()
    spec, paths = p.contract()
    base = root / "out/raw/cinema" / sid
    expected = m.read(base / "meta.json")
    data = m.read(manifest)
    frames = m.WITNESSES[sid]
    largest = review(data, frames, base, audit, sid, expected)
    with tempfile.TemporaryDirectory() as temp:
        stage = root
        if sid == "lane":
            stage = p.lane_tree(root, Path(temp) / "lane", spec, paths)
        if sid == "desk":
            stage = p.crowd_tree(root, Path(temp) / "crowd", spec, paths)
        post, film = edit.init(stage)
        import air
        m.need(m.sha(air.__file__) == m.AIR, "world air")
        shot = post.FS.shot(film, sid)
        edit.verify_meta(stage, post, film, shot, base, "cinema", expected)
        measurements = {}
        previous = None
        for index, k in enumerate(frames):
            item = edit.receipt(post, film, shot, base, k)
            rgb = post.exr(str(base / f"f{k:04d}.exr"))
            m.need(rgb.shape == (1080, 1920, 3) and np.isfinite(rgb).all(), "beauty")
            fade = air.weight(post.FS.camera(film, shot, k)["R"]) if item["rooms"] == ["square"] else 1.
            settings = dict(n=shot["start"]+k, gain=post.FS.mist(shot),
                            stops=shot.get("exposure", 0) + (0.54 if sid == "lane" else 0))
            outputs, delta = compare(rgb, base / f"f{k:04d}_mist.exr", audit / f"f{k:04d}_mist.exr", settings, post, air, fade)
            scores, previous = metrics.metrics(outputs[1], outputs[0], previous if index == 1 else None)
            measurements[str(k)] = dict(settings=settings, fade=fade, delta=delta,
                                        cpu_rgb_sha256=digest(outputs[0]), gpu_rgb_sha256=digest(outputs[1]),
                                        beauty_sha256=item["sha256"][".exr"], scores=scores)
            del rgb, outputs
    result = all(not v["fail"] for x in measurements.values() for v in x["scores"].values())
    return dict(shot=sid, passed=result, limits=metrics.limits, cadence=m.due(sid), witnesses=measurements,
                pose_error_max=largest[0], optical_error_max=largest[1], recipe=data["recipe"], manifest=m.sha(manifest),
                limits_sha256=LIMIT_HASH, edition=m.EDITION, producer=m.PRODUCER, consumer=m.read(audit / "f0000.json")["consumer"],
                validator=m.sha(__file__), metric_code=m.sha(HERE / "metrics.py"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("shot", choices=m.COUNTS)
    parser.add_argument("audit", type=Path)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("report", type=Path)
    opts = parser.parse_args()
    report = opts.report.absolute()
    m.need(not report.exists(), "existing report")
    result = run(opts.root.absolute(), opts.shot, opts.audit.absolute(), opts.manifest.absolute())
    with report.open("x") as f:
        json.dump(result, f, sort_keys=True, indent=2, allow_nan=False)
        f.write("\n")
    print(opts.shot, len(result["cadence"]), result["passed"])
    if not result["passed"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
