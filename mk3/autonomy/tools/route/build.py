"""Build the offline D41 reader. Requires Python >=3.11 and pinned local data only."""

import argparse
import base64
import gzip
import hashlib
import json
import lzma
import math
import re
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ZIP = "87cb008e1e30c919a4dc7c9034247a16bb62c579d2ad5ec5e3c7164870f4a4c0"
XZ = "f439c2bfe01492fb6e256438987eaa1dc8965fc89ffdfd34db6dd48e8acce0c5"
TRACE = "1d77fab837bb4b36006696b22cff7af7468ad7076a1e5fb68f3fc84844708375"


def require(ok, why):
    if not ok:
        raise ValueError(why)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def encode(data):
    return json.dumps(
        data, ensure_ascii=False, separators=(",", ":"), allow_nan=False
    ).encode()


def compress(data):
    return gzip.compress(data, compresslevel=6, mtime=0)


def yaw(q):
    w, a, b, c = q
    return math.atan2(2 * (a * b + w * c), w * w + a * a - b * b - c * c)


def centre(pose):
    # The body origin is *not* the sphere centre. Rotate the 110.02 mm
    # local +Z displacement using the normalized orientation of each sample.
    x, y, z, w, a, b, c = pose
    delta = (2 * (a * c + w * b), 2 * (b * c - w * a), w * w + c * c - a * a - b * b)
    scale = 0.11002 / (w * w + a * a + b * b + c * c)
    return [v + scale * d for v, d in zip((x, y, z), delta)]


def compare(trace, d, paths, observer):
    """Read only needed fields of the exact digest-pinned compact numeric JSON."""
    require(digest(trace) == TRACE == d["sha256"], "decompressed D41 trace")
    start = trace.index(b'"bodies":{')

    def at(key):
        token = b'"' + key.encode() + b'":'
        return trace.index(token, start) + len(token)

    def array(key, nest=False):
        pos = at(key)
        end = trace.index(b'],"' if nest else b"]", pos)
        return json.loads(trace[pos : end + 1])

    base = array("base")
    times = array("t")
    v, w, pitch = (array(k) for k in ("v", "w", "pitch"))
    count = len(times)
    require(
        count == 82224 == len(base) // 7 == len(v) == len(w) == len(pitch),
        "full sample counts",
    )
    ids = [*range(0, count, 6), count - 1]
    require(
        len(ids) == len(d["frames"]) == len(d["actorXY"]) == 13705,
        "compact sample counts",
    )
    # Decode one row at a time rather than holding all 904,464 actor tuples.
    actor_data = trace[at("people") : at("path")].decode()
    reader = json.JSONDecoder()
    pos = 1
    j = 0
    for i, t in enumerate(times):
        row, stop = reader.raw_decode(actor_data, pos)
        pos = stop + 1
        if ids[j] != i:
            continue
        x, y, z, *q = base[i * 7 : i * 7 + 7]
        pose = [t, x, y, z, round(yaw(q), 6), v[i], w[i], pitch[i]]
        require(pose == d["frames"][j], f"base at {i}")
        require(
            [a[:2] if a[2] > -5 else None for a in row] == d["actorXY"][j],
            f"actors at {i}",
        )
        j += 1
    del actor_data, base
    require(d["pathStride"] == 2, "proposal stride")
    source = array("path", True)[::2]
    require(paths == [[times[i], pts] for i, pts in source], "plan samples")
    del source
    ball = array("ball0")
    door = array("door_leaf")
    require(len(ball) == len(door) == 7 * count, "ball and door")
    geom = next(g for g in d["physicalGeoms"] if g.get("body") == "ball0")
    require(
        math.dist(centre(geom["body_pos"] + geom["body_quat"]), geom["pos"]) < 1e-8,
        "sphere transform",
    )
    extras = [
        [*centre(ball[i : i + 7]), *door[i : i + 2], yaw(door[i + 3 : i + 7])]
        for i in (7 * j for j in ids)
    ]
    # At t=478.100 the D41 object is still at rest, before scenario repositioning.
    # Start the flight at the first state after launch. Do not tween the jump.
    marker = b'"fine":{"ball0":['
    pos = trace.index(marker) + len(marker)
    dense = re.compile(rb"\[[^][]+\]").finditer(trace, pos, pos + 500000)
    initial = json.loads(next(dense).group())
    require(
        initial[0] == 478.1
        and [round(x, 4) for x in initial[1:4]]
        == ball[7 * 4781 * 6 : 7 * 4781 * 6 + 3],
        "pre-launch pose",
    )
    flight = []
    matches = 0
    for step in observer["steps"]:
        t = round(step["t"], 8)
        if t > 480.322:
            break
        flight.append([t, *centre(step["q"])])
        if round(t * 4000) % 8 == 0:
            pose = json.loads(next(dense).group())
            require(
                pose[0] == t
                and all(abs(x - y) < 0.00000501 for x, y in zip(pose[1:8], step["q"])),
                f"ball at {t}",
            )
            matches += 1
    require(matches == 1111 and len(flight) == 1265, "ball samples")
    for hit in d["rebounds"]:
        # First accepted force follows the onset boundary by one solver step.
        pos = next(row for row in flight if row[0] > hit["interval_s"][0])
        require(math.dist(pos[1:], hit["centre_m"]) < 1e-10, "first force centre")
    return {"moving": extras, "flight": flight}


def load(compact, proofs):
    xz, archive = [proofs / ("GYRA-Tournee." + ext) for ext in ("json.xz", "zip")]
    for file, expected in ((archive, ZIP), (xz, XZ)):
        require(digest(file.read_bytes()) == expected, str(file))
    with zipfile.ZipFile(archive) as z:

        def read(name):
            return json.loads(z.read(name + ".json"))

        sums = {
            k: v
            for v, k in (
                s.split() for s in z.read("compact.sha256").decode().splitlines()
            )
        }
        require(
            set(sums) == {"d41.json", "prior.json.gz", "paths.json.gz"},
            "compact manifest",
        )
        blobs = {k: (compact / k).read_bytes() for k in sums}
        require({k: digest(v) for k, v in blobs.items()} == sums, "compact checksums")
        d = json.loads(blobs["d41.json"])
        p = json.loads(gzip.decompress(blobs["prior.json.gz"]))
        paths = json.loads(gzip.decompress(blobs["paths.json.gz"]))
        s = read("D41/panel/daily_round-0/metrics")["score"]
        audit = read("proof41/rebound-audit")
        observer = read("D41b/panel/daily_round-0/rebound")
        require(
            d["refined"] == audit["accepted_contacts"]
            and d["rebounds"] == audit["motion"]["episodes"],
            "contacts",
        )
        require(
            d["contacts"] == s["touches"]
            and d["score"] == s["score"]
            and d["falls"] == s["falls"],
            "score",
        )
        require(
            [x["other"] for x in d["rebounds"]]
            == [["capL"], ["rail30"], ["ramp"], ["capL"]],
            "sequence",
        )
        require(
            d["duration_s"] == s["seconds"] == 1370.4
            and d["route_m"] == s["driven"] == 480.6,
            "mission",
        )
        require(
            len(d["steps"]) == len(s["steps"]) == 20 and len(d["events"]) == 7,
            "milestones",
        )
        for step, src in zip(
            d["steps"] + d["events"],
            s["steps"] + [e for e in s["events"] if e["t"] > 0],
            strict=True,
        ):
            require(all(step[k] == v for k, v in src.items()), "scenario record")
            if "target" in step:
                fr = d["frames"][round(10 * step["t"])]
                require(
                    step["ok"]
                    and abs(math.dist(fr[1:3], step["target"][:2]) - step["off"])
                    < 0.012,
                    "step position",
                )
        require(
            p["origin"] == [-20, -48]
            and (p["cell"], p["nx"], p["ny"]) == (0.1, 820, 960),
            "extent",
        )
        for field in ("height_mm", "step_mm", "occ", "closed", "stairs", "ramp"):
            require(sum(n for n, _ in p[field]) == p["nx"] * p["ny"], field)
    with lzma.open(xz) as src:
        extra = compare(src.read(), d, paths, observer)
    meta = {
        "proofs": {
            archive.name: ZIP,
            xz.name: XZ,
            "Trace D41 décompressée": TRACE,
            **sums,
        },
        "counts": {
            "poses": len(d["frames"]),
            "actorSlots": len(d["actorXY"]) * len(d["actors"]),
            "plans": len(paths),
            "cells": p["nx"] * p["ny"],
            "flight": len(extra["flight"]),
        },
    }
    data = [
        compress(blobs["d41.json"]),
        blobs["prior.json.gz"],
        blobs["paths.json.gz"],
        compress(encode(extra)),
    ]
    meta["blocks"] = [digest(block) for block in data]
    return meta, data


def write(meta, data, dest):
    text = (HERE / "index.html").read_text("utf8")
    for key, value in {
        "STYLE": (HERE / "style.css").read_text("utf8"),
        "META": encode(meta).decode(),
        "BLOCKS": encode([base64.b64encode(block).decode() for block in data]).decode(),
        "SCRIPT": (HERE / "reader.js").read_text("utf8"),
    }.items():
        require(text.count("@@" + key + "@@") == 1, key)
        text = text.replace("@@" + key + "@@", value)
    dest.write_bytes(text.encode())
    print("file", dest, dest.stat().st_size, digest(text.encode()))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument(
        "compact",
        type=Path,
        help="directory containing d41.json, paths.json.gz and prior.json.gz",
    )
    cli.add_argument(
        "proofs",
        type=Path,
        help="directory containing GYRA-Tournee.zip and GYRA-Tournee.json.xz",
    )
    cli.add_argument(
        "output", type=Path, nargs="?", help="write HTML here, omit to verify only"
    )
    args = cli.parse_args()
    meta, blocks = load(args.compact, args.proofs)
    print(json.dumps(meta, ensure_ascii=False, indent=2))
    if args.output:
        write(meta, blocks, args.output)
