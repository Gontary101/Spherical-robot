"""Lossless transport for completed Cycles frames. Never starts Blender.

An archive owns a contiguous range in one shot. Extra neighbours at a
boundary are context only for air.between(), never output frames.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import re
import struct
import tarfile
import tempfile


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def identity(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def contract(path):
    release = read(path)
    need(release["gate"] == "clear" and release["format"] == 1, "unapproved edit")
    check = release.pop("sha256")
    need(identity(release) == check, "changed edit")
    need((release["width"], release["height"]) == (1920, 1080), "wrong final resolution")
    need(type(release["block"]) is int and 1 <= release["block"] <= 24, "bad transfer size")
    shots = release["shots"]
    need(shots and len({s["id"] for s in shots}) == len(shots), "empty or duplicate shots")
    at = 0
    for s in shots:
        need(re.fullmatch(r"[a-zA-Z0-9_]+", s["id"]), "bad shot name")
        need(s["n"] > 0 and s["start"] == at, "non-contiguous edit")
        need(len(s["rooms"]) == s["n"], "missing mist schedule")
        need(all(type(k) is int and 0 <= k < s["n"] and s["rooms"][k] for k in s["mist"]), "invalid mist schedule")
        at += s["n"]
    need(at == release["frames"] and release["fps"] == 24, "wrong duration or rate")
    return dict(release, sha256=check)


def batches(release):
    size = release["block"]
    need(1 <= size <= 24, "block must be between 1 and 24")
    for s in release["shots"]:
        for a in range(0, s["n"], size):
            yield s, a, min(a + size, s["n"])


def label(s, a, b):
    return f"{s['start'] + a:06d}_{s['id']}_{a:04d}-{b:04d}"


def members(s, a, b):
    need(0 <= a < b <= s["n"], "bad frame interval")
    needed = set(range(a, b))
    for k in range(a, b):
        if s["rooms"][k] and k not in s["mist"]:
            for i in (k - 1, k + 1):
                need(0 <= i < s["n"] and (not s["rooms"][i] or i in s["mist"]), "mist context unavailable")
                needed.add(i)
    for i in sorted(needed):
        for suffix in (".json", ".exr", "_mist.exr") if i in s["mist"] else (".json", ".exr"):
            yield f"f{i:04d}{suffix}"


def expected_profile(backend):
    """Match the native Blender single-precision setting exactly."""
    return dict(quality="final", engine="CYCLES", device="GPU", backend=backend, diet=False,
                version=[5, 0, 1], resolution=[1920, 1080, 100],
                spp=192, adaptive=True, noise=struct.unpack("f", struct.pack("f", .03))[0],
                minimum=32, sequence="AUTOMATIC", lights="MULTIPLE_IMPORTANCE_SAMPLING", tree=True,
                denoising=True, denoiser="OPENIMAGEDENOISE", prefilter="ACCURATE",
                quality_denoise="HIGH", passes="RGB_ALBEDO_NORMAL", gpu_denoise=True)


def verify_files(root, s, a, b):
    cards = set()
    for name in members(s, a, b):
        path = root / name
        need(path.is_file() and not path.is_symlink() and path.stat().st_size, f"missing {name}")
        if path.suffix != ".json":
            continue
        j = read(path)
        k = int(name[1:-5])
        need(j["made_of"] == s["made_of"], f"changed inputs at {name}")
        need(j["scene"] == s["scene"] and j["world"] == s["world"], f"wrong world at {name}")
        need(j["rooms"] == s["rooms"][k], f"wrong atmosphere at {name}")
        model = j.get("gpu_name")
        need(isinstance(model, str) and model.strip() and model.split()[-1] == j.get("gpu")
             and model.strip().upper() not in ("N/A", "[N/A]", "[NOT SUPPORTED]", "UNKNOWN")
             and type(j.get("card")) is int and j["card"] > 0, f"GPU unconfirmed at {name}")
        need(j.get("shot") == s["id"] and type(j.get("frame")) is type(j.get("seed")) is int
             and j["frame"] == j["seed"] == k, f"misplaced frame at {name}")
        profile = j.get("quality_profile")
        backend = profile.get("backend") if isinstance(profile, dict) else None
        need(backend in ("OPTIX", "CUDA") and profile == expected_profile(backend),
             f"unconfirmed GPU quality profile at {name}")
        cards.add((model, backend))
        mist = root / f"f{k:04d}_mist.exr"
        need((k in s["mist"]) == bool(j["mist_bytes"]) == mist.is_file(), f"wrong mist pass at {name}")
        for image, size in [(path.with_suffix(".exr"), j["bytes"]), (mist, j["mist_bytes"])]:
            if size:
                need(image.stat().st_size == size, f"truncated {image.name}")
            else:
                need(image == mist, f"empty {image.name}")
    need(len(cards) == 1, "different GPU types in one shot")
    return cards.pop()


def pack(root, dest, release, s, a, b):
    """Publish a complete archive atomically, followed by its transfer checksum."""
    need((s, a, b) in batches(release), "unexpected range")
    need(root.parent.name == "final" and root.name == s["id"], "expected raw/final shot folder")
    need(read(root / "inputs.json") == dict(s["made_of"], world=s["scene"]), "worker had different inputs")
    final = dest / (label(s, a, b) + ".tar")
    need(not final.exists(), f"archive exists {final}")
    card, backend = verify_files(root, s, a, b)
    files = {f: digest(root / f) for f in members(s, a, b)}
    info = dict(edit=release["sha256"], id=s["id"], start=a, end=b, gpu=card, backend=backend, files=files)
    payload = json.dumps(info, sort_keys=True).encode()
    dest.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest) as tmp:
        tmp = Path(tmp)
        with tarfile.open(tmp / "batch", "w") as tar:
            entry = tarfile.TarInfo("batch.json")
            entry.size = len(payload)
            tar.addfile(entry, io.BytesIO(payload))
            for name in files:
                tar.add(root / name, arcname=name, recursive=False)
        sha = digest(tmp / "batch")
        (tmp / "checksum").write_text(f"{sha}  {final.name}\n")
        (tmp / "batch").replace(final)
        (tmp / "checksum").replace(final.with_suffix(".sha256"))
    return final, sha


def unpack(archive, dest, release, s, a, b):
    """Read exactly the declared regular files. Never trust extraction paths from a tar."""
    need(archive.name == label(s, a, b) + ".tar", "unexpected archive name")
    expected = archive.with_suffix(".sha256").read_text().split()
    need(expected == [digest(archive), archive.name], f"transfer mismatch {archive.name}")
    wanted = set(members(s, a, b))
    dest.mkdir(parents=True, exist_ok=False)
    with tarfile.open(archive, "r:") as tar:
        seen = set()
        for m in tar:
            need(m.isfile() and m.name in wanted | {"batch.json"} and m.name not in seen, "unexpected archive member")
            need(0 < m.size <= (65536 if m.name.endswith(".json") else 64 * 1024**2), f"unexpected size {m.name}")
            seen.add(m.name)
            with tar.extractfile(m) as stream:
                data = stream.read()
            need(len(data) == m.size, "incomplete archive")
            (dest / m.name).write_bytes(data)
    need(seen == wanted | {"batch.json"}, "missing archive member")
    info = read(dest / "batch.json")
    hashes = {f: digest(dest / f) for f in wanted}
    gpu, backend = verify_files(dest, s, a, b)
    need(info == dict(edit=release["sha256"], id=s["id"], start=a, end=b, gpu=gpu, backend=backend, files=hashes), "wrong edit or payload")
    return info


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("edit", type=Path)
    p.add_argument("command", choices=["list", "pack", "check"])
    p.add_argument("--shot")
    p.add_argument("--first", type=int)
    p.add_argument("--raw", type=Path, help="raw/final directory")
    p.add_argument("--folder", type=Path, help="transfer directory")
    args = p.parse_args()
    edit = contract(args.edit)
    count = 0
    for shot, start, end in batches(edit):
        if args.shot and args.shot != shot["id"] or args.first is not None and args.first != start:
            continue
        count += 1
        stem = label(shot, start, end)
        if args.command == "pack":
            print(*pack(args.raw / shot["id"], args.folder, edit, shot, start, end), flush=True)
        elif args.command == "check":
            with tempfile.TemporaryDirectory() as folder:
                unpack(args.folder / (stem + ".tar"), Path(folder) / "checked", edit, shot, start, end)
            print(stem, "checked")
        else:
            print(stem, "frames needed", *[n[1:5] for n in members(shot, start, end) if n.endswith(".json")])
    need(count > 0, "no matching block")
