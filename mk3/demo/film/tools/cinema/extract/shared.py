"""Small helpers shared by the standalone export and verification commands."""

import gzip
import hashlib
import json
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent
REFERENCE = json.loads((HERE / "reference.json").read_bytes())


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def compress(folder):
    for name in ("manifest.json", "robot.bin"):
        with (
            (folder / name).open("rb") as src,
            (folder / (name + ".gz")).open("xb") as dest,
            gzip.GzipFile(filename="", mode="wb", fileobj=dest, compresslevel=6, mtime=0) as z,
        ):
            shutil.copyfileobj(src, z, length=1 << 20)


def check_compressed(folder, name):
    h = hashlib.sha256()
    size = 0
    limit = (folder / name).stat().st_size
    with gzip.open(folder / (name + ".gz"), "rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
            size += len(chunk)
            require(size <= limit, f"oversized gzip output for {name}")
    require(size == limit and h.hexdigest() == sha(folder / name), f"gzip differs from {name}")
