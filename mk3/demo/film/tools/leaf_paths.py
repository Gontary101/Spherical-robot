"""Read the loose leaves actually present in a packed shot of the campus.

With Blender's Python, run tools/leaf_paths.py campus.blend fall.npz
and pass that file to leaves.py. No scene save or rendering is involved.
"""
from pathlib import Path
import hashlib
import json
import re
import sys

import numpy as np


def pack(objects):
    """Match wind._track's exact positions, including each final rest.

    The forest constructor removes paths that hit permanent scenery, so
    the suffixes in the live collection need not be consecutive.
    """
    rows = []
    for o in objects:
        if not re.fullmatch(r"fly_\d+", o.name):
            raise ValueError(f"unknown leaf {o.name}")
        p = np.frombuffer(bytes(o["fly_p"]), np.float32).reshape(-1, 3)
        q = np.frombuffer(bytes(o["fly_q"]), np.int16).reshape(-1, 4)
        start, hz = map(float, o["fly"])
        width = float(o.scale[0])
        if (len(p) < 2 or len(p) != len(q) or not np.isfinite(p).all()
                or not np.isfinite([start, hz, width]).all() or hz <= 0 or width <= 0
                or not np.allclose(o.scale, width) or not np.all(q.any(axis=1))):
            raise ValueError(f"invalid leaf {o.name}")
        rows.append((o.name, start, hz, width, str(o["key"]), p))
    if not rows or len(set(r[0] for r in rows)) != len(rows):
        raise ValueError("empty or duplicated paths")
    if len(set((r[2], r[4]) for r in rows)) != 1 or not rows[0][4]:
        raise ValueError("inconsistent path source or sample rates")
    rows.sort(key=lambda t: t[0])
    count = max(len(r[-1]) for r in rows) + 1
    xyz = np.empty((count, len(rows), 3), np.float32)
    for i, (*_, p) in enumerate(rows):
        xyz[:len(p), i] = p
        xyz[len(p):, i] = p[-1]
    return dict(P=xyz, names=np.array([r[0] for r in rows]), t0=np.array([r[1] for r in rows]),
                hz=rows[0][2], c=np.array([r[3] for r in rows]), key=rows[0][4])


def extract(source, output):
    import bpy
    with source.open("rb") as fp:
        digest = hashlib.file_digest(fp, "sha1").hexdigest()
    pin = Path(__file__).resolve().parents[1] / "scenes.json"
    if digest not in json.loads(pin.read_text())["campus"]["sha1"]:
        raise ValueError("source is outside the pinned campus builds")
    # Read just these object records from the immutable, packed scene.
    with bpy.data.libraries.load(str(source.resolve()), link=False) as (available, loaded):
        loaded.objects = [n for n in available.objects if re.fullmatch(r"fly_\d+", n)]
        expected = sorted(loaded.objects)
    rows = pack(loaded.objects)
    if list(rows["names"]) != expected:
        raise ValueError("object renaming during import")
    np.savez_compressed(output, scene=digest, **rows)
    print(digest, rows["key"], rows["P"].shape, rows["hz"])


if __name__ == "__main__":
    extract(*map(Path, sys.argv[1:]))
