"""Validate a completed GYRA viewer export independently of Blender."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from shared import REFERENCE, check_compressed, require, sha


def load(path):
    return json.loads(path.read_bytes())


def check(base, zipped=False):
    require(__debug__, "run without Python optimizations")
    require(
        sha(base / "manifest.json") == REFERENCE["manifest"],
        "manifest.json differs from the original viewer",
    )
    M = load(base / "manifest.json")
    binary = base / "robot.bin"
    require(sha(binary) == M["sha256"] == REFERENCE["robot"], "robot.bin differs from the original viewer")
    require(M["provenance"] == REFERENCE["provenance"], "different source edition")
    V, E, G, F = [M[k] for k in ("vertexCount", "indexCount", "groupCount", "frameCount")]
    assert (G, F, M["globalStart"], M["partCount"], M["objectCount"]) == (1038, 216, 72, 1261, 1491)
    assert M["offsets"] == {
        "positions": 0,
        "normals": 12 * V,
        "indices": 24 * V,
        "matrices": 24 * V + 4 * E,
    }
    assert binary.stat().st_size == M["byteLength"] == 24 * V + 4 * E + 64 * G * F

    def block(k, dtype, shape):
        return np.memmap(binary, mode="r", dtype=dtype, offset=M["offsets"][k], shape=shape)

    pos = block("positions", "<f4", (V, 3))
    norm = block("normals", "<f4", (V, 3))
    idx = block("indices", "<u4", (E,))
    mat = block("matrices", "<f4", (F, G, 4, 4)).transpose(0, 1, 3, 2)
    assert np.isfinite(pos).all() and np.isfinite(norm).all() and np.isfinite(mat).all()
    assert np.all(mat[:, :, 3, :] == [0, 0, 0, 1])
    orth = abs(mat[:, :, :3, :3].transpose(0, 1, 3, 2) @ mat[:, :, :3, :3] - np.eye(3)).max()
    rot = abs(np.linalg.det(mat[:, :, :3, :3]) - 1).max()
    normal_error = float(abs(np.linalg.norm(norm, axis=1) - 1).max())
    assert orth < 1e-5 and rot < 1e-5
    assert len(M["meshes"]) == M["meshCount"]
    i = j = 0
    for mesh in M["meshes"]:
        assert mesh["first"] == i and mesh["vertexFirst"] == j
        t = idx[i : i + mesh["count"]]
        assert len(t) % 3 == 0 and t.min() == j and t.max() == j + mesh["vertexCount"] - 1
        v = pos[j : j + mesh["vertexCount"]]
        assert np.array_equal(np.r_[v.min(0), v.max(0)], mesh["bounds"])
        i += len(t)
        j += len(v)
    assert (i, j) == (E, V)
    assert {o["part"] for o in M["objects"]} == set(M["parts"])
    assert len({o["name"] for o in M["objects"]}) == 1491
    assert {o["group"] for o in M["objects"]} == set(range(1038))
    assert len(M["joints"]) == 454 and len(M["links"]) == 780
    for name, item in M["parts"].items():
        assert item["objects"] == [i for i, o in enumerate(M["objects"]) if o["part"] == name]
    assert len([o for o in M["objects"] if "frames" in o]) == 35
    assert sorted(o["name"] for o in M["objects"] if "frames" in o) == sorted(M["deformableCables"])
    meshes = set()
    counts = np.zeros(F, dtype=int)
    for o in M["objects"]:
        assert all(0 <= v <= 1 for v in o["color"])
        if "frames" in o:
            assert len(o["frames"]) == 216 and o["frames"][-1] == [o["mesh"], -1]
            for k, row in enumerate(o["frames"]):
                assert len(row) == 2 and max(row) >= 0 and min(row) >= -1
                for m in row:
                    if m < 0:
                        continue
                    meshes.add(m)
                    counts[k] += M["meshes"][m]["count"] // 3
        else:
            meshes.add(o["mesh"])
            counts += M["meshes"][o["mesh"]]["count"] // 3
    assert meshes == set(range(len(M["meshes"])))
    assert counts[-1] == 2864518 and np.array_equal(counts, M["frameTriangles"])
    assert len(M["frameBounds"]) == F
    assert np.all(np.asarray(M["frameBounds"])[:, :3] <= np.asarray(M["frameBounds"])[:, 3:])
    reports = load(base / "export-check.json")
    assert reports["samples"] == F * 1491 and reports["sha256"] == M["sha256"]

    assert normal_error < 1e-5
    assert reports["witnesses"] == REFERENCE["witnesses"]
    groups = [o["group"] for o in M["objects"]]
    reverse = REFERENCE["reversedFrames"]
    require(set(reverse) == {str(i) for i in range(55, 65)}, "incomplete reverse playback controls")
    require(not set(reverse).intersection(REFERENCE["witnesses"]), "overlapping controls")
    for frame, digest in (REFERENCE["witnesses"] | reverse).items():
        # The Blender import receipt covers all 1,491 matrices in studio coordinates.
        p = mat[int(frame), groups].astype(float)
        p[:, :3, 3] += M["studioOrigin"]
        assert np.array_equal(p, p.astype(np.float32))
        require(
            hashlib.sha256(p.astype("<f4").tobytes()).hexdigest() == digest,
            f"different studio transforms at frame {frame}",
        )
    if zipped:
        for name in ("manifest.json", "robot.bin"):
            check_compressed(base, name)
    return {
        "manifest": sha(base / "manifest.json"),
        "robot": M["sha256"],
        "byteLength": binary.stat().st_size,
        "vertices": V,
        "indexCount": E,
        "frameCount": F,
        "groupCount": G,
        "objects": len(M["objects"]),
        "parts": len(M["parts"]),
        "cableCount": len(M["deformableCables"]),
        "meshCount": M["meshCount"],
        "maxOrthError": float(orth),
        "maxDetError": float(rot),
        "maxNormalError": normal_error,
        "firstBounds": M["frameBounds"][0],
        "lastBounds": M["frameBounds"][-1],
        "originalWitnesses": True,
        "reversePlaybackFrames": len(reverse),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--gzip", action="store_true", help="check both gzip streams as well")
    args = parser.parse_args()
    print(json.dumps(check(args.folder, args.gzip), indent=2))
