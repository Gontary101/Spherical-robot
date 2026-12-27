"""Reproduce the offline Mk3 assembly viewer from a produce.py stage."""

import argparse
import hashlib
import json
import os
import sys
import tempfile
import time
from pathlib import Path

# Set these before importing NumPy or Blender. The sampler does not render.
if __name__ == "__main__":
    for var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[var] = "1"

import numpy as np

from check import check
from shared import HERE, REFERENCE, compress, require, sha

sys.path.insert(0, str(HERE.parent))
import produce


def load(path):
    return json.loads(path.read_bytes())


def verify_stage(stage):
    spec, paths = produce.contract()
    # No world is opened. Do check all the staged code, assets, takes and CAD.
    produce.check_inputs(stage, paths, {}, spec)
    original = REFERENCE["provenance"]
    model = {Path(k).name: v for k, v in paths.items() if k.startswith("robot/")}
    extra = {"diagnostic.json", "trajectory-change.json", "choreography.json"}
    require(
        set(original["files"]) - set(model) == extra
        and all(original["files"].get(n) == v for n, v in model.items()),
        "different assembly inputs",
    )
    # Three preparation records accompanied the source export but are not
    # consumed by Blender. Preserve those historical fingerprints separately.
    for name in extra:
        path = stage / "robot" / name
        if path.exists():
            require(sha(path) == original["files"][name], f"unexpected {name}")
    raw = load(stage / "mk3/demo/film/film.json")
    guide = HERE.parent / "plan.json"
    chosen = load(guide)
    require(
        sha(guide) == original["film"]
        and chosen["robot"] == raw["robot"]
        and chosen["fps"] == raw["fps"] == 24,
        "different assembly edit",
    )
    return spec, paths


def sample(stage, out):
    home = stage / "mk3/demo/film"
    root = stage / "robot"
    for name in ("FILM", "LIGHT", "SCENE", "REC", "ROBOT_OF"):
        os.environ.pop(name, None)
    os.environ.update(ROBOT=str(root), SEQ=str(root / "sequence.json"), FILM_OUT=str(out))
    sys.path.insert(0, str(home))
    import robot_shots as rs

    fs = rs.FS
    rm = rs.RM
    bpy = rs.bpy
    require(bpy.app.version_string == REFERENCE["provenance"]["blender"], "bpy 5.0.1 required")
    require(Path(fs.HERE) == home, "wrong film module")
    f = rs.ready(fs.film())
    s = fs.shot(f, "r_assembly")
    require(not rs.proof(s), "assembly proof rejected")
    require(s["n"] == 216 and s["start"] == 72 and s["rec"] == "unfold", "wrong shot")
    original = REFERENCE["provenance"]
    inventory = load(root / "parts.json")
    layout = load(root / "robot_layout.json")["pieces"]
    plan = load(root / "robot_build.json")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    a = rs.Actors(f, s, True)
    groups = list(layout)
    names = [name for g in groups for name in layout[g]["parts"]]
    by_name = {n: i for i, g in enumerate(groups) for n in layout[g]["parts"]}
    assert len(names) == len(set(names)) == 1491 and set(names) == set(a.parts) == set(a.meta)
    assert len(groups) == len(set(groups)) == 1038 and set(groups) == set(plan["pieces"])

    def numbers(seq):
        return [float(x) for x in seq]

    def bounds(v):
        return numbers(np.r_[v.min(0), v.max(0)])

    parts = {}
    for n, (node, body, sub, kind, look, box, mass, mid, note) in inventory["parts"].items():
        parts[n] = {
            "node": node,
            "body": body,
            "sub": sub,
            "kind": kind,
            "look": look,
            "bounds": box,
            "massKg": mass,
            "center": mid,
            "note": note,
            "objects": [],
        }
    info = {
        "version": 1,
        "units": [plan["pieces"][n]["in"] for n in groups],
        "unitParents": {n: x["in"] for n, x in plan["units"].items()},
        "groups": groups,
        "groupCount": len(groups),
        "fps": f["fps"],
        "frameCount": s["n"],
        "globalStart": s["start"],
        "shot": s["id"],
        "file": "robot.bin",
        "parts": parts,
        "joints": inventory["joints"],
        "links": inventory["links"],
        "locks": inventory["locks"],
        "objects": [],
        "meshes": [],
        "frameBounds": [],
        "positionsUnit": "m",
        "up": "Z",
        "handedness": "right",
        "studioOrigin": numbers(fs.STUDIO),
        "deformableCables": list(inventory["cables"]),
        "provenance": {
            "blender": bpy.app.version_string,
            "files": original["files"],
            "module": sha(Path(rs.__file__)),
            "film": sha(HERE.parent / "plan.json"),
            "shots": sha(Path(fs.HERE) / "tools/film_robot.json"),
            "unfold": sha(Path(fs.REC) / "unfold.json"),
        },
    }
    store = {k: [] for k in ("positions", "normals", "indices")}
    vertexCount = indexCount = 0
    seen = {}
    nzero = 0
    stats = {
        "samples": 0,
        "frameCount": s["n"],
        "normalsMaxDeviation": 0.0,
        "maxDetError": 0.0,
        "witnesses": {},
        "materialFallback": [],
        "metadataDiff": [],
        "baseTriangles": 0,
    }
    start = time.monotonic()

    def extract(o, name):
        """Read all triangles and split normals. Deduplicate identical cable states."""
        nonlocal vertexCount, indexCount, nzero
        d = o.data
        d.calc_loop_triangles()
        assert len(d.vertices) and len(d.loop_triangles)

        def col(block, k, dim, dt):
            v = np.empty(dim * len(block), dt)
            block.foreach_get(k, v)
            return v.reshape(-1, dim)

        p = col(d.vertices, "co", 3, np.float32)
        tri = col(d.loop_triangles, "vertices", 3, np.int32).reshape(-1)
        loops = col(d.loop_triangles, "loops", 3, np.int32).reshape(-1)
        normals = col(d.corner_normals, "vector", 3, np.float32)
        raw = np.column_stack([p[tri], normals[loops]]).astype("<f4", copy=False)
        assert np.isfinite(raw).all()
        key = (name, hashlib.sha256(raw.tobytes()).digest())
        if key in seen:
            return seen[key]
        # Index identical float32 (position, normal) tuples in first-use order.
        _, idx, inv = np.unique(raw.view("V24").reshape(-1), return_index=True, return_inverse=True)
        order = np.argsort(idx)
        remap = np.empty_like(order)
        remap[order] = np.arange(len(order))
        data = raw[idx[order]]
        inv = remap[inv.reshape(-1)]
        assert data[inv].tobytes() == raw.tobytes()
        vertices = np.ascontiguousarray(data[:, :3])
        norm = np.ascontiguousarray(data[:, 3:])
        L = np.linalg.norm(norm, axis=1)
        nzero += int((L < 1.0e-6).sum())
        if (L > 1.0e-6).any():
            stats["normalsMaxDeviation"] = max(
                stats["normalsMaxDeviation"], float(abs(L[L > 1.0e-6] - 1).max())
            )
        which = len(info["meshes"])
        store["positions"].append(vertices)
        store["normals"].append(norm)
        store["indices"].append((inv + vertexCount).astype("<u4"))
        info["meshes"].append(
            {
                "first": indexCount,
                "count": len(inv),
                "vertexFirst": vertexCount,
                "vertexCount": len(vertices),
                "bounds": bounds(vertices),
            }
        )
        indexCount += len(inv)
        vertexCount += len(vertices)
        seen[key] = which
        return which

    for i, name in enumerate(names):
        o = a.parts[name]
        meta = a.meta[name]
        part = name.split("#")[0]
        row = parts[part]
        row["objects"].append(i)
        look = meta["look"]
        require(look in rm.LOOK, f"unknown material {look}")
        m = rm.LOOK[look]
        assert len(o.material_slots) == 1 and o.active_material.name.startswith("R_" + look)
        obj = {
            "name": name,
            "part": part,
            "group": by_name[name],
            "mesh": extract(o, name),
            "color": numbers(m["c"]),
            "metallic": float(m["m"]),
            "roughness": float(m["r"]),
            "look": look,
            "body": meta["body"],
            "sub": row["sub"],
            "kind": row["kind"],
            "material": o.active_material.name,
            "clear": bool(m.get("clear")),
        }
        if look != row["look"] or row["body"] != meta["body"]:
            stats["metadataDiff"].append([name, look, row["look"], meta["body"], row["body"]])
        if name in inventory["cables"]:
            obj["frames"] = []
            obj["diameter"] = inventory["cables"][name][1]
        info["objects"].append(obj)
        if i % 250 == 0:
            print("object", i, "triangles", indexCount // 3, "vertices", vertexCount, flush=True)
    assert len(parts) == 1261 and all(v["objects"] for v in parts.values())
    assert len(info["meshes"]) == 1491 and indexCount == 2864518 * 3
    stats["baseTriangles"] = indexCount // 3
    stats["baseVertices"] = vertexCount
    print("static", stats, "zero normals", nzero, flush=True)

    first = np.array([names.index(layout[g]["parts"][0]) for g in groups])
    lookup = np.array([by_name[n] for n in names])
    matrices = []
    tri_counts = []
    for k in range(s["n"]):
        a.build(k)
        scene.frame_set(k)
        M = np.array([a.parts[name].matrix_world for name in names])
        assert np.isfinite(M).all()
        if str(k) in REFERENCE["witnesses"]:
            code = hashlib.sha256(M.tobytes()).hexdigest()
            assert code == REFERENCE["witnesses"][str(k)], k
            stats["witnesses"][str(k)] = code
        err = abs(np.linalg.det(M[:, :3, :3]) - 1).max()
        stats["maxDetError"] = max(stats["maxDetError"], float(err))
        assert err < 1.0e-5 and np.array_equal(M, M[first][lookup])
        # Move the studio origin to zero, then store one column-major matrix per group.
        M[:, :3, 3] -= fs.STUDIO
        A = M[first].astype("<f4")
        assert np.array_equal(A, M[first])
        matrices.append(A.transpose(0, 2, 1).copy())
        lo = np.full(3, np.inf)
        hi = -lo
        draws = 0
        tri_count = 0
        for i, (name, obj) in enumerate(zip(names, info["objects"])):
            o = a.parts[name]
            if "frames" in obj:
                # Blender draws up to two independently remeshed cable portions.
                q = a.floor[name]
                floor = np.array(q.matrix_world)
                floor[:3, 3] -= fs.STUDIO
                assert np.array_equal(floor, np.eye(4)), (name, floor)
                u = -1 if o.hide_render else extract(o, name)
                r = -1 if q.hide_render else extract(q, name)
                assert max(u, r) >= 0
                obj["frames"].append([u, r])
                if k == s["n"] - 1:
                    assert r == -1 and u == obj["mesh"], (name, r, u, obj["mesh"])
            else:
                assert not o.hide_render
                u = obj["mesh"]
                r = -1
            if u != -1:
                v = store["positions"][u].astype(float)
                z = v @ M[i, :3, :3].T + M[i, :3, 3]
                lo = np.minimum(lo, z.min(0))
                hi = np.maximum(hi, z.max(0))
                tri_count += info["meshes"][u]["count"] // 3
                draws += 1
            if r != -1:
                b = info["meshes"][r]["bounds"]
                lo = np.minimum(lo, b[:3])
                hi = np.maximum(hi, b[3:])
                tri_count += info["meshes"][r]["count"] // 3
                draws += 1
        assert draws >= 1491
        tri_counts.append(tri_count)
        info["frameBounds"].append(numbers(np.r_[lo, hi]))
        stats["samples"] += len(names)
        if k % 12 == 0 or k == 215:
            print(
                "frame",
                k,
                "meshes",
                len(info["meshes"]),
                "triangles",
                tri_count,
                "elapsed",
                round(time.monotonic() - start, 1),
                flush=True,
            )
    store["matrices"] = matrices
    info.update(
        vertexCount=vertexCount,
        indexCount=indexCount,
        objectCount=len(names),
        partCount=len(parts),
        meshCount=len(info["meshes"]),
        offsets={},
        frameTriangles=tri_counts,
    )
    tmp = out / "robot.tmp"
    with tmp.open("wb") as stream:
        for label, blocks in store.items():
            info["offsets"][label] = stream.tell()
            for block in blocks:
                stream.write(block.tobytes())
        info["byteLength"] = stream.tell()
    require(info["byteLength"] == REFERENCE["bytes"], "different buffer size")
    info["sha256"] = sha(tmp)
    stats.update(
        zeroNormals=nzero,
        sha256=info["sha256"],
        byteLength=info["byteLength"],
        meshCount=len(info["meshes"]),
        vertexCount=vertexCount,
        indexCount=indexCount,
        elapsedSeconds=time.monotonic() - start,
    )
    require(info["provenance"] == original, "different source digests")
    os.replace(tmp, out / "robot.bin")
    (out / "manifest.json").write_text(json.dumps(info, separators=(",", ":"), allow_nan=False))
    (out / "export-check.json").write_text(json.dumps(stats, indent=2, allow_nan=False))


def run(stage, destination, zipped=False):
    require(__debug__, "run without Python optimizations")
    require(not destination.is_symlink() and not destination.exists(), "choose an unused output directory")
    require(not destination.resolve().is_relative_to(stage.resolve()), "output within production stage")
    spec, paths = verify_stage(stage)
    destination.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=destination.parent, prefix="extract-") as name:
        work = Path(name) / "viewer"
        work.mkdir()
        sample(stage, work)
        produce.check_inputs(stage, paths, {}, spec)
        if zipped:
            compress(work)
        result = check(work, zipped)
        (work / "check.json").write_text(json.dumps(result, indent=2))
        sums = "".join(sha(p) + "  " + p.name + "\n" for p in sorted(work.iterdir()) if p.is_file())
        (work / "SHA256SUMS").write_text(sums)
        require(not destination.is_symlink() and not destination.exists(), "destination now exists")
        work.rename(destination)
        print(f"Verified {result['byteLength']:,} bytes in {destination}")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("stage", type=Path, help="directory prepared with produce.py stage")
    cli.add_argument("output", type=Path, help="new viewer directory")
    cli.add_argument("--gzip", action="store_true", help="also produce both gzip streams")
    args = cli.parse_args()
    run(args.stage.resolve(), args.output.absolute(), args.gzip)
