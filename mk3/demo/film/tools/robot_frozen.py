"""Recover the film inventory from one local, successful cad/freeze.py run.

    <CAD python> tools/robot_frozen.py WORK NEW_DIRECTORY

Run the tool inside WORK/tree. Use only a trusted local freeze directory.
This reads the same binary assembly cache as freeze.py. It does not remesh,
change the CAD, or bring in layout, assembly, camera or contact approvals.
"""
import argparse
import ast
import hashlib
import importlib
import io
import json
import os
import pickle
import shutil
import sys
import tempfile
from pathlib import Path

NAMES = ("robot.glb", "robot.json", "sequence.json")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_text())


def match(state, report, sequence, inputs, assembly, products):
    """Match the cache, output files and step evidence, including the motion list."""
    commit = report["commit"]
    require(commit and commit == state["commit"] == sequence["commit"], "different CAD revisions")
    require(report["verdict"] == f"FROZEN: commit {commit}", "CAD is not frozen")
    require(sequence["stuck"] == 0 and sequence["units"].get("robot"), "incomplete assembly order")
    require(inputs == state["inputs"] == report["inputs"], "changed CAD or simulation")
    require(report["steps"] == state["steps"], "different step evidence")
    build = state["steps"]["build"]
    require(build["result"] == "passed" and build["evidence"]["build.pkl"] == assembly, "different assembly")
    require(report["files"] == state["results"], "different freeze output list")
    for name in NAMES:
        require(products[name][:16] == report["files"]["mk3/out/" + name], f"different {name}")


def snapshot(work, tree, freeze, fs):
    source = tree / "mk3/out"
    why = fs.frozen()
    require(not why, why)
    state, report = read(work / "state.json"), read(source / "freeze.json")
    inputs = freeze.inputs(tree)
    products = {n: digest(source / n) for n in NAMES}
    assembly = digest(work / "build.pkl")
    match(state, report, read(source / "sequence.json"), inputs, assembly, products)
    return dict(commit=report["commit"], assembly=assembly, files=products,
                freeze=digest(source / "freeze.json"), inputs=inputs,
                tools={n: digest(Path(__file__).with_name(n)) for n in
                       ("robot_frozen.py", "robot_parts.py", "robot_of.py", "cad_stamp.py")})


def extract(work, tree, out):
    import assemble
    import body
    import cadquery as cq
    import numpy as np
    import robot_parts as rp

    for name in assemble.MODULES:
        module = importlib.import_module(name)
        require(Path(module.__file__).resolve().is_relative_to(tree), f"foreign source {name}")
    with (work / "build.pkl").open("rb") as stream:
        assembly = pickle.load(stream)
    parts, _, _ = assembly
    for part in parts:
        part.shape = cq.Shape.importBrep(io.BytesIO(part.shape))

    # The cache contains the finished solids, but no cable centre lines.
    # Replay just their factories. Stop if a new factory is introduced.
    builders = ("computer", "wires", "cables")
    functions = ast.parse(Path(body.__file__).read_text()).body
    calls = {fn.name for fn in functions if isinstance(fn, ast.FunctionDef)
             if any(isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                    and n.func.id == "cable" for n in ast.walk(fn))}
    require(set(builders) == calls, f"changed cable factories {calls}")
    draw, drawn = body.cable, []

    def cable(pts, R, od):
        c = draw(pts, R, od)
        b = c.BoundingBox()
        box = np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax])
        drawn.append((body.path(pts, R), od, box))
        return c

    kit = body.Kit()
    try:
        body.cable = cable
        for name in builders:
            getattr(body, name)(kit)
    finally:
        body.cable = draw
    curves = rp.lines(parts, drawn)
    require(curves and curves == rp.lines(kit.P, drawn), "cable names or routes changed")
    rp.write_parts(str(out), assembly, curves)


def stage(work, destination):
    tree = work / "tree"
    tools = tree / "mk3/demo/film/tools"
    require(tools == Path(__file__).resolve().parent, "run the tool inside the freeze tree")
    require(not destination.exists(), "use a fresh directory")
    sys.path[:0] = [str(tree / "mk3/cad"), str(tools.parent), str(tools)]
    os.environ["ROBOT"] = str(tree / "mk3/out")
    import freeze
    import filmspec as fs
    import robot_of

    identity = snapshot(work, tree, freeze, fs)
    destination.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        folder = Path(tmp) / "inventory"
        folder.mkdir()
        extract(work, tree, folder)
        for name, value in identity["files"].items():
            shutil.copyfile(tree / "mk3/out" / name, folder / name)
            require(digest(folder / name) == value, f"changed while copying {name}")
        robot_of.write(folder)
        mismatch = robot_of.check(folder, cad=True)
        require(not mismatch, mismatch)
        require(identity == snapshot(work, tree, freeze, fs), "freeze changed while staging")
        identity["files"].update({n: digest(folder / n) for n in ("parts.json", "robot_of.json")})
        (folder / "build-identity.json").write_text(json.dumps(identity, indent=2) + "\n")
        folder.rename(destination)
    print("Inventory from frozen commit", identity["commit"], destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    stage(args.work.resolve(), args.destination.resolve())
