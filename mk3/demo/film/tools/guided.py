"""Stage or recheck the two guided controller releases. Does not install a release or approve a shot."""

import argparse
import ast
import difflib
import hashlib
import json
import os
import runpy
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

MK3 = Path(__file__).resolve().parents[3]
KINDS = {"rolling": "candidate", "getup": "snapshot"}
RAW = {"rolling": ("raw.npz",), "getup": ("survey.npz", "recovery.npz", "actual.npy")}
INDEX = {"rolling": "checksums.json", "getup": "evidence.json"}
PLANT = ["spec.py", "sim/model.py", "sim/worlds.py", "sim/arm_shapes.json"]
ROLL = ["arms", "estimator", "free_roll", "wbc", "rolling_driver"]
RECOVER = [
    "aloft",
    "arms",
    "capture_filter",
    "climb",
    "gait",
    "getup_match",
    "jam",
    "lowlevel",
    "recover",
    "recovery_sensor",
    "ride",
    "wbc",
    "weigh",
]
AUX = [
    "demo/campus.py",
    "demo/record.py",
    "demo/world/layout.py",
    "demo/world/quarter.py",
    "demo/world/quarter.json",
    "demo/world/shapes.json",
    "demo/world/settled.json",
    "autonomy/tools/c7/spec.py",
    "autonomy/tools/c7/sim/model.py",
    "bench/rolling/take.py",
]


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(p):
    need(p.is_file() and not p.is_symlink(), f"missing or linked {p.name}")
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(path):
    with path.open() as f:
        data = json.load(f)
    need(isinstance(data, dict), f"invalid {path.name}")
    return data


def inventory(root):
    paths = [p for p in root.rglob("*") if "__pycache__" not in p.parts]
    need(
        not root.is_symlink() and not any(p.is_symlink() for p in paths),
        "linked release input",
    )
    return {p.relative_to(root).as_posix(): digest(p) for p in paths if not p.is_dir()}


def modules(kind):
    return {name + ".py" for name in (ROLL if kind == "rolling" else RECOVER)}


def files(kind):
    names = modules(kind)
    if kind == "getup":
        names.add(
            "estimator.py"
        )  # in C7's snapshot, never imported by the recovery run
    return {*PLANT, "control/arm_air.npz", *("control/" + n for n in names)}


def validate_sources(kind, home, info):
    core = {name: digest(home / name) for name in files(kind)}
    for name in PLANT:
        need(core[name] == digest(MK3 / name), f"active plant differs at {name}")
    if kind == "rolling":
        inputs = {k: digest(MK3 / k) for k in AUX}
        for name, value in core.items():
            src = (
                "bench/rolling/" + name if name == "control/rolling_driver.py" else name
            )
            inputs[src] = digest(MK3 / src)
            need(inputs[src] == value, f"rolling snapshot differs at {name}")
        need(
            info["source_sha256"] == inputs,
            "wrong or incomplete rolling source fingerprints",
        )
    else:
        snapshot = runpy.run_path(str(MK3 / "bench/getup/snapshot.py"))
        manifest = read(home / "manifest.json")
        need(
            manifest == {"files": core, "inputs": snapshot["sources"]()},
            "getup source or candidate mismatch",
        )
        need(
            digest(home / "manifest.json") == info["survey"]["manifest"],
            "wrong getup manifest",
        )
    return core


def replay_result(kind, report, data, r):
    need(r["info"]["take"] == kind, "wrong recording")
    n = 26000 if kind == "rolling" else 4000
    need(r["forces"]["samples"] == n, "wrong integration length")
    if kind == "rolling":
        commands = report["commands"]
        need(
            report["files"] == data and report["rate_hz"] == 500,
            "wrong rolling audit inputs",
        )
        need(
            report["recording"]["controller"] == r["control"], "wrong replay controller"
        )
        need(
            commands["count"] == n and commands["command_error"] == 0.0,
            "rolling replay failed",
        )
        need(report["motors"]["identical_torques"] is True, "electrical mismatch")
        need(report["motion"]["free_steps"] == 24000, "incomplete two-wheel run")
    else:
        need(report["measurement_hashes"] == data, "wrong getup audit inputs")
        need(
            report["manifest"] == r["info"]["survey"]["manifest"],
            "wrong replay manifest",
        )
        for stage, count in (("survey", 1500), ("recovery", n)):
            check = report[stage]
            need(
                check["command_count"] == count and check["max_command_error"] == 0.0,
                f"{stage} replay failed",
            )
        need(report["preflight"]["accept"] is True, "registration rejected")
        margin = report["clearance"]["margin_m"]
        need(
            all(0 <= margin[k] < float("inf") for k in ("folded", "extended")),
            "insufficient clearance",
        )


def receipt(kind, home, rec, r):
    need(not os.environ.get("GYRA_MK3_MASSES"), "external mass table")
    info = r["info"]
    proof = home / "proof"
    recorded = kind + ".json"
    data = {
        recorded: digest(rec / recorded),
        **{k: digest(proof / k) for k in RAW[kind]},
    }
    index = read(proof / INDEX[kind])
    core = validate_sources(kind, home, info)
    if kind == "rolling":
        need(
            index == data and info["raw_sha256"] == data["raw.npz"],
            "wrong rolling measurements",
        )
    else:
        survey = info["survey"]
        need(
            index == {"manifest": survey["manifest"], "files": data},
            "wrong getup evidence",
        )
        for name, key in (
            ("survey.npz", "prior_sha256"),
            ("recovery.npz", "recovery_sha256"),
        ):
            need(survey[key] == data[name], f"wrong {name}")
        core["manifest.json"] = digest(home / "manifest.json")
    replay_result(kind, read(proof / "audit.json"), data, r)
    drivers = {
        k: hashlib.sha1((home / "control" / k).read_bytes()).hexdigest()[:12]
        for k in modules(kind)
    }
    need(r["control"] == drivers, "wrong or incomplete recorded controller")
    audit = {
        f"proof/{k}": digest(proof / k) for k in (*RAW[kind], INDEX[kind], "audit.json")
    }
    tools = [
        f"bench/{kind}/audit.py",
        "demo/film/tools/guided.py",
        "demo/film/filmspec.py",
        "demo/film/steps.py",
        "demo/film/unseen.py",
        "demo/world/setts.npz",
        "bench/rolling/shot.json" if kind == "rolling" else "bench/getup/snapshot.py",
    ]
    return {
        "controller": kind,
        "recording": data[recorded],
        "snapshot": core,
        "proof": audit,
        "audit_sources": {k: digest(MK3 / k) for k in tools},
    }


def check_release(kind, home, rec, r, now):
    home, rec = Path(home), Path(rec)
    expected = modules(kind)
    if kind == "getup":
        expected.add("estimator.py")
    need(set(now["control"]) == expected, "wrong released controller file set")
    need(
        all(now["control"].get(k) == v for k, v in r["control"].items()),
        "controller mismatch",
    )
    need(
        r["masses"] == now["masses"] and r["law"] == now["law"], "guided model mismatch"
    )
    wanted = receipt(kind, home, rec, r)
    sig = home / "proof/replay.json"
    need(read(sig) == wanted, "stale or incomplete replay receipt")
    need(
        inventory(home)
        == {**wanted["snapshot"], **wanted["proof"], "proof/replay.json": digest(sig)},
        "extra files in released snapshot",
    )


def copy_file(src, dst):
    digest(src)
    dst.parent.mkdir(exist_ok=True, parents=True)
    shutil.copyfile(src, dst)


def stage(kind, source, dest):
    """Audit only a clean copy. Never copy a report supplied by the caller."""
    candidate = KINDS[kind]
    recorded = kind + ".json"
    folder = source / candidate
    complete = files(kind) | ({"manifest.json"} if kind == "getup" else set())
    need(set(inventory(folder)) == complete, "candidate file set mismatch")
    dest = dest.resolve()
    need(not dest.exists(), "destination must be new")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        tmp = Path(tmp)
        run, root = tmp / "run", tmp / "mk3"
        home, rec = root / "autonomy/tools" / kind, root / "demo/rec"
        for k in complete:
            copy_file(folder / k, run / candidate / k)
        for k in (*RAW[kind], INDEX[kind], recorded):
            copy_file(source / k, run / k)
        r = read(run / recorded)
        validate_sources(kind, run / candidate, r["info"])
        env = os.environ.copy()
        env.pop("PYTHONPATH", None)
        need(not env.get("GYRA_MK3_MASSES"), "external mass table")
        subprocess.run(
            [sys.executable, "-B", str(MK3 / "bench" / kind / "audit.py"), str(run)],
            env=env,
            check=True,
        )
        for k in complete:
            copy_file(run / candidate / k, home / k)
        for k in (*RAW[kind], INDEX[kind], "audit.json"):
            copy_file(run / k, home / "proof" / k)
        copy_file(run / recorded, rec / recorded)
        data = receipt(kind, home, rec, r)
        (home / "proof/replay.json").write_text(
            json.dumps(data, sort_keys=True, indent=2) + "\n"
        )
        verify(kind, root)
        root.rename(dest)


def verify(kind, root, replay=False):
    home = root / "autonomy/tools" / kind
    rec = root / "demo/rec"
    recorded = kind + ".json"
    r = read(rec / recorded)
    fs = runpy.run_path(str(MK3 / "demo/film/filmspec.py"))
    now = fs["_released"](str(home), ())
    check_release(kind, home, rec, r, now)
    if replay:
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "run"
            for k in files(kind) | ({"manifest.json"} if kind == "getup" else set()):
                copy_file(home / k, src / KINDS[kind] / k)
            for k in (*RAW[kind], INDEX[kind]):
                copy_file(home / "proof" / k, src / k)
            copy_file(rec / recorded, src / recorded)
            stage(kind, src, Path(tmp) / "check")
    print(kind, "verified", digest(home / "proof/replay.json"), flush=True)


def skeleton(path):
    """Allow a proposed new pin only when everything outside the MASS value is byte-identical."""
    lines = path.read_bytes().splitlines(keepends=True)
    nodes = [
        node
        for node in ast.parse(path.read_bytes()).body
        if isinstance(node, ast.Assign)
        and len(node.targets) == 1
        and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id == "MASS"
    ]
    need(
        len(nodes) == 1 and isinstance(nodes[0].value, ast.Dict),
        "expected one MASS table",
    )
    value = nodes[0].value
    return (
        b"".join(lines[: value.lineno - 1])
        + lines[value.lineno - 1][: value.col_offset]
        + lines[value.end_lineno - 1][value.end_col_offset :]
        + b"".join(lines[value.end_lineno :])
    )


def repin(previous):
    current = MK3 / "sim/model.py"
    need(skeleton(previous) == skeleton(current), "model changed outside MASS")
    old, new = digest(previous), digest(current)
    need(old != new, "unchanged model, no pin update needed")
    changes = []
    for path in ("bench/getup/snapshot.py", "bench/rolling/take.py"):
        body = (MK3 / path).read_text()
        need(body.count(old) == 1, f"previous snapshot does not match {path}")
        changes.extend(
            difflib.unified_diff(
                body.splitlines(True),
                body.replace(old, new).splitlines(True),
                f"a/mk3/{path}",
                f"b/mk3/{path}",
            )
        )
    sys.stdout.writelines(changes)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    for mode in ("prepare", "check", "audit"):
        action = modes.add_parser(mode)
        action.add_argument("kind", choices=KINDS)
        action.add_argument("source", type=Path)
        if mode == "prepare":
            action.add_argument("dest", type=Path)
    modes.add_parser("repin").add_argument("previous", type=Path)
    args = parser.parse_args()
    if args.mode == "repin":
        repin(args.previous)
    elif args.mode == "prepare":
        stage(args.kind, args.source, args.dest)
    else:
        verify(args.kind, args.source.resolve(), args.mode == "audit")
