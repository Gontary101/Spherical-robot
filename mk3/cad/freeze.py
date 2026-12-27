"""
Everything about one commit, in one go:   python3 mk3/cad/freeze.py [--jobs 2] [--copy]      (order of the day: mk3/handoff/freeze.md)

Takes the commit out of git into a directory of its own, builds the robot once, runs every check, calculation and output on that build and writes one table
(passed, failed, not run) to freeze.md and freeze.json, with the commit in it, and the ten smallest margins of all calculations. Changes in the working tree are not part of it and cannot disturb it.

    --rev REV        another commit than HEAD
    --tree           the working tree as it is now instead of a commit (rehearsal; the table says "+ changes")
    --work DIR       where it runs, default /tmp/gyra_<commit>; started again it goes on with what has not passed yet. The directory holds everything, so it can be
                     moved to a faster machine and back:  DIR/tree/mk3/cad/freeze.py --work DIR  needs no git there
    --prepare        only makes that directory
    --only a b ...   repeat these steps and run any missing prerequisites. A repeated step invalidates its dependants.
    --jobs n         cores to use (1); --mem n: GB to use (what is free at the start). A step waits until its cores and its memory (HEAVY) are there
    --time-factor k  allow k times the normal elapsed time per step on a slow host (finite, >=1). Same inputs, checks and margins.
    --table          runs nothing, only writes the table again from what is in the directory
    --lines DIR      runs nothing, only lists what WANTS finds in the logs (*.log, *.txt) of any directory, and which of it has no reason yet
    --copy           copy results to mk3/out and mk3/release only after a successful freeze. Repeats failed steps first unless --table is given.
"""
import atexit
import hashlib
import importlib
import json
import math
import os
from pathlib import Path
import pickle
import re
import runpy
import shutil
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
PROVES = {
    "build": "all modules build, every screw finds a standard length and the CAD mass fits the strength calculations | that anyone can make the parts",
    "known answers: checks": "the checks find faults put in on purpose, and the error of the triangles is what tri.py says | faults of a kind nobody thought of",
    "known answers: assembly": "the assembly proof gives the right answer on small examples whose answer is known | cases without an example",
    "checks --full": "no two parts overlap at nominal size, every part is held, every pair solved exactly | tolerances, cables and other flexible parts",
    "sweep": "nothing comes closer than 1 mm in any position of arms, mast and wheels; bound, not samples; the triangles' error is subtracted | bending under load, tolerances, loose cables",
    "sequence": "the robot can be put together by straight moves, a straight key reaches every screw | snapping parts (listed), bought items, cables, hands, the weight of the pieces",
    "service": "each job works with the screws it names | cables, the force to break a bond, hands",
    "calc arm": "stresses and life in the load cases of iface.py by formulas | falls on stairs; that the load cases are the real ones",
    "calc body": "loads on frame, battery packs and trays; heat and energy, by formulas | falls on stairs; cooling by air is estimated, not measured",
    "calc wheel": "loads on wheel, hub and shaft, and the drop, by formulas and a shell model | strength of bonds and prints: from data sheets, not tested",
    "printed rim": "it stands a hand that pulls it against the wheel, driving over edges and small tumbled falls | how often it bends without a crack (bench test in PRINTING.md), printed PA12 as delivered",
    "room in the wheels": "how much room is left between the wheel and everything beside it, both bent, in use and in the drop at every pitch of the body; the printed rim bends aside, with which force and strain | speed effects, wear, tolerances of the prints",
    "tilted drop": "the frame bears the drop on one wheel, the wheel's edge on its rim, a hand on it, and the robot lying on its side | speed effects, contact inside the joints, falls on the arms or from higher up",
    "landing in time": "the frame's stresses with its own modes in the hardest landings, one wheel and both, empty and with cargo; what the things in it feel | damping (2 % frame, 3 and 5 % modules) is assumed, not measured",
    "modules in a landing": "battery, drawers, mast and every part above 50 g keep their places in the hardest landings | that bought parts work afterwards: most makers state no shock; glue and inserts by data sheets, not tested",
    "calc belt": "belt panel, camera and stationary motor joint carry the landing envelope under the specified joint properties | bond preparation, creep, stator strength, camera shock rating and removal need physical tests",
    "shell model": "the shell program reports its error against a published result (pinched cylinder) for review | the wheel itself",
    "fea arm": "peak stresses of single parts, linear; the solver meets beam theory first | contact, bonds, fatigue, buckling",
    "fea body": "as fea arm, for side plates, mast box and battery pack | as fea arm",
    "plate under load": "the plate that carries an arm holds at every arm angle, and nothing touches when the load bends the robot | falls; the stiffness of the actuator's bearing is assumed",
    "fea wheel": "as fea arm, for snout, shaft, hub, disc with star, shell segment | as fea arm",
    "wiring": "current and voltage drop of every wire | plugs and their pins, interference",
    "packing": "how much of the inside is used | nothing about function",
    "bom": "every part is in the list with the basis of its price | prices of made parts: estimates, no quotations",
    "drawings": "each made part has its files; STL files closed and within 0.03 mm | that a workshop has read them",
    "guide": "the steps are the proven order backwards | anything the assembly proof does not cover",
    "to_sim": "the table of masses in sim/model.py is that of this CAD within 0.3 kg, 1.5 mm and 3 % | masses of bought parts beyond their data sheets",
    "mesh": "pictures show this CAD | nothing about function",
}
# name, tool and arguments, needs, limit in minutes, line of the log for the table (default: the last one)
STEPS = [
    ("known answers: checks", ["test_checks.py"], (), 20, None),
    ("known answers: assembly", ["test_motion.py"], (), 20, None),
    ("checks --full", ["checks.py", "--full"], ("build",), 240, None),
    ("sweep", ["sweep.py"], ("build",), 120, None),
    ("sequence", ["sequence.py"], ("build",), 120, r"comes apart|pieces stuck"),
    ("service", ["service.py"], ("build",), 60, None),
    ("calc arm", ["calc_arm.py"], ("plate under load",), 20, r"lowest"),
    ("calc body", ["calc_body.py"], ("build",), 60, r"lowest"),
    ("calc wheel", ["calc_wheel.py"], (), 60, r"lowest"),
    ("printed rim", ["calc_ring.py"], ("build",), 240, None),
    ("room in the wheels", ["calc_room.py"], ("build",), 360, None),
    ("tilted drop", ["calc_drop.py"], ("build",), 180, r"FRAME HOLDS|BELOW"),
    ("landing in time", ["calc_landing.py"], ("build",), 240, r"below their factor"),
    ("modules in a landing", ["calc_modules.py"], ("build", "landing in time"), 240, r"MODULES HOLD|BELOW"),
    ("calc belt", ["calc_belt.py", "--case", "all"], ("build", "landing in time"), 60, r"BELTS HOLD|BELOW"),
    ("shell model", ["wheel_fe.py"], (), 10, None),
    ("fea arm", ["fea.py", "arm"], (), 60, None),
    ("fea body", ["fea.py", "body"], ("build",), 240, None),
    ("plate under load", ["calc_plate.py"], ("build",), 300, r"PLATE HOLDS|BELOW"),
    ("fea wheel", ["fea.py", "wheel"], (), 60, None),
    ("wiring", ["wiring.py", "--csv"], (), 5, r"too small"),
    ("packing", ["packing.py"], ("build",), 30, r"unused"),
    ("bom", ["bom.py"], ("build",), 20, r"for one robot"),
    ("drawings", ["release.py"], ("build",), 180, r"made pieces"),
    ("guide", ["guide.py"], ("build", "sequence"), 60, r"pages ->"),
    ("to_sim", ["to_sim.py"], ("build",), 20, None),
    ("mesh", ["mesh.py"], ("build",), 30, r"triangles"),
]
HEAVY = {"calc belt": (1, 5), "tilted drop": (4, 36), "landing in time": (4, 36), "modules in a landing": (2, 8), "printed rim": (2, 8), "room in the wheels": (4, 40), "plate under load": (4, 6), "fea body": (1, 5)}         # cores, GB; every other step: 1 core, 3 GB


def run(tool, work):
    """In a process of its own: the tool as it is, but with the one build, and the guide with the proof that `sequence` made."""
    sys.path.insert(0, os.path.join(work, "tree", "mk3", "cad"))
    import assemble
    import cadquery as cq
    import io
    f, real = os.path.join(work, "build.pkl"), assemble.build

    def build(mods=assemble.MODULES, verbose=True):
        if tuple(mods) != tuple(assemble.MODULES):
            return real(mods, verbose=verbose)
        for m in assemble.MODULES:                                 # a real build imports them, and they bring materials with them
            importlib.import_module(m)
        with open(f, "rb") as stream:
            parts, joints, links = pickle.load(stream)
        for p in parts:
            p.shape = cq.Shape.importBrep(io.BytesIO(p.shape))
        return parts, joints, links
    if tool == ["build"]:
        import iface
        parts, joints, links = real()
        com = assemble.masses(parts)[2]
        if not 0 < com["mass"] <= iface.M_ROBOT:
            sys.exit(f"CAD mass {com['mass']:.6f} kg outside the calculated range up to {iface.M_ROBOT} kg")
        for p in parts:
            b = io.BytesIO()
            cq.Shape.exportBrep(p.shape, b)
            p.shape = b.getvalue()
        with open(f, "wb") as stream:
            pickle.dump((parts, joints, links), stream)
        print(f"{len(parts)} parts, {len(joints)} screwed joints, {com['mass']:.4f} kg, centre of mass " + " ".join(f"{x:.3f}" for x in com["com_mm"]) + " mm")
        return
    assemble.build = build
    if tool[0] in ("sequence.py", "guide.py"):
        import sequence
        u, prove = os.path.join(work, "proof.pkl"), sequence.prove

        def once(mods, log=print):
            if tool[0] == "guide.py":
                with open(u, "rb") as stream:
                    return prove(mods, log, pickle.load(stream))
            W, U = prove(mods, log)
            with open(u, "wb") as stream:
                pickle.dump(U, stream)
            return W, U
        sequence.prove = once                                      # sequence.py itself runs as __main__ and gets it below
        if tool[0] == "sequence.py":
            sys.exit(1 if sequence.main(assemble.MODULES) else 0)
    keep = os.path.join(work, "margins", "_".join(tool) + ".json")
    os.makedirs(os.path.dirname(keep), exist_ok=True)
    note = lambda rows: Path(keep).write_text(json.dumps(rows, default=float))
    if tool[0] == "fea.py":                                        # the factors are in its log, the minimum of each case is not
        C, need = importlib.import_module("calc_" + tool[1]), {}
        cases = C.fea_cases

        def noted():
            out = cases()
            need.update({c["name"]: c.get("sf", 1.5) for c in out})
            note(need)
            return out
        C.fea_cases = noted
    leave = sys.exit

    def last(code=0):                                              # a calculation ends with sys.exit(): the moment when its rows are complete
        G = sys._getframe(1).f_globals
        if tool[0] == "calc_modules.py":
            # ROWS is cleared after each rebound. The final table keeps the minima for each rebound separately.
            r = G["L"].JUDGED
            note([(f"{r:.0%} rebound", p, q, v[r], v["need"]) for (p, q), v in G["sf"].items()])
        elif G.get("ROWS"):
            note([(c, p, q, sf, need) for c, p, q, _, _, _, sf, need in G["ROWS"]])
        if tool[0] == "wiring.py":
            note([(f"{i:g} A, peak {ip:g} A", f"{a} - {b}", q, f, n) for a, b, g, k, L, _, U, i, ip, _ in G["W"] for q, f, n in (
                (f"{k} x AWG {g}: current", G["AMP"][g] * k / i, 1 / .8), (f"{k} x AWG {g}: peak current", G["AMP"][g] * k / ip, 1 / 2.2), (f"{k} x AWG {g}: voltage drop, 3 % allowed", .03 * U / (2 * i * G["MOHM"][g] / k * L / 1000), 1.0 if U >= 5 else 0))])
        leave(code)
    sys.exit = last
    sys.argv = list(tool)                                          # runpy changes its first entry
    runpy.run_path(os.path.join(work, "tree", "mk3", "cad", tool[0]), run_name="__main__")


def checksum(path):
    with open(path, "rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def inputs(tree):
    """Include the two inputs that calc_plate and calc_landing rewrite on a stale-data failure."""
    root = Path(tree)
    paths = [root / "mk3/spec.py", root / "mk3/sim/model.py", root / "cad/build/lib.py"]
    paths += [p for p in (root / "mk3/cad").rglob("*") if p.suffix in (".py", ".json", ".npz")]
    return {str(p.relative_to(root)): checksum(p) for p in paths if p.is_file()}


def save(state, note):
    # A stopped run must leave either the old state or the new one readable.
    with open(note + ".tmp", "w") as f:
        json.dump(state, f)
    os.replace(note + ".tmp", note)


def files(tree):
    out = {}
    for d in ("out", "release"):
        for a, _, F in os.walk(os.path.join(tree, "mk3", d)):
            for f in F:
                p = os.path.join(a, f)
                name = os.path.relpath(p, tree)
                if name not in ("mk3/out/freeze.md", "mk3/out/freeze.json"):
                    out[name] = checksum(p)[:16], os.path.getmtime(p)
    return out


def margins(work, state, n=10):
    """The n smallest ratios factor / required minimum over all calculations -> lines of the table, all rows of them as (ratio, factor, minimum, step, case, part, what)."""
    rows, miss = [], []
    for k, tool, *_ in STEPS:
        f, g = os.path.join(work, "margins", "_".join(tool) + ".json"), os.path.join(work, "log", k.replace(" ", "_") + ".log")
        if k.split()[0] not in ("calc", "fea", "wiring", "plate", "room", "tilted", "printed", "landing", "modules"):
            continue
        if state[k]["result"] != "passed":
            miss.append(k)
            continue
        if k == "plate under load":
            got = [(m[1], "side plate", m[2].strip(), float(m[3]), float(m[4])) for m in re.finditer(r"^(LC\w+) (.+?) +[\d.]+ MPa at .*? SF +([\d.]+) \(needs ([\d.]+)\)", Path(g).read_text(), re.M)] if os.path.exists(g) else []
        elif k in ("tilted drop", "landing in time"):
            got, case = [], ""
            for q in Path(g).read_text().splitlines() if os.path.exists(g) else []:
                case = q.strip() if q[:1].strip() else case
                m = re.match(r" +(.+?) +SF +([\d.]+) \(needs ([\d.]+)\)(?:.*?; ([\d,]+ such landings) ([\d.]+))?", q)
                if m:
                    part, what = (re.split(r"  +|: ", m[1], maxsplit=1) + [""])[:2]
                    got += [(case.split(": ")[0], part, what, float(m[2]), float(m[3]))] + ([(case.split(": ")[0], part, m[4], float(m[5]), 1.0)] if m[4] else [])
        else:
            got = json.loads(Path(f).read_text()) if os.path.exists(f) else []
        if k[:3] == "fea" and got:
            sf = {m[1].strip(): (float(m[2]), m[3]) for m in re.finditer(r"^\w+ +(.+?) +max +[\d.]+ MPa at .*? SF ([\d.]+) (ok|LOW)", Path(g).read_text(), re.M)}
            miss += [f"{k}: {c}" for c in got if c not in sf]
            got = [("finite elements", c, "largest stress", sf[c][0], need) for c, need in got.items() if c in sf]
        valid = [(f_ / m, f_, m, k, *t) for *t, f_, m in got if m > 0 and math.isfinite(f_) and math.isfinite(m)]
        if not valid or len(valid) != sum(bool(q[-1]) for q in got):
            miss.append(k)
        rows += valid
    rows.sort(key=lambda r: r[0])
    T = [f"## The {n} smallest margins", "", f"Factor found divided by the factor required, over all {len(rows)} checks of all calculations; 1.00 is just enough. Accepted exceptions are below 1. The required factor differs from check to check:"
         " 1.0 stands where the load is an accident or already the worst case. Finite elements count with the materials that fea.py knows; if a part is of another one, factor and minimum are scaled alike.", "",
         "| ratio | factor | required | calculation | load case | part | what |", "|---|---|---|---|---|---|---|"]
    T += [f"| {a:.2f} | {b:.2f} | {c:.2f} | " + " | ".join(x.replace("|", "/") for x in t) + " |" for a, b, c, *t in rows[:n]]
    return T + ([""] + ["**Not in this list, no result:** " + "; ".join(miss)] if miss else []), rows, miss


# A step can pass and still say something that must not be found after the freeze. Every such line needs a reason in handoff/freeze.md, "Accepted lines"; it holds for exactly this line, numbers included.
WANTS = re.compile(r"\b(not proven|not judged|not possible|violations?|low|skipped|accepted|stuck|beyond what is allowed|pinched cylinder)\b|  < [\d.]+", re.I)
NONE = re.compile(r"(?<!\.)\b(0|no) (not proven|violations?|low|skipped|accepted|(pieces )?stuck)\b", re.I)


def wanting(logs):
    """{step: log file} -> [(step, line, reason or "")]"""
    plain = lambda x: re.sub(r"\s+", " ", re.sub(r"\(\d+ s\)|, \d+ s$", "", x.replace("|", "/"))).strip()             # the time it took is no part of the line
    note, why = os.path.join(ROOT, "mk3", "handoff", "freeze.md"), {}
    for q in Path(note).read_text().partition("## Accepted lines")[2].splitlines() if os.path.exists(note) else []:
        c = [x.strip() for x in q.strip().strip("|").split("|")]
        if len(c) == 3 and c[2] not in ("", "REASON"):
            why[c[0], plain(c[1])] = c[2]
    out = dict.fromkeys((k, plain(x)) for k, f in logs.items() if os.path.exists(f) for x in Path(f).read_text(errors="replace").splitlines()
                        if WANTS.search(NONE.sub("", x)) and not (k.startswith("known answers") and x.startswith("PASS ")))
    return [(k, x, why.get((k, x), "")) for k, x in out]


def told(rows):
    bare = [r for r in rows if not r[2]]
    T = ["## Lines that need a reason", "", f"{len(rows)} lines of all outputs say {WANTS.pattern.split(')')[0][3:].replace('|', ', ').replace('s?', '')} or fall under their mark; {len(bare)} of them have no reason in handoff/freeze.md yet.", ""]
    return T + (["| step | line | reason |", "|---|---|---|"] + [f"| {k} | {x} | {w or 'REASON'} |" for k, x, w in sorted(rows, key=lambda r: bool(r[2]))] if rows else []), bare


def table(state, com, t0, new, margin_table, rows):
    n = {k: sum(s["result"] == k for s in state.values()) for k in ("passed", "failed", "not run")}
    T = [f"# All checks and outputs, commit {com}", "", f"{n['passed']} passed, {n['failed']} failed, {n['not run']} not run. {time.strftime('%Y-%m-%d %H:%M', time.gmtime(t0))} UTC. Made by freeze.py.", "",
         "| step | result | time | last word |", "|---|---|---|---|"]
    T += [f"| {k} | {s['result'] if s['result'] == 'passed' else '**' + s['result'] + '**'} | {s['s'] / 60:.0f} min | {s['say'].replace('|', '/')} |" for k, s in state.items()]
    T += ["", *told(rows)[0], "", *margin_table]
    T += ["", "## What each step proves, and what it does not", ""] + [f"- **{k}**: {a}. *Not*: {b}." for k, (a, b) in ((k, v.split(" | ")) for k, v in PROVES.items())]
    return "\n".join(T + ["", f"{len(new)} result files were written, listed with their check sums in freeze.json.", ""]), n


def evidence(work, step):
    """Files behind a pass. A missing log must not silently clear the lines needing review."""
    k, tool = step[:2]
    paths = [Path(work, "log", k.replace(" ", "_").replace(":", "") + ".log")]
    if k in ("build", "sequence"):
        paths.append(Path(work, "build.pkl" if k == "build" else "proof.pkl"))
    if k.startswith(("calc ", "fea ")) or k in ("printed rim", "room in the wheels", "wiring", "modules in a landing"):
        paths.append(Path(work, "margins", "_".join(tool) + ".json"))
    return {p.name: checksum(p) if p.is_file() and p.stat().st_size else None for p in paths}


def plan(todo, previous, work, only):
    """A repeat invalidates downstream passes. --only also includes all prerequisites without a valid pass."""
    done = {}
    for step in todo:
        k = step[0]
        old = previous.get(k, {})
        if old.get("result") == "passed" and k not in only:
            if old.get("evidence") == evidence(work, step):
                done[k] = old
            else:
                print(f"{k}: missing or changed evidence, previous pass does not count")
    wanted = set(only) or {q[0] for q in todo}
    while True:
        before = len(done), len(wanted)
        for k, _, needs, *_ in todo:
            if not all(n in done for n in needs):
                done.pop(k, None)
            if k in wanted:
                wanted.update(needs)
        if before == (len(done), len(wanted)):
            break
    return done, [q for q in todo if q[0] in wanted and q[0] not in done]


def stop_worker(p):
    """Stop one calculation and, on POSIX, the solver and pool it started.

    Each worker is the leader of a private session. Until the direct
    child has been reaped its PID cannot be reused for a different group.
    Never target the session that launched the qualification.
    """
    if p.poll() is not None:
        return
    try:
        if os.name == 'posix':
            os.killpg(p.pid, signal.SIGKILL)
        else:
            p.kill()
    except ProcessLookupError:
        pass
    p.wait()


def elapsed_limit(args):
    """Scale computational time only. Reject invalid or overflowing deadlines."""
    if '--time-factor' not in args:
        return 1.
    try:
        k = float(args[args.index('--time-factor') + 1])
    except (IndexError, ValueError):
        k = 0.
    if args.count('--time-factor') != 1 or not (1. <= k and math.isfinite(k * 60 * max(q[3] for q in STEPS))):
        raise SystemExit('--time-factor must be one finite factor >= 1')
    return k


def main():
    a = sys.argv[1:]
    factor = elapsed_limit(a)
    if "--lines" in a:
        d = a[a.index("--lines") + 1]
        T, bare = told(wanting({os.path.splitext(f)[0].replace("_", " "): os.path.join(d, f) for f in sorted(os.listdir(d)) if f.endswith((".log", ".txt"))}))
        return print("\n".join(T)) or len(bare)
    assert "--run" not in a, "--run DIR TOOL ... comes first"      # behind another option it would start everything
    opt = lambda k, d: a[a.index(k) + 1] if k in a else d
    git = lambda *q, **k: subprocess.run(["git", "-C", ROOT, *q], capture_output=True, check=True, **k).stdout
    work = opt("--work", None)
    if work and os.path.exists(os.path.join(work, "state.json")):
        com = json.loads(Path(work, "state.json").read_text())["commit"]
        if ("--rev" in a and git("rev-parse", "--short", opt("--rev", ""), text=True).strip() != com) or ("--tree" in a and "changes" not in com):
            raise SystemExit(f"{work} holds {com}. Use another directory.")
        print(f"goes on with {work}: commit {com}")
    else:
        com = git("rev-parse", "--short", opt("--rev", "HEAD"), text=True).strip()
        dirty = git("status", "--porcelain", "--", "mk3/cad/*.py", "mk3/cad/*.json", "mk3/cad/*.npz", "mk3/spec.py", "mk3/sim/model.py", "cad/build/*.py", text=True).splitlines()
        if "--tree" in a:
            com += " + changes"
        elif dirty:
            print("NOT in this run, because not committed: " + ", ".join(q[3:] for q in dirty))
    work = os.path.abspath(work or "/tmp/gyra_" + com.replace(" ", ""))
    tree, log, note = os.path.join(work, "tree"), os.path.join(work, "log"), os.path.join(work, "state.json")
    if not os.path.exists(tree):
        os.makedirs(log)
        if "--tree" in a:
            keep = git("ls-files", "-co", "--exclude-standard", "--", "mk3", "cad/build", text=True).splitlines()
            for f in (f for f in keep if os.path.isfile(os.path.join(ROOT, f))):
                os.makedirs(os.path.dirname(os.path.join(tree, f)), exist_ok=True)
                shutil.copy2(os.path.join(ROOT, f), os.path.join(tree, f))
        else:
            os.makedirs(tree)
            # The archive includes hundreds of MB of assets. Stream it without holding two copies in RAM.
            with subprocess.Popen(["git", "-C", ROOT, "archive", com, "mk3", "cad/build"], stdout=subprocess.PIPE) as archive:
                subprocess.run(["tar", "-x", "-C", tree], stdin=archive.stdout, check=True)
                if archive.wait():
                    raise SystemExit(f"Could not archive {com}")
        save(dict(commit=com, start=time.time(), before=files(tree), inputs=inputs(tree), steps={}), note)
    S = json.loads(Path(note).read_text())
    if S["commit"] != com or "inputs" not in S:
        raise SystemExit(f"NOT FROZEN: {work} lacks a verified snapshot for {com}. Use another directory.")
    if S["inputs"] != inputs(tree) and "--table" not in a:
        raise SystemExit(f"NOT FROZEN: inputs in {tree} have changed. Review the changes, commit any correction and start in another directory.")
    if "--prepare" in a:
        return print(f"commit {com} is in {work}") or 0
    only = a[a.index("--only") + 1:] if "--only" in a else []
    only = only and only[:next((i for i, q in enumerate(only) if q.startswith("--")), None)]
    todo = [("build", ["build"], (), 30, None), *STEPS]
    if "--only" in a and (not only or not set(only) <= {q[0] for q in todo}):
        raise SystemExit(f"steps: {[q[0] for q in todo]}")
    done, left = plan(todo, S["steps"], work, only)
    live, jobs = {}, int(opt("--jobs", 1))
    # Invalidate old passes on disk before their files can be overwritten, even if a run is interrupted.
    S["steps"] = {k: s for k, s in S["steps"].items() if s["result"] != "passed" or k in done}
    if "--table" in a:
        left = []
    elif left:
        if "results" in S:
            now = files(tree)
            changed = [f for f, h in S["results"].items() if f not in now or now[f][0] != h]
            if changed:
                raise SystemExit("NOT FROZEN: previous result files changed: " + ", ".join(changed))
        S.pop("results", None)
        save(S, note)
    free = int(re.search(r"MemAvailable: +(\d+)", Path("/proc/meminfo").read_text())[1]) / 1e6 if os.path.exists("/proc/meminfo") else 16.0
    ram = float(opt("--mem", free))
    takes = lambda k: (min(jobs, HEAVY.get(k, (1, 3))[0]), HEAVY.get(k, (1, 3))[1])
    for k in (q[0] for q in left if takes(q[0])[1] > ram):
        print(f"{k} needs {takes(k)[1]} GB, {ram:.0f} are there: it runs alone, and may be stopped by the system")
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    atexit.register(lambda: [stop_worker(p) for p, *_ in live.values()])
    env = {**os.environ, "GYRA_COMMIT": com, "PYTHONHASHSEED": "0", **{k: "1" for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS")}}
    env.pop("GYRA_KEEP", None)
    env.pop("PYTHONOPTIMIZE", None)                                 # checks in the CAD use assert
    while left or live:
        for q in sorted(left, key=lambda q: (q[0] != "build", -takes(q[0])[0])):       # after the build those that need several cores
            k, tool, need, lim, _ = q
            if all(n in done for n in need):
                if live and any(sum(takes(n)[i] for n in [*live, k]) > most for i, most in enumerate((jobs, ram))):
                    break                                          # nothing smaller goes first, or it would wait for ever
                if any(done[n]["result"] != "passed" for n in need):
                    done[k] = dict(result="not run", s=0, say="needs what did not pass: " + ", ".join(n for n in need if done[n]["result"] != "passed"))
                else:
                    Path(work, "margins", "_".join(tool) + ".json").unlink(missing_ok=True)
                    with open(os.path.join(log, k.replace(" ", "_").replace(":", "") + ".log"), "w") as f:
                        live[k] = subprocess.Popen([sys.executable, os.path.join(tree, "mk3/cad/freeze.py"), "--run", work, *tool],
                                                   stdout=f, stderr=subprocess.STDOUT, cwd=tree, start_new_session=(os.name == 'posix'),
                                                   env={**env, "MKL_NUM_THREADS": str(takes(k)[0]), "JOBS": str(takes(k)[0])}), time.monotonic(), q, f.name
                left.remove(q)
        if not live and left and not any(all(n in done for n in q[2]) for q in left):
            raise SystemExit(f"Unresolved prerequisites: {[q[0] for q in left]}")
        time.sleep(1)
        for k, (p, t, q, f) in list(live.items()):
            minutes = factor * q[3]
            running = p.poll() is None
            if running and time.monotonic() - t <= 60 * minutes:
                continue
            late = running
            if late:
                stop_worker(p)
            L = [q_.strip() for q_ in Path(f).read_text(errors="replace").splitlines() if q_.strip()] or ["no output"]
            say = next((x for x in reversed(L) if q[4] and re.search(q[4], x)), L[-1]) if p.returncode == 0 or q[4] else L[-1]
            passed = p.returncode == 0 and not late
            done[k] = dict(result="passed" if passed else "failed", s=round(time.monotonic() - t),
                           say=(f"stopped after {minutes:g} min. " if late else "") + re.sub(re.escape(work) + r"/tree/", "", say)[:300])
            if factor != 1.:
                done[k]["timeout_minutes"] = minutes
            if passed:
                proof = evidence(work, q)
                missing = [name for name, digest in proof.items() if not digest]
                if k == "shell model" and not any(re.fullmatch(r"pinched cylinder: [\d.e+-]+, reference 1.8248e-05, error [+-][\d.]+ %", line) for line in L):
                    missing.append("pinched cylinder comparison")
                if missing:
                    done[k].update(result="failed", say="missing " + ", ".join(missing))
                else:
                    done[k]["evidence"] = proof
            del live[k]
            print(f"{done[k]['result']:7s} {k}, {done[k]['s']} s: {done[k]['say'][:200]}", flush=True)
            S["steps"].update(done)                                # what failed before and is not repeated now stays in the table
            save(S, note)
    state = {q[0]: done.get(q[0], S["steps"].get(q[0], dict(result="not run", s=0, say="left out"))) for q in todo}
    was, now = S["before"], files(tree)
    new = {f: h for f, (h, t) in now.items() if f not in was or h != was[f][0] or abs(t - was[f][1]) > 2}
    logs = {k: os.path.join(log, k.replace(" ", "_").replace(":", "") + ".log") for k in state}
    rows = wanting({k: f for k, f in logs.items() if state[k]["result"] != "not run"})
    bare = [r for r in rows if not r[2]]
    margin_table, factors, miss = margins(work, state)
    text, n = table(state, com, S["start"], new, margin_table, rows)
    current = inputs(tree)
    changed = sorted(k for k in current.keys() | S["inputs"].keys() if current.get(k) != S["inputs"].get(k))
    lost = n["failed"] + n["not run"]
    reasons = []
    if lost:
        reasons.append(f"{lost} steps failed or not run")
    if bare:
        reasons.append(f"{len(bare)} lines without a reason in mk3/handoff/freeze.md")
    if miss:
        reasons.append(f"{len(miss)} missing margin results")
    if "changes" in com:
        reasons.append("the tree is not a commit")
    if changed:
        reasons.append("changed inputs: " + ", ".join(changed))
    if not lost:
        if "results" in S and S["results"] != new:
            reasons.append("result files changed since the checks")
        elif "results" not in S:
            S["results"] = new
            save(S, note)
    verdict = "NOT FROZEN: " + ", ".join(reasons) if reasons else f"FROZEN: commit {com}"
    text += "\n" + verdict + "\n"
    os.makedirs(os.path.join(tree, "mk3", "out"), exist_ok=True)
    Path(tree, "mk3/out/freeze.md").write_text(text)
    with open(os.path.join(tree, "mk3/out/freeze.json"), "w") as f:
        json.dump(dict(commit=com, inputs=S["inputs"], steps=state, margins=factors, missing=miss, wanting=rows, files=new, verdict=verdict), f, indent=1)
    print("\n" + text)
    if "--copy" in a and not reasons:
        new = [f for f in new if not re.match(r"mk3/release/(parts|stl|dxf)/|.*gyra_mk3\.step", f)]      # they are in the zips
        for f in [*new, "mk3/out/freeze.md", "mk3/out/freeze.json"]:
            os.makedirs(os.path.dirname(os.path.join(ROOT, f)), exist_ok=True)
            shutil.copy2(os.path.join(tree, f), os.path.join(ROOT, f))
        print(f"{len(new) + 2} files copied to {ROOT}/mk3")
    return len(reasons)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--run"]:
        run(sys.argv[3:], sys.argv[2])
    else:
        sys.exit(1 if main() else 0)
