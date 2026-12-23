"""Is mk3/out/robot.glb made of the CAD that is here?
    python3 tools/cad_stamp.py              exit 0: yes; 1 and why: no
    python3 tools/cad_stamp.py write [f]    puts the checksum of the CAD into robot.json (tools/robot.sh, which takes the checksum before it begins: CAD_STAMP=$(python3 tools/cad_stamp.py stamp); f: another robot.json)
    python3 tools/cad_stamp.py stamp [sequence]      only the checksum (of the files cad/sequence.py needs)
The checksum goes over cad/mesh.py and every file of the CAD it imports, directly or through others: tests and checks in cad/ do not count."""
import ast
import hashlib
import json
import os
import sys

M = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..")); TOP = os.path.dirname(M); OUT = os.path.join(M, "out")
WHERE = [os.path.join(M, "cad"), M, TOP, os.path.join(TOP, "cad"), os.path.join(TOP, "cad", "build")]


def find(n):
    for d in WHERE:
        for p in (os.path.join(d, *n.split(".")) + ".py", os.path.join(d, *n.split("."), "__init__.py")):
            if os.path.exists(p): return p


def sources(p=os.path.join(M, "cad", "mesh.py"), seen=None):
    seen = {} if seen is None else seen
    if p in seen: return seen
    seen[p] = 1
    for x in ast.walk(ast.parse(open(p).read())):
        names = [a.name for a in x.names] if isinstance(x, ast.Import) else [x.module or "", *[f"{x.module}.{a.name}" if x.module else a.name for a in x.names]] if isinstance(x, ast.ImportFrom) else []
        for n in names:
            if n and (q := find(n)): sources(q, seen)
        if isinstance(x, ast.Constant) and isinstance(x.value, str) and os.path.dirname(p) != M:      # loaded by name (assemble.py, MODULES) or by path (base.py)
            n = os.path.basename(x.value)
            for q in (os.path.join(M, "cad", n + ".py"), os.path.join(TOP, "cad", "build", n), os.path.join(M, "cad", n), os.path.join(M, n)) if n.isidentifier() or n.endswith(".py") else (): os.path.isfile(q) and sources(q, seen)
    return seen


def stamp(of="mesh"): return hashlib.sha1("".join(os.path.relpath(p, TOP) + hashlib.sha1(open(p, "rb").read()).hexdigest() for p in sorted(sources(os.path.join(M, "cad", of + ".py")))).encode()).hexdigest()[:16]


def wrong():
    """Why robot.glb is not of this CAD, or None."""
    g, j = (os.path.join(OUT, "robot." + e) for e in ("glb", "json"))
    if not (os.path.exists(g) and os.path.exists(j)): return "there is no robot.glb with its robot.json"
    have = json.load(open(j)).get("cad"); f = os.path.join(OUT, "freeze.json")
    if have: return None if have == [stamp(), os.path.getsize(g)] else "robot.glb was made of another CAD than the one that is here"
    if os.path.exists(f) and json.load(open(f))["files"].get("mk3/out/robot.glb") == hashlib.sha256(open(g, "rb").read()).hexdigest()[:16]: return None      # the frozen one
    late = [os.path.relpath(p, M) for p in sources() if os.path.getmtime(p) > os.path.getmtime(g)]      # made by somebody else: by the clock
    return f"robot.glb is older than {', '.join(sorted(late)[:6])}{' ...' if len(late) > 6 else ''}" if late else None


if __name__ == "__main__":
    if sys.argv[1:2] == ["stamp"]: print(stamp(*sys.argv[2:])); sys.exit()
    if sys.argv[1:2] == ["write"]:
        p = sys.argv[2] if len(sys.argv) > 2 else os.path.join(OUT, "robot.json"); d = json.load(open(p)); d["cad"] = [os.environ.get("CAD_STAMP") or stamp(), os.path.getsize(p[:-5] + ".glb")]; json.dump(d, open(p + ".new", "w")); os.replace(p + ".new", p); print("robot.json knows its CAD:", *d["cad"]); sys.exit()
    w = wrong(); print(w or f"robot.glb is of this CAD ({len(sources())} files)"); sys.exit(1 if w else 0)
