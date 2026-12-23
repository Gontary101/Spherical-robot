"""Are robot.glb, robot.json, parts.json and sequence.json of one and the same CAD?
    python3 tools/robot_of.py write <folder> [mesh stamp] [sequence stamp]     robot_of.json: checksums of the CAD (tools/cad_stamp.py; default: of the CAD that is here) and of the four files. Whoever makes the files in one run writes it at once
    python3 tools/robot_of.py check <folder> [cad]                             exit 0: the files are those of robot_of.json (cad: and that CAD is the one that is here); 1 and why: no; 3: there is no robot_of.json
    python3 tools/robot_of.py gather <folder>                                  the files were made one after the other (tools/new_robot.sh): robot_of.json only if robot.json and out/sequence_of name the CAD that is here"""
import hashlib
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import cad_stamp as CS  # noqa: E402

NAMES = "robot.glb", "robot.json", "parts.json", "sequence.json"; NAME = "robot_of.json"
sums = lambda d: {n: hashlib.sha256(open(os.path.join(d, n), "rb").read()).hexdigest()[:16] for n in NAMES}


def write(d, mesh=None, sequence=None): json.dump(dict(mesh=mesh or CS.stamp(), sequence=sequence or CS.stamp("sequence"), files=sums(d)), open(os.path.join(d, NAME), "w"), indent=1)


def check(d, cad=False):
    """What is wrong, or None."""
    o = json.load(open(os.path.join(d, NAME))); bad = [n for n, x in sums(d).items() if o["files"].get(n) != x]
    if bad: return f"{', '.join(bad)}: not from the run that made the others"
    if cad and (new := [n for n in ("mesh", "sequence") if o[n] != CS.stamp(n)]): return f"the CAD has changed since these files were made ({', '.join(new)})"


def same_commit(c):
    """As tools/new_robot.sh: made from a commit whose CAD does not differ from the one that is here."""
    git = lambda *a: subprocess.run(["git", "-C", CS.M, *a], capture_output=True).returncode == 0
    return bool(re.fullmatch(r"[0-9a-f]{7,40}", c)) and git("cat-file", "-e", c + "^{commit}") and git("diff", "--quiet", c, "--", "cad", "spec.py")


def gather(d):
    have = json.load(open(os.path.join(d, "robot.json"))).get("cad")
    if not have or have[0] != CS.stamp(): return "robot.glb is not of the CAD that is here"
    f = os.path.join(HERE, "..", "out", "sequence_of"); q = [hashlib.sha1(open(os.path.join(d, "sequence.json"), "rb").read()).hexdigest(), "-", CS.stamp("sequence")]
    if not (os.path.exists(f) and open(f).read().split() == q or same_commit(json.load(open(os.path.join(d, "sequence.json"))).get("commit", ""))): return "sequence.json is not of the CAD that is here"
    write(d)


if __name__ == "__main__":
    k, d, a = sys.argv[1], sys.argv[2], sys.argv[3:]; no = [n for n in (*NAMES, *([NAME] if k == "check" else [])) if not os.path.exists(os.path.join(d, n))]
    if no: print(f"missing in {d}: {', '.join(no)}"); sys.exit(3)
    w = write(d, *a) if k == "write" else check(d, "cad" in a) if k == "check" else gather(d); o = json.load(open(os.path.join(d, NAME))) if not w else {}
    print(w or f"robot, list of parts and sequence are of one CAD (mesh {o['mesh']}, sequence {o['sequence']})"); sys.exit(1 if w else 0)
