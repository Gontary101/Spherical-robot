"""
Resumable render queue on the rented graphics card. A frame counts when it has arrived here (out/raw/<quality>/<shot>/f####.json), so the
same command continues after a stop, a crash or a new machine. The card is shared: the queue asks for it in slices of 18 minutes.

    python3 render.py [--quality final] [--shots a,b] [--frames a:b] [--world] [--keep] [--film] [--slice 1050]      start or resume
                      --world: build the scene there again (it is built only when missing); --film: grade, title and encode at the end
                      shots whose robot, world, people, recording or camera changed start again (--keep: they do not)
    python3 render.py status [--quality final]                                                   progress and seconds per frame
    python3 render.py redo a,b [--quality final]                                                 throw away the frames of these shots
    python3 render.py stop                                                                       no further slice after the present one

GPU_SH: the tool that reaches the card (sync, run, get). FPY: python with numpy, OpenEXR, opencv-python-headless, pillow, opencolorio.
A frame on the processor of this machine: blender_film.py -- still <shot> <frame>.
"""
import atexit
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time

import filmspec as FS

HERE = os.path.dirname(os.path.abspath(__file__))
SCR = "/tmp/claude-0/s/525340786753/scratchpad/"
GPU, UP, FPY = os.environ.get("GPU_SH", SCR + "env/gpu.sh"), os.path.join(HERE, "up.sh"), os.environ.get("FPY", SCR + "film/pyenv/bin/python")
NAME = "film"                                                    # own directory on the rented machine
STOP, PID, SENT = os.path.join(FS.OUT, "STOP"), os.path.join(FS.OUT, "queue.pid"), os.path.join(FS.OUT, "sent.json")


def opt(n, d): return type(d)(sys.argv[sys.argv.index("--" + n) + 1]) if "--" + n in sys.argv else d


def say(*a):
    line = " ".join([time.strftime("%H:%M:%S"), *map(str, a)]); print(line, flush=True); open(os.path.join(FS.OUT, "render.log"), "a").write(line + "\n")


def gpu(*a, tries=3):
    for i in range(tries):
        r = subprocess.run([GPU, *a], capture_output=True, text=True)
        if r.returncode != 3: break                              # 3: no connection
        time.sleep(30)
    return r.returncode, (r.stdout + r.stderr).strip()


def running():
    try: p = int(open(PID).read()); return p if b"render.py" in open(f"/proc/{p}/cmdline", "rb").read() else None
    except (FileNotFoundError, ValueError, ProcessLookupError): return None


def state(F, qn, ids):
    rows = []
    for s in F["shots"]:
        if ids and s["id"] not in ids: continue
        W = [json.load(open(f))["wall"] for f in glob.glob(os.path.join(FS.OUT, "raw", qn, s["id"], "f[0-9]*.json"))]; rows.append((s, len(W), sum(W)))
    return rows


def send(F, shots):
    """The code goes with git's list of files; recordings and people are too large for git and go when they changed."""
    for _ in range(4):
        rc, o = gpu("sync", NAME)
        if "SYNCED" in o: break
        time.sleep(20)                                           # the line to the machine drops now and then
    if "SYNCED" not in o: sys.exit("sync failed: " + o[-400:])
    sent = json.load(open(SENT)) if os.path.exists(SENT) else {}; j = lambda *a: os.path.join(HERE, *a)
    files = {f"rec/{r}.json": j("..", "rec", r + ".json") for r in {s["rec"] for s in shots}} | {f"film/assets/{n}": j("assets", n) for n in ("people.blend", "gaits.npz")} | {"../spec.py": j("..", "..", "spec.py"), "film/film_now.json": os.environ.get("FILM", j("film.json"))}
    o = subprocess.run([UP, "?", *files], capture_output=True, text=True).stdout.split()[1:]; size = dict(zip(files, map(int, o)))      # a new machine is empty
    for there, here in files.items():
        k = f"{os.path.getsize(here)} {os.path.getmtime(here)}"
        if sent.get(there) == k and size.get(there) == os.path.getsize(here): continue
        for _ in range(3):
            r = subprocess.run([UP, here, there], capture_output=True, text=True)
            if not r.returncode: break
        if r.returncode: sys.exit(f"{there} did not arrive: {r.stdout[-300:]}")
        sent[there] = k; json.dump(sent, open(SENT, "w")); say("sent", there, f"{os.path.getsize(here) / 1e6:.1f} MB")


def fetch(qn):
    """Frames of the last slice -> out/raw. What does not arrive is packed again with the next slice."""
    t = tempfile.mkdtemp(dir=FS.OUT); p = os.path.join(t, "slice.tar")
    try:
        gpu("get", NAME, "film/out/slice.tar", p)
        if not os.path.exists(p): return 0
        subprocess.run(["tar", "xf", p, "-C", t], check=True); n = 0
        for f in sorted(glob.glob(os.path.join(t, "raw", qn, "*", "*")), key=lambda f: f.endswith(".json")):      # the mark last
            d = os.path.join(FS.OUT, os.path.relpath(os.path.dirname(f), t)); os.makedirs(d, exist_ok=True); os.replace(f, os.path.join(d, os.path.basename(f))); n += f.endswith(".exr")
        return n
    finally: shutil.rmtree(t)


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "run"; qn = opt("quality", "final"); ids = [x for x in opt("shots", "").split(",") if x]; F = FS.film(); os.makedirs(FS.OUT, exist_ok=True)
    if cmd == "stop": open(STOP, "w").close(); print("the queue ends after its present slice" if running() else "no queue is running"); return
    if cmd == "redo":
        for i in sys.argv[2].split(","): shutil.rmtree(os.path.join(FS.OUT, "raw", qn, i), ignore_errors=True)
        return
    if cmd == "status":
        for s, n, w in state(F, qn, ids): print(f"  {s['id']:12s} {n:4d}/{s['n']:4d}" + (f"  {w / n:6.1f} s per frame" if n else ""))
        return
    if qn == "final" and not F.get("test"):                      # wrong physics does not get into the film
        no = {s["id"]: w for s in F["shots"] if not ids or s["id"] in ids for w in [FS.fit(s) or FS.leaves(s)] if w}
        if no: sys.exit("\n".join(["not rendered, record these again:", *[f"  {i}: {w}" for i, w in no.items()]]))
    if running(): sys.exit(f"a queue is running already (pid {running()})")
    open(PID, "w").write(str(os.getpid())); atexit.register(lambda: os.path.exists(PID) and os.remove(PID)); os.path.exists(STOP) and os.remove(STOP)
    shots = [s for s in F["shots"] if not ids or s["id"] in ids]; fr = opt("frames", ""); fr = [int(x) if x else None for x in fr.split(":")] if fr else [None]; want = {s["id"]: list(range(s["n"]))[slice(*fr) if len(fr) > 1 else slice(None)] for s in shots}
    keep = "--keep" in sys.argv; first, fails, drop = True, 0, []
    for s in shots:                                              # robot, people, recording, camera or the code of the look changed (the world is there: --world)
        d = os.path.join(FS.OUT, "raw", qn, s["id"]); f = os.path.join(d, "inputs_here.json"); now = {k: v for k, v in FS.inputs(s).items() if k != "world"}; old = json.load(open(f)) if os.path.exists(f) else None
        ch = [k for k in now if old and old.get(k) != now[k]]
        if (ch or "--world" in sys.argv) and not keep: say(f"{s['id']}: {', '.join(ch) or 'world'} changed, starts again"); shutil.rmtree(d, ignore_errors=True)
        if not os.path.exists(f): drop.append(s["id"])
        os.makedirs(d, exist_ok=True); json.dump(now, open(f, "w"))
    send(F, shots)
    while True:
        have = [f"{s['id']}/{os.path.basename(f)[:-5]}" for s in shots for f in glob.glob(os.path.join(FS.OUT, "raw", qn, s["id"], "f[0-9]*.json"))]; left = sum(f"{i}/f{k:04d}" not in have for i, K in want.items() for k in K)
        if not left: break
        if os.path.exists(STOP): os.remove(STOP); say(f"stopped with {left} frames left; the same command continues"); return
        build = '[ -s out/campus.blend ] || { python build_scene.py > out/build.log 2>&1 || { tail -5 out/build.log; exit 1; }; }'
        if first and "--world" in sys.argv: build = "rm -f out/campus.blend; " + build
        clear = f"cd out/raw/{qn} && rm -rf {' '.join(drop)}; cd ../../..;" if first and drop else ""; first = False
        job = f"""{build}
cd ../film; mkdir -p out/raw/{qn}; {clear} cat > out/have <<'X'
{chr(10).join(have)}
X
while read -r f; do [ -z "$f" ] || [ -f out/raw/{qn}/$f.json ] || {{ mkdir -p out/raw/{qn}/$(dirname $f); touch out/raw/{qn}/$f.json; }}; done < out/have
export FILM=$PWD/film_now.json FILM_DEVICE=GPU FPY=python; python blender_film.py -- worker {",".join(want)} --quality {qn} --threads $(nproc) --seconds {opt("slice", 1050)} {"--frames " + opt("frames", "") if fr != [None] else ""} {"--keep" if keep else ""} > out/worker.log 2>&1; rc=$?
grep -vE "^Fra:|Saved:|^Time:|^$|INFO" out/worker.log | tail -12; cd out/raw/{qn}; ls */f*.json 2>/dev/null | sed "s/.json$//" | grep -vxFf ../../have > ../../new; cd ../..; sed "s|.*|raw/{qn}/&.exr\\nraw/{qn}/&.json|" new > list; tar cf slice.tar -T list; exit $rc"""
        t = time.time(); rc, o = gpu("run", NAME, job); n = fetch(qn); say(f"{n} frames in {time.time() - t:.0f} s with waiting, {left - n} left; exit {rc}\n" + o[-900:])
        fails = 0 if n else fails + 1
        if fails > 2: sys.exit("three slices without a frame")
    say("all frames are here")
    if "--film" in sys.argv: subprocess.run([FPY, os.path.join(HERE, "finish.py"), "film", qn], check=True, cwd=HERE)


if __name__ == "__main__":
    main()
