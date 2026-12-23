"""
Resumable render queue on rented graphics cards. Every shot stands alone: any order, any number of machines, one queue per machine.

    [GPU_SESSION=card2] python3 render.py --shots kerb                 one shot (a list a,b also works); the same command continues after a stop, a crash or on a new machine
    [GPU_SESSION=card2] python3 render.py                              takes one ready shot after the other that no other queue has; start it once for each machine
                        --quality q | --frames a:b:step | --slice s (a card of its own: 3600 for the film, about 50 frames, so that loading stays under 4 %; the shared one: 1050) | --scene <path of the packed town over there>
                        --studio <path of the workshop over there>, for home, inside, end | --any-scene: drafts from a scene file that is not the one in scenes.json
                        --pack <folder with the packed world, *.tar.*>: sets up a bare machine first (Blender, world); on later calls it finds everything there
                        --renew: frames made of something that has changed since are rendered again | --keep: they stay (without either the queue leaves such a shot alone)
                        --workers n: several Blenders share the card, one prepares its frame while another renders (needs 10 GB of main memory each)
                        --wait: does not end, but looks every minute whether another shot has become ready | --film: grade, titles, encode when all is here | --stats: what Blender does before the rays
    python3 render.py status [--quality final]                         progress, seconds per frame, who renders, what is not ready and why
    python3 render.py redo a,b [--quality final]                       throw away the frames of these shots
    [GPU_SESSION=card2] python3 render.py stop                         this queue (without GPU_SESSION: all) ends after its present slice

A frame counts when it has arrived here: out/raw/<quality>/<shot>/f####.exr, then f####.json. Frames are fetched while the machine goes on, so a lost machine
costs a minute of work. Every frame brings the checksums of what it was made of and a signature of its world: what does not fit the rest of its shot is refused.
A shot is ready when its recording has the present tyre law, its leaves are checked and verify.py found nothing (--unproven: not asked).
GPU_SH: the tool that reaches the card (sync, run). FPY: python with numpy, OpenEXR, opencv-python-headless, pillow, opencolorio.
"""
import atexit
import fcntl
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import filmspec as FS
from paths import place

HERE = os.path.dirname(os.path.abspath(__file__))
GPU, UP, FPY = place("GPU_SH"), os.path.join(HERE, "up.sh"), place("FPY")
COLAB = place("COLAB")
NAME, CARD = os.environ.get("FILM_NAME", "film"), os.environ.get("GPU_SESSION", "speed")      # own directory on the rented machine; the machine
THERE, VENV, PACK = f"/content/w/{NAME}/mk3/demo", os.environ.get("FILM_VENV", "/content/bpyenv"), os.environ.get("FILM_PACK", "/content/pack")      # the last two only change to play through a bare machine (tools/bare_test.sh)
CACHE = "" if NAME == "film" else f" XDG_CACHE_HOME={PACK}/cache UV_CACHE_DIR={PACK}/cache/uv OPTIX_CACHE_PATH={PACK}/cache/optix"
STOP, PID, SENT = (os.path.join(FS.OUT, f"{x}.{CARD}") for x in ("STOP", "queue", "sent")) if NAME == "film" else (os.path.join(FS.OUT, f"{x}.{CARD}.{NAME}") for x in ("STOP", "queue", "sent"))


def opt(n, d): return type(d)(sys.argv[sys.argv.index("--" + n) + 1]) if "--" + n in sys.argv else d


def say(*a):
    line = " ".join([time.strftime("%H:%M:%S"), CARD, *map(str, a)]); print(line, flush=True); open(os.path.join(FS.OUT, "render.log"), "a").write(line + "\n")


def gpu(*a, tries=3):
    for i in range(tries):
        r = subprocess.run([GPU, *a], capture_output=True, text=True)
        if r.returncode != 3: break                              # 3: no connection
        time.sleep(30)
    return r.returncode, (r.stdout + r.stderr).strip()


def alive(f):
    try: p = int(open(f).read()); return p if b"render.py" in open(f"/proc/{p}/cmdline", "rb").read() else None
    except (FileNotFoundError, ValueError, ProcessLookupError): return None


def claim(qn, i):
    """The right to render a shot, for as long as this process lives; None: another queue has it."""
    os.makedirs(os.path.join(FS.OUT, "locks"), exist_ok=True); f = open(os.path.join(FS.OUT, "locks", f"{qn}-{i}"), "a+")
    try: fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError: f.close(); return None
    f.truncate(0); f.write(CARD); f.flush(); return f


def why(F, s, qn):
    """What still keeps a shot out of the film, None when it is ready."""
    if not os.path.exists(os.path.join(FS.REC, s["rec"] + ".json")): return f"no recording {s['rec']}"
    if qn != "final" or F.get("test"): return None
    return FS.fit(s) or FS.leaves(s) or (None if "--unproven" in sys.argv else FS.proven(s))


def frames(qn, i): return {int(os.path.basename(f)[1:-5]) for f in glob.glob(os.path.join(FS.OUT, "raw", qn, i, "f[0-9]*.json"))}


def wanted(s): return set(range(s["n"])[slice(*[int(x) if x else None for x in opt("frames", ":").split(":")])])


def made_of(s): return {k: v for k, v in FS.inputs(s).items() if k != "world"}


def changed(qn, s):
    """What is different now from what the frames of this shot that are here were made of."""
    f = os.path.join(FS.OUT, "raw", qn, s["id"], "inputs_here.json"); now = made_of(s); old = json.load(open(f)) if os.path.exists(f) else {}
    return [k for k in now if old and old.get(k) != now[k]] if frames(qn, s["id"]) else []


def send(s):
    """The code goes with git's list of files; recordings and people are too large for git and go when they changed."""
    for _ in range(4):
        rc, o = gpu("sync", NAME)
        if rc == 0 and "SYNCED" in o and "NOT SYNCED" not in o: break
        time.sleep(20)                                           # the line to the machine drops now and then
    else: sys.exit("sync failed: " + o[-400:])
    sent = json.load(open(SENT)) if os.path.exists(SENT) else {}; j = lambda *a: os.path.join(HERE, *a)
    files = {f"rec/{s['rec']}.json": j("..", "rec", s["rec"] + ".json")} | {f"film/assets/{n}": j("assets", n) for n in ("people.blend", "gaits.npz")} | {"../spec.py": j("..", "..", "spec.py"), "film/out/film_now.json": os.environ.get("FILM", j("film.json"))}
    o = subprocess.run([UP, "?", *files], capture_output=True, text=True).stdout.split()[1:]; size = dict(zip(files, map(int, o)))      # a new machine is empty
    for there, here in files.items():
        k = f"{os.path.getsize(here)} {os.path.getmtime(here)}"
        if sent.get(there) == k and size.get(there) == os.path.getsize(here): continue
        for _ in range(3):
            r = subprocess.run([UP, here, there], capture_output=True, text=True)
            if not r.returncode: break
        if r.returncode: sys.exit(f"{there} did not arrive: {r.stdout[-300:]}")
        sent[there] = k; json.dump(sent, open(SENT, "w")); say("sent", there, f"{os.path.getsize(here) / 1e6:.1f} MB")


def exec_there(code):
    """Runs a few lines of Python on the machine, for short questions; -> what they print."""
    with tempfile.NamedTemporaryFile("w", suffix=".py", dir=FS.OUT) as f:
        f.write(code); f.flush()
        for _ in range(3):
            try: o = subprocess.run([COLAB, "exec", "-s", CARD, "-f", f.name], capture_output=True, text=True, timeout=90).stdout
            except subprocess.TimeoutExpired: continue
            if "ANSWER" in o: return o.split("ANSWER", 1)[1].split("\n")[0].split()
            time.sleep(5)
    sys.exit(f"machine {CARD} does not answer")


def furnish(pack):
    """A bare machine gets Blender and the packed world. -> path of the world over there"""
    parts = sorted(glob.glob(os.path.join(pack, "*.tar*"))); size = sum(map(os.path.getsize, parts)); base = f"{PACK}/{size}"; ask = f"import os; p = '{base}/path'; print('ANSWER', os.path.exists('{VENV}/bin/python'), open(p).read().strip() if os.path.exists(p) else '-', *[f'{{x}}:{{os.path.getsize(\"{base}/\" + x)}}' for x in (os.listdir('{base}') if os.path.isdir('{base}') else []) if os.path.isfile('{base}/' + x)], *[os.makedirs('{base}', exist_ok=True) or '.'])"
    a = exec_there(ask); there = {x.rsplit(":", 1)[0]: x.rsplit(":", 1)[1] for x in a[2:-1]}
    if a[1] == "-":
        if not parts: sys.exit(f"no packed world in {pack}")
        for _ in range(4):                                       # rounds: all that is missing, four at a time, then one look at what arrived
            miss = [f for f in parts if there.get(os.path.basename(f)) != str(os.path.getsize(f))]
            if not miss: break
            with ThreadPoolExecutor(4) as x: list(x.map(lambda f: subprocess.run([COLAB, "upload", "-s", CARD, f, f"{base}/{os.path.basename(f)}"], capture_output=True), miss))
            there = {x.rsplit(":", 1)[0]: x.rsplit(":", 1)[1] for x in exec_there(ask)[2:-1]}
        else: sys.exit("the world did not arrive: " + ", ".join(map(os.path.basename, miss)))
        say(f"world sent, {size / 1e6:.0f} MB")
    if a[0] != "True" or a[1] == "-":
        gpu("sync", NAME); rc, o = gpu("run", NAME, f"set -e; export MK3_VENV={VENV}{CACHE}; bash ../cloud/setup.sh python; cd {base}; [ -s path ] || {{ cat *.tar* > all; tar xf all; rm all; find $PWD -name '*.blend' | head -1 > p; test -s p; mv p path; rm -f *.tar*; }}"); say("machine set up, exit", rc, o[-300:]); a = exec_there(ask)
        if rc: sys.exit(1)
    return a[1]


class Fetch(threading.Thread):
    """Brings the finished frames of a shot here while the machine goes on rendering."""

    def __init__(self, qn, s, now):
        super().__init__(daemon=True); self.qn, self.s, self.now, self.end, self.bad, self.new = qn, s, now, threading.Event(), None, 0; self.d = os.path.join(FS.OUT, "raw", qn, s["id"]); self.lock = threading.Lock()
        f = os.path.join(FS.OUT, "verified.json"); self.proof = json.load(open(f)).get(s["id"], {}).get("world") if qn == "final" and "--unproven" not in sys.argv and not FS.film().get("test") and os.path.exists(f) else None

    def load(self, name, to):
        for _ in range(3):
            try: subprocess.run([COLAB, "download", "-s", CARD, f"{THERE}/film/out/raw/{self.qn}/{self.s['id']}/{name}", to], capture_output=True, timeout=120)
            except subprocess.TimeoutExpired: continue
            if os.path.exists(to): return True
        return False

    def once(self):
        try: r = subprocess.run([COLAB, "ls", "-s", CARD, f"{THERE}/film/out/raw/{self.qn}/{self.s['id']}"], capture_output=True, text=True, timeout=100).stdout
        except subprocess.TimeoutExpired: return
        with self.lock, tempfile.TemporaryDirectory(dir=FS.OUT) as t:
            have = frames(self.qn, self.s["id"])
            for k in sorted({int(x) for x in re.findall(r"\bf(\d{4,})\.json", r)} - have):
                a, b = f"{t}/{k}.json", f"{t}/{k}.exr"
                if not self.load(f"f{k:04d}.json", a) or not os.path.getsize(a): continue      # empty: a mark for a frame that is here already
                J = json.load(open(a)); no = [x for x, v in self.now.items() if J.get("made_of", {}).get(x) != v]
                if no: self.bad = f"frame {k} was made with another {', '.join(no)}"; continue
                if self.qn == "final" and (w := FS.pinned(self.s, J.get("scene") or "-")): self.bad = f"frame {k}: {w}"; continue
                if have and self.world != J["world"]: self.bad = f"frame {k} was made in another world ({J['world']}) than the frames that are here ({self.world})"; continue
                if self.proof and self.proof != J["world"]: self.bad = f"frame {k} shows world {J['world']}, verify.py looked at {self.proof}"; continue
                if not self.load(f"f{k:04d}.exr", b) or os.path.getsize(b) != J["bytes"]: continue      # the next round gets it
                if J.get("mist_bytes"):
                    if not self.load(f"f{k:04d}_mist.exr", b + "m") or os.path.getsize(b + "m") != J["mist_bytes"]: continue
                    os.replace(b + "m", f"{self.d}/f{k:04d}_mist.exr")
                os.replace(b, f"{self.d}/f{k:04d}.exr"); os.replace(a, f"{self.d}/f{k:04d}.json"); have.add(k); self.new += 1

    @property
    def world(self): return json.load(open(glob.glob(f"{self.d}/f[0-9]*.json")[0]))["world"]

    def run(self):
        while not self.end.wait(40):
            try: self.once()
            except (OSError, ValueError, KeyError) as e: say("a frame did not come through, next try in 40 s:", repr(e))


def shot(F, s, qn):
    """One shot, from whatever is here already to its last frame. True: complete."""
    d = os.path.join(FS.OUT, "raw", qn, s["id"]); f = os.path.join(d, "inputs_here.json"); now = made_of(s); ch = changed(qn, s) if "--keep" not in sys.argv else []; fresh = bool(ch) or not frames(qn, s["id"])
    if ch: say(f"{s['id']}: {', '.join(ch)} changed, starts again"); shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d, exist_ok=True); json.dump(now, open(f, "w")); send(s); fails = 0; room = s["scene"] == "studio"; scene = opt("studio", "") if room else furnish(opt("pack", "")) if "--pack" in sys.argv else opt("scene", ""); N = opt("workers", 1); want = wanted(s)
    if fresh: exec_there(f"import shutil; shutil.rmtree('{THERE}/film/out/raw/{qn}/{s['id']}', ignore_errors=True); print('ANSWER gone')")      # before anything is fetched: frames of an earlier try may still lie there
    while want - frames(qn, s["id"]):
        if os.path.exists(STOP): return False
        have = " ".join(f"f{k:04d}.json" for k in sorted(frames(qn, s["id"]))); o = f"out/raw/{qn}/{s['id']}"
        world = f'export {"WORKSHOP" if room else "CAMPUS"}={scene}' if scene else "true"
        if "--any-scene" in sys.argv and qn != "final": world += "; export SCENE=any"
        job = f"""export PATH={VENV}/bin:$PATH{CACHE}; {world}
cd ../film; {f'rm -rf {o};' if fresh else ''} mkdir -p {o}; for f in {have}; do [ -s {o}/$f ] || touch {o}/$f; done
export FILM=$PWD/out/film_now.json FILM_DEVICE=GPU FPY=python{' FILM_STATS=1' if '--stats' in sys.argv else ''}; rc=0; P=""
for i in $(seq 0 {N - 1}); do python blender_film.py -- worker {s['id']} --quality {qn} --threads $(( ($(nproc) + {N - 1}) / {N} )) --seconds {opt("slice", 3600 if qn == "final" and CARD != "speed" else 1050)} --frames {opt("frames", ":")} --part $i/{N} > out/worker$i.log 2>&1 & P="$P $!"; done; for p in $P; do wait $p || rc=$?; done
nvidia-smi --query-gpu=name,memory.total --format=csv,noheader; nproc; for i in $(seq 0 {N - 1}); do grep -vE "^Fra:|Saved:|^Time:|^$|INFO|WARN" out/worker$i.log | tail -{12 // N}; done; exit $rc"""
        t, F_ = time.time(), Fetch(qn, s, now); n0 = len(frames(qn, s["id"])); F_.start(); rc, out = gpu("run", NAME, job)
        while rc == 124 and "/content/" in out:                  # a long slice: gpu.sh has stopped waiting, the work over there goes on and Fetch brings every frame
            time.sleep(30); j = "/content/" + out.rsplit("/content/", 1)[1].split(".log")[0]; a = exec_there(f"import os; print('ANSWER', open('{j}.rc').read().strip() if os.path.exists('{j}.rc') else 'running')")
            if a and a[0] != "running": rc = int(a[0])
        F_.end.set(); F_.join(); F_.bad = None
        for _ in range(4):                                       # what was finished last
            F_.once()
            if not want - frames(qn, s["id"]): break
        n = len(frames(qn, s["id"])) - n0; left = len(want - frames(qn, s["id"])); say(f"{s['id']}: {n} frames in {time.time() - t:.0f} s with waiting, {left} left; exit {rc}\n" + out[-1500:]); fresh = False
        if F_.bad: say(f"{s['id']} refused: {F_.bad}"); return False
        fails = 0 if n else fails + 1
        if fails > 2: say(f"{s['id']}: three slices without a frame, given up"); return False
    return True


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "run"; qn = opt("quality", "final"); ids = [x for x in opt("shots", "").split(",") if x]; os.makedirs(FS.OUT, exist_ok=True); pick = lambda F: [s for s in F["shots"] if not ids or s["id"] in ids]
    if cmd == "stop":
        q = [f for f in glob.glob(os.path.join(FS.OUT, "queue.*")) if alive(f) and ("GPU_SESSION" not in os.environ or f == PID)]
        for f in q: open(f.replace("queue.", "STOP."), "w").close()
        print("ends after the present slice:", ", ".join(f.split("queue.")[-1] for f in q) or "no queue is running"); return
    if cmd == "redo":
        for i in sys.argv[2].split(","):
            c = claim(qn, i); print(i, "is being rendered, stop that queue first" if c is None else "thrown away"); c and shutil.rmtree(os.path.join(FS.OUT, "raw", qn, i), ignore_errors=True)
        return
    if cmd == "status":
        F = FS.film(); worlds = {}
        for s in pick(F):
            J = [json.load(open(f)) for f in glob.glob(os.path.join(FS.OUT, "raw", qn, s["id"], "f[0-9]*.json"))]; ch = changed(qn, s); c = claim(qn, s["id"]); by = "" if c else "  now on " + open(os.path.join(FS.OUT, "locks", f"{qn}-{s['id']}")).read(); w = why(F, s, qn)
            [worlds.setdefault(j.get("world"), set()).add(s["id"]) for j in J if s["scene"] == "campus"]; print(f"  {s['id']:10s} {len(J):4d}/{s['n']:4d}" + (f"  {sum(j['wall'] for j in J) / len(J):6.1f} s per frame" if J else "") + by + (f"  not ready: {w}" if w and len(J) < s["n"] else "") + (f"  since then changed: {', '.join(ch)}" if ch else ""))
        for i, w in F["missing"].items(): print(f"  {i:10s}          not ready: {w}")
        if len(worlds) > 1: print("  CAREFUL, shots from different worlds:", worlds)
        return
    if alive(PID): sys.exit(f"a queue for {CARD} is running already (pid {alive(PID)})")
    open(PID, "w").write(str(os.getpid())); atexit.register(lambda: os.path.exists(PID) and os.remove(PID)); os.path.exists(STOP) and os.remove(STOP); told, given = {}, set()
    while not os.path.exists(STOP):
        F = FS.film(); rest = [s for s in pick(F) if s["id"] not in given and (wanted(s) - frames(qn, s["id"]) or changed(qn, s))]; got = False
        rest.sort(key=lambda s: s["controller"] != F.get("controller", "c6"))      # what waits for a later controller comes last
        for s in rest:
            ch = changed(qn, s)
            if ch and "--renew" not in sys.argv and "--keep" not in sys.argv:      # never throws work away by itself
                say(f"{s['id']}: {len(frames(qn, s['id']))} frames are here, but {', '.join(ch)} changed since. --renew renders it again, --keep takes them as they are"); given.add(s["id"]); got = True; break
            if ch and "--keep" in sys.argv and not wanted(s) - frames(qn, s["id"]): given.add(s["id"]); got = True; break
            w = why(F, s, qn)
            if w:
                if told.get(s["id"]) != w: say(f"{s['id']} not ready: {w}"); told[s["id"]] = w
                continue
            c = claim(qn, s["id"])
            if c is None: continue
            got = True
            if shot(F, s, qn): say(f"{s['id']} is complete")
            elif not os.path.exists(STOP): given.add(s["id"])
            c.close(); break                                     # and look at the list again
        if not got:
            if not rest or "--wait" not in sys.argv: break
            time.sleep(60)
    F = FS.film(); left = {s["id"]: len(wanted(s) - frames(qn, s["id"])) for s in pick(F)}; left = {i: n for i, n in left.items() if n}; os.path.exists(STOP) and os.remove(STOP); say("all frames are here" if not left else "ends; frames still missing: " + ", ".join(f"{i} {n}" for i, n in left.items()))
    if "--film" in sys.argv and not left: subprocess.run([FPY, os.path.join(HERE, "finish.py"), "film", qn], check=True, cwd=HERE)


if __name__ == "__main__":
    main()
