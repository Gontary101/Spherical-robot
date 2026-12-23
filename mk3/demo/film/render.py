"""
Resumable render queue on rented graphics cards. Every shot stands alone: any order, any number of machines, one queue per machine.

    [GPU_SESSION=card2] python3 render.py --shots kerb                 one shot (a list a,b also works); the same command continues after a stop, a crash or on a new machine
    [GPU_SESSION=card2] python3 render.py                              takes one ready shot after the other that no other queue has; start it once for each machine
    tools/cards.sh "speed speed2 speed3" [options]                    one queue for each of these machines
                        --quality q | --frames a:b:step | --slice s (a card of its own: 3600 for the film, about 50 frames, so that loading stays under 4 %; the shared one: 1050) | --scene <path of the packed town over there>
                        --studio <path of the workshop over there>, for home, inside, end | --any-scene: drafts from a scene file that is not the one in scenes.json
                        --pack <folder with the packed world, *.tar.*>: sets up a bare machine first (Blender, world); on later calls it finds everything there
                        --renew: frames made of something that has changed since are rendered again | --keep: they stay (without either the queue leaves such a shot alone)
                        --workers n: several Blenders share the card, one prepares its frame while another renders (needs 10 GB of main memory each)
                        --stay: ends only when no other machine has blocks that it could lose (always so for the film)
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
import tarfile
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
BLOCK, AHEAD, POLL, KIND = 24, 3, float(os.environ.get("FILM_POLL", 40)), "?"      # frames in a block; frames for each worker that are still to do when the next block is taken; seconds between two looks at the machine; T4, L4 ...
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


def claim(qn, i, how=fcntl.LOCK_EX):
    """A right that lasts as long as this process lives; None: another queue has it. <shot>: LOCK_EX to throw frames away, LOCK_SH to work on it beside others; <shot>.<block>: to render these frames."""
    os.makedirs(os.path.join(FS.OUT, "locks"), exist_ok=True); f = open(os.path.join(FS.OUT, "locks", f"{qn}-{i}"), "a+")
    try: fcntl.flock(f, how | fcntl.LOCK_NB)
    except BlockingIOError: f.close(); return None
    if how == fcntl.LOCK_EX: f.truncate(0); f.write(f"{CARD} {KIND}"); f.flush()
    return f


def blocks(s):
    """{number: frames}: what a machine takes at a time"""
    o = {}
    for k in sorted(wanted(s)): o.setdefault(k // BLOCK, []).append(k)
    return o


def held(qn, s):
    """{block: machine and card} of the blocks that some queue is rendering"""
    o = {}
    for b in blocks(s):
        f = os.path.join(FS.OUT, "locks", f"{qn}-{s['id']}.{b:02d}")
        if not os.path.exists(f): continue
        with open(f) as h:
            try: fcntl.flock(h, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError: o[b] = h.read()
    return o


def free(qn, s, mine=False):
    """Blocks with missing frames that nobody renders. Two machines on one shot: the first goes on from the front, the other comes from the end."""
    # mine: this queue is at the shot; a file changed meanwhile counts for the next queue, else the shot never ends.
    have, h = set() if not mine and "--renew" in sys.argv and changed(qn, s) else frames(qn, s["id"]), held(qn, s); return [b for b, k in blocks(s).items() if b not in h and set(k) - have]


def other_card(F, qn, s):
    """The kind of card that this shot is being rendered on, if it is not the one here; until T4 and L4 are shown to give the same picture ("mix_cards" in film.json) a shot stays on one."""
    if F.get("mix_cards"): return None
    k = {x.split()[-1] for x in held(qn, s).values()} | {json.load(open(f)).get("gpu", KIND) for f in glob.glob(os.path.join(FS.OUT, "raw", qn, s["id"], "f[0-9]*.json"))[:1]}; return next(iter(k - {KIND}), None)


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
    return ([k for k in now if old.get(k) != now[k]] if old else ["nobody wrote down what they were made of, so perhaps everything has"]) if frames(qn, s["id"]) else []


def send(s):
    """The code goes with git's list of files; recordings and people are too large for git and go when they changed."""
    for _ in range(4):
        rc, o = gpu("sync", NAME)
        if rc == 0 and "SYNCED" in o and "NOT SYNCED" not in o: break
        time.sleep(20)                                           # the line to the machine drops now and then
    else: sys.exit("sync failed: " + o[-400:])
    sent = json.load(open(SENT)) if os.path.exists(SENT) else {}; j = lambda *a: os.path.join(HERE, *a)
    files = {f"rec/{s['rec']}.json": j("..", "rec", s["rec"] + ".json")} | {f"film/assets/{n}": j("assets", n) for n in ("people.blend", "gaits.npz")} | {"../spec.py": j("..", "..", "spec.py"), "film/out/film_now.json": os.environ.get("FILM", j("film.json"))}
    if os.path.realpath(FS.ROBOT) != os.path.realpath(j("..", "..", "out")): files |= {f"../out/{n}": os.path.join(FS.ROBOT, n) for n in ("robot.glb", "robot.json")}      # another build of the robot (ROBOT), for drafts; "sync" brings the one of mk3/out
    if "show" in s: files |= {f"../out/{n}": os.path.join(FS.ROBOT, n) for n in FS.SECTION if os.path.exists(os.path.join(FS.ROBOT, n))}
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

    def __init__(self, qn, s, now, mine):
        super().__init__(daemon=True); self.mine, self.told = mine, None; self.qn, self.s, self.now, self.end, self.bad, self.new = qn, s, now, threading.Event(), None, 0; self.d = os.path.join(FS.OUT, "raw", qn, s["id"]); self.lock = threading.Lock()
        f = os.path.join(FS.OUT, "verified.json"); self.proof = json.load(open(f)).get(s["id"], {}).get("world") if qn == "final" and "--unproven" not in sys.argv and not FS.film().get("test") and os.path.exists(f) else None

    def together(self, ks, t):
        """Three and more frames come in one file: each call takes seconds here, a draft frame is made in two."""
        d = f"{THERE}/film/out/raw/{self.qn}/{self.s['id']}"; tar = f"{d}/fetch.tar"
        with tempfile.NamedTemporaryFile("w", suffix=".py", dir=FS.OUT) as f:
            f.write(f"import glob, os, tarfile\nwith tarfile.open({tar!r}, 'w') as x: [x.add(p, os.path.basename(p)) for k in {ks} for p in glob.glob(f'{d}/f{{k:04d}}*') if p.endswith(('.json', '.exr')) and '.tmp.' not in p]\nprint('ANSWER', os.path.getsize({tar!r}))"); f.flush()
            o = subprocess.run([COLAB, "exec", "-s", CARD, "-f", f.name], capture_output=True, text=True, timeout=90).stdout
        if "ANSWER" not in o: return
        subprocess.run([COLAB, "download", "-s", CARD, tar, f"{t}/fetch.tar"], capture_output=True, timeout=300)
        if os.path.exists(f"{t}/fetch.tar") and os.path.getsize(f"{t}/fetch.tar") == int(o.split("ANSWER", 1)[1].split()[0]):
            with tarfile.open(f"{t}/fetch.tar") as x: x.extractall(f"{t}/in", filter="data")
        os.path.exists(f"{t}/fetch.tar") and os.remove(f"{t}/fetch.tar")

    def load(self, name, to):
        here = os.path.join(os.path.dirname(to), "in", name)
        if os.path.exists(here): os.replace(here, to); return True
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
            new = sorted({int(x) for x in re.findall(r"\bf(\d{4,})\.json", r)} - have)[:24]
            if len(new) > 2:
                try: self.together(new, t)
                except (OSError, ValueError, subprocess.TimeoutExpired, tarfile.TarError): pass      # then one by one
            for k in new:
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

    def more(self):
        """The next block of this shot, before the machine has nothing left to do; the machine learns of it through its file todo."""
        have = frames(self.qn, self.s["id"]); B = blocks(self.s); left = [k for b in self.mine for k in B[b] if k not in have]
        while len(left) <= AHEAD * opt("workers", 1) and not os.path.exists(STOP):
            f = free(self.qn, self.s, True); b = f and (f[0] if min(self.mine, default=0) <= f[0] else f[-1]); c = claim(self.qn, f"{self.s['id']}.{b:02d}") if f else None
            if not f: break
            if c: self.mine[b] = c; left += [k for k in B[b] if k not in have]
        for b in [b for b in self.mine if not set(B[b]) - have]: self.mine.pop(b).close()      # all of it is here
        t = " ".join(map(str, sorted(left))) + ("" if free(self.qn, self.s, True) and not os.path.exists(STOP) else " end"); return t

    def tell(self):
        t = self.more(); new = set(t.split()) - set((self.told or "").split())
        if self.told is not None and not new: return
        with tempfile.NamedTemporaryFile("w", dir=FS.OUT) as f:
            f.write(t); f.flush(); r = subprocess.run([COLAB, "upload", "-s", CARD, f.name, f"{THERE}/film/out/raw/{self.qn}/{self.s['id']}/todo"], capture_output=True, text=True, timeout=100)
            if "Uploaded" in r.stdout + r.stderr: self.told = t

    def run(self):
        while not self.end.wait(POLL):
            try: self.once(); self.tell()
            except (OSError, ValueError, KeyError, subprocess.TimeoutExpired) as e: say("a frame did not come through, next try in 40 s:", repr(e))


def shot(F, s, qn, first):
    """Works on a shot, block after block, as long as there is one that nobody has; first: {block: its right}. True: nothing is left to do here."""
    d = os.path.join(FS.OUT, "raw", qn, s["id"]); f = os.path.join(d, "inputs_here.json"); now = made_of(s); mine = first; B = blocks(s); whole = claim(qn, s["id"])      # whole: nobody else is at this shot
    ch = changed(qn, s) if "--keep" not in sys.argv else []
    if ch and not whole: say(f"{s['id']}: {', '.join(ch)} changed, but another machine is rendering it"); return False
    if ch: say(f"{s['id']}: {', '.join(ch)} changed, starts again"); shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d, exist_ok=True); whole and json.dump(now, open(f, "w")); whole and whole.close(); here = claim(qn, s["id"], fcntl.LOCK_SH)
    if not here or json.load(open(f)) != now and "--keep" not in sys.argv: say(f"{s['id']}: another machine renders it from other files"); return False
    if qn == "final": json.dump({k: json.load(open(p)).get(s[a]) for k, a in (("verified", "id"), ("joints", "rec")) if os.path.exists(p := os.path.join(FS.OUT, k + ".json"))}, open(os.path.join(d, "proof.json"), "w"), indent=1)      # what the checks said about just these files; their sums are in inputs_here.json and with every frame
    send(s); fails = 0; room = s["scene"] == "studio"; scene = opt("studio", "") if room else furnish(opt("pack", "")) if "--pack" in sys.argv else opt("scene", ""); N = opt("workers", 1); left = lambda: {k for b in mine for k in B[b]} - frames(qn, s["id"])
    exec_there(f"""import glob, json, os, shutil
d = '{THERE}/film/out/raw/{qn}/{s['id']}'; now = json.loads({json.dumps(now)!r})
for f in glob.glob(d + '/f[0-9]*.json'):
    if os.path.getsize(f) and json.load(open(f)).get('made_of') != now: shutil.rmtree(d); break
print('ANSWER clean')""")                                       # before anything is fetched: frames of an earlier try may still lie there
    while True:
        F_ = Fetch(qn, s, now, mine); todo = F_.more()
        if not left(): return True
        F_.told = todo; o = f"out/raw/{qn}/{s['id']}"; world = f'export {"WORKSHOP" if room else "CAMPUS"}={scene}' if scene else "true"
        if "--any-scene" in sys.argv and qn != "final": world += "; export SCENE=any"
        job = f"""export PATH={VENV}/bin:$PATH{CACHE}; {world}
cd ../film; mkdir -p {o}; rm -f {o}/*.busy {o}/inputs.json; for k in {" ".join(f"{k:04d}" for k in sorted(left()))}; do [ -s {o}/f$k.json ] || rm -f {o}/f$k.json; done; echo "{todo}" > {o}/todo
export FILM=$PWD/out/film_now.json FILM_DEVICE=GPU FPY=python{' FILM_STATS=1' if '--stats' in sys.argv else ''}; rc=0; P=""
for i in $(seq 0 {N - 1}); do python {'robot_shots.py' if 'show' in s else 'blender_film.py'} -- worker {s['id']} --quality {qn} --threads $(( ($(nproc) + {N - 1}) / {N} )) --seconds {opt("slice", 7200 if qn == "final" and CARD != "speed" else 1050)} --feed > out/worker$i.log 2>&1 & P="$P $!"; done; for p in $P; do wait $p || rc=$?; done
nvidia-smi --query-gpu=name,memory.total --format=csv,noheader; nproc; for i in $(seq 0 {N - 1}); do grep -vE "^Fra:|Saved:|^Time:|^$|INFO|WARN" out/worker$i.log | tail -{12 // N}; done; exit $rc"""
        t = time.time(); F_.start(); rc, out = gpu("run", NAME, job)
        while rc == 124 and "/content/" in out:                  # a long slice: gpu.sh has stopped waiting, the work over there goes on and Fetch brings every frame
            time.sleep(30); j = "/content/" + out.rsplit("/content/", 1)[1].split(".log")[0]; a = exec_there(f"import os; print('ANSWER', open('{j}.rc').read().strip() if os.path.exists('{j}.rc') else 'running')")
            if a and a[0] != "running": rc = int(a[0])
        F_.end.set(); F_.join(); F_.bad = None
        for _ in range(4):                                       # what was finished last
            F_.once()
            if not left(): break
        n = F_.new; say(f"{s['id']}: {n} frames in {time.time() - t:.0f} s with waiting, {len(left())} of its blocks left; exit {rc}\n" + out[-1500:])
        if F_.bad: say(f"{s['id']} refused: {F_.bad}"); return False
        if rc in (3, 97) and not n: exec_there("print('ANSWER here')")      # gone for good? Then this queue ends here, and its blocks are free for the others
        fails = 0 if n else fails + 1
        if fails > 2: say(f"{s['id']}: three slices without a frame, given up"); return False
        if os.path.exists(STOP) and not left(): return False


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
            J = [json.load(open(f)) for f in glob.glob(os.path.join(FS.OUT, "raw", qn, s["id"], "f[0-9]*.json"))]; ch = changed(qn, s); h = held(qn, s); by = "  now on " + ", ".join(f"{m} (frames {', '.join(f'{blocks(s)[b][0]}-{blocks(s)[b][-1]}' for b in h if h[b] == m)})" for m in sorted(set(h.values()))) if h else ""; w = why(F, s, qn)
            [worlds.setdefault(j.get("world"), set()).add(s["id"]) for j in J if s["scene"] == "campus"]; print(f"  {s['id']:10s} {len(J):4d}/{s['n']:4d}" + (f"  {sum(j['wall'] for j in J) / len(J):6.1f} s per frame" if J else "") + by + (f"  not ready: {w}" if w and len(J) < s["n"] else "") + (f"  since then changed: {', '.join(ch)}" if ch else ""))
        for i, w in F["missing"].items(): print(f"  {i:10s}          not ready: {w}")
        if len(worlds) > 1: print("  CAREFUL, shots from different worlds:", worlds)
        return
    if alive(PID): sys.exit(f"a queue for {CARD} is running already (pid {alive(PID)})")
    open(PID, "w").write(str(os.getpid())); atexit.register(lambda: os.path.exists(PID) and os.remove(PID)); os.path.exists(STOP) and os.remove(STOP); told, given = {}, set()
    global KIND
    KIND = exec_there("import subprocess as s; print('ANSWER', s.run('nvidia-smi --query-gpu=name --format=csv,noheader', shell=True, capture_output=True, text=True).stdout.strip() or '-')")[-1]
    while not os.path.exists(STOP):
        F = FS.film(); rest = [s for s in pick(F) if s["id"] not in given and (wanted(s) - frames(qn, s["id"]) or changed(qn, s))]; got = False
        rest.sort(key=lambda s: (s["controller"] != F.get("controller", "c6"), bool(held(qn, s)), -len(free(qn, s)) if held(qn, s) else 0))      # what waits for a later controller comes last; a shot of its own, else the end of the one with most left
        for s in rest:
            ch = changed(qn, s)
            if ch and "--renew" not in sys.argv and "--keep" not in sys.argv:      # never throws work away by itself
                say(f"{s['id']}: {len(frames(qn, s['id']))} frames are here, but {', '.join(ch)} changed since. --renew renders it again, --keep takes them as they are"); given.add(s["id"]); got = True; break
            if ch and "--keep" in sys.argv and not wanted(s) - frames(qn, s["id"]): given.add(s["id"]); got = True; break
            w = why(F, s, qn)
            if w:
                if told.get(s["id"]) != w: say(f"{s['id']} not ready: {w}"); told[s["id"]] = w
                continue
            o = other_card(F, qn, s); b = free(qn, s); b = b and (b[-1] if held(qn, s) else b[0])
            if o:
                if told.get(s["id"]) != o: say(f"{s['id']} is being made on a {o}, this is a {KIND}"); told[s["id"]] = o
                continue
            if b == []: continue
            c = claim(qn, f"{s['id']}.{b:02d}"); got = True
            if c is None: break                                  # another machine was quicker
            mine = {b: c}
            if shot(F, s, qn, mine): say(f"{s['id']} is complete" if not wanted(s) - frames(qn, s["id"]) else f"{s['id']}: the rest is with other machines")
            elif not os.path.exists(STOP): given.add(s["id"])
            if qn != "final" and not wanted(s) - frames(qn, s["id"]): given.add(s["id"])      # a draft is made once per queue, also when somebody goes on working at its files meanwhile
            [c.close() for c in mine.values()]; break            # and look at the list again
        if not got:
            lost = (qn == "final" or "--stay" in sys.argv) and any(held(qn, s) for s in rest)      # another machine may still give its blocks back
            if not rest or not lost and "--wait" not in sys.argv: break
            time.sleep(POLL)
    F = FS.film(); old = {s["id"]: changed(qn, s) for s in pick(F) if "--keep" not in sys.argv}; left = {s["id"]: len(wanted(s) - (set() if old.get(s["id"]) else frames(qn, s["id"]))) for s in pick(F)}; left = {i: n for i, n in left.items() if n}; os.path.exists(STOP) and os.remove(STOP); say("all frames are here" if not left else "ends; frames still missing: " + ", ".join(f"{i} {n}" + (f" (here, but {', '.join(old[i])} changed since)" if old.get(i) else "") for i, n in left.items()))
    if "--film" in sys.argv and not left and (c := claim(qn, "film")): subprocess.run([FPY, os.path.join(HERE, "finish.py"), "film", qn], check=True, cwd=HERE)


if __name__ == "__main__":
    main()
