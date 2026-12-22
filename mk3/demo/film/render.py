"""
Resumable render queue. Every finished frame is kept (out/raw/<quality>/<shot>/f####.json marks it), so the same command continues
after a stop, a crash or a reboot; workers that die are restarted. Then finish.py grades, titles and encodes.

    python3 render.py [--jobs 2] [--threads 2] [--quality final] [--shots a,b] [--no-film] [--keep] [--freeze]      start or resume
                                    --freeze: copy world and robot to out/frozen_<quality>/ and render from the copies (also when resumed)
                                    shots whose robot, world, people, recording or camera changed start again (--keep: they do not)
    python3 render.py status [--quality final]                                                   progress, seconds per frame, ETA
    python3 render.py redo a,b [--quality final]                                                 throw away the frames of shots that changed
    python3 render.py stop                                                                       ask the running queue to stop after its frames

BPY: python with bpy 5; FPY: python with numpy, OpenEXR, opencv-python-headless, pillow, opencolorio (both can be set in the environment).
"""
import atexit
import glob
import json
import os
import shutil
import signal
import subprocess
import sys
import time

import filmspec as FS

HERE = os.path.dirname(os.path.abspath(__file__))
SCR = "/tmp/claude-0/s/525340786753/scratchpad/"
BPY, FPY = os.environ.get("BPY", SCR + "bpyenv/bin/python"), os.environ.get("FPY", SCR + "film/pyenv/bin/python")
STOP, PID = os.path.join(FS.OUT, "STOP"), os.path.join(FS.OUT, "queue.pid")
NEED = 4.5                                   # GB that a worker takes at most; none is started with less than that free


def running():
    """Process id of the queue at work, or None."""
    try: p = int(open(PID).read()); return p if b"render.py" in open(f"/proc/{p}/cmdline", "rb").read() else None
    except (FileNotFoundError, ValueError, ProcessLookupError): return None


def free():
    return next(int(l.split()[1]) for l in open("/proc/meminfo") if l.startswith("MemAvailable")) / 2 ** 20


def opt(n, d): return type(d)(sys.argv[sys.argv.index("--" + n) + 1]) if "--" + n in sys.argv else d


def state(F, qn, ids):
    rows = []
    for s in F["shots"]:
        if ids and s["id"] not in ids: continue
        d = os.path.join(FS.OUT, "raw", qn, s["id"]); W, C = [], []
        for f in glob.glob(d + "/f[0-9]*.json"):
            try: j = json.load(open(f)); W.append(j["wall"]); C.append(j["cpu"])
            except Exception: pass
        rows.append((s, len(W), sum(W), sum(C)))
    return rows


def report(F, qn, ids, jobs, t0=None, n0=0):
    R = state(F, qn, ids); done, total = sum(r[1] for r in R), sum(r[0]["n"] for r in R); line = f"{time.strftime('%H:%M:%S')} {done}/{total}"
    if t0 and done > n0: v = (time.time() - t0) / (done - n0); line += f"  {v:.1f} s per frame, {(total - done) * v / 3600:.2f} h left"
    return line, done, total, R


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "run"; qn, jobs, th = opt("quality", "final"), opt("jobs", 2), opt("threads", 2); ids = [x for x in opt("shots", "").split(",") if x]; F = FS.film(); os.makedirs(FS.OUT, exist_ok=True)
    if cmd == "stop":
        q = running()
        if not q: print("no queue is running"); return
        open(STOP, "w").close(); print(f"stopping queue {q}", flush=True)
        while running() == q: time.sleep(1)
        print("stopped"); return
    if cmd == "redo":
        for i in sys.argv[2].split(","): shutil.rmtree(os.path.join(FS.OUT, "raw", qn, i), ignore_errors=True)
        return
    if cmd == "status":
        line, *_, R = report(F, qn, ids, jobs); print(line)
        for s, n, w, c in R: print(f"  {s['id']:12s} {n:4d}/{s['n']:4d}" + (f"  {c / n:6.1f} core-s per frame, {w / n:5.1f} s in one worker" if n else ""))
        return
    if running(): sys.exit(f"a queue is running already (pid {running()}): python3 render.py stop")          # two would share the frames and need twice the memory
    open(PID, "w").write(str(os.getpid())); atexit.register(lambda: os.path.exists(PID) and os.remove(PID)); signal.signal(signal.SIGTERM, lambda *a: open(STOP, "w").close())
    if os.path.exists(STOP): os.remove(STOP)
    if "--freeze" in sys.argv or os.path.isdir(os.path.join(FS.OUT, f"frozen_{qn}")):            # private copies, so that others can go on working on the scene and the robot
        d = os.path.join(FS.OUT, f"frozen_{qn}"); os.makedirs(d, exist_ok=True)
        if "--freeze" in sys.argv: [shutil.copy2(f, d) for f in (FS.WORLD, os.path.join(FS.ROBOT, "robot.glb"), os.path.join(FS.ROBOT, "robot.json"))]
        FS.WORLD, FS.ROBOT = os.path.join(d, "campus.blend"), d; os.environ.update(CAMPUS=FS.WORLD, ROBOT=d)
    log = open(os.path.join(FS.OUT, f"render_{qn}.log"), "a"); say = lambda *a: (print(*a, flush=True), print(*a, file=log, flush=True)); sel = ",".join(ids) or "all"

    def start(i):
        while free() < NEED and not os.path.exists(STOP): say(f"worker {i} waits for memory: {free():.1f} GB free, {NEED:.0f} needed"); time.sleep(20)
        f = open(os.path.join(FS.OUT, f"worker{i}.log"), "a"); return subprocess.Popen(["choom", "-n", "800", "--", "nice", "-n", str(opt("nice", 10)), BPY, os.path.join(HERE, "blender_film.py"), "--", "worker", sel, "--threads", str(th), "--quality", qn], stdout=f, stderr=f, cwd=HERE,
                                env={**os.environ, "MALLOC_ARENA_MAX": "2", "MALLOC_MMAP_THRESHOLD_": "131072", "MALLOC_TRIM_THRESHOLD_": "131072"})                # gives freed picture buffers back: 0.2 GB
    for l in glob.glob(os.path.join(FS.OUT, "raw", qn, "*", "*.lock")):                          # locks of dead workers
        try: os.kill(int(open(l).read() or 0), 0)
        except (ProcessLookupError, ValueError, OSError): os.path.exists(l) and os.remove(l)
    for s in F["shots"]:                                                                         # the scene, the robot, the recording or the camera changed: render the shot again
        d = os.path.join(FS.OUT, "raw", qn, s["id"]); f = d + "/inputs.json"
        if (not ids or s["id"] in ids) and os.path.exists(f):
            a, b = json.load(open(f)), FS.inputs(s); ch = [k for k in b if a.get(k) != b[k]]
            if ch and "--keep" in sys.argv: say(f"{s['id']}: {', '.join(ch)} changed, frames kept"); json.dump(b, open(f, "w"))
            elif ch: say(f"{s['id']}: {', '.join(ch)} changed, {len(glob.glob(d + '/f*.json'))} frames thrown away"); shutil.rmtree(d)
    P = []
    for i in range(jobs): i and time.sleep(opt("stagger", 60)); P.append(start(i))                       # one after the other: the first must have taken its memory
    t0 = time.time(); _, n0, total, _ = report(F, qn, ids, jobs); last, fails = 0, 0; say(f"{time.strftime('%F %T')} {jobs} x {th} threads, quality {qn}, {n0}/{total} frames there already")
    while True:
        time.sleep(3); line, done, total, R = report(F, qn, ids, jobs, t0, n0)
        if time.time() - last > 60: say(line, " ", next((s["id"] for s, n, *_ in R if n < s["n"]), "")); last = time.time()
        if done >= total: [p.wait() for p in P]; break
        if os.path.exists(STOP): [p.terminate() for p in P]; [p.wait() for p in P]; os.remove(STOP); say("stopped; the same command continues"); return
        for i, p in enumerate(P):
            if p.poll() is not None and done < total:
                if p.returncode == 0 and any(q.poll() is None for q in P): continue            # nothing left for this one
                if p.returncode == 3: [q.terminate() for q in P if q is not p]; say(open(os.path.join(FS.OUT, f"worker{i}.log")).read().strip().splitlines()[-1]); say("stopped: start again to render that shot anew, or with --keep"); sys.exit(3)
                fails += 1; say(f"worker {i} ended with {p.returncode}: restarted (see out/worker{i}.log)")
                if fails > 12: say("too many failures"); sys.exit(1)
                P[i] = start(i)
    say(report(F, qn, ids, jobs, t0, n0)[0])
    if "--no-film" not in sys.argv and not ids: subprocess.run([FPY, os.path.join(HERE, "finish.py"), "film", qn], check=True, cwd=HERE)


if __name__ == "__main__":
    main()
