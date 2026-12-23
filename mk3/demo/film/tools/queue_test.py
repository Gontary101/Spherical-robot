"""render.py with rented machines that are only folders here: three queues on one list, one machine vanishes while it works. No card, no Blender, 5 minutes.
    python3 tools/queue_test.py [folder]       needs recordings of the shots; works in a copy, touches no real frames
Checks: every frame is here once and whole, the lost machine's block was taken by another, a shot was loaded about once per machine, no shot has two kinds of card."""
import ast
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); D = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="queue_test_"); M = os.path.join(D, "machines"); SHOTS = "push,ramp,end"
CARDS = dict(speed="Tesla T4", speed2="Tesla T4", speed3="NVIDIA L4"); LOST = "speed2"; COPY = os.path.join(D, "mk3", "demo", "film")
if os.path.exists(D) and os.listdir(D) and not os.path.isdir(M): sys.exit(f"{D} is not empty and not from this test")
shutil.rmtree(D, ignore_errors=True)
for a, b in ((HERE, COPY), (os.path.join(HERE, "..", "rec"), os.path.join(D, "mk3", "demo", "rec")), (os.path.join(HERE, "..", "..", "out"), os.path.join(D, "mk3", "out"))): shutil.copytree(a, b, ignore=shutil.ignore_patterns("out" if a == HERE else "-", "__pycache__", "*.step", "*.stl", "release"), symlinks=True)
for n in ("spec.py", "sim", "autonomy"): os.symlink(os.path.realpath(os.path.join(HERE, "..", "..", n)), os.path.join(D, "mk3", n))
os.symlink(os.path.realpath(os.path.join(HERE, "..", "world")), os.path.join(D, "mk3", "demo", "world")); os.makedirs(os.path.join(COPY, "out"))
[shutil.copy(f, os.path.join(COPY, "out")) for f in glob.glob(os.path.join(HERE, "out", "*.json"))]

feed = next(ast.unparse(n) for n in ast.parse(open(os.path.join(HERE, "blender_film.py")).read()).body if isinstance(n, ast.FunctionDef) and n.name == "feed")
WORKER = f'''#!{sys.executable}
import json, os, sys, time
sys.path[:0] = [{COPY!r}]
import filmspec as FS
{feed}
a = sys.argv; s = FS.shot(FS.film(), a[a.index("worker") + 1]); q = a[a.index("--quality") + 1]; d = "out/raw/" + q + "/" + s["id"]; print("LOAD", flush=True); time.sleep(2); root = os.environ["MACHINE"]; open(root + "/loads", "a").write(s["id"] + "\\n")
n = FS.inputs(s)
for k in feed(d, 60):
    time.sleep(.25); f = f"{{d}}/f{{k:04d}}"; open(f + ".exr", "wb").write(os.urandom(2000))
    json.dump(dict(wall=.25, bytes=2000, world="w", scene=n["world"], gpu=os.environ["KIND"], made_of={{x: v for x, v in n.items() if x != "world"}}), open(f + ".part", "w")); os.replace(f + ".part", f + ".json"); open(root + "/made", "a").write(f"{{s['id']}} {{k}}\\n")
'''
COLAB = f'''#!{sys.executable}
import os, shutil, subprocess, sys
a = sys.argv[1:]; i = a.index("-s"); s = a[i + 1]; r = {M!r} + "/" + s; x = [v for v in a[1:i] + a[i + 2:] if v != "-f"]; there = lambda p: p.replace("/content", r + "/content")
if os.path.exists(r + "/lost"): sys.exit("no such session")
if a[0] == "exec": sys.exit(subprocess.run([sys.executable, "-c", there(open(x[0]).read())], env=os.environ | dict(PATH=r + "/bin:" + os.environ["PATH"])).returncode)
if a[0] == "ls": print(*(os.listdir(there(x[0])) if os.path.isdir(there(x[0])) else []), sep="\\n")
if a[0] == "download" and os.path.exists(there(x[0])): shutil.copy(there(x[0]), x[1])
if a[0] == "upload": os.makedirs(os.path.dirname(there(x[1])), exist_ok=True); shutil.copy(x[0], there(x[1])); print("Uploaded")
'''
GPU = f'''#!/bin/bash
r={M}/$GPU_SESSION; [ -e $r/lost ] && exit 3
[ $1 = sync ] && {{ mkdir -p $r/content/w/$2/mk3/demo/film/out $r/content/w/$2/mk3/demo/world; echo SYNCED; exit; }}
c=${{3//\\/content/$r\\/content}}; cd $r/content/w/$2/mk3/demo/world; export PATH=$r/bin:$PATH MACHINE=$r KIND=$(cat $r/kind); setsid bash -c "$c" & p=$!
while kill -0 $p 2>/dev/null; do sleep .5; [ -e $r/lost ] && {{ kill -- -$p; exit 3; }}; done; wait $p
'''


def script(p, t): os.makedirs(os.path.dirname(p), exist_ok=True); open(p, "w").write(t); os.chmod(p, 0o755)


script(f"{D}/colab", COLAB); script(f"{D}/gpu.sh", GPU)
for m, k in CARDS.items():
    script(f"{M}/{m}/content/bpyenv/bin/python", WORKER); script(f"{M}/{m}/bin/nvidia-smi", f"#!/bin/bash\necho {k}\n"); open(f"{M}/{m}/kind", "w").write(k.split()[-1])
env = os.environ | dict(COLAB=f"{D}/colab", GPU_SH=f"{D}/gpu.sh", FILM_POLL="2"); [env.pop(k, None) for k in ("FILM_NAME", "FILM")]; t0 = time.time()
Q = {m: subprocess.Popen([sys.executable, "render.py", "--quality", "preview", "--shots", SHOTS, "--slice", "600", "--stay"], cwd=COPY, env=env | dict(GPU_SESSION=m), stdout=open(f"{D}/{m}.log", "w"), stderr=subprocess.STDOUT) for m in CARDS}
while time.time() - t0 < 200 and not (os.path.exists(f"{M}/{LOST}/made") and len(open(f"{M}/{LOST}/made").readlines()) > 30): time.sleep(1)
print(subprocess.run([sys.executable, "render.py", "status", "--quality", "preview", "--shots", SHOTS], cwd=COPY, env=env, capture_output=True, text=True).stdout); open(f"{M}/{LOST}/lost", "w").close(); print(f"{time.time() - t0:.0f} s: {LOST} is gone", flush=True)
[q.wait(600) for m, q in Q.items()]
sys.path[:0] = [COPY]
import filmspec as FS
F, bad = FS.film(), []; made = {m: open(f"{M}/{m}/made").read().split("\n")[:-1] if os.path.exists(f"{M}/{m}/made") else [] for m in CARDS}; every = [x for v in made.values() for x in v]
for i in SHOTS.split(","):
    n = FS.shot(F, i)["n"]; p = f"{COPY}/out/raw/preview/{i}/f"; J = {k: json.load(open(f"{p}{k:04d}.json")) for k in range(n) if os.path.exists(f"{p}{k:04d}.json")}; whole = [k for k in J if os.path.getsize(f"{p}{k:04d}.exr") == J[k]["bytes"]]; kinds = {j["gpu"] for j in J.values()}
    print(f"  {i}: {len(whole)} of {n} frames, card {kinds}, by " + ", ".join(f"{m} {sum(x.startswith(i + ' ') for x in v)}" for m, v in made.items())); len(whole) == n or bad.append(f"{i} is not complete"); len(kinds) == 1 or bad.append(f"{i} has two kinds of card")
twice = len(every) - len(set(every)); loads = {m: open(f"{M}/{m}/loads").read().split() for m in CARDS if os.path.exists(f"{M}/{m}/loads")}; print(f"  {twice} frames made twice (the lost machine's); loaded: {loads}; {time.time() - t0:.0f} s"); twice > 24 and bad.append("more than a block was lost")
[len(v) > len(set(v)) + 1 and bad.append(f"{m} loaded a shot again and again") for m, v in loads.items()]
print("\n".join(bad) or f"all passed ({D})"); sys.exit(1 if bad else 0)
