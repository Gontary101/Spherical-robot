"""Does somebody with nothing but a clone get a picture?  Plays that through in an empty folder of a rented machine, with here.sh and none of Colab's scripts.

    python3 tools/bare_clone.py run [frame, 50] [--robot <folder over there with robot.glb, robot.json>]      without --robot it is made from the CAD (long, no card needed)
    python3 tools/bare_clone.py again [frame] [--robot ..]                                                    after a failure: the present files over the old ones, what was made there stays
    python3 tools/bare_clone.py away                                                                         removes everything of the test over there

What git holds (or would hold after the next commit; without mk3/release and the old robots) goes to /content/bare/clone. Blender, scans and people are fetched beside the
line for the card, only what follows (town, recording, frame) waits in it. The picture comes back to out/bare/kerb.jpg: look at it."""
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__)); FILM = os.path.dirname(HERE); TOP = os.path.normpath(os.path.join(FILM, "..", "..", "..")); sys.path.insert(0, FILM)
args, sys.argv = sys.argv[1:], sys.argv[:1]
os.environ["FILM_NAME"] = "bare"
import render as R  # noqa: E402
from paths import place  # noqa: E402

D, SENT = "/content/bare", "/content/w/bare"
JOB = """set -e
cd {D}/clone
export HOME={D}/home MK3_VENV={D}/env UV_CACHE_DIR={D}/uv UV_PYTHON_INSTALL_DIR={D}/python XDG_CACHE_HOME={D}/cache
unset BPY FPY CAMPUS ROBOT SIM PYTHONPATH FILM
{robot}
if [ "$1" = get ]; then
  bash mk3/demo/cloud/setup.sh python
  (cd mk3/demo/world && "$MK3_VENV/bin/python" assets.py)
  (cd mk3/demo/film && "$MK3_VENV/bin/python" fetch_people.py)
  touch {D}/got
else
  bash mk3/demo/film/here.sh kerb {k}:{k1}
  touch {D}/done
fi
"""


def there(code):
    a = R.exec_there(code)
    return " ".join(a) if a else ""


def away():
    return there(f"import shutil, os; [shutil.rmtree(p, ignore_errors=True) for p in ('{D}', '{SENT}')]; print('ANSWER', 'left' if os.path.exists('{D}') or os.path.exists('{SENT}') else 'empty')")


def send(path, name):
    for _ in range(4):                                           # the machine's command channel is shared and at times does not answer
        r = subprocess.run([os.path.join(FILM, "up.sh"), path, name], capture_output=True, text=True)
        if "UPLOADED" in r.stdout: return
        time.sleep(20)
    sys.exit(f"{name} did not arrive: {(r.stdout + r.stderr)[-300:]}")


def run(k, robot, again=False):
    t0 = time.time(); took = lambda: f"{time.time() - t0:5.0f} s"
    if not again and away() != "empty": sys.exit("the folder over there is not empty")
    with tempfile.TemporaryDirectory() as t:
        names = subprocess.run(["git", "ls-files", "-co", "--exclude-standard", "--", "mk3", "render/fonts", "cad/build"], cwd=TOP, capture_output=True, text=True, check=True).stdout.splitlines()
        names = [n for n in names if not n.startswith("mk3/release/") and os.path.isfile(os.path.join(TOP, n))]; open(f"{t}/list", "w").write("\n".join(names))
        subprocess.run(["tar", "czf", f"{t}/clone.tgz", "-C", TOP, "-T", f"{t}/list"], check=True); open(f"{t}/here.sh", "w").write(JOB.format(D=D, k=k, k1=k + 1, robot=f"export ROBOT={robot}" if robot else ""))
        print(took(), f"{len(names)} files, {os.path.getsize(t + '/clone.tgz') / 1e6:.0f} MB", flush=True); send(f"{t}/clone.tgz", "clone.tgz"); send(f"{t}/here.sh", "here.sh")
    if there(f"import os, subprocess as s; os.makedirs('{D}/clone', exist_ok=True); os.makedirs('{D}/home', exist_ok=True); [os.remove(f) for f in ('{D}/get.rc', '{D}/done') if os.path.exists(f)]; s.run(['tar', 'xzf', '{SENT}/mk3/demo/clone.tgz', '-C', '{D}/clone'], check=True); "
             f"s.Popen('nice -n 19 bash {SENT}/mk3/demo/here.sh get > {D}/get.log 2>&1; echo $? > {D}/get.rc', shell=True, start_new_session=True); print('ANSWER started')") != "started": sys.exit("the downloads did not start")
    for _ in range(120):
        time.sleep(20); a = there(f"import os; print('ANSWER', open('{D}/get.rc').read().strip() if os.path.exists('{D}/get.rc') else 'running', open('{D}/get.log').read().strip().split(chr(10))[-1][:140])")
        if a and not a.startswith("running"): break
    print(took(), "downloads:", a, flush=True)
    if not a.startswith("0 "): sys.exit("FAILED at the downloads")
    r = subprocess.run([place("GPU_SH"), "run", "bare", f"bash {SENT}/mk3/demo/here.sh; test -e {D}/done"], capture_output=True, text=True); print(r.stdout[-3000:], took(), flush=True)
    if r.returncode: sys.exit(f"FAILED ({r.returncode})")
    o = os.path.join(FILM, "out", "bare"); os.makedirs(o, exist_ok=True); f = f"{o}/kerb.jpg"
    subprocess.run([place("COLAB"), "download", "-s", R.CARD, f"{D}/clone/mk3/demo/film/out/kerb_{k:04d}.jpg", f], capture_output=True); print(took(), "WORKS, now look at " + f if os.path.exists(f) else "FAILED, no picture came back")


if __name__ == "__main__":
    if args[:1] == ["away"]: print(away())
    elif args[:1] in (["run"], ["again"]): run(int(args[1]) if len(args) > 1 and args[1].isdigit() else 50, args[args.index("--robot") + 1] if "--robot" in args else "", args[0] == "again")
    else: print(__doc__)
