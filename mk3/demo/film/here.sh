#!/usr/bin/env bash
# One shot of the film on this machine, from a clone, without Colab. Linux, NVIDIA card with 6 GB (or CARD=CPU, slow), 16 GB of memory, 15 GB of disk.
#   bash mk3/demo/film/here.sh <shot> [first:last:step] [final|check|preview|draft]        here.sh kerb 50:51     here.sh kerb ::12 check     here.sh kerb
# Makes what is missing, every step once: Blender, recording, robot, people, town. Then renders what is not there yet (start it again after a stop) and writes
# out/<shot>_<frame>.jpg for one frame, out/<shot>_<quality>.mp4 for more. Shots: film.json. In the film (quality final) goes a shot only after verify.py: see handoff/film.md.
# From outside: THREADS, SIM (a python that has mk3/requirements.txt), MK3_VENV (where Blender goes), CAMPUS (the packed town of the film), WORKSHOP (the same for home, inside, end), ROBOT (folder with robot.glb, robot.json), FALL (its fall.npz).
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"; H=$PWD; M=$(cd ../.. && pwd); s=${1:?shot, for example kerb}; k=${2:-}; q=${3:-final}
say() { echo "[$(date -u +%T)] $*"; }; stop() { echo "MISSING: $*" >&2; exit 1; }
export MK3_VENV=${MK3_VENV:-$HOME/.cache/gyra/blender} FILM_DEVICE=${CARD:-GPU}; B=${BPY:-$MK3_VENV/bin/python}; export BPY=$B FPY=${FPY:-$B}
mkdir -p out ../rec ../world/out
need() {                                                       # the python of simulation and CAD, with these modules
  if [ -z "${SIM:-}" ]; then SIM=python3; [ ! -x "$M/../.venv/bin/python" ] || SIM="$M/../.venv/bin/python"; fi
  "$SIM" -c "import $1" 2>/dev/null && return
  say "python with mk3/requirements.txt, in .venv"; command -v uv >/dev/null || python3 -m pip -q install uv
  [ -x "$M/../.venv/bin/python" ] || uv venv -q -p 3.13 "$M/../.venv"; SIM="$M/../.venv/bin/python"; uv pip install -q --python "$SIM" -r "$M/requirements.txt"; "$SIM" -c "import $1"
}

"$B" -c "import importlib.util as u; assert u.find_spec('bpy')" 2>/dev/null || bash ../cloud/setup.sh python
"$FPY" -c "import cv2, OpenEXR, PyOpenColorIO, PIL" 2>/dev/null || { say "packages for grading"; uv pip install -q --python "$FPY" opencv-python-headless openexr opencolorio pillow; }

r=$("$FPY" - "$s" <<'P'
import json, os, sys
F = json.load(open(os.environ.get("FILM") or "film.json")); q = F.get("robot"); s = next((x for x in F["shots"] + (json.load(open(q["file"]))["shots"] if q else []) if x["id"] == sys.argv[1]), None); s or sys.exit("no such shot in film.json")
print("robot_shots.py" if "show" in s else "blender_film.py", next((r for r in (f"round_{s['id']}", f"{s['rec']}_{s['id']}", s["rec"]) if os.path.exists(f"../rec/{r}.json")), s["rec"]), s["scene"])
P
); prog=${r%% *}; r=${r#* }; rec=${r% *} scene=${r#* }
if [ ! -e "../rec/$rec.json" ]; then
  grep -q "^    $rec=dict(" takes.py || stop "recording $rec comes from the autonomy or the stairs: mk3/handoff/autonomy.md, stairs.md"
  need mujoco,numba; say "recording $rec"; "$SIM" takes.py "$rec"
fi
R=${ROBOT:-$M/out}
if [ ! -s "$R/robot.glb" ]; then
  need cadquery; say "robot from the CAD, 10 minutes on 8 cores"; (cd "$M/.." && "$SIM" mk3/cad/mesh.py | tail -2)
fi
[ -s assets/people.blend ] && [ -s assets/gaits.npz ] || { say "people, 340 MB"; "$B" fetch_people.py; }
O=$M/demo/world/out; if [ "$scene" = studio ]; then given=${WORKSHOP:-}; W=${given:-$O/workshop.blend}; else given=${CAMPUS:-}; W=${given:-$O/campus.blend}; fi
if [ ! -s "$W" ]; then
  [ -z "$given" ] || stop "$given"
  if [ "$scene" = studio ]; then
    say "workshop: scans 1.8 GB, then a few minutes"; uv pip install -q --python "$B" scipy pillow matplotlib shapely mujoco
    (cd ../world; "$B" assets.py; [ -e assets/derived/.done ] || { "$B" prep.py; touch assets/derived/.done; }; "$B" workshop_prep.py; "$B" workshop.py out/workshop.blend) | tail -3
  else say "town: scans 1.8 GB, then about 15 minutes"; BPY= bash ../cloud/setup.sh; fi
fi
export ROBOT=$R; if [ "$scene" = studio ]; then export WORKSHOP=$W; else export CAMPUS=$W; fi
no=$("$FPY" -c "import filmspec as F; print(F.pinned(dict(scene='$scene')) or '')")
if [ -n "$no" ] && [ -z "$given" ] && [ -z "${SCENE:-}" ]; then export SCENE=any; say "a scene built here, not the file in scenes.json: right for looking at, not for the film"; fi
L=${FALL:-$(dirname "$W")/../fall.npz}                         # the loose leaves of that town, written when it is built
if [ "$scene" = campus ] && [ -s "$L" ]; then say "loose leaves that would touch something"; "$FPY" leaves.py "$L" | tail -1; fi

say "$s, $q, ${FILM_DEVICE}: missing frames"
compgen -G "out/raw/$q/$s/f*.exr" >/dev/null || rm -f "out/raw/$q/$s/inputs.json"      # nothing rendered yet: what an earlier try had noted down does not count
"$B" $prog -- worker "$s" --quality "$q" ${k:+--frames "$k"} --threads "${THREADS:-$(nproc)}" 2>&1 | grep -v "^[0-9:.]* *[a-z.]* *| \(INFO\|Read\)" || [ "${PIPESTATUS[0]}" = 0 ]
f=$(ls "out/raw/$q/$s/" | grep -E '^f[0-9]{4}\.exr$' || true); n=$(wc -w <<<"$f"); [ "$n" -gt 0 ] || stop "no frame came out, see the lines above"
if [ "$n" = 1 ]; then f=${f#f}; "$FPY" finish.py frame "$s" "${f%.exr}" "$q"
elif command -v ffmpeg >/dev/null; then SKIP=1 "$FPY" finish.py film "$q" "out/${s}_$q.mp4" "$s"
else for x in $f; do x=${x#f}; "$FPY" finish.py frame "$s" "${x%.exr}" "$q"; done; fi
say "done: $n frames of $s are here"
