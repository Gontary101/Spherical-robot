#!/bin/bash
# A controller has come out (its folder is in mk3/autonomy/tools): everything the film needs from it, one command.
#   tools/released.sh c6 [take,take]       for all shots of the film that wait for it and that takes.py can make; the mission (autonomy/play.py) is not made here, its recordings are checked too
# 1. takes with that folder   2. loose leaves against all recordings   3. joints.py: the robot's moving parts against each other over the whole recording, every 4 mm of motion   4. verify.py on every shot of it, every 6th frame, one after the other (about 10 minutes a shot)
# 5. what filmspec.fit still says against each shot at quality final. Log and results: out/released_<controller>.log, out/verified.json. Exit 0: all may be rendered.
# From outside: SIM (python with mk3/requirements.txt), BPY, FPY (paths.py), CAMPUS and WORKSHOP (the files named in scenes.json), FALL (fall.npz of that town).
set -uo pipefail
cd "$(dirname "$0")/.."; c=${1:?controller, for example c6}; mkdir -p out; L=out/released_$c.log; : > $L; SIM=${SIM:-python3}; export BPY=$(python3 paths.py BPY) FPY=$(python3 paths.py FPY) CAMPUS=${CAMPUS:-../world/out/campus.blend} WORKSHOP=${WORKSHOP:-../world/out/workshop.blend}
say() { echo "[$(date -u +%T)] $*" | tee -a $L; }
[ -d "../../autonomy/tools/$c/control" ] || { say "$c is not released: mk3/autonomy/tools/$c/control is missing"; exit 2; }
for f in "$CAMPUS" "$WORKSHOP" "${FALL:=$(dirname "$CAMPUS")/../fall.npz}"; do [ -s "$f" ] || { say "missing: $f"; exit 2; }; done
read -r takes shots < <($FPY - "$c" <<'P'
import re, sys
import filmspec as F
T = re.findall(r"^    (\w+)=dict\(T=", open("takes.py").read(), re.M); S = [s for s in F.film()["shots"] if s["controller"] == sys.argv[1]]
print(",".join(dict.fromkeys(s["rec"] for s in S if s["rec"] in T)) or "-", ",".join(s["id"] for s in S if s["rec"] in T or F.recorded(s)) or "-")
P
); takes=${2:-$takes}; bad=0; say "$c: takes $takes; shots $shots"
if [ "$takes" != - ]; then $SIM takes.py "$takes" 2>&1 | tee -a $L || { say "a take has failed, its shots are not checked"; bad=1; }; fi
$FPY leaves.py "$FALL" 2>&1 | tail -3 | tee -a $L || { say "leaves.py failed"; bad=1; }
recs=$($FPY -c "import sys, filmspec as F; print(*dict.fromkeys(s['rec'] for s in F.film()['shots'] if s['id'] in sys.argv[1].split(',') and F.recorded(s)))" "$shots"); say "the robot's parts against each other, between the pictures too: $recs"
nice -n 12 $SIM joints.py $recs 2>&1 | grep -vE "^ok " | tee -a $L || { say "joints.py: the robot goes through itself"; bad=1; }
for s in ${shots//,/ }; do
  [ "$s" != - ] || continue; say "verify $s"; nice -n 15 $BPY verify.py -- $s --every 6 --json out/verify_$s.json > out/verify_$s.log 2>&1 || bad=1
  grep -E "FAIL|comes down|violations" out/verify_$s.log | cut -c1-200 | tee -a $L
done
$FPY - "$shots" <<'P' | tee -a $L
import sys
import filmspec as F
f = F.film()
for s in f["shots"]:
    if s["id"] in sys.argv[1].split(","): print(f"  {s['id']:9s}", F.fit(s) or "may be rendered")
P
say "$([ $bad = 0 ] && echo 'all checks passed' || echo 'NOT all passed, see above')"; exit $bad
