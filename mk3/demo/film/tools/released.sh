#!/bin/bash
# A controller has come out (its folder is in mk3/autonomy/tools): everything the film needs from it, one command.
#   tools/released.sh c6 [take,take]       for all shots of the film that wait for it and that takes.py can make; "-" instead: no takes. The mission (autonomy/play.py) is not made here, its recordings are checked too; not the section about the robot (tools/new_robot.sh)
# 1. takes with that folder   2. loose leaves against all recordings   3. joints.py: the robot's moving parts against each other over the whole recording, every 4 mm of motion   4. verify.py on every shot of it, every frame, one shot at a time
# 5. what the release, leaf and geometric checks still report against each shot at quality final. Log and results: out/released_<controller>.log, out/verified.json. Exit 0: every check passed; 1: something found; 3: a check broke off, NOT CHECKED (tools/verdict.sh).
#    FAR=cad (or sim, speed): verify.py on that rented machine instead, FAR_SHOTS (3) shots at a time with 2 cores each (tools/verify_far.sh)
# From outside: SIM (python with mk3/requirements.txt), BPY, FPY (paths.py), CAMPUS and WORKSHOP (the files named in scenes.json), FALL (fall.npz of that town).
set -uo pipefail
{                                                               # read as a whole before it starts: somebody may edit this file while it runs
cd "$(dirname "$0")/.."; . tools/verdict.sh; c=${1:?controller, for example c6}; mkdir -p out; L=out/released_$c.log; : > $L; SIM=${SIM:-python3}; export BPY=$(python3 paths.py BPY) FPY=$(python3 paths.py FPY) CAMPUS=${CAMPUS:-../world/out/campus.blend} WORKSHOP=${WORKSHOP:-../world/out/workshop.blend}
say() { echo "[$(date -u +%T)] $*" | tee -a $L; }; judge() { verdict "$1" "$2" > out/verdict.txt; say "   $(cat out/verdict.txt)"; }      # not in a pipe: RESULT would be lost
[ -d "../../autonomy/tools/$c/control" ] || { say "$c is not released: mk3/autonomy/tools/$c/control is missing"; exit 2; }
for f in "$CAMPUS" "$WORKSHOP" "${FALL:=$(dirname "$CAMPUS")/../fall.npz}"; do [ -s "$f" ] || { say "missing: $f"; exit 2; }; done
takes=${2:-$($FPY - "$c" <<'P'
import json, os, re, sys
T = re.findall(r"^    (\w+)=dict\(T=", open("takes.py").read(), re.M); F = json.load(open(os.environ.get("FILM") or "film.json")); no = {s.get("instead_of", s["id"]) for s in F["shots"] if F.get("choice", {}).get(s.get("instead_of", s["id"]), s["id"]) != s["id"]}
print(",".join(dict.fromkeys(s["rec"] for s in F["shots"] if s.get("controller", F.get("controller")) == sys.argv[1] and s["rec"] in T and s["id"] not in no)) or "-")
P
)}; [ -n "$takes" ] || { say "NOT CHECKED: the list of takes could not be made"; exit 3; }; say "$c: takes $takes"
if [ "$takes" != - ]; then $SIM takes.py "$takes" 2>&1 | tee -a $L || { say "a take has failed or broke off: see above"; RESULT=1; }; fi
shots=$($FPY - "$c" <<'P'
import sys
import filmspec as F
f = F.film(); print(",".join(s["id"] for s in f["shots"] if s["controller"] == sys.argv[1] and F.recorded(s) and "show" not in s) or "-"); print("   without a recording:", "; ".join(f"{k}: {v}" for k, v in f["missing"].items()) or "none", file=sys.stderr)
P
); [ -n "$shots" ] || { say "NOT CHECKED: the list of shots could not be made"; exit 3; }; say "$c: shots $shots"; [ "$shots" != - ] || { say "NOT CHECKED: no shot of $c has a recording"; exit 3; }
$FPY leaves.py "$FALL" 2>&1 | tail -3 | tee -a $L; judge ${PIPESTATUS[0]} "leaves"
recs=$($FPY -c "import sys, filmspec as F; print(*dict.fromkeys(s['rec'] for s in F.film()['shots'] if s['id'] in sys.argv[1].split(',') and F.recorded(s)))" "$shots"); say "the robot's parts against each other, between the pictures too: $recs"
nice -n 12 $SIM joints.py $recs 2>&1 | grep -vE "^ok " | tee -a $L; judge ${PIPESTATUS[0]} "the robot against itself"
if [ -n "${FAR:-}" ] && [ "$shots" != - ]; then
  while read -r three; do say "verify $three on $FAR"; CPU_SESSION=$FAR WARM=${warm:-} tools/verify_far.sh $three 1 < /dev/null > out/far.txt 2>&1; r=$?; grep -vE "colab|SYNCED|UPLOADED" out/far.txt | tee -a $L; judge $r "$three"; warm=1; done < <(tr ',' '\n' <<<"$shots" | xargs -n ${FAR_SHOTS:-3} | tr ' ' ',')
else for s in ${shots//,/ }; do
  [ "$s" != - ] || continue; say "verify $s"; nice -n 15 $BPY verify.py -- $s --every 1 --json out/verify_$s.json > out/verify_$s.log 2>&1; judge $? "$s"
  grep -E "FAIL|comes down|violations|NOT CHECKED" out/verify_$s.log | cut -c1-200 | tee -a $L
done; fi
$FPY - "$shots" <<'P' | tee -a $L
import sys
import filmspec as F
f = F.film()
refused = False
for s in f["shots"]:
    if s["id"] in sys.argv[1].split(","):
        reason = F.fit(s) or F.leaves(s) or F.proven(s)
        print(f"  {s['id']:9s}", reason or "may be rendered")
        refused |= bool(reason)
sys.exit(int(refused))
P
judge ${PIPESTATUS[0]} "film eligibility"
case $RESULT in 0) say "all checks passed";; 1) say "NOT all passed, see above";; *) say "NOTHING FOUND, BUT NOT EVERYTHING CHECKED, see above";; esac; exit $RESULT
}
