#!/bin/bash
# A new build of the robot: from the CAD in mk3/cad to the exploded view, proven and as two pictures, in one go and without a hand.
#   tools/new_robot.sh                      everything            GPU_SESSION=<machine> STUDIO=<workshop there>: also the two pictures of the exploded view at 192 samples (without: they are left out, and said so)
#   tools/new_robot.sh ways                 begins at step 2, with the mk3/out/robot.glb that is there; HERE=1: nothing on rented processors (then 4 cores and, for step 3, 8 GB free here: JOBS=2 halves it)
#   LINE=freeze_film                        only on the day of the freeze: the runs are called freeze_film1, 2, 3 and are served first on the rented processors (env/cpu.sh: names that begin with "freeze"); lanes 1 to 4 of cad (1 and 2) and sim (3)
# 1. tools/robot.sh: robot.glb and robot.json; refuses parts without look or body.   2. mk3/out/sequence.json has to be of the same CAD, else cad/sequence.py makes it again, at the same time as step 1
# 3. tools/draw_apart.py write: free ways for all parts and screws, order from sequence.json, then every pair in steps of 1.5 mm, points and triangles; 0 pairs or it ends here
# Beside 3 to 6: tools/robot_section.sh, layout, assembly and their proof for the film's section about the robot (NOSECTION=1: not). Only that goes into the film; 3 to 6 make the two exploded pictures.
# 4. every corner in the picture and above the floor (apart.py); known answers of the contact check   5. verify.py inside: steps too   6. pictures
# Seconds and free disk after every step; QUALITY=check: drafts of the pictures.   Log: out/new_robot.log. Exit 0: every step is good; 1: something is wrong with the robot or its ways; 3: a step broke off, nothing is known (tools/verdict.sh). Afterwards the other shots: tools/released.sh <controller> (contact with the new robot).
set -uo pipefail
{                                                               # read as a whole before it starts: somebody may edit this file while it runs
cd "$(dirname "$0")/.."; F=$PWD; M=$(cd ../.. && pwd); mkdir -p out; L=out/new_robot.log; : > $L; p() { python3 paths.py "$1"; }; C=$(p CPU_SH); export WORKSHOP=${WORKSHOP:-$F/../world/out/workshop.blend}
say() { echo "[$(date -u +%T)] $*" | tee -a $L; }; T0=$SECONDS; now=""; Q=${QUALITY:-measure}
step() { [ -z "$now" ] || echo "   step ${now%%.*}: $((SECONDS - T0)) s; free on this disk $(df -BM --output=avail . | tail -1 | tr -d ' ')" | tee -a $L; now=$1; T0=$SECONDS; say "$1"; }; R=; sect=0; section() { [ -z "$R" ] || { say "the film's section about the robot: waiting for its end"; wait $R; sect=$?; R=; tail -8 out/section.log | tee -a $L; say "   section: exit $sect ($([ $sect = 0 ] && echo good || { [ $sect = 1 ] && echo "something is wrong with it" || echo NOT CHECKED; })), log out/robot_section.log"; }; }
end() { say "STOPPED: $*"; section; exit 1; }; broke() { say "STOPPED, NOT CHECKED: $*"; section; exit 3; }
name() { [ -n "${LINE:-}" ] && echo "$LINE$1" || echo "$2"; }; far() { [ -z "${HERE:-}" ] && [ -x "$C" ]; }
of() { echo "$(sha1sum < $M/out/sequence.json) $(python3 tools/cad_stamp.py stamp sequence)"; }
old() {                                                           # is sequence.json made from another CAD than the one that lies here?
  [ -s $M/out/sequence.json ] && [ "$(cat out/sequence_of 2>/dev/null)" = "$(of)" ] && return 1      # made here (below)
  local c; c=$(python3 -c "import json, sys; print(json.load(open(sys.argv[1]))['commit'])" $M/out/sequence.json 2>/dev/null) && git -C $M cat-file -e "$c^{commit}" 2>/dev/null && git -C $M diff --quiet "$c" -- cad spec.py && return 1; return 0; }
sequence() {
  local t k n; k=$(python3 tools/cad_stamp.py stamp sequence); rm -f out/sequence_of
  if far; then t=$(mktemp -d -p out); mkdir $t/top; (cd $M/.. && git ls-files cad/build | grep -vE '\.(step|stl|png|jpg)$' | tar cf - -T -) | tar xf - -C $t/top; export CPU_SESSION=${CPU_SESSION:-cad}; n=$(name 2 filmseq); "$C" sync $n $F/$t/top | tail -1
    "$C" run $n 4 "T0=\$(date +%s); export GYRA_COMMIT='$(cd $M/cad && python3 -c "import stamp; print(stamp.commit())")'; ln -sfn \$PWD/top/cad cad; cd mk3; rm -f out/sequence.json; /content/venv_cad/bin/python cad/sequence.py 2>&1 | tail -5; test -s out/sequence.json; r=\$?; echo \"   computed \$(( \$(date +%s) - T0 )) s, without the waiting\"; exit \$r" && "$C" get $n mk3/out/sequence.json $t/s.json > /dev/null && [ -s $t/s.json ] && cp $t/s.json $M/out/sequence.json && echo "$(sha1sum < $M/out/sequence.json) $k" > out/sequence_of; rm -rf $t
  else (cd $M/.. && nice -n 10 python3 mk3/cad/sequence.py 2>&1 | tail -5) && echo "$(sha1sum < $M/out/sequence.json) $k" > out/sequence_of; fi; }
if old; then say "2. sequence.json is of another CAD: cad/sequence.py again, beside step 1"; T2=$SECONDS; (sequence; echo "   step 2: $((SECONDS - T2)) s") > out/sequence.log 2>&1 & S=$!; else say "2. sequence.json belongs to this CAD"; S=; fi
if [ "${1:-}" != ways ]; then step "1. robot.glb from mk3/cad"; CPU_NAME=$(name 1 robot) tools/robot.sh ${HERE:+here} 2>&1 | tail -4 | tee -a $L || broke "robot.sh has made no robot"; fi
w=$(python3 tools/cad_stamp.py) || end "$w (without \"ways\" it is made anew)"; say "   $w"
[ -z "$S" ] || { wait $S; tail -6 out/sequence.log | tee -a $L; }; old && say "   sequence.json could not be made again: what GROUPS in draw_apart.py does not know leaves with its nearest neighbour"
[ -n "${NOSECTION:-}" ] || { say "   beside the following steps: tools/robot_section.sh, layout and assembly for the film"; (unset FILM; [ -z "${LINE:-}" ] || export CPU_SESSION=cad; LINE=${LINE:+${LINE}_section} tools/robot_section.sh) > out/section.log 2>&1 & R=$!; }
step "3. ways"
if far; then t=$(mktemp -d -p out); n=$(name 3 filmways); [ -z "${LINE:-}" ] || CPU_SESSION=sim; export CPU_SESSION=${CPU_SESSION:-any}; mkdir $t/rob; cp $M/out/{robot.glb,robot.json,sequence.json} $M/demo/rec/unfold.json $t/rob/; "$C" sync $n $F/$t/rob | tail -1
  KEEP=mk3/demo/film/ways.json "$C" run $n 4 'T0=$(date +%s); pip install -q python-fcl trimesh 2>&1 | tail -1; mkdir -p mk3/demo/rec; cp rob/unfold.json mk3/demo/rec/; cd mk3/demo/film; ROBOT=$PWD/../../../rob JOBS=6 PYTHONUNBUFFERED=1 python3 tools/draw_apart.py write .003; r=$?; echo "   computed $(( $(date +%s) - T0 )) s, without the waiting"; exit $r' 2>&1 | tee -a $L; ok=$?
  [ $ok = 0 ] && "$C" get $n mk3/demo/film/ways.json $t/w.json > /dev/null && [ -s $t/w.json ] && cp $t/w.json ways.json; rm -rf $t
else nice -n 5 python3 -u tools/draw_apart.py write .003 2>&1 | tee -a $L; ok=$?; fi
[ $ok = 0 ] || { [ $ok = 1 ] && grep -q "pairs left" $L && end "parts still go through each other: see above" || broke "step 3, exit $ok (137: memory): run it again with \"ways\""; }
python3 - <<'P' | tee -a $L || end "the proof does not belong to these files"
import json
import filmspec as F
w = F.moves(); p = w["proof"]; good = p["key"] == F.moves_key(w, True) and p["pairs"] == 0 and p["step"] <= .0015; print(f"   {len(w['parts'])} parts, {len(w['screws'])} screws: {p['pairs']} pairs in steps of {1e3 * p['step']:.1f} mm, proof {'belongs to these files' if good else 'is of other files'}"); raise SystemExit(not good)
P
export FILM=$F/tools/film_inside.json      # the exploded view is no shot of the film
step "4. in the picture, above the floor"; python3 apart.py 2>&1 | tail -4 | tee -a $L; ok=$?; [ $ok = 0 ] || { [ $ok = 1 ] && end "apart.py: see above" || broke "apart.py, exit $ok"; }
step "5. verify.py inside"; nice -n 15 $(p BPY) verify.py -- inside > out/verify_inside.log 2>&1; ok=$?; grep -E "FAIL|WRONG|violations|NOT CHECKED" out/verify_inside.log | tail -8 | tee -a $L; [ $ok = 0 ] || { [ $ok = 1 ] && end "verify.py: out/verify_inside.log" || broke "verify.py, exit $ok: out/verify_inside.log"; }
if [ -n "${GPU_SESSION:-}" ] && [ -n "${STUDIO:-}" ]; then
  step "6. two pictures on $GPU_SESSION"; python3 render.py --quality $Q --shots inside --frames 167:168 --studio "$STUDIO" --any-scene --renew 2>&1 | tail -2 | tee -a $L
  FILM=$F/tools/film_inside_close.json FILM_NAME=film_close python3 render.py --quality $Q --shots inside_close --frames 167:168 --studio "$STUDIO" --any-scene --renew 2>&1 | tail -2 | tee -a $L
  P=$(p FPY); $P finish.py frame inside 167 $Q | tee -a $L; FILM=$F/tools/film_inside_close.json $P finish.py frame inside_close 167 $Q | tee -a $L; ls -la out/inside*_167.jpg | tee -a $L
else step "6. no pictures: GPU_SESSION and STUDIO are not given"; fi
step "exploded view good"; section; say "$([ $sect = 0 ] && echo "all good" || echo "NOT all good: the section, see above")"; exit $sect
}
