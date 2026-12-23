#!/bin/bash
# A new build of the robot: from the CAD in mk3/cad to everything the film has to know about it, in one go and without a hand.
#   CAMPUS=<town> WORKSHOP=<workshop> FALL=<fall.npz of that town> tools/new_robot.sh [controller, c6]
#   LINE=freeze_film                        only on the day of the freeze: its runs are served first on the rented processors (names that begin with "freeze")
#   FAR=<machine>, FAR_SHOTS=<n>            the contact check there (tools/released.sh); CPU_SESSION=<machine>: the section about the robot; HERE=1: nothing on rented processors
#   KEEP_ROBOT=1                            the mk3/out/robot.glb, parts.json, sequence.json that are there are taken as they are
# 1. tools/robot_section.sh new: robot.glb, list of parts and sequence of one CAD; then layout, assembly, proof of every pair, camera: the section of the film, and the owner's exploded pictures come from the same plan
# 2. beside it, as soon as robot.glb is there: tools/released.sh without new takes: the robot against itself, contact with world, things and people, steps, of every shot that has a recording
# 3. verify.py on the other shots of the section (what moves in them)
# Log: out/new_robot.log, out/robot_section.log, out/released_<controller>.log. Exit 0: everything is good; 1: something is wrong; 3: a check broke off, nothing is known (tools/verdict.sh)
set -uo pipefail
{                                                               # read as a whole before it starts: somebody may edit this file while it runs
cd "$(dirname "$0")/.."; . tools/verdict.sh; c=${1:-c6}; mkdir -p out; L=out/new_robot.log; : > $L; T0=$SECONDS; LINE=${LINE:-}
say() { echo "[$(date -u +%T)] $*" | tee -a $L; }; judge() { verdict "$1" "$2" > out/verdict_new.txt; say "   $(cat out/verdict_new.txt), $((SECONDS - T0)) s since the start"; }
for f in "${CAMPUS:?the town named in scenes.json}" "${WORKSHOP:?the workshop named in scenes.json}" "${FALL:?fall.npz of that town}"; do [ -s "$f" ] || { say "missing: $f"; exit 3; }; done
say "1. the robot from mk3/cad and the section about it"; rm -f out/robot_section.log; setsid tools/robot_section.sh $([ -n "${KEEP_ROBOT:-}" ] && echo plan || echo new) > out/section.log 2>&1 & R=$!
until grep -q '\] 2\. layout' out/robot_section.log 2>/dev/null; do kill -0 $R 2>/dev/null || { wait $R; judge $? "the section has ended before there was a robot: out/robot_section.log"; [ $RESULT != 0 ] || RESULT=3; exit $RESULT; }; sleep 3; done
say "2. robot.glb is there after $((SECONDS - T0)) s, free on this disk $(df -BM --output=avail . | tail -1 | tr -d ' '): every shot against it"
FAR_NAME=${LINE:+${LINE}_ver} tools/released.sh "$c" - > out/new_released.log 2>&1; r=$?; grep -E "VIOLATIONS|NOT CHECKED|FAIL|: clean" out/new_released.log | cut -c1-200 | tee -a $L; judge $r "contact and joints"
wait $R; r=$?; tail -6 out/robot_section.log | cut -c1-300 | tee -a $L; judge $r "the section about the robot"
if [ $r = 0 ]; then
  say "3. the other shots of the section: every part that moves in them"; s=$($(python3 paths.py FPY) -c "import filmspec as F; print(','.join(s['id'] for s in F.film()['shots'] if 'show' in s and not {'layout', 'build'} & set(s['show'])))")
  nice -n 15 $(python3 paths.py BPY) verify.py -- "${s:?}" --every 6 --json out/verify_section2.json > out/verify_section2.log 2>&1; r=$?; grep -E "FAIL|violations|NOT CHECKED" out/verify_section2.log | cut -c1-200 | tail -8 | tee -a $L; judge $r "$s"
fi
case $RESULT in 0) say "all good";; 1) say "NOT all good, see above";; *) say "NOTHING FOUND, BUT NOT EVERYTHING CHECKED, see above";; esac; exit $RESULT
}
