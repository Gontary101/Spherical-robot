#!/bin/bash
# The section about the robot after a new build of the CAD: list of parts, layout on the floor, plan of the assembly, its proof, its camera, in one go and without a hand.
#   tools/robot_section.sh new              everything from the CAD that is here: robot, list of parts and sequence in one run, then the rest. For the day of the freeze
#   tools/robot_section.sh                  needs mk3/out/robot.glb, robot.json (tools/robot.sh) and sequence.json of the same CAD (cad/sequence.py); tools/new_robot.sh makes them and then calls this
#   tools/robot_section.sh plan             begins at step 2, with the mk3/out/parts.json that is there
#   BEGIN=3 tools/robot_section.sh plan     begins at step 3, with the layout that is there
#   ROBOT=<folder>                          other files than those in mk3/out (then nothing in the repository changes but the camera of the assembly; CUT=<list of shots>: that one instead of tools/film_robot.json)
#   HERE=1: nothing on rented processors    CORES=<n> (4) for the proof       LINE=freeze_film: as in new_robot.sh    PARTS=<n> (1): the proof as so many jobs of CORES processors at the same time
#   CPU_SESSION=<machine>, PROOF_ON=<machine>: where the steps run, where the proof runs if elsewhere (PROOF_CARD=1: in the lanes for a waiting graphics card)
# robot_of.json holds the checksums of the CAD and of the four files made from it (tools/robot_of.py). They are compared before step 2 and at the end; the script stops when a file is not from the same run or the CAD has changed meanwhile.
# 1. robot_parts.py: which screw is which, joints, links, cables, masses                          2. robot_layout.py: everything on the floor: complete, stable, touching, nothing in anything else
# 3. robot_build.py: a way for every piece, with the order from sequence.json   4. robot_build.py check 1.5: every pair in steps of 1.5 mm; deeper than 0.3 mm counts as a fault, less is listed. Faults: another way (mend), once;
#    what then still goes through something comes in joined to its neighbour (join: joined.json), and 2 to 4 once more
# 5. robot_cut.py: seconds and camera of the assembly, written into the list of shots             6. verify.py r_parts, r_assembly: do the proofs belong to these files
# Seconds after every step. Log: out/robot_section.log. Exit 0: every step is good; 1: something is wrong with the robot, the layout or the ways; 3: a step broke off, nothing is known
set -uo pipefail
{                                                               # read as a whole before it starts: somebody may edit this file while it runs
cd "$(dirname "$0")/.."; F=$PWD; M=$(cd ../.. && pwd); mkdir -p out; L=out/robot_section.log; : > $L; C=$(python3 paths.py CPU_SH); export ROBOT=$(cd "${ROBOT:-$M/out}" && pwd) || exit 3; export FILM=${CUT:-$F/tools/film_robot.json}; now=""; T0=$SECONDS; T=$SECONDS
say() { echo "[$(date -u +%T)] $*" | tee -a $L; }; took() { [ -z "$now" ] || echo "   step $now: $((SECONDS - T0)) s" | tee -a $L; }; step() { took; now=${1%%.*}; T0=$SECONDS; say "$1"; }
end() { took; say "STOPPED: $*"; exit 1; }; broke() { took; say "NOT CHECKED: $*"; exit 3; }; far() { [ -z "${HERE:-}" ] && [ -x "$C" ]; }; verdict() { [ $1 = 0 ] || { [ $1 = 1 ] && end "$2: see above" || broke "$2, exit $1 (137: memory)"; }; }
# (step 2 always runs here: it takes a minute on one core, a free lane is seldom found faster)
job() {                                                           # job <name> <cores> <files it brings back> <command>: on the rented processors, or here. ROBOT is set for the command in both cases; its last lines go to the log
  local n=${LINE:+$LINE$1} k=$2 back=$3 t e f; n=${n:-section$1}
  if ! far; then nice -n 5 bash -c "$4" > out/section_$1.log 2>&1; e=$?; tail -${TAIL:-4} out/section_$1.log | cut -c1-2500 | tee -a $L; return $e; fi
  t=$(mktemp -d -p out); mkdir $t/rob; for f in robot.glb robot.json sequence.json parts.json robot_of.json robot_layout.json robot_build.json order.json robot_proof.json joined.json; do [ -f $ROBOT/$f ] && cp $ROBOT/$f $t/rob/; done
  [ -z "${CADTOO:-}" ] || { mkdir $t/top; (cd $M/.. && git ls-files cad/build | grep -vE '\.(step|stl|png|jpg)$' | tar cf - -T -) | tar xf - -C $t/top; }
  export CPU_SESSION=${CPU_SESSION:-any}; "$C" sync $n $PWD/$t/rob ${CADTOO:+$PWD/$t/top} | tail -1; "$C" run $n $k "[ -d top ] && ln -sfn \$PWD/top/cad cad; export ROBOT=\$PWD/rob; python3 -c 'import fcl, trimesh' 2>/dev/null || pip install -q python-fcl trimesh 2>&1 | tail -1; cd mk3/demo/film; T0=\$(date +%s); { $4; } > \$ROBOT/log 2>&1; r=\$?; tail -${TAIL:-4} \$ROBOT/log | cut -c1-2500; echo \"   computed \$(( \$(date +%s) - T0 )) s, without the waiting\"; exit \$r" 2>&1 | tee -a $L; e=$?
  for f in $back; do "$C" get $n rob/$f $t/$f > /dev/null && [ -s $t/$f ] && cp $t/$f $ROBOT/$f || { [ $e != 0 ] || e=3; }; done; rm -rf $t; return $e; }
same() { local e; python3 tools/robot_of.py "$@" 2>&1 | tail -2 | tee -a $L; e=$?; [ $e = 0 ] || { [ $e = 1 ] && end "the files do not belong together" || broke "robot_of.py, exit $e"; }; }; far && P=/content/venv_cad/bin/python || P=python3
case "${1:-}" in
new)
  step "1. robot, list of parts and sequence from mk3/cad, in one run"; N=$(mktemp -d -p out); K=$ROBOT; ROBOT=$F/$N                          # the old files stay until the new ones are complete
  CADTOO=1 TAIL=8 job 1 2 "robot.glb robot.json parts.json sequence.json robot_of.json" "export CAD_STAMP=\$(python3 tools/cad_stamp.py stamp); q=\$(python3 tools/cad_stamp.py stamp sequence); rm -f ../../out/sequence.json; ($P ../../cad/sequence.py > \$ROBOT/sequence.log 2>&1; echo \"   sequence.py: exit \$?, \$(tail -n 2 \$ROBOT/sequence.log | tr '\n' ' ')\") & $P tools/robot_parts.py \$ROBOT; r=\$?; wait; cp ../../out/sequence.json \$ROBOT/ && [ \$r = 0 ] && python3 tools/cad_stamp.py write \$ROBOT/robot.json && python3 tools/robot_of.py write \$ROBOT \$CAD_STAMP \$q"; e=$?
  [ $e = 0 ] || { ROBOT=$K; broke "no robot, list of parts or sequence, exit $e (137: memory)"; }; same check $ROBOT
  python3 -c "import json, sys; N = json.load(open(sys.argv[1] + '/robot.json'))['nodes']; bad = [n for n, d in N.items() if not d.get('look') or not d.get('body')]; sys.exit(f'without look or body: {bad[:8]}' if bad or len(N) < 300 else 0)" $ROBOT 2>&1 | tee -a $L || end "the new robot is not taken"
  mkdir -p out/robot_old; for f in robot.glb robot.json parts.json sequence.json robot_of.json; do [ ! -f $K/$f ] || cp $K/$f out/robot_old/; mv $ROBOT/$f $K/$f; done; rm -rf $ROBOT; ROBOT=$K;;
plan) [ -s $ROBOT/robot_of.json ] && same check $ROBOT || say "   no robot_of.json in $ROBOT: whether robot.glb, parts.json and sequence.json are of one CAD is NOT known";;
*)
  [ -s $ROBOT/robot.glb ] && [ -s $ROBOT/sequence.json ] || broke "robot.glb or sequence.json is missing in $ROBOT"
  step "1. list of parts from mk3/cad"; CADTOO=1 job 1 2 parts.json "$P tools/robot_parts.py \$ROBOT"; e=$?; [ $e = 0 ] || broke "robot_parts.py, exit $e (137: memory)"; same gather $ROBOT;;
esac
[ -s $ROBOT/robot.glb ] && [ -s $ROBOT/sequence.json ] && [ -s $ROBOT/parts.json ] || broke "robot.glb, parts.json or sequence.json is missing in $ROBOT"
proof() (                                                         # every pair: as one job, or as PARTS jobs at the same time
  [ -z "${PROOF_ON:-}" ] || export CPU_SESSION=$PROOF_ON CPU_CARD=${PROOF_CARD:-${CPU_CARD:-}}
  local c=${CORES:-4} n=${PARTS:-1} k e=0 p=""; [ $n -gt 1 ] || { job 4 $c robot_proof.json "python3 -u tools/robot_build.py check 1.5 $c"; return; }
  for k in $(seq 0 $((n - 1))); do rm -f $ROBOT/proof_${k}of$n.json; (TAIL=2 job 4p$k $c proof_${k}of$n.json "python3 -u tools/robot_build.py check 1.5 $c $k $n") & p="$p $!"; done
  for k in $p; do wait $k || e=3; done; [ $e = 0 ] || return 3
  nice -n 5 python3 tools/robot_build.py total 1.5 $n > out/section_4.log 2>&1; e=$?; tail -${TAIL:-4} out/section_4.log | cut -c1-900 | tee -a $L; rm -f $ROBOT/proof_*of$n.json; return $e; )
known() { [ $1 = 0 ] || [ $1 = 1 ] || broke "$2, exit $1 (137: memory)"; }      # 1 is no end here: the proof decides
[ "${1:-}" = plan ] || rm -f $ROBOT/joined.json                   # a new build begins with every piece by itself
for i in 1 2; do                                                  # the second time with what could not come in cleanly already joined to its neighbour
  [ $i = 1 ] && [ "${BEGIN:-2}" = 3 ] && [ -s $ROBOT/robot_layout.json ] || { step "2. layout on the floor, time $i"; TAIL=3 HERE=1 job 2 2 "robot_layout.json robot_proof.json" "python3 tools/robot_layout.py draw"; verdict $? robot_layout.py; }
  step "3. a way for every piece, time $i"; job 3 2 "robot_build.json order.json" "python3 -u tools/robot_build.py"; known $? robot_build.py
  step "4. every pair in steps of 1.5 mm, time $i"; TAIL=70 proof; e=$?; known $e "robot_build.py check"; [ $e = 1 ] || break
  step "4. another way for what goes through something, time $i"; job 5 2 robot_build.json "python3 -u tools/robot_build.py mend"; known $? "robot_build.py mend"
  step "4. every pair again, time $i"; TAIL=70 proof; e=$?; known $e "robot_build.py check"; [ $e = 1 ] && [ $i = 1 ] || break
  step "4. joined to a neighbour: what still goes through something"; nice -n 5 python3 tools/robot_build.py join 2>&1 | tail -2 | tee -a $L; known $? "robot_build.py join"; done
rest=$e; [ $rest = 0 ] || say "   PARTS STILL GO THROUGH EACH OTHER: the list is above and in $ROBOT/robot_proof.json"
step "5. seconds and camera of the assembly"; python3 tools/robot_cut.py "$FILM" 2>&1 | tail -2 | tee -a $L; e=$?; [ $e = 0 ] || broke "robot_cut.py, exit $e"
step "6. do the proofs belong to these files"; nice -n 15 $(python3 paths.py BPY) verify.py -- r_parts,r_assembly --json out/verify_section.json 2>&1 | grep -E "FAIL|WRONG|violations|NOT CHECKED" | tail -4 | tee -a $L; e=$?; [ $rest = 1 ] && [ $e = 1 ] || verdict $e "verify.py r_parts,r_assembly"
[ ! -s $ROBOT/robot_of.json ] || same check $ROBOT $([ $ROBOT = $M/out ] && echo cad)
took; [ $rest = 0 ] || end "$((SECONDS - T)) s; everything is there, but parts still go through each other: see step 4"
say "all good, $((SECONDS - T)) s"; exit 0
}
