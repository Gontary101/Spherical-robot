#!/bin/bash
# verify.py on a rented processor machine, two cores for each shot, all at once (three at most):   CAMPUS=.. WORKSHOP=.. [CPU_SESSION=cad] tools/verify_far.sh push,ramp [every, 6]
# The machine gets the scene once, without its pictures (tools/light.py), Blender once (../cloud/setup.sh), and each time the present mk3, robot and recordings (REC=<folder>, LEAVES=<fall_out.json>: others than the ones here, for a rehearsal; SCENE=any: a scene that scenes.json does not name yet).
# Results come here: out/verify_<shot>.log and .json, and the entry in out/verified.json, as if it had run here. Exit 0: no violation in any of them; 1: violations; 3: something was NOT checked (tools/verdict.sh).
set -uo pipefail
{                                                               # read as a whole before it starts: somebody may edit this file while it runs
cd "$(dirname "$0")/.."; . tools/verdict.sh; F=$PWD; M=$(cd ../.. && pwd); shots=${1:?shots}; every=${2:-6}; N=${FAR_NAME:-filmver}; export CPU_SESSION=${CPU_SESSION:-cad}; p() { python3 paths.py "$1"; }; C=$(p CPU_SH); B=$(p BPY); mkdir -p out/light
CAMPUS=${CAMPUS:-../world/out/campus.blend}; WORKSHOP=${WORKSHOP:-../world/out/workshop.blend}; t=$(mktemp -d -p out); trap 'rm -rf $t' EXIT; mkdir -p $t/far/rec; no() { echo "NOT CHECKED: $*"; exit 3; }
read -r recs places < <(python3 - "$shots" <<'P'
import sys
import filmspec as F
S = [s for s in F.film()["shots"] if s["id"] in sys.argv[1].split(",")]; print(",".join(dict.fromkeys(s["rec"] for s in S)), ",".join(sorted({s["scene"] for s in S})))
P
)
[ -n "$recs" ] && [ -n "$places" ] || no "no shot named $shots with a recording"
for r in ${recs//,/ }; do cp "${REC:-../rec}/$r.json" $t/far/rec/ || no "no recording $r"; done
cp ${ROBOT:-$M/out}/robot.glb ${ROBOT:-$M/out}/robot.json $M/out/pad_on_edge.json ${LEAVES:-../world/fall_out.json} $t/far/; "$C" sync $N $F/$t/far | tail -1
up() { [ "$(GPU_SESSION=$CPU_SESSION FILM_NAME=$N ./up.sh '?' "$2" | sed -n 's/^SIZES //p')" = "$(stat -c %s "$1")" ] || GPU_SESSION=$CPU_SESSION FILM_NAME=$N ./up.sh "$1" "$2"; }
for x in ${places//,/ }; do
  w=$CAMPUS; [ $x = studio ] && w=$WORKSHOP; l=out/light/$x.$(python3 -c "import sys, filmspec as F; print(F.sha(sys.argv[1]))" "$w").blend
  [ -s $l.of ] || nice -n 12 choom -n 800 -- $B tools/light.py -- "$w" $l | tail -1; up $l film/out/$x.blend && GPU_SESSION=$CPU_SESSION FILM_NAME=$N ./up.sh $l.of film/out/$x.blend.of || no "the scene did not reach the machine"
done
for a in people.blend gaits.npz; do up assets/$a film/assets/$a || no "$a did not reach the machine"; done
one() {
  "$C" run $N 2 "(flock 9; /content/bpyenv/bin/python -c 'import bpy' > /dev/null 2>&1 || bash mk3/demo/cloud/setup.sh python | tail -1) 9> /content/bpyenv.lock; /content/bpyenv/bin/python -c 'import bpy' || { echo no Blender; exit 3; }; mkdir -p mk3/demo/rec mk3/out; cp far/rec/*.json mk3/demo/rec/; cp far/robot.* far/pad_on_edge.json mk3/out/; cp far/fall_out.json mk3/demo/world/; rm -rf v_$1; mkdir -p v_$1; cd mk3/demo/film; unset PYTHONPATH
    export LIGHT=1 SCENE='${SCENE:-}' CAMPUS=\$PWD/out/campus.blend WORKSHOP=\$PWD/out/studio.blend FILM_OUT=/content/w/$N/v_$1 OMP_NUM_THREADS=2; n=\$(nproc); k=\$(shuf -i 0-\$((n / 2 - 1)) -n 1); k=\$((2 * k)); [ \$n -gt 16 ] && two=\"taskset -c \$k,\$((k + 1))\" || two=; \$two /content/bpyenv/bin/python verify.py -- $1 --every $every --json \$FILM_OUT/verify_$1.json > \$FILM_OUT/verify_$1.log 2>&1; r=\$?; tail -3 \$FILM_OUT/verify_$1.log; exit \$r" > out/far_$1.log 2>&1; r=$?
  "$C" get $N v_$1 $PWD/$t/$1.tgz > /dev/null 2>&1; mkdir -p $t/$1; tar xzf $t/$1.tgz -C $t/$1 --strip-components=1 && cp $t/$1/verify_$1.* out/ || { [ $r -gt 1 ] || r=3; echo "  nothing came back: out/far_$1.log"; }
  echo "  $1: $([ -s $t/$1/verify_$1.log ] && tail -1 $t/$1/verify_$1.log)"; return $r
}
j=(); for s in ${shots//,/ }; do one $s & j+=($!); done      # the first one that gets its cores installs Blender, if it is not there; the others wait for it
k=0; for s in ${shots//,/ }; do wait ${j[$k]}; verdict $? "$s"; k=$((k+1)); done
python3 - $t $shots <<'P'
import json, os, sys
import filmspec as F
f = os.path.join(F.OUT, "verified.json"); V = json.load(open(f)) if os.path.exists(f) else {}
for s in sys.argv[2].split(","):
    p = os.path.join(sys.argv[1], s, "verified.json")
    if os.path.exists(p) and not os.environ.get("REC"): V[s] = json.load(open(p))[s]
json.dump(V, open(f, "w"), indent=1)
P
exit $RESULT
}
