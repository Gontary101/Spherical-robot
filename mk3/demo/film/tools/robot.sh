#!/bin/bash
# From the CAD to the robot of the film, one command, about 10 minutes:  tools/robot.sh          (tools/robot.sh here: on this machine, without the rented one)
# Builds mk3/out/robot.glb and robot.json on the rented processors, checks that every part has a look and a body, and only then replaces the old pair (kept in out/robot_old/).
# Every shot that shows the robot counts as changed afterwards: verify.py, then render.py.
set -e; H=$(cd "$(dirname "$0")/../../../.." && pwd); C=$(python3 "$H/mk3/demo/film/paths.py" CPU_SH); export CPU_SESSION=${CPU_SESSION:-cad}; N=${CPU_NAME:-robot}; mkdir -p "$H/mk3/demo/film/out"; t=$(mktemp -d -p "$H/mk3/demo/film/out"); trap 'rm -rf $t' EXIT
export CAD_STAMP=$(python3 $H/mk3/demo/film/tools/cad_stamp.py stamp)
if [ "$1" = here ]; then mkdir $t/keep; cp $H/mk3/out/robot.{glb,json} $t/keep/ 2>/dev/null || true; (cd $H && nice -n 15 python3 mk3/cad/mesh.py | tail -3); cp $H/mk3/out/robot.{glb,json} $t/; cp $t/keep/* $H/mk3/out/ 2>/dev/null || true
else
  mkdir $t/top; (cd $H && git ls-files cad/build | grep -vE '\.(step|stl|png|jpg)$' | tar cf - -T -) | tar xf - -C $t/top      # the kernel of the CAD lies outside mk3
  $C sync $N $t/top | tail -1; $C run $N 2 'T0=$(date +%s); ln -sfn $PWD/top/cad cad; cd mk3; rm -f out/robot.*; /content/venv_cad/bin/python cad/mesh.py 2>&1 | tail -3; test -s out/robot.json; r=$?; echo "   computed $(( $(date +%s) - T0 )) s, without the waiting"; exit $r'
  for f in glb json; do $C get $N mk3/out/robot.$f $t/robot.$f >/dev/null; done
fi
python3 - $t/robot $H/mk3/out/robot <<'P'
import json, os, sys
new, old = (json.load(open(p + ".json"))["nodes"] if os.path.exists(p + ".json") else {} for p in sys.argv[1:]); a, b = (set(x) for x in (new, old))
bad = [n for n, d in new.items() if not d.get("look") or not d.get("body")]
if bad or len(a) < 300 or os.path.getsize(sys.argv[1] + ".glb") < 2e7: sys.exit(f"not taken: {len(a)} parts, without look or body: {bad[:8]}")
print(f"{len(a)} parts; new: {sorted(a - b)[:12]}; gone: {sorted(b - a)[:12]}")
P
python3 $H/mk3/demo/film/tools/cad_stamp.py write $t/robot.json      # from now on it can be told whether robot.glb and the CAD belong together
O=$H/mk3/demo/film/out/robot_old; mkdir -p $O; for f in glb json; do [ ! -f $H/mk3/out/robot.$f ] || mv $H/mk3/out/robot.$f $O/; cp $t/robot.$f $H/mk3/out/robot.$f; done; echo "the film has the new robot"
