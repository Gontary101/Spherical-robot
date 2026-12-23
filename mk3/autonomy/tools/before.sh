#!/bin/bash
# before.sh: everything that has to pass before a run is counted, on two cores; about half an hour. The end of the output says what did not pass.
# Then: freeze.sh <what for>, then the run; write down the processor as well (a seed repeats only on the same kind; bench.py notes it, `cpu`).
cd "$(dirname "$0")"; export GYRA_MK3_SNAPSHOT=${GYRA_MK3_SNAPSHOT:-$PWD/c6rc3}; T=$(mktemp -d); grep -m1 "model name" /proc/cpuinfo; python3 -c "import sys; sys.path.insert(0, '..'); import bench; print('code', bench.CODE)"
(python3 -u edgetest.py > $T/edge 2>&1; echo "exit $?" >> $T/edge) &
{ python3 nametest.py; echo "exit $?"; } > $T/names 2>&1
{ python3 ordertest.py; echo "exit $?"; } > $T/order 2>&1
{ python3 -u leveltest.py 0.9; echo "exit $?"; } > $T/level 2>&1
{ python3 standtest.py; echo "exit $?"; } > $T/stand 2>&1
{ python3 -u tracktest.py 1; echo "exit $?"; } > $T/track 2>&1
{ python3 floortest.py; echo "exit $?"; } > $T/floor 2>&1
{ python3 -u opentest.py 0.5,0.8 slot,hole drive 2.0; } > $T/open 2>&1
{ python3 -u mirrortest.py dry,puddle,hall 0.1,0.3; } > $T/mirror 2>&1
{ python3 repeattest.py "mixed/1" 12; python3 repeattest.py "mixed/1" 12; } > $T/repeat 2>&1
wait
for f in names order level stand track floor edge open mirror repeat; do echo "== $f"; cut -c1-200 $T/$f; done
echo "== NOT PASSED:"
for f in names order level stand track floor edge; do tail -n 1 $T/$f | grep -q "exit 0" || echo "$f"; done
grep ahead $T/open | awk '/never/ || $14+0 <= 0 || $16+0 <= 0 {print "open:", $0}'
grep -E "NO " $T/mirror
[ "$(grep -c '^1:' $T/repeat)" = 2 ] && [ "$(grep '^1:' $T/repeat | sort -u | wc -l)" = 1 ] || echo repeat
echo "== end"
