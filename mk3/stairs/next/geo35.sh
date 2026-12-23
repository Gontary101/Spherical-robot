#!/bin/bash
# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
# geo35.sh out-folder processes ["sets"]: the frozen code of 23 Dec on two larger stairs, nothing tuned, seeds from 35000, nothing left out. 7 steps, friction .66 to .75 as in the proof; a: cargo 0/2/4 kg as drawn, b: 4 kg
cd "$(dirname "$0")"; O=$1; W=${3:-150a 150b 170a 170b}; T=cma1.npy; [ -e $T ] || T=tables/cma1.npy; mkdir -p $O; export N=7 TREAD=best J=$2 MUR=.66,.75 BEGUN=20; unset QUIET SEEDS MU LOAD JUMP
python3 -c "import mujoco,numba,numpy as n;v=(mujoco.__version__,numba.__version__,n.__version__);print(v);assert v==('4.2.0','0.68.1','2.5.3'),v" || { echo "WRONG PACKAGES, nothing was run"; exit 9; }
{ date -u; echo "sets $W"; md5sum ctl.py stairs.py ctlb.py ctld.py grip.py roll.py fast.py cl.py $T; } | tee -a $O/start.txt
for q in $W; do case $q in
150a) SAVE=$O/$q.npy python3 cl.py up 150 300 $T 0 35000;;
150b) LOAD=4 SAVE=$O/$q.npy python3 cl.py up 150 300 $T 0 35100;;
170a) SAVE=$O/$q.npy python3 cl.py up 170 290 $T 0 35200;;
170b) LOAD=4 SAVE=$O/$q.npy python3 cl.py up 170 290 $T 0 35300;;
esac > $O/$q.txt 2>&1; echo "== $q"; tail -4 $O/$q.txt | cut -c1-300; done; date -u >> $O/start.txt; echo DONE
