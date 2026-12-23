#!/bin/bash
# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
# proof33.sh out-folder processes ["sets"]: the one proof of the frozen code of 23 Dec, seeds from 33000, nothing left out. p1-p4 like the 400 of the design (friction .66 to .75, p2 p4 with 4 kg), n normal range .6 to .9, ht hc stops, j position jumps
# J processes for each set, all sets at once; with "one" as 4th word one set after the other
cd "$(dirname "$0")"; O=$1; W=${3:-p1 p2 p3 p4 n ht hc j}; T=cma1.npy; [ -e $T ] || T=tables/cma1.npy; mkdir -p $O; export N=7 TREAD=best J=$2; unset QUIET SEEDS MU LOAD MUR JUMP BEGUN
python3 -c "import mujoco,numba,numpy as n;v=(mujoco.__version__,numba.__version__,n.__version__);print(v);assert v==('4.2.0','0.68.1','2.5.3'),v" || { echo "WRONG PACKAGES, nothing was run"; exit 9; }
{ date -u; echo "sets $W"; md5sum ctl.py stairs.py ctlb.py ctld.py grip.py roll.py fast.py cl.py $T dbg/hold.py; } | tee -a $O/start.txt
python3 cl.py up 128.6 320 $T 2 30100 > $O/warm.txt 2>&1
s() { case $1 in
p1) MUR=.66,.75 BEGUN=100 SAVE=$O/p1.npy python3 cl.py up 128.6 320 $T 0 33000;;
p2) LOAD=4 MUR=.66,.75 BEGUN=100 SAVE=$O/p2.npy python3 cl.py up 128.6 320 $T 0 33200;;
p3) MUR=.66,.75 BEGUN=100 SAVE=$O/p3.npy python3 cl.py up 128.6 320 $T 0 33400;;
p4) LOAD=4 MUR=.66,.75 BEGUN=100 SAVE=$O/p4.npy python3 cl.py up 128.6 320 $T 0 33600;;
n) MUR=.6,.9 BEGUN=100 SAVE=$O/n.npy python3 cl.py up 128.6 320 $T 0 33800;;
ht) python3 dbg/hold.py $T 34000 30 time $O/ht.npy;;
hc) python3 dbg/hold.py $T 34100 30 cross $O/hc.npy;;
j) JUMP=1 BEGUN=20 SAVE=$O/j.npy python3 cl.py up 128.6 320 $T 0 34200;;
esac > $O/$1.txt 2>&1; }
for q in $W; do if [ "$4" = one ]; then s $q; else s $q & fi; done; wait; date -u >> $O/start.txt; for q in $W; do echo "== $q"; grep "^COUNT" $O/$q.txt | cut -c1-300; done; echo DONE
