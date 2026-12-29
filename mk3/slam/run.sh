#!/bin/bash
# Everything from nothing, on any machine with mk3/requirements.txt; a finished step is not done again.
#   run.sh <route> <seed>    route: round back both blocks bench yard facades (drives.py). The drive in full physics, its scans with all faults, odometry, tilt, slip,
#                            loop closure (as it is; odometry 1 % and 3 % worse; carried 15 m, unnoticed and noticed), double walls
#   run.sh creep <seed>      stands 45 s, then creeps at 0.2 m/s: how far the pose slips while a rim is out of sight; also with one wall only and with nothing upright
#   run.sh start <seed>      switched on standing, then creeping: tilt against gravity without and with half a turn on the spot after 2.5 s
#   run.sh alike <seed>      streets that look alike, 3 kinds x 3 qualities of odometry: false loops (needs the scans of any drive: RAYS=folder)
#   run.sh reloc <map run> <other run>   put down anywhere in the map of one run (e.g. round_1) with the scans of another
# In the environment: DIR = where recordings and results go (slam/run, not in git; about 2 GB a drive), CORES (2), UNTIL = s of the drive, SPEED (1.0 m/s), STILL = s it stands first (0),
#   NOISE = seed of sensor noise and faults (the drive's seed), TURN and LAG = + or - (sign of the 0.3 deg mounting error and the 5 ms clock error), TREAD (0.01, rolling radius), MORE = options of lio.py
# Use the current Mk3 controller by default. For archived drives, set GYRA_MK3_SNAPSHOT
# to an absolute snapshot path and select a fresh DIR to avoid reusing cached tracks.
set -e
S=$(cd "$(dirname "$0")" && pwd); D=${DIR:-$S/run}; C=${CORES:-2}; export AUT=${AUT:-$S/../autonomy}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg; mkdir -p $D/{drives,data,out,log}; cd $D
r=$1; s=$2; o=${r}_$s; n=${NOISE:-$s}; [ "$n" = "$s" ] || o=${o}n$n
FAULTS="lag=${LAG:-+}0.005 turn=${TURN:-+}0.3 shift=0.005 gain=0.005 mast=0.2 height=0.0005 shake=1 tread=${TREAD:-0.01} $MORE"

record() {                                                         # <route> <until s> <speed>: drive, scans, wheel angles
  case $1 in creep|start|turned) q=round;; *) q=$1;; esac
  [ -e drives/$1_$s.npz ] || python3 $S/drives.py $q drives/$1_$s.npz $2 $s $3 > log/drive_$1_$s.log 2>&1 || { tail -5 log/drive_$1_$s.log; exit 1; }
  tail -1 log/drive_$1_$s.log 2>/dev/null || true
  [ -e data/$o/wheels.csv ] || { python3 $S/cast.py drives/$1_$s.npz data/$o --cores $C --seed $n --glass --mixed > log/cast_$o.log 2>&1 && python3 $S/cast.py wheels drives/$1_$s.npz data/$o || { tail -5 log/cast_$o.log; exit 1; }; }
}
track() {                                                          # <result> [options of odom.py]: the filter with all faults
  a=$1; shift; [ -e out/$a.npz ] || python3 $S/odom.py data/$o out/$a.npz --method lio $FAULTS "$@" --fault-seed $n > log/$a.log 2>&1 || { tail -5 log/$a.log; exit 1; }
}
case $r in
creep)
  export STILL=45; record creep 245 0.2
  track ${o}_street; track ${o}_wall side=1 blind=999; track ${o}_open side=2 blind=999
  python3 $S/score.py table data/$o out/${o}_{street,wall,open}.npz; python3 $S/score.py holds data/$o out/${o}_{street,wall,open}.npz;;
start)
  export STILL=20; record start 60 0.2; track ${o}_k; python3 $S/score.py start data/$o out/${o}_k.npz
  export SPIN=180; o=turned_$s; record turned 60 0.2; track ${o}_k; python3 $S/score.py start data/$o out/${o}_k.npz;;
alike)
  export RAYS=${RAYS:?a folder with scans, e.g. $D/data/round_1}
  for u in 0 1 3; do for e in 0.0035 0.01 0.03; do echo $u $e; done; done | xargs -P $C -L 1 bash -c 'd=data/alike_$1_$2_'$s'; o=out/alike_$1_$2_'$s'; [ -e $o.npz ] || { python3 '$S'/alike.py $d $1 $2 '$s' && python3 '$S'/slam.py $d/out.npz $o.npz; } > log/alike_$1_$2_'$s'.log 2>&1' _
  for u in 0 1 3; do for e in 0.0035 0.01 0.03; do python3 $S/score.py loops data/alike_${u}_${e}_$s out/alike_${u}_${e}_$s.npz; done; done;;
reloc)
  python3 $S/reloc.py out/$2_own.npz out/$2_k.npz out/$3_k.npz out/reloc_$2_$3.npz; python3 $S/score.py reloc data/$2 data/$3 out/reloc_$2_$3.npz;;
*)
  export STILL=${STILL:-0}; record $r ${UNTIL:-1200} ${SPEED:-1.0}
  track ${o}_k kf=0.4
  python3 $S/score.py table data/$o out/${o}_k.npz; python3 $S/score.py slips data/$o out/${o}_k.npz
  xargs -P $C -L 1 bash -c 'q=$1; shift; [ -e out/'$o'_$q.npz ] || python3 '$S'/slam.py out/'$o'_k.npz out/'$o'_$q.npz "$@" > log/'$o'_$q.log 2>&1' _ <<L
own
worse1 worse=0.01 seed=11
worse3 worse=0.03 seed=11
carried cut=${CUT:-100} carry=15
noticed cut=${CUT:-100} carry=15 known=1
L
  python3 $S/score.py loops data/$o out/${o}_{own,worse1,worse3,carried,noticed}.npz; python3 $S/score.py walls data/$o out/${o}_k.npz out/${o}_{own,worse1,worse3}.npz;;
esac
