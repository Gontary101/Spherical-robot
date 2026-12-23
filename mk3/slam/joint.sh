#!/bin/bash
# The map (this folder) and autonomy/ at work together in the town, one mission each time; a finished run is not done again.
#   joint.sh <run> ...    round   the round without stairs, kinematic, seed 1 (it goes past (31.2, -22.2), where an earlier version stood still for good)
#                         wrong   the same, seed 2; from 100 m on the map says for 55 m, and says it is sure, that the robot stands 12 m further on: is anything touched, any rim crossed?
#                         full    full physics and the real filter (lio.py on its own scans), seed 1, UNTIL s (150): does mount_ok come, does it drive as before?
# In the environment: GYRA_MK3_SNAPSHOT = the controller (autonomy/tools/c6), AUT = another autonomy/ (a frozen tree), OUT = folder of the results (slam/run/joint, not in git).
# One core a run; round and wrong took more than 15 minutes on a loaded machine and were never seen to the end by me. The result is the last line of <run>.txt (JSON: what is in it stands at the head of together.py).
S=$(cd "$(dirname "$0")" && pwd); export AUT=$(realpath "${AUT:-$S/../autonomy}"); export GYRA_MK3_SNAPSHOT=$(realpath "${GYRA_MK3_SNAPSHOT:-$AUT/tools/c6}"); O=${OUT:-$S/run/joint}; mkdir -p "$O"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
W=home,passage_west,crossing_east,crossing_west,bakery,crossing_west,crossing_east,bookshop,cafe,library_desk,back_door,bridge,hill,culvert,market,lane_west,passage_west,home
[ $# -gt 0 ] || { sed -n 2,8p "$0"; exit 2; }
for r in "$@"; do
  case $r in round) a="--leg $W --seed 1";; wrong) a="--leg $W --seed 2 --wrong 100,12,55";; full) a="--full --filter --leg $W --seed 1 --until ${UNTIL:-150}";; *) echo "round, wrong or full"; exit 2;; esac
  [ -e "$O/$r.npz" ] || python3 "$S/together.py" daily_round "$O/$r.npz" $a > "$O/$r.txt" 2>&1 || echo "$r ended with an error"
  echo "== $r"; tail -n 3 "$O/$r.txt"; done
