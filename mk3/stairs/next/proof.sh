#!/bin/bash
# not proven, work in progress: state of 23 Dec 01:08 UTC, see ../../handoff/stairs.md; the released files are one folder up
# proof.sh out-folder [processes] [first seed]: the proof of the way up. Seeds that nobody has looked at, code frozen (commit written down) before the start. About 200 climbs, 2 to 10 s each.
# Counted apart for each block: to the end, inside every limit, refused at the bottom, stopped safely on the stairs, rolled back. cl.py prints one line per climb.
cd "$(dirname "$0")"; O=$1; J=${2:-1}; S=${3:-14000}; T=cma1.npy; [ -e $T ] || T=tables/cma1.npy; B=back.npy; [ -e $B ] || B=tables/back.npy; mkdir -p $O; export N=7 J
{ date -u; echo "commit ${COMMIT:-$(git rev-parse HEAD 2>/dev/null)}"; md5sum ctl.py stairs.py ctlb.py grip.py roll.py fast.py cl.py $T $B; } | tee $O/start.txt
r() { echo "== $1"; shift; "$@" 2>&1; }
{
r "A friction .3 to 1.0: does it refuse what it cannot climb?"        env TREAD=best MUR=.3,1.0 SAVE=$O/4.npy python3 cl.py up 128.6 320 $T 30 $((S+160))
r "B1 middle of the tyre law, friction .6 to .9, cargo 0/2/4 kg"       env TREAD=best SAVE=$O/1.npy python3 cl.py up 128.6 320 $T 100 $S
r "B2 soft end of the tyre law"                                        env TREAD=low  SAVE=$O/2.npy python3 cl.py up 128.6 320 $T 30 $((S+100))
r "B3 stiff end of the tyre law"                                       env TREAD=high SAVE=$O/3.npy python3 cl.py up 128.6 320 $T 30 $((S+130))
r "C1 stopped on tread 2 (no camera from step 3 on), held for 60 s"    env TREAD=best python3 dbg/stay.py $T $((S+190)) 5 60
r "C2 the same, motors off for 60 s"                                   env TREAD=best python3 dbg/stay.py $T $((S+195)) 5 -60
r "D the localisation jumps once at any moment (.05 to .5 m, up to 5 deg) and creeps .1 m in 10 s all the time"   env TREAD=best JUMP=1 SAVE=$O/5.npy python3 cl.py up 128.6 320 $T 20 $((S+200))
} > $O/proof.txt
date -u >> $O/start.txt; grep "^==\|^COUNT\| on tread " $O/proof.txt | cut -c1-260
