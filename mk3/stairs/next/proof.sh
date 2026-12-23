#!/bin/bash
# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
# proof.sh out-folder [processes] [first seed]: the proof of the way up. Seeds that nobody has looked at, code frozen (commit written down) before the start. About 330 climbs, 2 to 10 s each.
# Seeds are drawn upward until 100 (B1), 30 (B2, B3) and 20 (D, C3, C4) climbs have BEGUN; none is left out, every refusal is counted. Uses seeds first to first+829. marks.py checks the marks at the end.
# Counted apart for each block: to the end, inside every limit, refused at the bottom, stopped safely on the stairs, rolled back. cl.py prints one line per climb.
cd "$(dirname "$0")"; O=$1; J=${2:-1}; S=${3:-14000}; T=cma1.npy; [ -e $T ] || T=tables/cma1.npy; B=back.npy; [ -e $B ] || B=tables/back.npy; mkdir -p $O; export N=7 J
{ date -u; echo "commit ${COMMIT:-$(git rev-parse HEAD 2>/dev/null)}"; md5sum ctl.py stairs.py ctlb.py grip.py roll.py fast.py cl.py $T $B; } | tee $O/start.txt
r() { echo "== $1"; shift; "$@" 2>&1; }
{
r "A friction .3 to 1.0: does it refuse what it cannot climb?"        env TREAD=best MUR=.3,1.0 SAVE=$O/4.npy python3 cl.py up 128.6 320 $T 30 $((S+600))
r "B1 middle of the tyre law, friction .6 to .9, cargo 0/2/4 kg"       env TREAD=best BEGUN=100 SAVE=$O/1.npy python3 cl.py up 128.6 320 $T 0 $S
r "B2 soft end of the tyre law"                                        env TREAD=low  BEGUN=30 SAVE=$O/2.npy python3 cl.py up 128.6 320 $T 0 $((S+400))
r "B3 stiff end of the tyre law"                                       env TREAD=high BEGUN=30 SAVE=$O/3.npy python3 cl.py up 128.6 320 $T 0 $((S+500))
r "C1 stopped on tread 2 (no camera from step 3 on), held for 60 s"    env TREAD=best python3 dbg/stay.py $T $((S+650)) 5 60
r "C2 the same, motors off for 60 s"                                   env TREAD=best python3 dbg/stay.py $T $((S+655)) 5 -60
r "C3 somebody steps onto the stairs at any moment of the climb: stop, 10 s, go on"    env TREAD=best python3 dbg/hold.py $T $((S+740)) 20 time $O/6.npy
r "C4 the same in the middle of a crossing"                             env TREAD=best python3 dbg/hold.py $T $((S+780)) 20 cross $O/7.npy
r "D the localisation jumps once at any moment (.05 to .5 m, up to 5 deg) and creeps .1 m in 10 s all the time"   env TREAD=best JUMP=1 BEGUN=20 SAVE=$O/5.npy python3 cl.py up 128.6 320 $T 0 $((S+700))
} > $O/proof.txt
date -u >> $O/start.txt; grep "^==\|^COUNT\| on tread " $O/proof.txt | cut -c1-400; python3 marks.py $O | tee $O/marks.txt
