#!/bin/bash
# Makes the graphics machine ready for calculation jobs (cpu.sh, CPU_SESSION=any): our numba, numpy, scipy and MuJoCo. About 1 minute. Prints READY.
D=/tmp/claude-0/s/525340786753/scratchpad; C=$D/colabcli/c.sh; H=$D/env/more; S=${1:-speed}
send() { for k in 1 2 3 4; do timeout 120 $C upload -s $S $H/$1 /content/up_$1 2>&1 | grep -q "Uploaded" && return; sleep 3; done; echo "not sent: $1"; return 1; }; export -f send; export C H S
ls $H | grep '^part' | xargs -P 5 -I{} bash -c 'send {}' || exit 1
cat > $H/d.py <<P
import subprocess as s
r=s.run("""cd /content && cat up_part.* > same_any.tgz && echo "$(cat $H/sum)  same_any.tgz" | sha256sum -c && tar xzf same_any.tgz && rm same_any.tgz up_part.* && mkdir -p w && pip install -q cma cloudpickle 2>&1 | tail -1
PYTHONPATH=/content/same_any python3 -c 'import sys,mujoco,numpy,numba,scipy;print(sys.version.split()[0],mujoco.__version__,numpy.__version__,numba.__version__,scipy.__version__,"READY")'; nproc; uptime""",shell=True,capture_output=True,text=True)
print(r.stdout[-900:],r.stderr[-900:])
P
o=$(timeout 200 $C exec -s $S -f $H/d.py 2>&1 | tail -8); echo "$o"
# lanes of 2 threads for cpu.sh: none on 2 threads (T4), 3 of 8 or beside an L4 that renders (12), 6 of 24, 14 of 44; beside them the card's and the missions' lanes, see cpu.sh
if [ $S = speed ]; then n=$(grep -xE '[0-9]+' <<<"$o" | tail -1); l=0; grep -q READY <<<"$o" && { [ "${n:-0}" -ge 8 ] && l=3; [ "${n:-0}" -ge 20 ] && l=6; [ "${n:-0}" -ge 40 ] && l=14; }; echo $l > $D/env/lanes.speed; echo "lanes on speed: $l"; fi
