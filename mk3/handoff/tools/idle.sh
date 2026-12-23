#!/bin/bash
# Stops rented machines that nobody has used for 40 minutes ("card", the graphics card: 20; a new one is ready in 10), so that no units are wasted while all agents pause.
# A machine that does not exist has no idle time: its clock starts when it is first listed. Log: env/idle.log
S=/tmp/claude-0/s/525340786753/scratchpad; declare -A last; for m in speed sim cad card; do last[$m]=$(date +%s); done
while sleep 120; do
  list=$(timeout 60 $S/colabcli/c.sh sessions 2>/dev/null) || continue
  for m in speed sim cad card; do
    grep -q "^\[$m\] " <<< "$list" || { last[$m]=$(date +%s); continue; }
    busy=$(python3 - "$m" <<'P'
import os, sys
m, n = sys.argv[1], 0
for p in filter(str.isdigit, os.listdir("/proc")):
    try:
        c = open(f"/proc/{p}/cmdline", "rb").read().split(b"\0"); e = open(f"/proc/{p}/environ", "rb").read()
    except OSError: continue
    t = [os.path.basename(x) for x in c[:3]]
    if t and (b"gpu.sh" in t or b"bare.sh" in t or b"render.py" in t): n += m == next((x[12:].decode() for x in e.split(b"\0") if x.startswith(b"GPU_SESSION=")), "speed")
    elif b"cpu.sh" in t: n += m in (("sim", "cad") if b"CPU_SESSION=any" in e else ("cad",) if b"CPU_SESSION=cad" in e else ("sim",))
print(n)
P
)
    [ $m = speed ] && for f in $S/env/speed[0-9]*.lock; do flock -n $f true || busy=1; done   # calculation jobs there
    [ "$busy" != 0 ] && { last[$m]=$(date +%s); continue; }
    if [ $(( $(date +%s) - ${last[$m]} )) -gt $([ $m = card ] && echo 1200 || echo 2400) ]; then echo "$(date -u +%T) stop $m"; timeout 90 $S/colabcli/c.sh stop -s $m 2>&1 | tail -1; last[$m]=$(date +%s); fi
  done
done
