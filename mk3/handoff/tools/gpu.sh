#!/bin/bash
# The rented GPU for everybody (Colab, the user's units). One job at a time; the others wait in line.
#   gpu.sh sync <name>              copies the present state of mk3/demo (without scans and output) to /content/w/<name>/mk3/demo
#   gpu.sh run <name> '<command>'   runs it there in mk3/demo/world, waits, prints the end of its output; exit code as over there.
#                                   python = /content/bpyenv/bin/python (Blender 5.0.1). At most 20 minutes.
#   gpu.sh get <name> <path below mk3/demo> <local file>
#   gpu.sh usage                    balance and rate
D=/tmp/claude-0/s/525340786753/scratchpad; C="$D/colabcli/c.sh"; S=${GPU_SESSION:-speed}; W=/content/w; R=/home/user/Spherical-robot
name=$2; [[ "$1" = usage || "$name" =~ ^[a-z0-9_-]+$ ]] || { echo "name: small letters, digits, - and _"; exit 2; }
ex() { timeout "${T:-90}" $C exec -s $S -f "$1" 2>&1; }
t=$(mktemp -d -p $D gpu.XXXX); trap 'rm -rf $t' EXIT
case "$1" in
sync)
  (cd $R && git ls-files -co --exclude-standard -- mk3/demo mk3/out render/fonts | grep -vE '\.(step|stl)$' > $t/list; ls mk3/out/robot.glb mk3/out/robot.json 2>/dev/null >> $t/list; sort -u $t/list | while read -r f; do [ -f "$f" ] && echo "$f"; done | tar czf $t/s.tgz -T -)
  $C upload -s $S $t/s.tgz /content/s_$name.tgz 2>&1 | tail -1
  cat > $t/a.py <<P
import subprocess as s
print(s.run("""set -e; mkdir -p $W/$name; cd $W/$name; tar xzf /content/s_$name.tgz; rm /content/s_$name.tgz; ln -sfn /content/robot/mk3/demo/world/assets mk3/demo/world/assets; mkdir -p mk3/demo/world/out; du -sh --exclude=assets . | cut -f1; echo SYNCED""",shell=True,capture_output=True,text=True).stdout)
P
  ex $t/a.py | tail -2;;
run)
  exec 9>"$D/env/gpu.queue"; flock 9 || exit 3
  id=$name-$(date +%s); printf '%s\n' "$3" > $t/cmd
  python3 - "$t" "$id" "$W/$name/mk3/demo/world" <<'P'
import sys
t, i, w = sys.argv[1:]; cmd = open(t + "/cmd").read()
open(t + "/a.py", "w").write(f"import os, subprocess\nnew = not os.path.exists('/content/{i}.sh')\nif new: open('/content/{i}.sh','w').write({('export MPLBACKEND=Agg PATH=/content/bpyenv/bin:$PATH; cd ' + w + chr(10) + cmd)!r})\nif new: subprocess.Popen('nohup sh -c \"timeout 1200 bash /content/{i}.sh > /content/{i}.log 2>&1; echo \\\\$? > /content/{i}.rc\" >/dev/null 2>&1 &', shell=True)\nprint('job','started',sep='-')\n")
open(t + "/b.py", "w").write(f"import os\np='/content/{i}'\nprint('RC', open(p+'.rc').read().strip() if os.path.exists(p+'.rc') else 'none' if os.path.exists(p+'.sh') else '97')\nl=[x for x in open(p+'.log',errors='replace').read().splitlines() if 'INFO' not in x and 'WARNING' not in x] if os.path.exists(p+'.log') else []\nprint(chr(10).join(x[:300] for x in l[-30:]))\n")
P
  for k in 1 2 3; do ex $t/a.py | grep -q job-started && break; sleep 5; [ $k -lt 3 ]; done || { echo "no connection to the GPU machine"; exit 3; }
  for i in $(seq 150); do sleep 8; o=$(ex $t/b.py); r=$(echo "$o" | sed -n 's/^RC //p' | head -1); [ -n "$r" ] && [ "$r" != none ] && { echo "$o" | sed 1d; [ "$r" = 97 ] && echo "the job is not on the machine: never started, or the machine is a new one"; exit "$r"; }; done
  echo "$o"; exit 124;;
get) $C download -s $S "$W/$name/mk3/demo/$3" "$4" 2>&1 | tail -1; ls -la "$4";;
usage) $C usage | tail -3;;
*) sed -n 2,8p "$0";;
esac
