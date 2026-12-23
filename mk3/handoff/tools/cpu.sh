#!/bin/bash
# Rented processors for everybody (Colab, 8 cores, 50 GB, same Python 3.13 and MuJoCo 4.2 as here).
#   cpu.sh sync <name> [folder ...]           copies mk3/ as it is now (without scans, renders, recordings) to /content/w/<name>/mk3; each further
#                                             folder (absolute path, e.g. your scratch folder; at most 200 MB) goes to /content/w/<name>/<its last part>
#   cpu.sh run <name> <cores> '<command>'     cores 2, 4, 6 or 8; runs in /content/w/<name>, waits for free cores, waits for the end (at most
#                                             2 hours), prints the end of the output, returns its exit code. Start it as a background command.
#                                             8 cores: starts as soon as 6 are free, so that one straggler does not stop the whole line. Prefer 2 to 4.
#                                             KEEP='out/a.json b.csv' cpu.sh run ...: these files (below /content/w/<name>) and the output so far are copied to
#                                             env/kept/<name>/ every 7 minutes. Write results line by line, so that a run can go on after a machine is lost.
#   cpu.sh get <name> <path below /content/w/<name>> <local file>       a folder arrives as .tgz
#   cpu.sh jobs                               what runs there
# Two machines: CPU_SESSION=sim (default: stairs, kerbs, autonomy) and CPU_SESSION=cad (design checks, finite elements), 8 cores each.
# CPU_CARD=1 with CPU_SESSION=speed: five lanes of their own (21 to 25) for what a waiting graphics card needs (film, section, the town's checks), only
#   while a card is rented. CPU_NAV=1 the same way: three lanes (31 to 33) for the missions of the navigation, until its last version is counted.
# CPU_SESSION=any: sync copies to both and to the graphics machine 'speed' (see lanes.speed); run takes the machine that has free cores
#   first (a job already waiting there goes first) and says which; get fetches from the machine of this name's last run. For runs that do not need files
#   a former run left on the machine. 'speed' only gets jobs of a name synced there since 23 Dec 01:40 UTC, and none that name venv_cad.
#   A new graphics machine: env/more/up.sh once, then sync again.
#   env/lanes.speed holds the number of its common lanes (0 on a T4 with its 2 threads, 3 with 8 or beside an L4, 6 on the machine with 24 threads, 14 on 44); more/up.sh writes it. No job goes there before up.sh has run on that very machine.
# env/closed.<machine> (one line: why, and where to go instead): no new jobs there, running ones go on.
# CPU_FIRST=1 (design of body and wheel only, set by itself for names body*, wheel*, wroom*, wcalc*, freeze*): waits in its own line, and nobody
#   else gets one of the lanes 1 to 4 on that machine as long as one of these waits; lanes 5 and 6 stay for the others.
# numba, numpy, scipy: exactly our versions (/content/same on 'sim', /content/same_any on 'cad' for jobs started with 'any'; used by itself). The machine's own: 'export PYTHONPATH=; ...'.
# Packages: 'pip install -q ...' or 'apt-get install -y ...' in a run. The machine can vanish: fetch results at once, never keep the only copy there.
D=/tmp/claude-0/s/525340786753/scratchpad; C="$D/colabcli/c.sh"; S=${CPU_SESSION:-sim}; W=/content/w; R=/home/user/Spherical-robot
name=$2; [[ "$1" = jobs || "$name" =~ ^[a-z0-9_-]+$ ]] || { sed -n 2,13p "$0"; exit 2; }
ex() { for k in 1 2 3; do timeout 90 $C exec -s $S -f "$1" 2>&1 && return; sleep 5; done; }
t=$(mktemp -d -p $D cpu.XXXX); trap 'rm -rf $t' EXIT
last="$D/env/last.$name"
if [ $S = any ]; then case "$1" in
  sync) rm -f "$D/env/on.speed.$name"
    for m in sim cad speed; do [ -e "$D/env/closed.$m" ] && [ $m != cad ] && continue; { CPU_SESSION=$m "$0" "$@" > $t/$m.out 2>&1; sed "s/^/[$m] /" $t/$m.out | tail -2; [ $m = speed ] && grep -q '^SYNCED' $t/$m.out && touch "$D/env/on.speed.$name"; } & done; wait; exit;;
  get) S=$(cat $last 2>/dev/null) || { echo "no run of $name yet"; exit 2; };;
  jobs) for m in sim cad speed; do echo "== $m"; CPU_SESSION=$m "$0" jobs; done; exit;;
  run) : ;; *) S=sim;; esac; fi
case "$1" in
sync)
  (cd $R && git ls-files -co --exclude-standard -- mk3 | grep -vE '\.(step|png|jpg)$|^mk3/demo/world/scene/' > $t/list; while read -r f; do [ -f "$f" ] && echo "$f"; done < $t/list | tar cf $t/s.tar -T -)
  shift 2; for d in "$@"; do tar rf $t/s.tar -C "$(dirname "$d")" --exclude=__pycache__ "$(basename "$d")"; done
  gzip -1 $t/s.tar; du -h $t/s.tar.gz | cut -f1; $C upload -s $S $t/s.tar.gz /content/s_$name.tgz 2>&1 | tail -1
  printf 'import subprocess as s\nr=s.run("mkdir -p %s/%s && cd %s/%s && tar xzf /content/s_%s.tgz && rm /content/s_%s.tgz && ls && echo SYNCED",shell=True,capture_output=True,text=True)\nprint(r.stdout,r.stderr)\n' $W $name $W $name $name $name > $t/a.py
  ex $t/a.py | tail -8;;
run)
  [ $S = any ] || [ ! -e "$D/env/closed.$S" ] || { [ $S = cad ] && [[ "$name" =~ ^(body|freeze) ]]; } || { echo "$S takes no new jobs: $(cat "$D/env/closed.$S")"; exit 5; }      # a machine that is about to be given back
  n=$(( ($3 + 1) / 2 )); [ $n -ge 1 ] && [ $n -le 4 ] || { echo "cores: 2, 4, 6 or 8"; exit 2; }
  [[ "$name" =~ ^(body|wheel|wroom|wcalc|freeze) ]] && [ $S != any ] && CPU_FIRST=1
  need=$(( n == 4 ? 3 : n )); got=0; have=""                  # lanes of 2 cores each, descriptors 11 to 16
  # Six lanes on 8 cores: jobs seldom use all they ask for (measured load 4 with all lanes given out). CPU_FIRST jobs use lanes 1 to 4 only and are
  # served there before the others; lanes 5 and 6 always stay for the others.
  take() { local l="5 6 1 2 3 4"; if [ $S = speed ] && [ -n "$CPU_CARD" ]; then l="21 22 23"; [ "$(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)" -ge 6 ] && l="$l 24 25"; elif [ $S = speed ] && [ -n "$CPU_NAV" ]; then l="31"; [ "$(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)" -ge 6 ] && l="$l 32 33"; elif [ $S = speed ]; then l=$(seq -s " " $(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)); elif [ -n "$CPU_FIRST" ]; then l="1 2 3 4"; else ( flock -n 7 ) 7>"$D/env/$S.first" || l="5 6"; fi; for i in $l; do [ $got -lt $n ] || break; [[ " $have " = *" $i "* ]] && continue; eval "exec 1$i>\"$D/env/$S$i.lock\""; if flock -n 1$i; then have="$have $i"; got=$((got+1)); else eval "exec 1$i>&-"; fi; done; [ $got -ge $need ]; }
  if [ $S = any ]; then                                       # never keeps part of the lanes; after 10 minutes it waits in the line of one machine
    M="sim cad"; [ -z "$CPU_FIRST" ] && [ -e "$D/env/on.speed.$name" ] && [[ "$4" != *venv_cad* ]] && [ "$(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)" -gt 0 ] && timeout 30 $C ls -s speed /content 2>/dev/null | grep -q same_any && timeout 30 $C ls -s speed $W/$name 2>/dev/null | grep -q mk3 && M="speed sim cad"
    for m in $M; do [ -e "$D/env/closed.$m" ] && M=$(tr ' ' '\n' <<<"$M" | grep -vx $m | tr '\n' ' '); done; [ -n "${M// }" ] || { echo "no machine takes new jobs"; exit 5; }
    any=1; for try in $(seq 200); do for S in $M; do exec 6>"$D/env/$S.queue"; flock -n 6 && take && break 2; for i in $have; do eval "exec 1$i>&-"; done; got=0; have=""; exec 6>&-; done; sleep 3; done; [ -n "$have" ] || { S=$(printf '%s\n' $M | shuf -n 1); any=""; }; echo "[on $S]"; fi
  [ -n "$any" ] || { exec 6>"$D/env/$S.queue${CPU_FIRST:+1}${CPU_CARD:+card}${CPU_NAV:+nav}"; [ -z "$CPU_FIRST" ] || { exec 7>"$D/env/$S.first"; flock -s 7; }; flock 6; while ! take; do sleep 3; done; }      # waiting line
  exec 6>&- 7>&-; echo $S > $last
  id=$name-$(date +%s)-$$; printf '%s\n' "$4" > $t/cmd
  python3 - "$t" "$id" "$W/$name" "$3" "${CPU_SESSION:-sim}" <<'P'
import sys
t, i, w, n, asked = sys.argv[1:]; cmd = open(t + "/cmd").read()
own = "[ -d /content/same ] && export PYTHONPATH=/content/same" + ("; [ -d /content/same_any ] && export PYTHONPATH=/content/same_any" if asked == "any" else "")
head = f"export MPLBACKEND=Agg OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1; {own}; cd {w}\n"
# 'speed' stopped answering at 13:11 UTC on 23 Dec, most likely out of memory. So a job waits until 7 GB are free, and when memory runs out the system ends a job, not the machine's own connection.
head = "echo 900 > /proc/self/oom_score_adj; renice -n 5 $$ >/dev/null; sleep $((RANDOM % 6)); while [ $(awk '/MemAvailable/{print int($2/1e6)}' /proc/meminfo) -lt 7 ]; do sleep 7; done\n" + head
open(t + "/a.py", "w").write(f"import os, subprocess\nnew = not os.path.exists('/content/{i}.sh')\nif new: open('/content/{i}.sh','w').write({(head + cmd)!r})\nif new: subprocess.Popen('setsid nohup sh -c \"timeout 7200 bash /content/{i}.sh > /content/{i}.log 2>&1; echo \\\\$? > /content/{i}.rc\" >/dev/null 2>&1 &', shell=True)\nprint('job','started',sep='-')\n")
P
  # Start: a try can never start a job twice; when the machine's command channel (its kernel) hangs it is restarted, jobs go on (setsid).
  # Waiting: over the file channel, which works without the kernel.
  for k in 1 2 3 4; do timeout 45 $C exec -s $S -f $t/a.py 2>&1 | grep -q job-started && break; [ $k = 2 ] && timeout 60 $C restart-kernel -s $S >/dev/null 2>&1; sleep 4; [ $k -lt 4 ]; done || { echo "no connection to the machine"; exit 3; }
  # Every 7 minutes the output so far (and the file or files named in KEEP) come here: a machine can vanish, as 'sim' did on 23 Dec 01:35 UTC.
  o="$D/env/kept/$name"; save() { mkdir -p $o; local q; timeout 60 $C download -s $S /content/$id.log $o/new >/dev/null 2>&1 && mv $o/new $o/$id.log; for q in $KEEP; do timeout 90 $C download -s $S $W/$name/$q $o/new >/dev/null 2>&1 && mv $o/new $o/$(basename $q); done; }
  f=0; for k in $(seq 720); do sleep $((k < 10 ? 4 : 12)); l=$(timeout 40 $C ls -s $S /content 2>/dev/null)
    grep -qF "$id.sh" <<<"$l" || { f=$((f+1)); [ $f -lt 5 ] && continue; grep -q '\.sh' <<<"$l" && { echo "the job is not on the machine: it is a new one"; exit 97; }; echo "machine lost; what was kept: $(ls $o 2>/dev/null | tr '\n' ' ')in $o"; exit 3; }; f=0
    grep -qF "$id.rc" <<<"$l" || { [ $((k % 30)) = 29 ] && save; continue; }
    timeout 40 $C download -s $S /content/$id.rc $t/rc >/dev/null 2>&1; timeout 120 $C download -s $S /content/$id.log $t/log >/dev/null 2>&1
    [ -s $t/rc ] && [ -e $t/log ] && { tail -40 $t/log | cut -c1-400; exit "$(tr -d '[:space:]' < $t/rc)"; }
  done; echo "still running after the longest wait: /content/$id.log"; exit 124;;
get)
  p="$W/$name/$3"; printf 'import subprocess as s,os\np=%s\nif os.path.isdir(p): s.run(["tar","czf","/content/g.tgz","-C",os.path.dirname(p.rstrip("/")),os.path.basename(p.rstrip("/"))]); p="/content/g.tgz"\nprint("PATH",p)\n' "'$p'" > $t/a.py
  q=$(ex $t/a.py | sed -n 's/^PATH //p'); $C download -s $S "$q" "$4" 2>&1 | tail -1; ls -la "$4";;
jobs) printf 'import subprocess as s\nprint(s.run("uptime; free -g | sed -n 2p; ps aux --sort=-%%cpu | head -12 | cut -c1-140",shell=True,capture_output=True,text=True).stdout)\n' > $t/a.py; ex $t/a.py;;
esac
