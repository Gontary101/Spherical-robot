#!/bin/bash
# CPU queue for existing Colab sessions. State is shared under SCRATCH/env.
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
# CPU_SESSION=any syncs to sim, cad and speed. A run can use speed only if lanes.speed is positive,
# the environment was prepared there and the name was synced. Keep queue files local to these sessions.
# env/closed.<machine> (one line: why, and where to go instead): no new jobs there, running ones go on.
# CPU_FIRST=1 (design of body and wheel only, set by itself for names body*, wheel*, wroom*, wcalc*, freeze*): waits in its own line, and nobody
#   else gets one of the lanes 1 to 4 on that machine as long as one of these waits; lanes 5 and 6 stay for the others.
# Existing runtime dependencies in /content/same and (for any) /content/same_any take precedence.
# Packages: 'pip install -q ...' or 'apt-get install -y ...' in a run. The machine can vanish: fetch results at once, never keep the only copy there.
source "$(dirname -- "$0")/queue_env.sh" || exit 2
S=${CPU_SESSION:-sim}
W=/content/w
name=$2
[[ "$S" =~ ^[a-zA-Z0-9_-]+$ ]] || { echo "Invalid session name" >&2; exit 2; }
[[ "$1" = jobs || "$name" =~ ^[a-z0-9_-]+$ ]] || { sed -n '2,10p' "$0" >&2; exit 2; }
case "$1" in
  jobs) [[ $# == 1 ]];;
  sync) [[ $# -ge 2 ]];;
  run) [[ $# == 4 && $3 =~ ^(2|4|6|8)$ && -n $4 ]];;
  get) [[ $# == 4 && -n $3 && -n $4 ]];;
  *) false;;
esac || { echo "Invalid queue arguments. See README.md." >&2; exit 2; }
ex() { for k in 1 2 3; do timeout 90 "$C" exec -s $S -f "$1" 2>&1 && return; sleep 5; done; }
t=$(mktemp -d -p "$D" cpu.XXXX) || exit 2
trap 'rm -r -- "$t"' EXIT
last="$D/env/last.$name"
if [ $S = any ]; then case "$1" in
  sync) rm -f "$D/env/on.speed.$name"
    for m in sim cad speed; do [ -e "$D/env/closed.$m" ] && [ $m != cad ] && continue; { CPU_SESSION=$m "$0" "$@" > "$t/$m.out" 2>&1; sed "s/^/[$m] /" "$t/$m.out" | tail -2; [ $m = speed ] && grep -q '^SYNCED' "$t/$m.out" && touch "$D/env/on.speed.$name"; } & done; wait; exit;;
  get) S=$(cat "$last" 2>/dev/null) || { echo "no run of $name yet"; exit 2; };;
  jobs) for m in sim cad speed; do echo "== $m"; CPU_SESSION=$m "$0" jobs; done; exit;;
  run) : ;; *) S=sim;; esac; fi
case "$1" in
sync)
  (cd "$R" || exit 2; git ls-files -co --exclude-standard -- mk3 | grep -vE '\.(step|png|jpg)$|^mk3/demo/world/scene/' > "$t/list" || exit 2; while read -r f; do [ -f "$f" ] && echo "$f"; done < "$t/list" | tar cf "$t/s.tar" -T -) || exit 2
  shift 2; for d in "$@"; do tar rf "$t/s.tar" -C "$(dirname "$d")" --exclude=__pycache__ "$(basename "$d")" || exit 2; done
  gzip -1 "$t/s.tar" || exit 2; du -h "$t/s.tar.gz" | cut -f1; "$C" upload -s $S "$t/s.tar.gz" /content/s_$name.tgz 2>&1 | tail -1
  [[ ${PIPESTATUS[0]} == 0 ]] || exit 4
  printf 'import subprocess as s\nr=s.run("mkdir -p %s/%s && cd %s/%s && tar xzf /content/s_%s.tgz && rm /content/s_%s.tgz && ls && echo SYNCED",shell=True,capture_output=True,text=True)\nprint(r.stdout,r.stderr)\n' $W $name $W $name $name $name > "$t/a.py"
  ex "$t/a.py" > "$t/sync.log" || { tail -8 "$t/sync.log"; exit 4; }
  tail -8 "$t/sync.log"; grep -q "^SYNCED" "$t/sync.log" || exit 4;;
run)
  [ $S = any ] || [ ! -e "$D/env/closed.$S" ] || { [ $S = cad ] && [[ "$name" =~ ^(body|freeze) ]]; } || { echo "$S takes no new jobs: $(cat "$D/env/closed.$S")"; exit 5; }      # a machine that is about to be given back
  n=$(( $3 / 2 ))
  [[ "$name" =~ ^(body|wheel|wroom|wcalc|freeze) ]] && [ $S != any ] && CPU_FIRST=1
  need=$(( n == 4 ? 3 : n )); got=0; have=""                  # lanes of 2 cores each, descriptors 11 to 16
  # Six lanes on 8 cores: jobs seldom use all they ask for (measured load 4 with all lanes given out). CPU_FIRST jobs use lanes 1 to 4 only and are
  # served there before the others; lanes 5 and 6 always stay for the others.
  take() { local l="5 6 1 2 3 4"; if [ $S = speed ] && [ -n "$CPU_CARD" ]; then l="21 22 23"; [ "$(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)" -ge 6 ] && l="$l 24 25"; elif [ $S = speed ] && [ -n "$CPU_NAV" ]; then l="31"; [ "$(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)" -ge 6 ] && l="$l 32 33"; elif [ $S = speed ]; then l=$(seq -s " " $(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)); elif [ -n "$CPU_FIRST" ]; then l="1 2 3 4"; else ( flock -n 7 ) 7>"$D/env/$S.first" || l="5 6"; fi; for i in $l; do [ $got -lt $n ] || break; [[ " $have " = *" $i "* ]] && continue; eval "exec 1$i>"'"$D/env/$S$i.lock"'; if flock -n 1$i; then have="$have $i"; got=$((got+1)); else eval "exec 1$i>&-"; fi; done; [ $got -ge $need ]; }
  if [ $S = any ]; then                                       # never keeps part of the lanes; after 10 minutes it waits in the line of one machine
    M="sim cad"; [ -z "$CPU_FIRST" ] && [ -e "$D/env/on.speed.$name" ] && [[ "$4" != *venv_cad* ]] && [ "$(cat "$D/env/lanes.speed" 2>/dev/null || echo 0)" -gt 0 ] && timeout 30 "$C" ls -s speed /content 2>/dev/null | grep -q same_any && timeout 30 "$C" ls -s speed $W/$name 2>/dev/null | grep -q mk3 && M="speed sim cad"
    for m in $M; do [ -e "$D/env/closed.$m" ] && M=$(tr ' ' '\n' <<<"$M" | grep -vx $m | tr '\n' ' '); done; [ -n "${M// }" ] || { echo "no machine takes new jobs"; exit 5; }
    any=1; for try in $(seq 200); do for S in $M; do exec 6>"$D/env/$S.queue"; flock -n 6 && take && break 2; for i in $have; do eval "exec 1$i>&-"; done; got=0; have=""; exec 6>&-; done; sleep 3; done; [ -n "$have" ] || { S=$(printf '%s\n' $M | shuf -n 1); any=""; }; echo "[on $S]"; fi
  [ -n "$any" ] || { exec 6>"$D/env/$S.queue${CPU_FIRST:+1}${CPU_CARD:+card}${CPU_NAV:+nav}"; [ -z "$CPU_FIRST" ] || { exec 7>"$D/env/$S.first"; flock -s 7; }; flock 6; while ! take; do sleep 3; done; }      # waiting line
  exec 6>&- 7>&-; echo $S > "$last"
  id=$name-$(date +%s)-$$; printf '%s\n' "$4" > "$t/cmd"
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
  for k in 1 2 3 4; do timeout 45 "$C" exec -s $S -f "$t/a.py" 2>&1 | grep -q job-started && break; [ $k = 2 ] && timeout 60 "$C" restart-kernel -s $S >/dev/null 2>&1; sleep 4; [ $k -lt 4 ]; done || { echo "no connection to the machine"; exit 3; }
  # Every 7 minutes the output so far (and the file or files named in KEEP) come here: a machine can vanish, as 'sim' did on 23 Dec 01:35 UTC.
  o="$D/env/kept/$name"; save() { mkdir -p "$o"; local q; timeout 60 "$C" download -s $S /content/$id.log "$o/new" >/dev/null 2>&1 && mv "$o/new" "$o/$id.log"; for q in $KEEP; do timeout 90 "$C" download -s $S $W/$name/$q "$o/new" >/dev/null 2>&1 && mv "$o/new" "$o/$(basename "$q")"; done; }
  f=0; for k in $(seq 720); do sleep $((k < 10 ? 4 : 12)); l=$(timeout 40 "$C" ls -s $S /content 2>/dev/null)
    grep -qF "$id.sh" <<<"$l" || { f=$((f+1)); [ $f -lt 5 ] && continue; grep -q '\.sh' <<<"$l" && { echo "the job is not on the machine: it is a new one"; exit 97; }; echo "machine lost; what was kept: $(ls "$o" 2>/dev/null | tr '\n' ' ')in $o"; exit 3; }; f=0
    grep -qF "$id.rc" <<<"$l" || { [ $((k % 30)) = 29 ] && save; continue; }
    timeout 40 "$C" download -s $S /content/$id.rc "$t/rc" >/dev/null 2>&1; timeout 120 "$C" download -s $S /content/$id.log "$t/log" >/dev/null 2>&1
    [ -s "$t/rc" ] && [ -e "$t/log" ] && { tail -40 "$t/log" | cut -c1-400; exit "$(tr -d '[:space:]' < "$t/rc")"; }
  done; echo "still running after the longest wait: /content/$id.log"; exit 124;;
get)
  p="$W/$name/$3"; printf 'import subprocess as s,os\np=%s\nif os.path.isdir(p): s.run(["tar","czf","/content/g.tgz","-C",os.path.dirname(p.rstrip("/")),os.path.basename(p.rstrip("/"))]); p="/content/g.tgz"\nprint("PATH",p)\n' "'$p'" > "$t/a.py"
  q=$(ex "$t/a.py" | sed -n 's/^PATH //p'); [[ -n "$q" ]] || exit 4; "$C" download -s $S "$q" "$4" 2>&1 | tail -1; [[ ${PIPESTATUS[0]} == 0 ]] || exit 4; ls -la "$4";;
jobs) printf 'import subprocess as s\nprint(s.run("uptime; free -g | sed -n 2p; ps aux --sort=-%%cpu | head -12 | cut -c1-140",shell=True,capture_output=True,text=True).stdout)\n' > "$t/a.py"; ex "$t/a.py";;
esac
