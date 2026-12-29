#!/bin/bash
# GPU queue (Colab, the user's units). One job at a time; the others wait in line.
#   gpu.sh sync <name>              copies the present state of mk3/demo (without scans and output) to /content/w/<name>/mk3/demo
#   gpu.sh run <name> '<command>'   runs it there in mk3/demo/world, waits, prints the end of its output; exit code as over there.
#                                   python = /content/bpyenv/bin/python (Blender 5.0.1). At most 20 minutes; LONG=60 gpu.sh run ... allows up to 60 (whole builds, depth).
#                                   LANE=build: a line of its own beside the queue, for work of the processor on that machine (scenes, textures) and drafts of seconds.
#   gpu.sh get <name> <path below mk3/demo> <local file>
#   gpu.sh usage                    balance and rate
source "$(dirname -- "$0")/queue_env.sh" || exit 2
S=${GPU_SESSION:-speed}
W=/content/w
name=$2
[[ "$S" =~ ^[a-zA-Z0-9_-]+$ ]] || { echo "Invalid session name" >&2; exit 2; }
[[ "$1" = usage || "$name" =~ ^[a-z0-9_-]+$ ]] || { sed -n '2,8p' "$0" >&2; exit 2; }
case "$1" in
  usage) [[ $# == 1 ]];;
  sync) [[ $# == 2 ]];;
  run) [[ $# == 3 && -n $3 ]];;
  get) [[ $# == 4 && -n $3 && -n $4 ]];;
  *) false;;
esac || { echo "Invalid queue arguments. See README.md." >&2; exit 2; }
[[ ${LANE:-} =~ ^[a-zA-Z0-9_-]*$ ]] || exit 2
[[ "${T:-}" =~ ^[0-9]+$ ]] || T=90
ex() { timeout "$T" "$C" exec -s $S -f "$1" 2>&1; }
t=$(mktemp -d -p "$D" gpu.XXXX) || exit 2
trap 'rm -r -- "$t"' EXIT
case "$1" in
sync)
  (cd "$R" || exit 2; git ls-files -co --exclude-standard -- mk3/demo mk3/out render/fonts | grep -vE '\.(step|stl)$|^mk3/demo/world/scene/' > "$t/list" || exit 2; for asset in mk3/out/robot.glb mk3/out/robot.json; do [ ! -f "$asset" ] || echo "$asset" >> "$t/list"; done; sort -u "$t/list" | while read -r f; do [ -f "$f" ] && echo "$f"; done | tar czf "$t/s.tgz" -T -) || exit 2
  for k in 1 2 3; do
  "$C" upload -s $S "$t/s.tgz" /content/s_$name.tgz 2>&1 | tail -1
  [[ ${PIPESTATUS[0]} == 0 ]] || continue
  cat > "$t/a.py" <<P
import subprocess as s
print(s.run("""set -e; mkdir -p $W/$name; cd $W/$name; tar xzf /content/s_$name.tgz; rm /content/s_$name.tgz; ln -sfn /content/robot/mk3/demo/world/assets mk3/demo/world/assets; mkdir -p mk3/demo/world/out; du -sh --exclude=assets . | cut -f1; echo SYNCED""",shell=True,capture_output=True,text=True).stdout)
P
  ex "$t/a.py" > "$t/o"; tail -2 "$t/o"; grep -q SYNCED "$t/o" && exit 0; echo "not synced, once more"; timeout 60 "$C" restart-kernel -s $S >/dev/null 2>&1; sleep 4; done; echo "NOT SYNCED: over there is the old state"; exit 4;;
run)
  q="$D/env/gpu.queue"; [ "$S" = speed ] || q="$q.$S"; [ -z "$LANE" ] || q="$q.$LANE"; exec 9>"$q"; flock 9 || exit 3
  id=$name-$(date +%s)-$$; printf '%s\n' "$3" > "$t/cmd"
  python3 - "$t" "$id" "$W/$name/mk3/demo/world" "${LONG:-20}" <<'P'
import sys
t, i, w, m = sys.argv[1:]; cmd = open(t + "/cmd").read(); lim = 60 * min(60, max(20, int(m)))
open(t + "/a.py", "w").write(f"import os, subprocess\nnew = not os.path.exists('/content/{i}.sh')\nif new: open('/content/{i}.sh','w').write({('export MPLBACKEND=Agg PATH=/content/bpyenv/bin:$PATH; cd ' + w + chr(10) + cmd)!r})\nif new: subprocess.Popen('setsid nohup sh -c \"timeout {lim} bash /content/{i}.sh > /content/{i}.log 2>&1; echo \\\\$? > /content/{i}.rc\" >/dev/null 2>&1 &', shell=True)\nprint('job','started',sep='-')\n")
P
  # Start: a try can never start a job twice; when the machine's command channel (its kernel) hangs it is restarted, jobs go on (setsid).
  # Waiting: over the file channel, which works without the kernel.
  for k in 1 2 3 4; do timeout 45 "$C" exec -s $S -f "$t/a.py" 2>&1 | grep -q job-started && break; [ $k = 2 ] && timeout 60 "$C" restart-kernel -s $S >/dev/null 2>&1; sleep 4; [ $k -lt 4 ]; done || { echo "no connection to the machine"; exit 3; }
  f=0; for k in $(seq $(( ${LONG:-20} * 8 )) ); do sleep 8; l=$(timeout 40 "$C" ls -s $S /content 2>/dev/null)
    grep -qF "$id.sh" <<<"$l" || { f=$((f+1)); [ $f -lt 5 ] && continue; grep -q '\.sh' <<<"$l" && { echo "the job is not on the machine: it is a new one"; exit 97; }; echo "machine lost"; exit 3; }; f=0
    grep -qF "$id.rc" <<<"$l" || continue
    timeout 40 "$C" download -s $S /content/$id.rc "$t/rc" >/dev/null 2>&1; timeout 120 "$C" download -s $S /content/$id.log "$t/log" >/dev/null 2>&1
    [ -s "$t/rc" ] && [ -e "$t/log" ] && { grep -v 'INFO\|WARNING' "$t/log" | tail -30 | cut -c1-300; exit "$(tr -d '[:space:]' < "$t/rc")"; }
  done; echo "still running after the longest wait: /content/$id.log"; exit 124;;
get) "$C" download -s $S "$W/$name/mk3/demo/$3" "$4" 2>&1 | tail -1; [[ ${PIPESTATUS[0]} == 0 ]] || exit 4; ls -la "$4";;
usage) "$C" usage | tail -3;;
*) sed -n 2,8p "$0";;
esac
