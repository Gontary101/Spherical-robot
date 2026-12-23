#!/bin/bash
# Makes a bare rented machine with a graphics card ready for the film: Blender and both scene files (town, workshop).
#   colab new -s speed --gpu L4 ; bare.sh speed ready     ready to render, about 5 minutes; then /content/scenes/<name>.blend and /content/bpyenv/bin/python are there
#   bare.sh speed [views]                                 also renders three pictures of the kerb camera at 1920x1080, 192 samples, and prints their seconds
#   bare.sh pack <folder>                                 makes the archive from all *.blend of a folder, once after every new town or workshop
#   bare.sh keep <session>                                fetches the render programs that the card has built (28 MB); the next machine with the same card and
#                                                         driver gets them and saves the 4 minutes before the first workshop frame
# Needs beside this script: gpu.sh, pack/scenes.tgz.* and pack/scenes.sha1 (from "pack"). Refuses to send scenes that demo/film/scenes.json does not name.
# Code, Blender and scenes go side by side, in one job that holds the queue of gpu.sh from the beginning: jobs of others start when everything is in place.
# PACK=<folder with another archive>: a scene on trial, that scenes.json does not name yet (test pictures only; the film refuses it).
# On a machine that has the scenes already only what is missing is done. TRY=1: rehearsal on a machine in use, everything new and apart in /content/try. Measured times: README.md in this folder.
E=$(cd "$(dirname "$0")" && pwd); P=${PACK:-$E/pack}; R=/home/user/Spherical-robot
if [ "$1" = pack ]; then
  cd "${2:?folder}" && ls *.blend >/dev/null || exit 2; mkdir -p $P; rm -f $P/scenes.tgz.* $P/scenes.sha1; sha1sum *.blend | tee $P/scenes.sha1.new
  tar ch *.blend | gzip -5 | split -b 40M -d - $P/scenes.tgz. && [ "${PIPESTATUS[*]}" = "0 0 0" ] && mv $P/scenes.sha1.new $P/scenes.sha1; du -shc $P/scenes.tgz.* | tail -1; exit
fi
KN='nvidia-smi --query-gpu=name,driver_version --format=csv,noheader | tr -d , | tr " " _'
if [ "$1" = keep ]; then
  S=${2:?session}; C=$E/../colabcli/c.sh; t=$(mktemp -d); trap 'rm -rf $t' EXIT
  printf 'import subprocess as s\nprint(s.run("""tar cz -C /var/tmp OptixCache_root > /content/kernels.tgz; echo KEPT $(%s) $(sha256sum < /content/kernels.tgz | cut -c1-64)""", shell=True, capture_output=True, text=True).stdout)\n' "$KN" > $t/k.py
  read -r _ k h < <(timeout 90 $C exec -s $S -f $t/k.py 2>&1 | grep ^KEPT); [ -n "$h" ] || { echo "no answer from the machine"; exit 3; }
  $C download -s $S /content/kernels.tgz $t/k.tgz >/dev/null 2>&1; [ "$(sha256sum < $t/k.tgz | cut -c1-64)" = "$h" ] && mv $t/k.tgz $P/kernels.$k.tgz && ls -la $P/kernels.*; exit
fi
S=${1:?session}; C=$E/../colabcli/c.sh; export GPU_SESSION=$S; N=lead; T=/content${TRY:+/try}; B=$T/bare; SC=$T/scenes; PY=$T/bpyenv; KD=/var/tmp; [ -z "$TRY" ] || KD=$T/kernels
V=${2:-"f_kerb;3.05,1.15,0.28;2.9,-0.6,0.35;30;4|f_kerb2;3.05,1.16,0.28;2.9,-0.59,0.35;30;4|f_kerb3;3.05,1.17,0.28;2.9,-0.58,0.35;30;4"}
[ -s $P/scenes.sha1 ] || { echo "no archive: bare.sh pack <folder>"; exit 2; }
[ -n "$PACK" ] || for h in $(grep -oE '"[0-9a-f]{40}"' $R/mk3/demo/film/scenes.json | tr -d '"'); do grep -q "^$h" $P/scenes.sha1 || { echo "scenes.json names $h, which is not in the archive: bare.sh pack <folder>"; exit 2; }; done
t0=$(date +%s); say() { echo "[$(( $(date +%s) - t0 )) s] $*"; }; t=$(mktemp -d); trap 'rm -rf $t' EXIT
echo "before: $($E/gpu.sh usage | tr '\n' ' ')"
cat > $t/m.py <<P
import os, subprocess as s
os.makedirs("$B/in", exist_ok=True); os.makedirs("$SC", exist_ok=True)
print("machine", s.run("nvidia-smi --query-gpu=name,memory.total --format=csv,noheader; nproc; free -g | sed -n 2p", shell=True, capture_output=True, text=True).stdout.split())
print("kernels", s.run('''$KN''', shell=True, capture_output=True, text=True).stdout.strip())
open("$B/want", "w").write("""$(cat $P/scenes.sha1)
""")
print("scenes", "there" if s.run("cd $SC && sha1sum -c --quiet $B/want", shell=True, capture_output=True).returncode == 0 else "missing")
P
for k in 1 2 3; do timeout 90 $C exec -s $S -f $t/m.py > $t/m 2>&1; grep "^machine\|^scenes" $t/m && break; [ $k = 3 ] && { echo "no answer from the machine"; exit 3; }; sleep 4; done
K=$(ls $P/kernels.$(sed -n 's/^kernels //p' $t/m).tgz 2>/dev/null); sha256sum $P/scenes.tgz.* $K | sed "s|$P/||" > $t/all.sha256; n=$(wc -l < $t/all.sha256)
cat > $t/job <<J
set -e; b=\$(date +%s); at() { echo "[machine \$(( \$(date +%s) - b )) s] \$*"; }
MK3_VENV=$PY bash ../cloud/setup.sh python > $B/setup.log 2>&1 && at "Blender installed" & w=\$!
if ! (cd $SC && sha1sum -c --quiet $B/want >/dev/null 2>&1); then
  until [ "\$(cat $B/in/all.sha256 2>/dev/null | wc -l)" -ge $n ]; do [ -e $B/in/stop ] && { echo "parts missing"; exit 7; }; sleep 1; done; at "all parts here"
  (cd $B/in; sha256sum -c --quiet all.sha256; cat scenes.tgz.* | tar xz -C $SC; rm scenes.tgz.* all.sha256
   if ls kernels.*.tgz >/dev/null 2>&1; then [ -e $KD/OptixCache_root ] || { mkdir -p $KD; tar xz -C $KD -f kernels.*.tgz; }; rm kernels.*.tgz; fi); (cd $SC; sha1sum -c $B/want)
fi; at "scenes in place"
wait \$w || { tail -5 $B/setup.log; exit 5; }
[ '$V' = ready ] && exit 0
$PY/bin/python shots.py out/bare '$V' 1920x1080 192 \$(ls $SC/campus*.blend | tail -1) > $B/shots.log 2>&1 || { tail -5 $B/shots.log; exit 6; }
grep 'device\|graphics memory' $B/shots.log; at "frames done"
J
{ $E/gpu.sh sync $N > $t/sync || { tail -2 $t/sync; exit 4; }; say "code sent"; $E/gpu.sh run $N "$(cat $t/job)" > $t/out 2>&1; } & job=$!
send() { for k in 1 2 3 4; do timeout 240 $C upload -s "$1" "$2" "$3/$(basename "$2")" 2>&1 | grep -q Uploaded && exit 0; sleep 2; done; echo "not sent: $2"; exit 255; }; export -f send; export C
if grep -q "scenes missing" $t/m; then
  ls $P/scenes.tgz.* $K | xargs -P ${LINES_UP:-6} -I{} bash -c "send $S {} $B/in" || { touch $t/stop; bash -c "send $S $t/stop $B/in"; echo "parts missing: stop"; wait $job; exit 7; }
  bash -c "send $S $t/all.sha256 $B/in" || exit 7; say "scenes sent, $(du -shc $P/scenes.tgz.* $K | tail -1 | cut -f1)"
fi
wait $job; r=$?; cat $t/out 2>/dev/null; say "$([ $r = 0 ] && echo "MACHINE READY" || echo "NOT READY, exit $r")"; echo "after: $($E/gpu.sh usage | tr '\n' ' ')"
[ $r = 0 ] && [ "$V" != ready ] && for n in $(tr '|' '\n' <<<"$V" | cut -d';' -f1); do $E/gpu.sh get $N world/out/bare/$n.exr $P/lead_$n.exr | tail -1; done; exit $r
