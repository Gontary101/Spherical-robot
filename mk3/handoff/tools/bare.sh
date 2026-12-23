#!/bin/bash
# From a bare Colab machine to finished frames of the kerb camera:  bare.sh <session> [views]
# Needs beside this script: gpu.sh, pack/j6/j6.tar.* (the packed town J6 in parts of 40 MB), pack/j6.sha256; optional: pack/ws/*.blend (packed workshops).
# One job on the machine installs Blender while the parts are still arriving, so that the card waits as little as possible. The job holds the
# queue of gpu.sh from the beginning: jobs of others start when everything is in place. Leaves /content/scenes/campus_j6.blend and the workshops.
# Prints the card, the price, the seconds of every step, of the first frame (loading, kernels) and of the following ones (what a frame of the film costs).
# NAME=x: rehearsal on a machine in use; everything new and apart in /content/w/x and /content/bare_x, nothing of others is touched.
S=${1:?session}; E=$(cd "$(dirname "$0")" && pwd); C=$E/../colabcli/c.sh; export GPU_SESSION=$S; N=${NAME:-lead}
V=${2:-"f_kerb;3.05,1.15,0.28;2.9,-0.6,0.35;30;4|f_kerb2;3.05,1.16,0.28;2.9,-0.59,0.35;30;4|f_kerb3;3.05,1.17,0.28;2.9,-0.58,0.35;30;4"}
SHA=ce800897e80c4f71414fbb81e2e5800b00904d91; B=/content/bare_$N; SC=/content/scenes; PY=/content/bpyenv; [ "$N" = lead ] || { SC=$B/scenes; PY=$B/env; }
t0=$(date +%s); say() { echo "[$(( $(date +%s) - t0 )) s] $*"; }; t=$(mktemp -d); trap 'rm -rf $t' EXIT
echo "before: $($E/gpu.sh usage | tr '\n' ' ')"
printf 'import os\nos.makedirs("%s/in", exist_ok=True); os.makedirs("%s", exist_ok=True); print("machine", os.popen("nvidia-smi --query-gpu=name,memory.total --format=csv,noheader; nproc; free -g | sed -n 2p").read().split())\n' $B $SC > $t/m.py
for k in 1 2 3; do timeout 90 $C exec -s $S -f $t/m.py 2>&1 | grep machine && break; [ $k = 3 ] && { echo "no answer from the machine"; exit 3; }; sleep 4; done
cat > $t/job <<J
set -e; b=\$(date +%s); at() { echo "[machine \$(( \$(date +%s) - b )) s] \$*"; }
MK3_VENV=$PY bash ../cloud/setup.sh python > $B/setup.log 2>&1 && at "Blender installed" & w=\$!
until [ "\$(cat $B/in/all.sha256 2>/dev/null | wc -l)" -ge $(wc -l < $E/pack/j6.sha256) ]; do [ -e $B/in/stop ] && { echo "parts missing"; exit 7; }; sleep 1; done; at "all parts here"
cd $B/in; sha256sum -c --quiet all.sha256; cat j6.tar.* | tar x -C $B; mv $B/pack/campus.blend $SC/campus_j6.blend; ls *.blend >/dev/null 2>&1 && mv *.blend $SC/; rm j6.tar.*
echo "$SHA  $SC/campus_j6.blend" | sha1sum -c; at "scene in place"; cd - >/dev/null
wait \$w || { tail -5 $B/setup.log; exit 5; }
$PY/bin/python shots.py out/bare '$V' 1920x1080 192 $SC/campus_j6.blend > $B/shots.log 2>&1 || { tail -5 $B/shots.log; exit 6; }
grep 'device\|graphics memory' $B/shots.log; nvidia-smi --query-gpu=name,memory.total,power.limit,driver_version --format=csv,noheader; at "frames done"
J
{ $E/gpu.sh sync $N > $t/sync || { tail -2 $t/sync; exit 4; }; say "code sent"; $E/gpu.sh run $N "$(cat $t/job)" > $t/out 2>&1; } & job=$!        # code and scene go up side by side
send() { for k in 1 2 3 4; do timeout 150 $C upload -s "$1" "$2" "$3/$(basename "$2")" 2>&1 | grep -q Uploaded && exit 0; sleep 2; done; echo "not sent: $2"; exit 255; }; export -f send; export C
ls $E/pack/j6/j6.tar.* $E/pack/ws/*.blend 2>/dev/null | xargs -P ${LINES_UP:-6} -I{} bash -c "send $S {} $B/in" || { touch $t/stop; bash -c "send $S $t/stop $B/in"; echo "parts missing: stop"; wait $job; exit 7; }
cp $E/pack/j6.sha256 $t/all.sha256; bash -c "send $S $t/all.sha256 $B/in" || exit 7; say "scene sent, $(du -shc $E/pack/j6 $E/pack/ws 2>/dev/null | tail -1 | cut -f1)"
wait $job; r=$?; cat $t/out; say "done, exit $r"; echo "after: $($E/gpu.sh usage | tr '\n' ' ')"
[ $r = 0 ] && for n in $(tr '|' '\n' <<<"$V" | cut -d';' -f1); do $E/gpu.sh get $N world/out/bare/$n.exr $E/pack/${N}_$n.exr | tail -1; done; exit $r
