#!/bin/bash
# From a bare Colab machine to finished frames of the kerb camera:  bare.sh <session> [views]      needs pack/j6/j6.tar.* (packed J6 scene) beside this script.
# Prints the seconds of the first frame (with building the kernels and loading the scene) and of the following ones (what a frame of the film costs, without robot and people).
S=${1:?session}; E=$(cd "$(dirname "$0")" && pwd); C=$E/../colabcli/c.sh; export GPU_SESSION=$S
V=${2:-"f_kerb;3.05,1.15,0.28;2.9,-0.6,0.35;30;4|f_kerb2;3.05,1.16,0.28;2.9,-0.59,0.35;30;4|f_kerb3;3.05,1.17,0.28;2.9,-0.58,0.35;30;4"}
t0=$(date +%s); say() { echo "[$(( $(date +%s) - t0 )) s] $*"; }
printf 'import os\nos.makedirs("/content/pack", exist_ok=True); print("machine", os.popen("nvidia-smi --query-gpu=name --format=csv,noheader").read().strip())\n' > /tmp/bare_$$.py
timeout 90 $C exec -s $S -f /tmp/bare_$$.py | grep machine; rm /tmp/bare_$$.py
[ -n "$HAVE" ] || for f in $E/pack/j6/j6.tar.*; do $C upload -s $S $f /content/pack/$(basename $f) 2>&1 | tail -1 | cut -c1-120; done; say "scene sent"
$E/gpu.sh sync lead || exit 4; say "code sent"
$E/gpu.sh run lead "set -e; [ -f out/pack/campus.blend ] || { mkdir -p out; cat /content/pack/j6.tar.* | tar x -C out; }; bash ../cloud/setup.sh python; python shots.py out/bare '$V' 1920x1080 192 out/pack/campus.blend 2>&1 | grep 'device\|graphics memory'"; r=$?; say "done, exit $r"
n=${V%%;*}; $E/gpu.sh get lead world/out/bare/$n.exr $E/pack/$n.exr; exit $r
