#!/bin/bash
# The film on several rented machines side by side: one queue for each, all from the same list, blocks of 24 frames.
#   tools/cards.sh "speed speed2 speed3" [options of render.py, for example --scene /content/scenes/campus_j6.blend --studio /content/scenes/workshop.blend, or --pack <folder> for bare machines]
# Without options for the quality: final. Each queue writes out/render_<machine>.log and ends when nothing is left that it could do. The same command again goes on after any stop: machines whose queue still runs are left alone.
#   python3 render.py status          who has done what          GPU_SESSION=speed2 python3 render.py stop          one machine ends after its present slice
set -uo pipefail
cd "$(dirname "$0")/.."; mkdir -p out; M=${1:?machines, for example "speed speed2"}; shift
for m in $M; do
  if [ -s "out/queue.$m" ] && grep -qa render.py "/proc/$(cat "out/queue.$m")/cmdline" 2>/dev/null; then echo "$m: runs already"; continue; fi
  GPU_SESSION=$m setsid nohup python3 render.py "$@" >> "out/render_$m.log" 2>&1 < /dev/null & sleep 2; echo "$m: started, out/render_$m.log"
done
