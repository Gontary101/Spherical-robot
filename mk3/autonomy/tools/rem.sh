# rem.sh <cores> '<command>': on the rented machine, in mk3/autonomy/tools, with control's c5 (first: cpu.sh sync nav)
bash "$(dirname "$0")/../../handoff/tools/cpu.sh" run nav $1 "export AUT=/content/w/nav/mk3/autonomy GYRA_MK3_SNAPSHOT=/content/w/nav/mk3/autonomy/tools/c5; mkdir -p log; cd mk3/autonomy/tools; mkdir -p log; $2"
