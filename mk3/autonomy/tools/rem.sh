# rem.sh <cores> '<command run in aut/>'
bash "$(dirname "$0")/../../handoff/tools/cpu.sh" run nav $1 "export AUT=/content/w/nav/mk3/autonomy GYRA_MK3_SNAPSHOT=/content/w/nav/aut/snap6; cd aut; $2"
