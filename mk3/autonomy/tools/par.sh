# par.sh <job name> '<command>': two cores on whichever rented machine is free first, in mk3/autonomy/tools of the copy "navx", control's c5.
# COPY=<name>: another copy than "navx" (one per state of the code). Several at a time are fine. The end of the output comes back; print the results. First: CPU_SESSION=any cpu.sh sync navx <folders cad, sim and rl with Mk2's files>
CPU_SESSION=${CPU_SESSION:-any} bash "$(dirname "$0")/../../handoff/tools/cpu.sh" run "${COPY:-navx}" 2 "X=/content/w/${COPY:-navx}; for p in same same_any; do [ -d /content/\$p ] && export PYTHONPATH=/content/\$p; done; export AUT=\$X/mk3/autonomy GYRA_MK3_SNAPSHOT=\$X/mk3/autonomy/tools/c5; cd \$X/mk3/autonomy/tools && mkdir -p log && { $2
}"
