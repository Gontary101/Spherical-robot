#!/bin/bash
# final.sh <commit>: the whole freeze run of that commit on the rented machine "cad", 8 cores; the directory comes back to arm/final/<commit>.back/frz; then freeze.py --work <that> --copy
set -e; export CPU_SESSION=cad; R=/home/user/Spherical-robot; S=/tmp/claude-0/s/525340786753/scratchpad; C="bash $S/env/cpu.sh"; F=$S/arm/final/$1; n=final_$1
[ -d $F/frz ] || { mkdir -p $F; cp $S/arm/remote/setup.sh $F/; python3 $R/mk3/cad/freeze.py --rev $1 --work $F/frz --prepare; }
$C sync $n $F
$C run $n 8 "bash $1/setup.sh && Z=/content/w/$n/$1/frz && /content/venv_cad/bin/python \$Z/tree/mk3/cad/freeze.py --work \$Z --jobs 8 > \$Z/run.log 2>&1; grep -E '^(passed|failed|not run)' \$Z/run.log | cut -c1-300" || true
$C get $n $1/frz $F.back.tgz && mkdir -p $F.back && tar xzf $F.back.tgz -C $F.back && ls $F.back/frz
