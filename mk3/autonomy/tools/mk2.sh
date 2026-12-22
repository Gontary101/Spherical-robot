# mk2.sh <seed0> <episodes> <out.json> [scenarios ...]: Mk2 as published (rl/lowlevel_pipeline.py, loco31m), one process
R=/home/user/Spherical-robot; B=$R/rl/runs/nav2/bench
s=$1; n=$2; o=$3; shift 3
eval "$(python - <<P
import json,shlex
r=json.load(open('$B/pipeline_loco31m.json'))
for k,v in r['env'].items(): print('export %s=%s'%(k,shlex.quote(str(v))))
for k,j in (('GYRA_LOW','low'),('GYRA_RESP','resp'),('GYRA_SYSID','sysid')): print('export %s=%s'%(k,shlex.quote('$R/'+r[j])))
P
)"
export GYRA_SEED0=$s
cd $R; a=(); [ $# -gt 0 ] && a=(--scenarios "$@")
exec nice -n 15 python rl/diagnose_nav.py --nav mpc --shield --episodes $n --procs 1 --low $GYRA_LOW --out $o "${a[@]}"
