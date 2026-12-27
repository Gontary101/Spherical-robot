#!/bin/bash
# Run from the extracted campus31, campus32 or campus33 directory. Each output must be new.
# Keep each numerical verdict, including nonzero statuses. The driver
# itself reports execution failures. It does not publish or extract clips.
set -eu
if [ "$#" -ne 2 ]; then
    echo 'Usage: bash campus_guide_trial.sh prefix|full 0|1|2' >&2
    exit 2
fi
py=${PYTHON:-python}
export PYTHON="$py"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1 OPENBLAS_CORETYPE=Haswell
export PYTHONPATH=$PWD/mk3/autonomy
index=$(sha256sum SHA256SUMS | cut -d' ' -f1)
horizon=106
extra=()
case "$index" in
    84b8f60efda0e17ab3f18e1f7a3a66080524e116197856baa2653c909997b622) ;; # campus31
    512f8f5b47bc98d38634c16dc4ae2543d343147118a2b0ecfdf571ce38847184) ;; # campus32
    8888326d22efa57c0cfdd5ce0f22e3c06f99d00d22f3fbd87790f0916f9e3a6d) # campus33
        horizon=189
        extra=(--yield-front) ;;
    *) echo "Unknown guide trial package" >&2; exit 2 ;;
esac
sha256sum --quiet -c SHA256SUMS
stage=$1
seed=$2
case "$stage" in
    prefix) time_args=(--until "$horizon") ;;
    full) time_args=() ;;
    *) echo "Use prefix or full" >&2; exit 2 ;;
esac
out="$stage-$seed"
options=(--guide-pass --lane-clearance --street-clearance --aisle-priority --guide-skate --guard-merge --turn-landing --shadow-search --hold-merge --guide-stride --lane-pass --protect-sightline --visible-bend --lane-queue --yield-progress --guide-departure --guide-detour --guide-approach --guide-traffic "${extra[@]}")
case "$seed" in
    0) ;;
    1|2) options+=(--depth-seed "$seed") ;;
    *) echo "Use 0, 1 or 2" >&2; exit 2 ;;
esac
mkdir "$out"
check() {
    local rc=0 name=$1
    shift
    "$@" || rc=$?
    echo "$rc" > "$out/$name.status"
}
check trial bash run.sh follow_me --seed 0 --record "${time_args[@]}" "${options[@]}" --output "$out/follow_me-0" > "$out/trial.log" 2>&1
tail -1 "$out"/trial.log
test -s "$out/follow_me-0/metrics.json"
check aggregate "$py" mk3/autonomy/tools/campus_report.py "$out" follow_me --manifest-sha256 "$index" "${options[@]}" --seeds 0 > "$out/summary.json"
rec="$out"/follow_me-0/follow_me.json
test -s "$rec"
for audit in cadence contacts sweep; do
    check "$audit" "$py" "mk3/autonomy/tools/campus_$audit.py" "$rec" --out "$out/$audit.json" > "$out/$audit.log" 2>&1
done
sha256sum "$rec" "$out"/follow_me-0/{start,metrics}.json > "$out/result.sha"
grep -H . "$out"/*.status
