#!/bin/bash
# Compare one complete development run and its independently observed replay.
# Launch from the original, unmodified simulation package, on the same host.
# Args: case, simulation ZIP, manifest, original folder, replay folder, output.
set -eu
[ "$#" -eq 6 ] || { echo 'need case archive manifest original replay output' >&2; exit 2; }
tools=$(cd "$(dirname "$0")" && pwd)
py=${PYTHON:-python}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1 OPENBLAS_CORETYPE=Haswell
export PYTHONPATH="$PWD/mk3/autonomy:$PWD/mk3/demo/film"
case "$1" in
    daily41B|daily41C) manifest=f739a8ebc84d6acab31b8773b9bdcc392a048b5747042118f489415c10c20216 ;;
    daily40B|daily40C) manifest=8b9dbabcf8deea36cba2aef3b52904431978da05d2067ced5cd41f9acda461c7 ;;
    daily39B|daily39C) manifest=2fd737c15762c9732133efe78a3cdaeda4076a24024424ed534102e3a3fcdcbb ;;
    daily38B|daily38C) manifest=2a883f899bcc67f294b2322d283b3e0b0083fa89d08eda0d9ffdab37a0084bdd ;;
    daily34B|daily34C|daily35C|daily36B) manifest=2007254fa52b96ab2c63b6088efa412309d44e7d7dcda9397f709138f08160aa ;;
    *) echo "not a development case: $1" >&2; exit 2 ;;
esac
case "$1" in
    daily41B|daily41C) (cd "$tools" && sha256sum --quiet -c KIT.SHA256) ;;
esac
test "$(sha256sum "$3" | cut -c1-64)" = "$manifest"
sha256sum --quiet -c SHA256SUMS
test -s "$5/impact.json"
mkdir "$6" "$6/proof"
p="$6/proof"
cp "$3" "$p/manifest.json"
cp "$5/impact.json" "$p/impact.json"
case "$1" in
    daily39B|daily39C|daily40B|daily40C|daily41B|daily41C)
        test -s "$4/impact.json"
        test ! "$4/impact.json" -ef "$5/impact.json"
        cp "$4/impact.json" "$p/original_impact.json"
        ;;
esac
check=("$py" "$tools/campus_replay.py" --case "$1" --reference "$p/manifest.json" --impact "$p/impact.json")
status=0
"${check[@]}" "$4" --out "$p/original.json" || status=$?
test -s "$p/original.json"
"${check[@]}" "$5" --original "$p/original.json" --out "$p/replay.json" || status=$?
test -s "$p/replay.json"
if [ "$status" -ne 0 ]; then
    echo "daily review failed, retaining reports" >&2
    exit "$status"
fi
case "$1" in
    daily40B|daily40C|daily41B|daily41C)
        "$py" "$tools/campus_clock.py" "$4/daily_round.json" "$5/daily_round.json" "$p"
        ;;
esac
case "$1" in
    daily41B|daily41C)
        cp "$tools/KIT.SHA256" "$p/"
        # Both recordings have identical complete 50 Hz telemetry, verified
        # by campus_clock. The original source SHA travels with each screen.
        "$py" "$tools/campus_barrier.py" "$4/daily_round.json" --out "$p/barrier.json"
        "$py" "$tools/campus_sweep.py" "$4/daily_round.json" --out "$p/sweep.json"
        ;;
esac
"$py" "$tools/campus_round.py" "$4/daily_round.json" "$4/metrics.json" "$6/checked" --archive "$2" --proof "$p"
case "$1" in
    daily41B|daily41C) cp "$p/actor_clock.json" "$p/barrier.json" "$p/sweep.json" "$p/KIT.SHA256" "$6/checked/" ;;
    daily40B|daily40C) cp "$p/actor_clock.json" "$6/checked/actor_clock.json" ;;
esac
