#!/bin/bash
# Execute from a fresh extracted package directory with PYTHON and the source archive.
set -eu
if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
    echo 'Usage: bash campus_guide.sh ARCHIVE [--default-corners|--depth-seed=N]' >&2
    exit 2
fi
py=${PYTHON:-python}
archive=$(realpath "$1")
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1 OPENBLAS_CORETYPE=Haswell
export PYTHONPATH=$PWD/mk3/autonomy
options=(--guide-pass --lane-clearance --street-clearance --aisle-priority --guide-skate)
case "$(sha256sum "$archive" | cut -d" " -f1)" in
    74ef4aa301f9fbadb879bbc06e65bf554955ee6fefc8739049cf637065b83bf7)
        index=5bff139b8ee6018169b57f6d9868d87c7c85616c03e005e482a43441dc03601e
        case "${2-}" in
            "") options=(--guide-pass --guide-wait --lane-clearance --street-clearance --aisle-priority --guide-skate) ;;
            --default-corners) ;;
            *) echo "Invalid corner option" >&2; exit 2 ;;
        esac ;;
    0a56120b82a826063f0a6d756eede32d130ed3df562e64d3688eaa698ed23901)
        index=3cb868dbefcc213ed6babeb19f720c94c1d8d16929269af51270ce07404a7292
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing) ;;
    f74f30c9cb4f2f683eee7affd36d00e52bda0ff6a2e560a768c706415404b666)
        index=c0bf1e6609ef73a77c334b301a9d170119fb8f2b3fe5b303dd87adeb0030f9d4
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing --shadow-search) ;;
    daba93724d4fa987f8370dc8030cc2142717fbca46cb7b3b984fc1b7ee68dc44)
        index=6e572ce4b41cb8f56cd32602d61720935c1c8de3444425767a28cea0f6d7fba5
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing --shadow-search --hold-merge --guide-stride) ;;
    99f91ff5fbf1c6362e1ab667d23cb709c4bef61ee6544abcd8918fc73ea47b5c)
        index=c607d1527b78c0e3f966c5c9e3426c85f53136c0e4cedcfee13e7dde810f32b9
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing --shadow-search --hold-merge --guide-stride --lane-pass) ;;
    59d742ba0dc03f3a044d94fcc4b3bfdc8f7ad85972748d89dcbaf83382f4dcec)
        index=a236da95665277d1d6013ab3fa324294d32f4eb9de5d4f20d99a3c2392cf93f3
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing --shadow-search --hold-merge --guide-stride --lane-pass --protect-sightline) ;;
    0d7b408fe7092b9a3614fd91cd1e98b668250515c1353c85aa8e0812db107d27)
        index=7abfe4ac504129156d462ce546a9ea7d3ce87aad137eada09a5859430bb9755f
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing --shadow-search --hold-merge --guide-stride --lane-pass --protect-sightline --visible-bend) ;;
    7a4608529b4a1345adfd55b3475c774e68ccc9a900a4b1678d231e49ecbf21e2)
        index=74df40009cdf59b1be43ce3a8cdfcb1054c4409c470a5f696d7289f963e62a93
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing --shadow-search --hold-merge --guide-stride --lane-pass --protect-sightline --visible-bend --lane-queue --yield-progress) ;;
    0fa23dba4016f67244a3d5a133e72f94770885feb9e7c1d31cf58a56fa55a245)
        index=78801c43812d88a69e8e90c00adb137443b5e1fda2e9823e57dd52c92c5a31fb
        test "$#" -eq 1
        options+=(--guard-merge --turn-landing --shadow-search --hold-merge --guide-stride --lane-pass --protect-sightline --visible-bend --lane-queue --yield-progress --guide-departure) ;;
    d4c1d616ec94725a165b2ed04f865e474ad8dc4f837e808a5acdd0c84100d12c)
        index=9fcb54b63e6d4c2812012490b50580ad0984fc8fae5f54b15a60b85fbbc8e022
        options+=(--guard-merge --turn-landing --shadow-search --hold-merge --guide-stride --lane-pass --protect-sightline --visible-bend --lane-queue --yield-progress --guide-departure --guide-detour)
        if [ "$#" -eq 2 ]; then
            [[ "$2" =~ ^--depth-seed=[0-9]+$ ]] || { echo "Use --depth-seed=N" >&2; exit 2; }
            options+=("$2")
        fi ;;
    *) echo "Unknown guide package" >&2; exit 2 ;;
esac
test "$(sha256sum SHA256SUMS | cut -d" " -f1)" = "$index"
sha256sum --quiet -c SHA256SUMS
mkdir panel
out=panel/follow_me-0
run_check() {
    local rc=0
    local name=$1
    shift
    "$@" || rc=$?
    printf '%s\n' "$rc" >"$name.status"
}
export PYTHON="$py"
run_check "$out" bash run.sh follow_me --seed 0 "${options[@]}" --record --keep --output "$out"
check=mk3/autonomy/tools
run_check panel/aggregate "$py" "$check"/campus_report.py panel follow_me --manifest-sha256 "$(sha256sum SHA256SUMS|cut -d' ' -f1)" "${options[@]}" --seeds 0 >panel/summary.json
if [ ! -s "$out/follow_me.json" ]; then
    echo 'No complete recording. Retain the logs and metrics.' >&2
    exit 2
fi
run_check panel/clips "$py" "$check"/campus_round.py "$out"/follow_me.json "$out"/metrics.json clips --archive "$archive" --guide >panel/clips.log
run_check panel/cadence "$py" "$check"/campus_cadence.py "$out"/follow_me.json --out cadence.json >panel/cadence.log
run_check panel/contacts "$py" "$check"/campus_contacts.py "$out"/follow_me.json --out contacts.json >panel/contacts.log
"$py" - <<'PY'
import json,zipfile,hashlib
from pathlib import Path
artifacts=[Path(n) for n in ('clips.zip','cadence.json','contacts.json','panel/summary.json','panel/follow_me-0/start.json','panel/follow_me-0/metrics.json')]
artifacts+=sorted(Path('panel').glob('*.status'))
with zipfile.ZipFile('evidence.zip','x',zipfile.ZIP_DEFLATED) as z:
    for p in artifacts:
        if p.exists():z.write(p,p.as_posix())
status={k.stem:int(k.read_text()) for k in Path('panel').glob('*.status')}
print('evidence.zip',hashlib.sha256(Path('evidence.zip').read_bytes()).hexdigest(),status)
raise SystemExit(int(len(status)!=5 or any(status.values()) or not all(p.is_file() for p in artifacts)))
PY
