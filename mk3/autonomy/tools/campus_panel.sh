#!/bin/bash
# Run only after freezing a bundle and specifying its expected trial list.
# Execute in an extracted campus bundle with one output folder per host.
set -eu
if [ "$#" -lt 4 ]; then
    echo 'Usage: bash mk3/autonomy/tools/campus_panel.sh MANIFEST_SHA256 FOLDER MISSION SEED [...]' >&2
    exit 2
fi
manifest=$1
folder=$2
mission=$3
shift 3
case "$mission" in
    daily_round|follow_me) ;;
    *) echo "Invalid mission" >&2; exit 2 ;;
esac
test "$(sha256sum SHA256SUMS | cut -d' ' -f1)" = "$manifest"
sha256sum --quiet -c SHA256SUMS
for seed in "$@"; do
    [[ "$seed" =~ ^(0|[1-9][0-9]*)$ ]] || exit 2
done
mkdir "$folder"
printf '%s\n' "$manifest" "$mission" "$@" > "$folder/requested.txt"
for seed in "$@"; do
    dest="$folder/$mission-$seed"
    if [ -e "$dest.log" ]; then
        echo "Duplicate seed $seed" >&2
        exit 2
    fi
    status=0
    bash run.sh "$mission" --seed "$seed" --output "$dest" >"$dest.log" 2>&1 || status=$?
    printf '%s\n' "$status" >"$dest.status"
done
"${PYTHON:-python}" mk3/autonomy/tools/campus_report.py "$folder" "$mission" \
    --manifest-sha256 "$manifest" --seeds "$@" > "$folder/summary.json"
