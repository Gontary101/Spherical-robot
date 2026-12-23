#!/bin/bash
# Do two graphics cards give the same picture? The same frames on both at the film's samples, then the light is compared (scene light, before the grade).
#   tools/two_cards.sh push 60 speed speed3 [more options of render.py]      frame 60 of push on the machines speed (T4) and speed3 (L4), about 3 minutes each when they are set up; exit 0: the same
# If they are the same for one frame of home and one of push, "mix_cards": true may go into film.json, and then one shot may be made on both kinds.
set -euo pipefail
cd "$(dirname "$0")/.."; s=$1 f=$2 a=$3 b=$4; shift 4; R=out/raw/measure/$s; K=out/two_cards; FPY=$(python3 paths.py FPY); mkdir -p $K; [ -d "$R" ] && mv "$R" "$K/kept_$s"
back() { rm -rf "$R"; [ -d "$K/kept_$s" ] && mv "$K/kept_$s" "$R" || true; }; trap back EXIT
for m in $a $b; do rm -rf "$K/$m" "$R"; GPU_SESSION=$m FILM_NAME=twocards python3 render.py --quality measure --shots "$s" --frames "$f:$((f + 1))" --unproven "$@"; mv "$R" "$K/$m"; done
$FPY tools/two_cards.py $K/$a $K/$b
