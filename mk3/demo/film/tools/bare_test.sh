#!/bin/bash
# Plays through a bare machine on one that is furnished:  tools/bare_test.sh <folder with the packed world> [frame]
# The way without Colab's scripts, from a clone: tools/bare_clone.py.
# Everything goes to an empty directory of its own over there (code, Blender, world, caches); one frame of the kerb shot must come back. Removes it all at the end.
cd "$(dirname "$0")/.."; P=${1:?folder}; K=${2:-50}; D=/content/bare; export FILM_NAME=bare FILM_VENV=$D/env FILM_PACK=$D/pack FILM=$PWD/out/film_bare.json; t0=$(date +%s)
sed 's/"t_kerb"/"t_bare"/' tools/film_kerb.json > $FILM
away() { python3 -c "
import sys; sys.argv = ['x']; import render as R; print(R.exec_there(\"import shutil, os; [shutil.rmtree(p, ignore_errors=True) for p in ('$D', '/content/w/bare')]; print('ANSWER', 'left' if os.path.exists('$D') or os.path.exists('/content/w/bare') else 'empty')\"))"; }
[ "$P" != away ] || { away; exit; }
away; rm -rf out/raw/final/t_bare; python3 render.py --shots t_bare --frames $K:$((K + 1)) --pack "$P" --stats --slice 900; r=1; [ -s out/raw/final/t_bare/f$(printf %04d $K).exr ] && r=0
echo "from an empty folder to a finished frame here: $(( $(date +%s) - t0 )) s; $([ $r = 0 ] && echo WORKS || echo FAILED)"; away; rm -f $FILM; exit $r
