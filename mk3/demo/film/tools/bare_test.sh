#!/bin/bash
# Plays through a bare machine on one that is furnished:  tools/bare_test.sh <folder with the packed world> [frame]
#     tools/bare_test.sh clone [frame]        the way without Colab's scripts: what git holds (last commit), nothing else, then here.sh there; ROBOT_THERE=<folder> saves building the robot from the CAD
# Everything goes to an empty directory of its own over there (code, Blender, world, caches); one frame of the kerb shot must come back. Removes it all at the end.
cd "$(dirname "$0")/.."; P=${1:?folder}; K=${2:-50}; D=/content/bare; export FILM_NAME=bare FILM_VENV=$D/env FILM_PACK=$D/pack FILM=$PWD/out/film_bare.json; t0=$(date +%s)
sed 's/"t_kerb"/"t_bare"/' tools/film_kerb.json > $FILM
away() { python3 -c "
import sys; sys.argv = ['x']; import render as R; print(R.exec_there(\"import shutil, os; [shutil.rmtree(p, ignore_errors=True) for p in ('$D', '/content/w/bare')]; print('ANSWER', 'left' if os.path.exists('$D') or os.path.exists('/content/w/bare') else 'empty')\"))"; }
if [ "$P" = clone ]; then
  away; T=$(mktemp -d); (cd ../../.. && git archive --format=tar.gz HEAD) > $T/clone.tgz; echo "clone of $(git rev-parse --short HEAD), $(du -h $T/clone.tgz | cut -f1)"; ./up.sh $T/clone.tgz clone.tgz || exit 1
  $(python3 paths.py GPU_SH) run bare "set -e; mkdir -p $D/clone; cd $D/clone; tar xzf /content/w/bare/mk3/demo/clone.tgz; export HOME=$D/home MK3_VENV=$D/env UV_CACHE_DIR=$D/uv XDG_CACHE_HOME=$D/cache; mkdir -p \$HOME; unset BPY FPY CAMPUS
${ROBOT_THERE:+export ROBOT=$ROBOT_THERE}
bash mk3/demo/film/here.sh kerb $K:$((K + 1)); ls -la mk3/demo/film/out/*.jpg"; r=$?
  echo "from a clone to a finished picture: $(( $(date +%s) - t0 )) s; $([ $r = 0 ] && echo WORKS || echo FAILED)"; rm -rf $T; exit $r      # look at the picture, then: tools/bare_test.sh away
fi
[ "$P" != away ] || { away; exit; }
away; rm -rf out/raw/final/t_bare; python3 render.py --shots t_bare --frames $K:$((K + 1)) --pack "$P" --stats --slice 900; r=1; [ -s out/raw/final/t_bare/f$(printf %04d $K).exr ] && r=0
echo "from an empty folder to a finished frame here: $(( $(date +%s) - t0 )) s; $([ $r = 0 ] && echo WORKS || echo FAILED)"; away; rm -f $FILM; exit $r
