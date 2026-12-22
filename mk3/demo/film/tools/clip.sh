#!/bin/bash
# clip.sh <raw dir> <out.mp4> : grade the frames that are there and encode
T=/tmp/claude-0/s/525340786753/scratchpad/film; d=$(mktemp -d -p $T); cat > $d/g.py <<'P'
import sys,glob,cv2,numpy as np,multiprocessing as mp; sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/film'); import finish as X
def one(a): i,f,o=a; cv2.imwrite(o,(X.grade(X.exr(f),i)[...,::-1]*65535).astype(np.uint16))
if __name__=='__main__':
    F=sorted(glob.glob(sys.argv[1]+'/f*.exr'))
    with mp.Pool(2) as p: p.map(one,[(i,f,f'{sys.argv[2]}/{i:04d}.png') for i,f in enumerate(F)])
P
nice -n 12 $T/pyenv/bin/python $d/g.py "$1" $d && ffmpeg -v error -y -framerate 24 -i $d/%04d.png -c:v libx264 -crf 14 -preset slow -pix_fmt yuv420p "$2"; cp $d/0006.png ${2%.mp4}_6.png; rm -r $d; ls -la "$2"
