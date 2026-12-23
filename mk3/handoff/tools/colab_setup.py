import subprocess, os
C="c9a7d911"
sh='''set -e
cd /content; export MPLBACKEND=Agg
test -d robot/mk3 || (git init -q robot && cd robot && git remote add origin https://github.com/Gontary101/Spherical-robot && git fetch -q --depth 1 origin SHA && git checkout -q FETCH_HEAD)
date +%s > t0
bash robot/mk3/demo/cloud/setup.sh
date +%s > t1
echo SETUP_OK
bpyenv/bin/python robot/mk3/demo/cloud/bench.py --views stairs,square,lobby,kerb --out /content/colab_result
echo BENCH_OK
'''.replace("SHA",os.environ.get("SHA","c9a7d9198e6a9d825911e54b97e0cfbf453b6963"))
open("/content/run.sh","w").write(sh)
subprocess.Popen("nohup bash /content/run.sh > /content/run.log 2>&1 &",shell=True); print("started")
