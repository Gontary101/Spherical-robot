#!/bin/bash
# up.sh <local file> <path below /content/w/${FILM_NAME:-film}/mk3/demo> : large files in parts of 40 MB, checked by sha1
#   up.sh ? <path> ... : size of each file as it is over there (0: missing)
C=/tmp/claude-0/s/525340786753/scratchpad/colabcli/c.sh; S=${GPU_SESSION:-speed}; t=$(mktemp -d); trap 'rm -rf $t' EXIT; 
if [ "$1" = "?" ]; then shift; echo "import os; print('SIZES', *[os.path.getsize(p) if os.path.exists(p) else 0 for p in ['/content/w/${FILM_NAME:-film}/mk3/demo/' + x for x in '$*'.split()]])" > $t/a.py; timeout 90 $C exec -s $S -f $t/a.py 2>&1 | grep SIZES; exit; fi
sum=$(sha1sum "$1" | cut -d' ' -f1); n=$(basename "$1")
split -b 40M -d "$1" $t/p_; for p in $t/p_*; do timeout 280 $C upload -s $S $p /content/up_$n.$(basename $p) 2>&1 | tail -1; done
cat > $t/a.py <<P
import subprocess as s
print(s.run("""D=/content/w/${FILM_NAME:-film}/mk3/demo/$2; mkdir -p \$(dirname \$D); cat /content/up_$n.p_* > \$D && rm /content/up_$n.p_*; sha1sum \$D""",shell=True,capture_output=True,text=True).stdout)
P
r=$(timeout 90 $C exec -s $S -f $t/a.py 2>&1); echo "$r" | grep -q $sum && echo "UPLOADED $2" || { echo "BAD: $r, wanted $sum"; exit 1; }
