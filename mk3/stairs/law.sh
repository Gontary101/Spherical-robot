# law.sh table n seed0 laws...: the same climbs with several tyre laws, written edge@flat (- = measured edge law; flat 1 = measured), 2 processes each, side by side. PEAK in N
T=$1; n=$2; s=$3; shift 3; mkdir -p law; J=${JL:-2}
EDGE= N=7 python3 cl.py up 128.6 320 $T 1 $s > /dev/null
for l in "$@"; do ( e=${l%@*}; F=${l#*@}; o=law/$(echo $T$l | tr '/' _); export FLAT=$F; [ "$e" = - ] && unset EDGE || export EDGE=$e; N=7 J=$J SAVE=$o.npy python3 cl.py up 128.6 320 $T $n $s > $o.txt; echo "$l $(tail -1 $o.txt)" ) & done; wait
