#!/bin/bash
set -eu
prefix=$(dirname "$(realpath "$0")")
(cd "$prefix" && sha256sum --quiet -c SHA256SUMS)
ckpt=$(realpath "$1")
out=$(realpath -m "$2")
mkdir "$out"
export PYTHONPATH=$PWD/mk3/autonomy:$PWD/mk3/demo:$PWD/mk3/demo/world
export OPENBLAS_CORETYPE=Haswell OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1
for pilot in reference guarded;do
 args=()
 if [ "$pilot" = guarded ];then args=(--guard);fi
 "${PYTHON:-python}" -u "$prefix/compare.py" "$ckpt" "$out/$pilot.json" --until "${3:-636}" "${args[@]}" >"$out/$pilot.log" 2>&1 || { tail -n8 "$out/$pilot.log";exit 2; }
 tail -n1 "$out/$pilot.log"|cut -c1-195
done
