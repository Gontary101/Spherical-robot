#!/bin/bash
set -eu
prefix=$(dirname "$(realpath "$0")")
(cd "$prefix" && sha256sum --quiet -c SHA256SUMS)
ckpt=$(realpath "$1")
out=$(realpath -m "$2")
extra=()
if [ "$#" -gt 3 ]; then
    test "$#" -eq 4
    test "$4" = "--roller-edge"
    extra=("$4")
    test "$(sha256sum SHA256SUMS | cut -d' ' -f1)" = ea01d5eb1373b46f9f18b21302f8f5bdf2103d99b5ec4eeac2da964ba2d7fd04
    sha256sum --quiet -c SHA256SUMS
    case "$(sha256sum "$ckpt" | cut -d' ' -f1)" in
        e20d7913ae849375cc0f45863224ee698850159130ea43468ead91b1db49e130) test "$3" = 945 ;;
        7877c6954948549cf7c514f2c468165b8f59371b5dd63539280d849d5c8da42c) test "$3" = 947 ;;
        *) echo "Unexpected checkpoint for roller test" >&2; exit 2 ;;
    esac
fi
mkdir "$out"
export PYTHONPATH=$PWD/mk3/autonomy:$PWD/mk3/demo:$PWD/mk3/demo/world
export OPENBLAS_CORETYPE=Haswell OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1
for pilot in reference guarded;do
 args=()
 if [ "$pilot" = guarded ];then args=(--guard);fi
 "${PYTHON:-python}" -u "$prefix/compare.py" "$ckpt" "$out/$pilot.json" --until "${3:-636}" "${args[@]}" "${extra[@]}" >"$out/$pilot.log" 2>&1 || { tail -n8 "$out/$pilot.log";exit 2; }
 tail -n1 "$out/$pilot.log"|cut -c1-195
done
