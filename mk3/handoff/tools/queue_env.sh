# Sourced by the optional queue wrappers. No CLI calls here.
tools=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 2
R=$(cd -P -- "$tools/../../.." && pwd) || exit 2
C=${COLAB:-"$tools/colab.sh"}
[[ ${SCRATCH:-} == /* ]] || {
    echo 'Set SCRATCH to an absolute, private work directory outside the checkout.' >&2
    exit 2
}
D=$(realpath -m -- "$SCRATCH") || exit 2
[[ $D != / && $D != "$R" && $D != "$R/"* ]] || {
    echo 'Choose a dedicated SCRATCH directory outside the checkout.' >&2
    exit 2
}
mkdir -p -- "$D/env" || exit 2
