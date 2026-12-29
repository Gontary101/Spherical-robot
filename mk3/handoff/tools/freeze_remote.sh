#!/bin/bash
# freeze_remote.sh <commit> [cores] [options of freeze.py]     the freeze run of that commit on the rented machine "cad", 8 cores unless told otherwise. Start it as a background command.
#   freeze_remote.sh a74b5a0                            everything; results in <S>/freeze/a74b5a0.back/frz, then here: freeze.py --work <that> --table --copy
#   freeze_remote.sh a74b5a0 2 --only wiring bom        some steps on two cores
#   NAME=rehearse freeze_remote.sh ...                  the same behind everybody else in the line (jobs named freeze* go first)
# The machine stops every job after two hours. Call it again with the same commit: it goes on with what has not passed yet, also on a new machine (from the results that came back last).
# Needs an existing runtime and an external SCRATCH directory. Without them: python3 mk3/cad/freeze.py, on any machine.
set -eo pipefail
export CPU_SESSION=${CPU_SESSION:-cad}
source "$(dirname -- "$0")/queue_env.sh"
S=$D
C=$tools/cpu.sh
com=$(git -C "$R" rev-parse --verify --short --end-of-options "${1:?commit}^{commit}")
cores=${2:-8}
[[ "$cores" =~ ^(2|4|6|8)$ ]] || { echo 'cores must be 2, 4, 6 or 8' >&2; exit 2; }
shift; shift || true
F=$S/freeze/$com; n=${NAME:-freeze}_$com; Z=/content/w/$n/$com/frz; opts=$([ $# = 0 ] || printf ' %q' "$@")
send() {
  mkdir -p "$F"; cp "$R/mk3/handoff/tools/cad_setup.sh" "$F/"
  if [ -e "$F.back/frz/state.json" ]; then rm -rf "$F/frz"; cp -a "$F.back/frz" "$F/"; fi
  [ -e "$F/frz/state.json" ] || python3 "$R/mk3/cad/freeze.py" --rev "$com" --work "$F/frz" --prepare
  "$C" sync "$n" "$F" | tee "$F/sync.log"; grep -q SYNCED "$F/sync.log" && touch "$F/sent"
}
go() {                                                               # flock: never two runs in one directory; 96: a new machine
  "$C" run "$n" "$cores" "[ -d $Z ] || exit 96; bash $com/cad_setup.sh; flock $Z/lock /content/venv_cad/bin/python $Z/tree/mk3/cad/freeze.py --work $Z --jobs $cores$opts > $Z/run.log 2>&1; e=\$?; grep -E '^(passed|failed|not run)| needs .* GB' $Z/run.log | cut -c1-300; exit \$e" && e=0 || e=$?
}
[ -e "$F/sent" ] || send
go; [ $e != 96 ] || { send; go; }
rm -rf "$F.new"; mkdir -p "$F.new"                                   # what came back before stays until the new results are here
"$C" get "$n" "$com/frz" "$F.new/frz.tgz"
tar xzf "$F.new/frz.tgz" -C "$F.new"; rm "$F.new/frz.tgz"; rm -rf "$F.back"; mv "$F.new" "$F.back"
echo "exit $e (0: all steps passed); results in $F.back/frz"; exit $e
