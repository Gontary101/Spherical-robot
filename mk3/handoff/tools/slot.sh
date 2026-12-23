#!/bin/bash
# slot.sh <command ...>: RENDERS. Two shared places, lowest priority; waits for a free place and for 4 GB of memory.
# work.sh <command ...>: everything with Blender that does not render (exports, builds, cloth): two places of its own, 2 GB.
# First come, first served. SLOT_GB=3 ... sets another amount of memory. A render longer than 8 minutes: split it, or ask for the GPU.
D=/tmp/claude-0/s/525340786753/scratchpad/env
case "$(basename "$0")" in work.sh) kind=work; gb=2;; *) kind=slot; gb=4;; esac
exec 6>"$D/$kind.queue"; flock 6                             # waiting line
while :; do
  for i in 1 2; do
    exec 9>"$D/$kind$i.lock"
    if flock -n 9; then exec 6>&-; "$D/room.sh" "${SLOT_GB:-$gb}"; exec choom -n 800 -- nice -n 19 "$@"; fi
  done
  sleep 2
done
