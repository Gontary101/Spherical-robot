#!/bin/bash
# big.sh <GB> <command ...>: a calculation above 2 GB (finite elements and the like). Only one of them runs at a time; waits for its memory.
D=/tmp/claude-0/s/525340786753/scratchpad/env
g=$1; shift
exec 7>"$D/big.lock"; flock 7
"$D/room.sh" "$g"
exec choom -n 500 -- nice -n 12 "$@"
