#!/bin/bash
# room.sh <GB>: returns when that much memory is free (and 2.5 GB more: the shell group may use 14 of the 16 GB). One at a time, and the next one 20 s later at the earliest, so that
# the memory of the job just started already counts.
D=/tmp/claude-0/s/525340786753/scratchpad/env
need=$(( ($1 * 1024 + 2560) * 1024 ))
exec 8>"$D/room.lock"
flock 8
until [ "$(awk '/MemAvailable/{print $2}' /proc/meminfo)" -ge "$need" ]; do sleep 4; done
( sleep 20 ) 9>&- >/dev/null 2>&1 &                          # keeps the lock (descriptor 8) for 20 s more
