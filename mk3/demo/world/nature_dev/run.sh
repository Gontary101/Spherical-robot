#!/bin/bash
# run.sh logname GB args-of-python...   render through the shared queue, tries again after an OOM kill
E=/tmp/claude-0/s/525340786753/scratchpad/env; N=$1; G=$2; shift 2; cd $E/nature; rm -f log/$N.log
for k in 1 2 3; do
  SLOT_GB=$G $E/slot.sh /tmp/claude-0/s/525340786753/scratchpad/bpyenv/bin/python "$@" > log/$N.log 2>&1; r=$?; [ $r -ne 137 ] && break; echo "killed, again" >> log/$N.tries; sleep 6
done
echo "exit $r" >> log/$N.log
