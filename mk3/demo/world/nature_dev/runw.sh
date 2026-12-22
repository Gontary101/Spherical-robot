#!/bin/bash
# runw.sh logname args: blender work without a render
E=/tmp/claude-0/s/525340786753/scratchpad/env; N=$1; shift; cd $E/nature; rm -f log/$N.log
$E/work.sh /tmp/claude-0/s/525340786753/scratchpad/bpyenv/bin/python "$@" > log/$N.log 2>&1; echo "exit $?" >> log/$N.log
