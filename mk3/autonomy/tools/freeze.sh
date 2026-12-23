#!/bin/bash
# freeze.sh <what it is for>: keeps the code of a counted run, so that it can be repeated: tools/frozen/<md5 of autonomy/*.py>.tar.gz
# (autonomy/*.py, the tools, the controller snapshot in use) and a line in tools/frozen/LIST. Again: unpack it over a clone of the commit in that line.
set -e; cd "$(dirname "$0")/.."; H=$(cat *.py | md5sum | cut -c1-8); C=${GYRA_MK3_SNAPSHOT:-$PWD/tools/c5}; mkdir -p tools/frozen
[ -f tools/frozen/$H.tar.gz ] || tar czf tools/frozen/$H.tar.gz --exclude=__pycache__ *.py tools/*.py tools/*.sh tools/$(basename "$C")
echo "$(date -u +'%F %H:%M') UTC | $H | controller $(basename "$C") | commit $(git rev-parse --short HEAD) | $*" | tee -a tools/frozen/LIST
