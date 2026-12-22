#!/bin/bash
# c.sh <colab arguments>: the colab tool without its keyring warning
/tmp/claude-0/s/525340786753/scratchpad/colabcli/venv/bin/colab "$@" 2> >(grep -v "keyring\|sign in again\|Unlock or" >&2)
