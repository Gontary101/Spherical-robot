# For the shell scripts here (source it): what the exit code of a check means. 0: looked at everything, nothing found. 1: something found. Anything else is no verdict: 3 the check says itself that it broke off
# (filmspec.checked), 137 killed, mostly for memory, 143 stopped, 124 out of time, 97 the rented machine is gone, 2 a file is missing. RESULT of a script: found if anything was found, else not checked if anything was not.
verdict() {                                                     # verdict <exit code> <what>: says it, and adds it up
  case $1 in 0) echo "$2: clean";; 1) echo "$2: VIOLATIONS"; RESULT=1;; *) echo "$2: NOT CHECKED (exit $1)"; [ "${RESULT:-0}" = 1 ] || RESULT=3;; esac; }
RESULT=0
