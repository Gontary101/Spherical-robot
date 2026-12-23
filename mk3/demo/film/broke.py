"""First import of every check: an error before filmspec.checked() has taken over (a module that is not installed) must not end with 1, which reads "violations", but with 3, NOT CHECKED."""
import os
import sys


def _hook(*e): sys.__excepthook__(*e); sys.stderr.flush(); print(f"NOT CHECKED: {e[0].__name__}: {e[1]}", flush=True); os._exit(3)


sys.excepthook = _hook
