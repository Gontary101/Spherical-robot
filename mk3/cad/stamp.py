"""State of the repository that a result was computed from: goes into every result file."""
import os
import subprocess

_state = None


def commit():
    """Commit id; "+ changes" if a CAD file or the specification differed from it when the program first asked."""
    global _state
    if _state is None:
        here = os.path.dirname(os.path.abspath(__file__))
        git = lambda *a: subprocess.run(["git", "-C", here, *a], capture_output=True, text=True).stdout.strip()
        _state = os.environ.get("GYRA_COMMIT") or (git("rev-parse", "--short", "HEAD") or "unknown (no repository)") + (" + changes" if git("status", "--porcelain", "--", "*.py", "../spec.py") else "")
    return _state
