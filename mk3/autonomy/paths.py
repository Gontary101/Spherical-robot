"""Import paths shared by the autonomy modules (Mk3 packages, and Mk2's world generator for the common benchmark)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MK3 = os.path.dirname(HERE)
ROOT = os.path.dirname(MK3)
OUT = os.path.join(MK3, "out")
CTL = os.environ.get("GYRA_MK3_SNAPSHOT", MK3)       # a frozen copy of control/, sim/ and spec.py while those are being worked on
for p in (os.path.join(ROOT, "sim"), os.path.join(ROOT, "rl"), os.path.join(CTL, "control"), os.path.join(CTL, "sim"), CTL, HERE):
    if p in sys.path:
        sys.path.remove(p)
    sys.path.insert(0, p)
