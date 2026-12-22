"""Further drives with autonomy/tools/drive.py, unchanged, only with other orders of the stops.   drives.py <route> <file.npz> [until s] [seed] [speed m/s]
    round   the daily round once (stairs left out)      back   the same in the opposite direction
    both    once each way"""
import os
import sys

AUT = os.environ.setdefault("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "autonomy"))
sys.path.insert(0, os.path.join(AUT, "tools"))
route = sys.argv.pop(1)
import drive  # noqa: E402

LAP = drive.LAP
drive.STOPS = dict(round=LAP, back=LAP[::-1], both=LAP + LAP[-2::-1])[route]
drive.main()
