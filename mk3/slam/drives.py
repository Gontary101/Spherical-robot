"""Further drives with autonomy/tools/drive.py, unchanged, only with other orders of the stops.   drives.py <route> <file.npz> [until s] [seed] [speed m/s]
    round, back, both      the daily round (stairs left out), the same in the opposite direction, once each way
    blocks, bench, yard, facades    other streets, routes from the autonomy agent; the same small quarter, never more than 20 m from the round
STILL=2.5 in the environment: stands so many seconds before it drives off."""
import os
import sys

AUT = os.environ.setdefault("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "autonomy"))
sys.path.insert(0, os.path.join(AUT, "tools"))
route = sys.argv.pop(1)
import drive  # noqa: E402

LAP = drive.LAP
W = str.split
drive.STOPS = dict(round=LAP, back=LAP[::-1], both=LAP + LAP[-2::-1],
                   blocks=W("home passage_east lane_east market lane_west passage_west passage_east lane_east culvert bench gate dock yard home"),
                   bench=W("home yard gate bench culvert lane_east market lane_east culvert hill bench gate dock home"),
                   yard=W("home yard dock gate bench hill bench gate yard home"),
                   facades=W("home passage_east passage_west lane_west market lane_east passage_east passage_west home"))[route]
drive.main()
