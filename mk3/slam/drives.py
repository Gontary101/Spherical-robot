"""Further drives with autonomy/tools/drive.py, unchanged, only with other orders of the stops.   drives.py <route> <file.npz> [until s] [seed] [speed m/s]
    round, back, both      the daily round (stairs left out), the same in the opposite direction, once each way
    blocks, bench, yard, facades    other streets, routes from the autonomy agent; the same small quarter, never more than 20 m from the round
STILL=2.5 in the environment: stands so many seconds before it drives off. SPIN=180: 2.5 s after the start it turns on the spot by so many degrees (within STILL: give it 4 s more)."""
import math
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


class Turned(drive.play.Play):
    """The turn on the spot that tells the offset of the accelerometer from a tilt: the offset turns with the body, gravity does not."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        sim, go = self.sim, self.sim.advance
        left, last = math.radians(float(os.environ["SPIN"])), None

        def advance(v, om, dt, **k):
            nonlocal left, last
            if sim.t > 2.5 and left > 0:
                yaw = sim.s["yaw"]
                left -= math.remainder(yaw - last, 2 * math.pi) if last is not None else 0.0
                last, w = yaw, sim.ll.limits()[2]
                v, om, k = 0.0, min(2.0, max(w, 0.2), 0.3 + 2.0 * max(left, 0.0)), {**k, "hold": False}
            return go(v, om, dt, **k)
        sim.advance = advance


if "SPIN" in os.environ:
    drive.play.Play = Turned
drive.main()
