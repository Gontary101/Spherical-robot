"""Frame response to the cold load. Keep the 170 N reference calculation.

Run only as a static sensitivity. The 240 N input rounds both cold peaks
up to a multiple of ten. It is not a bound for untested cold landings.
Use the same 10 stations, lever arm, 2 hub states and factors as calc_drop.
"""
import numpy as np

import calc_drop as D


def trial():
    fr = D.Frame()
    print("frame", len(fr.X), "nodes", flush=True)
    # Use the standard basis including the flange contact patches.
    D.loads(fr)
    if not fr.pads or len(fr.pads) != len(D.pads()):
        raise ValueError("incomplete flange support model")
    report = D.Report(fr)
    for force in (D.RIM_F, 240.):
        cases = []
        for a in D.RIM_AT:
            base = {f"rim {a}": force}
            cases.append((f"rim at {a} deg", base))
            for title, q in D.STATES.items():
                hub = D.turn(np.array([0, q[1], q[0]]), np.array([q[2], 0, 0]), a+90)
                cases.append((f"rim at {a} deg with {title}", base | report.hub("L", hub)))
        before = report.bad
        report.judge(f"{force:g} N at r {D.RIM_R:g}", cases, D.NEED)
        print(force, len(cases), "cases, flags", report.bad-before, flush=True)
    return int(bool(report.bad))


if __name__ == "__main__":
    raise SystemExit(trial())
