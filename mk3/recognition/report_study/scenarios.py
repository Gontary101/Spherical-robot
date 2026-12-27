"""Deterministic counterexamples for a report-only decision. No simulated trajectory."""

import copy
import math

from ball_report import decide


def picture(t, xy, at=(0.0, 0.0), conf=0.81, side=1):
    return {
        "t": t,
        "xy": xy,
        "yaw": math.atan2(-xy[1], -xy[0]) - (math.pi if side < 0 else 0.0),
        "side": side,
        "finds": [{"cls": "ball", "at": at, "sd": 0.05, "fit": True, "conf": conf}],
    }


def inspection():
    return {
        "done": True,
        "start": 0.0,
        "arrival": 2.0,
        "now": 3.0,
        "continuous": True,
        "anchors": [(0.0, 0.0)],
        "source": (1.0, 0.0, 0.0, 0.0),
        "final": (1.0, 0.0, 0.0, 0.0),
        "pictures": [
            picture(0.4, (-1.5, -1.0), conf=0.19),
            picture(2.6, (-1.1, 0.0)),
            picture(2.8, (-1.1, 0.0)),
        ],
    }


def cases():
    # The first and last cases deliberately expose indistinguishable histories.
    yield "side view", True, inspection()
    w = inspection()
    w["pictures"][0] = picture(0.4, (-2.2, 0.0))
    yield "radial approach", True, w
    w = inspection()
    w.update(done=False, arrival=None)
    yield "failed inspection", False, w
    w = inspection()
    w["pictures"][-1]["finds"] = []
    yield "latest exposure empty", False, w
    w = inspection()
    w["pictures"][-1]["finds"][0]["conf"] = 0.21
    yield "older high score only", False, w
    w = inspection()
    w["pictures"][0] = picture(0.4, (-1.1, 0.0))
    yield "same viewpoint", False, w
    w = inspection()
    w["pictures"][-1]["finds"][0]["fit"] = None
    yield "range from apparent size alone", False, w
    w = inspection()
    w["pictures"][-1]["finds"].append(dict(w["pictures"][-1]["finds"][0], at=(0.21, 0.0)))
    yield "neighbouring ball", False, w
    w = inspection()
    w["pictures"][-1] = picture(2.8, (-1.1, 0.0), at=(0.3, 0.0))
    yield "jump between final estimates", False, w
    w = inspection()
    w["continuous"] = False
    yield "registration lost then restored", False, w
    yield "coherent physical lookalike", False, inspection()


def challenge():
    output = []
    for name, present, w in cases():
        original = copy.deepcopy(w)
        result = decide(w)
        if w != original:
            raise RuntimeError("input mutation")
        output.append(
            {
                "case": name,
                "present": present,
                "latest_score_only": any(f["conf"] > 0.30 for f in w["pictures"][-1]["finds"]),
                "decision": result.reason,
            }
        )
    return output


def geometry():
    from ball_report import LENS_X, MIN_ANGLE, MIN_BASELINE, RADIUS

    rows = []
    for axle in (1.1, 1.5, 2.0, 2.5):
        # Cameras aimed at the same candidate, both robot centres on the same circle.
        angle = math.radians(MIN_ANGLE) + 2 * math.asin(RADIUS / (axle - LENS_X))
        angle = max(angle, 2 * math.asin(MIN_BASELINE / (2 * axle)))
        rows.append(
            {
                "axle_range_m": axle,
                "separation_deg": math.degrees(angle),
                "axle_chord_m": 2 * axle * math.sin(angle / 2),
            }
        )
    return rows
