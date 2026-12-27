"""Experimental, read-only gate for a stationary lost-ball announcement.

Input: one completed inspection in the odometry frame, with capture-time
pictures from memory.take's input. See README.md for the adapter contract.
A cached object can nominate a place to inspect. Only raw observations
can support a report. A refusal has no coordinates and no motion output.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

SEARCH = 0.15
REPORT = 0.30
MAX_RANGE = 2.5
MAX_SD = 0.15
MAX_ANCHOR_ERROR = 0.35
PAIR_RADIUS = 0.22
RADIUS = 0.10
MIN_BASELINE = 0.25
MIN_ANGLE = 5.0
LENS_X = 0.2629 - 0.015 * math.sin(math.radians(20))
HALF_FOV = math.atan(360 * math.tan(math.radians(69.4 / 2)) / 640)
EPS = 1e-8


@dataclass(frozen=True)
class Decision:
    reason: str
    xy: tuple[float, float] | None = None
    measured_at: float | None = None
    support_at: float | None = None
    angle_bound_deg: float | None = None

    @property
    def report(self):
        return self.xy is not None


@dataclass(frozen=True)
class Hit:
    stamp: float
    axle: tuple[float, float]
    lens: tuple[float, float]
    at: tuple[float, float]
    score: float
    sd: float
    measured: bool
    visible: bool

    def eligible(self):
        return (
            self.measured
            and self.visible
            and self.score >= SEARCH
            and self.sd <= MAX_SD
            and math.dist(self.at, self.axle) <= MAX_RANGE
        )


def number(x):
    if isinstance(x, (bool, str)) or not math.isfinite(x):
        raise ValueError("invalid number")
    return float(x)


def point(xy):
    x, y = xy
    return number(x), number(y)


def mapped(transform, xy):
    c, s, x, y = map(number, transform)
    if abs(math.hypot(c, s) - 1) > 1.0e-5:
        raise ValueError("not a planar rotation")
    return c * xy[0] - s * xy[1] + x, s * xy[0] + c * xy[1] + y


def angle_bound(a, b, centre, radius=RADIUS):
    """Lower bound on lens separation in degrees for any target inside a disk.

    The tangent rays to the disk bound the error in each bearing. Angular
    distance on the unit circle obeys the triangle inequality. If a lens
    sits in the disk there is no useful lower bound.
    """
    u, v = (a[0] - centre[0], a[1] - centre[1]), (b[0] - centre[0], b[1] - centre[1])
    da, db = math.hypot(*u), math.hypot(*v)
    if min(da, db) <= radius:
        return 0.0
    nominal = math.atan2(abs(u[0] * v[1] - u[1] * v[0]), u[0] * v[0] + u[1] * v[1])
    return max(0.0, math.degrees(nominal - math.asin(radius / da) - math.asin(radius / db)))


def frames(pictures, anchor, now):
    """Batch simultaneous cameras once. Preserve explicit misses and competitors."""
    epochs = {}
    used = set()
    last = -math.inf
    for image in pictures:
        t = number(image["t"])
        side = number(image["side"])
        if t < last or t > now + EPS or side not in (-1, 1) or (t, side) in used:
            raise ValueError("invalid observation clock")
        used.add((t, side))
        last = t
        epoch = epochs.setdefault(t, [])
        x, y = point(image["xy"])
        yaw = number(image["yaw"]) + (math.pi if side < 0 else 0.0)
        lens = (x + LENS_X * math.cos(yaw), y + LENS_X * math.sin(yaw))
        for f in image["finds"]:
            if f["cls"] != "ball":
                continue
            at = point(f["at"])
            score = number(f["conf"])
            sd = number(f["sd"])
            if not (0 <= score <= 1 and sd > 0):
                raise ValueError("invalid detector output")
            if score < SEARCH or math.dist(at, anchor) > MAX_ANCHOR_ERROR:
                continue
            bearing = math.atan2(at[1] - lens[1], at[0] - lens[0])
            visible = (
                math.dist(at, lens) > 0.3
                and abs(math.remainder(bearing - yaw, math.tau)) <= HALF_FOV
            )
            epoch.append(Hit(t, (x, y), lens, at, score, sd, f["fit"] is True, visible))
    return list(epochs.items())


def decide(window):
    """Return one decision at the end of one inspection. Never carry it forward."""
    try:
        return _decide(window)
    except (ValueError, TypeError, KeyError, OverflowError):
        return Decision("invalid_input")


def _decide(w):
    if w["done"] is not True or w["arrival"] is None:
        return Decision("inspection_failed")
    start, arrive, now = map(number, (w["start"], w["arrival"], w["now"]))
    if not start <= arrive <= now or now - arrive < 1.0 - EPS or now - start > 45.0 + EPS:
        return Decision("inspection_clock")
    if w["continuous"] is not True or w["source"] is None or w["final"] is None:
        return Decision("registration_lost")
    if len(w["anchors"]) != 1:
        return Decision("ambiguous_request")
    anchor = point(w["anchors"][0])
    if math.dist(mapped(w["source"], anchor), mapped(w["final"], anchor)) > 0.25:
        return Decision("registration_shift")
    batches = frames(w["pictures"], anchor, now)
    if len(batches) < 2:
        return Decision("missing_pictures")
    (t1, prior), (t2, latest) = batches[-2:]
    if (
        t1 < arrive - EPS
        or now - t2 > 0.40 + EPS
        or now - t1 > 0.60 + EPS
        or not 0.15 - EPS <= t2 - t1 <= 0.25 + EPS
    ):
        return Decision("terminal_clock")
    if not latest or not prior:
        return Decision("terminal_miss")
    if len(latest) != 1 or len(prior) != 1:
        return Decision("ambiguous_terminal")
    hit = latest[0]
    if min(prior[0].score, hit.score) <= REPORT:
        return Decision("weak_terminal")
    if not (hit.eligible() and prior[0].eligible()):
        return Decision("unmeasured_or_far")
    if math.dist(hit.at, prior[0].at) > PAIR_RADIUS:
        return Decision("inconsistent_terminal")

    # A stable score in two consecutive frames is persistence, not parallax.
    # Require an additional viewpoint after the request in the same map.
    distinct = False
    for t, batch in reversed(batches[:-2]):
        if t < start - EPS or now - t > 6.0 + EPS:
            break
        if len(batch) != 1 or not batch[0].eligible():
            continue
        earlier = batch[0]
        if max(math.dist(earlier.at, h.at) for h in (hit, prior[0])) > PAIR_RADIUS:
            continue
        if math.dist(earlier.axle, hit.axle) < MIN_BASELINE:
            continue
        distinct = True
        bound = angle_bound(earlier.lens, hit.lens, hit.at)
        if bound >= MIN_ANGLE:
            return Decision("report", mapped(w["final"], hit.at), hit.stamp, t, bound)
    return Decision("insufficient_parallax" if distinct else "missing_baseline")
