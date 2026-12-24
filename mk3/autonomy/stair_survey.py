"""Refuse out-of-family flights before the simulator's stair friction test.

All coordinates are metres in a gravity-aligned flight frame. X goes uphill,
Z is relative to the measured lower floor. Supply *bounds* on those coordinates,
including registration and datum uncertainty. A standard deviation is not a bound.
The screen does not certify ascent, grip, step width or personnel clearance.
"""
from dataclasses import dataclass
import math
from typing import Sequence

COUNT, RISE, GOING, TOL = 7, .1286, .320, .005


@dataclass(frozen=True)
class Edge:
    x: float
    z: float
    dx: float
    dz: float

    def __post_init__(self):
        if not all(math.isfinite(a) for a in (self.x, self.z, self.dx, self.dz)) or min(self.dx, self.dz) < 0:
            raise ValueError("invalid edge or uncertainty")


@dataclass(frozen=True)
class Screen:
    horizontal_reserve: float
    vertical_reserve: float
    approach_reserve: float
    worst_x: int
    worst_z: int

    @property
    def in_family(self):
        return min(self.horizontal_reserve, self.vertical_reserve, self.approach_reserve) >= 0.


def screen(edges: Sequence[Edge], axle_x: float, axle_error: float) -> Screen:
    """Box containment in the generator of stairs/next/roll.truth, ascending only.

    Edge abscissae are relative to the first nose, heights to the floor.
    A sensor offset common to all x values cancels before specifying dx.
    Include that offset in relative axle uncertainty if the frames differ.
    """
    if len(edges) != COUNT:
        raise ValueError("a complete seven-edge survey is required")
    if not math.isfinite(axle_x) or not math.isfinite(axle_error) or axle_error < 0:
        raise ValueError("invalid axle or uncertainty")
    first = edges[0]
    x, ix = max((abs(e.x-first.x-i*GOING)+e.dx+first.dx, i+1) for i, e in enumerate(edges) if i)
    z, iz = max((abs(e.z-(i+1)*RISE)+e.dz, i+1) for i, e in enumerate(edges))
    approach = first.x-axle_x
    return Screen(TOL-x, TOL-z, min(approach-.80, 1.-approach)-first.dx-axle_error, ix, iz)


def surveyed_ascent(climber, edges, *, axle_x, axle_error, frame, floor):
    """Simulation factory. A rejection issues no command and does not start the grip test.

    Pass the intended StairClimber class explicitly to avoid importing an older
    controller by accident. Its ordinary friction test and interlocks stay on.
    """
    edges = tuple(edges)
    result = screen(edges, axle_x, axle_error)
    if not result.in_family:
        raise ValueError(f"unresolved or outside C6 geometry: {result}")
    if not math.isfinite(floor) or abs(floor) > math.radians(1.):
        raise ValueError("floor outside C6 grip test range")
    if len(frame) != 4 or not all(math.isfinite(x) for x in frame):
        raise ValueError("invalid flight frame")
    a, b = edges[:2]
    return climber(a.x, b.x, a.z, b.z, len(edges), frame=frame, test=True, floor=floor)
