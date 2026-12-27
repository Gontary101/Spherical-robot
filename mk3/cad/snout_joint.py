"""Stationary wheel spindle fastened to the RS04 front housing. N, mm, MPa, N m.

Use the same housing assumption at installation and at impact. The vendor
has not confirmed the alloy, load-bearing length or stiffness distribution.
"""
from dataclasses import dataclass
import math


HOUSING_SHEAR = .6 * 170.0
OUTPUT_SHEAR = .6 * 276.0
TIGHTENING_FACTOR = 1.25


@dataclass(frozen=True)
class SnoutJoint:
    length: float
    flange: float
    plate: float
    max_engage: float
    torque: float
    diameter: int = 4
    grade: str = "10.9"

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in
                   (self.length, self.flange, self.plate, self.max_engage, self.torque)):
            raise ValueError("invalid snout joint")
        if self.diameter != 4 or self.grade != "10.9":
            raise ValueError("snout checks require M4 class 10.9")
        if not 0 < self.engagement < self.max_engage:
            raise ValueError("snout screw misses the housing or has no bottom clearance")

    @property
    def engagement(self):
        # SHCS without counterbore or washer. The drill model includes runout.
        return self.length - self.flange - self.plate

    def area(self, lost=0.0):
        """Project thread model. A loss accounts for stack tolerances and incomplete threads."""
        if not 0 <= lost < self.engagement:
            raise ValueError("invalid loss of engagement")
        return .75 * math.pi * self.diameter * (self.engagement - lost)

    def preload(self, nut_factor=.20):
        if not math.isfinite(nut_factor) or nut_factor <= 0:
            raise ValueError("invalid nut factor")
        return self.torque * 1000 / (nut_factor * self.diameter)

    def evaluate(self, opening, *, lost=0., nut_factor=.20, fraction=0.):
        """Tension is P+C*Q until separation, Q afterwards.

        C=0 returns the historical necessary lower bound max(P,Q). It is
        not an estimate of actual bolt stiffness. Q is a separating load.
        """
        if not math.isfinite(opening) or opening < 0 or not 0 <= fraction <= 1:
            raise ValueError("invalid opening load or stiffness fraction")
        p = self.preload(nut_factor)
        capacity = self.area(lost) * HOUSING_SHEAR
        load = max(opening, p + fraction*opening)
        return ThreadResult(p, opening, fraction, load, capacity)


@dataclass(frozen=True)
class ThreadResult:
    preload: float
    opening: float
    fraction: float
    load: float
    capacity: float

    @property
    def opening_limit(self):
        """Only Q scales with impact force. The installed preload is fixed."""
        if self.preload > self.capacity:
            return 0.
        if self.fraction == 0:
            return self.capacity
        return min(self.capacity, (self.capacity - self.preload) / self.fraction)

    def impact_limit(self, impact_force):
        if not math.isfinite(impact_force) or impact_force <= 0:
            raise ValueError("invalid impact force")
        if self.preload > self.capacity:
            return 0.
        if self.opening == 0:
            return math.inf
        return impact_force * self.opening_limit / self.opening
