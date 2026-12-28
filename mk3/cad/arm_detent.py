"""Quasistatic contact of the two stow plungers on separate chamfered pins.

Angles in radians from stow, lengths in mm, torques in N m. Opening is
positive. The friction calculation assumes sliding along the actual path.
See handoff/load_basis.md for limits of the model.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Pin:
    offset: float
    gap: float
    ball_radius: float
    stroke: float
    start_N: float
    end_N: float
    pin_radius: float
    chamfer: float

    def __post_init__(self):
        if not all(map(math.isfinite, vars(self).values())):
            raise ValueError("nonfinite pin data")
        if not (0 <= self.chamfer < self.pin_radius and
                self.offset > self.pin_radius and 0 < self.start_N <= self.end_N and
                0 <= self.gap < self.stroke and self.ball_radius + self.gap > self.stroke):
            raise ValueError("pin geometry or force range")


@dataclass(frozen=True)
class Contact:
    lift: np.ndarray
    slope: np.ndarray
    hold: np.ndarray
    opening: np.ndarray
    closing: np.ndarray


def contact(q, d, pin, mu=0.12):
    """One spring on one pin. The flat nose, chamfer and rim meet continuously.

    For radius D from the pin axis, the spherical cap at axial depth j on
    the chamfer has height sqrt(R²-max(0,D-B+c-j)²)-j. Its maximum occurs
    at radial overhang R/sqrt(2), clamped to j in [0,c].
    """
    if not math.isfinite(d) or d <= 0 or not math.isfinite(mu) or mu < 0:
        raise ValueError("lever or friction")
    q = np.asarray(q, dtype=np.float64)
    if not np.isfinite(q).all() or np.any((q < 0) | (q > math.pi)):
        raise ValueError("travel from stow")
    r, b, c = pin.ball_radius, pin.pin_radius, pin.chamfer
    x, z = d * (np.cos(q) - 1), pin.offset - d * np.sin(q)
    dx, dz = -d * np.sin(q), -d * np.cos(q)
    distance = np.hypot(x, z)
    reach = distance - b + c
    depth = np.clip(reach - r / math.sqrt(2), 0, c)
    radial = np.maximum(0, reach - depth)
    height = np.sqrt(np.maximum(0, r**2 - radial**2))
    clearance = r + pin.gap + depth - pin.stroke
    lift = np.maximum(0, height - clearance)
    if np.any(lift > pin.stroke + 1e-12):
        raise ValueError("plunger bottomed")
    # meridian = -d(lift)/d(distance). slope is signed per mm on the
    # actual arc. Tangential slip remains part of the Coulomb force.
    meridian = np.where(lift > 0, radial / np.maximum(clearance, height), 0)
    slope = -meridian * (x * dx + z * dz) / (distance * d)
    scale = np.sqrt((1 + slope**2) / (1 + meridian**2))
    if np.any(scale <= mu * abs(slope)):
        raise ValueError("self-locking flank")
    force = np.where(lift > 0, pin.start_N + (pin.end_N - pin.start_N) * lift / pin.stroke, 0)
    moment = force * d / 1000
    return Contact(lift, slope, moment * slope,
                   moment * (slope * scale + mu) / (scale - mu * slope),
                   moment * (-slope * scale + mu) / (scale + mu * slope))


def pair(q, levers, pin, mu=0.12):
    """Simultaneous torques. Each plunger has its own travel at angle q."""
    if len(levers) != 2:
        raise ValueError("expected two plungers")
    a, b = [contact(q, d, pin, mu) for d in levers]
    return a.hold + b.hold, a.opening + b.opening, a.closing + b.closing
