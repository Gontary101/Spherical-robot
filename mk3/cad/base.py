"""Shared CAD base of Mk3: re-exports the build kernel of Mk2 (Part, Joint, ISO fasteners, joints that drill their own holes)
and the Mk3 specification. Every module starts with `from base import *`."""
import importlib.util
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    sys.modules[name] = m
    spec.loader.exec_module(m)
    return m


kernel = sys.modules.get("gyra_kernel") or _load("gyra_kernel", os.path.join(ROOT, "cad", "build", "lib.py"))
S = sys.modules.get("mk3_spec") or _load("mk3_spec", os.path.join(HERE, "..", "spec.py"))
from gyra_kernel import *  # noqa: E402,F401,F403
from gyra_kernel import (Joint, Part, V, box, compound, cone, cyl, dowel, extrude_xz, fuse, hull2d, mass_props, combine,  # noqa: E402,F401
                         mirror_x, mirror_y, plate, revolve_axis, revolve_y, rot_x, rot_y, rot_z, solid, sphere, tube, unit, RHO)
import cadquery as cq  # noqa: E402,F401
from cadquery import Vector  # noqa: E402,F401

RHO.update({"tpu": 1.21e-6, "epdm": 0.15e-6, "rubber": 1.15e-6, "petg": 1.27e-6, "asa": 1.07e-6, "al6082": 2.70e-6, "butyl": 1.15e-6})
OUT = os.path.join(HERE, "..", "out")


def polar(c, axis, x, r, deg):
    """Point at radius r and angle deg about `axis` through c; deg = 0 along x, positive right-handed about axis."""
    a, x = unit(axis), unit(x)
    y = a.cross(x)
    t = math.radians(deg)
    return Vector(*c) + x * (r * math.cos(t)) + y * (r * math.sin(t))


def place(shape, origin, axis, x):
    """Move a solid modelled about the global z axis so that its origin, z and x become origin, axis, x."""
    a, x = unit(axis), unit(x)
    return shape.moved(cq.Location(cq.Plane(origin=tuple(Vector(*origin).toTuple()), xDir=x.toTuple(), normal=a.toTuple())))


# ------------------------------------------------------------------------------- RobStride 04 (vendor STEP, measured)
RS04_FRONT = [-159.0, -123.0, -87.0, -51.0, -15.0, 21.0, 57.0, 93.0, 129.0, 165.0]     # 10 x M4, r 53, z = 25 (6 deep) AND z = -14
RS04_OUT = [-165.0, -135.0, -75.0, -45.0, -15.0, 45.0, 75.0, 105.0, 165.0]              # 9 x M5, r 18, z = 25.5 (6.5 thread)
RS04_PINS = [-105.0, 15.0, 135.0]                                                       # 3 x d6, r 17.93, 2.7 proud of 25.5


def rs04(name, origin, axis, x, body="base"):
    """RobStride 04, origin = its local z = 0 on the output axis, `axis` = output direction, `x` = local x (its connector
    points along local +y, at r up to 57, z -23.5 ... -16.2). The rotating output disc is part of this solid."""
    z = Vector(0, 0, 1)
    b = cyl(60, (0, 0, -14), (0, 0, 25)).fuse(cyl(47, (0, 0, -27.2), (0, 0, -13.9)), cyl(24, (0, 0, 24.9), (0, 0, 25.5)),
                                             box(3.5, 18.6, 25.2, 57.0, -23.5, -16.2))
    cuts = [tube(24, 26, (0, 0, 24.5), (0, 0, 26))]
    for d in RS04_FRONT:
        p = polar((0, 0, 0), z, (1, 0, 0), 53.0, d)
        cuts += [cyl(1.65, p + z * 18.5, p + z * 26), cyl(1.65, p - z * 15, p - z * 8)]
    for d in RS04_OUT:
        p = polar((0, 0, 0), z, (1, 0, 0), 18.0, d)
        cuts.append(cyl(2.1, p + z * 18.0, p + z * 26))
    b = b.cut(*cuts)
    for d in RS04_PINS:
        p = polar((0, 0, 0), z, (1, 0, 0), 17.93, d)
        b = b.fuse(cyl(3.0, p + z * 20, p + z * 28.2))
    return Part(name, place(b, origin, axis, x), body, "motor", mass=S.RS04["mass"], kind="cots",
                spec=dict(pn="RobStride 04", supplier="Seeed Studio 100049824", price=S.RS04["price"], ip="IP52",
                          source="vendor STEP RS04.stp + RS04 specification", verified=True))


def rs04_front_holes(origin, axis, x):
    return [polar(Vector(*origin) + unit(axis) * 25.0, axis, x, 53.0, d) for d in RS04_FRONT]


def rs04_rear_holes(origin, axis, x):
    return [polar(Vector(*origin) - unit(axis) * 14.0, axis, x, 53.0, d) for d in RS04_FRONT]


def rs04_out_holes(origin, axis, x):
    return [polar(Vector(*origin) + unit(axis) * 25.5, axis, x, 18.0, d) for d in RS04_OUT]


def rs04_pins(origin, axis, x):
    return [polar(Vector(*origin) + unit(axis) * 25.5, axis, x, 17.93, d) for d in RS04_PINS]
