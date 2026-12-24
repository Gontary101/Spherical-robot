"""Equivalent knot-span split only on a temporary copy for triangulation."""

import numpy as np
import cadquery as cq
from OCP.BRep import BRep_Tool
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.Geom import Geom_BSplineSurface
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps


def for_mesh(part):
    """Only original C1 L4 and its C2 mate have this backing surface."""
    if part.name == "flex_saddle_R":
        from saddle import saddle_copy
        return saddle_copy(part.shape, 6)
    if part.name not in ("plate_rim_L4", "plate_rim_R4"):
        return part.shape
    return subdivide(part.shape)


def volume(q):
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(q.wrapped, p, 1.0e-9)
    return p.Mass()


def subdivide(q):
    q = q.copy(mesh=False)
    faces = []
    matches = 0
    for f in q.Faces():
        s = BRep_Tool.Surface_s(f.wrapped)
        if not (
            isinstance(s, Geom_BSplineSurface)
            and s.UDegree() == 3
            and s.VDegree() == 7
            and s.NbUPoles() == 6
            and s.NbVPoles() == 14
            and s.NbUKnots() == s.NbVKnots() == 3
        ):
            faces.append(f)
            continue
        matches += 1
        us = np.r_[s.UKnot(1), np.linspace(s.UKnot(2), s.UKnot(3), 6)]
        vs = np.r_[np.linspace(s.VKnot(1), s.VKnot(2), 6), s.VKnot(3)]
        holes = f.innerWires()
        for i, (lo, hi) in enumerate(zip(us, us[1:])):
            for j, (a, b) in enumerate(zip(vs, vs[1:])):
                piece = s.Copy()
                piece.Segment(lo, hi, a, b)
                ff = cq.Face(BRepBuilderAPI_MakeFace(piece, 1.0e-7).Face())
                if i == 0 and j == len(vs) - 2:
                    # Only the constant nut land is planar. Pocket trims are
                    # wholly interior to it. Reject any departure from flat.
                    y = [
                        piece.Pole(k, l).Y()
                        for k in range(1, piece.NbUPoles() + 1)
                        for l in range(1, piece.NbVPoles() + 1)
                    ]
                    if np.ptp(y) > 1.0e-7:
                        raise ValueError("nut plane is not flat")
                    ff = cq.Face.makeFromWires(ff.outerWire(), holes)
                faces.append(ff)
    if not matches:
        # Keep the existing meshing path for other CAD revisions.
        return q
    if matches != 1:
        raise ValueError(f"expected one backing surface, found {matches}")
    shell = cq.Shell.makeShell(faces)
    out = cq.Solid.makeSolid(shell)
    if not (out.isValid() and len(out.Solids()) == 1 and abs(volume(q) - volume(out)) < 1.0e-3):
        raise ValueError("invalid clearance copy")
    return out
