"""One exact C1 rational surface for the PA12 rear nut land. mm, degrees."""
import math
import cadquery as cq
import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeEdge
from OCP.Geom import Geom_BSplineSurface
from OCP.gp import gp_Pnt
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.TColStd import TColStd_Array2OfReal, TColStd_Array1OfReal, TColStd_Array1OfInteger


START, FULL = 197.57, 198.9


def product(a, b):
    """Bernstein coefficients of the product of two polynomials."""
    m, n = len(a) - 1, len(b) - 1
    C = lambda k: np.array([math.comb(k, j) for j in range(k + 1)])
    return np.convolve(a * C(m), b * C(n)) / C(m + n)


def arc(start, end, rise):
    """Weighted X, Z, denominator and weighted angular thickness."""
    a, b = np.radians([start, end])
    c = math.cos((b - a) / 2)
    t = np.array([a, (a + b) / 2, b])
    # The standard rational quadratic circle has denominator
    # 1 - 2(1-c)v(1-v). Multiply numerator and denominator by
    # 1 + 2(1-c)v(1-v) to make the homogeneous end derivatives
    # tangent vectors with zero weight derivative on both spans.
    scale = np.array([1., 2. - c, 1.])
    elevate = product(scale, np.ones(4))
    weight = np.array([1., c, 1.])
    return np.stack([product(q, elevate) for q in (np.cos(t), np.sin(t), weight)] +
                    [product(product(weight, scale), np.array(rise))], axis=1)


def array(items, kind=TColStd_Array1OfReal):
    out = kind(1, len(items))
    for k, x in enumerate(items, 1):
        out.SetValue(k, x)
    return out


def surface(flange, yp, height, end):
    """Single tensor-product face. Keep the original cubic radial taper."""
    low, root = flange
    # Omit each shared interpolation pole. Knot multiplicity degree - 1
    # restores it by the same weighted average of its two neighbours.
    radial = [(r, 1.) for r in np.linspace(low, root, 4)[:3]] + [(242., 1.), (245., 0.), (250., 0.)]
    angular = np.vstack((arc(START, FULL, [0., 0., 1., 1.])[:-1],
                         arc(FULL, end, [1.] * 4)[1:]))
    poles = TColgp_Array2OfPnt(1, len(radial), 1, len(angular))
    weights = TColStd_Array2OfReal(1, len(radial), 1, len(angular))
    for i, (r, h) in enumerate(radial, 1):
        for j, (x, z, w, p) in enumerate(angular, 1):
            poles.SetValue(i, j, gp_Pnt(r * x / w, yp - height * h * p / w, r * z / w))
            weights.SetValue(i, j, w)
    du = (root - low) / (3. * (242. - root))
    dv = math.sin(math.radians(FULL - START) / 2) / math.sin(math.radians(end - FULL) / 2)
    return Geom_BSplineSurface(poles, weights, array([0., du, du + 1.]), array([0., dv, dv + 1.]),
                               array([4, 2, 4], TColStd_Array1OfInteger),
                               array([8, 6, 8], TColStd_Array1OfInteger), 3, 7)


def backing(flange, yp, height, end):
    """Close the smooth back with a half millimetre of overlap into the web."""
    bottom = surface(flange, yp, height, end)
    top = surface(flange, yp + .5, 0., end)
    faces = [cq.Face(BRepBuilderAPI_MakeFace(q, 1.e-7).Face()) for q in (bottom, top)]
    for k, t in enumerate(bottom.Bounds()):
        edges = [cq.Edge(BRepBuilderAPI_MakeEdge(q.UIso(t) if k < 2 else q.VIso(t)).Edge()) for q in (bottom, top)]
        faces.append(cq.Face.makeRuledSurface(*edges))
    return cq.Solid.makeSolid(cq.Shell.makeShell(faces))
