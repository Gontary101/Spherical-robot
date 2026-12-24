"""Historical 12 and 14 mm runouts on the original unreinforced plate.

This is a geometry regression. To reproduce the single-arm sensitivity
experiment, use commit 6ba72d2 with its original opposite plate, inertia,
split interface and holes. The bilateral frame has a different load path.
For structural analysis of the current assembly use probe_arch.py.
"""
from functools import lru_cache
import math
import cadquery as cq
import shapely
import body as B


def historical_taps():
    radius = 236.5
    spoke = shapely.LineString(B.SPOKE(1))
    u = spoke.intersection(shapely.Point(0, 0).buffer(radius, 256).exterior)
    return [B.pxz(radius,a) for a in (14.,90.)]+[(m*u.x,u.y) for m in (1,-1)]


def _sector(ri, ro, a, b, y, h):
    # True arcs, unlike body.sector's polygonal approximation.
    return (cq.Workplane("XY").moveTo(ri, y).lineTo(ro, y)
            .lineTo(ro, y + h).lineTo(ri, y + h).close()
            .revolve(b - a, (0, 0), (0, -1)).val()
            .rotate((0, 0, 0), (0, 1, 0), -a))


@lru_cache(maxsize=1)
def _arch(runout, outer):
    # 1 mm floor and legs. Full-height transverse webs at the three
    # spokes, plus two lands under the unaltered M4 panel screw heads.
    shape = _sector(229., outer, 10., 170., 65., 15.)
    web = math.degrees(math.asin(1.6 / 229.))
    land = math.degrees(math.asin(4.5 / 235.))
    islands = [(a, web) for a in (48.52, 90., 131.48)] + [(150., land), (165., land)]
    for a, b in zip([9.] + [x+h for x, h in islands], [x-h for x, h in islands] + [171.]):
        tool = _sector(230., outer-1., a, b, 66., 16.)
        # Axial machining with a 5 mm mill, 0.4 mm corner radius.
        tool = B.solid(tool.fillet(2.5, [e for e in tool.Edges() if e.BoundingBox().ylen > 15.]))
        tool = B.solid(tool.fillet(.4, [e for e in tool.Edges() if abs(e.Center().y - 66.) < 1e-5]))
        shape = shape.cut(tool)
    shape = B.solid(shape.clean())
    c, s = B.pxz(1., 10.)
    plane = cq.Plane(origin=(225*c, 0, 225*s), xDir=(-s, 0, c), normal=(-c, 0, -s))
    if runout not in (12, 14):
        raise ValueError("runout must be 12 or 14 mm")
    y, x = (67., 7.) if runout == 12 else (66.1, 8.)
    if outer < 244.:
        y = 67.  # retain sufficient stock for the larger end radius
    cut = (cq.Workplane(plane).moveTo(-2, y).lineTo(0, y)
           .bezier([(6., y), (x, 80.), (runout, 80.)], includeCurrent=True)
           .lineTo(runout, 85.).lineTo(-2., 85.).close().extrude(-25.).val())
    return B.solid(shape.cut(cut, cut.mirror("YZ")).clean())


def _roots(shape, outer):
    edges = []
    for e in shape.Edges():
        u, v = e.startPoint(), e.endPoint()
        if abs(u.y - 65.) > 1e-5 or abs(v.y - 65.) > 1e-5:
            continue
        if e.geomType() == "CIRCLE" and abs(e.arcCenter().x) + abs(e.arcCenter().z) < 1e-5:
            if min(abs(e.radius() - r) for r in (229., outer)) < 1e-5 and e.Length() < 50.:
                edges.append(e)
        elif e.geomType() == "LINE" and abs(e.Length() - (outer-229.)) < 1e-5:
            if all(abs(math.degrees(math.atan2(p.z, abs(p.x))) - 10.) < 1e-5 for p in (u, v)):
                edges.append(e)
    if len(edges) != 12:
        raise ValueError(f"expected 12 root edges on the complete plate, found {len(edges)}")
    if outer == 244.:
        return B.solid(shape.fillet(.6, edges))
    # Preserve the 2 mm ledge at the turned outer edge. The inward
    # roots at the three spokes have room for a larger cutting radius.
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
    spokes = [e for e in edges if e.geomType()=="CIRCLE" and
              abs(e.radius()-229.) < 1e-5 and e.Center().z>100.]
    if len(spokes)!=3:
        raise ValueError(f"{len(spokes)} inside spoke roots")
    tool = BRepFilletAPI_MakeFillet(shape.wrapped)
    for e in edges:
        tool.Add(3.0 if e in spokes else 1.25, e.wrapped)
    return B.solid(cq.Shape.cast(tool.Shape()))


def integrated(plate, runout=12, *, blank_radius=B.R_PLATE):
    """Single 7075 shape, incl. 18 M3 clearances on the channel floor and two M4s."""
    if plate.BoundingBox().ymin < 59.99 or plate.BoundingBox().ymax > 65.01:
        raise ValueError("use the original left-coordinate plate alone")
    # Replace the four old tap drillings. At these radii the plate's
    # plastic-flange recess leaves metal at y = 61.6 ... 65 only.
    caps = [B.cyl(1.35, (x, 61.6, z), (x, 65., z)) for x, z in historical_taps()]
    plate = B.solid(plate.fuse(*caps).clean())
    if blank_radius not in (244.5, 246.):
        raise ValueError("unverified arch section")
    outer = blank_radius - 2.
    shape = _roots(B.solid(plate.fuse(_arch(runout, outer)).clean()), outer)
    tools = [B.at_polar(a, 233.5, 1.7, 59., 81.) for a in B.RIM_AT_ARCH]
    tools += [B.at_polar(a, 235., 2.25, 59., 81.) for a in (150., 165.)]
    result = B.solid(shape.cut(*tools).clean())
    if not result.isValid() or len(result.Solids()) != 1:
        raise ValueError("invalid integrated plate")
    return result
