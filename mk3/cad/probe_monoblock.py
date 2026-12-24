"""Diagnostic monolithic side plate. Put mk3/cad on sys.path.

Use on the full drilled plate in LEFT coordinates, before adding the hub and
analytical hole fills. For plate_R use B.c2(integrated(B.c2(plate_R))).
Do not add B.arch(), a bond, or any separate arch_screw hole fillers.
The original mass matrix and alloy constants are separate solver inputs.
"""
import argparse
from functools import lru_cache, partial

import numpy as np
import calc_drop as D
from probe_arch import cases, quality, FOCUS
import math

import body as B
import cadquery as cq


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
    caps = [B.cyl(1.35, (x, 61.6, z), (x, 65., z)) for x, z in B.arch_points()]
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


def screen(size, runout, extra_focus):
    """Four arm cases at fixed assembly inertia. No strength verdict on other components."""
    if not np.isfinite(size) or size <= 0:
        raise ValueError("positive local mesh target required")
    focus = (*FOCUS, (148., -65., 176.), (0., -65., 229.)) if extra_focus else FOCUS
    print(f"One-piece right plate, {runout} mm runout, unchanged inertia and opposite side", flush=True)
    fr = D.Frame(real="R", fine=[(p, size) for p in focus], monolithic=partial(integrated, runout=runout))
    T = fr.el["plate_R"]
    c = fr.X[T[:, :4]].mean(1)
    print(f"local {size:g} mm, nodes {len(fr.X)}, right plate elements {len(T)}", flush=True)
    D.arm_loads(fr)
    fr.solve()
    rep = D.Report(fr)
    judged = rep.judged[rep.own == fr.names.index("plate_R")]
    # Every tube element counts, including the slice in the original seat mask.
    # Mixed tets use a single alloy. The label is for reporting only.
    arch = c[:, 1] < -D.B.YO
    plate = ~arch & judged & D.arm_mask(c, D.arm_seats(fr)[0])
    failed = False
    for name in ("LC7", "LC7b"):
        need = D.CP.CASES[name][2]
        labels, loads = zip(*cases(name))
        if len(labels) != 2:
            raise ValueError("expected two angles per load case")
        W = np.stack([rep.comb(load) for load in loads], 1)
        vm = fr.stress(T, W)
        if not np.isfinite(vm).all() or (vm.max(0) <= 0).any():
            raise ValueError("invalid stresses")
        for piece, mask in (("arch", arch), ("plate", plate)):
            ids = np.flatnonzero(mask)
            for j, state in enumerate(labels):
                i = ids[vm[ids, j].argmax()]
                peak = vm[i, j]
                failed |= peak * need > 430.
                print(f"{name} {state} {piece} {peak:.3f} MPa of {430/need:.3f}, SF {430/peak:.4f} need {need:g}, "
                      f"at {c[i].round(3).tolist()}, shape {quality(fr.X[T[i, :4]]):.5f}", flush=True)
    return int(failed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--size", type=float, default=1.2)
    parser.add_argument("--runout", type=int, choices=(12, 14), default=12)
    parser.add_argument("--extra-focus", action="store_true", help="refine the spoke near 50 degrees and at the crown as well")
    args = parser.parse_args()
    raise SystemExit(screen(args.size, args.runout, args.extra_focus))
