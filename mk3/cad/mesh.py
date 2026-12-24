"""
Triangulated robot for the renderer: mk3/out/robot.glb, one node per part (fasteners merged per subassembly), named by
part, in metres, robot axes (z up), stowed pose. mk3/out/robot.json: node -> body, module, kind, material, joint frames.

    python mk3/cad/mesh.py [module ...]
    python mk3/cad/mesh.py --cut            # mk3/out/cut/: the left wheel and belt sectioned through the solids (cutaway pictures)
"""
import json
import sys

import numpy as np
import trimesh
from trimesh.visual.material import PBRMaterial

from assemble import MODULES, build
from base import *
from clearance_copy import for_mesh, volume
from tri import tri

# material key -> (r, g, b, a), metallic, roughness
LOOK = {
    "rubber": ((.030, .030, .033, 1), 0, .92), "alu": ((.80, .81, .82, 1), 1, .34), "alu_dark": ((.10, .105, .115, 1), .85, .42),
    "carbon": ((.05, .05, .055, 1), .2, .4), "steel": ((.62, .63, .65, 1), 1, .28), "brass": ((.80, .62, .30, 1), 1, .3),
    "battery": ((.07, .075, .085, 1), 0, .5), "nylon": ((.05, .052, .056, 1), 0, .6), "nylon_light": ((.85, .85, .83, 1), 0, .55),
    "lidar_white": ((.90, .90, .90, 1), 0, .35), "glass": ((.015, .02, .035, 1), .1, .06), "led": ((1, .45, .05, 1), 0, .4),
    "motor_black": ((.055, .057, .064, 1), .7, .38), "motor": ((.055, .057, .064, 1), .7, .38), "pcb": ((.04, .28, .15, 1), 0, .5),
    "orange": ((1.0, .27, .02, 1), 0, .45), "polycarb": ((.80, .88, .95, .16), 0, .04), "red": ((.75, .03, .03, 1), 0, .4),
    "tyre": ((.028, .028, .030, 1), 0, .95), "tpu": ((.95, .33, .05, 1), 0, .6), "white": ((.88, .88, .88, 1), 0, .5),
    "cap": ((.045, .048, .054, 1), 0, .3), "foam": ((.09, .09, .095, 1), 0, .95),
}


def surface(shape, tol, ang):
    V, F = tri(shape, tol, ang)                                    # tol is absolute and measured (tri.py)
    return trimesh.Trimesh(V * 1e-3, F, process=True)


def outside(part):
    """Split difficult spline spans for meshing, without rendering internal cuts."""
    shape = for_mesh(part)
    if part.name == "flex_saddle_R":
        pieces = shape.Solids()
        # The distance sampler accepts extra interior faces. A visible solid
        # needs the external boundary alone. Keep the surface subdivisions.
        shape = pieces[0].fuse(*pieces[1:])
        if (not shape.isValid() or len(shape.Solids()) != 1
                or abs(volume(shape) - volume(part.shape)) >= 1e-3):
            raise ValueError(f"{part.name} lost its solid boundary")
    return shape


def part_mesh(part):
    """Render the laminate at the tolerance used in assembly verification."""
    tol, ang = (0.12, 0.30)
    if part.kind == "fastener":
        tol, ang = 0.25, 0.6
    elif part.render in ("cap", "white"):
        tol, ang = 0.03, 0.06
    elif part.name.startswith(("flex_guide_", "led_lead_")):
        tol = 0.002
    try:
        result = surface(outside(part), tol, ang)
    except RuntimeError as err:
        raise RuntimeError(f"{part.name}: {err}") from err
    if part.name in ("flex_saddle_R", "plate_rim_L4", "plate_rim_R4"):
        if not result.is_volume or result.body_count != 1:
            raise ValueError(f"{part.name} is not a closed oriented mesh")
    return result


def section(parts):
    """Take the quarter x > 0, z > 0 out of everything that hides the inside on the left: the wheel's structure and tread."""
    big, out = box(0, 400, 40, 400, 0, 400), []
    for p in parts:
        bb = p.shape.BoundingBox()
        hides = p.body == "wheelL" and p.kind != "fastener" and max(bb.xlen, bb.zlen) > 200
        lone = p.body == "wheelL" and not hides and bb.center.x > 0 and bb.center.z > 0 and math.hypot(bb.center.x, bb.center.z) > 60       # blocks and screws of the removed quarter
        if lone:
            if bb.xmin > 0 and bb.zmin > 0:
                continue
            hides = p.kind != "fastener"
        if hides:
            q = p.shape.cut(big)
            if q.isNull() or q.Volume() < 1:
                continue
            p.shape = q
        out.append(p)
    return out


def main(mods, cut=False):
    parts, joints, links = build(mods)
    parts = section(parts) if cut else parts
    out = os.path.join(OUT, "cut") if cut else OUT
    scene, meta, groups, n = trimesh.Scene(), {}, {}, 0
    for p in parts:
        small = p.kind == "fastener"
        m = part_mesh(p)
        key = (f"fasteners_{p.spec.get('sub')}_{p.body}_{p.render}" if small else p.name)
        groups.setdefault(key, []).append((p, m))
    for key, L in groups.items():
        p, m = L[0][0], trimesh.util.concatenate([x[1] for x in L]) if len(L) > 1 else L[0][1]
        col, met, rough = LOOK.get(p.render, ((.6, .6, .62, 1), 0, .5))
        m = trimesh.graph.smooth_shade(m, angle=math.radians(35)) if hasattr(trimesh.graph, "smooth_shade") else m
        m.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(name=p.render, baseColorFactor=[int(255 * c) for c in col], metallicFactor=met,
                                                 roughnessFactor=rough, alphaMode="BLEND" if col[3] < 1 else "OPAQUE"))
        scene.add_geometry(m, node_name=key, geom_name=key)
        n += len(m.faces)
        c = m.bounds.mean(0)
        meta[key] = dict(body=p.body, sub=p.spec.get("sub"), kind=p.kind, look=p.render, count=len(L), centre=[round(float(x), 4) for x in c])
    missing = sorted({p.render for p in parts} - set(LOOK))
    os.makedirs(out, exist_ok=True)
    scene.export(os.path.join(out, "robot.glb"))
    json.dump(dict(nodes=meta, pivots=dict(armF=[S.PIVOT_X / 1e3, 0, S.PIVOT_Z / 1e3], armR=[-S.PIVOT_X / 1e3, 0, S.PIVOT_Z / 1e3]), stow_deg=S.STOW_DEG,
                   arm_L=S.ARM_L / 1e3), open(os.path.join(out, "robot.json"), "w"), indent=0)
    print(f"{len(parts)} parts, {len(meta)} nodes, {n} triangles, {os.path.getsize(os.path.join(out, 'robot.glb')) / 1e6:.1f} MB; no look for {missing}")


if __name__ == "__main__":
    main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES, "--cut" in sys.argv)
