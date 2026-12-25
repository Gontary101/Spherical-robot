"""The robot for the film with the name of every single part: robot.glb, robot.json (cad/mesh.py) and parts.json, from one build of the CAD.

    <CAD python> tools/robot_parts.py [folder]        default mk3/out; about 10 minutes on 2 cores, 6 GB

In robot.glb all screws of a group are one mesh. parts.json says which is which:
  parts   name -> [node of robot.glb, body, module, kind, look, box at home (m, 6 numbers), mass (kg), centre of mass (m), item it belongs to or ""]
  joints  name -> {n: axis the screw goes in along, members: parts it holds, d, L, head, step}
  links   [part, part, how]
  cables  name -> [middle line at home (m), one point every 2 mm, thickness (m)]
  locks   of the drawers: turns: parts that turn about x through `at` by `turn` deg when it is opened, slides: bolts and how far they are drawn in (m)
tools/robot_layout.py reads it."""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); MK3 = os.path.normpath(os.path.join(HERE, "..", "..", "..")); sys.path.insert(0, os.path.join(MK3, "cad"))
import mesh  # noqa: E402
from assemble import MODULES, build  # noqa: E402
from base import RHO, unit  # noqa: E402


def lines(parts, drawn):
    """The middle line of every cable: the CAD draws it with body.cable(), once for a pair; the partner is the same turned by half a turn about the vertical."""
    o = {}; box = lambda q: np.array([q.xmin, q.ymin, q.zmin, q.xmax, q.ymax, q.zmax])
    for p in parts:
        if p.kind != "consumable": continue
        limits = box(p.shape.BoundingBox())
        for w, od, b in drawn:
            for s in (1, -1):
                c = b if s > 0 else np.array([-b[3], -b[4], b[2], -b[0], -b[1], b[5]])
                if np.abs(limits - c).max() < .02:
                    n = max(2, int(round(w.Length() / 2))) + 1; o[p.name] = [[[round(s * x.x / 1e3, 6), round(s * x.y / 1e3, 6), round(x.z / 1e3, 6)] for x in w.positions(np.linspace(0, 1, n).tolist())], od / 1e3]
    return o


def main(out):
    import body; draw, drawn = body.cable, []

    def cable(pts, R, od):
        c = draw(pts, R, od); b = c.BoundingBox(); drawn.append((body.path(pts, R), od, np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax]))); return c
    body.cable = cable; B = build(MODULES); parts, joints, links = B; os.makedirs(out, exist_ok=True); C = lines(parts, drawn)
    mesh.build, mesh.OUT = lambda mods: B, out; mesh.main(MODULES)
    write_parts(out, B, C)


def write_parts(out, assembly, C):
    """Use the same manifest format for a fresh assembly and the freeze cache."""
    import body
    parts, joints, links = assembly
    P = {}
    for p in parts:
        b = p.shape.BoundingBox(); c = p.shape.Center(); small = p.kind == "fastener"
        m = p.mass if p.mass is not None else p.shape.Volume() * RHO[p.rho]
        P[p.name] = [f"fasteners_{p.spec.get('sub')}_{p.body}_{p.render}" if small else p.name, p.body, p.spec.get("sub"), p.kind, p.render, [round(x / 1e3, 5) for x in (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax)], round(m, 5), [round(x / 1e3, 5) for x in (c.x, c.y, c.z)], str(p.spec.get("part_of", ""))]
    num = lambda v: v if isinstance(v, (int, float, str)) else str(v)
    J = {j.name: dict(n=[round(float(x), 5) for x in unit(j.n).toTuple()], seat=[round(float(x) / 1e3, 5) for x in unit.__globals__["Vector"](*j.seat).toTuple()], members=list(j.info["members"]), sub=j.sub, step=j.step, **{k: num(j.info[k]) for k in ("d", "L", "head", "grip") if k in j.info}, end=j.end) for j in joints}
    locks = {t: dict(at=[0, s * body.Y_KNOB / 1e3, body.Z_KNOB / 1e3], turn=s * 90, turns=[f"latch_{t}", f"latch_shaft_{t}", f"latch_crank_{t}", *(n for n in P if n.startswith(f"knob_screw_{t}"))], slides={f"latch_bolt{i}_{t}": [0, -s * m * body.R_CRANK / 1e3, 0] for i, m in ((0, 1), (1, -1))}) for t, s in (("F", 1), ("R", -1)) if f"latch_{t}" in P}      # as unlatch() in cad/sequence.py
    json.dump(dict(parts=P, joints=J, links=[[str(x) for x in l] for l in links], cables=C, locks=locks), open(os.path.join(out, "parts.json"), "w"), separators=(",", ":"))
    print(f"{len(P)} parts, {len(J)} joints, {len(links)} links, {len(C)} cables in parts.json")


if __name__ == "__main__": main(os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(MK3, "out"))
