"""Static geometric audit only. Independent of controller and mission score."""
import json
import math
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from play import PERSON, Play
from guide_clearance import GuidePlan
import quarterworld as Q


def over(path_points, w):
    # All furniture fixed at its initial world pose. Omit only floor supports.
    geoms = [dict(g, dyn=False) for g in w.G if g["name"] not in w.ground_names]
    xml = Q.campus.xml(geoms, part="fixed")
    extra = f'<body mocap="true"><geom name="guide" type="cylinder" size="{PERSON[0]} {PERSON[1]}"/></body>'
    m = mj.MjModel.from_xml_string('<mujoco><worldbody>' + xml + extra + '</worldbody></mujoco>')
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    j = m.geom("guide").id
    assert j == m.ngeom - 1
    axes = d.geom_xmat[:j].reshape(-1, 3, 3)
    positions = d.geom_xpos[:j] + (axes @ m.geom_aabb[:j, :3, None])[:, :, 0]
    aabb = (np.abs(axes) @ m.geom_aabb[:j, 3:, None])[:, :, 0]
    aabb += np.array([PERSON[0], PERSON[0], PERSON[1]]) + .30
    minima = {}
    for p, q in zip(path_points, path_points[1:]):
        n = max(1, math.ceil(math.dist(p, q) / .02))
        for x, y in np.linspace(p, q, n + 1):
            d.mocap_pos[0] = [x, y, float(w.ground(x, y)) + PERSON[1]]
            near = np.flatnonzero((np.abs(positions - d.mocap_pos[0]) < aabb).all(axis=1))
            if not len(near):
                continue
            mj.mj_fwdPosition(m, d)
            for i in near:
                gap = mj.mj_geomDistance(m, d, j, int(i), .3, None)
                name = m.geom(int(i)).name
                if gap < .299 and gap < minima.get(name, [1])[0]:
                    minima[name] = [round(gap, 4), round(float(x), 3), round(float(y), 3)]
    return dict(sorted(minima.items(), key=lambda k: k[1])[:12])


def main():
    w = Q.Quarter((18.4, -1.2), 0., True)
    p = GuidePlan(w, PERSON[0])
    proxy = SimpleNamespace(w=w)
    for code in ("normal", "staged"):
        x, y, yaw = w.q["places"]["library_door"]
        robot = np.array([x, y])
        u = robot + 1.8 * np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw))])
        for place in ("cafe", "bookshop", "lane_west", "market"):
            b = w.q["places"][place][:2]
            via = Play.way(proxy, u, b) if code == "normal" else p.route(u, b, robot)
            print(json.dumps(dict(scene=Q.fingerprint(w.G, w.q), mode=code, place=place,
                                  robot=robot.tolist(), nearest=over([u] + via, w))), flush=True)
            u = via[-1]
            # An illustrative departure pose for the next nominal segment.
            # In Play this pose comes from the current robot after the leg.
            robot = via[max(0, len(via) - 4)]


if __name__ == "__main__":
    main()
