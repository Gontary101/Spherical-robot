"""Private checks by a simulated thrower. No data are returned to navigation."""
import copy
import math

import numpy as np


def launch(s, speed):
    """Body pose and velocity at release, with zero spin and forward lead."""
    T = 4.0 / speed
    aim = s["pos"] + [s["v"] * math.cos(s["yaw"]) * T, s["v"] * math.sin(s["yaw"]) * T, 0.0]
    p = s["pos"] + np.array([-math.sin(s["yaw"]) * 4.0, math.cos(s["yaw"]) * 4.0, 0.3])
    return p, (aim - p) / T + [0, 0, 0.5 * 9.81 * T], T


def obstruction(sim, speed, extra):
    """Screen the intended arc against the current pose of non-robot solids.

    Walking discs have their own reach test. Surface distance is 1-Lipschitz
    in the centre of a sphere. Add the maximum travel to the nearest sample
    to the desired margin, including samples at launch and at the target.
    No simulation state is advanced or overwritten during the screen.
    """
    import mujoco as mj
    m, d = sim.r.m, copy.copy(sim.r.d)
    i = m.geom("ball0_0").id
    if m.geom_type[i] != mj.mjtGeom.mjGEOM_SPHERE:
        raise ValueError("the flight check needs a sphere")
    p, v, duration = launch(sim.s, speed)
    a = np.array([0., 0., -9.81])
    n = math.ceil(duration/.004)
    speed_bound = max(np.linalg.norm(v), np.linalg.norm(v + a*duration))
    margin = float(extra + speed_bound*duration/(2*n))
    collidable = ((m.geom_contype & m.geom_conaffinity[i]) | (m.geom_conaffinity & m.geom_contype[i])) != 0
    root = m.body_rootid[m.geom_bodyid]
    keep = np.flatnonzero(collidable & (root != root[i]) & (root != m.body_rootid[m.body("base").id]))
    # MuJoCo bounds the primitives by spheres. Planes have zero rbound.
    radius = m.geom_rbound[keep] + m.geom_size[i, 0] + margin
    radius[m.geom_type[keep] == mj.mjtGeom.mjGEOM_PLANE] = np.inf
    centre = d.geom_xpos[keep]
    for t in np.linspace(0., duration, n+1):
        d.geom_xpos[i] = p + m.geom_pos[i] + t*(v+.5*t*a)
        delta = centre - d.geom_xpos[i]
        for j in keep[np.einsum("ij,ij->i", delta, delta) <= radius*radius]:
            gap = mj.mj_geomDistance(m, d, i, int(j), margin, None)
            if not math.isfinite(gap):
                raise ValueError("nonfinite distance along throw")
            if gap < margin:
                return dict(geom=m.geom(int(j)).name, flight_s=float(t), gap_m=gap)
    return None
