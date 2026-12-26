"""Optional pedestrian steering around street and market furniture."""
import math
import numpy as np


def steer(actors, state, step, toward, robot, *, street=False):
    """Step around a stall or walker, testing 35 cm of the next stride."""
    p = state["p"]
    speed = np.linalg.norm(step)
    if speed < 1.e-9:
        return step
    route = actors.lane_plan
    log = actors.street_event if street else actors.lane_event
    if street and route.segment(p, p + (.35/speed) * step):
        return step
    near_robot = math.dist(p, robot) < 1.6
    if street and near_robot:
        # A sidestep around the robot may point into a cabinet. Give the
        # robot time to move instead of alternating between both headings.
        state["wait"] = .30
        log["holds"] += 1
        return np.zeros(2)
    ball = getattr(actors, "ground_ball", None)
    margin = .62
    neighbours = [k["p"] for k in actors.dyn if k is not state and k["here"]
                  and math.dist(k["p"], p) < margin + .35]

    def clear(u):
        if not route.segment(p, p + .35*u):
            return False
        if ball is not None:
            d = ball-p
            if d @ u > 0. and np.linalg.norm(d - min(.35, d @ u)*u) < actors.ball_off:
                return False
        for other in neighbours:
            v = other-p
            along = v @ u
            if along > 0. and np.linalg.norm(v - min(.35, along)*u) < margin:
                return False
        if near_robot and any(actors._off(p + d*u, robot) < min(0., actors._off(p, robot))
                              for d in (.05, .15, .35)):
            return False
        return True

    # Do not keep turning back toward a walker on the first step of
    # a pass. Pick a side with enough floor space for the whole body.
    perp = np.array([-toward[1], toward[0]])
    for q in sorted(neighbours, key=lambda x: math.dist(x, p)):
        d = q - p
        gap = d @ toward
        if gap <= 0. or abs(d @ perp) >= .7:
            continue
        for sign in (-1., 1.):
            side = q + sign * .73 * perp
            if not route.clear(side) or not route.segment(p, side):
                continue
            for degrees in range(0, 106, 15):
                theta = math.radians(degrees)
                u = math.cos(theta) * toward + sign * math.sin(theta) * perp
                if clear(u):
                    log["steers"] += 1
                    return u
        break
    # Fallback for a fixed obstruction or when both sides are crowded.
    if clear(step/speed):
        return step/max(speed, 1.)
    for degrees in range(0, 106, 15):
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        for sign in (-1., 1.):
            u = np.array([c*toward[0]-sign*s*toward[1], sign*s*toward[0]+c*toward[1]])
            if clear(u):
                log["steers"] += 1
                return u * min(1., speed)
    log["holds"] += 1
    return np.zeros(2)
