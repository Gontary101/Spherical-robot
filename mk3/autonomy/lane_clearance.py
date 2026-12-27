"""Optional pedestrian steering around street and market furniture."""
import math
import numpy as np


def wait_before_passing(actors, state, spec, robot, dt):
    """Estimate axle motion over 20 actor ticks before a short overtake.

    This is a staged pedestrian behaviour. The robot's autonomy never
    receives the actors' positions or the decision to wait.
    """
    history = state.setdefault("robot_history", [])
    history.append(robot.copy())
    if len(history) > 21:
        del history[0]
    if len(history) < 21 or state["wait"] > 0.:
        return
    delta = spec["path"][state["i"]] - state["p"]
    length = float(np.linalg.norm(delta))
    if length <= .1:
        return
    along = delta / length
    lateral = np.array([-along[1], along[0]])
    gap = robot - state["p"]
    ahead = float(gap @ along)
    axle = actors.AXLE_OFF
    if not (axle < ahead < 1.6 and abs(gap @ lateral) < axle + .20
            and -.10 < length - ahead < 2 * (axle + .35)):
        return
    velocity = (history[-1] - history[0]) / (20 * dt)
    progress, speed = float(velocity @ along), spec["v"]
    # Allow one 35 cm stride beyond the normal exclusion radius
    # before the pedestrian needs to turn back.
    if progress > .15 and length * max(speed - progress, 0.) <= speed * (ahead + axle + .35):
        state["wait"] = .30
        actors.overtake["holds"] += 1
        actors.lane_event["holds"] += 1


def steer(actors, state, step, toward, robot, *, street=False):
    """Step around a stall or walker, testing 35 cm of the next stride."""
    p = state["p"]
    barrier = getattr(actors, "barrier_guard", None) if not street else None
    if barrier is not None and barrier.hold(p, toward):
        actors.lane_event["holds"] += 1
        return np.zeros(2)
    queue = getattr(actors, "lane_queue", None)
    if (queue is not None and not street and 1. < math.dist(p, robot) < 1.6
            and (robot-p) @ toward > 0.):
        # Wait outside the immediate passing area if the entire 10 cm
        # arrival disc lies inside the ordinary axle exclusion radius.
        # Keep the original route, destination and reversal requirements.
        spec = next(a for a, o in zip(actors.specs, actors.dyn) if o is state)
        goal = spec["path"][state["i"]]
        if math.dist(goal, robot) + .1 < actors.AXLE_OFF:
            actors.lane_event["holds"] += 1
            queue["holds"] += 1
            return np.zeros(2)
    # Once _round has actually started a pass, steer toward a 20 cm
    # margin beyond its axle clearance before the next stride forces a
    # sharp lateral turn. This affects only the preferred direction. The
    # full 35 cm corridor and every existing clearance check still apply.
    passing = getattr(actors, "lane_pass", None)
    if (passing is not None and not street and state.get("side")
            and np.linalg.norm(p-robot) < 1.6):
        outward = state["side"] * np.array([-toward[1], toward[0]])
        offset = actors.AXLE_OFF + .20
        if (robot-p) @ toward > 0. and (p-robot) @ outward < offset-.05:
            aim = robot-p + offset*outward
            step = aim * (min(np.linalg.norm(step), 1.) / np.linalg.norm(aim))
            passing["proposals"] += 1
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
        if barrier is not None and barrier.intersects(p, u):
            return False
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

    yielding = getattr(actors, "lane_yield", None)
    if (yielding is not None and not street and near_robot
            and state.get("side") and (robot-p) @ toward > 0.):
        # The walker has waited and chosen a side. Check for floor
        # along the whole passing strip opposite the axle before
        # switching to the other side. Both can be closed.
        across = np.array([-toward[1], toward[0]])
        side = state["side"]

        def opening(sign):
            for dist in (.95, .90, .85, .80, 1., 1.05):
                centre = robot + sign*dist*across
                if (route.segment(centre-.35*toward, centre+.35*toward)
                        and all(actors._off(centre+d*toward, robot) > .025 for d in (-.35, -.2, 0., .2, .35))):
                    return dist

        other = opening(-side) if opening(side) is None else None
        if other is not None:
            goal = robot - side*other*across
            # Give an oncoming person already in this strip time to
            # clear it. Use current positions and velocities only.
            for actor, person in zip(actors.specs, actors.dyn):
                if person is state or actor["kind"] != "person" or not person["here"]:
                    continue
                gap = person["p"] - goal
                if ((person["p"]-p) @ toward > -.65 and gap @ toward < 1.6
                        and abs(gap @ across) < margin and person["v"] @ toward <= 0.):
                    log["holds"] += 1
                    yielding["holds"] += 1
                    return np.zeros(2)
            heading = goal-p
            candidates = []
            for deg in range(0, 151, 10):
                a = math.radians(deg)
                u = math.cos(a)*toward - side*math.sin(a)*across
                if clear(u):
                    candidates.append((heading @ u, u))
            if candidates:
                log["steers"] += 1
                yielding["steers"] += 1
                return max(candidates, key=lambda x: x[0])[1]*min(speed, 1.)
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


def bookshop_queue(actors, state, spec, robot, dt):
    """Let one walker at a time use the narrow end of the bookshop walk.

    The staged footpath ends at (6.9, 8.1) m. Between the two cabinets,
    y=6.5 to 7.9 m, two pedestrians cannot pass with 70 cm of clearance
    between centres. The pedestrian who would turn back in that throat
    can step out to the west and return to the same point on the path.
    No change to a destination, pedestrian speed or sensor measurements.
    """
    p = state["p"]
    log = actors.aisle_gate
    if "queue" not in state and not (6.3 < p[0] < 7.45 and 3.8 < p[1] < 8.5):
        return False
    people = [o["p"] for a, o in zip(actors.specs, actors.dyn)
              if o is not state and o["here"] and a["kind"] == "person"]
    busy = [q for q in people if 6.05 < q[0] < 7.95 and 5.15 < q[1] < 8.6]
    if "queue" not in state:
        if not busy:
            return False
        q = min(busy, key=lambda x: math.dist(x, p))
        # Retreat on the side where this pedestrian is already standing.
        y = 8.1 if p[1] > q[1] and p[1] >= 5.9 else min(p[1], 6.1)
        entrance = np.array([6.9, y])
        bay = np.array([5.5, y])
        if (not actors.lane_plan.segment(p, entrance)
                or not actors.lane_plan.segment(entrance, bay)):
            return False
        state["queue"] = [entrance, bay, entrance.copy()]
        state["wait"] = max(.30, state["wait"])
        log["reservations"] += 1

    state["v"][:] = 0.
    if state["wait"] > 0.:
        state["wait"] -= dt
        return True
    targets = state["queue"]
    if not targets:
        del state["queue"]
        return False
    if len(targets) == 1 and (busy or 5.1 < robot[1] < 8.75 and 5.8 < robot[0] < 8.1):
        log["holds"] += 1
        return True
    d = targets[0] - p
    distance = float(np.linalg.norm(d))
    if distance < .002:
        targets.pop(0)
        state["wait"] = .28
        return True
    v = d * min(1./dt, spec["v"]/distance)
    trial = p + dt*v
    if (not actors.lane_plan.segment(p, trial)
            or any(math.dist(q, trial) < min(.70, math.dist(q, p)) for q in people)
            or actors._off(trial, robot) < min(0., actors._off(p, robot))):
        log["holds"] += 1
        return True
    state["v"] = v
    p[:] = trial
    return True
