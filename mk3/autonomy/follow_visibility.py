"""Choose a visible following station after a break in the measured trail."""
import math

import numpy as np

from follow_association import RegisteredFollow
from mission import KEEP
from planner import BALL


def visible(x, y, points, radius):
    d = points - x
    u = y - x
    k = np.clip(d @ u / max(1.e-10, float(u @ u)), 0., 1.)
    return not np.any(np.linalg.norm(d - u * k[:, None], axis=1) < radius)


def choose(nav, q, goal):
    if nav.sure is not True or nav.p2m is None or nav.prior is None:
        return None
    me = nav.pos[:2]
    guide = q["x"]
    if np.linalg.norm(me - guide) <= KEEP + .35:
        return None
    # Find obstacles just around the candidate arc, then unproject into odometry.
    prior = nav.prior
    c, s, tx, ty = nav.p2m
    R = np.array([[c, -s], [s, c]])
    cell = prior["cell"]
    centre = (R @ guide + [tx, ty] - prior["origin"]) / cell
    r = (KEEP + BALL) / cell + 2.
    size = np.array(prior["occ"].shape[::-1])
    # Never infer a clear line of sight from missing cells at a map edge.
    if np.any(centre - r < 0.) or np.any(centre + r > size):
        return None
    j0, i0 = np.floor(centre - r).astype(int)
    j1, i1 = np.ceil(centre + r).astype(int)
    i, j = np.nonzero(prior["occ"][i0:i1, j0:j1])
    if len(i) == 0:
        return None
    points = (((np.column_stack([j + j0, i + i0]) + .5) * cell + prior["origin"]) - [tx, ty]) @ R
    width = BALL + math.sqrt(.5) * cell
    if visible(guide, goal, points, width):
        return None
    # Traverse the near semicircle from the direct heading first; reserve
    # a body-wide sightline to the guide. The normal planners decide access.
    yaw = math.atan2(*(me-guide)[::-1])
    for step in range(10):
        for side in (-1, 1):
            t = yaw + math.radians(step * side * 10.)
            p = guide + KEEP * np.array([math.cos(t), math.sin(t)])
            if visible(p, guide, points, width):
                return p
    return None


def yield_to_oncoming(nav, q, t):
    """Ask the ordinary planner to brake before a walker covers the target.

    Only a live measurement of both pedestrians can start a pause. The
    passing corridor includes the normal slow-motion clearance. Consider
    the oncoming body once it is within one diameter of the target along
    the sightline and at most six seconds from the robot. One bounded
    pause per approach. The planner remains free to move away.
    """
    if (q["t"] != t or nav.low or nav.deaf or nav.sure is not True
            or nav.p2m is None or nav.prior is None or nav.view is None):
        return False
    me = nav.pos[:2]
    d = q["x"] - me
    radius = np.linalg.norm(d)
    if radius <= KEEP + .35:
        return False
    axis = d / radius
    normal = np.array([-axis[1], axis[0]])
    previous, until = q.get("yield_for", (None, -math.inf))
    if t <= until:
        return True
    for person in nav.people:
        if person[0] in (q["id"], previous) or person[8] != 0.:
            continue
        rel = person[1:3] - me
        speed = -np.asarray(person[3:5]) @ axis
        along = rel @ axis
        if speed < .35 or not KEEP < along < radius + 2 * person[7]:
            continue
        if abs(rel @ normal) > person[7] + BALL + nav.SLOW or along / speed > 6.:
            continue
        q["yield_for"] = person[0], t + min(4., along / speed)
        return True
    return False


def crossing_ahead(nav, q):
    """Check the same oncoming walker during an active, measured pause.

    Use the 1.5 m neighbourhood from Autonomy._stuck. A distant walker
    can prompt a pause without clearing the no-progress history.
    """
    who, until = q["yield_for"]
    # Reconsider progress only at the last 10 Hz scan of the requested
    # pause. If either measurement vanished meanwhile, keep the history.
    if not 0. <= until - q["t"] < .1 - 1.e-9:
        return False
    axis = q["x"] - nav.pos[:2]
    axis = axis / np.linalg.norm(axis)
    normal = np.array([-axis[1], axis[0]])
    for person in nav.people:
        if person[0] != who or who == q["id"] or person[8] != 0.:
            continue
        rel = person[1:3] - nav.pos[:2]
        if (0. < rel @ axis and np.linalg.norm(rel) < 1.5
                and abs(rel @ normal) < person[7] + BALL + nav.SLOW
                and np.asarray(person[3:5]) @ axis <= .2):
            return True
    return False


def walker_behind(nav, q):
    """Check the rear passing corridor in the frame of the live sightline."""
    axis = q["x"] - nav.pos[:2]
    axis = axis / np.linalg.norm(axis)
    normal = np.array([-axis[1], axis[0]])
    for person in nav.people:
        if person[0] == q["id"] or person[8] != 0.:
            continue
        rel = person[1:3] - nav.pos[:2]
        if (-KEEP < rel @ axis < 0. and abs(rel @ normal) < person[7] + BALL + nav.SLOW
                and np.asarray(person[3:5]) @ axis >= -.2):
            return True
    return False


def next_turn(nav, q, t, fenced):
    """Offer the first leg of a longer measured detour after a standstill.

    A second visible point can establish which way the trail continues.
    Only the first point is a motion goal. Never send the robot to the
    second point without a new observation and fresh geometry checks.
    """
    me, target = nav.pos[:2], q["x"]
    if t > q.get("detour_until", -math.inf):
        # If both have paused, do not initiate an unrelated new turn.
        # A cooperative guide may wait after turning. Allow one more
        # interval for the same track only when a measured proposal from
        # the moving interval was still current in this second of history.
        when, track = q.get("detour_recheck", (-math.inf, None))
        speed = float(np.linalg.norm(q["v"]))
        if (not q["was"] or t - q["was"][0][0] < 1. or not math.isfinite(speed)
                or speed < .35 and not (0. < t - when <= 1. and track == q["id"])):
            return None
        recent = [row for row in nav.trail if t - 1. - 1.e-6 <= row[0] <= t]
        if (len(recent) < 10 or t - recent[0][0] < .95
                or max(math.dist(me, row[1:3]) for row in recent) >= .10):
            return None
        # The normal no-progress timer and collision gates keep running.
        q["detour_until"] = t + 4.
        q["detour_track"] = q["id"] if speed >= .35 else None
        q.pop("detour_recheck", None)
    trail = [target]
    for point in reversed(q["trail"]):
        if math.dist(point, trail[-1]) > .8:
            break
        trail.append(point)
    nearest = min(range(len(trail)), key=lambda i: math.dist(me, trail[i]))
    if math.dist(me, trail[nearest]) > .5:
        return None
    # Search forward on the measured path from the robot's current station.
    for i in range(1, nearest):
        point = trail[i]
        if math.dist(point, target) < KEEP or math.dist(point, me) < .35:
            continue
        heading = math.atan2(*(point - me)[::-1])
        room = nav.view.clearance(*point, heading, edges=True)
        if not math.isfinite(room) or room < .06 or fenced(me, point):
            continue
        if not fenced(point, target):
            return point.copy()
        for later in trail[1:i]:
            if .25 < math.dist(point, later) <= KEEP and not fenced(point, later) and not fenced(later, target):
                return point.copy()
    return None


def visible_bend(nav, q, t, fenced):
    """Offer the observed turn around a fence as an intermediate goal.

    Use the continuous portion of the trail only. All legs must be clear
    of measured tall obstacles. Check the footprint at the proposed turn
    including rims. The path around furniture and the actual commands
    remain the responsibility of the usual planners and safety gates.
    """
    me, target = nav.pos[:2], q["x"]
    if (q["t"] != t or nav.low or nav.deaf or nav.sure is not True
            or nav.p2m is None or nav.prior is None or nav.view is None
            or np.linalg.norm(target - me) <= KEEP + .35 or not fenced(me, target)):
        return None
    if getattr(nav, "guide_detour", False):
        turn = next_turn(nav, q, t, fenced)
        if turn is not None:
            if q.get("detour_track") == q["id"]:
                q["detour_recheck"] = t, q["id"]
            return turn
    previous = target
    for point in reversed(q["trail"]):
        if np.linalg.norm(previous - point) > .8:
            break
        previous = point
        route = point - me
        if np.linalg.norm(point - target) < KEEP or np.linalg.norm(route) < .35:
            continue
        heading = math.atan2(route[1], route[0])
        room = nav.view.clearance(*point, heading, edges=True)
        if math.isfinite(room) and room >= .06 and not fenced(me, point) and not fenced(point, target):
            return point.copy()
    return None


class VisibleFollow(RegisteredFollow):
    """Request a clear following position and face a stationary guide after a gap."""

    def _station(self):
        n, q = self.nav, self.person
        if not (self.task and q and self.state == "following" and n.goal is not None
                and self.task["observations_only"] and not n.deaf and n.start is None
                and n.sure is True and n.p2m is not None and n.prior is not None):
            return
        # The old trail cannot be interpolated across an occlusion.
        trail = q["trail"]
        if len(trail) < 2 or not np.any(np.linalg.norm(np.diff(trail[-7:], axis=0), axis=1) > .8):
            return
        if "station" in q and np.linalg.norm(q["x"] - q["anchor"]) > .25:
            del q["station"]
        if q["t"] == self.t and "station" not in q:
            g = choose(n, q, n.goal["xy"])
            if g is not None:
                q.update(station=g, anchor=q["x"].copy())
        if "station" in q and np.linalg.norm(n.pos[:2] - q["x"]) > KEEP + .35:
            n.track(q["station"])
            self.data.update(visible_station=True)
            return True

    def _follow(self, p, cmd):
        out = super()._follow(p, cmd)
        n, q = self.nav, self.person
        if n.goal is not None and n.goal.get("align"):
            n.goal["h"] = None
            n.goal.pop("align")
        # Only the station actually selected on this tick can request a turn.
        station = self._station()
        if (getattr(n, "protect_sightline", False) and self.task and q and self.state == "following"
                and n.goal is not None and self.task["observations_only"] and not n.goal.get("align")
                and yield_to_oncoming(n, q, self.t)):
            # A requested pause between pedestrians is not a failed drive.
            # Start a new progress window before considering a retreat into
            # the rear corridor. Keep the measured guide trail and all gates.
            if getattr(n, "yield_progress", False):
                front = getattr(n, "yield_front", None)
                if front is not None and n.trail and crossing_ahead(n, q):
                    front["resets_s"].append(round(self.t, 1))
                    n.trail.clear()
                if walker_behind(n, q):
                    n.trail.clear()
                    self.data.update(rear_occupied=True)
            n.track(n.pos[:2].copy())
            self.data.update(yield_to_oncoming=True)
            return out
        if (getattr(n, "visible_bend", False) and self.task and q and self.state == "following"
                and n.goal is not None and self.task["observations_only"] and not station):
            bend = visible_bend(n, q, self.t, self._fenced)
            if bend is not None:
                n.track(bend)
                self.data.update(visible_bend=True)
        if not station:
            return out
        # Do not brake on the first frame after reacquisition. Wait until
        # a full second of new observations supports a stationary guide.
        if "orient" not in q:
            if (q["t"] != self.t or not q["was"] or self.t - q["was"][0][0] < 1.
                    or np.linalg.norm(q["v"]) >= .25):
                return out
        if q.get("aligned") is not None and np.linalg.norm(q["aligned"] - q["x"]) < 1.:
            return out
        h = math.atan2(*(q["station"] - n.pos[:2])[::-1])
        c = math.cos(h - n.yaw)
        if c > .9:
            q["aligned"] = q["x"].copy()
            return out
        if c < .6 or "orient" in q:
            q.setdefault("orient", self.t)
            if self.t - q["orient"] < 3.:
                n.track(n.pos[:2].copy())
                n.goal.update(h=h, align=True)
                self.data.update(align=True)
        return out
