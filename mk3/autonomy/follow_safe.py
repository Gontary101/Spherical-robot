"""Two opt-in follow experiments. See handoff/follow_safe.md.

Use GuardedMission(nav).follow(observations_only=True) to request a passing
waypoint. CornerMission adds a separate identity hypothesis. Simulation only.
"""

from dataclasses import dataclass

import numpy as np

from mission import KEEP, Mission


@dataclass
class Passage:
    person: int
    until: float
    goal: np.ndarray
    crossing: np.ndarray


class PassingSpace:
    """When the current position will be in somebody's path, leave them room."""

    def __init__(self):
        self.history = {}
        self.active = None

    def choose(self, t, me, people):
        """Use only fresh centres to fit a secant. Never advance the guide clock."""
        self.history = {
            k: [(s, x) for s, x in points if t - s <= 0.8]
            for k, points in self.history.items() if t - points[-1][0] <= 0.8
        }
        best = None
        for row in people:
            if row[8] != 0:
                continue
            key, x = row[0], np.array(row[1:3])
            points = self.history.setdefault(key, [])
            points.append((t, x))
            s, start = points[0]
            if t - s < 0.5 or len(points) < 5:
                continue
            v = (x - start) / (t - s)
            speed = np.linalg.norm(v)
            if speed < 0.35:
                continue
            tangent = v / speed
            d = me - x
            # Time to closest approach if the robot waits here. Trigger when the
            # walker enters the KEEP disc in the next three seconds.
            tau = float(d @ tangent / speed)
            if tau <= 0 or np.linalg.norm(d - min(tau, 3.0) * v) >= KEEP:
                continue
            normal = np.array([-tangent[1], tangent[0]])
            lateral = d @ normal
            side = 1 if lateral >= 0 else -1
            # Orthogonal projection to the nearest side of the walking line.
            # Arrival in Autonomy accepts a 0.15 m track radius plus 0.05 m.
            g = me + (side * (KEEP + 0.2) - lateral) * normal
            if best is None or tau < best[0]:
                best = tau, Passage(key, t + tau + 0.6, g, x + tau * v)

        active = self.active
        if active and t > active.until:
            # At the predicted crossing time a walker may have stopped or turned.
            # Extend the wait while they were seen recently near the crossing.
            # Loss ends this extension. It cannot certify an empty crossing.
            seen = self.history.get(active.person)
            if not seen or np.linalg.norm(seen[-1][1] - active.crossing) >= KEEP:
                self.active = None
        if self.active is None and best:
            self.active = best[1]
        return self.active


class GuardedMission(Mission):
    def _start(self):
        super()._start()
        self.passing = PassingSpace()

    def _follow(self, p, cmd):
        if self.person is None:  # also after loss of the odometry frame
            self.passing = PassingSpace()
        out = super()._follow(p, cmd)
        # Respect nav.stop() and the current command. This is a goal for
        # subsequent ticks through the ordinary planners and command gates.
        if self.task and self.task["observations_only"] and self.person and self.nav.goal is not None:
            passage = self.passing.choose(self.t, self.nav.pos[:2], self.nav.people)
            if passage:
                self.nav.track(passage.goal)
                self.data.update(yield_to=passage.person)
        return out


def corner_times(before, after, offset):
    """Time spent on the two straight legs of a turn, or None for poorly separated headings."""
    legs = np.column_stack((before, after))
    if abs(np.linalg.det(legs)) <= 0.5 * np.linalg.norm(before) * np.linalg.norm(after):
        return None
    return np.linalg.solve(legs, offset)


class CornerMission(GuardedMission):
    """Also try a single change of direction with an unknown stationary interval."""

    def _again(self, q, people):
        c = super()._again(q, people)
        if c or not self.task["observations_only"]:
            return c
        dt = self.t - q["t"]
        speed = np.linalg.norm(q["v"])
        if not 3.0 <= dt <= 8.0 or speed < 0.35:
            return []
        rows = {r[0]: r for r in people if r[8] == 0}
        ids = rows.keys() - q["others"]
        if len(ids) != 1 or not q["others"].issubset(rows):
            return []
        row = rows[ids.pop()]
        track = next((k for k in self.nav.tracker.tracks if k.id == row[0]), None)
        if track is None or track.t0 <= q["t"] or track.hits < 6:
            return []
        age = self.t - track.t0
        delta = np.array(row[1:3]) - track.z0
        if age < 0.6 or np.linalg.norm(delta) < 0.5:
            return []
        v = delta / age
        if not 2 / 3 <= np.linalg.norm(v) / speed <= 1.5:
            return []
        legs = corner_times(q["v"], v, track.z0 - q["x"])
        if legs is None or np.min(legs) < 0.0 or sum(legs) > track.t0 - q["t"]:
            return []
        return [row]
