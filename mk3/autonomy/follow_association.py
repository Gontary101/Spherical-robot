"""Experimental delayed association based on time of first sight, in odometry.

Begin with a current survey. Never use a predicted candidate to renew sighting
or change which tracks motion planning sees.
"""
import numpy as np

from mission import Mission


def candidate(q, k, row, t):
    """Can the new track close a short gap along a single line of motion?"""
    gap, delay = k.t0 - q["t"], t - k.t0
    if row[8] != 0 or not 0 < gap <= 3. or not .4 <= delay <= Mission.LOST or k.hits < 5:
        return False
    speed = np.linalg.norm(q["v"])
    if speed < .35:
        return False
    along = q["v"] / speed
    approach, walked = k.z0 - q["x"], np.array(row[1:3]) - k.z0
    # Compare distances and speeds across the invisible section, then
    # require the new track itself to continue along this heading.
    d, w = np.linalg.norm(approach), np.linalg.norm(walked)
    if d < .5 or w < .5 or not 2 / 3 <= d / (gap * speed) <= 1.5:
        return False
    if approach @ along < .9 * d or walked @ along < .8 * w:
        return False
    # A crossing need not change overall distance. Check the post-gap
    # motion separately, including a possible stationary instant.
    return bool(2 / 3 <= w / (speed * delay) <= 1.5)


class MeasuredFollow(Mission):
    """Use only measured positions to confirm the guide."""
    def follow(self, near=None, seconds=None, now=False):
        super().follow(near, seconds, now, observations_only=True)


class RegisteredFollow(Mission):
    """Use a fixed survey and require motion evidence after a prolonged gap."""
    def follow(self, near=None, seconds=None, now=False):
        super().follow(near, seconds, now, observations_only=True, fixed_map=True)

    def _again(self, q, people):
        # Beyond the normal horizon, a new track near a moving guide's
        # old location can be a passer-by. Require the whole motion test.
        if self.t - q["t"] >= 3. and np.linalg.norm(q["v"]) >= .25:
            return self._delayed(q, people)
        return super()._again(q, people)

    def _delayed(self, q, people):
        dt = self.t - q["t"]
        if not 3. <= dt <= 3. + self.LOST:
            return []
        # Check ambiguity at the first return, using the original Mission
        # motion envelope. Tracks born too far away do not compete. Include
        # coasted alternatives in this veto, never as positive evidence.
        tracks = {k.id: k for k in self.nav.tracker.tracks}
        plausible = []
        for r in self.nav.people:
            if r[0] in q["others"]:
                continue
            k = tracks.get(r[0])
            if k is None:
                return []
            gap = k.t0 - q["t"]
            if gap <= 0.:
                return []
            centre = q["x"] + q["v"] * min(gap, 1.5)
            if np.linalg.norm(k.z0 - centre) < .5 + .6 * gap:
                plausible.append(k)
        if len(plausible) != 1:
            return []
        k = plausible[0]
        r = next((r for r in people if r[0] == k.id), None)
        if r is None or not candidate(q, k, r, self.t):
            return []
        return [r]

    def _match(self, q, people, measured):
        if not measured or not self.task.get("fixed_map", False):
            return super()._match(q, people, measured)
        identifier = q["id"]
        previous, count = q.get("rejections", (None, 0))
        if previous != identifier:
            count = 0
        if count < 2:
            fresh = next((r for r in self.nav.people if r[0] == identifier and r[8] == 0), None)
            if fresh is not None:
                count = count + 1 if self._fixed_obstacle(fresh) else 0
                q["rejections"] = identifier, count
        if count < 2:
            return super()._match(q, people, measured)
        # No assignments from the old identifier, even if a later centroid
        # straddles the boundary. Require a *new* track with motion evidence.
        q["others"].add(identifier)
        return self._delayed(q, people)
