"""Stationary support between two moving, independently measured tracks.

Compact LiDAR returns do not renew observations. They can support the
hypothesis that the first walker stopped, then walked again from there.
"""

from math import dist, sqrt

import numpy as np
from follow_visibility import VisibleFollow, visible
from scipy import ndimage
from stack import calibrated_packet


def bodies(cloud, pose, last):
    """Compact vertical returns in a 3 m square around the last sighting."""
    d = cloud - pose
    select = (d[:, 2] > -0.04) & (d[:, 2] < 1.4) & (np.max(np.abs(cloud[:, :2] - last), axis=1) < 1.50)
    points = cloud[select]
    if len(points) < 6:
        return []
    bins = np.floor((points[:, :2] - last + 1.5) / 0.10).astype(int).clip(0, 29)
    mask = np.zeros((30, 30), bool)
    mask[tuple(bins.T)] = True
    # A wide target can be split by angular sampling. Bridge a single
    # empty cell before rejecting components too broad to be one body.
    joined = ndimage.binary_dilation(mask, structure=np.ones((2, 2)))
    labels, _count = ndimage.label(joined, np.ones((3, 3)))
    membership = labels[tuple(bins.T)]
    result = []
    for i, area in enumerate(ndimage.find_objects(labels), 1):
        if max(x.stop - x.start for x in area) > 9:
            continue
        pts = points[membership == i]
        if len(pts) < 6 or np.ptp(pts[:, 2]) < 0.45:
            continue
        xy = pts[:, :2]
        centre = xy.mean(axis=0)
        along = centre - pose[:2]
        along /= max(np.linalg.norm(along), 1.0e-6)
        across = np.array([-along[1], along[0]])
        span = np.ptp(xy @ across)
        if not 0.2 <= span <= 0.7 or np.ptp(xy @ along) > 0.45:
            continue
        # Same visible-side range correction as Tracker._clusters.
        centre += along * 0.72 * np.clip(0.5 * span, 0.12, 0.28)
        result.append(centre)
    return result


def restarted(q, k, row, t, witness, confirm=1.2):
    """A distinct pause-and-resume hypothesis; no change to motion-only gates."""
    gap, delay = k.t0 - q["t"], t - k.t0
    if row[8] != 0 or k.hits < 5 or not 0.4 <= delay <= confirm or gap <= 3.0:
        return False
    v = q["v"]
    speed = np.linalg.norm(v)
    if speed < 0.35:
        return False
    u = v / speed
    approach = k.z0 - q["x"]
    if np.linalg.norm(approach) > 0.6 or approach @ u < 0.0 or abs(approach @ [-u[1], u[0]]) > 0.4:
        return False
    # The new track moves forward at comparable speed. Birth near the old
    # position alone is insufficient to identify somebody crossing there.
    walk = np.array(row[1:3]) - k.z0
    dist = np.linalg.norm(walk)
    if dist < 0.5 or not 2 / 3 <= dist / (delay * speed) <= 1.5 or walk @ u < 0.9 * dist:
        return False
    stamps = []
    leaving = []
    for when, centres, near in witness:
        if k.t0 <= when <= t:
            at = k.z0 + walk * ((when - k.t0) / delay)
            close = [x for x in centres if np.linalg.norm(x - at) < 0.30]
            if len(close) > 1:
                return False
            if len(close) == 1:
                leaving.append(when)
            # If the stationary object is still there after the new
            # track has moved off, there were two objects all along.
            if np.linalg.norm(at - k.z0) > 0.45 and any(np.linalg.norm(x - k.z0) < 0.20 for x in centres):
                return False
            continue
        if not q["t"] < when < k.t0:
            continue
        if any(np.linalg.norm(x - k.z0) < 0.8 for x in near):
            return False
        candidates = [x for x in centres if np.linalg.norm(x - k.z0) < 0.35]
        if len(candidates) > 1:
            return False
        if candidates:
            stamps.append(when)
    if len(leaving) < max(3, 0.6 * delay * 10.0) or t - leaving[-1] > 0.2:
        return False
    if len(stamps) < 10 or stamps[-1] - stamps[0] < 1.0:
        return False
    # The first body return must be within the ordinary gap limit; require
    # ongoing support to the next track, with no gaps beyond LOST.
    return bool(
        stamps[0] - q["t"] <= 3.0
        and k.t0 - stamps[-1] <= 0.4
        and max(np.diff(stamps)) <= confirm
        and len(stamps) >= 0.6 * (gap * 10.0 - 1.0)
    )


def confirmed(q, row, t):
    """Hold only a same-ID return after missed scans. New-track association
    has separate evidence requirements. Motion planning retains every mover.
    """
    if row[8] != 0:
        return False
    old = q.pop("unchecked", None)
    if row[0] != q["id"] or t - q["t"] < 0.15:
        return True
    z = row[1:3]
    if old is not None and row[0] == old[0] and 0.0 < t - old[1] < 0.15:
        dt = t - old[1]
        # Geometric consistency only. Two returns may have correlated
        # errors. Use a nominal 5 cm centre scale and allow brisk motion.
        if dist(z, old[2]) < 3.0 * sqrt(2.0) * 0.05 + 2.0 * dt:
            return True
    q["unchecked"] = row[0], t, tuple(z)
    return False


def timely_pair(nav, q, row, t, lost):
    """Confirm an in-time shadow observation only on the next 10 Hz scan."""
    old = q.get("unchecked")
    if not (getattr(nav, "shadow_search", False) and old and old[0] == row[0] == q["id"]
            and row[8] == 0 and 0. < old[1] - q["t"] <= lost + 1.e-9
            and 0. < t - old[1] <= .1 + 1.e-9 and np.linalg.norm(q["v"]) < .25):
        return False
    if any(dist(x, q["x"]) > .35 for x in (old[2], row[1:3])):
        return False
    if any(dist(r[1:3], x) <= .8 for r in nav.people if r[0] != q["id"]
           for x in (q["x"], old[2], row[1:3])):
        return False
    return any(k.id == row[0] and getattr(k, "shadow_seen", None) == old[1] and k.seen == t
               for k in nav.tracker.tracks)


def clear_departure(nav, origin, centre):
    """Reject surveyed obstructions along the sightline and the first displacement.

    The robot may still need a detour. The local terrain map can retain
    returns from the guide's initial stand, so it only gates motion here.
    """
    prior = nav.prior
    c, s, tx, ty = nav.p2m
    rot = np.array([[c, -s], [s, c]])
    cells = (np.array([nav.pos[:2], origin, centre]) @ rot.T + [tx, ty] - prior["origin"]) / prior["cell"]
    if not np.isfinite(cells).all():
        return False
    j0, i0 = np.floor(cells.min(axis=0) - 2.).astype(int)
    j1, i1 = np.ceil(cells.max(axis=0) + 2.).astype(int)
    if i0 < 0 or j0 < 0 or i1 > prior["occ"].shape[0] or j1 > prior["occ"].shape[1]:
        return False
    blocked = prior["occ"][i0:i1, j0:j1]
    if "seen" in prior:
        blocked = blocked | ~prior["seen"][i0:i1, j0:j1]
    i, j = np.nonzero(blocked)
    points = np.column_stack([j + j0, i + i0]) + .5
    return all(visible(p, cells[2], points, sqrt(.5)) for p in cells[:2])


def departing(k, row):
    """Correlated sightings of a facade can satisfy the ordinary moving gate.

    Require evidence of vacated or previously clear space at the height
    of the return. The tracker checks that independently on LiDAR rays.
    A centroid oscillating back and forth also fails the displacement test.
    """
    if not k.left or k.hits < 5:
        return False
    walked = np.array(row[1:3]) - k.z0
    velocity = np.array(row[3:5])
    d, speed = np.linalg.norm(walked), np.linalg.norm(velocity)
    path = sum(dist(a[1:3], b[1:3]) for a, b in zip(k.trail, k.trail[1:]))
    return bool(d > .5 and d >= .6 * path and speed > .3 and walked @ velocity >= .5 * d * speed)


class ConfirmedFollow(VisibleFollow):
    """Measured-only tracking with delayed confirmation after a gap.

    Use only with a registered obstacle survey. Like RegisteredFollow, a coast
    never renews a sighting. The extra returns may only support a new moving
    track that has already passed the ordinary measured and fixed-map filters.
    """

    def _initial_people(self, people):
        n = self.nav
        if not getattr(n, "guide_departure", False):
            return people
        if (self.task.get("selected") or self.task["near"] is not None
                or n.deaf or n.low or n.sure is not True or n.prior is None or n.p2m is None):
            return []
        tracks = {k.id: k for k in n.tracker.tracks}
        eligible = []
        for row in people:
            k = tracks.get(row[0])
            if (k is not None and row[8] == 0. and dist(n.pos[:2], row[1:3]) < 3.
                    and departing(k, row) and clear_departure(n, k.z0, row[1:3])):
                eligible.append(row)
        if len(eligible) != 1:
            return []
        # A recently hidden second departure still makes the choice
        # ambiguous. A prediction alone can veto, never start, an order.
        if any(0. < r[8] <= self.LOST and dist(n.pos[:2], r[1:3]) < 3.
               and r[0] in tracks and tracks[r[0]].left for r in n.people):
            return []
        return eligible

    def _follow(self, p, cmd):
        n, q = self.nav, self.person
        if q is not None:
            now = any(r[0] == q["id"] and r[8] == 0 for r in n.people)
            if (
                not now
                and self.task.get("fixed_map", False)
                and self.task.get("observations_only", False)
                and n.sure is True
                and n.p2m is not None
                and n.prior is not None
                and not n.low
                and not n.deaf
                and p["odom"] == "lio"
                and not p.get("lost")
                and self.t - q["t"] <= self.GIVE_UP
                and np.linalg.norm(q["v"]) >= 0.35
            ):
                packet = calibrated_packet(p)
                cloud = packet["lidar"] @ packet["R"].T + packet["pos"]
                returns = bodies(cloud, n.pos, q["x"])
                others = [np.array(r[1:3]) for r in n.people if r[8] == 0 and r[0] != q["id"]]
                self.witness = getattr(self, "witness", []) + [(self.t, returns, others)]
            else:
                self.witness = []
        out = super()._follow(p, cmd)
        # A map reset clears the position. It cannot authorize selecting
        # a different person during the same continuous order.
        if self.task and self.person is not None and getattr(n, "guide_departure", False):
            self.task["selected"] = True
        if self.person is None or self.person["t"] == self.t:
            self.witness = []
        return out

    def _match(self, q, people, measured):
        same = super()._match(q, people, measured)
        if same and measured and self.t - q["t"] > self.LOST + 1.e-9:
            # A stationary obstacle track can remain in avoidance for many
            # seconds. A passer-by can then inherit its ID, or a new ID at
            # the same spot. Neither proves continuity after losing sight.
            # The only outstanding pair considered here began before
            # the deadline. The ordinary two-centre check still applies.
            if ((same[0][0] == q["id"] or np.linalg.norm(q["v"]) < .25)
                    and not timely_pair(self.nav, q, same[0], self.t, self.LOST)):
                q.pop("unchecked", None)
                return []
        if same and measured and not confirmed(q, same[0], self.t):
            return []
        if (
            same
            or not measured
            or not getattr(self, "witness", None)
            or q.get("rejections", (None, 0))[1] >= 2
            or any(r[0] == q["id"] for r in self.nav.people)
        ):
            return same
        tracks = {k.id: k for k in self.nav.tracker.tracks}
        potential = []
        for r in self.nav.people:
            k = tracks.get(r[0])
            if not k:
                return []
            if np.linalg.norm(k.z0 - q["x"]) <= 0.8 or np.linalg.norm(np.array(r[1:3]) - q["x"]) <= 0.8:
                potential.append(k)
        if len(potential) != 1:
            return []
        k = potential[0]
        if k.id in q["others"]:
            return []
        row = next((r for r in people if r[0] == k.id), None)
        if row is not None and restarted(q, k, row, self.t, self.witness, self.LOST):
            return [row]
        return []
