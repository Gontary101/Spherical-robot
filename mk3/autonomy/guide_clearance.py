"""Optional guide route for Play. No changes to the robot's map or sensors."""
import math

import numpy as np
from scipy.spatial import cKDTree

from planner import Atlas
import quarterworld as Q


def bounds(g):
    """Half-sizes of the enclosing world-aligned box."""
    if g["type"] == "box":
        return np.abs(Q._axes(g)) @ g["size"]
    r = g["size"][0]
    if g["type"] == "sphere":
        return np.full(3, r)
    if g["type"] in ("cylinder", "capsule"):
        axis = np.abs(Q._axes(g)[:, 2])
        w = np.sqrt(np.maximum(0., 1 - axis**2)) if g["type"] == "cylinder" else 1.
        return g["size"][1] * axis + r * w
    raise ValueError(f"unhandled geometry {g['name']!r}")


def footprint(g, x, y, c):
    """Intersection of planar cell squares and the projected collision box.

    The caller already tested separation on world X and Y. The remaining
    separating axes are perpendicular to the box's projected edges. Use the
    enclosing XY box directly for round shapes.
    """
    inside = np.ones(x.shape, dtype=bool)
    if g["type"] == "box":
        R = Q._axes(g)[:2]
        for dx, dy in R.T:
            if abs(dx)+abs(dy) > 1e-8:
                extent = np.abs(np.array([-dy, dx]) @ R) @ g["size"]
                inside &= np.abs(dx*y - dy*x) <= extent + c*.5*(abs(dx)+abs(dy)) + 1.e-10
    return inside


def actor_prior(world, full_height=False):
    """Include the initial positions of furniture omitted by the robot survey."""
    p = world.prior
    c = p["cell"]
    occ = p["occ"].copy()
    ny, nx = occ.shape
    for g in world.G:
        fixed = not (g.get("dyn") or Q.MOVED.match(g["name"]))
        if fixed and (not full_height or g["name"] in world.ground_names):
            continue
        x, y, z = g["pos"]
        dx, dy, dz = bounds(g)
        h = world.ground(x, y)
        if not fixed and (z + dz < h or z - dz > h + 1.8):
            continue
        a, b = p["origin"]
        j0, j1 = math.floor((x - dx - a) / c), math.ceil((x + dx - a) / c)
        i0, i1 = math.floor((y - dy - b) / c), math.ceil((y + dy - b) / c)
        window = np.s_[max(0, i0):max(0, min(i1, ny)), max(0, j0):max(0, min(j1, nx))]
        if not fixed:
            occ[window] = True
        elif occ[window].size:
            # Thin slabs and wall caps can miss all the robot survey's
            # cell centres and still intersect an adult at shoulder level.
            i, j = np.indices(occ[window].shape)
            X = a + c*(j+window[1].start+.5) - x
            Y = b + c*(i+window[0].start+.5) - y
            ground = p["h"][window]
            occ[window] |= (footprint(g, X, Y, c)
                            & (z + dz > ground) & (z - dz < ground + 1.8))
    return dict(p, occ=occ)


class BlockedGuide(ValueError):
    """The staged actor cannot reach the requested place safely."""


class GuidePlan:
    def __init__(self, world, radius, *, full_height=False):
        self.survey(world, full_height=full_height)
        self.radius = radius + math.sqrt(.5) * self.c
        self.holds = 0

    def survey(self, world, *, full_height):
        self.p = actor_prior(world, full_height)
        self.c, self.origin = self.p["cell"], np.asarray(self.p["origin"])
        i, j = np.nonzero(self.p["occ"])
        self.index = cKDTree(self.origin + self.c * (np.column_stack((j, i)) + .5))

    def clear(self, points, extra=0.):
        """Disc against the occupied cells, enclosing each cell by a circle."""
        return bool(np.all(self.index.query(points)[0] > self.radius + extra))

    def segment(self, a, b):
        """Check the closest point of this segment to each nearby cell."""
        u = b - a
        d2 = float(u @ u)
        near = self.index.query_ball_point(.5 * (a + b), self.radius + .5 * math.sqrt(d2))
        if not near:
            return True
        d = self.index.data[near] - a
        t = np.clip(d @ u / max(d2, 1.e-12), 0., 1.)
        return bool(np.all(np.linalg.norm(d - t[:, None] * u, axis=1) > self.radius))

    def allow(self, a, b):
        if not self.segment(a, b):
            self.holds += 1
            return False
        if hasattr(self, "stride"):
            # Only the guide calls allow(), on the native 50 Hz actor clock.
            # As for the other walkers, stop before reversing a moving
            # stride. Count only clear proposals, so a blocked path cannot
            # shorten the pause. Never change a position or its velocity.
            v = (b-a) / .02
            old = getattr(self, "last_stride", None)
            if old is not None and old @ v < -.1:
                self.last_stride = None
                self.rest = 15
                self.stride["pauses"] += 1
            if getattr(self, "rest", 0):
                self.rest -= 1
                self.stride["held"] += 1
                return False
            self.last_stride = v
        return True

    def corridor(self, start, end):
        """Apply the original route mask and static clearances to a shortcut."""
        n = max(2, math.ceil(math.dist(start, end) / .025))
        xy = np.linspace(start, end, n+1)
        j, i = np.floor((xy-self.origin)/self.c).astype(int).T
        ny, nx = self.route_mask.shape
        inside = (i >= 0) & (i < ny) & (j >= 0) & (j < nx)
        return bool(inside.all() and self.route_mask[i, j].all() and self.segment(start, end))

    def route(self, a, b, robot):
        """Keep the original Atlas disallowances and the same destination.

        Include the robot where the actor sees it at departure. The usual
        stop, look back and avoidance rules still run during the walk.
        """
        p = self.p
        occ = p["occ"].copy()
        i, j = np.ogrid[:occ.shape[0], :occ.shape[1]]
        # 0.70 m plus the Atlas inflation, before reactive avoidance.
        occ |= ((self.origin[0] + (j + .5) * self.c - robot[0])**2
                + (self.origin[1] + (i + .5) * self.c - robot[1])**2 < .70**2)
        atlas = Atlas(dict(p, occ=occ))
        atlas.field(b, 0.)
        if hasattr(self, "passes"):
            self.route_mask = atlas.free.copy()
        g = atlas.G
        i, j, k = atlas.cells(np.array([a[0]]), np.array([a[1]]))
        i, j = int(i[0]), int(j[0])
        if not k[0] or not np.isfinite(g[i, j]):
            raise BlockedGuide(f"guide starts outside the connected map at {a}")
        cells = []
        while g[i, j] > 0 and len(cells) < 5000:
            s = g[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2]
            di, dj = np.unravel_index(np.argmin(s), s.shape)
            ii, jj = max(i - 1, 0) + di, max(j - 1, 0) + dj
            if (ii, jj) == (i, j):
                break
            i, j = ii, jj
            cells.append(self.origin + np.array([j + .5, i + .5]) * self.c)
        # Play accepts 0.6 m. Leave 0.1 m for the walker reaching its last
        # waypoint and an extra cell fraction for rounding.
        if not cells or math.dist(cells[-1], b) > .48:
            raise BlockedGuide(f"no route for the guide to {b} from {a}")

        def follows_map(u, v):
            n = max(2, math.ceil(math.dist(u, v) / .025))
            q = np.linspace(u, v, n + 1)
            i, j, k = atlas.cells(*q.T)
            # The actor can start within half a sample of the inflated
            # boundary after a detour. Check the continuous cell-disc
            # distances, including both endpoints, as for live steps.
            return k.all() and atlas.free[i, j].all() and self.segment(u, v)

        way = []
        start, idx = a, 0
        while idx < len(cells):
            end = min(len(cells) - 1, idx + 7)
            while end > idx and not follows_map(start, cells[end]):
                end -= 1
            if not follows_map(start, cells[end]):
                raise BlockedGuide(f"blocked guide segment {start} -> {cells[end]}")
            way.append(cells[end])
            start, idx = way[-1], end + 1
        return way
