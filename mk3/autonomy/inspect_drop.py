"""One bounded observation detour per fixed map goal.

The evidence below requests a viewpoint, never free space. A dropped
floor may have an apparently flat bottom. Only the normal sensing and
traversal rules can reopen the route.
"""
import numpy as np

from perception import CELL

RANGE = 1.6                    # Terrain.update can reconsider a drop up close
STANDOFF = .85                 # minimum distance to the front of the viewing strip
CLEAR = .60                    # exclude hazards around a proposed observation point
HALF_STRIP = .65
MAX_SHIFT = 3 * RANGE          # maximum progress of the observation front
STALL = 30.                    # seconds without measurable forward progress


def points(m, i, j):
    return m.org + (np.column_stack((j, i)) + .5) * CELL


def suspects(T):
    """Where did a previously traversed patch get a void followed by direct
    returns? Require a nearly level 25 cm patch around each contradictory ray.
    """
    m = T.m
    i, j = np.nonzero(T.drop & T.stood & T.known & ~T.steep)
    k = (i >= 2) & (j >= 2) & (i < m.N - 2) & (j < m.N - 2)
    i, j = i[k], j[k]
    k = ((m.t_hole[i, j] >= 0) & (m.t_seen[i, j] > m.t_hole[i, j]) &
         (m.t_hit[i, j] < 0.) & (m.votes[i, j] <= 0.) & (m.gone[i, j] == 0.) &
         (T.edge[i, j] == 0.) & (T.look[i, j] == 0))
    i, j = i[k], j[k]
    di, dj = np.mgrid[-2:3, -2:3]
    p = (i[:, None] + di.ravel(), j[:, None] + dj.ravel())
    h = m.h[p]
    known = np.isfinite(h) & T.known[p]
    span = np.max(np.where(known, h, -np.inf), axis=1) - np.min(np.where(known, h, np.inf), axis=1)
    k = (span <= .035) & (known.sum(axis=1) >= 18) & np.isfinite(m.h[i, j])
    return points(m, i[k], j[k])


def nearby(T, centre, u, width):
    """Relative positions of warnings on a strip. Require the whole search window."""
    m = T.m
    i, j = m.idx(*centre)
    n = int(np.ceil(width / CELL))
    if min(i, j, m.N - i - 1, m.N - j - 1) < n:
        return np.empty((0, 2))
    a, b = np.nonzero(T.drop[i-n:i+n+1, j-n:j+n+1])
    offset = points(m, a + i - n, b + j - n) - centre
    side = np.array([-u[1], u[0]])
    return offset[np.abs(offset @ side) <= HALF_STRIP]


def viewpoint(T, centre, u):
    """Look from this side of the nearest warning. The full disk must be clear
    of recorded risks even outside the strip. Normal unseen-ground rules apply.
    """
    m = T.m
    near = nearby(T, centre, u, 1.5)
    if not len(near):
        return None
    front = np.max(near @ u)
    lateral = np.array([-u[1], u[0]])
    n = int(np.ceil(CLEAR / CELL))
    di, dj = np.mgrid[-n:n+1, -n:n+1]
    mask = np.hypot(di, dj) <= n
    for gap in (STANDOFF, .95, 1.05, 1.15):
        for offset in (0., .15, -.15, .30, -.30):
            aim = centre + (front + gap) * u + offset * lateral
            i, j = m.idx(*aim)
            if min(i, j, m.N - i - 1, m.N - j - 1) < n:
                continue
            p = (i + di[mask], j + dj[mask])
            if not (T.known[i, j] and np.isfinite(m.h[i, j]) and T.known[p].mean() >= .90):
                continue
            if (T.tall[p] | T.low[p] | T.steep[p] | (T.edge[p] > 0) | T.drop[p] | T.rim[p]).any():
                continue
            return aim
    return None


def start(f, here, eta, speed, t):
    """Require a substantial detour and a cluster of contradictions on the direct route."""
    chord = np.linalg.norm(here - f.goal)
    if chord < 3. or eta < max(2. * chord / speed, chord / speed + 25.):
        return None
    pts = suspects(f.T)
    a, b = np.linalg.norm(pts - here, axis=1), np.linalg.norm(pts - f.goal, axis=1)
    k = ((a > RANGE) & (b > 1.) & (a + b <= 1.30 * chord) &
         (((here - pts) * (pts - f.goal)).sum(axis=1) > 0.))
    pts = pts[k]
    if len(pts) < 3:
        return None
    for anchor in pts[np.argsort((a + b)[k])]:
        group = pts[np.linalg.norm(pts - anchor, axis=1) < .85]
        if len(group) < 3:
            continue
        centre = np.median(group, axis=0)
        u = (centre - f.goal) / np.linalg.norm(centre - f.goal)
        aim = viewpoint(f.T, centre, u)
        if aim is None or np.dot(here - aim, u) <= .25:
            continue
        travel = 2. * np.linalg.norm(here - aim) / speed
        f.inspection = dict(goal=f.goal.copy(), centre=centre, u=u, aim=aim, done=False,
                            started=t, end=t + travel + 90., stall=t + travel + STALL,
                            best=float(here @ u), anchor=centre.copy())
        return aim
    return None


def select(f, here, eta, speed, t):
    """Choose a cost target only. A new go_to clears the per-goal state."""
    state = getattr(f, "inspection", None)
    if state is None:
        return start(f, here, eta, speed, t)
    if state["done"]:
        return None
    state["done"] = True
    if t >= min(state["end"], state["stall"]) or np.linalg.norm(f.goal - state["goal"]) > 1.:
        return None
    # A close scan may resolve the nearest warning while uncovering
    # another. The next viewpoint must be within RANGE of the last front.
    last, u = state["centre"], state["u"]
    reach = RANGE + STANDOFF
    delta = nearby(f.T, last, u, reach)
    delta = delta[np.linalg.norm(delta, axis=1) < reach]
    if not len(delta):
        return None
    centre = last + min(0., float(np.max(delta @ u))) * u
    if np.linalg.norm(centre - state["anchor"]) > MAX_SHIFT or (centre - f.goal) @ u <= 1.:
        return None
    aim = viewpoint(f.T, centre, u)
    if aim is None or np.dot(here - aim, u) <= .22 or np.linalg.norm(last - aim) > RANGE:
        return None
    if here @ u < state["best"] - .40:
        state.update(best=float(here @ u), stall=max(state["stall"], t + STALL))
    state.update(aim=aim, centre=centre, done=False)
    return aim
