"""Protect an observed mover from absorbing the identity of a coasted neighbour.

Use only measured cluster geometry and predicted tracker states. Neither
guide labels nor prior occupancy enter this conservative assignment veto.
"""
import numpy as np


def observed_pair_gate(cost, gate, tracks, centres, t, dt):
    """Reject assigning fragments of a single observed body to a far coast.

    The tracker already suppresses duplicate births within 45 cm. A pair
    must satisfy that criterion and both be within 45 cm of the same
    recently measured pedestrian. At least one centre must be within its
    35 cm core. No other predicted track may be within 45 cm of either.
    Only then can we prevent a distant coasting track from taking one
    member of the pair merely to maximize matching cardinality.
    The unmatched hypotheses continue to coast with their normal lifetime.
    """
    ok = cost < gate[:, None]
    if min(cost.shape) < 2:
        return ok
    tight = cost < .45
    for i, track in enumerate(tracks):
        if not track.person or t - track.seen > dt + 1.e-6:
            continue
        js = np.flatnonzero(tight[i] & (tight.sum(axis=0) == 1))
        if len(js) != 2 or cost[i, js].min() >= .35 or np.linalg.norm(centres[js[0]]-centres[js[1]]) >= .45:
            continue
        for k, other in enumerate(tracks):
            if k == i or not other.person or t - other.seen <= dt + 1.e-6:
                continue
            if (cost[k, js] > .45).all() and (cost[k, js] - cost[i, js] > .35).all():
                ok[k, js] = False
    return ok


def merged_return_gate(allowed, cost, tracks, t, dt, coast=0.):
    """Withhold a lone midpoint between two recently observed pedestrians.

    A single centroid cannot place both people. Reject its assignment only
    when both tracks have no other centre nearby and it lies outside the
    inner core of each person (radius minus 5 cm range uncertainty).
    Retain both predictions for avoidance, with their ordinary timeouts.
    """
    if len(tracks) < 2:
        return allowed
    recent = np.asarray([k.person and t-k.seen <= min(.25, 2*dt)+1.e-6 for k in tracks])
    close = cost < .45  # duplicate-birth distance in Tracker.update
    result = allowed.copy()
    for j in np.flatnonzero(close.sum(axis=0) == 2):
        pair = np.flatnonzero(close[:, j])
        if not allowed[pair, j].all() or any(close[i].sum() != 1 for i in pair):
            continue
        first = recent[pair].all() and all(cost[i, j] > tracks[i].r - .05 for i in pair)
        if coast:
            # One scan can return nothing at all. The preceding ambiguity
            # persists only until either member receives a measurement or
            # stops coasting. No synthetic observations enter the filter.
            a, b = (tracks[i] for i in pair)
            stamp = tuple(sorted(((a.id, a.seen), (b.id, b.seen))))
            continuing = all(k.person and t-k.seen < coast and getattr(k, "shared", None) == stamp
                             for k in (a, b))
            if first:
                a.shared = b.shared = stamp
            if not (first or continuing):
                continue
        elif not first:
            continue
        result[:, j] = False
    return result


def stopped_in_shadow(k, tracks, origin, t, coast):
    """Where a slow pedestrian could have stopped behind a nearer walker.

    Apply the standing track's 350 ms stopping model only to a secondary
    search for measured returns. Predictions, covariance and gates stay
    unchanged, including those used by avoidance.
    """
    # Require at least two stopping intervals in the stationary spot.
    # Longer than 1 s already invokes Tracker.update's native pause.
    age = t - k.seen
    if not (k.person and k.far > .5 and .35 < age <= coast + 1.e-9 and .70 <= k.still <= 1.):
        return None
    if np.linalg.norm(k.x[2:]) > .4:
        return None
    stop = k.x[:2] - (age - .35) * k.x[2:]
    delta = stop - origin[:2]
    distance = np.linalg.norm(delta)
    if distance < 2 * k.r:
        return None
    axis = delta / distance
    blocked = False
    for other in tracks:
        if other is k:
            continue
        if np.linalg.norm(other.x[:2] - stop) < .8:
            return None
        if other.person and t - other.seen <= .15:
            r = other.x[:2] - origin[:2]
            if other.r < r @ axis < distance - k.r - other.r and abs(r @ [-axis[1], axis[0]]) < other.r:
                blocked = True
    return stop if blocked else None


def vertical_patch(points, radius):
    """Require a compact upright return, even if only its edge is exposed."""
    return (len(points) >= 6 and np.ptp(points[:, 2]) >= .45
            and np.linalg.norm(np.ptp(points[:, :2], axis=0)) <= 2 * radius)


def standing_edge_gate(allowed, tracks, t, origin, members, established):
    """Do not pull a standing pedestrian onto an exposed background edge.

    During a partial occlusion, a tall stationary shelf can survive the
    normal cluster size test. Reject clusters supported predominantly
    by established high cells, even after prediction drift has moved the
    subject toward the obstruction. A few new returns can still pass
    the existing range-dependent cluster test after the walker clears.
    The veto leaves other associations and obstacle data intact.
    """
    if len(tracks) < 2:
        return allowed
    result = allowed.copy()
    for i, subject in enumerate(tracks):
        if not (subject.person and subject.far > .5 and subject.still > 1.
                and np.linalg.norm(subject.x[2:]) < .4):
            continue
        delta = subject.x[:2] - origin[:2]
        distance = np.linalg.norm(delta)
        if distance < 2 * subject.r:
            continue
        axis = delta / distance
        for other in tracks:
            if other is subject or not other.person or t - other.seen > .15:
                continue
            ray = other.x[:2] - origin[:2]
            along = ray @ axis
            # Project the half-width of the far body onto the near plane.
            if not other.r < along < distance - subject.r - other.r:
                continue
            if abs(ray @ [-axis[1], axis[0]]) >= other.r + subject.r * along / distance:
                continue
            for j in np.flatnonzero(allowed[i]):
                ids = members[j]
                if established[ids].mean() >= .6:
                    result[i, j] = False
            break
    return result
