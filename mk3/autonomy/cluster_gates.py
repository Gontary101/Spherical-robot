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


def merged_return_gate(allowed, cost, tracks, t, dt):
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
        if not (recent[pair].all() and allowed[pair, j].all()):
            continue
        if any(close[i].sum() != 1 or cost[i, j] <= tracks[i].r-.05 for i in pair):
            continue
        result[:, j] = False
    return result
