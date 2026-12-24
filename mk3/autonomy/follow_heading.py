"""Approach angle for an observed, receding guide in the synthetic mission bench."""

import math

import numpy as np


def moving_heading(delta, vel, yaw, reverse_cap, previous=None):
    """Keep up by turning when reverse travel cannot match radial speed.

    With e pointing at the guide, range grows at e dot (v_guide - v_robot).
    If e dot v_guide exceeds the reverse limit, no reverse heading can keep
    up. A position objective alone can still select reverse at every update.
    """
    r = np.linalg.norm(delta)
    if r < 1.e-6 or not np.isfinite(r) or not np.isfinite(vel).all() or not math.isfinite(yaw):
        return None
    e = delta / r
    heading = np.array([math.cos(yaw), math.sin(yaw)])
    if previous is not None:
        # Keep a stable heading through the turn until the guide enters the
        # forward 35 degree cone, or is no longer moving away.
        if e @ vel <= 0. or e @ heading > math.cos(math.radians(35)):
            return None
        return previous
    if e @ heading >= 0. or e @ vel <= reverse_cap:
        return None
    # The one-second bearing affects orientation only. Leave the waypoint
    # position and observation clock to the measured tracking policy.
    look = delta + vel
    return math.atan2(look[1], look[0])


def set_heading(nav, q, yielding, t, reverse_cap):
    """Request an orientation on the tracking goal for the next planning cycle."""
    goal = nav.goal
    if not goal or goal["frame"] != "odom":
        return
    h = None
    if (q is not None and not yielding and q["t"] == t and nav.sure is True
            and nav.start is None and not nav.deaf and len(q.get("was", ())) >= 5):
        h = moving_heading(q["x"] - nav.pos[:2], q["v"], nav.yaw, reverse_cap, goal["h"])
    if goal["h"] != h:
        goal["h"] = h
        nav.arrived = False
