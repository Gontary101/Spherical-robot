"""
The two arms pass each other above the robot. Folded in, each tip lies where the other arm has to go through, and the wheels of each tip run in lanes between
the other tip's wheels: 6.7 mm of air beside them is all the CAD leaves. In the narrow place (both arms between 0.44 and 0.88 rad) they would touch: tips
nearer than 84 mm, axle to axle. So one arm waits until the other one is through, by where the arms are, not by where they should be: that also holds when
one of them is late or stands still.

    air(qF, qR)      m of air between the arms with their tips, by the CAD's own shapes (bench/tools/clearance.py), the least over the angles of the tips' wheels
    order(...)       references for both arms that never lead into the narrow place, nor against the mast
"""
import os

import numpy as np

OUT, IN = 1.05, 0.30                       # rad: the arm that goes first is through; the other one is still out of the way
WAIT_OUT, WAIT_IN = 1.15, 0.22             # where they wait (an arm runs on by up to 0.05 rad)
MAST = 0.003                               # m: from 20 mm on the mast's head is in the way between 0.36 and 0.9 rad
_T = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm_air.npz"))
Q, AIR = _T["q"], _T["air"].astype(float)


def air(qF, qR):
    """Air between the arms (m) at these arm angles (rad, 0 folded in); 0: they touch. Angles or arrays; linear between the places of the table, 0 where one of them touches."""
    a, b = np.clip(qF, 0.0, Q[-1]), np.clip(qR, 0.0, Q[-1])
    i, j = np.clip(np.searchsorted(Q, a, "right") - 1, 0, len(Q) - 2), np.clip(np.searchsorted(Q, b, "right") - 1, 0, len(Q) - 2)
    u, v = (a - Q[i]) / (Q[i + 1] - Q[i]), (b - Q[j]) / (Q[j + 1] - Q[j])
    c = np.stack([AIR[i, j], AIR[i + 1, j], AIR[i, j + 1], AIR[i + 1, j + 1]])
    return np.where(c.min(0) <= 0, 0.0, (1 - v) * ((1 - u) * c[0] + u * c[1]) + v * ((1 - u) * c[2] + u * c[3]))


def order(f, b, qF, qR, mast=0.0):
    """References f, b (rad) for the front and the rear arm that stand at qF, qR now, held back where one has to wait. The front arm is the outer one: it
    goes out first and comes in last (it has 6.7 mm beside the folded rear arm, the rear one only 4 mm beside the folded front arm). Only where the
    rear arm already is the outer one (thrown about in a fall) it is the other way round. mast: m it is up; its head stands in the way of both."""
    if mast > MAST:
        f, b = (max(x, WAIT_OUT) if q > WAIT_IN + 0.1 else min(x, WAIT_IN) for x, q in ((f, qF), (b, qR)))
    if qF < OUT and qR > max(IN, qF + 0.02):
        b, f = order(b, f, qR, qF)
        return f, b
    if qR > IN:
        f = max(f, WAIT_OUT)
    if qF < OUT:
        b = min(b, WAIT_IN)
    return f, b
