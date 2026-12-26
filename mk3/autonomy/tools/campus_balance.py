"""Audit an isolated scripted strike on the accepted MuJoCo substeps.

All times are mission seconds except recording touch/onsets/fine, which
are relative to the recorder start. The primary evidence is the original
unsmoothed pose stream, the replay's full velocities and each constraint
force on the ball, including forces inside the non-penetrating margin.
"""
import hashlib
import json

import numpy as np
from scipy.spatial.transform import Rotation


# Sorted names with Sim.kind in {1, 2}, from the frozen seed-zero daily
# scene. This includes the eleven actor bodies and all movable objects.
OBSTACLES = "9616011aeb8a5d3215cb919bf2374629e29d3c8c2e06150c5c9773316e79d7e5"
OBSERVER = "7b91e1be48d728efe2456157cd8aa5efaa6c10cc99162130bb8ee475b5ead91a"
EPS = np.finfo(float).eps


def digest(obj):
    return hashlib.sha256(json.dumps(obj, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def ledger(trace, rec, score):
    from contact_log import physical_contacts
    if (digest(trace["obstacles"]) != OBSTACLES or trace["samples"] != rec["forces"]["samples"]
            or trace["start_s"] != 0. or trace["observer_sha256"] != OBSERVER):
        raise ValueError("observer, scene, start or accepted sample count differs")
    rows = physical_contacts(rec["onsets"], set(trace["obstacles"]))
    if (rows != trace["contacts"] or score.get("refined_touches", rows) != rows
            or score["score"].get("refined_touches", len(rows)) != len(rows)):
        raise ValueError("replay and raw contact ledgers differ")
    return rows


def _bound(mass, radius, h, prev, now):
    """Bound discrete COM velocity error caused by the offset body frame.

    Waking.step recentres a spinning ball before integration if any angular
    component exceeds 1 rad/s. Otherwise R1=R0 exp(h [w1]x). In the COM
    velocity difference the Δw × offset term cancels the origin acceleration.
    The quadratic difference w1×(w1×r) − w0×(w0×r) is bounded by the first
    term below. Orthogonality of exp(t [w1]x) bounds the Taylor remainder
    after the linear term by (h |w1|)^2 / 2. Multiply by mass for N s.
    """
    if np.max(np.abs(prev)) > 1.:
        return 0.
    w, W = np.linalg.norm(prev), np.linalg.norm(now)
    return mass * radius * h * ((w+W)*np.linalg.norm(now-prev) + .5*h*W**3)


def poses(trace, stop, rec=None):
    """Reconstruct exactly the 500 Hz pose column and compare it to the recording."""
    event = trace["event_s"]
    rows = {round(s["t"], 6): s for s in trace["steps"]}
    expected = [[round(event+i*.002, 6), *[round(float(x), 5) for x in rows[round(event+i*.002, 6)]["q"]]]
                for i in range(1, int(np.floor((stop-event)*500+1.e-6))+1)]
    if not expected:
        raise ValueError("empty fine trajectory")
    if rec is not None:
        data = [[round(row[0]+trace["start_s"], 6), *row[1:8]] for row in rec["fine"]["ball0"]]
        if [row for row in data if event < row[0] <= expected[-1][0]] != expected:
            raise ValueError("fine trajectory differs from accepted replay poses")
    return dict(samples=len(expected), sha256=digest(expected), interval_s=[expected[0][0], expected[-1][0]])


def balance(trace, trace_sha256, strike, rec=None):
    """Recompute the vector proof. Supply rec on the original and replay hosts."""
    rows = trace["steps"]
    mass, offset = trace["mass_kg"], np.asarray(trace["offset_m"])
    gravity = np.asarray(trace["gravity"])
    event = trace["event_s"]
    if (mass != .43 or trace["offset_m"] != [0., 0., .11002] or trace["gravity"] != [0., 0., -9.81]
            or trace["geometry_m"] != trace["offset_m"] or any(trace["damping"]+trace["armature"])
            or event != strike["events"][0]["t"]):
        raise ValueError("different ball dynamics or release")
    hit, = trace["contacts"]
    record, = hit["records"]
    part = record["part"]
    pair = part+" / ball0_0"
    onset, = strike["onsets"][pair]
    t0, t1, depth = strike["touch"][pair]
    first, last = (round(trace["start_s"]+x, 6) for x in (t0, t1))
    if (hit["thing"] != "ball0_0" or [hit["first_s"], hit["last_s"]] != [first, last]
            or onset[:2] != [t0, t1] or record["first_s"] != first or record["last_s"] != last
            or onset[2:] != [record["peak_N"], record["first40ms_Ns"]]
            or not event+.6 <= first <= last <= event+1. or last-first >= .04):
        raise ValueError("different contact or incomplete impulse coverage")
    # Positive margins can apply forces before penetration. Include every
    # constraint in the uninterrupted episode, with one clear 100 Hz period
    # after it. Exclude any preceding bounce or intervening third body.
    h = np.array([s["h"] for s in rows])
    t = np.array([s["t"] for s in rows])
    if (len(rows) < 2 or not (np.isfinite(h).all() and np.isfinite(t).all())
            or min(h) <= 0. or max(h) > .002 or t[-1] < event+1.099999
            or abs(t[0]-event-h[0]) > 1.e-7 or np.max(abs(np.diff(t)-h[1:])) > 1.1e-10):
        raise ValueError("incomplete accepted substeps")
    # Sim clock drift against mission time is below 0.1 microsecond.
    window = np.flatnonzero(t <= last+.0100001)
    active = [i for i in window if rows[i]["contacts"]]
    if (not active or active[0] == 0 or active[-1] >= window[-1]
            or active != list(range(active[0], active[-1]+1))):
        raise ValueError("incomplete or multiple impacts")
    a, b = active[0], active[-1]
    if (t[a] < event+.6 or t[b] > event+1. or any(any(rows[i]["passive"]+rows[i]["applied"])
                                                 for i in window)):
        raise ValueError("external force or incorrect direct-flight interval")
    fine = poses(trace, last+.01, rec)
    R = Rotation.from_quat(np.array([s["q"] for s in rows])[:, [4, 5, 6, 3]])
    v = np.asarray([s["v"] for s in rows])
    u = v[:, :3] + R.apply(np.cross(v[:, 3:], offset))
    Jn, Jt = np.zeros(3), np.zeros(3)
    total = geometric = rounding = 0.
    inside = []
    for i in active:
        c, = rows[i]["contacts"]
        n, f = np.asarray(c["normal"]), c["normal_N"]
        tangent, force = np.asarray(c["tangential_N"]), np.asarray(c["force_N"])
        tol = 64*EPS*(1.+np.linalg.norm(force))
        if (c["other"] != part or f < 0. or abs(np.linalg.norm(n)-1.) > 64*EPS
                or abs(n @ tangent) > tol or np.linalg.norm(force - n*f - tangent) > tol):
            raise ValueError("other body or inconsistent normal and friction components")
        if c["depth_m"] > 0.:
            inside.append((round(t[i], 6), c["depth_m"], f, f*h[i]))
        Jn += h[i]*f*n
        Jt += h[i]*tangent
        total += h[i]*f
        # A conservative floating point allowance per row, scaled by the
        # terms before subtraction. Independent of the observed residual.
        numeric = 256*EPS*(1.+mass*(np.linalg.norm(u[i])+np.linalg.norm(u[i-1])
                                      +h[i]*np.linalg.norm(gravity))+h[i]*np.linalg.norm(force))
        local = _bound(mass, np.linalg.norm(offset), h[i], v[i-1, 3:], v[i, 3:])
        if np.linalg.norm(mass*(u[i]-u[i-1]-gravity*h[i])-h[i]*force) > local+numeric:
            raise ValueError("substep linear impulse outside the discrete bound")
        geometric += local
        rounding += numeric
    # The recorder integrates the difference of absolute simulation times,
    # whereas the observer uses the integrator's h. Bound clock rounding.
    clock = 2*np.spacing(max(1., last))*len(inside)*onset[2]
    if (not inside or [inside[0][0], inside[-1][0]] != [first, last]
            or max(d for _, d, _, _ in inside) != depth or max(f for _, _, f, _ in inside) != onset[2]
            or onset[2] <= 0 or onset[3] <= 0 or abs(sum(x[3] for x in inside)-onset[3]) > clock):
        raise ValueError("penetrating interval, maximum depth, peak or onset integral differs")
    p = mass*(u[b]-u[a-1])
    weight = mass*gravity*np.sum(h[a:b+1])
    residual = p-weight-Jn-Jt
    error, bound = np.linalg.norm(residual), geometric+rounding
    if not error <= bound:
        raise ValueError("total vector impulse outside the discrete bound")
    return dict(trace_sha256=trace_sha256, pair=pair, contact_s=[first, last], fine=fine,
                impulse_window_s=[t[a-1], t[b]], accepted_steps=len(active),
                incoming_m_s=u[a-1].tolist(), outgoing_m_s=u[b].tolist(),
                delta_p_Ns=p.tolist(), gravity_Ns=weight.tolist(), normal_Ns=Jn.tolist(),
                tangential_Ns=Jt.tolist(), impulse_Ns=(Jn+Jt).tolist(), residual_Ns=residual.tolist(),
                residual_norm_Ns=error, bound_Ns=bound, geometric_bound_Ns=geometric,
                roundoff_Ns=rounding, recorded_Ns=onset[3], normal_total_Ns=total,
                peak_N=onset[2], verified=True)
