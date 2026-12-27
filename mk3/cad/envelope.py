"""Mk3 electrical admission study. No driver, command output or device access.

Order is wheelL, wheelR, armF, armR. SI at the actuator output. PYTHONPATH
must contain mk3 and mk3/cad. See ENVELOPE.md for assumptions and limits.
"""

import math
from dataclasses import dataclass, fields

import numpy as np
import spec
import supply
import wiring

AXES = ("wheelL", "wheelR", "armF", "armR")
FLOOR = supply.BUS_MIN_V * supply.BUS_FACTOR
AUX = supply.auxiliary()[0] - 4 * supply.DRIVER_IDLE_W
M = spec.RS04


def _wire(name):
    (row,) = [row for row in wiring.W if row[1].startswith(name)]
    return row


FEEDS = tuple(_wire(s) for s in ("drive L ", "drive R ", "arm F ", "arm R "))
RETURN = _wire("minus L front")
PACK = _wire("connector pack L")
CONVERTER = _wire("DC-DC 12 V")


@dataclass(frozen=True)
class Box:
    """One-sided bounds. Zero increments recover the published inputs."""

    voc_drop_v: float = 0.0
    pack_r_frac: float = 0.0
    unequal_share: float = 0.0  # fraction above 0.5, two packs only
    shared_ohm: float = 0.0
    leads: bool = False  # 80 C
    branch_contact_ohm: float = 0.0
    driver_w: float = 0.0
    bus_w: float = 0.0
    kt_loss_frac: float = 0.0
    r_frac: float = 0.0
    l_frac: float = 0.0
    ke_frac: float = 0.0
    torque_frac: float = 0.0
    torque_nm: float = 0.0
    speed_rad_s: float = 0.0

    def __post_init__(self):
        if type(self.leads) is not bool:
            raise ValueError("leads must be a bool")
        for field in fields(self):
            if field.name == "leads":
                continue
            x = getattr(self, field.name)
            if type(x) not in (int, float) or not math.isfinite(x) or x < 0:
                raise ValueError("invalid uncertainty on " + field.name)
        if (
            self.kt_loss_frac >= 1
            or self.unequal_share > 0.5
            or self.voc_drop_v >= supply.EMPTY_V
        ):
            raise ValueError("invalid kt, current share or voltage")


NOMINAL = Box()
HOT = Box(leads=True)
# Additional hypothesis only: winding resistance specified at 20 C, copper at 80 C.
COIL = Box(leads=True, r_frac=0.00393 * 60.0)
# Illustrative stress test only. These are NOT measured tolerance intervals.
STRESS = Box(
    voc_drop_v=0.4,
    pack_r_frac=0.10,
    unequal_share=0.05,
    shared_ohm=0.025,
    leads=True,
    branch_contact_ohm=0.002,
    driver_w=5.0,
    bus_w=10.0,
    kt_loss_frac=0.03,
    r_frac=0.10,
    l_frac=0.05,
    ke_frac=0.03,
    torque_frac=0.01,
    torque_nm=0.1,
    speed_rad_s=0.1,
)


def _array(x):
    a = np.asarray(x)
    if a.dtype.kind not in "iuf" or a.ndim == 0 or a.shape[-1] != 4 or not a.size:
        raise ValueError("expected rows of four real numbers")
    a = a.astype(float, copy=False)
    if not np.all(np.isfinite(a)):
        raise ValueError("nonfinite data")
    return a


def _pair(torque, max_abs_speed):
    t, w = _array(torque), _array(max_abs_speed)
    if w.shape != t.shape or np.any(w < 0):
        raise ValueError("expected matching, nonnegative absolute speed bounds")
    return t, w


def horizon(speed, error, accel, *, latency_s, hold_s):
    """Absolute speed bound. Requires externally justified error and |accel| bounds."""
    s, e, a = map(_array, (speed, error, accel))
    if (
        s.shape != e.shape
        or s.shape != a.shape
        or np.any(e < 0)
        or np.any(a < 0)
        or not math.isfinite(latency_s)
        or latency_s < 0
        or not math.isfinite(hold_s)
        or hold_s <= 0
    ):
        raise ValueError("invalid horizon")
    return _array(abs(s) + e + a * (latency_s + hold_s))


@dataclass(frozen=True)
class Limits:
    packs: int
    box: Box
    sustained: bool
    voc: float
    source_r: float
    feed_r: np.ndarray
    share: float
    total_a: float
    feed_a: np.ndarray
    phase_a: float
    torque_nm: float
    aux_w: float


def limits(packs=2, box=NOMINAL, sustained=False):
    if (
        type(packs) is not int
        or packs not in (1, 2)
        or not isinstance(box, Box)
        or type(sustained) is not bool
    ):
        raise ValueError("expected one or two packs, a Box and a bool")
    share = 1.0 if packs == 1 else 0.5 + box.unequal_share
    u = supply.EMPTY_V - box.voc_drop_v
    r = supply.PACK_OHM * (1 + box.pack_r_frac) / packs + box.shared_ohm
    aux = AUX + box.bus_w
    feed_r = (
        np.array(
            [
                2 * f[4] * wiring.MOHM[f[2]] * 1.0e-3 * (1 + 0.00393 * 60)
                if box.leads
                else 0.0
                for f in FEEDS
            ]
        )
        + box.branch_contact_ohm
    )
    col = 7 if sustained else 8
    feed_a = np.array([min(wiring.MOTOR_PEAK_A, f[col]) for f in FEEDS], dtype=float)
    # First three ratings in supply apply per pack or to each 3P group.
    # The two local feed groups and either pack must fit the front harness.
    if max(feed_a[0] + feed_a[3], feed_a[1] + feed_a[2], CONVERTER[col]) > RETURN[col]:
        raise ValueError("review front harness and return allocations")
    ratings = supply.ratings(packs)
    if tuple(x[0] for x in ratings[:3]) != ("BMS", "cells 50S", "SBS50 per pack"):
        raise ValueError("supply.ratings changed, check topology")
    amps = [
        a * n / k / (packs * share if i < 3 else 1.0)
        for i, (_, a, k, n) in enumerate(ratings)
    ]
    # Allow for either side supplying the common negative return.
    amps.extend((PACK[col] / share, RETURN[col] / share))
    if sustained:
        amps.append(supply.WAGO_A / supply.AVERAGE_FACTOR)
    phase = M["I_rated" if sustained else "I_peak"]
    torque = min(
        80.0 if packs == 1 else M["T_peak"], M["T_rated" if sustained else "T_peak"]
    )
    # The monotone high-root certificate requires this derivative bound.
    gap = FLOOR - feed_r * feed_a
    if np.any(gap <= 0.0) or r * (aux / FLOOR**2 + (feed_a / gap).sum()) >= 1:
        raise ValueError("box outside high-root monotonicity proof")
    feed_a.flags.writeable = feed_r.flags.writeable = False
    return Limits(
        packs,
        box,
        sustained,
        u,
        r,
        feed_r,
        share,
        min(amps),
        feed_a,
        phase,
        torque,
        aux,
    )


@dataclass(frozen=True)
class Load:
    torque: np.ndarray
    speed: np.ndarray
    phase: np.ndarray
    motor_v: np.ndarray
    feed_w: np.ndarray


def _load(t, w, b):
    x = abs(t) * (1 + b.torque_frac) + b.torque_nm
    w = w + b.speed_rad_s
    ip = math.sqrt(2.0) * x / (M["kt"] * (1 - b.kt_loss_frac))
    r_line = M["R_line"] * (1 + b.r_frac)
    wm = w * M["ratio"]
    emf = (
        M["ke_line_rms_krpm"]
        * (1 + b.ke_frac)
        * math.sqrt(2 / 3)
        * wm
        * 30
        / (math.pi * 1000)
    )
    react = wm * M["pole_pairs"] * M["L_line"] * (1 + b.l_frac) / 2.0
    v = math.sqrt(3.0) * np.hypot(emf + 0.5 * r_line * ip, react * ip)
    p = 0.75 * r_line * ip**2 + x * w + supply.DRIVER_IDLE_W + b.driver_w
    if not (np.isfinite(v).all() and np.isfinite(p).all()):
        raise ValueError("unrepresentable input")
    return Load(x, w, ip, v, p)


def _currents(v, p, l):
    # Stable quadratic form for each branch. v is the common bus.
    d = v[..., None]
    return 2 * p / (d + np.sqrt(d**2 - 4 * l.feed_r * p))


@dataclass(frozen=True)
class Check:
    load: Load
    terminal_floor: np.ndarray
    bus_required: np.ndarray
    voc_gap: np.ndarray
    flags: dict
    root_ok: np.ndarray
    admitted: np.ndarray


def assess(torque, max_abs_speed, lim):
    """Exact high-root test, then intersection with fixed-floor current budgets.

    All returned data describe the full input, including failures. bus_required
    and terminal_floor are thresholds, never observed operating voltages.
    """
    t, w = _pair(torque, max_abs_speed)
    l = lim
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        q = _load(t, w, l.box)
        p = q.feed_w
        c = np.maximum(np.maximum(FLOOR, p / l.feed_a), q.motor_v)
        aux_a = CONVERTER[7 if l.sustained else 8]
        threshold = np.maximum(
            (c + l.feed_r * p / c).max(axis=-1),
            max(l.voc - l.source_r * l.total_a, l.aux_w / aux_a),
        )
        total = _currents(threshold, p, l).sum(axis=-1) + l.aux_w / threshold
        gap = l.voc - (threshold + l.source_r * total)
        flags = {
            "torque": (q.torque > l.torque_nm).any(axis=-1),
            "phase": (q.phase > l.phase_a).any(axis=-1),
            "network": gap < 0.0,
        }
        root_ok = ~np.logical_or.reduce(list(flags.values()))
        # Keep the original BRANCH fixed-floor guard, strengthened by the box.
        flags.update(
            fixed_branch=(p > FLOOR * l.feed_a).any(axis=-1),
            fixed_total=(p.sum(axis=-1) + l.aux_w) > FLOOR * l.total_a,
            fixed_aux=np.full_like(root_ok, l.aux_w > FLOOR * aux_a),
        )
        return Check(
            q,
            c,
            threshold,
            gap,
            flags,
            root_ok,
            ~np.logical_or.reduce(list(flags.values())),
        )


def point(q, lim):
    """Separate high-root diagnostic for full demands including rejected ones.

    Start at open circuit and iterate downward. Fail explicitly rather than
    extrapolate where this diagnostic does not converge.
    """
    p = q.feed_w
    v = np.full(p.shape[:-1], lim.voc)
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        for _ in range(120):
            ia = _currents(v, p, lim)
            current = ia.sum(axis=-1) + lim.aux_w / v
            nxt = lim.voc - lim.source_r * current
            if (nxt <= 0).any():
                break
            if np.all(abs(nxt - v) <= 1.0e-12):
                return v, v[..., None] - lim.feed_r * ia, ia, current
            v = nxt
    raise ValueError("no converged high root for full demand")


def margin(torque, max_abs_speed, lim, *, axis=None):
    """Feasible scale toward zero on a fixed ray, or only axis j. NaN if empty.

    Returns a diagnostic, never modified motor commands. Fixed uncertainties
    and speed bounds persist even at scale zero.
    """
    t, w = _pair(torque, max_abs_speed)
    if axis is not None and (type(axis) is not int or axis not in range(4)):
        raise ValueError("unknown axis")
    answer = np.ones(t.shape[:-1])
    bad = ~assess(t, w, lim).admitted
    if not np.any(bad):
        return answer
    t, w = t[bad], w[bad]
    free = np.zeros_like(t)
    if axis is not None:
        free[:] = t
        free[:, axis] = 0.0
    delta = t - free
    possible = assess(free, w, lim).admitted
    lo = np.zeros(len(t))
    hi = np.ones_like(lo)
    for _ in range(45):
        mid = (lo + hi) * 0.5
        ok = assess(free + mid[:, None] * delta, w, lim).admitted
        lo, hi = np.where(ok, mid, lo), np.where(ok, hi, mid)
    answer[bad] = np.where(possible, lo, np.nan)
    return answer


def advice(torque, max_abs_speed, *, packs, box):
    """Offline simulation planning for one candidate. No duration inferred."""
    t, w = _pair(torque, max_abs_speed)
    if t.ndim != 1:
        raise ValueError("one candidate required")
    out = {}
    for sustained, label in ((False, "peak"), (True, "sustained")):
        l = limits(packs, box, sustained)
        c = assess(t, w, l)
        scale = float(margin(t, w, l))
        # Conditional maxima. Each row keeps the other three commands fixed.
        probes = np.tile(t, (4, 1))
        np.fill_diagonal(probes, l.torque_nm)
        maxima = [
            float(margin(q, w, l, axis=j)) * l.torque_nm for j, q in enumerate(probes)
        ]
        out[label] = {
            "admitted": bool(c.admitted),
            "root_ok": bool(c.root_ok),
            "reasons": [k for k, v in c.flags.items() if v],
            "common_scale": scale if math.isfinite(scale) else None,
            "conditional_Nm": [x if math.isfinite(x) else None for x in maxima],
            "network_gap_V": float(c.voc_gap),
        }
    out["simulator"] = (
        "REFUSE"
        if not out["peak"]["admitted"]
        else "SUSTAINED_BOX"
        if out["sustained"]["admitted"]
        else "PEAK_ONLY_DURATION_UNKNOWN"
    )
    return out


def speed_reserve(torque, max_abs_speed, lim):
    """Additional uniform rad/s allowed on every axis and row at fixed torques.

    None means at least one original row is refused. This budget does not show
    that the speed prediction error or any hidden excursion stays within it.
    """
    t, w = _pair(torque, max_abs_speed)
    if not assess(t, w, lim).admitted.all():
        return None
    # Back-EMF alone exhausts open-circuit voltage at this extra speed.
    lo = 0.0
    hi = (
        lim.voc
        * math.pi
        * 1000
        / (math.sqrt(2.0) * M["ke_line_rms_krpm"] * M["ratio"] * 30)
    )
    for _ in range(31):
        mid = 0.5 * (lo + hi)
        if assess(t, w + mid, lim).admitted.all():
            lo = mid
        else:
            hi = mid
    return lo
