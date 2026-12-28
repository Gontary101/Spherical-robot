"""Two-pack simulation study. No implicit charge permission or pulse credits.

Units at the gearbox output: N m and rad/s. Axis order is envelope.AXES.
Use Gate.step for consecutive 2 ms samples. admit is a memoryless peak or
sustained test, allocate is the lower-level magnitude calculation. Neither
tests a BMS. See DISPATCH.md for the required speed and hardware assumptions.
"""

import math
from dataclasses import replace
from numbers import Real

import envelope as E


class Infeasible(ValueError):
    """The study cannot cover this input. Zero torque need not be feasible."""


BOX = replace(E.STRESS, r_frac=(1.0 + E.STRESS.r_frac) * (1.0 + E.COIL.r_frac) - 1.0)
PEAK = E.limits(2, BOX, False)
STEADY = E.limits(2, BOX, True)
# Hardware assumptions for a bidirectional, non-circulating pair of packs.
CHARGE_A = 10.0
CHARGE_V = 53.3
REVERSE_R = E.supply.PACK_OHM * (1 + BOX.pack_r_frac) + BOX.shared_ohm
MAX_VOC = CHARGE_V - REVERSE_R * CHARGE_A / PEAK.share
RETURN_W = PEAK.voc * CHARGE_A / PEAK.share
MAX_SPEED = 17.5
# Calibrated absolute and directional speed increments, checked after each run.
_RESERVES = {
    "stairs": ((1.5, 1.5, 2.5, 4.5), (2.5, 2.5, 2.5, 4.5)),
    "rise": ((3.0, 3.0, 2.0, 2.0), (3.0, 3.0, 3.0, 3.0)),
}

M = E.M
F = E.FLOOR
RL = M["R_line"] * (1 + BOX.r_frac)
KT = M["kt"] * (1 - BOX.kt_loss_frac)
KI = math.sqrt(2) / KT
COPPER = 0.75 * RL * KI**2
IDLE = E.supply.DRIVER_IDLE_W + BOX.driver_w
GAIN = 1 + BOX.torque_frac
BIAS = BOX.torque_nm
EPS = 1e-9  # numerical slack only
ZERO = (0.0,) * 4


def _check_topology(lim):
    """Prove the two shortcuts used by the high-root check for these inputs."""
    aux_a = E.CONVERTER[7 if lim.sustained else 8]
    if lim.aux_w > F * aux_a:
        raise Infeasible("auxiliary branch over its floor allocation")
    if lim.voc - lim.source_r * lim.total_a < F + max(lim.feed_r * lim.feed_a):
        raise Infeasible("the fixed floor no longer implies the bus test")
    if lim.voc > MAX_VOC or min(lim.feed_a) * F <= IDLE + 31 * BIAS + COPPER * BIAS**2:
        raise Infeasible("empty voltage interval or insufficient idle allocation")


for _lim in (PEAK, STEADY):
    _check_topology(_lim)


def _require_real(x, name):
    if (not isinstance(x, Real) or isinstance(x, bool) or not math.isfinite(x)):
        raise Infeasible(name)
    return float(x)


def _vector(raw, name):
    try:
        v = tuple(_require_real(x, name) for x in raw)
    except (TypeError, OverflowError) as err:
        raise Infeasible(name) from err
    if len(v) != 4:
        raise Infeasible(name)
    return v


def anticipated(encoder, scenario):
    """Conditional bound over delay + hold. Reject oversized measurements."""
    if not isinstance(scenario, str) or scenario not in _RESERVES:
        raise Infeasible("unknown test")
    y = _vector(encoder, "encoder")
    if max(map(abs, y)) > MAX_SPEED:
        raise Infeasible("encoder outside the trial speed range")
    h, _ = _RESERVES[scenario]
    return tuple(min(MAX_SPEED, abs(v) + d) for v, d in zip(y, h))


def admit(request, encoder, scenario, *, packs, sustained, voc, charge_ready):
    """Experimental command for a single sample with an explicit charge window."""
    if charge_ready is not True or not PEAK.voc <= _require_real(voc, "voltage") <= MAX_VOC:
        raise Infeasible("regeneration unavailable or outside voltage window")
    u = _vector(request, "torque")
    y = _vector(encoder, "encoder")
    speed = anticipated(y, scenario)
    _, delta = _RESERVES[scenario]
    reverse = tuple(
        max(0.0, min(w, -math.copysign(1.0, t) * k + d) + BOX.speed_rad_s)
        for t, k, w, d in zip(u, y, speed, delta)
    )
    return allocate(u, speed, packs=packs, sustained=sustained, braking=reverse)


def _volts(x, z):
    i = KI * x
    emf = (M["ke_line_rms_krpm"] * (1 + BOX.ke_frac) * math.sqrt(2 / 3)
           * z * M["ratio"] * 30 / (1000 * math.pi))
    react = z * M["ratio"] * M["pole_pairs"] * M["L_line"] * (1 + BOX.l_frac) * 0.5
    return math.sqrt(3) * math.hypot(emf + 0.5 * RL * i, react * i)


def _first_safe(project, acceptable, high):
    """Smallest safe non-negative multiplier in a monotone test."""
    low = 0.0
    if not acceptable(project(high)):
        raise Infeasible("lower torque limit could not be bracketed")
    for _ in range(60):
        mid = (low + high) / 2
        if acceptable(project(mid)):
            high = mid
        else:
            low = mid
    return project(high)


def _contract(t, acceptable, steps):
    """Largest safe radial fraction, keeping the feasible endpoint."""
    if acceptable(t):
        return t
    if not acceptable(ZERO):
        raise Infeasible("even idle is outside the envelope")
    low, high, safe = 0.0, 1.0, ZERO
    for _ in range(steps):
        mid = (low + high) / 2
        trial = tuple(mid * x for x in t)
        if acceptable(trial):
            low, safe = mid, trial
        else:
            high = mid
    return safe


def allocate(request, speed, *, packs, sustained, braking=None):
    """Intersect the branch, bus, reverse power and terminal voltage bounds.

    speed is an absolute upper bound before BOX.speed_rad_s. An optional
    braking bound includes that uncertainty. This lower-level function has
    no battery telemetry. Use admit for the voltage and charge refusal tests.
    """
    if type(packs) is not int or packs != 2 or type(sustained) is not bool:
        raise Infeasible("requires two available packs and an explicit mode")
    req = _vector(request, "torque")
    speed = _vector(speed, "speed")
    if min(speed) < 0 or max(speed) > 30 or max(map(abs, req)) > M["T_peak"]:
        raise Infeasible("outside model")
    lim = STEADY if sustained else PEAK
    w = tuple(s + BOX.speed_rad_s for s in speed)
    negative = w if braking is None else _vector(braking, "reverse bound")
    if not all(0 <= x <= z for x, z in zip(negative, w)):
        raise Infeasible("invalid reverse bound")

    def powers(t):
        return [COPPER * x * x + z * x + IDLE
                for z, h in zip(w, t) for x in (GAIN * h + BIAS,)]

    # Positive root of the branch power inequality, avoiding cancellation.
    caps = []
    for z, b in zip(w, map(float, lim.feed_a)):
        h = b * F - IDLE - EPS
        x = min(lim.torque_nm - EPS, (lim.phase_a - EPS) / KI,
                2 * h / (math.sqrt(z * z + 4 * COPPER * h) + z))
        caps.append((x - BIAS) / GAIN)

    # Exact Euclidean projection onto the box intersected with the bus budget.
    def project(lam):
        denom = 1 + 2 * lam * COPPER * GAIN**2
        return tuple(min(c, max(0.0, (abs(t) - lam * GAIN * (2 * COPPER * BIAS + z)) / denom))
                     for t, z, c in zip(req, w, caps))

    budget = F * lim.total_a - lim.aux_w - EPS

    def within_bus(q):
        return sum(powers(q)) <= budget

    t = project(0.0)
    if not within_bus(t):
        t = _first_safe(project, within_bus, 2048.0)

    # A second projection. No simultaneous consumption is credited to braking.
    slope = [x + BOX.torque_frac * z for x, z in zip(negative, w)]
    allowed = RETURN_W - EPS - BIAS * sum(w)

    def back(lam):
        return tuple(max(0.0, x - lam * y) for x, y in zip(t, slope))

    def within_charge(q):
        return sum(x * y for x, y in zip(q, slope)) <= allowed

    if not within_charge(t):
        t = _first_safe(back, within_charge, 131072.0)

    # A radial contraction only if the required terminal voltage binds.
    def high_root(q):
        v = [_volts(GAIN * x + BIAS, z) for x, z in zip(q, w)]
        if max(v) <= F:
            return True
        p = powers(q)
        r = tuple(map(float, lim.feed_r))
        bus = max(lim.voc - lim.source_r * lim.total_a,
                  *(max(F, e) + d * h / max(F, e) for d, h, e in zip(r, p, v)))
        total = lim.aux_w / bus + sum(
            2 * h / (bus + math.sqrt(bus * bus - 4 * d * h)) for d, h in zip(r, p)
        )
        return bus + lim.source_r * total <= lim.voc - EPS

    t = _contract(t, high_root, 48)
    return tuple(math.copysign(x, y) for x, y in zip(t, req))


CHANNELS = ("phase_L", "phase_R", "phase_F", "phase_B",
            "dc_L", "dc_R", "dc_F", "dc_B", "bus", "pack", "return", "left", "right")
RATED = ((STEADY.phase_a,) * 4 + tuple(map(float, STEADY.feed_a))
         + (STEADY.total_a, E.PACK[7], E.RETURN[7], E.RETURN[7], E.RETURN[7]))
DT = 0.002


def currents(t, w):
    """Upper bounds for a single command using the fixed voltage floor."""
    q = tuple(abs(x) * GAIN + BIAS for x in _vector(t, "torque"))
    w = _vector(w, "speed")
    if min(w) < 0 or max(w) > 30:
        raise Infeasible("speed bound")
    phase = tuple(x * math.sqrt(2) / KT for x in q)
    axes = tuple((0.75 * RL * i * i + x * (z + BOX.speed_rad_s) + IDLE) / F
                 for x, z, i in zip(q, w, phase))
    bus = sum(axes) + STEADY.aux_w / F
    branch = STEADY.share * bus
    return phase + axes + (bus, branch, branch, axes[0] + axes[3], axes[1] + axes[2])


def debt(d, t, w):
    """Running excess I²t over the continuous rating, in A²s."""
    if len(d) != len(CHANNELS) or not all(math.isfinite(x) and x >= 0 for x in d):
        raise Infeasible("invalid duty state")
    return tuple(max(0.0, x + DT * (i * i - c * c))
                 for x, i, c in zip(d, currents(t, w), RATED))


class Gate:
    """One instance per continuous history, kept across manoeuvres.

    Budgets are experimental inputs in A²s, never inferred from a trajectory.
    The default authorizes sustained operation only. Preserve the gate on
    refusal. Physical fault handling and state initialization are external.
    """

    def __init__(self, qualified=None):
        if qualified is None:
            qualified = dict.fromkeys(CHANNELS, 0.0)
        if not isinstance(qualified, dict) or set(qualified) != set(CHANNELS):
            raise Infeasible("expected a budget for each channel")
        self.cap = tuple(_require_real(qualified[n], "duty capacity") for n in CHANNELS)
        if min(self.cap) < 0:
            raise Infeasible("negative duty capacity")
        self.d = (0.0,) * len(self.cap)

    def step(self, req, y, scenario, *, packs, voc, charge_ready):
        y = _vector(y, "encoder")
        t = admit(req, y, scenario, packs=packs, sustained=not any(self.cap),
                  voc=voc, charge_ready=charge_ready)
        w = anticipated(y, scenario)

        def ok(u):
            return all(x <= c for x, c in zip(debt(self.d, u, w), self.cap))

        t = _contract(t, ok, 44)
        self.d = debt(self.d, t, w)
        return t
