"""Offline screening of DC branch loads, resistive heating and torque requests."""
import math

import numpy as np

import supply
import wiring


def copper_rise(i2t, gauge, initial_c=80.):
    """Adiabatic uniform AWG conductor, temperature-dependent resistance."""
    area_mm2 = {14: 2.08, 16: 1.31}[gauge]
    capacity_per_m = 8960. * 385. * area_mm2 * 1.e-6
    alpha = .00393
    exponent = alpha * wiring.MOHM[gauge] * 1.e-3 * i2t / capacity_per_m
    return (1. / alpha + initial_c - 20.) * math.expm1(exponent)


def pulse(current, dt):
    """Report each channel's worst contiguous run above the connector rating."""
    i2 = current ** 2
    bounds = np.flatnonzero(np.diff(np.r_[False, current > wiring.MOTOR_PEAK_A, False]))
    runs = bounds.reshape(-1, 2)
    width = max((b - a for a, b in runs), default=0)
    worst = max((float(i2[a:b].sum()) * dt for a, b in runs), default=0.)
    return dict(rms_A=float(np.sqrt(i2.mean())), total_A2s=float(i2.sum()) * dt,
                excursions=len(runs), longest_ms=float(width) * dt * 1000.,
                largest_excursion_A2s=worst, rise_14_K=copper_rise(worst, 14),
                rise_16_K=copper_rise(worst, 16))


def ratio(cu, mech, budget):
    """Largest scale up to unity with cu*s² + mech*s <= budget."""
    if np.any(np.asarray(budget) <= 0):
        raise ValueError("insufficient headroom even at idle")
    denom = mech + np.sqrt(mech ** 2 + 4 * cu * budget)
    return 2 * budget / np.maximum(2 * budget, denom)


def envelope(torque, max_abs_speed, motor, packs=2, *, extra_driver_w=0., extra_bus_w=0.):
    """Common scale for four-axis requests. A simulation experiment only.

    max_abs_speed must cover each full command interval including latency.
    Callers must bound unmodelled losses separately. Do not send to hardware.
    """
    t, w = np.asarray(torque, dtype=float), np.asarray(max_abs_speed, dtype=float)
    if (t.shape != w.shape or t.ndim < 1 or t.shape[-1] != 4 or np.any(w < 0.)
            or not np.isfinite(t).all() or not np.isfinite(w).all()
            or not all(math.isfinite(x) and x >= 0. for x in (extra_driver_w, extra_bus_w))):
        raise ValueError("expected finite commands and nonnegative speed and loss bounds")
    v = supply.BUS_MIN_V * supply.BUS_FACTOR
    amps = min(a * paths / factor for _, a, factor, paths in supply.ratings(packs))
    bus = min(v * amps, supply.discharge(0., packs).ceiling_w)
    available = bus - supply.auxiliary()[0] - 4 * extra_driver_w - extra_bus_w
    local = v * wiring.MOTOR_PEAK_A - supply.DRIVER_IDLE_W - extra_driver_w
    cu = supply.copper(t, motor)
    # Both signs consume branch budget here. No regenerative offset.
    mech = np.abs(t) * w
    one = ratio(cu, mech, local).min(axis=-1)
    all_axes = ratio(cu.sum(axis=-1), mech.sum(axis=-1), available)
    limit = 80. if packs == 1 else motor["T_peak"]
    return np.minimum(np.minimum(one, all_axes), limit / np.maximum(limit, np.abs(t).max(axis=-1)))


def diagnostics(branch, pack_current, u, w, v, motor, packs, dt):
    scale = envelope(u, np.maximum(np.abs(w), np.abs(v)), motor, packs)
    phase = np.abs(u) / motor["kt"]
    overload = (branch > wiring.MOTOR_PEAK_A).any(axis=1)
    return dict(branch_pulses=[pulse(i, dt) for i in branch.T],
                pack_peak_A=float(pack_current.max()),
                pack_A2s_during_excursions=float((pack_current[overload]**2).sum() * dt),
                phase_crest_A=(2.**.5 * phase.max(axis=0)).tolist(),
                phase_rms_A=np.sqrt(np.mean(phase**2, axis=0)).tolist(),
                envelope_changed_steps=int((scale < 1. - 1.e-10).sum()), min_common_scale=float(scale.min()))
