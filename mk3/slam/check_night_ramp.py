"""Audit the recorded 240 s night pair with NumPy. No simulation or map matching.

Usage from mk3: python slam/check_night_ramp.py /path/to/extracted/GYRA-Ronde-35686
The rectangle and slope are DOCK_RAMP and DOCK from demo/world/quarter.py.
Longitudinal speed is the simulated velocity projected onto the horizontal
heading. The previous command is the one active over the preceding interval.
"""
import argparse
import json
from pathlib import Path

import numpy as np


def runs(mask):
    selected = np.flatnonzero(mask)
    return [s for s in np.split(selected, np.flatnonzero(np.diff(selected) > 1) + 1) if len(s)]


def descent(rows):
    t, x, y, v, cmd = rows[:, [0, 3, 4, 5, 7]].T
    angle = np.deg2rad(8.)
    y0 = -38.
    y1 = y0 + (1.05 - .05) / np.tan(angle)
    inside = (x >= 58.) & (x <= 60.6) & (y >= y0) & (y <= y1)
    # Select a complete pass toward increasing y from the top of the ramp.
    passes = [s for s in runs(inside) if s[0] > 0 and s[-1] + 1 < len(t)
              and y[s[0] - 1] < y0 and y[s[-1] + 1] > y1]
    result = []
    for s in passes:
        peak = int(s[np.argmax(v[s])])
        first = int(s[0])
        last = int(s[-1])
        dt = t[peak] - t[first]
        if dt <= 0.:
            raise ValueError('need two speed samples for the rise')
        # A check using positions alone, independent of the velocity field.
        chord = np.hypot(np.diff(x[s]), np.diff(y[s])) / np.diff(t[s])
        over = runs(v[s] > .50)
        burst = s[next(r for r in over if peak in s[r])] if over else []
        result.append(dict(
            start_s=t[first], end_s=t[last], samples=len(s), peak_s=t[peak],
            peak_xy_m=[x[peak], y[peak]], peak_m_s=v[peak], command_m_s=cmd[peak],
            max_abs_command_m_s=np.max(abs(cmd[s])),
            peak_chord_speed_m_s=max(chord), first_speed_m_s=v[first],
            mean_increase_m_s2=(v[peak] - v[first]) / dt,
            travel_y_to_peak_m=y[peak] - y[first],
            n_above_half_m_s=sum(map(len, over)), n_bursts=len(over),
            peak_burst_samples=len(burst), versions_on_rise=np.unique(rows[first:peak+1, 9]).tolist()))
    return dict(runs=result, gravity_horizontal_m_s2=9.81 * np.sin(angle) * np.cos(angle))


def evaluate(folder):
    with np.load(folder / 'log.npz', allow_pickle=False) as data:
        info = json.loads(str(data['out']))
        r = data['rows']
    if (info['mission'], info['seed'], info['physics'], info['pose'], info['seconds']) != (
            'night_watch', 2, 'full', 'filter', 240.):
        raise ValueError('wrong recording')
    if r.shape != (2400, 15) or not np.isfinite(r[:, 3:]).all():
        raise ValueError('missing or invalid motion')
    np.testing.assert_allclose(r[:, 0], np.arange(len(r)) / 10., atol=1e-8, rtol=0.)
    e = 1000 * np.linalg.norm(r[:, 1:3] - r[:, 3:5], axis=1)
    if not np.isnan(e[:27]).all() or not np.isfinite(e[27:]).all():
        raise ValueError('unexpected navigation gaps')
    return dict(valid=len(r)-27, median_mm=np.median(e[27:]), p95_mm=np.percentile(e[27:], 95),
                peak_mm=np.max(e[27:]), final_mm=e[-1], extension_median_mm=np.median(e[r[:, 0] >= 125.]),
                descent=descent(r))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder', type=Path)
    base = ap.parse_args().folder
    print(json.dumps({s: evaluate(base/s) for s in ('temoin', 'faces')}, indent=2, allow_nan=False))
