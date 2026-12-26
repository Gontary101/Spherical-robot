"""Estimate branch currents on selected 60 Hz film intervals. Never a peak test."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from audit_power import spec
import supply


def angle(base, part):
    """Signed y hinge angle from the scalar and y terms of conj(base)*part."""
    for q in (base, part):
        if not np.allclose((q*q).sum(axis=1), 1., atol=1.e-5, rtol=0.):
            raise ValueError("invalid pose quaternion")
    real = (base * part).sum(axis=1)
    y = (base[:, 0] * part[:, 2] - base[:, 2] * part[:, 0]
         - base[:, 3] * part[:, 1] + base[:, 1] * part[:, 3])
    if not np.allclose(real**2 + y**2, 1., atol=1.e-5, rtol=0.):
        raise ValueError("unexpected hinge axis")
    return np.unwrap(2. * np.arctan2(y, real))


def shot(record, start, duration):
    t = np.asarray(record["t"])
    u = np.asarray(record["tau"])
    if (record["hz"] != 60 or u.shape != (len(t), 4) or not np.isfinite(u).all()
            or not np.isfinite(t).all() or not np.all((np.diff(t) > 0) & (np.diff(t) < .02))):
        raise ValueError("invalid route record")
    # Recorder timestamps use 0.1 ms precision. Suppress floating point noise
    # at boundaries reconstructed from non-integral frame offsets.
    selected = (t >= start - 1.e-9) & (t < start + duration - 1.e-9)
    if not selected.any() or selected[0] or selected[-1]:
        raise ValueError("expected neighbouring samples at both ends")

    def rotations(key):
        return np.asarray(record["bodies"][key]).reshape(len(t), 7)[:, 3:]

    base = rotations("base")
    axes = ("wheelL", "wheelR", "armF", "armR")
    q = np.column_stack([angle(base, rotations(j)) for j in axes])
    q[:, 3] *= -1.  # rear hinge axis in model.py
    w = np.diff(q, axis=0) / np.diff(t)[:, None]
    select = selected[1:-1]
    command = u[selected]
    # Adjacent angular increments are only speed estimates at this sampling rate.
    shaft = np.maximum(0., np.maximum(command * w[:-1][select], command * w[1:][select]))
    power = supply.copper(command, spec.RS04) + shaft
    total = supply.auxiliary()[0] + power.sum(axis=1)
    voltage = np.array([supply.discharge(p).voltage_v for p in total])
    currents = (power + supply.DRIVER_IDLE_W) / voltage[:, None]
    i, j = np.unravel_index(currents.argmax(), currents.shape)
    return dict(samples=int(selected.sum()), peak_estimate_A=float(currents[i, j]),
                peak_axis=axes[j], peak_offset_s=float(t[selected][i] - start),
                branch_estimates_A=currents.max(axis=0).tolist(), aggregate_estimate_W=float(total.max()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("selection", type=Path)
    args = parser.parse_args()
    for item in json.loads(args.selection.read_text())["shots"]:
        raw = (args.selection.parent / "rec" / item["file"]).read_bytes()
        if hashlib.sha256(raw).hexdigest() != item["sha256"]:
            raise ValueError("record hash mismatch")
        start, stop = item["mission_s"]
        result = shot(json.loads(raw), item["offset_s"], stop - start)
        print(json.dumps(dict(id=item["id"], sha256=item["sha256"], **result), allow_nan=False))


if __name__ == "__main__":
    main()
