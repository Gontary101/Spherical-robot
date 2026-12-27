"""Reproduce the low-voltage study. Never write into a source or replay."""

import argparse
import hashlib
import json
import sys
import zipfile
from dataclasses import asdict
from io import BytesIO
from pathlib import Path

import audit_power as published
import numpy as np
import supply

import envelope as model

DT = published.DT
ROOT = Path(published.__file__).resolve().parents[1]
SOURCES = (
    "cad/supply.py",
    "cad/audit_power.py",
    "cad/wiring.py",
    "cad/branch_power.py",
    "spec.py",
    "cad/calc_body.py",
    "cad/replay_getup_power.py",
    "sim/model.py",
    "control/wbc.py",
    "autonomy/tools/c7/sim/model.py",
    "bench/getup/take.py",
    "bench/rolling/take.py",
    "bench/stair_take/capture.py",
)
CASES = {
    "base": model.NOMINAL,
    "hot": model.HOT,
    "coil": model.COIL,
    "stress": model.STRESS,
}
STAIRS = "GYRA-Escalier-35686.zip"
GETUP = "GYRA-Redressement-60.zip"
MASS = "GYRA-Inerties-35686.zip"
ROLLING = "autonomy/tools/rolling/proof/raw.npz"
# Existing records, externally preserved. Never regenerate from changed inputs.
DIGEST = {
    STAIRS: "153886b8398c4114b5ccf664257f1a698dbb07015fa87fafb854e3ddcb29257a",
    GETUP: "d73899923ce138f0d1f4debb3e2f0bb5809adda12037a2c6a26c30e14831e401",
    MASS: "139f6891f619d8cccdf1abea77ab5e8eeb586ac4e44b360f211fa8888f7b51dd",
    ROLLING: "235fdd16b0feeefff1410e0f937139a60cc932f7d5400e7d266e7d87af4e3cd9",
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def same(a, b, message):
    require(np.array_equal(a, b), message)


def raw(z, steps):
    u, w, v, missing = published.trace(z)
    require(not missing and u.shape == (steps, 4), "incomplete raw data")
    if "delayed" in z:
        # Both selected crest traces use a 3-step queue initialized to zero.
        delayed = np.vstack((np.zeros((3, 4)), z["command"][:-3]))
        same(z["delayed"], delayed, "queue mismatch")
        same(u, delayed, "clipped staircase demand")
    else:
        same(u, z["command"], "clipped rolling demand")
    return u, w, v


def recovery(z, forces):
    """Match the original request, both simulations and the final post speed."""
    t, m = z["tau"], z["motors"]
    require(
        t.shape == (4000, 5) and m.shape == (4000, 14), "unexpected recovery channels"
    )
    u, w, v = (forces[k] for k in ("torque_Nm", "pre_rad_s", "post_rad_s"))
    same(forces["end_s"], DT * np.arange(1, 4001), "force replay clock")
    same(t[:, :4], u, "clipped recovery request")
    same(m[:, 4:8], u, "simulation mismatch")
    same(m[:, 8:12], u, "C7 shadow mismatch")
    same(m[:, :4], w, "pre speeds")
    require(v.shape == u.shape, "missing post speeds")
    same(v[:-1], w[1:], "discontinuous post speeds")
    p = supply.copper(u, model.M) + np.maximum(0.0, np.maximum(u * w, u * v))
    bus = np.array(
        [
            supply.discharge(row).voltage_v
            for row in p.sum(axis=1) + supply.auxiliary()[0]
        ]
    )
    for key, value in (
        ("bus_V", bus),
        ("branch_A", (p + supply.DRIVER_IDLE_W) / bus[:, None]),
    ):
        a = forces[key]
        require(
            a.shape == value.shape and np.allclose(a, value, rtol=0.0, atol=2.0e-12),
            "stored " + key,
        )
    return u, w, v


def traces(directory):
    for name, digest in DIGEST.items():
        path = (ROOT if name == ROLLING else directory) / name
        require(sha(path) == digest, "changed input " + name)
    with np.load(ROOT / ROLLING, allow_pickle=False) as z:
        yield "roll", ROLLING, {}, raw(z, 26000)
    with zipfile.ZipFile(directory / STAIRS) as archive:
        for label, n in (("film", 16607), ("etude", 16638)):
            path = label + "/take/raw.npz"
            data = archive.read(path)
            with np.load(BytesIO(data), allow_pickle=False) as z:
                yield (
                    "stairs/" + label,
                    STAIRS,
                    {path: hashlib.sha256(data).hexdigest()},
                    raw(z, n),
                )
    for name, group in ((GETUP, "film_mass"), (MASS, "new_mass")):
        with zipfile.ZipFile(directory / name) as archive:
            members = sorted(
                p for p in archive.namelist() if p.endswith("physics/forces500.npz")
            )
            require(
                len(members) == (15 if name == GETUP else 3), "missing getup samples"
            )
            for path in members:
                key = Path(path).parents[1].name
                other = (
                    "mk3/autonomy/tools/getup/proof/recovery.npz"
                    if name == GETUP and key == "r100s1"
                    else str(Path(path).parents[1] / "recovery.npz")
                )
                data = [archive.read(f) for f in (path, other)]
                hashes = {
                    k: hashlib.sha256(v).hexdigest()
                    for k, v in zip((path, other), data)
                }
                with (
                    np.load(BytesIO(data[0]), allow_pickle=False) as forces,
                    np.load(BytesIO(data[1]), allow_pickle=False) as z,
                ):
                    yield group + "/" + key, name, hashes, recovery(z, forces)


def runs(mask):
    spans = np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)
    return {
        "count": int(mask.sum()),
        "runs": len(spans),
        "longest_ms": max((int(y - x) for x, y in spans), default=0) * DT * 1000,
        "first_index": int(spans[0, 0]) if len(spans) else None,
    }


def currents(a):
    sq = np.square(a)
    out = {
        "max_A": a.max(axis=0).tolist(),
        "I2t_A2s": (sq.sum(axis=0) * DT).tolist(),
        "rms_A": np.sqrt(sq.mean(axis=0)).tolist(),
    }
    c = np.vstack([np.zeros((1, a.shape[1])), sq.cumsum(axis=0)])
    for ms in (100, 1000, 8000):
        width = round(ms / (1000 * DT))
        if width <= len(a):
            out[f"rms_{ms}ms_A"] = np.sqrt(
                ((c[width:] - c[:-width]) / width).max(axis=0)
            ).tolist()
    return out


def evaluate(t, w, packs, box):
    lim = model.limits(packs, box)
    steady = model.limits(packs, box, True)
    check = model.assess(t, w, lim)
    slow = model.assess(t, w, steady)
    q = check.load
    bus, term, ia, current = model.point(q, lim)
    # Independent operating-point check, including rejected demands.
    require(
        np.allclose(ia * term, q.feed_w, atol=1.0e-9, rtol=0.0), "axis power balance"
    )
    require(
        np.allclose(
            bus * current,
            q.feed_w.sum(axis=1) + (lim.feed_r * ia**2).sum(axis=1) + lim.aux_w,
            atol=1.0e-9,
            rtol=0.0,
        ),
        "DC power balance",
    )
    for result, l in ((check, lim), (slow, steady)):
        voltage = (term < np.maximum(model.FLOOR, q.motor_v)).any(axis=1)
        aux_limit = model.CONVERTER[7 if l.sustained else 8]
        over = (
            (ia > l.feed_a).any(axis=1)
            | (current > l.total_a)
            | (l.aux_w / bus > aux_limit)
        )
        same(
            result.flags["network"],
            voltage | over,
            "inconsistent certificate and operating point",
        )
    require(
        not np.any(slow.admitted & ~check.admitted), "sustained box outside peak box"
    )
    legacy = published.branch_power.envelope(t, w, model.M, packs)
    require(
        not np.any(check.admitted & (legacy < 1.0 - 1.0e-10)),
        "weaker than published fixed-floor guard",
    )
    factor = model.margin(t, w, lim)
    i = int(np.argmin(np.where(np.isnan(factor), -1.0, factor)))
    witness = None
    if not check.admitted.all():
        witness = {
            "index": i,
            "t0_s": i * DT,
            "request_Nm": t[i].tolist(),
            "speed_bound_rad_s": w[i].tolist(),
            "feed_W": q.feed_w[i].tolist(),
            "terminal_V": term[i].tolist(),
            "current_A": ia[i].tolist(),
            "bus_A": float(current[i]),
            "violated": [k for k, v in check.flags.items() if v[i]],
            "scale": float(factor[i]) if np.isfinite(factor[i]) else None,
        }
    return {
        "extra_speed_rad_s": model.speed_reserve(t, w, lim),
        "peak_refused": runs(~check.admitted),
        "rejected_intervals_index": np.flatnonzero(
            np.diff(np.r_[False, ~check.admitted, False])
        )
        .reshape(-1, 2)
        .tolist(),
        "root_refused": runs(~check.root_ok),
        "outside_sustained": runs(~slow.admitted),
        "worst_scale_witness": witness,
        "peak_flags": {k: int(v.sum()) for k, v in check.flags.items()},
        "sustained_flags": {k: int(v.sum()) for k, v in slow.flags.items()},
        "min_bus_V": float(bus.min()),
        "min_terminal_V": term.min(axis=0).tolist(),
        "min_drive_headroom_V": (term - q.motor_v).min(axis=0).tolist(),
        "feed_peak_W": q.feed_w.max(axis=0).tolist(),
        "max_bus_W": float((current * bus).max()),
        "max_pack_share_A": float(current.max() * lim.share),
        "peak_bus_over": runs(current > lim.total_a),
        "feed_over_20A": [runs(x > a) for x, a in zip(ia.T, lim.feed_a)],
        "phase_over_27A": [runs(x > steady.phase_a) for x in q.phase.T],
        "feed_over_continuous": [runs(x > a) for x, a in zip(ia.T, steady.feed_a)],
        "above_WAGO_continuous": runs(current > supply.WAGO_A / supply.AVERAGE_FACTOR),
        "mean_bus_A": float(current.mean()),
        "bus": currents(current[:, None]),
        "feed": currents(ia),
        "phase_crest_A": q.phase.max(axis=0).tolist(),
        "phase_equiv": currents(q.phase / np.sqrt(2.0)),
    }


def design():
    avg, peak, single = supply.stairs(model.M)
    out = {"average_W": avg}
    for packs, total, t in (
        (2, peak, [120.0, 120.0, 80.0, 80.0]),
        (1, single, [80.0] * 4),
    ):
        w = [1.0, 1.0, 0.0, 0.0]
        d = supply.discharge(total, packs)
        a = (supply.copper(t[0], model.M) + t[0] + supply.DRIVER_IDLE_W) / d.voltage_v
        ref = published.screen(*[np.array([x]) for x in (t, w, w)], False, packs)
        require(
            abs(ref["requested_W"] - total) < 1.0e-9
            and ref["violation"] == (packs == 2),
            "design history changed",
        )
        if packs == 2:
            require(
                d.reserve_w < 0 and a > 20 and d.current_a > 80 / 1.2,
                "missing original failures",
            )
        out[str(packs)] = {
            **asdict(d),
            "published_failed": ref["violation"],
            "branch_A": a,
            "reserve_W": d.reserve_w,
            "nominal": model.advice(t, w, packs=packs, box=model.NOMINAL),
            "stress": model.advice(t, w, packs=packs, box=model.STRESS),
        }
    return out


def report(directory):
    require(
        Path(model.spec.__file__).resolve() == (ROOT / "spec.py").resolve(),
        "ambiguous spec.py",
    )
    src = {p: sha(ROOT / p) for p in SOURCES}
    src.update({Path(p).name: sha(Path(p)) for p in (__file__, model.__file__)})
    data = {
        "inputs_sha256": DIGEST,
        "sources_sha256": src,
        "step_s": DT,
        "axes": list(model.AXES),
        "boxes": {name: asdict(b) for name, b in CASES.items()},
        "design": design(),
        "records": {},
    }
    for key, name, hashes, (u, w, v) in traces(directory):
        rec = {
            "source": name,
            "members_sha256": hashes,
            "steps": len(u),
            "max_abs_torque_Nm": abs(u).max(axis=0).tolist(),
            "max_abs_speed_rad_s": np.maximum(abs(w), abs(v)).max(axis=0).tolist(),
        }
        for p in (2, 1):
            ref = published.screen(u, w, v, False, p)
            rec[str(p)] = {"published": ref}
            for case, b in CASES.items():
                ev = evaluate(u, np.maximum(abs(w), abs(v)), p, b)
                rec[str(p)][case] = ev
                require(
                    ev["peak_refused"]["count"] >= ref["envelope_changed_steps"],
                    "unexpected weaker total count",
                )
        data["records"][key] = rec
        print(
            key,
            len(u),
            "2 packs, refused steps [published >20, base, hot, coil, stress, outside sustained base]",
            [
                rec["2"]["published"]["steps_over_branch"],
                *[rec["2"][c]["peak_refused"]["count"] for c in CASES],
                rec["2"]["base"]["outside_sustained"]["count"],
            ],
            file=sys.stderr,
            flush=True,
        )
    require(
        sum(rec["steps"] for rec in data["records"].values()) == 131245,
        "incomplete campaign",
    )
    require(
        src
        == {
            **{p: sha(ROOT / p) for p in SOURCES},
            **{Path(p).name: sha(Path(p)) for p in (__file__, model.__file__)},
        },
        "source changed during run",
    )
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive_dir", type=Path)
    parser.add_argument(
        "--out", type=Path, required=True, help="new JSON report, must not exist"
    )
    args = parser.parse_args()
    if args.out.exists():
        parser.error("output exists")
    try:
        data = report(args.archive_dir)
    except (ValueError, FloatingPointError, OSError, KeyError) as err:
        parser.error(str(err))
    txt = json.dumps(
        data, ensure_ascii=False, allow_nan=False, sort_keys=True, indent=1
    )
    with args.out.open("x", encoding="utf-8") as f:
        f.write(txt + "\n")
    print("Study complete. Original two-pack sizing case REFUSED.", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
