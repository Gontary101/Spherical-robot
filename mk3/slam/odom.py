"""LiDAR odometry on raw scans.   odom.py <folder> <out.npz> [--method kiss|kiss0|rko|lio] [key=value ...]
    kiss   KISS-ICP (no IMU, constant velocity between scans)          kiss0  the same without de-skewing
    rko    RKO-LIO (IMU for de-skewing, prediction and gravity)
    lio    lio.py: small_gicp against a voxel map, IMU in a Kalman filter
    kissd  KISS-ICP on scans de-skewed by lio.py (a test, not a candidate)
Options lag, turn, shift, gain, mast, height, shake, tread: faults, see data.Log.disturb.
Written: t (time of each pose), T (4 x 4, body in the map; lio: levelled afterwards too), up (lio: the vertical in the body as it was given at the time), ms (time per scan by the clock, one core used), lio: cpu (the same without the time others had the core)."""
import argparse
import sys
import time

import numpy as np

from data import Log
from lio import log3 as LOG3


def kiss(log, deskew=True, voxel=0.4, max_range=40.0, min_range=0.5, sigma=2.0, motion=0.1, **_):
    """sigma, motion: start of its adaptive threshold (m) and the deviation from which on it adapts; 2.0 and 0.1 are its defaults, made for cars."""
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    c = KISSConfig()
    c.data.max_range, c.data.min_range, c.data.deskew, c.mapping.voxel_size, c.registration.max_num_threads = max_range, min_range, deskew, voxel, 1
    c.adaptive_threshold.initial_threshold, c.adaptive_threshold.min_motion_th = sigma, motion
    o, T, t, ms = KissICP(c), [], [], []
    for k in range(len(log)):
        x, s = log.body(k)
        a = time.perf_counter()
        o.register_frame(x, s)
        ms.append(1e3 * (time.perf_counter() - a))
        T.append(o.last_pose.copy()), t.append(s.max())            # de-skewed to the end of the scan
    return t, T, ms


def rko(log, voxel=0.4, max_range=40.0, min_range=0.5, init=0, double=1, corr=0.5, beta=200.0, jerk=3.0, **_):
    from rko_lio.config import LIOConfig                           # init: its start-up phase takes the first scans for a standstill; our drives begin in motion
    from rko_lio.lio import LIO
    c = LIOConfig(voxel_size=voxel, max_range=max_range, min_range=min_range, initialization_phase=bool(init), double_downsample=bool(double), max_correspondence_distance=corr,
                  min_beta=beta, max_expected_jerk=jerk, max_num_threads=1)
    o, T, t, ms, i, I = LIO(c), [], [], [], 0, log.imu
    for k in range(len(log)):
        x, s = log.scan(k)
        a = time.perf_counter()
        while i < len(I) and I[i, 0] <= s.max() + 1e-9:
            o.add_imu_measurement(I[i, 4:7], I[i, 1:4], int(round(I[i, 0] * 1e9)) + 10 ** 9, log.T_bi)
            i += 1
        try:
            o.register_scan(x, np.round(s * 1e9).astype(np.int64) + 10 ** 9, log.T_bl)
        except Exception as e:                                      # noqa: BLE001 (says so and goes on: a lost scan is part of the result)
            print(f"scan {k}: {str(e)[:160]}", file=sys.stderr)
        ms.append(1e3 * (time.perf_counter() - a))
        T.append(o.pose().copy()), t.append(s.max())
    return t, T, ms


def lio(log, skip=0.0, blind=0.0, at=0.0, side=0, kf=0.0, cal=None, wheels=1, begin=0.0, snatch=0.0, feel=1, shut=0, **o):
    """skip: this share of the scans comes too late and is left out (drawn at random). blind: from second `at` on no scans for so many seconds.
    side: in that time not blind, but 1: nothing upright on the right side is there (a lone wall on the left), 2: nothing upright at all (open ground).
    kf: every so many metres (or 15 deg) the de-skewed scan is kept too, thinned to 0.12 m: keyframes for loops.py.
    cal: output of an earlier drive; mounting angles, IMU offsets and rolling radius are taken over from its end. begin: the filter is switched on so many s after the recording begins.
    snatch: at second `at` it is taken away with its eyes shut: so many seconds of the recording are missing, and neither IMU nor wheels nor a clock say so.
    feel: if the recording says what the tyres carry, the filter is told when that has been less than 60 N (of 350) for 0.3 s; 0: it has to notice by itself. shut: the LiDAR sees nothing while the tyres carry nothing."""
    from lio import LIO
    if cal:
        z = np.load(cal)
        o["cal"] = dict(mount=z["mount"][-1], ba=z["ba"], bg=z["bg"], roll=z["roll"][-1])
    f, T, t, ms, i, I, extra = LIO(log.T_bi, log.T_bl, **o), [], [], [], 0, log.imu, dict(up=[], upR=[], level_at=[], mount=[], lost=[], roll=[], sure=[], refused=[], pull=[], share=[], cpu=[])
    r, last, keys, clouds, air = np.random.default_rng(5), None, [], [], False
    W = log.wheels if wheels else None
    if snatch:
        I = np.r_[I[I[:, 0] < at], I[I[:, 0] >= at + snatch] - [snatch, 0, 0, 0, 0, 0, 0]]
        if W is not None:
            A, B = W[W[:, 0] < at], W[W[:, 0] >= at + snatch]
            W = np.r_[A, B - np.r_[snatch, B[0, 1:] - A[-1, 1:]]]
    for k in range(len(log)):
        x, s = log.body(k)
        if snatch and s.max() >= at:
            if s.min() < at + snatch:
                continue
            s = s - snatch
        if s.max() < log.t0 + begin:
            i = int(np.searchsorted(I[:, 0], s.max() + 1e-4))
            continue
        e, off = s.max(), r.random() < skip or blind > 0 and at <= s.max() < at + blind
        a, u, j = time.perf_counter(), time.process_time(), int(np.searchsorted(I[:, 0], e + 1e-4))
        if side and at <= e < at + blind:
            off, k_ = False, (x[:, 2] < -0.2) | (x[:, 1] > 0) & (side == 1)
            x, s = x[k_], s[k_]
        if W is not None:
            n = int(np.searchsorted(W[:, 0], e + 1e-4))
        if log.load is not None:
            q = log.load[(log.load[:, 0] > e - 0.3) & (log.load[:, 0] <= e), 1:].sum(1)
            air = len(q) > 20 and (q.max() < 60 or air and q[-10:].mean() < 60)
            off |= bool(shut and air)
            if feel:
                f.hands(air)
        f(None if off else x, s, I[i:j], None if W is None or n < 10 else W[max(n - 12, 0):n])
        extra["cpu"].append(1e3 * (time.process_time() - u))
        ms.append(1e3 * (time.perf_counter() - a))
        if f.levelled is not None:                                 # what was driven so far turns with the map; what was said at the time stays in `up`
            T = [f.levelled @ q for q in T] if f.whole else T
            extra["level_at"].append(f.t)
        T.append(f.pose()), t.append(f.t), extra["up"].append(f.up()), extra["upR"].append(f.R[2].copy()), extra["lost"].append(f.lost()), extra["roll"].append(f.k), extra["sure"].append(f.sure()), extra["refused"].append(f.refused), extra["pull"].append(f.pull), extra["share"].append(f.info.get("inliers", 0) / max(f.info.get("n", 1), 1))
        extra["mount"].append(LOG3(f.C))
        if kf and not off and f.cloud is not None and f.info.get("ok", True) and (last is None or np.linalg.norm(T[-1][:3, 3] - T[last][:3, 3]) > kf or np.linalg.norm(LOG3(T[-1][:3, :3].T @ T[last][:3, :3])) > 0.26):
            last = len(T) - 1
            y = f.cloud + f.at
            keys.append(last), clouds.append(y[np.unique(np.floor(y / 0.12).astype(np.int64) @ [1, 4096, 4096 ** 2], return_index=True)[1]].astype(np.float32))
        i = j
    if snatch:                                                     # stamps of the recording again, for the scoring
        t = [q + snatch if q >= at else q for q in t]
    extra.update(slips=f.slips, ba=f.ba, bg=f.bg, anew=[q[0] + snatch if q[0] >= at else q[0] for q in f.anew], why=[q[1] for q in f.anew], sound=[np.nan if q[2] is None else q[2] for q in f.anew],
                 far=[np.inf if snatch else q[3] for q in f.anew])     # (snatch: time stood still, so how long it was away says nothing)
    if clouds:
        extra.update(kf=keys, kf_n=[len(c) for c in clouds], kf_x=np.concatenate(clouds))
    return t, T, ms, extra


def kissd(log, voxel=0.2, max_range=40.0, min_range=0.5, **o):
    """KISS-ICP on scans that lio.py has de-skewed with the IMU: tells apart its registration and its assumption of constant velocity."""
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    from lio import LIO
    c = KISSConfig()
    c.data.max_range, c.data.min_range, c.data.deskew, c.mapping.voxel_size, c.registration.max_num_threads = max_range, min_range, False, voxel, 1
    f, g, T, t, ms, i, I = LIO(log.T_bi), KissICP(c), [], [], [], 0, log.imu
    for k in range(len(log)):
        x, s = log.body(k)
        j = int(np.searchsorted(I[:, 0], s.max() + 1e-4))
        f(x, s, I[i:j])
        a, i = time.perf_counter(), j
        g.register_frame(f.cloud + f.at, np.zeros(0))
        ms.append(1e3 * (time.perf_counter() - a))
        T.append(g.last_pose.copy()), t.append(f.t)
    return t, T, ms


METHODS = dict(lio=lio, kissd=kissd, kiss=kiss, kiss0=lambda log, **k: kiss(log, deskew=False, **k), rko=rko)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder"), ap.add_argument("out"), ap.add_argument("set", nargs="*"), ap.add_argument("--method", default="rko"), ap.add_argument("--scans", type=int), ap.add_argument("--fault-seed", type=int, default=0)
    a = ap.parse_args()
    log = Log(a.folder)
    log.files = log.files[:a.scans]
    o = {k: v if k == "cal" else float(v) for k, v in (s.split("=") for s in a.set)}
    log.disturb(**{k: o.pop(k) for k in ("lag", "turn", "shift", "gain", "mast", "height", "shake", "still", "tread") if k in o}, seed=a.fault_seed)
    t, T, ms, *extra = METHODS[a.method](log, **o)
    np.savez_compressed(a.out, t=t, T=np.array(T), ms=ms, **(extra[0] if extra else {}), method=a.method + " " + " ".join(a.set))


if __name__ == "__main__":
    main()
