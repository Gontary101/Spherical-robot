"""LiDAR odometry on raw scans.   odom.py <folder> <out.npz> [--method kiss|kiss0|rko|lio] [key=value ...]
    kiss   KISS-ICP (no IMU, constant velocity between scans)          kiss0  the same without de-skewing
    rko    RKO-LIO (IMU for de-skewing, prediction and gravity)
    lio    lio.py: small_gicp against a voxel map, IMU in a Kalman filter
Written: t (time of each pose), T (4 x 4, body in the frame of the first pose), ms (computing time per scan, one core of the machine used)."""
import argparse
import sys
import time

import numpy as np

from data import Log


def kiss(log, deskew=True, voxel=0.4, max_range=40.0, min_range=0.5, **_):
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    c = KISSConfig()
    c.data.max_range, c.data.min_range, c.data.deskew, c.mapping.voxel_size, c.registration.max_num_threads = max_range, min_range, deskew, voxel, 1
    o, T, t, ms = KissICP(c), [], [], []
    for k in range(len(log)):
        x, s = log.body(k)
        a = time.perf_counter()
        o.register_frame(x, s)
        ms.append(1e3 * (time.perf_counter() - a))
        T.append(o.last_pose.copy()), t.append(s.max())            # de-skewed to the end of the scan
    return t, T, ms


def rko(log, voxel=0.4, max_range=40.0, min_range=0.5, init=1, double=1, corr=0.5, beta=200.0, jerk=3.0, lag=0.0, **_):
    from rko_lio.config import LIOConfig
    from rko_lio.lio import LIO
    c = LIOConfig(voxel_size=voxel, max_range=max_range, min_range=min_range, initialization_phase=bool(init), double_downsample=bool(double), max_correspondence_distance=corr,
                  min_beta=beta, max_expected_jerk=jerk, max_num_threads=1)
    o, T, t, ms, i, I = LIO(c), [], [], [], 0, log.imu
    for k in range(len(log)):
        x, s = log.scan(k)
        a = time.perf_counter()
        while i < len(I) and I[i, 0] + lag <= s.max() + 1e-9:
            o.add_imu_measurement(I[i, 4:7], I[i, 1:4], int(round((I[i, 0] + lag) * 1e9)) + 10 ** 9, log.T_bi)
            i += 1
        try:
            o.register_scan(x, np.round(s * 1e9).astype(np.int64) + 10 ** 9, log.T_bl)
        except Exception as e:                                      # noqa: BLE001 (says so and goes on: a lost scan is part of the result)
            print(f"scan {k}: {str(e)[:160]}", file=sys.stderr)
        ms.append(1e3 * (time.perf_counter() - a))
        T.append(o.pose().copy()), t.append(s.max())
    return t, T, ms


def lio(log, **o):
    from lio import LIO
    f, T, t, ms, i, I = LIO(log.T_bi, **o), [], [], [], 0, log.imu
    for k in range(len(log)):
        x, s = log.body(k)
        a, j = time.perf_counter(), int(np.searchsorted(I[:, 0], s.max() + 1e-4))
        f(x, s, I[i:j])
        ms.append(1e3 * (time.perf_counter() - a))
        T.append(f.pose()), t.append(f.t)
        i = j
    return t, T, ms


METHODS = dict(lio=lio, kiss=kiss, kiss0=lambda log, **k: kiss(log, deskew=False, **k), rko=rko)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder"), ap.add_argument("out"), ap.add_argument("set", nargs="*"), ap.add_argument("--method", default="rko"), ap.add_argument("--scans", type=int)
    a = ap.parse_args()
    log = Log(a.folder)
    log.files = log.files[:a.scans]
    t, T, ms = METHODS[a.method](log, **{k: float(v) for k, v in (s.split("=") for s in a.set)})
    np.savez_compressed(a.out, t=t, T=np.array(T), ms=ms, method=a.method + " " + " ".join(a.set))


if __name__ == "__main__":
    main()
