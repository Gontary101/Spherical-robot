"""Film tracks for the cylindrical pedestrians in autonomy/play.py.

Sim.advance moves the cylinders by 20 ms *before* each ten physics steps.
Recorder.tick sees their new positions, then the same positions until the next
update. The fourth field is atan2(vy, vx), even for a stopped cylinder. It is
not an anatomical heading. Validate those native samples before deriving the
avatar tracks that pass through them. Other actors and the robot are untouched.
"""
import numpy as np


def pedestrian(track, target):
    """One native 50 Hz track -> continuous motion evaluated at film sample times."""
    ticks = np.arange(len(track)) / 50
    xy = track[:, :2]
    speed = track[:, 4]
    if np.any(speed < 0):
        raise ValueError("negative pedestrian speed")
    heading = track[:, 3]
    velocity = np.c_[np.cos(heading), np.sin(heading)] * speed[:, None]
    error = np.linalg.norm(np.diff(xy, axis=0) - velocity[1:] / 50, axis=1)
    # record.py rounds all five quantities to 3 decimal places. Each coordinate
    # difference loses up to 1 mm, each speed and angle up to 0.0005 SI.
    bound = np.sqrt(2) * .001 + .0005 * (1 + speed[1:]) / 50
    if np.any(error > bound + 1e-10):
        i = int(np.argmax(error - bound))
        raise ValueError(f"pedestrian motion {i/50:.3f}s: velocity residual {error[i]*1000:.3f} mm")
    xyz = np.stack([np.interp(target, ticks, v) for v in track[:, :3].T], axis=1)
    # The distance budget comes from the source speeds, independently of the
    # rounded positions. A frame can include parts of two native intervals.
    length = np.interp(target, ticks, np.r_[0., np.cumsum(speed[1:]) / 50])
    pace = np.r_[speed[0], np.diff(length) / np.diff(target)]
    # Keep facing the direction of travel at a stop and anticipate the next
    # departure if it is in another direction. The feet still use people.solve.
    moving = speed > 0
    if moving.any():
        yaw = np.interp(target, ticks[moving], np.unwrap(heading[moving]))
        half = 18
        kernel = np.exp(-.5 * (np.arange(-half, half + 1) / 6) ** 2)
        yaw = np.convolve(np.pad(yaw, half, mode="edge"), kernel / kernel.sum(), "valid")
    else:
        yaw = np.full(len(target), heading[0])
    return np.column_stack((xyz, yaw, pace))


def actors(r, roles):
    """Return only the staged pedestrian tracks. Retain all source samples in r."""
    info = r["info"]
    if info.get("actor_clock") != "simworld-50Hz":
        raise ValueError("unknown actor clock")
    start, stop = info["cut"]["recording_s"]
    t = np.asarray(r["t"], float)
    hz = r["hz"]
    if (hz != 60 or len(t) < 6 or abs(start * 10 - round(start * 10)) > 1e-6
            or abs((stop - start) * hz - len(t)) > 1e-6):
        raise ValueError("expected a 60 Hz clip aligned with the cylinder updates")
    target = np.arange(len(t)) / hz
    # Recorder.tick advances its own floating point clock. On long runs a
    # nominally coincident tick can fall one physics step after the sample.
    physical = np.rint(t / .002).astype(int)
    if (not np.allclose(t, .002 * physical, rtol=0, atol=1e-6)
            or np.any(t < target - 1e-6) or np.any(t > target + .002001)):
        raise ValueError("actor timestamps do not match Recorder.tick")
    k = (physical + 9) // 10
    raw = np.asarray(r["people"], float)
    who = np.array(roles)
    if who.ndim != 1 or raw.shape != (len(t), len(who), 5) or not np.isfinite(raw).all():
        raise ValueError("missing actor data")
    if k[0] and "previous_people" in info["cut"]:
        prev = np.array(info["cut"]["previous_people"], float)
        if prev.shape != raw.shape[1:] or not np.isfinite(prev).all():
            raise ValueError("invalid actor pre-roll")
        raw = np.concatenate((prev[None], raw))
        k = np.r_[0, k]
    people = raw[:, who == "person", :]
    if np.any(np.diff(people, axis=0)[np.diff(k) == 0]):
        raise ValueError("pedestrian moved between cylinder updates")
    native = people[np.r_[True, np.diff(k) == 1]]
    on = native[:, :, 2] > -5
    if np.any(on != on[0]):
        raise ValueError("pedestrian appeared or vanished")
    if k[-1] / 50 < target[-1]:
        raise ValueError("last cylinder sample missing")
    if not on.any():
        return [[] for _ in t]
    # With no pre-roll the first known position is held before its timestamp.
    return np.stack([pedestrian(native[:, j], target - k[0] / 50) for j in np.flatnonzero(on[0])], axis=1).tolist()
