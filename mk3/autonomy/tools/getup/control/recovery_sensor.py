"""Sensor-only packet consumer for the isolated c7 recovery study."""

import numpy as np
from capture_filter import RollingIMU
from perception import Ground
from scipy.spatial.transform import Rotation
from stack import Autonomy


class Driver:
    def __init__(self, ll, prior=None, alignment=None, lag=75):
        self.ll = ll
        if prior is not None and alignment is None:
            raise ValueError("prior needs registered pose")
        self.imu = RollingIMU(*(alignment if alignment is not None else (0.0, 0.0, 0.0)))
        self.nav = prior if prior is not None else Autonomy(odometry=self, seed=0)
        self.nav.odo = self
        # A synchronized stationary preflight registers the site. On release
        # every new range map becomes available 150 ms after acquisition.
        self.logs = []
        self.ground = None
        self.queue = []
        self.lag = lag if prior is not None else 0
        if self.lag < 0 or (self.lag + 50) * 0.002 >= ll.STALE:
            raise ValueError("clearances may expire before the next delivery")

    def correct(self, dx, dy, dyaw, about):
        r = Rotation.from_euler("z", dyaw).as_matrix()
        self.imu.p[:2] = about + r[:2, :2] @ (self.imu.p[:2] - about) + [dx, dy]
        self.imu.p[3] += dyaw
        self.imu.U = r @ self.imu.U
        self.imu.v = r @ self.imu.v

    def step(self, i, imu, frame):
        s = self.imu.step(imu)
        c = self.ll
        if i % 50 == 0:
            L, F, B = frame
            if any(x.ndim != 2 or x.shape[1] != 3 or not np.isfinite(x).all() for x in frame):
                raise ValueError("invalid range frame")
            packet = dict(
                t=i * 0.002,
                **{k: s[k] for k in ("pos", "yaw", "R", "v", "w", "pitch", "lean", "mast")},
                mode=c.mode,
                busy=c.busy,
                blocked=c.blocked,
                limits=c.limits(),
                odom="wheel",
                stands=c.mode == "drive" and not any(c.wbc.air) and c.blocked != "fallen",
                lidar=L,
                depth=[F, B],
                map_pose=None,
                soc=1.0,
            )
            self.queue.append((i, packet))
        if self.queue and i - self.queue[0][0] >= self.lag:
            j, sent = self.queue.pop(0)
            age = (i - j) * 0.002
            L = sent["lidar"]
            F, B = sent["depth"]
            cmd = self.nav.step(sent)
            self.ground = Ground(self.nav.terrain)
            c.free, c.around = cmd["free"], cmd["around"]
            c.rooms, c.arms_free = cmd["rooms"], cmd["arms_free"]
            c.climb_to = cmd["climb_to"]
            # Charge sample age to every clearance. Never refresh stale data.
            c._age_way = c._age_around = c._age_rooms = c._age_circle = c._age_climb = age
            self.logs.append(
                dict(
                    t=round(j * 0.002, 3),
                    delivery=round(i * 0.002, 3),
                    age=age,
                    rooms=cmd["rooms"],
                    around=c.around,
                    arms=c.arms_free,
                    free=c.free,
                    depth=[len(F), len(B)],
                    lidar=len(L),
                    mode=c.mode,
                    blocked=c.blocked,
                    xy=self.nav.pos[:2].tolist(),
                )
            )
        self.s = s
        return c.step(s, 0.0, 0.0, 0.002, self.ground, hold=True)


def preflight(prior, imu, frame, features):
    """Check a stationary launch with the prior map and first stereo observation.
    This controller is discarded. The real controller awaits the first delayed delivery."""
    import copy

    import getup_match
    from lowlevel import LowLevel

    if prior.k <= prior.STAND or prior.view is None:
        raise ValueError("incomplete survey")
    if imu.shape != (17,) or not np.isfinite(imu).all():
        raise ValueError("invalid inertial packet")
    if np.linalg.norm(imu[4:7]) > 0.1 or max(abs(imu[10:12])) > 0.1 or max(abs(imu[14:16])) > 0.1:
        raise ValueError("release requires rest")
    if max(abs(imu[12:14])) > 0.05 or abs(imu[16]) > 0.003:
        raise ValueError("arms and mast must be stowed")
    scan = getup_match.scene_cloud(dict(imu=imu[None, :], F1500=frame[1], B1500=frame[2]))
    pose, report = getup_match.fit(features, scan)
    if pose is None:
        raise ValueError(report["veto"])
    if np.min(np.linalg.norm(scan[:, :2], axis=1)) < 0.5:
        raise ValueError("nearby stereo return")
    s = RollingIMU(*pose).step(imu)
    view = copy.copy(prior)
    view.pos, view.yaw = s["pos"], s["yaw"]
    test = LowLevel()
    test.free, test.around = view._free(), view._around()
    test.rooms, test.arms_free = view._rooms(), view._arms_free()
    test.step(s, 0.0, 0.0, 0.002, Ground(view.terrain), hold=True)
    if test.mode != "getup" or test.blocked or test.steep or not getattr(test.get, "lift_sign", 0):
        raise ValueError("no authorized catch")
    if test.rooms is None or not np.isfinite(test.rooms).all() or not test.arms_free or not 0.5 <= test.around:
        raise ValueError("insufficient clearance")
    report.update(around=test.around, direction=test.get.lift_sign)
    return pose, report
