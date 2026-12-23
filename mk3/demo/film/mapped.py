"""Sensor-only local recovery diagnostic. No physical tests."""
from types import SimpleNamespace
import numpy as np
from simworld import Sim, Glass, CAM_OFF, Odometry, DT
from stack import Autonomy, UP
import spec


class Mapped(Sim):
    """Reuse the navigation simulator's sensors on the take's existing MuJoCo robot."""
    def __init__(self, r, c, seed=0):
        self.r, self.ll = r, c
        self.w = SimpleNamespace(prior=None, faults=dict(lidar_sector=None, lidar_spurious=0., depth_blackout=False, depth_drop=0.))
        self.rng = np.random.default_rng(seed + 17)
        self.cam_off = np.radians(CAM_OFF) * np.random.default_rng([0, seed, 5]).normal(0, 1, (2, 2))
        self.glass = Glass(seed, self.CAM_W, self.CAM_H)
        self.kind = np.zeros(r.m.ngeom + 1, np.int8)
        self.kind[:-1] = 3 * (r.m.body_rootid[r.m.geom_bodyid] == r.m.body("base").id)
        self.seq, self.soc = self.rng.random(3), 1.
        self.origin = np.array([0., 0., .001 * spec.R_SPHERE])
        self.odo = Odometry("wheel", np.random.default_rng(seed + 31), *self.origin, 0.)
        self.nav = Autonomy(odometry=self.odo, seed=seed)
        self.t, self.k = 0., 0
        self.logs = []

    def lidar(self):
        return super().lidar() if self.mast >= UP - .003 else np.empty((0,3))

    def control(self, i, s):
        self.s = s
        self.t, self.k = i * DT, i
        if i:
            # The wheel estimator only integrates encoders and gyro in x,y.
            # Do not use the simulator's true position even for height updates.
            self.odo.step(dict(s, pos=self.origin), DT)
        if i % 50 == 0:
            packet = self.sense()
            # Air flags are initialized clear before drive. A folded robot on
            # one wheel is not supporting both wheels, so do not infer a floor.
            packet["stands"] &= self.ll.mode == "drive"
            cmd = self.nav.step(packet)
            self.let(self.nav, cmd)
            self.ll.free, self.ll.around = self.free, self.around
            self.ll.rooms, self.ll.arms_free = self.rooms, self.arms_free
            self.ll.climb_to = self.climb_to
            self.logs.append(dict(t=round(self.t,2), rooms=self.rooms, around=self.around,
                             arms=self.arms_free, free=self.free, depth=[len(q) for q in packet['depth']],
                             mode=self.ll.mode, blocked=self.ll.blocked, xy=self.nav.pos[:2].tolist()))
            if i % 500 == 0: print('scan', self.logs[-1], flush=True)
        return self.ll.step(self.est_state(), 0., 0., DT, self.height, hold=True)
