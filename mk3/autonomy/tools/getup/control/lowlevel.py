"""
Low-level control of GYRA Mk3, one class used by everything above it (autonomy, benches, demo):

    ll = LowLevel(); ll.reset()
    tau = ll.step(s, v_cmd, w_cmd, dt, height, hold=False, request=None)     # wheelL, wheelR, armF, armR (N m)

s: Robot.state() or the estimator's version of it. height(xs, ys): ground heights in world coordinates (vectorised).
request: None, "fold", "unfold" or "weigh" (next time the arms are folded: shakes itself for 5 s and learns where its centre of mass
is, see weigh.py; needs level ground). Nothing below the planner may hold a place in the map: the localisation creeps and jumps, and the
robot would drive after it. What stands still or backs up is held against the wheels, the gyro and gravity (`_reckon`). Attributes: mode ("ball", "weigh", "getup", "unfold", "drive", "climb", "fold"), busy (do not
interrupt), limits() -> (v_min, v_max, w_max) allowed now, blocked (reason, when an edge ahead cannot be climbed), aloft.free (neither wheel
carries: lifted or falling), jammed (0 left, 1 right: something sticks in that wheel; it stands until reset(), a person looks first), note
("wheel rubs": it goes on at 0.2 m/s; "held": somebody leans on it, it waits and tries again).

Motions of its own (backing up from an edge it does not get over, getting up, moving the arms on level ground) it makes only where the caller
says every tick that there is room: free = (ahead, behind), m from the outline with the arms down, and arms_free, nobody and nothing in the
circle the arms sweep. Older than STALE they count as no room, and it waits and says so in blocked. Rolling away down a slope is the
exception: there the arms are the brake.
"""
import math

import numpy as np

import aloft as A
import arms as AM
import climb as C
import jam as JM
import recover as RC
import ride as RD
import wbc as W
import weigh as WG

Q_FREE = 2.0                              # beyond this arm angle both tips are past the crossing
HOVER = 0.015                              # m the front tip is held above the ground while the robot turns


def FLAT(x, y):
    return np.zeros(np.broadcast(np.asarray(x, float), np.asarray(y, float)).shape)


SAFE = 0.035                               # slope (2 deg) on which a folded robot certainly stays where it is
ACROSS = 0.255                             # side slope (14 deg) on which it still stands on its arms


class LowLevel:
    RISES = True                           # False: a fall ends the run. It lies still, on a slope it stands on its arms; blocked: "fallen", until reset()
    V_BALL = 0.5                           # m/s with the arms folded: friction alone turns the hanging body by 30 deg
    V_BACK = 0.5                           # m/s backwards: the front foot carries the drive's moment then, and its wheels do not turn that way
    # Its own maps miss an edge of 18 mm 28 times in 100. The first wheel's blow lifts and rolls the robot, and 6 to 13 deg askew the second wheel comes down on the
    # edge itself: 970 N at 0.7 m/s, 800 at 0.6, 675 at 0.5 (820 once; up to 30 mm: 703). So 0.5 holds whatever the maps miss (bench/tools/edgespeed.py). Pulling
    # back with 30 N m a wheel for 80 ms at the blow holds 725 N at 0.6 too, but on slabs the body nods up to 28 deg then: not taken. Faster only where the
    # given map says "smooth floor, known": set smooth = True every tick
    V_OWN, V_KNOWN = 0.5, 2.0              # m/s
    N_PAVED = 3                            # edges in sight at once from which on it is rough paving and not one edge
    M_PAVED = 1.0                          # m it goes on as on rough paving after the last edge in sight
    V_DRAG = 0.15                          # m/s backwards where an edge above 10 mm lies or lay less than 1 m ago: dragged over it that foot is hit with
                                           # 100 N per 0.1 m/s, for less than 5 ms
    ARM_RATE, FAST = 2.4, 6.0             # rad/s of the folding arms; on a slope, where it would roll away
    P_AWAY = 250.0                         # N of a tip's push against the wobbling there
    BRAKE = (0.35, 0.45)                   # rad of lean up to which it brakes: beyond, no tip reaches the ground and the brakes would only turn the body over
    LOST = 1.2                             # rad it may lean while it brakes there before it counts as fallen again
    NO_TURN = 0.0207                       # rad^2, slope down to the front times slope: from 8 deg straight down, 12 deg at 120 deg from uphill
    COAST = False
    STALE, ROOM, LEAST = 0.3, 0.05, 0.15   # s; m it keeps from what stands there, m it needs to back up at all
    CATCH = (0.8, 0.45)                    # rad the body and the axle may lean when the arms go down there
    PLACE, SOON, TRIES, T_TRY = 1.2, 30.0, 3, 7.0          # m, s: a fall so near to the last one is another attempt at the same place; attempts; s for one
    EDGE, READ, KEEP = 0.030, 0.008, 0.38  # m: highest edge it climbs unless the planner asks for more; so much more the map may say (5 mm of noise
                                           # read a true 30 mm as up to 37, a true 45 as down to 39); its arms stay so far before a higher one
    WIDE = 1.4                             # m it needs on one side for getting up gently
    OUT, NEED, FAR = 0.25, 0.25, 2.0       # m/s rolling out from beside something, m of way it needs for that at least, m it goes at most

    def __init__(self, mass=None, up=0.0):
        """mass (kg), up (m): the robot's own mass and how much higher its centre of mass is than in the table, where known."""
        self.body(mass, up)
        self.reset()

    def body(self, mass=None, up=0.0):
        """Everything that depends on the robot's mass and centre of mass."""
        self.up = up
        self.wbc = W.WBC(mass, up)
        self.drive = W.Drive(self.wbc)
        self.foot = C.Footing()
        self.climb = C.Climber((self.wbc.b.M, self.wbc.b.zc))
        self.ride = RD.Ride(self.wbc.b)
        self.aloft = A.Aloft(self.wbc.b)
        self.jam = JM.Jam(self.wbc.b)

    _way, _age_way, _circle, _age_circle, _around, _age_around = (0.0, 0.0), 9.0, False, 9.0, 0.0, 9.0
    _rooms, _age_rooms, _climb_to, _age_climb = None, 9.0, 0.0, 9.0

    @property
    def free(self):
        return self._way if self._age_way < self.STALE else (0.0, 0.0)

    @free.setter
    def free(self, way):
        self._way, self._age_way = way, 0.0

    @property
    def arms_free(self):
        return self._circle and self._age_circle < self.STALE

    @arms_free.setter
    def arms_free(self, yes):
        self._circle, self._age_circle = bool(yes), 0.0

    @property
    def around(self):
        return self._around if self._age_around < self.STALE else 0.0

    @around.setter
    def around(self, r):
        self._around, self._age_around = float(r), 0.0

    @property
    def climb_to(self):
        return self._climb_to if self._age_climb < self.STALE else self.EDGE

    @climb_to.setter
    def climb_to(self, h):
        self._climb_to, self._age_climb = float(h), 0.0

    @property
    def rooms(self):
        return self._rooms if self._age_rooms < self.STALE else None

    @rooms.setter
    def rooms(self, r):
        self._rooms, self._age_rooms = np.asarray(r, float), 0.0

    def _reach(self, yaw):
        """Metres the folded robot can roll in this direction; None: nobody says."""
        r = self.rooms
        if r is None:
            return None
        k = math.floor(yaw * len(r) / (2 * math.pi))
        return float(min(r[k % len(r)], r[(k + 1) % len(r)]))

    def _back(self):
        return self.V_DRAG if self.paved > 0 or self.ride.hit > 0 else self.V_BACK

    def _reckon(self, s, dt):
        """Adds what the robot knows of its movement without any map: way (m the wheels rolled), turned (rad), ground (x, y of both, m)."""
        n = self.gone
        if n is None:
            n = self.gone = [0.0, 0.0, np.zeros(2), s["swing"]]
        d = W.R * (0.5 * (s["wl"] + s["wr"]) * dt + math.remainder(s["swing"] - n[3], 2 * math.pi))
        c, sn = math.cos(n[1]), math.sin(n[1])
        n[0], n[1], n[2], n[3] = n[0] + d, n[1] + s["w"] * dt, n[2] + (c * d - sn * s["vy"] * dt, sn * d + c * s["vy"] * dt), s["swing"]
        return dict(s, way=n[0], turned=n[1], ground=n[2])

    def reset(self):
        self.jammed, self.stand, self.at, self.sent = None, None, None, (0.0, 0.0, 0.0, 0.0)
        self.jam.reset()
        self.t_held = 0.0
        self.gone, self.clock, self.paved, self.rough, self.edge, self.fallen = None, 0.0, 0.0, 0.0, 0.0, False
        self.fell, self.tries, self.roll = (np.zeros(2), -99.0), 0, None       # last fall: where, when; attempts there; rolling out from beside something
        self.ride.reset()
        self.wbc.reset()
        self.drive.reset()
        self.foot.reset()
        self.climb.reset()
        self.aloft.reset()
        self.get, self.held, self.short = RC.GetUp(), None, 0
        self.mode, self.busy, self.blocked = None, False, None
        self.qr = [0.0, 0.0]
        self.want, self.scale, self.vb, self.along = "unfold", None, 0.0, 0.0
        self.k_fold, self.t_held, self.steep = 0, 0.0, False
        self.t_calm, self.retreat = 0.0, None
        self.caught, self.lean0, self.dlean, self.w_away = True, 0.0, 0.0, 0.0

    _smooth, _age_smooth = False, 9.0

    @property
    def smooth(self):
        """This floor is known to have no edges (said by the given map, not by its own eyes). Older than 0.3 s it counts as unknown."""
        return self._smooth and self._age_smooth < 0.3

    @smooth.setter
    def smooth(self, yes):
        self._smooth, self._age_smooth = bool(yes), 0.0

    def limits(self):
        if self.jammed is not None:
            return 0.0, 0.0, 0.0
        if self.mode == "drive":
            a, w, lat = self.drive.limits()
            v = min(W.V_TOP, self.ride.limit(), self._paving())
            down = -self.drive.slope
            if down * math.hypot(down, self.drive.roll) > self.NO_TURN and abs(self.drive.v) < 0.3 and down > 0:
                w = 0.0                                        # the front foot carries the brake moment then, and its wheels do not roll sideways
            return -min(v, self._back()), v, min(w, lat / max(abs(self.drive.v), 0.05))
        if self.mode == "climb":
            return -self.climb.V, self.climb.V, 0.0
        if self.mode == "ball":
            return -self.V_BALL, self.V_BALL, 0.0              # it turns on its feet
        return 0.0, 0.0, 0.0

    @property
    def alpha(self):
        """Slope of the wheels' path now (rad), for the estimator."""
        return self._alpha

    @property
    def mast(self):
        """Where the LiDAR's mast belongs now: 1 up, 0 down. It folds only once s["mast"] (m, 0: down) says it is down."""
        return 1.0 if self.mode in ("drive", "climb") and self.want != "fold" else 0.0

    _alpha, turning, t_shut, swift = 0.0, 0.0, 0.0, False
    jammed, stand, at, sent = None, None, None, (0.0, 0.0, 0.0, 0.0)            # wheel that something is stuck in: 0 left, 1 right
    note = None                                # "wheel rubs": it goes on slowly, somebody should look at the gap; "held": it stands, somebody holds it
    t_held, T_HELD = 0.0, 3.0                  # s it waits then before it tries again
    V_RUB = 0.2                                # m/s while something rubs on a wheel
    HALT, HOLD = (12.0, 60.0, 40.0), (250.0, 8.0)          # N m per rad/s, per rad, N m at most of the other wheel then; the same for the arms
    STAND = W.q_for_height(W.TR - W.R)         # rad, an arm whose tip stands on level ground

    def _enter(self, mode, s):
        self.mode = mode
        self.busy = mode in ("getup", "unfold", "fold", "weigh")
        if mode in ("unfold", "fold"):
            self.qr = [s["qF"], s["qR"]]
        if mode == "getup":
            here, t = self.gone[2].copy(), self.clock
            again = np.linalg.norm(here - self.fell[0]) < self.PLACE and t - self.fell[1] < self.SOON
            self.tries = self.tries + 1 if again else 1
            self.fell = (here, t)
            self.get, self.t_try, self.make = RC.GetUp(), t, 0.0
            self.way = 0
        self.roll = None
        if mode == "drive":
            self.drive.reset(s)
            self.foot.reset()
            self.ride.reset()

    def step(self, s, v_cmd, w_cmd, dt, height, hold=False, request=None):
        if self.fallen:
            v_cmd, w_cmd, hold, request = 0.0, 0.0, True, None
        self.t_held = self.T_HELD if self.jam.held else max(self.t_held - dt, 0.0)
        if self.jammed is None and (self.jam.rubs or self.t_held > 0):
            v = 0.0 if self.t_held > 0 else self.V_RUB
            v_cmd, w_cmd = W.clamp(v_cmd, -v, v), w_cmd * (v > 0)
        tau = self._watch(s, v_cmd, w_cmd, dt, height, hold, request) if self.jammed is None else self._rest(s, dt)
        # (over a kerb the push of its edge looks like a jam)
        if self.mode in ("drive", "ball") and self.held is None and not self.aloft.falling and not self.fallen and self.jammed is None:
            if self.jam.look(s, self.sent, self._alpha, dt):
                self.jammed, self.busy = self.jam.side, True
                tau = self._rest(s, dt)
        else:
            self.jam.quiet()
        self.sent = tau
        if self.jammed is not None:
            self.blocked = f"{('left', 'right')[self.jammed]} wheel jammed"
        self.note = "held" if self.t_held > 0 else "wheel rubs" if self.jam.rubs else None
        if self.fallen:
            self.blocked = "fallen"
        return tau

    def _rest(self, s, dt):
        """Something is stuck between a wheel and the frame, perhaps a hand: that wheel gets no torque any more, the other one stops the robot, and it stands
        on its arms. Until reset(): somebody has to look at it first."""
        if self.stand is None:
            self.stand, self.at = [s["qF"], s["qR"]], None
        w = (s["wl"], s["wr"])[1 - self.jammed] + s["pitch_rate"]
        if self.at is None and abs(w) < 0.1:
            self.at = 0.0
        if self.at is not None:
            self.at += w * dt
        tau, down = np.zeros(4), self.mode in ("drive", "climb")
        tau[1 - self.jammed] = W.clamp(-self.HALT[0] * w - self.HALT[1] * (self.at or 0.0), -self.HALT[2], self.HALT[2])
        for i, (q, dq) in enumerate(((s["qF"], s["dF"]), (s["qR"], s["dR"]))):
            if down:                                           # both tips on the ground
                self.stand[i] += W.clamp(self.STAND - self.stand[i], -self.ARM_RATE * dt, self.ARM_RATE * dt)
            tau[2 + i] = W.clamp(self.HOLD[0] * (self.stand[i] - q) - self.HOLD[1] * dq, -60.0, 60.0)
        return tau

    def _watch(self, s, v_cmd, w_cmd, dt, height, hold, request):
        self._age_way += dt
        self._age_circle += dt
        self._age_around += dt
        self._age_rooms += dt
        self._age_climb += dt
        self.clock += dt
        s, up, down = self._reckon(s, dt), self.aloft, self.mode in ("drive", "climb")
        q = np.array([s["qF"], s["qR"]])
        # (a tip that is told to push and finds nothing runs down, until the arm hangs straight)
        tips = down and self.held is None and any(v < 0.3 and a < W.QMAX - 0.15 for v, a in zip((s["dF"], s["dR"]), q))
        up.look(s, tips, dt, self.held is not None, self.held is not None and np.abs(q - self.held).max() > 0.03, self.mode == "climb")
        lifted = up.free and not up.falling and self.mode not in (None, "getup", "weigh")
        if lifted:                                             # in somebody's hands: wheels at rest, arms as they are
            if self.held is None:
                self.held = q
            tau = np.array([-2.0 * s["wl"], -2.0 * s["wr"], *(90.0 * (self.held - q) - 6.0 * np.array([s["dF"], s["dR"]]))]).clip(-15, 15)
        else:
            if self.held is not None:
                self.held = None
                if down:
                    self.wbc.reset()
                    self._enter("drive", s)
                self.qr = list(q)
            tau = self._step(s, v_cmd, w_cmd, dt, height or FLAT, hold, request)
            if up.falling and self.mode in ("ball", "getup", "unfold", "fold"):
                p = s["pos"]
                tau[:2] = up.turn(s, p[2] - W.R - 0.015 - float((height or FLAT)(np.array([p[0]]), np.array([p[1]]))[0]), dt)
        return up.told(tau, lifted or self.mode == "ball" or down and (not tips or up.t_loose > 0), dt)

    def _step(self, s, v_cmd, w_cmd, dt, height, hold, request):
        if request == "weigh":
            self.scale = WG.Weigh(self.wbc.b)
        elif request:
            self.want = request
        self._age_smooth += dt
        fallen = abs(s["lean"]) > (0.6 if self.caught else self.LOST) or (abs(s["swing"]) > 1.35 and self.mode != "climb")
        self.fallen = not self.RISES and (self.fallen or fallen)
        if self.mode is None:
            self.wbc.reset()
            self._enter("getup" if fallen else "drive" if min(s["qF"], s["qR"]) > Q_FREE else "ball", s)
        if fallen and self.mode != "getup":
            self._enter("getup", s)
        self.dlean += min(dt / 0.010, 1.0) * ((s["lean"] - self.lean0) / dt - self.dlean)
        self.lean0 = s["lean"]
        if self.mode == "getup":
            g = self._grad(s, height)
            self.steep = math.hypot(*g) > 0.05
            self.w_away, self.caught = RC.steer(s, self.dlean, g), not self.steep
            if self.fallen and not self.steep:                 # it lies still, arms as they are
                return np.array([-2.0 * s["wl"], -2.0 * s["wr"], -6.0 * s["dF"], -6.0 * s["dR"]]).clip(-20, 20)
            if self.rooms is None:
                self.blocked, self.gentle = None if self.steep or self.arms_free else "no room for the arms", self.around > self.WIDE
            else:
                self.blocked = self._rescue(s, dt)
            if self.blocked:                                   # it lies still
                return np.array([-2.0 * s["wl"], -2.0 * s["wr"], -6.0 * s["dF"], -6.0 * s["dR"]]).clip(-20, 20)
            if self.make > 0 and abs(s["lean"]) > RC.LEAN:
                return self.get.aside(s, dt, self.way)
            # Select direction from the two diagonal corridors before the near-vertical
            # pass. Never clear a veto. Ordinary rescue stays intact outside this test.
            if not hasattr(self.get, "lift_sign") and self.get.t == 0.0:
                self.get.lift_sign = 0
                if self.rooms is not None and not self.steep and s["mast"] < .005 and max(s["qF"], s["qR"]) < .1 and abs(s["lean"]) > 1. and abs(s["swing"]) > 2.8:
                    side = math.copysign(math.pi / 4., -s["lean"])
                    a, b = self._reach(s["yaw"] + side), self._reach(s["yaw"] + math.pi - side)
                    if max(a, b) >= self.WIDE:
                        self.get.lift_sign = -1 if a > b else 1
            tau, ok = self.get.step(s, dt, g, self.w_away if self.steep and abs(s["v"]) > RC.V_STEER else None, -self.way or 1, self.gentle)
            side = abs(g[1] * math.cos(s["yaw"]) - g[0] * math.sin(s["yaw"]))
            if math.hypot(*g) > 0.05 and side < ACROSS and abs(s["swing"]) < self.CATCH[0] and abs(s["lean"]) < self.CATCH[1]:
                self.want = "unfold"                           # it would roll away: arms down at once, rolling or not; they and the wheels brake it
                self._enter("unfold", s)
            elif ok:
                self._enter("ball", s)
            return tau
        if self.mode == "ball" and self.scale and abs(s["swing"]) < 0.05 and abs(s["pitch_rate"]) < 0.1 and abs(s["v"]) < 0.03:
            self._enter("weigh", s)
        # folded, only the hanging body holds the robot, on 4 deg along its heading at most: it folds only where it cannot start to roll, and a ball that comes
        # onto such a slope turns across it and stands up
        if self.mode in ("ball", "fold", "unfold") or self.want == "fold":
            gx, gy = self._grad(s, height)
            self.steep = math.hypot(gx, gy) > 0.05
            self.w_away = RC.steer(s, self.dlean, (gx, gy)) if min(s["qF"], s["qR"]) < 3.0 else 0.0
            self.along = gx * math.cos(s["yaw"]) + gy * math.sin(s["yaw"])
            along = abs(self.along)
            side = abs(gy * math.cos(s["yaw"]) - gx * math.sin(s["yaw"]))      # (lying across more than it can stand on: getting up starts with a turn)
            if self.mode == "ball" and (along > 0.08 or (along > 0.03 or side > ACROSS) and self.want == "unfold" and not self.scale):
                self._enter("getup", s)
                self.want = "unfold"
            elif self.mode == "ball" and self.want == "unfold" and not self.scale and self.arms_free:
                self._enter("unfold", s)
            elif self.mode == "drive" and self.want == "fold" and abs(s["v"]) < 0.1 and s.get("mast", 0.0) < 0.003:
                self.k_fold = (self.k_fold + 1) % 50
                if self.k_fold == 1 and self.arms_free and self._level(s, height):
                    self._enter("fold", s)
        if self.mode == "drive" and not self.caught and abs(s["lean"]) > self.BRAKE[1]:
            self._enter("unfold", s)                           # (the arms stay out, the wheels hold the body upright until it swings back)
        if self.mode in ("ball", "unfold", "fold", "weigh"):
            return self._arms_free(s, v_cmd, w_cmd, dt)
        if self.retreat:                                       # it got stuck on an edge: back, then once more
            x, go = self.retreat
            if v_cmd * go <= 0 or hold or abs(s["way"] - x) > C.Climber.BACK or self._room(-go) < self.ROOM:
                self.retreat = None
            else:
                v_cmd, w_cmd = -0.2 * go, 0.0
        self.short = self.short if self.short * v_cmd > 0 and not hold and self._room(-self.short) < self.LEAST else 0
        if self.short:                                         # it would have to back up and has no room
            v_cmd = 0.0
        tau = self._climb(s, 0.0 if hold else v_cmd, dt, height) if self.mode == "climb" else self._drive(s, v_cmd, w_cmd, dt, height, hold)
        self.blocked = "no room behind" if self.short else self.blocked
        return tau

    def _room(self, d):
        """m free ahead (d 1) or behind (-1)."""
        return self.free[0 if d > 0 else 1]

    @staticmethod
    def _level(s, height):
        """Nowhere within 5 m, as far as the map reaches, does the ground fall by more than 2 deg over a metre, nor does it rise so here."""
        a, r = np.arange(16)[:, None] * math.pi / 8, np.arange(-0.5, 5.01, 0.25)[None, :]
        h = height(s["pos"][0] + r * np.cos(a), s["pos"][1] + r * np.sin(a))
        fall = h[:, :-4] - h[:, 4:]                            # (metre by metre away from the robot, all around)
        return bool(fall.max() < SAFE)

    @staticmethod
    def _grad(s, height, a=0.3):
        """Slope of the ground over 2 a (m) around the robot."""
        x, y = s["pos"][:2]
        h = height(np.array([x + a, x - a, x, x]), np.array([y, y, y + a, y - a]))
        return float(h[0] - h[1]) / (2 * a), float(h[2] - h[3]) / (2 * a)

    def _paving(self, way=0.0):
        """Speed limit (m/s) on rough paving, way (m) after the last call: as fast as its highest edge allows, all the way."""
        foot = self.foot
        if way:
            self.paved = 1.0 if foot.joints else max(self.paved - way, 0.0)
            if foot.joints >= (1 if self.rough else self.N_PAVED):
                self.rough, self.edge = self.M_PAVED, foot.edge
            else:
                self.rough = max(self.rough - way, 0.0)
            foot.paved = self.rough > 0
        return min(float(RD.v_edge(self.edge, foot.gate, RD.ROW)) if self.rough else 9.0, self.V_KNOWN if self.smooth else self.V_OWN)

    def allowed(self, s, v, dt, height):
        """The speed (m/s) it would go at in this place when told to go at v, for a simulation without forces, every 20 ms: the same laws as in step(), but for the
        slowing down when it rocks. s needs pos, yaw, v, qF, qR; height: the map the robot has, with its noise, not the true ground."""
        d = 1 if v >= 0 else -1
        self._age_smooth += dt
        self.foot.gate = self.ride.gate = RD.GATE_KNOWN if self.smooth else RD.GATE
        self.foot.k = self.ride.k = 0
        self.foot.look(s, height, d)
        self.ride.look(s, height, v)
        self.ride.k = 5
        self.ride.look(s, height, v)
        lim = min(W.V_TOP, self.ride.v_near, self.ride.v_far, self._paving(max(abs(s["v"]) * dt, 1e-9)))
        return W.clamp(v, -min(lim, self._back()), lim)

    # ---------------------------------------------------------------- arms on the ground
    def _drive(self, s, v_cmd, w_cmd, dt, height, hold):
        dr, foot = self.drive, self.foot
        foot.most = self.climb_to + self.READ
        d = 1 if (v_cmd if abs(v_cmd) > 0.01 else dr.v) >= 0 else -1
        foot.fast = abs(s["v"]) > max(abs(dr.v), 0.2) + foot.OVER          # (down a short flank: without the front tip it can hardly brake)
        foot.gate = self.ride.gate = RD.GATE_KNOWN if self.smooth else RD.GATE
        # (it hovers, or it is to stop: then the tip has to come down, also where the map shows an edge that may be none)
        foot.high = self.swift and d > 0 and (self.wbc.hovering or v_cmd < 0.5 * s["v"])
        foot.look(s, height, d)
        no = max(foot.wall - 0.30 - self.KEEP, 0.0) if foot.sure > 0.5 else 9.0            # m to the place where it stops before what it may not climb
        no = min(no, max(self.ride.askew - 0.15, 0.0))
        v_go = v_cmd * d
        if v_go > 0:
            v_cmd = d * min(v_go, math.sqrt(2 * 1.0 * no))
        if v_go > abs(v_cmd) and foot.wall > 0.6:              # to brake it needs its tips on the ground
            foot.up = [False, False]
        back = foot.dist is not None and d < 0 and v_cmd < -0.01 and foot.dist < 0.55      # it climbs front first only
        shut = foot.sure > 0.5 and foot.wall < (0.3 if foot.dist is None else foot.dist) + 0.3        # the next edge is that one
        if foot.dist is not None and not hold and v_cmd * d > 0.01 and not shut:
            # arrive slowly at an edge that has to be climbed, then hand over
            near, skew = foot.dist - 0.30, foot.edge_yaw
            v_cmd = d * min(abs(v_cmd), math.sqrt(0.2 ** 2 + 2 * 1.0 * max(near - 0.25, 0.0)))
            if near < 0.6:                                     # square to it
                w_cmd = W.clamp(2.5 * skew, -0.6, 0.6)
            if near < 0.25 and (abs(skew) > 0.03 or d < 0):
                v_cmd = 0.0
            elif near < 0.25:
                self._enter("climb", s)
                self.climb.start(s, d, foot.edge_yaw)
                return self._climb(s, v_cmd, dt, height)
        elif foot.low is not None and not shut and not hold and abs(v_cmd) > 0.01 and foot.low < 0.45:
            skew = foot.edge_yaw                               # a low edge is rolled over, but square to it as well
            if abs(skew) > 0.06:
                w_cmd = W.clamp(2.5 * skew, -0.8, 0.8)
                v_cmd = d * min(abs(v_cmd), max(foot.low - 0.05, 0.0))
        m = self.wbc.b.M + self.wbc.b.Iw / W.R ** 2             # (the wheels spin up, too)
        if foot.feel(s, dr.v if abs(dr.slope) < 0.15 and not hold else 0.0, float(sum(self.wbc.tw)) / W.R, m, self.wbc.touch, dt):
            dr.v = 0.0                                         # it stands, whatever the wheels say
        lift = foot.lifts(s, -0.9 * dr.slope) if abs(s["v"]) > 0.03 or abs(v_cmd) > 0.03 else [None, None]
        for k, q in enumerate(("qF", "qR")):                   # back from an unseen edge until the tip is free of it: pressed against it, it cannot rise
            if foot.felt[k] and lift[k] is not None and s[q] - lift[k] > 0.05:
                v_cmd = -0.15 * (1 - 2 * k) if self._room(2 * k - 1) > self.ROOM else 0.0
        self.busy = bool(self.retreat) or any(f > 0 and x is not None for f, x in zip(foot.felt, lift))      # (above, nobody takes the pause for a wedged robot)
        self.ride.look(s, height, v_cmd if abs(v_cmd) > 0.01 else dr.v)
        push = self.ride.feel(s, dt, None if self.caught else self.P_AWAY)
        self.wbc.roll_acc = self.ride.acc
        lim = self.ride.limit()
        self.blocked = "not passable" if v_go > 0 and no < 0.04 else "side slope" if self.ride.wall and v_cmd * d > 0.01 else "edge behind" if back else None
        if self.want == "fold" and abs(s["v"]) < 0.1:
            self.blocked = "slope"
        if foot.stop * v_cmd > 0:                              # it felt an edge it cannot see and did not get over it
            self.blocked, v_cmd = "unseen edge", 0.0
        lim = min(lim, self._paving(abs(s["v"]) * dt))
        v_cmd = W.clamp(v_cmd, -min(lim, self._back()), lim)
        # (only a tip that stands measures the slope: otherwise the pitch would follow its own error)
        # (with one tip lifted the other one stands only while it carries: the body may just be going over the lifted one)
        touch, f = self.wbc.touch, self.wbc.f
        slope = dr.slope_from_tips(s, dt, (lift[0] is None and touch[0] and not self.wbc.hovering and s["dF"] < 0.9 and (lift[1] is None or f[2] > 5.0),
                                           lift[1] is None and touch[1] and s["dR"] < 0.9 and (lift[0] is None or f[4] > 5.0)))
        r = dr.update(s, v_cmd, w_cmd, dt, hold)
        r.alpha, r.th, r.tip_alpha, r.lift = slope, -0.9 * slope, [slope, slope], lift
        r.damp, r.coast, r.floor = push, self.ride.out, foot.floor
        self._alpha = slope
        # (0.4 s longer than needed, and not for what bumps do to the heading: the tip must not hop)
        self.turning = 0.4 if abs(r.w) > 0.12 or self.turning and abs(s["w"]) > 0.25 else max(self.turning - dt, 0.0)
        if self.turning:
            r.hover = HOVER * (1 + min(abs(s["w"]), 6.0) / 4)  # (touching the ground sideways at 2 m/s hurts)
        self.swift = (0.22 if self.swift else 0.28) < abs(r.v) < 2.5        # (at 4 m/s it needs both tips to stay upright)
        if self.swift and r.hover is None:                     # an edge it does not see hits the front tip with 460 N (12 mm) at 0.5 m/s: it comes down to brake
            r.hover = HOVER
        if lift[1] is not None and abs(r.v) < 0.6:             # with the rear tip in the air the body hangs: nothing holds against the front one
            r.hover, r.n0 = HOVER, 2.0
        if r.hover is not None:                                # (over what lies there, if that is more than the slope)
            r.hover += max(foot.under[0] - W.tip_xz(s["qF"], True)[0] * math.tan(slope) - 0.006, 0.0)
        if self.turning:                                       # the front tip's wheels do not roll sideways: no more load than needed
            r.n0 = 2.0
        if not self.caught:                                    # still rolling down a slope after a fall, on its arms again: it brakes and balances
            g = self._grad(s, height)
            calm = abs(s["v"]) < 0.3 and abs(s["lean"]) < 0.3 and abs(self.dlean) < 0.6
            self.t_calm = self.t_calm + dt if calm else 0.0
            self.caught = self.t_calm > 0.2
            r.yaw, r.w, r.aw, r.hover = None, 0.0, 0.0, None                  # (steering as well: the tips and it work against each other)
            dr.yaw, dr.w = s["yaw"], 0.0
            slope = dr.slope = math.atan(g[0] * math.cos(s["yaw"]) + g[1] * math.sin(s["yaw"]))
            r.coast, r.alpha, r.th, r.tip_alpha, r.lift = r.coast and self.COAST, slope, -0.9 * slope, [slope, slope], [None, None]
        self.wbc.brake = not self.caught
        return self.wbc.step(s, r, dt)

    def _flat(self, s, d, height):
        """Is the ground flat as far as the tip on that side gets when it backs up (d = -1: backwards)? What stands there only the caller knows:
        busy and retreat say that it is about to happen, v_cmd = 0 stops it."""
        a = d * np.arange(0.04, 0.56 + C.Climber.BACK + 0.1, 0.03)
        z = height(s["pos"][0] + a * math.cos(s["yaw"]), s["pos"][1] + a * math.sin(s["yaw"]))
        return bool(np.abs(z[2:] - z[:-2]).max() < 0.035)

    def _climb(self, s, v_cmd, dt, height):
        c = self.climb
        f = self.wbc.f
        self.wbc.roll_acc = 0.0
        c.f_wheel = float(f[0] + f[1] + f[6] + f[7]) / (self.wbc.b.M * W.G)
        c.touch = self.wbc.touch
        r = c.update(s, v_cmd, dt, height)
        self._alpha = r.alpha
        self.busy = bool(self.retreat) or c.gap or not (c.on[0] and c.on[1])
        self.blocked = c.why if c.blocked else None
        tau = self.wbc.step(s, r, dt)
        if c.again:
            go = 1 if v_cmd > 0 else -1
            flat = self._flat(s, -go, height)
            self.retreat = (s["way"], go) if flat and self._room(-go) > self.LEAST else None
            self.short = go if flat and not self.retreat else 0
        if c.clear(s, dt) and not self._edge(s, height, c.d):
            self._enter("drive", s)
            self.drive.slope = self.drive.slope_ahead(s)       # (the pitch still says nothing about the ground)
        return tau

    def _edge(self, s, height, d):
        """Would driving hand over to the climber again at once? (On a noisy map the two judge an edge of 30 mm differently.)"""
        self.foot.look(s, height, d)
        return self.foot.dist is not None and self.foot.dist < 0.65

    def _rescue(self, s, dt):
        """Which way to get up beside something. Where that failed it first makes room: rolls away from what it lies against. Says why it lies still."""
        if self.steep:
            return None
        if self.clock - self.t_try > self.T_TRY and abs(s["lean"]) > RC.LEAN:
            self.tries, self.t_try, self.make = self.tries + 1, self.clock, 0.0
            self.way = 0
        if self.tries > self.TRIES:
            return "stuck, needs help"
        if self.way == 0:
            a, b = (self._reach(s["yaw"] + x) for x in (0.0, math.pi))
            A, B = (min(self._reach(s["yaw"] + x + y) for y in (-0.8, -0.4, 0.0, 0.4, 0.8)) for x in (0.0, math.pi))
            self.gentle = max(A, B) > self.WIDE
            self.way = (1 if A > B else -1) if self.gentle else 1 if a > b else -1
            self.make = 2.5 if self.tries > 1 and max(a, b) > self.NEED else 0.0
        self.make = max(self.make - dt, 0.0)
        return "no room to get up" if max(self.rooms) < self.NEED else None

    def _roll_out(self, s, dt):
        """Upright, arms in, something in their way: (speed, turn rate) to the side where there is most room."""
        if self.roll is None:
            r = self.rooms
            if r is None or max(r) < self.NEED:
                return 0.0, 0.0
            a = np.arange(len(r)) * 2 * math.pi / len(r)
            turn = np.abs(np.arctan(np.tan(a - s["yaw"])))     # (it rolls forwards or backwards)
            k = int(np.argmax(np.minimum(r, 1.2) - 0.25 * turn - 9.0 * (r < self.NEED)))
            self.roll = [a[k], self.gone[2].copy()]
        a, start = self.roll
        e = math.atan(math.tan(a - s["yaw"]))
        go = 1.0 if math.cos(a - s["yaw"]) > 0 else -1.0
        far = np.linalg.norm(self.gone[2] - start)
        if self._reach(a) is None or self._reach(a) < 0.05 or far > self.FAR:
            self.roll = None if far > 0.1 and far < self.FAR else self.roll
            return 0.0, 0.0
        return (go * self.OUT if abs(e) < 0.15 or far > 0.05 and abs(e) < 0.4 else 0.0), W.clamp(2.0 * e, -0.6, 0.6)

    # ---------------------------------------------------------------- arms off the ground
    def _arms_free(self, s, v_cmd, w_cmd, dt):
        """The body hangs between the wheels; they keep it upright and still."""
        r, c = (self.FAST if self.steep and self.mode == "unfold" else self.ARM_RATE) * dt, W.clamp
        moves = self.mode in ("unfold", "fold") or self.mode == "ball" and self.want == "unfold" and not self.scale
        self.blocked = "no room for the arms" if moves and not self.arms_free and not self.steep else None
        r, turn = 0.0 if self.blocked else r, 0.0
        if self.blocked and self.mode == "unfold" and self.rooms is not None and max(s["qF"], s["qR"]) < 0.3:
            self._enter("ball", s)                             # (it rolled on a little)
        self.t_shut = self.t_shut + dt if self.blocked and self.mode == "unfold" else 0.0
        if self.t_shut > 1.5 and self.rooms is not None:       # back in the way they came: where they just were nobody stands
            self._enter("fold", s)
            self.want = "unfold"
        if self.mode == "fold" and self.want == "unfold":
            self.blocked, r = None, self.ARM_RATE * dt
        if self.blocked and self.mode == "ball" and self.rooms is not None:
            v_cmd, turn = self._roll_out(s, dt)
            self.blocked = None if v_cmd or turn else self.blocked
        down = W.STOW + math.asin(c((W.R - W.TR) / W.L, 0, 0.97))
        touch = [down, down]
        f, b = self.qr
        if self.mode == "unfold":
            f, b = AM.order(c(touch[0], f - r, f + r), c(touch[1], b - r, b + r), s["qF"], s["qR"], s.get("mast", 0.0))
            # there, or held up by ground that is higher than under the wheels
            held = min(s["qF"], s["qR"]) > 2.4 and max(abs(f - s["qF"]), abs(b - s["qR"])) > 0.06 and max(abs(s["dF"]), abs(s["dR"])) < 0.2
            self.t_held = self.t_held + dt if held else 0.0
            there = abs(s["qF"] - touch[0]) < 0.08 and abs(s["qR"] - touch[1]) < 0.08 or self.t_held > 0.3
            if there and (self.caught or not self.steep or abs(s["lean"]) < self.BRAKE[0]):
                self._enter("drive", s)
        else:
            f, b = AM.order(c(0.0, f - r, f + r), c(0.0, b - r, b + r), s["qF"], s["qR"], s.get("mast", 0.0))
            if self.mode == "fold" and max(s["qF"], s["qR"]) < 0.06:
                self._enter("ball", s)
        self.qr = [f, b]
        v = 0.5 * (s["wl"] + s["wr"]) * W.R
        vref = c(v_cmd, -self.V_BALL, self.V_BALL) if self.mode == "ball" else 0.0
        T = c(9.0 * s["swing"] + 1.6 * s["pitch_rate"] - 6.0 * v, -9, 9)
        if self.steep and self.mode == "unfold":               # (rolling away: the arms need an upright body, whatever that does to the speed)
            T = c(RC.KP * s["swing"] + RC.KD * s["pitch_rate"], -RC.TB, RC.TB)
        if self.mode == "ball":                                # standing: the body leans against the slope
            pg = W.G * max(self.wbc.b.p1_folded - self.up * self.wbc.b.M, 0.3)
            ref = c(0.25 * v / W.R - math.asin(c(self.wbc.b.M * W.G * W.R * self.along / pg, -0.8, 0.8)), -0.9, 0.9)
            T = c(9.0 * (s["swing"] - ref) + 1.6 * s["pitch_rate"] - pg * math.sin(ref), -9, 9)
        up, dn = 0.15 * dt, 0.35 * dt
        self.vb += c(vref - self.vb, -dn if self.vb > 0 else -up, dn if self.vb < 0 else up)
        if abs(self.vb) > 0.01:                                # rolling: the hanging body is all the wheels can push against
            hang = 0.75 * W.G * max(self.wbc.b.p1_folded - self.up * self.wbc.b.M, 0.3)
            acc = math.copysign(0.15, vref - self.vb) if abs(vref - self.vb) > 0.01 else 0.0
            T = c(1.9 * math.tanh(self.vb / 0.05) + 0.5 * self.wbc.b.M * W.R * acc + 6.0 * (self.vb - v), -0.5 * hang, 0.5 * hang) + 0.8 * s["pitch_rate"]
        Td = c(8.0 * (turn - s["w"]), -7, 7)
        if self.steep and self.mode == "unfold":
            Td = c(RC.KW * (self.w_away - s["w"]), -RC.TB, RC.TB)
        if self.mode == "weigh":
            T, done = self.scale.step(s, dt)
            T *= 0.5
            if done:
                w, self.scale = self.scale, None
                if w.up is not None:
                    self.body(w.mass or self.wbc.b.M, w.up)
                self._enter("ball", s)
        tau = [T - Td, T + Td]
        g = W.G * self.wbc.b.arm_g
        for q, qd, ref in ((s["qF"], s["dF"], f), (s["qR"], s["dR"], b)):
            tau.append(c(90.0 * (ref - q) - 6.0 * qd - g * math.cos(W.STOW - q), -40, 40))
            if self.steep and self.mode == "unfold" and abs(q - down) < 0.35:      # over to the other side: while the raised tyre comes down, both tips push
                x, a = -s["lean"] * math.copysign(1.0, self.dlean), W.STOW - q
                if 0.02 < x < 0.6 and abs(self.dlean) > 0.5:
                    tau[-1] = W.L * math.cos(a) * min(self.P_AWAY, 150.0 * abs(self.dlean)) - 3.0 * qd - g * math.cos(a) - 200.0 * max(q - down - 0.25, 0.0)
        return np.array(tau)
