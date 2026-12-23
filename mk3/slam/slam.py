"""Loop closure and correction of the whole way.   slam.py <keyframes.npz from odom.py kf=0.4> <out.npz> [name=value ...]
The pieces come one after the other as on the robot. For each new one: where in the older map does it fit (loops.fit), confirmed by registration (loops.register), then
  1. it must fit well by itself (SCORE, SHARE, AGAINST),
  2. no other place within reach may fit nearly as well (LEAD),
  3. a second loop, from the piece before or after or near it, must tell the same story; until then it waits and nothing is moved.
Where the track was cut (`gap`: carried, or lost), no piece holds points from both sides, nothing is concluded from the odometry across the cut, and the two sides are joined only by JOIN loops that tell the same story, JOIN - 1 more than tell another one,
after at least one whole piece (10 m) of way. If it is known how far it can have got at most since the last sound moment (LIO.anew: 2 m/s times the time), only places within that reach count, and after a short
lift (reach up to NEAR) 4 m of way are enough: a street that looks alike elsewhere is then out of the question. And one loop is enough if it says what the odometry had guessed across the cut (GUESS): with the LiDAR
open it often did not lose its way in the hands at all, but by itself it cannot know that. The guess is not used to search: only the best of all places within reach is held against it, or it would find what it wants to find.
Then all poses are balanced again (gtsam), and every loop that afterwards does not sit in its place is thrown out again.
Options: worse = 0.01, 0.03: the odometry made worse on purpose by that share of the way, with heading to match; seed; cut = a, carry = b: between way a and a + b (m) the robot is
carried and sees nothing; known = 1: it noticed that (then it looks everywhere until it has found itself), 0: it believes it stood still; loops = 0: none; bound = 0: does not use how far it can have got."""
import math
import sys

import gtsam
import numpy as np

import loops as L

SCORE, SHARE, AGAINST, LEAD, RIVALS, APART = 0.70, 0.70, 0.12, 0.10, 6, 12.0    # tuned on the tuning drives only
CROSS = 0.78                                                       # instead of SCORE when it looks across a cut, without knowing the direction (tuning: 146 of 153 right ones stay, the 8 wrong ones go)
OLD = 25.0                                                         # m of way that must lie between
LATE = 1.0                                                         # s: keyframes are handed over so much later, because a jump is noticed only after some scans; what came in between is thrown away
JOIN = 3                                                           # loops that must agree before two sides of a cut are joined
GUESS = 0.3, 0.01, 3.0, 0.3                                        # m + share of the way, deg + deg per root metre
NEAR = 8.0                                                         # m
REACH = (1.5, 0.05, 10.0, 0.8)                                     # looked for within 1.5 m + 5 % of the way between, 10 deg + 0.8 deg per root metre: always, the robot does not know how good its odometry is


def heading(T):
    return math.atan2(T[1, 0], T[0, 0])


def turn(a):
    T = np.eye(4)
    T[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return T


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def worsen(T, rate, seed):
    """Odometry made worse: a constant error fixed to the body (share `rate` of the way, any direction, a third of it upwards) and a walk of the heading of 10 * rate deg per root metre."""
    r, out = np.random.default_rng((seed, 99)), [T[0]]
    a = r.uniform(0, 2 * math.pi)
    b = rate * np.array([math.cos(a), math.sin(a), r.uniform(-0.33, 0.33)])
    for A, B in zip(T, T[1:]):
        D = L.inv(A) @ B
        ds = np.linalg.norm(D[:3, 3])
        D[:3, 3] += b * ds * (np.sign(D[0, 3]) or 1)
        W = out[-1] @ D
        h = turn(math.radians(10 * rate) * math.sqrt(ds) * r.normal())
        W[:3, :3] = h[:3, :3] @ W[:3, :3]
        out.append(W)
    return np.array(out)


class Graph:
    """All keyframes, held together by the odometry, by the vertical the filter knows, and by the loops."""

    def __init__(self):
        self.odo, self.T, self.loops, self.gaps = [], [], [], []

    def add(self, T):
        """New keyframe, pose T of the odometry. The corrected pose goes on from the last corrected one."""
        self.odo.append(T)
        self.T.append(T if len(self.odo) == 1 else self.T[-1] @ L.inv(self.odo[-2]) @ T)

    def balance(self):
        g, v, rad = gtsam.NonlinearFactorGraph(), gtsam.Values(), math.radians
        S = lambda r, h, t: gtsam.noiseModel.Diagonal.Sigmas(np.array([r, r, h, t, t, t]))  # noqa: E731
        g.add(gtsam.PriorFactorPose3(0, gtsam.Pose3(self.odo[0]), S(1e-3, 1e-4, 1e-4)))
        up = gtsam.noiseModel.Isotropic.Sigma(2, rad(0.3))
        for i, T in enumerate(self.T):
            v.insert(i, gtsam.Pose3(T))
            g.add(gtsam.AttitudeFactorPose3(i, gtsam.Unit3(0, 0, 1), up, gtsam.Unit3(*self.odo[i][2, :3])))
            if i:
                D = L.inv(self.odo[i - 1]) @ self.odo[i]
                q = math.sqrt(np.linalg.norm(D[:3, 3]) + 0.02)
                g.add(gtsam.BetweenFactorPose3(i - 1, i, gtsam.Pose3(D), S(rad(0.1), rad(0.15) * q, 0.02 * q) if i not in self.gaps else S(rad(1), 3.0, 100.0)))
        for lp in self.loops:
            g.add(gtsam.BetweenFactorPose3(lp["t"], lp["q"], gtsam.Pose3(lp["D"]), S(rad(0.5), rad(0.3), 0.04)))
        r = gtsam.LevenbergMarquardtOptimizer(g, v).optimize()
        return [r.atPose3(i).matrix() for i in range(len(self.T))]

    def part(self, k):
        return sum(k >= g for g in self.gaps)

    def joined(self, a, b):
        """Is anything known about how keyframes a and b lie to each other? Not over a gap, unless a loop leads across."""
        part, have, more = self.part, {self.part(a)}, True
        while more:
            more = {y for lp in self.loops for x, y in ((part(lp["t"]), part(lp["q"])), (part(lp["q"]), part(lp["t"]))) if x in have} - have
            have |= more
        return part(b) in have

    def close(self, new):
        """Takes loops in and balances; loops that then do not sit in their place are thrown out, worst first. Returns those that stayed out."""
        for lp in new:                                             # the first one across a gap: what lies behind the gap is laid there as a whole, for the balancing would not find that by itself
            if not self.joined(lp["t"], lp["q"]):
                own = [k for k in range(len(self.T)) if self.joined(lp["q"], k)]
                A = self.T[lp["t"]] @ lp["D"] @ L.inv(self.T[lp["q"]])
                for k in own:
                    self.T[k] = A @ self.T[k]
            self.loops.append(lp)
        out = []
        while self.loops:
            T = self.balance()
            e = [np.linalg.norm((L.inv(T[lp["t"]]) @ T[lp["q"]] @ L.inv(lp["D"]))[:3, 3]) for lp in self.loops]
            k = int(np.argmax(e))
            if e[k] < 0.25:
                self.T = T
                break
            out.append(self.loops.pop(k))
        return out


def same_story(a, b, G):
    """Do two loops agree? The way round over both of them and the odometry between must close. Only neighbours can say so: over a long way the odometry would forgive too much."""
    w = abs(a["wq"] - b["wq"]) + abs(a["wt"] - b["wt"])
    if w > 60 or G.part(a["q"]) != G.part(b["q"]) or G.part(a["t"]) != G.part(b["t"]):
        return False
    E = a["D"] @ L.inv(G.odo[a["q"]]) @ G.odo[b["q"]] @ L.inv(b["D"]) @ L.inv(G.odo[b["t"]]) @ G.odo[a["t"]]
    return np.linalg.norm(E[:3, 3]) < 0.15 + 0.03 * w and abs(heading(E)) < math.radians(2 + 0.6 * math.sqrt(w))


def look(q, old, place, reach, can=lambda t, A: True):
    """The best place of piece q on the pieces `old`. place(t): level pose of an old piece in the map. reach(t): where to look on it (as in loops.fit), None: everywhere, False: not at all.
    can(t, A): is it possible at all that q stands there, at A, in the map of t? Returns None if nothing fits at all, else the loop with all its marks; ok: it has passed the single test."""
    found = []
    for t in old:
        near = reach(t)
        if near is False:
            continue
        for f in L.fit(q, t, near, best=3):
            A = place(t) @ turn(f[3])
            A[:3, 3] = (place(t) @ [f[1], f[2], 0, 1])[:3]
            if can(t, A):
                found.append((f[0], t, f, A))                      # A: where q would then stand in the map
    found.sort(key=lambda z: -z[0])
    other = lambda A, B, d, h: np.linalg.norm((A - B)[:2, 3]) > d or abs(wrap(heading(A) - heading(B))) > math.radians(h)  # noqa: E731
    some, tried = [], []
    for x in found:                                                # the best places that are not the same place
        if len(some) < RIVALS and all(other(x[3], y[3], 1.0, 15) for y in some):
            some.append(x)
    for _, t, f, _ in some:                                        # all of them registered, so that the fine detail decides
        m = L.register(q, t, f[1], f[2], f[3])
        if m is not None and can(t, place(t) @ m[0]):
            tried.append((m[2] * m[3], t, m, place(t) @ m[0]))
    if not tried:
        return None
    tried.sort(key=lambda z: -z[0])
    w, t, m, B = tried[0]
    lead = w - max([x[0] for x in tried if other(x[3], B, 0.7, 10)], default=0.0)
    return loop(q, t, m, lead)


def loop(q, t, m, lead):
    s, share, against = m[2], m[3], m[5] / max(m[4], 1)
    return dict(t=t.key, q=q.key, wt=t.at, wq=q.at, D=L.inv(t.B) @ m[0] @ q.B, s=s, share=share, against=against, lead=lead, ok=np.linalg.norm(m[0][:2, 3]) < APART and s > SCORE and share > SHARE and against < AGAINST and lead > LEAD)


class Slam:
    """The keyframes come in one by one, as on the robot. G.T: the balanced poses."""

    def __init__(self, loops=True):
        self.taken = []
        self.G, self.X, self.way, self.P, self.wait, self.log, self.events, self.loops, self.next, self.first = Graph(), [], [], [], [], [], [], loops, L.PIECE / 2, 0
        self.early, self.reach = [], {}

    def gap(self, sound=None, far=math.inf):
        """The track was cut: the next keyframe has nothing to do with the last one. It looks for itself everywhere until it is joined again: already with the first 1.5, 3, 4.5, 6 and 8 m of way, and first of all it
        may be where it was a moment ago (a fall, a hard kerb), so the way up to the cut becomes a piece too, laid about the last place before the cut.
        sound: number of the last keyframe at which everything was right, far: how many metres it can have got away from there until the next keyframe (LIO.anew); left out: unknown."""
        k = [i for i in range(self.first, len(self.X)) if self.way[i] >= self.way[-1] - L.PIECE]
        if len(k) > 5:
            self.P.append(self._piece(k, len(k) - 1))
        self.G.gaps.append(len(self.X))
        self.first, self.next, self.early = len(self.X), self.way[-1] + L.PIECE / 2, [1.5, 3.0, 4.5, 6.0, 8.0]
        if sound is not None and math.isfinite(far):
            self.reach[len(self.G.gaps)] = min(sound, len(self.X) - 1), far        # by the number of the new part

    def _piece(self, k, m):
        q = L.Piece([self.G.odo[i] for i in k], [self.X[i] for i in k], m, float(self.way[k[m]]))
        q.key = int(k[m])
        return q

    def add(self, T, x):
        """Keyframe: pose of the odometry, points in the body frame. True: loops were taken, the poses have changed."""
        self.way.append(self.way[-1] + np.linalg.norm(T[:3, 3] - self.G.odo[-1][:3, 3]) * (len(self.X) not in self.G.gaps) if self.X else 0.0)
        self.G.add(T)
        self.X.append(x)
        moved, w = False, np.array(self.way[self.first:])
        if self.loops and self.early and w[-1] - w[0] >= self.early[0]:
            self.early.pop(0)
            if len(w) > 5:
                moved |= self.seek(self._piece(np.arange(self.first, len(self.X)), len(w) // 2))
        while self.loops and w[-1] >= self.next + L.PIECE / 2:
            k = np.flatnonzero(np.abs(w - self.next) <= L.PIECE / 2)
            if len(k) > 5:
                self.P.append(self._piece(k + self.first, int(np.argmin(np.abs(w[k] - self.next)))))
                moved |= self.seek(self.P[-1])
            self.next += L.STEP
        return moved

    def _witness(self, q, lp):
        """Across a cut: is there one loop at the place found (lp) that says what IMU, wheels and scans had guessed across the cut? G.T goes on with that guess, which knows nothing of any loop. Tried with lp itself and with
        the three last pieces before the cut that lie there, because the guess is good for a short way only. If it says the same within half as much, a smaller share is enough: a piece that drives on into new ground
        shares little with the old one."""
        G = self.G
        if G.part(q.key) not in self.reach:                        # switched off, or put down somewhere: there is no guess
            return None
        at = next(t for t in self.P if t.key == lp["t"])
        A = L.flat(G.T[at.key]) @ at.B @ lp["D"] @ L.inv(q.B)
        for t in [at] + [t for t in self.P if t is not at and q.at - t.at < 30 and not G.joined(t.key, q.key) and np.linalg.norm((G.T[t.key] - A)[:2, 3]) < 9][:-4:-1]:
            x = lp
            if t is not at:
                M = L.inv(L.flat(G.T[t.key])) @ A
                m = L.register(q, t, M[0, 3], M[1, 3], heading(M))
                if m is None:
                    continue
                x = loop(q, t, m, lp["lead"])
            w = abs(x["wq"] - x["wt"])
            E = L.inv(G.T[x["t"]]) @ G.T[x["q"]] @ L.inv(x["D"])
            far = max(np.linalg.norm(E[:3, 3]) / (GUESS[0] + GUESS[1] * w), abs(heading(E)) / math.radians(GUESS[2] + GUESS[3] * math.sqrt(w)))
            if w < 60 and x["s"] > CROSS and x["against"] < AGAINST and x["lead"] > LEAD and (x["share"] > SHARE and far < 1 or x["share"] > 0.6 and far < 0.5):
                return x
        return None

    def seek(self, q):
        G = self.G

        def reach(t):
            if not G.joined(t.key, q.key):
                return None
            D, w = L.inv(L.flat(G.T[t.key])) @ L.flat(G.T[q.key]), q.at - t.at
            r = REACH[0] + REACH[1] * w
            if np.linalg.norm(D[:2, 3]) > r + 9.0:                 # they would hardly overlap
                return False
            return D[0, 3], D[1, 3], heading(D), r, math.radians(REACH[2] + REACH[3] * math.sqrt(w))
        lp, one, can, (ref, far) = None, None, lambda t, A: True, self.reach.get(G.part(q.key), (None, math.inf))
        if ref is not None and not G.joined(ref, q.key):           # first where it can be at all
            at, D = G.T[ref][:2, 3], L.inv(L.flat(G.T[q.key])) @ G.T[G.gaps[G.part(q.key) - 1]]
            r = far + np.linalg.norm(D[:2, 3]) + L.HALF
            can = lambda t, A: not G.joined(ref, t.key) or np.linalg.norm((A @ D)[:2, 3] - at) < far  # noqa: E731
            lp = look(q, [t for t in self.P if t is not q and G.joined(ref, t.key) and np.linalg.norm(G.T[t.key][:2, 3] - at) < r], lambda t: L.flat(G.T[t.key]), lambda t: None, can)
            one = lp and self._witness(q, lp)
            if lp is not None and not one and not (lp["ok"] and lp["s"] > CROSS):
                lp["ok"] = False
                self.log.append(lp)
                lp = None
        lp = lp or look(q, [t for t in self.P if t is not q and q.at - t.at > OLD or not G.joined(t.key, q.key)], lambda t: L.flat(G.T[t.key]), reach, can)
        q.rot, q.hrot = {}, None                                   # large, and not needed again
        if lp is None:
            return False
        if not G.joined(lp["t"], lp["q"]):
            one = one or self._witness(q, lp)
            lp = one or lp
            lp["ok"] = bool(one or lp["ok"] and lp["s"] > CROSS)
        self.log.append(lp)
        if not lp["ok"]:
            return False
        mates = [w for w in self.wait if same_story(lp, w, G)]
        if G.joined(lp["t"], lp["q"]):
            enough = mates or any(same_story(lp, g, G) for g in G.loops[-6:])
        else:                                                      # across a cut
            rest = [w for w in self.wait if w not in mates and G.part(w["q"]) == G.part(lp["q"]) and not G.joined(w["t"], w["q"])]
            near = ref is not None and far <= NEAR and G.joined(ref, lp["t"])
            enough = one or len(mates) - len(rest) >= JOIN - 1 and self.way[-1] - self.way[self.first] >= (4.0 if near else L.PIECE - 0.5)
        if not enough:
            self.wait.append(lp)
            return False
        before = G.T[-1].copy()
        self.taken += mates + [lp]
        thrown = G.close(mates + [lp])
        self.wait = [w for w in self.wait if w not in mates]
        self.events.append((len(self.X) - 1, float(np.linalg.norm(G.T[-1][:3, 3] - before[:3, 3])), len(thrown)))
        print(f"way {self.way[-1]:6.1f} m: loop to way {lp['wt']:6.1f} (score {lp['s']:.2f}, share {lp['share']:.2f}, against {lp['against']:.2f}, lead {lp['lead']:.2f}), {len(G.loops)} loops, "
              f"robot moved {self.events[-1][1]:.2f} m, thrown out {len(thrown)}", flush=True)
        return True


def main():
    z = np.load(sys.argv[1])
    o = {k: float(v) for k, v in (a.split("=") for a in sys.argv[3:])}
    k, n = z["kf"], np.r_[0, np.cumsum(z["kf_n"])]
    cuts = z["anew"] if "anew" in z.files else np.zeros(0)
    late = np.array([((a - LATE < t) & (t < a - 1e-6)) for a in cuts for t in [z["t"][k]]]).any(0) if len(cuts) else np.zeros(len(k), bool)
    T, x = z["T"][k][~late], z["kf_x"]
    X, k = [x[a:b] for a, b, o in zip(n, n[1:], late) if not o], k[~late]
    if o.get("worse"):
        T = worsen(T, o["worse"], int(o.get("seed", 0)))
    way = np.r_[0, np.cumsum(np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1))]
    t, gaps = z["t"][k], set()
    if o.get("cut"):
        a, b = np.searchsorted(way, [o["cut"], o["cut"] + o["carry"]])
        T[b:] = L.flat(T[a - 1]) @ L.inv(L.flat(T[b])) @ T[b:]     # it does not know that it was moved, but it still knows the vertical
        k = np.r_[0:a, b:len(T)]
        T, X, t = T[k], [X[i] for i in k], t[k]
        way = np.r_[0, np.cumsum(np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1))]
        gaps = {a} if o.get("known") else gaps
    gaps |= {int(np.searchsorted(t, a - 1e-6)) for a in cuts} - {0}   # where the filter had to begin a new map
    bound = {}
    for a, s, r in zip(cuts, z["sound"], z["far"]) if "sound" in z.files and o.get("bound", 1) else ():
        i = int(np.searchsorted(t, a - 1e-6))
        j = int(np.searchsorted(t, s, "right")) - 1 if np.isfinite(s) else -1
        if i not in bound or r > bound[i][1]:                      # several cuts before the next keyframe: the longest reach
            bound[i] = (j, r) if j >= 0 else (None, math.inf)
    S, live, sure = Slam(o.get("loops", 1)), [], []
    for i in range(len(T)):
        if i in gaps:
            S.gap(*bound.get(i, (None, math.inf)))
        S.add(T[i], X[i])
        live.append(S.G.T[-1])                                     # the pose the robot had at that time
        sure.append(S.G.joined(0, i))                              # and whether it knew where it is
    f = lambda q: np.array([[x[c] for c in ("t", "q", "s", "share", "against", "lead", "ok")] for x in q]).reshape(-1, 7)  # noqa: E731
    d = lambda q: np.array([x["D"] for x in q]).reshape(-1, 4, 4)  # noqa: E731
    np.savez_compressed(sys.argv[2], t=t, way=way, T=np.array(S.G.T), live=np.array(live), sure=sure, gaps=sorted(gaps), odo=T, loops=f(S.G.loops), loops_D=d(S.G.loops), taken=f(S.taken), taken_D=d(S.taken), waiting=f(S.wait), waiting_D=d(S.wait), log=f(S.log),
                        log_D=d(S.log), events=np.array(S.events).reshape(-1, 3))


if __name__ == "__main__":
    main()
