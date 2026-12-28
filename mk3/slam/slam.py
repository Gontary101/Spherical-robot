"""Loop closure and correction of the whole way.   slam.py <keyframes.npz from odom.py kf=0.4> <out.npz> [name=value ...]
The pieces come one after the other as on the robot. For each new one: where in the older map does it fit (loops.fit), confirmed by registration (loops.register), then
  1. it must fit well by itself (SCORE, SHARE, AGAINST),
  2. no other place within reach may fit nearly as well (LEAD),
  3. a second loop, from the piece before or after or near it, must tell the same story; until then it waits and nothing is moved. That is enough only where the odometry can be off so far in earnest (LIKELY), and only there it looks.
     If nothing has fitted for LOST m on ground that it should know, it looks further away (REACH), but what it finds there needs MANY loops that agree, more than contradict it.
Where the track was cut (`gap`: carried, or lost), no piece holds points from both sides, nothing is concluded from the odometry across the cut, and the two sides are joined only by JOIN loops that agree, which is provisional (Graph.firm says no) until there are MANY. If it is known how far it can have got at most since the last
sound moment (LIO.anew: 2 m/s times the time), only places within that reach count. What the odometry had guessed across the cut
is not used at all: a robot carried by one house further in a street of identical houses would find its wrong guess confirmed.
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
JOIN = 3, 9.5                                                      # so many loops must agree, and their pieces must have seen so many metres of ground, before two sides of a cut are joined: provisional
MANY = 4, 25.0                                                     # and so many, their middles so far apart, before that is sure, or before a loop is taken that the odometry speaks against:
                                                                   # ground never seen may look like known ground further on, and then no better place speaks against it (identical houses, version 2: 4 of 36 drives, two loops, 12 m wrong)
LIKELY = (1.0, 0.01, 4.0, 0.3)                                     # m + share of the way, deg + deg per root metre: looked for only so far from where the odometry says. Measured on 9 known drives with version 2, most in 5549 pieces of
                                                                   # 100 m: 0.75 m, 0.71 deg; in 3387 of 200 m: 0.67 m, 0.95 deg. So 2.6 times the worst ever seen. The filter's own sigma is no measure: it stays at 1 cm, because its map rolls along
REACH = (1.5, 0.05, 10.0, 0.8)                                     # as far as that only when nothing has fitted for LOST m although the odometry says that it is on known ground; then MANY loops are needed
LOST = 25.0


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

    def firm(self, a, b):
        """Is that sure? Between two pieces of map lead MANY loops, over so many metres. Pieces held together like that count as one from then on: what leads to either of them then speaks for both, because loops that
        contradict each other cannot both stay in the balance. A loop to a place of which there are more says nothing here (Slam._lone)."""
        of, L_ = list(range(len(self.gaps) + 1)), [(self.part(g["t"]), self.part(g["q"]), g["wq"]) for g in self.loops if g.get("lone", True)]
        while of[self.part(a)] != of[self.part(b)]:
            ways = {}
            for x, y, w in L_:
                if of[x] != of[y]:
                    ways.setdefault((min(of[x], of[y]), max(of[x], of[y])), []).append(w)
            one = next((k for k, w in ways.items() if len(w) >= MANY[0] and max(w) - min(w) >= MANY[1]), None)
            if one is None:
                return False
            of = [one[0] if c == one[1] else c for c in of]
        return True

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


def within(E, w, law):
    return np.linalg.norm(E[:3, 3]) < law[0] + law[1] * w and abs(heading(E)) < math.radians(law[2] + law[3] * math.sqrt(max(w, 0.0)))


def story(a, b, G):
    """Do two loops agree? The way round over both of them and the odometry between must close. 1: yes. Only neighbours can say so: over a long way the odometry would forgive too much.
    -1: they contradict each other. 0: neither, because they are too far apart or lead to different pieces of map. That counts for nothing, not against and not for."""
    w = abs(a["wq"] - b["wq"]) + abs(a["wt"] - b["wt"])
    if G.part(a["q"]) != G.part(b["q"]) or G.part(a["t"]) != G.part(b["t"]):
        return 0
    E = a["D"] @ L.inv(G.odo[a["q"]]) @ G.odo[b["q"]] @ L.inv(b["D"]) @ L.inv(G.odo[b["t"]]) @ G.odo[a["t"]]
    if w > 60:
        return 0 if within(E, w, REACH) else -1
    return 1 if within(E, w, (0.15, 0.03, 2.0, 0.6)) else -1


def same_story(a, b, G):
    return story(a, b, G) > 0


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
    lp = dict(t=t.key, q=q.key, wt=t.at, wq=q.at, seen=q.seen, D=L.inv(t.B) @ m[0] @ q.B, s=s, share=share, against=against, lead=lead, ok=np.linalg.norm(m[0][:2, 3]) < APART and s > SCORE and share > SHARE and against < AGAINST and lead > LEAD)
    # Veto only. Keep the original ranking, lead and ambiguity evidence,
    # including rivals that are later used to disprove uniqueness.
    if lp["ok"]:
        _, _, close, opposed = L.checked_hits(q, t, m[0])
        lp["opposed"] = int(opposed.sum())
        lp["face_share"] = float((close & ~opposed).mean())
        lp["ok"] = lp["face_share"] > SHARE
    return lp


class Slam:
    """The keyframes come in one by one, as on the robot. G.T: the balanced poses."""

    def __init__(self, loops=True):
        self.taken = []
        self.G, self.X, self.way, self.P, self.wait, self.log, self.events, self.loops, self.next, self.first = Graph(), [], [], [], [], [], [], loops, L.PIECE / 2, 0
        self.early, self.reach, self.fits = [], {}, 0.0            # fits: way at which something has last fitted, or it was on ground it did not know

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
        q.key, q.seen = int(k[m]), (float(self.way[k[0]]), float(self.way[k[-1]]))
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

    def _enough(self, lp):
        """Loops that wait and tell the same story as lp; whether it may be taken with them; and loops that have to go for it. Two are enough while the odometry agrees. Where it does not, MANY are needed; across a cut, where it
        says nothing, JOIN: always more than contradict. A joining that is not firm yet gives way to one that has more for it: first more loops to places that are there only once, then more loops."""
        G, said = self.G, [story(lp, w, self.G) for w in self.wait]
        mates, against = [w for w, k in zip(self.wait, said) if k > 0], sum(k < 0 for k in said)
        votes = lambda a: len(a) - against >= MANY[0] - 1 and lp["wq"] - min(g["wq"] for g in a) >= MANY[1]  # noqa: E731
        join = len(mates) - against >= JOIN[0] - 1 and max(g["seen"][1] for g in mates + [lp]) - min(g["seen"][0] for g in mates + [lp]) >= JOIN[1]
        if not G.joined(lp["t"], lp["q"]):
            return mates, join, []
        agree = mates + [g for g in G.loops[-6:] if story(lp, g, G) > 0]
        if agree and within(L.inv(G.T[lp["t"]]) @ G.T[lp["q"]] @ L.inv(lp["D"]), lp["wq"] - lp["wt"], LIKELY):
            return mates, True, []
        old = [g for g in G.loops if {G.part(g["t"]), G.part(g["q"])} == {G.part(lp["t"]), G.part(lp["q"])}] if G.part(lp["t"]) != G.part(lp["q"]) and not G.firm(lp["t"], lp["q"]) else []
        much = lambda a: (sum(g.get("lone", True) for g in a), len(a))  # noqa: E731
        if join and old and much(mates + [lp]) > much(old) and all(story(lp, g, G) < 0 for g in old):
            return mates, True, old
        return mates, bool(agree and votes(agree)), []

    def _lone(self, q, lp):
        """Is there only one such place on all the ground known, before and after the cut? In a town of equal houses the next street looks as this one does; if the right one has not been seen before, no better place speaks
        against the wrong one (measured: 4 of 4 such joinings became sure, 30 m wrong). Such loops may join provisionally, but never make it sure."""
        G, here = self.G, {}
        for t in self.P:
            if G.joined(t.key, lp["t"]) and G.part(t.key) != G.part(q.key):
                here[t.key] = L.flat(G.T[lp["t"]] @ lp["D"])
            elif G.joined(t.key, q.key):
                here[t.key] = L.flat(G.T[q.key])
        far = lambda t, A: np.linalg.norm((A - here[t.key])[:2, 3]) > 1.0 or abs(wrap(heading(A) - heading(here[t.key]))) > math.radians(15)  # noqa: E731
        x = look(q, [t for t in self.P if t is not q and t.key in here], lambda t: L.flat(G.T[t.key]), lambda t: None, far)
        return x is None or x["s"] * x["share"] < lp["s"] * lp["share"] - LEAD

    def seek(self, q):
        G = self.G
        here = G.T[q.key][:2, 3]
        known = any(q.at - t.at > OLD and G.joined(t.key, q.key) and np.linalg.norm(G.T[t.key][:2, 3] - here) < 5.0 for t in self.P if t is not q)
        self.fits = self.fits if known else max(self.fits, q.at)
        law = REACH if q.at - self.fits > LOST else LIKELY

        def reach(t):
            if not G.firm(t.key, q.key):                           # also while it is only provisional: otherwise nothing would ever speak against a wrong joining
                return None
            D, w = L.inv(L.flat(G.T[t.key])) @ L.flat(G.T[q.key]), q.at - t.at
            r = law[0] + law[1] * w
            if np.linalg.norm(D[:2, 3]) > r + 9.0:                 # they would hardly overlap
                return False
            return D[0, 3], D[1, 3], heading(D), r, math.radians(law[2] + law[3] * math.sqrt(w))
        lp, can, (ref, far) = None, lambda t, A: True, self.reach.get(G.part(q.key), (None, math.inf))
        if ref is not None and not G.joined(ref, q.key):           # first where it can be at all
            at, D = G.T[ref][:2, 3], L.inv(L.flat(G.T[q.key])) @ G.T[G.gaps[G.part(q.key) - 1]]
            r = far + np.linalg.norm(D[:2, 3]) + L.HALF
            can = lambda t, A: not G.joined(ref, t.key) or np.linalg.norm((A @ D)[:2, 3] - at) < far  # noqa: E731
            lp = look(q, [t for t in self.P if t is not q and G.joined(ref, t.key) and np.linalg.norm(G.T[t.key][:2, 3] - at) < r], lambda t: L.flat(G.T[t.key]), lambda t: None, can)
            if lp is not None and not (lp["ok"] and lp["s"] > CROSS):
                lp["ok"] = False
                self.log.append(lp)
                lp = None
        lp = lp or look(q, [t for t in self.P if t is not q and q.at - t.at > OLD or not G.joined(t.key, q.key)], lambda t: L.flat(G.T[t.key]), reach, can)
        if lp is not None and not G.firm(lp["t"], lp["q"]):
            lp["ok"] = bool(lp["ok"] and lp["s"] > CROSS)
            lp["lone"] = lp["ok"] and self._lone(q, lp)
        q.rot, q.hrot = {}, None                                   # large, and not needed again
        if lp is None:
            return False
        self.log.append(lp)
        if not lp["ok"]:
            return False
        mates, enough, old = self._enough(lp)
        if not enough:
            self.wait.append(lp)
            return False
        before, was = G.T[-1].copy(), np.array(G.T)
        G.loops = [g for g in G.loops if not any(g is x for x in old)]
        self.taken += mates + [lp]
        self.fits = q.at
        thrown = G.close(mates + [lp])
        self.wait = [w for w in self.wait if w not in mates]
        self.events.append((len(self.X) - 1, float(np.linalg.norm(G.T[-1][:3, 3] - before[:3, 3])), len(thrown)))
        print(f"way {self.way[-1]:6.1f} m: loop to way {lp['wt']:6.1f} (score {lp['s']:.2f}, share {lp['share']:.2f}, against {lp['against']:.2f}, lead {lp['lead']:.2f}), {len(G.loops)} loops, "
              f"robot moved {self.events[-1][1]:.2f} m, thrown out {len(thrown)}", flush=True)
        return bool(np.abs(np.array(G.T) - was).max() > 1e-4)      # nothing has moved (all thrown out again): nobody needs a new map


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
    S, live, sure, firm = Slam(o.get("loops", 1)), [], [], []
    for i in range(len(T)):
        if i in gaps:
            S.gap(*bound.get(i, (None, math.inf)))
        S.add(T[i], X[i])
        live.append(S.G.T[-1])                                     # the pose the robot had at that time
        sure.append(S.G.joined(0, i))                              # and whether it knew where it is, provisionally
        firm.append(S.G.firm(0, i))                                # and for sure
    f = lambda q: np.array([[x[c] for c in ("t", "q", "s", "share", "against", "lead", "ok")] for x in q]).reshape(-1, 7)  # noqa: E731
    d = lambda q: np.array([x["D"] for x in q]).reshape(-1, 4, 4)  # noqa: E731
    np.savez_compressed(sys.argv[2], t=t, way=way, T=np.array(S.G.T), live=np.array(live), sure=sure, firm=firm, gaps=sorted(gaps), odo=T, loops=f(S.G.loops), loops_D=d(S.G.loops), taken=f(S.taken), taken_D=d(S.taken), waiting=f(S.wait), waiting_D=d(S.wait), log=f(S.log),
                        log_D=d(S.log), events=np.array(S.events).reshape(-1, 3))


if __name__ == "__main__":
    main()
