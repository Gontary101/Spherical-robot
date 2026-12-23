"""python3 test_recognition.py : geometry, fusion and counting against cases whose answer is known (no network, no pictures; 2 s)."""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera as C  # noqa: E402
import detect  # noqa: E402
import fuse  # noqa: E402

PITCH = 0.01


def scene(balls=(), posts=(), k=2):
    """True depth picture of the upper square: flat ground, balls (x, y, z, r), upright posts (x, y, r, height)."""
    R, o = fuse.eye(PITCH)
    v, u = np.mgrid[0:C.W:k, 0:C.W:k]
    D = C.ray(u + k / 2, v + k / 2) @ R.T
    t = np.where(D[..., 2] < -1e-6, -o[2] / np.minimum(D[..., 2], -1e-6), 60.0)
    for x, y, z, r in balls:
        c = o - [x, y, z]
        a, b = (D ** 2).sum(-1), D @ c
        q = b * b - a * (c @ c - r * r)
        s = np.where(q > 0, (-b - np.sqrt(np.maximum(q, 0))) / a, 60)
        t = np.where(s > 0, np.minimum(t, s), t)
    for x, y, r, h in posts:
        c, D2 = o[:2] - [x, y], D[..., :2]
        a, b = (D2 ** 2).sum(-1), D2 @ c
        q = b * b - a * (c @ c - r * r)
        s = np.where(q > 0, (-b - np.sqrt(np.maximum(q, 0))) / a, 60)
        top = o[2] + s * D[..., 2]
        t = np.where((s > 0) & (top < h) & (top > 0), np.minimum(t, s), t)
    return t, R, o


def box(P, R, o):
    u, v, _ = C.project(np.array(P, float), R, o)
    return tuple(np.clip([u.min(), v.min(), u.max(), v.max()], 0, C.W))


def ball_box(x, y, r, R, o):
    u, v, z = C.project(np.array([x, y, r]), R, o)
    q = C.F * r / z
    return u - q, v - q, u + q, v + q


def test_camera():
    R, o = C.pose(1.0, 2.0, 0.3, 0.7, 0.05)
    p = np.array([3.0, 3.5, 0.6])
    u, v, z = C.project(p, R, o)
    assert np.allclose(o + R @ (C.ray(u, v) * z), p)
    assert abs(o[2] - 0.3 - 0.2395) < 0.02                                         # lens 24 cm over the ground
    R, o = C.pose(0, 0, 0, 0)
    assert R[2, 2] < 0 and abs(math.degrees(math.asin(-R[2, 2])) - 20) < 1e-6         # looks 20 deg down
    for d, h in ((1, 0.50), (3, 1.03), (6, 1.81)):
        assert abs(C.highest_seen(d) - h) < 0.01


def test_ball():
    for d in (1.2, 2.5, 3.5, 6.0, 9.0):
        t, R, o = scene([(d, 0.3, 0.11, 0.11)])
        q = fuse.position("ball", ball_box(d, 0.3, 0.11, R, o), fuse.sim_depth(t, 3), None, PITCH)
        assert math.hypot(q["xyz"][0] - d, q["xyz"][1] - 0.3) < (0.08 if d < 4 else 0.12 * d), (d, q)
        assert (q["how"] == "depth") == (d < 4)


def test_scan():
    """Beyond the depth picture the LiDAR gives the place; a scan taken from the depth picture lies on the ball."""
    t, R, o = scene([(5.0, -0.4, 0.11, 0.11)])
    eye = np.array([0, 0, C.R_WHEEL]) + C.rot(0, PITCH) @ C.LIDAR
    P = np.concatenate([fuse.scan_from_depth(t, R, o, eye, C.rot(0, PITCH), s) for s in range(4)])
    P = P[np.isfinite(P[:, 0])]
    assert abs(np.median(P[P[:, 2] < 0.005][:, 2])) < 0.01
    q = fuse.position("ball", ball_box(5.0, -0.4, 0.11, R, o), fuse.sim_depth(t, 5), P, PITCH)
    assert q["how"] == "lidar" and math.hypot(q["xyz"][0] - 5, q["xyz"][1] + 0.4) < 0.08, q


def test_in_front():
    """A post in front of the person: the place is the person's, not the post's, whose foot is not in the box's lower edge."""
    t, R, o = scene(posts=[(3.0, 0.0, 0.16, 1.75), (1.8, 0.02, 0.03, 0.45)])
    b = box([(3.0, 0.16, 0), (3.0, -0.16, 0), (3.0, 0, 1.75)], R, o)
    q = fuse.position("person", b, fuse.sim_depth(t, 7), None, PITCH)
    assert abs(q["near"] - (3.0 - 0.16 - o[0])) < 0.15, q


def test_nothing():
    """No depth, no scan, box in the sky: no place, and never an exception."""
    assert fuse.position("car", (100, 10, 200, 60), None, None, PITCH) is None
    assert fuse.position("car", (100, 10, 200, 60), np.full((360, 360), np.nan), np.zeros((0, 3)), PITCH) is None
    q = fuse.position("person", (300, 100, 380, 420), None, None, PITCH)
    assert q["how"] == "picture" and q["sd"] > 0.05


def test_size():
    """The same box: a person at 5 m, not at 1.2 m (25 cm high) and not hanging 1.5 m over the ground; a leaf is no ball."""
    t, R, o = scene(posts=[(5.0, 0.0, 0.16, 1.75)])
    b = box([(5.0, 0.16, 0), (5.0, -0.16, 0), (5.0, 0, 1.75)], R, o)
    flat = lambda x, y: np.zeros(np.shape(x))                                       # noqa: E731
    assert fuse.fits("person", b, 4.6, R, o, flat)[0] and not fuse.fits("person", b, 1.0, R, o, flat)[0]
    assert fuse.fits("person", (300, 60, 340, 120), 6.0, R, o, flat) == (False, False) or fuse.fits("person", (300, 60, 340, 120), 6.0, R, o, flat)[1]
    q = fuse.position("ball", (400, 500, 432, 522), None, None, PITCH)
    assert q["fit"] is False
    q = fuse.position("ball", ball_box(3.0, 0.2, 0.11, R, o), None, None, PITCH)
    assert q["fit"] is None and abs(q["xyz"][0] - 3) < 0.4


def test_map():
    """Everything measured in the box is a known post: no person. Somebody 40 cm in front of it: a person."""
    t, R, o = scene(posts=[(3.0, 0.0, 0.16, 1.75)])
    b = box([(3.0, 0.16, 0), (3.0, -0.16, 0), (3.0, 0, 1.75)], R, o)
    post = lambda x: lambda P, tol: np.abs(np.hypot(P[:, 0] - x, P[:, 1]) - 0.16) < tol                # noqa: E731
    d = fuse.sim_depth(t, 9)
    assert fuse.position("person", b, d, None, PITCH, known=post(3.0))["fit"] is False
    assert fuse.position("person", b, d, None, PITCH, known=post(3.6))["fit"] is True


def test_post_of_the_map():
    """A post that the map knows, called a person: refuted, also with far things beside it in the box. Somebody close behind the post keeps the name."""
    P = [(3.0, 0, .08, .9)]
    for more, fit in (((6.5, .35, .2, 1.5),), False), (((3.6, .25, .2, 1.75),), True):
        z, R, o = scene(posts=P + list(more))
        B = box([(3, -.1, .02), (3, .32, .02), (3, -.1, .95), (3, .32, .95)], R, o)
        known = lambda Q, tol: np.hypot(Q[:, 0] - 3, Q[:, 1]) < .12 + tol                 # noqa: E731
        f = fuse.position("person", B, fuse.sim_depth(z, 1), None, PITCH, known=known)
        assert f["fit"] is fit, (more, f)


def test_memory():
    from memory import Memory
    f = lambda c, x, y, fit=True: dict(cls=c, conf=.6, at=(x, y), sd=.05, fit=fit)          # noqa: E731
    m = Memory()
    m.look(0, (0, 0), [f("ball", 3, 0), f("suitcase", 5, 1), f("person", 4, -1, False)])
    assert not m.entered() and len(m.candidates()) == 2                                # once is not enough; what cannot be is left out at once
    m.look(.1, (0.05, 0), [f("ball", 3.02, 0)])
    assert not m.entered()                                                            # twice from the same place neither
    m.look(.4, (0.3, 0), [f("ball", 2.98, .02)])
    assert [q["cls"] for q in m.entered()] == ["ball"] and abs(m.entered("ball")[0]["xy"][0] - 3) < .03
    m = Memory()
    for k in range(5):                                                                # somebody walking stays one person
        m.look(.3 * k, (.3 * k, 0), [f("person", 4 + .36 * k, 1)])
    assert len(m.candidates("person")) == 1 and m.entered("person")[0]["n"] == 5


def obj(i, cls, x, y, t, sure=True, sd=.05, v=(0.0, 0.0), conf=.8):
    from memory import SIZE
    return dict(id=i, cls=cls, conf=conf, xyz=(x, y, .5), size=SIZE[cls], t=t, sure=sure, sd=sd, measured=True, v=v)


def post(x, y, n=8, high=1.3):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[x + .15 * np.cos(a), y + .15 * np.sin(a), np.linspace(.4, high, n)]


def test_objects():
    from memory import Memory, take
    m = Memory()
    assert m.objects(0.0) == []
    for k in range(6):                                                                # a ball rolls by at 1.5 m/s, a chair stands
        x = .1 * k
        finds = [dict(cls="ball", conf=.7, at=(4, -1 + .3 * k), sd=.05, fit=True), dict(cls="chair", conf=.6, at=(3 + .01 * (k % 2), 1), sd=.05, fit=None)]
        take(m, [dict(t=.2 * k, side=1, xy=(x, 0), yaw=0.0, finds=finds)])
    b, c = sorted(m.objects(1.0), key=lambda o: o["cls"])
    assert set(b) >= {"cls", "conf", "xyz", "size", "t"} and b["sure"] and abs(b["v"][1] - 1.5) < .1 and b["measured"]
    assert c["v"] == (0.0, 0.0) and not c["measured"] and len(m.objects(1.0)) == 2


def test_rule():
    """Whatever the network says: every track stays, where it was; there are only more rows, more closed places, lower limits."""
    from seen import Seen
    r = np.random.default_rng(5)
    cls = ["person", "ball", "bicycle", "car", "suitcase", "chair", "dog"]
    for _ in range(60):
        s, P = Seen(), r.uniform(-7, 7, (6, 2))
        for k in range(25):
            t = .1 * k
            tracks = [(q, *(P[q] + [.05 * k, 0]), .5, 0.0, .1, .2, .25, 0.0) for q in range(3)]
            O = [obj(int(i), cls[r.integers(7)], *(P[r.integers(6)] + r.normal(0, .2, 2)), t, bool(r.random() < .5), v=tuple(r.normal(0, 1, 2) * (r.random() < .3))) for i in r.integers(0, 12, r.integers(0, 5))]
            s.step(t, (0, 0), 0.0, O, tracks, np.concatenate([post(*p) for p in P]))
            R = s.rows(tracks)
            assert [q[1:] for q in R[:3]] == [q[1:] for q in tracks] and len({q[0] for q in R}) == len(R)
            assert s.v_max >= .8 and all(q[3:5] == (0.0, 0.0) for q in s.movers) and all(q[2] > 0 for q in s.closed)
    s = Seen().step(0.0, (0, 0), 0.0, [], tracks, None)                                # nothing recognised: as without this file
    assert s.movers == [] and s.closed == [] and s.loose == [] and s.v_max == math.inf and s.rows(tracks) == tracks


def test_wrong_name():
    """A person called anything else is still the obstacle and the track that they are; a post called a person costs speed beside it and room, for as long as the name lasts."""
    from seen import Seen
    track = [(7, 2.0, 0.0, -.5, 0.0, .1, .2, .25, 0.0)]
    for c in ("ball", "bicycle", "car", "suitcase", "chair", "dog"):
        s = Seen().step(.1, (0, 0), 0.0, [obj(1, c, 2, 0, .1)], track, post(2, 0))
        assert [q[1:] for q in s.rows(track)][:1] == [track[0][1:]]
    s = Seen().step(.1, (0, 0), 0.0, [obj(1, "person", 2, 0, .1, sure=False)], [], post(2, 0))
    assert len(s.movers) == 1 and s.v_max < 1.2                                        # caution at the first sight
    for k in range(2, 45):
        s.step(.1 * k, (0, 0), 0.0, [], [], post(2, 0))
    assert s.movers == [] and s.v_max == math.inf


def test_stands_and_goes_on():
    """Somebody walks, stands for 20 s (the tracker gives them to the map after 5 s), out of the camera's sight at the end, and walks on: one and the same number."""
    from seen import Seen
    s, ids, y = Seen(), [], 0.0
    for k in range(320):
        t = .1 * k
        walk, new = t < 3 or t > 26, t > 26.4
        y += .09 * walk
        tracks = [(1 if t < 9 else 2, 2.0, y, 0.0, .9 * walk, .1, .2, .25, 0.0)] if .5 < t < 8 or new else []
        O = [obj(4, "person", 2, y, min(t, 19))]                                      # (the memory keeps what it has no reason to forget)
        s.step(t, (0, 0), 0.0, O, tracks, post(2, y))
        R = s.rows(tracks)
        assert t < .5 or len(R) == 1 and math.dist(R[0][1:3], (2, y)) < .6, (t, R)
        ids += [q[0] for q in R]
    assert len(set(ids)) == 1
    for k in range(320, 340):
        s.step(.1 * k, (0, 0), 0.0, O, [], np.zeros((0, 3)))                           # the place is empty: forgotten
    assert s.movers == []


def test_name_does_not_stick():
    """Somebody walks past a chair and out of sight: the name goes with them, it does not stay on the chair."""
    from seen import Seen
    s = Seen()
    for k in range(60):
        t = .1 * k
        tracks = [(1, 2.0, .1 * k, 0.0, 1.0, .1, .2, .25, 0.0)] if k < 30 else []
        s.step(t, (0, 0), 0.0, [obj(4, "person", 2, .1 * min(k, 20), min(t, 2.0))], tracks, post(2, 3.0))
    assert s.movers == [] and s.name(-5) is None
    s = Seen()                                                                        # and a name that no camera has confirmed for 10 s is gone too
    for k in range(120):
        s.step(.1 * k, (0, 0), 0.0, [obj(4, "person", 2, 0, 0.0)], [], post(2, 0))
        assert bool(s.movers) == (k <= 100)


def test_first_sight_of_somebody_who_left():
    """The robot stands, so there is no second look. Somebody seen once walks out of the picture: the empty place loses the name within about a second."""
    from seen import Seen
    o = dict(id=1, cls="person", conf=.8, xyz=(1.8, 0, .85), size=(.5, .5, 1.7), t=0.0, sure=False, sd=.05, measured=True, v=(0.0, 0.0))
    s = Seen()
    for i in range(30):
        t = .1 * i
        s.step(t, (0, 0), 0.0, [dict(o, t=min(t, 1.0))], [], post(1.8, 0) if t <= 1.0 else post(5, 3))
        if t == 1.0:
            assert len(s.movers) == 1
    assert s.movers == [] and s.name(-2) is None
    s = Seen()
    for i in range(30):                                      # still there, the camera looks elsewhere: the name stays as long as before
        s.step(.1 * i, (0, 0), 0.0, [dict(o, t=min(.1 * i, 1.0))], [], post(1.8, 0))
    assert len(s.movers) == 1


def test_track_slides_off():
    """Somebody stands where the camera sees them; their track moves to something 0.7 m beside and breaks off. The name goes back to where the camera saw them, with the same number."""
    from seen import Seen
    s, C = Seen(), np.concatenate([post(3, 0), post(3.7, 0, high=.5)])
    for i in range(60):
        t = .1 * i
        o = [obj(1, "person", 3.0, 0.0, min(t, 3.4) if t < 3.6 else t, i > 5)]
        x = 3.0 + .7 * max(0.0, min(1.0, (t - 2.0) / 1.0))
        s.step(t, (0, 0), 0.0, o, [(7, x, 0.0, .7 * (2 < t < 3.3), 0.0, .1, .2, .25, 0.0)] if t < 3.3 else [], C)
        assert s.name(-2) == "person"
    assert len(s.movers) == 1 and abs(s.movers[0][1] - 3.0) < .3


def test_bollard():
    """A post of the map that is called a person slows down and gets no person's distance. Everything that could be somebody does."""
    from seen import Seen
    known = lambda P: np.hypot(P[:, 0] - 2, P[:, 1]) < .06 + .15                              # noqa: E731  the map: a bollard at (2, 0), radius 6 cm
    a = np.linspace(0, 2 * math.pi, 10, endpoint=False)
    round_ = lambda x, y, R, h: np.c_[x + R * np.cos(a), y + R * np.sin(a), np.linspace(.3, h, 10)]      # noqa: E731
    bollard = round_(2, 0, .06, .95)

    def run(cloud, at=lambda t: (2.0, 0.0), known=known, n=20, tracks=lambda t: []):
        s, out = Seen(known), []
        for i in range(n):
            t = .1 * i
            s.step(t, (.6, 0), 0.0, [obj(1, "person", *at(t), t)], tracks(t), cloud(t))
            assert s.v_max < 1.01                                                             # slows down in every case
            out.append(len(s.movers) + len(tracks(t)))
        return out
    assert run(lambda t: bollard)[-1] == 0                                                    # the bollard itself
    assert run(lambda t: bollard, known=None)[-1] == 1                                        # the same without a map
    child = np.concatenate([bollard, round_(2, .3, .10, .9)])
    assert run(lambda t: child, at=lambda t: (2.0, .3)) == [1] * 20                           # a child of 0.9 m, 0.3 m beside it
    assert run(lambda t: child, at=lambda t: (2.0, .05)) == [1] * 20                          # the same, and the camera puts the child on the bollard
    assert run(lambda t: child, at=lambda t: (2.0, .15)) == [1] * 20                          # or in between
    sits = np.concatenate([bollard, round_(2, 0, .18, 1.5)])
    assert run(lambda t: sits) == [1] * 20                                                    # somebody sitting on it
    chair = round_(2, 0, .30, .98)
    assert run(lambda t: chair) == [1] * 20                                                   # somebody low, wide (wheelchair, crouching) at a bollard's place
    goes = lambda t: (2.0, max(0.0, t - 1.0) * .5)                                            # noqa: E731  stands like the post, then moves off
    G = run(lambda t: np.concatenate([bollard, round_(*goes(t), .06, .9)]), at=goes, n=40)
    first = next(i for i, n in enumerate(G) if n)
    assert goes(.1 * first)[1] <= .35 and all(G[first:]), (first, G)                          # a person after 0.35 m at the latest, and for good
    back = lambda t: (2.0, .5 * max(0.0, 1 - abs(t - 1.5)))                                   # noqa: E731  moves off and comes back to the very place
    assert run(lambda t: np.concatenate([bollard, round_(*back(t), .06, .9)]), at=back, n=110)[-1] == 1          # 8 s later still: what has moved once is no post
    assert run(lambda t: bollard, at=lambda t: (2.0, .35))[-1] == 1                           # the camera puts somebody beside the post, the LiDAR sees only the post


def test_a_name_takes_nothing_away():
    """Step by step with chance names, walkers and points: whoever the planner would know without names is there, at the same place, as large, as fast, as uncertain.
    trial.py compares the same at every call of the planner in every drive ("less" in its results), and the speed limit too."""
    from seen import Seen
    r = np.random.default_rng(5)
    for run in range(12):
        s, T = Seen(lambda P: np.hypot(P[:, 0] - 2, P[:, 1]) < .2), {i: np.r_[r.uniform(-4, 4, 2), r.uniform(-1, 1, 2)] for i in range(4)}
        O = {i: [str(r.choice(["person", "bicycle", "car", "ball", "chair", "dog", "suitcase"])), r.uniform(-4, 4, 2), bool(r.random() < .5)] for i in range(8)}
        for n in range(80):
            t = .1 * n
            for i, q in T.items():
                q[:2] += .1 * q[2:]
                if r.random() < .03:
                    T[i] = np.r_[r.uniform(-4, 4, 2), r.uniform(-1, 1, 2)]
            for o in O.values():
                if r.random() < .3:                          # a name jumps onto a walker, onto the post, or anywhere
                    o[1] = [T[int(r.integers(4))][:2].copy(), np.array([2.0, 0.0]), r.uniform(-4, 4, 2)][int(r.integers(3))]
            rows = [(i, *q, .1, .2, .25, 0.0) for i, q in T.items() if r.random() < .9]
            s.step(t, r.uniform(-1, 1, 2), 0.0, [obj(i, c, *p, t, sure=e) for i, (c, p, e) in O.items() if r.random() < .8], rows, np.concatenate([post(*q[:2]) for q in T.values()] + [post(2, 0)]))
            for given in (s.rows(rows), rows + s.movers):
                assert {q[1:] for q in rows} <= {q[1:] for q in given}, (run, n)


def test_who_came_nearer():
    """A touch is judged by who made the distance smaller in the last second, and the free distance counts the arms."""
    from types import SimpleNamespace as O
    import mujoco
    import trial
    m = mujoco.MjModel.from_xml_string("""<mujoco><worldbody><body name="base"><freejoint/><geom name="ball" type="sphere" size=".3"/><geom name="arm" type="box" size=".1 .02 .02" pos=".4 0 0"/></body>
        <body name="who" mocap="true"><geom name="person1" type="cylinder" size=".25 .8"/></body></worldbody></mujoco>""")

    class Sim:
        def __init__(self, robot, person):
            self.r, self.t, self.touches, self.v = O(m=m, d=mujoco.MjData(m)), 0.0, [], (robot, person)
            self.kind = [3, 3, 2]

        def plane_xy(self):
            return self.r.d.qpos[:2].copy()

        def advance(self, v, w, T):
            d = self.r.d
            free = who["p"][0] - d.qpos[0] - .5 - .25
            if free > 0:
                d.qpos[0] += self.v[0] * T
                who["p"][0] -= self.v[1] * T
            elif not self.touches:
                self.touches.append(dict(t=round(self.t, 2), thing="person1", part="arm", speed=self.v[0], by="other"))
            d.mocap_pos[0, :2] = who["p"]
            mujoco.mj_forward(m, d)
            self.t += T
    for robot, person, by in ((.5, 0.0, "robot"), (0.0, .5, "person"), (.2, .4, "both"), (.4, .2, "robot"), (-.2, .5, "person")):
        who = dict(p=np.array([2.0, 0.0]), here=True)
        P = O(sim=Sim(robot, person), nav=O(why=dict(state="drive")), stage=O(actors=O(specs=[dict(name="person1")], dyn=[who])))
        P.near = trial.Near(P)
        for _ in range(120):
            P.sim.advance(0, 0, .05)
        q = P.near.result(P.sim.touches)
        assert q["touches"][0]["by"] == by and abs(q["touches"][0]["robot_m"] - robot) < .11 and abs(q["touches"][0]["person_m"] - person) < .11, (robot, person, q)
        assert -.05 < q["near"]["free"] < .01 and abs(q["near"]["centres"] - .75) < .05, q
        assert (q["crept"] > .05) == (robot > 0) and (robot <= 0 or abs(q["crept_fastest"] - robot) < .02), q


def test_forgotten_number():
    """A name forgotten because its place was empty does not come back under its old number somewhere else."""
    from seen import Seen
    s = Seen()
    for i in range(12):
        s.step(.1 * i, (0, 0), 0.0, [obj(1, "person", 3, 0, .1 * i)], [], post(3, 0))
    for i in range(12, 40):                                                                    # gone; 2.4 s later the memory gives its number to something 2 m away
        s.step(.1 * i, (0, 0), 0.0, [obj(1, "person", 3, 0, 1.1)] if i < 36 else [obj(1, "person", 2, 2, .1 * i)], [], post(2, 2))
        if i == 30:
            assert not s.movers
    assert len(s.movers) == 1 and s.movers[0][0] != -2


def test_walks_past():
    """Somebody walks past 0.6 m beside somebody who stands: the name stays with who stands. If they set off themselves, it goes with them."""
    from seen import Seen
    for passes in (True, False):
        s = Seen()
        for i in range(60):
            t = .1 * i
            w = (3 + 1.2 * (t - 2.5), .6) if passes else (3 + 1.2 * max(t - 2.5, 0), 0)
            T = [(50, *w, 1.2, 0, .1, .2, .25, 0.0)] if t > 2.3 else []
            c = np.concatenate([post(3, 0)] * passes + [post(*w)])
            if i % 5 == 0:                                   # (a picture; the memory goes on naming what it knows in between)
                o = [obj(1, "person", *((3, 0) if passes else w), t)]
            s.step(t, (0, 0), 0.0, o, T, c)
        k = [q for q in s.K.values() if q["id"] == -2][0]
        assert math.dist(k["xy"], (3, 0) if passes else w) < .4, (passes, k)


def test_name_does_not_jump():
    """A false name 3 m beside somebody under their number: they keep theirs as long as the LiDAR has somebody there. If the place is empty, they have walked on."""
    from seen import Seen
    for stays in (True, False):
        s, to = Seen(), (2, 2.6) if stays else (3, 1.2)      # (1.2 m in 0.7 s)
        for i in range(12):
            s.step(.1 * i, (0, 0), 0.0, [obj(1, "person", 3, 0, .1 * i)], [], post(3, 0))
        for i in range(12, 40):
            s.step(.1 * i, (0, 0), 0.0, [obj(1, "person", *to, .1 * i)] if i > 17 else [obj(1, "person", 3, 0, 1.1)], [], np.concatenate([post(*to)] + [post(3, 0)] * stays))
        P = {k["id"]: k["xy"] for k in s.K.values() if k["cls"] == "person"}
        assert math.dist(P[-2], (3, 0) if stays else to) < .4 and len(P) == 1 + stays, (stays, P)


def test_name_without_a_body():
    """A name where the LiDAR sees nothing, or inside the robot, closes no way. It still slows down."""
    from seen import Seen
    for x, cloud, n in ((2.0, post(5, 5), 0), (2.0, post(2, 0), 1), (.35, post(.35, 0), 0)):
        s = Seen()
        for i in range(8):
            s.step(.1 * i, (0, 0), 0.0, [obj(1, "dog", x, 0, .1 * i)], [], cloud)
        assert len(s.movers) == n and s.v_max < 1.3, (x, n, s.movers, s.v_max)


def test_things_of_the_scene():
    """The camera of the fast simulation sees 2 bicycles, not their 70 pieces."""
    import re
    sys.path[:0] = [os.path.join(HERE, "..", "demo")]
    import campus
    text = open(os.path.join(HERE, "trial.py")).read()                                        # (trial.py itself needs the whole of ../autonomy: only its function is taken here)
    import sensor
    env = dict(np=np, re=re, sensor=sensor)
    exec(text[text.index("CLASS = ("):text.index("FLAGS =")] + text[text.index("def things("):text.index("class Eyes(")], env)
    W = type("W", (), dict(G=campus.geoms(), ground=staticmethod(lambda x, y: 0.0)))
    T = env["things"](W)
    n = {c: sum(q["cls"] == c for q in T) for c in ("bicycle", "ball", "chair", "car", "person")}
    assert n["bicycle"] == 2 and n["ball"] == 1 and 14 <= n["chair"] < 30 and 1 <= n["car"] < 6 and n["person"] == 0, n
    print(n)


# ---------------------------------------------------------------------- whom to follow: belief.py
def drive_belief(people, T, things=(), slide=None, false=(), seed=0, me=(0.0, 0.0), yaw=0.0, wear=None, tracked=(), untracked=(), hit=.95, search=False, n0=1.0, pace=.06, mixed=0.0):
    """A small world: people: name -> f(t) -> (x, y) or None. things: discs of 0.4 m radius, tall. slide: {name: (t0, t1, f(t))}: their track runs along f instead. false: (t0, t1, x, y) false names.
    Every person who is not hidden and has moved has a track. pace: m per tick the robot drives by itself. mixed: share of the looks that are
    those of anybody. untracked: the LiDAR never makes a track of them. -> list of (t, state, place of the one followed or None, share out of sight), and the belief."""
    import belief
    import clothes
    r, B, me = np.random.default_rng([seed, 5]), belief.Belief(clothes.Like() if wear else None, seed=seed), np.array(me, float)
    looks = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "clothes.json")))["looks"]
    no = [q for q in looks if q[0] == -1 and q[1] == "day"]
    D, out, num, S = [np.array(d, float) for d in things], [], {}, None

    def hidden(x):
        v = np.array(x) - me
        n = np.linalg.norm(v)
        return any(0 < (d - me) @ v / n < n - .5 and abs((d - me) @ (-v[1], v[0]) / n) < .4 for d in D)

    def ring(x, rad, k=24):
        a = np.linspace(-math.pi, math.pi, k, endpoint=False)
        P = np.c_[x[0] + rad * np.cos(a), x[1] + rad * np.sin(a)]
        return P[(P - x) @ (me - x) > 0]
    tall = lambda P: np.any([np.hypot(P[:, 0] - d[0], P[:, 1] - d[1]) < .5 for d in D], 0) if D else np.zeros(len(P), bool)          # noqa: E731
    for i in range(int(T / .1)):
        t = i * .1
        X = {n: f(t) for n, f in people.items()}
        X = {n: np.array(x, float) for n, x in X.items() if x is not None}
        V = {n: x - np.array(people[n](t - .1) or x) for n, x in X.items()}
        see = [n for n, x in X.items() if not hidden(x)]
        C = np.concatenate([ring(d, .4) for d in D] + [ring(X[n], .2) for n in see] + [np.zeros((0, 2))])
        tr = []
        for n in people:
            q = (slide or {}).get(n)
            if q and q[0] <= t < q[1]:
                x, v = np.array(q[2](t)), (np.array(q[2](t)) - q[2](t - .1)) / .1
            elif n in see and n not in untracked and not (q and t >= q[0] and np.linalg.norm(V[n]) < .02 and n not in tracked):
                x, v = X[n], V[n] / .1
                if q and t >= q[1]:
                    n = n + "'"                              # a new number after it slid off
            else:
                continue
            num.setdefault(n, len(num) + 1)
            tr.append((num[n], *(x + r.normal(0, .02, 2)), *v, .1, .2, .25, 0.0))
        pics = []
        for side in (1, -1) if i % 3 == 0 else ():
            F = []
            ax = yaw + (0 if side > 0 else math.pi)
            shows = lambda x: .5 < math.dist(x, me) < 9 and abs(math.remainder(math.atan2(x[1] - me[1], x[0] - me[0]) - ax, 2 * math.pi)) < math.radians(21)       # noqa: E731, B023
            for n in see:
                if shows(X[n]) and r.random() < hit:
                    f = dict(cls="person", conf=.8, at=tuple(X[n] + r.normal(0, .05, 2)), sd=.05, fit=True)
                    if wear:
                        L = [q for q in looks if (q[0] == wear[n] if r.random() >= mixed else q[0] >= 0) and q[1] == "day"]
                        f["look"] = L[r.integers(len(L))][3:]
                    F.append(f)
            F += [dict(cls="person", conf=.6, at=(x, y), sd=.05, fit=True, look=no[r.integers(len(no))][3:]) for a, b, x, y in false if a <= t < b and shows((x, y))]
            pics.append(dict(t=t, side=side, xy=me.copy(), yaw=yaw, finds=F))
        B.step(t, me, yaw, tr, pics, np.c_[C, np.full(len(C), 1.0)], tall)
        if B.on is None:
            g = [b for b in B.B.values() if t >= n0 and B.person(b) > .8 and math.dist(b["x"], X["guide"]) < .5]
            if g:
                B.begin(g[0]["id"])
            continue
        a, b = B.state()
        if search and a == "search":                         # goes to the last sure place, then stands and turns where a look is worth most
            S = S or belief.Search(B, t, me)
            q = S.step(t, me, lambda P: not any((np.hypot(*(np.asarray(P) - d).T) < .7).any() for d in D), None, np.c_[C, C[:, :1]])
            u = q["xy"] - me
            if q["state"] == "going":
                me += pace * u / np.linalg.norm(u)
                yaw = math.atan2(u[1], u[0])
            yaw = yaw if q["heading"] is None else q["heading"]
        elif search and b is not None:                      # turns to them and comes nearer, as the robot does
            u = b["x"] - me
            yaw, n = math.atan2(u[1], u[0]), np.linalg.norm(u)
            if n > 1.8 and all(np.linalg.norm(me + pace * u / n - d) > .9 for d in D):
                me += pace * u / n
            S = None
        out.append((t, a, None if b is None else b["x"].copy(), B.out))
        assert abs(B.out + sum(b["b"] for b in B.B.values()) - 1) < 1e-9
    return out, B


def right(out, f, a, b):
    """Share of the time from a to b in which it follows, or goes slowly to, somebody at f(t), and in which somebody anywhere else."""
    L = [(q[2] is not None and q[1] in ("follow", "unsure"), 9.0 if q[2] is None else math.dist(q[2], f(q[0]))) for q in out if a <= q[0] < b]
    return sum(x and d < .7 for x, d in L) / len(L), sum(x and d >= .7 for x, d in L) / len(L)


def walk(*P):
    """(t, x, y), ...: straight on between them, standing before and after."""
    P = np.array(P, float)
    return lambda t: (float(np.interp(t, P[:, 0], P[:, 1])), float(np.interp(t, P[:, 0], P[:, 2])))


def test_belief_follows():
    """Nothing in the way: followed all the time, walking and standing, though somebody else walks past 0.7 m away."""
    g = walk((0, 2, 0), (3, 2, 0), (8, 5, 1), (14, 5, 1), (20, 6, -1))
    for seed in range(4):
        out, B = drive_belief(dict(guide=g, other=walk((0, 7, 1.7), (20, -8, 1.7))), 20, seed=seed)
        assert right(out, g, 1.5, 20)[0] > .97 and right(out, g, 1.5, 20)[1] < .02, (seed, right(out, g, 1.5, 20))


def test_belief_clock():
    """23 December, seed 0: the track slides off onto a shelf while the camera does not see them (from 6 s); they walk on behind the shelf and stand 4.5 m farther on. Found again there, since the time counts
    from the last picture, not from the loss."""
    g = walk((0, 2, 0), (2, 2, 0), (6, 4.8, 1.3), (8, 5.9, 2.4), (11.5, 5.8, 5.4))
    shelf, good = [(4.6, 2.2), (4.9, 2.9), (4.2, 1.9)], []
    for seed in range(6):
        out, B = drive_belief(dict(guide=g), 24, shelf, slide=dict(guide=(6, 10, walk((6, 4.8, 1.3), (10, 7.3, 1.2)))), wear=dict(guide=0), seed=seed, search=True, pace=0.0)
        good.append(right(out, g, 16, 24)[0])
        assert right(out, g, 10, 24)[1] < .1, (seed, right(out, g, 10, 24))
    assert sum(q > .8 for q in good) >= 5, good


def test_belief_furniture():
    """The same evening: lost, and then a false name on a shelf where they were last. It is not followed, and nor is the passer-by who walks past it."""
    g = lambda t: walk((0, 2, 0), (2, 2, 0), (5, 4, 1))(t) if t < 5 else None                  # noqa: E731
    bad = []
    for seed in range(8):
        out, B = drive_belief(dict(guide=g, other=walk((0, 40, -3), (18, 9, -3), (28, 3, 1.5), (32, 1, 3))), 32, [(4.4, 1.6), (3.9, 1.7)], false=[(18, 21, 3.9, 1.5), (24, 26, 4.3, 1.3)],
                              wear=dict(guide=0, other=5), seed=seed, search=True)
        bad.append(sum(q[1] == "follow" for q in out if q[0] > 7) * .1)
        slow = sum(q[1] == "unsure" for q in out if q[0] > 7) * .1
        assert slow < 12, (seed, slow)                       # goes slowly nearer and has a look, 0.6 m/s at most
    assert np.mean(bad) < 1.0 and sorted(bad)[-2] < 2, bad


def test_belief_in_plain_view():
    """23 December, seed 1: the guide stood 2 m ahead in plain view, yet "out of sight" had 8 % after 20 s, all of it in the one corner left unseen; whoever stepped out of it, 7 m away, took a third of the belief.
    A track that the camera shows on a person can only have gone over to somebody beside them."""
    g = walk((0, 2, 0), (2, 2, 0), (5, 3, 0))
    for seed in range(4):
        out, B = drive_belief(dict(guide=g, other=walk((0, 9, 4), (16, 9, 3.5), (26, 9, -3.5))), 28, [(4.0, 1.0), (5, 1.6), (6, 2.2), (4.2, -1.2)], wear=dict(guide=0, other=1), untracked=("other",), seed=seed, search=True)
        assert right(out, g, 2, 28)[0] > .99 and max(q[3] for q in out if q[0] > 10) < .03, (seed, right(out, g, 2, 28), max(q[3] for q in out if q[0] > 10))


def test_belief_two_numbers():
    """The same evening, seed 1: one person has two numbers, the pictures go to the one without a track. The shares are added, so no picture is lost; after the slide they are found again."""
    g = walk((0, 2, 0), (2, 2, 0), (4, 3, 0), (12, 3, 0), (16, 5.5, 1.5), (20, 5.8, 5.0))
    for seed in range(6):
        out, B = drive_belief(dict(guide=g), 30, [(4.9, 2.6), (4.4, 2.2)], slide=dict(guide=(15, 19, walk((15, 5, 1.2), (19, 8, 1.5)))), tracked=("guide",), seed=seed, search=True)
        assert right(out, g, 2, 15)[0] > .97 and right(out, g, 24, 30)[0] > .8 and len([b for b in B.B.values() if math.dist(b["x"], g(30)) < .5]) == 1, (seed, right(out, g, 2, 15), right(out, g, 24, 30))


def test_belief_nearest_is_not_taken():
    """The guide is gone for good; others come by, dressed otherwise. In 20 s nobody else is followed for more than 3 s, and it says so after 30 s."""
    import belief
    g = lambda t: walk((0, 2, 0), (2, 2, 0), (5, 4, .5))(t) if t < 5 else None                 # noqa: E731
    bad = []
    for seed in range(8):
        out, B = drive_belief(dict(guide=g, a=walk((0, 20, 4), (9, 9, 3), (16, 2, 2), (25, -8, 2)), b=walk((0, -20, -2), (12, -6, -2), (22, 6, -2.5))), 25, [(4.6, 1.0)], wear=dict(guide=0, a=5, b=2), seed=seed, search=True)
        bad.append(right(out, lambda t: (99, 99), 6, 25)[1] * 19)
    assert np.mean(bad) < 1.5 and sorted(bad)[-2] < 3, bad
    B = belief.Belief()
    B.last = (np.array([2.0, 0]), np.zeros(2), 0.0)
    B.me, B.yaw = np.zeros(2), 0.0
    S = belief.Search(B, 1.0, (0, 0))
    assert S.step(29.0, (0, 0))["state"] != "lost" and S.step(30.2, (0, 0))["state"] == "lost"


def test_belief_stood_there_before():
    """23 December, seeds 4 and 5: the guide walks past a bicycle that the robot has seen for seconds, and their track stays on it. What stood there before the guide came is not the guide, whatever its number or name:
    within 1 s it has no share, the last sure place is where the guide had points of their own, and they are followed again when they turn up 4 m farther on. The same with somebody who waits there. But who stops
    right beside the bicycle, with points of their own, is not lost."""
    import belief

    def drive(way, slide, T, bike, named=False, seed=0):
        r, B, me, out = np.random.default_rng(seed), belief.Belief(seed=seed), np.zeros(2), []
        for i in range(int(T / .1)):
            t = .1 * i
            g = np.array(way(t), float)
            on = slide and slide[0] <= t < slide[1]
            behind = slide and t >= slide[0] and np.linalg.norm(g - bike[0]) < 3.0          # hardly a point of them between the wheels
            a = np.linspace(math.pi * .6, math.pi * 1.4, 14)
            C = np.concatenate([bike, g + .18 * np.c_[np.cos(a), np.sin(a)][::7 if behind else 1]]) + r.normal(0, .015, (len(bike) + (2 if behind else 14), 2))
            row = lambda n, x, v: (n, *x, *v, .1, .2, .25, 0.0)          # noqa: E731
            v = (g - way(t - .1)) / .1 if t > .1 else np.zeros(2)
            tr = [row(1, bike.mean(0) + r.normal(0, .03, 2), (0, 0))] if on else [row(1 if not slide or t < slide[0] else 2, g, v)] if not behind else []
            finds = [dict(cls="person", conf=.8, at=tuple(g), sd=.05, fit=True)] if not behind else []
            finds += [dict(cls="person", conf=.6, at=tuple(bike.mean(0)), sd=.05, fit=True)] if named and r.random() < .5 else []
            B.step(t, me, 0.0, tr, [dict(t=t, side=1, xy=me, yaw=0.0, finds=finds)] if i % 3 == 0 else [], np.c_[C, np.ones(len(C))])
            if B.on is None and t > .9:
                B.begin(min(B.B.values(), key=lambda b: math.dist(b["x"], g))["id"])
            q, b = B.state() if B.on else (None, None)
            out.append((t, q, b and math.dist(b["x"], g), B.last and B.last[0].copy(), sum(c["b"] for c in B.B.values() if np.linalg.norm(c["x"] - bike.mean(0)) < .3)))
        return out
    bike = np.c_[np.full(30, 4.2), np.linspace(.2, 1.4, 30)]
    waits = np.array([4.2, .8]) + .18 * np.c_[np.cos(k := np.linspace(math.pi * .6, math.pi * 1.4, 14)), np.sin(k)]
    past = walk((0, 2, 0), (3, 2, 0), (5.5, 4.0, .5), (9.5, 7.0, 2.4), (30, 7.0, 2.4))
    for thing, named in ((bike, False), (bike, True), (waits, True)):
        for seed in range(4):
            out = drive(past, (5.6, 9.0), 16, thing, named, seed)
            at = lambda t: out[int(round(t / .1))]          # noqa: E731, B023
            assert at(5.0)[1] == "follow" and at(5.0)[2] < .3
            assert all(q[4] < .02 for q in out if 6.6 < q[0] < 9) and np.linalg.norm(at(6.6)[3] - past(5.5)) < .5, (named, seed, at(6.6))
            assert np.mean([q[1] != "search" and q[2] < .5 for q in out if q[0] > 13]) > .9, (named, seed)          # (without clothes and from where it stands it need not be sure)
    stops = walk((0, 2, 0), (3, 2, 0), (5.5, 3.75, .8), (30, 3.75, .8))
    assert all(q[1] == "follow" and q[2] < .5 for seed in range(4) for q in drive(stops, None, 16, bike, True, seed) if q[0] > 2)


def test_parked_bicycle():
    """A parked bicycle slows the robot down but gets no person's distance; whoever stands at it does; and once it moves it does too."""
    import seen
    spot = lambda x: np.c_[np.full(20, x), np.linspace(-.3, .3, 20), np.linspace(.3, 1.1, 20)]          # noqa: E731
    for what in ("parked", "with somebody", "moves"):
        s = seen.Seen()
        for i in range(60):
            x = 3.0 + (what == "moves") * .03 * max(i - 20, 0)
            O = [obj(1, "bicycle", x, 0, .1 * i)] + [obj(2, "person", 3.0, .9, .1 * i)] * (what == "with somebody")
            C = np.concatenate([spot(x)] + [spot(3.0) + (0, .9, 0)] * (what == "with somebody"))
            s.step(.1 * i, (0, 0), 0.0, O, [], C)
        near = [m for m in s.movers if math.dist(m[1:3], (x, 0)) < .5]
        assert bool(near) == (what == "moves"), (what, s.movers)
        assert what != "with somebody" or any(math.dist(m[1:3], (3.0, .9)) < .4 for m in s.movers)
        s.step(6.0, (x - 1.2, 0), 0.0, [obj(1, "bicycle", x, 0, 6.0)], [], spot(x))
        assert s.v_max <= 1.01, (what, s.v_max)


def test_belief_stops_where_somebody_stood():
    """23 December, seed 3: somebody stood behind the guide and walked off unseen, in the guide's shadow; then the guide stops at that very place, in plain view. They stay the guide."""
    import belief
    way = walk((0, 2, 0), (6, 2, 0), (8.5, 4.5, 0), (30, 4.5, 0))
    for seed in range(4):
        r, B, me = np.random.default_rng(seed), belief.Belief(seed=seed), np.zeros(2)
        a = np.linspace(math.pi * .6, math.pi * 1.4, 14)
        arc = .18 * np.c_[np.cos(a), np.sin(a)]
        for i in range(150):
            t = .1 * i
            g = np.array(way(t), float)
            seen = 1.0 < t < 5.0                              # (from 5 s on the other one is hidden by the guide, and gone)
            C = np.concatenate([g + arc] + [np.array([4.5, 0]) + arc] * seen) + r.normal(0, .015, (14 * (1 + seen), 2))
            v = (g - way(t - .1)) / .1 if t > .1 else np.zeros(2)
            B.step(t, me, 0.0, [(1, *g, *v, .1, .2, .25, 0.0)], [dict(t=t, side=1, xy=me, yaw=0.0, finds=[dict(cls="person", conf=.8, at=tuple(g), sd=.05, fit=True)])] if i % 3 == 0 else [], np.c_[C, np.ones(len(C))])
            if i == 10:
                B.begin(next(iter(B.B)))
            q, b = B.state() if B.on else (None, None)
            assert t < 2 or q == "follow" and np.linalg.norm(b["x"] - g) < .4, (seed, t, q)


def test_belief_who_stood_there_gives_back():
    """Somebody who has stood 3.5 m beside for some time holds a little of the belief (the tracker had mixed two people up). What they give up goes to the guide in plain view; it must not come back to them
    as "somebody new just where the guide may be" when they walk on (small worlds, 121)."""
    import belief
    for seed in range(4):
        r, B, me = np.random.default_rng(seed), belief.Belief(seed=seed), np.zeros(2)
        other = walk((0, 5, -2), (8, 5, -2), (11, 2.5, -2), (30, 2.5, -2))
        for i in range(160):
            t = .1 * i
            G, O = np.array([4.5, 1.4]), np.array(other(t), float)
            a = np.linspace(math.pi * .6, math.pi * 1.4, 14)
            C = np.concatenate([p + .18 * np.c_[np.cos(a), np.sin(a)] for p in (G, O)]) + r.normal(0, .015, (28, 2))
            v = (O - other(t - .1)) / .1 if t > .1 else np.zeros(2)
            finds = [dict(cls="person", conf=.8, at=tuple(p), sd=.05, fit=True) for p in (G, O)]
            B.step(t, me, -.1, [(1, *G, 0, 0, .1, .2, .25, 0.0), (2, *O, *v, .1, .2, .25, 0.0)], [dict(t=t, side=1, xy=me, yaw=-.1, finds=finds)] if i % 3 == 0 else [], np.c_[C, np.ones(28)])
            g, o = [min(B.B.values(), key=lambda b, p=p: math.dist(b["x"], p)) for p in (G, O)]
            if i == 10:
                B.begin(g["id"])
                g["b"], o["b"], o["was"] = .83, .14, True
            if t > 1.5:
                assert g["b"] > .8 and B.state()[1] is g, (seed, t, g["b"], o["b"])


def test_goes_round_what_stands_between():
    """23 December, seed 4: a bicycle rack stands between the robot and the last sure place. The straight line leads over ground it has not seen, the planner's way leads round it: it goes there. In the first moment
    the planner has no way yet. If the way itself is not free it does not go, and never a step when the next metre is not free."""
    import belief
    for road, there in ((False, True), (True, False)):
        B = belief.Belief()
        B.t, B.on, B.last, B.yaw = 0.0, 99, (np.array([5.0, 0]), np.zeros(2), 0.0), 0.0
        me, S, way = np.zeros(2), None, None
        ok = lambda P: not ((np.abs(np.atleast_2d(P)[:, 0] - 2.5) < .5) & (np.abs(np.atleast_2d(P)[:, 1]) < (9 if road else 1))).any()          # noqa: E731, B023
        for i in range(280):
            B.t = t = .1 * i
            B.me = me
            S = S or belief.Search(B, t, me)
            a = S.step(t, me, ok, () if way is None else way)
            if a["state"] == "going":
                corner = np.array([2.5, 1.5]) if me[0] < 2.4 else a["xy"]
                way = np.concatenate([np.linspace(me, corner, 20), np.linspace(corner, a["xy"], 20)]) if i % 50 > 1 else way
                d = corner - me
                if way is not None:
                    me = me + d / max(np.linalg.norm(d), 1e-6) * min(.06, np.linalg.norm(d))
                assert ok(me), (t, me)
        assert (np.linalg.norm(me - (5, 0)) < .6) == there, (road, me)


def test_goes_nearer_once():
    """Whoever may be the guide is approached once in one search and never nearer than 2.5 m; not again if they walk off and get a new number, and not after them."""
    import belief
    B = belief.Belief()
    B.t, B.on, B.last, B.yaw = 0.0, 99, (np.array([1.0, 0]), np.zeros(2), 0.0), 0.0
    me, S, goals, x = np.zeros(2), None, set(), np.array([8.0, 0])
    for i in range(280):
        t = .1 * i
        if t > 14:
            x = x + (0, .08)                                 # walks off
        B.step(t, me, 0.0, [], [dict(t=t, side=1, xy=me.copy(), yaw=math.atan2(*(x - me)[::-1]), finds=[dict(cls="person", conf=.8, at=tuple(x), sd=.05, fit=True)])] if i % 3 == 0 else [],
               np.c_[x + .2 * np.c_[np.cos(a := np.linspace(0, 6, 12)), np.sin(a)], np.ones(12)])
        for b in B.B.values():
            b["b"] = .2                                      # they may be the guide, whatever happens
        S = S or belief.Search(B, t, me)
        q = S.step(t, me)
        if q["state"] == "going":
            goals |= {tuple(np.round(q["xy"], 1))} if S.asked else set()
            me = me + .06 * (q["xy"] - me) / max(np.linalg.norm(q["xy"] - me), 1e-6)
        assert np.linalg.norm(x - me) > 2.0
    assert len(goals) == 1 and abs(min(goals)[0] - 5.5) < .2 and len({k for b in B.B.values() for k in b["kin"]}) > 1, (goals, B.B)


def test_search_limits():
    """Out of sight: once to the last sure place, at most 0.6 m/s and 15 m, only over seen ground and no road; then it looks round, where a look is worth most."""
    import belief

    def go(to, free, speed=.5):
        B = belief.Belief(seed=1)
        B.last, B.me, B.yaw = (np.array(to, float), np.zeros(2), 0.0), np.zeros(2), 0.0
        B.P[:, :2] = np.random.default_rng(0).normal((to[0], 3.0), .5, (belief.N, 2))          # most likely to the left
        S, me, t, L = belief.Search(B, 0.0, (0, 0)), np.zeros(2), 0.0, []
        while t < 40:
            B.me = me
            a = S.step(t, me, free, [me + (.5, 0)])
            if not L or L[-1][0] != a["n"]:
                L.append((a["n"], a["state"], me.copy(), t, a["heading"]))
            if a["state"] == "lost":
                return L
            assert a["v"] <= belief.SLOW == .6
            if a["state"] == "going":
                d = a["xy"] - me
                me = me + d / max(np.linalg.norm(d), 1e-6) * min(speed * .1, np.linalg.norm(d))
            t += .1
        raise AssertionError("never says so")
    L = go((4, 0), lambda P: True)
    assert [q[1] for q in L[:2]] == ["going", "looking"] and "going" not in [q[1] for q in L[1:]] and abs(L[-1][2][0] - 3.2) < .4 and 29.9 < L[-1][3] < 30.3
    assert abs(math.remainder(L[1][4] - math.radians(75), math.pi)) < math.radians(25), L[1][4]        # (front or rear camera)
    for to, free in (((4, 0), lambda P: (np.atleast_2d(P)[:, 0] < .4).all()), ((20, 0), lambda P: True)):                                          # a road ahead; 20 m off
        L = go(to, free)
        assert L[-1][2][0] < (1.0 if to[0] == 4 else 15.1)
    assert go((4, 0), lambda P: True, speed=.01)[-1][3] < 30.3


def test_clothes():
    """The same clothes speak for, others against; nothing readable says nothing; no look counts more than e^3."""
    import clothes
    L, d = clothes.Like(), json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "clothes.json")))
    look = lambda p: [r[3:] for r in d["looks"] if r[0] == p and r[1] == "day" and r[3] and r[4]]                                                  # noqa: E731
    P = {p: look(p) for p in range(d["people"])}
    P = {p: v for p, v in P.items() if len(v) >= 3}
    T = {p: [np.median([v[i] for v in L_], 0) for i in (0, 1)] for p, L_ in P.items()}
    same = [L(T[p], v) for p in P for v in P[p]]
    other = [L(T[q], v) for p in P for q in P if q != p for v in P[p]]
    assert np.median(same) > .7 and np.median(other) < -1.5 and np.mean(np.array(other) > 1) < .12, (np.median(same), np.median(other), np.mean(np.array(other) > 1))
    assert L([None, None], P[next(iter(P))][0]) == 0 and L(T[next(iter(P))], (None, None)) == 0 and max(map(abs, same + other)) <= clothes.MOST


def test_talking():
    from seen import Seen
    s = Seen()
    A, B = obj(1, "person", 3, -.6, 0.0), obj(2, "person", 3, .6, 0.0)
    s.step(0.0, (0, 0), 0.0, [A, B], [], np.concatenate([post(3, -.6), post(3, .6)]))
    assert s.closed and all(abs(q[0] - 3) < .05 and abs(q[1]) < .5 and q[3] == 2.0 for q in s.closed)
    s.step(2.5, (0, 0), 0.0, [], [], np.zeros((0, 3)))                                # both have left: open again
    s.step(4.5, (0, 0), 0.0, [], [], np.zeros((0, 3)))
    assert s.closed == []
    s = Seen().step(0.0, (0, 0), 0.0, [A, B], [], np.concatenate([post(3, -.6, high=.95), post(3, .6, high=.95)]))
    assert s.closed == [] and len(s.movers) == 2                                      # two bollards: care, but the way between them stays open
    s = Seen().step(0.0, (0, 0), 0.0, [A, dict(B, xyz=(3, 2.0, .5))], [], np.concatenate([post(3, -.6), post(3, 2.0)]))
    assert s.closed == []                                                             # 2.6 m apart: not together


def test_ball_rolls():
    from seen import Seen
    s = Seen().step(0.0, (0, 0), 0.0, [obj(1, "ball", 4, 0, 0.0, v=(0.0, 1.5))])
    assert s.v_max == .8                                                              # a child may follow
    s.step(3.0, (0, 0), 0.0, [obj(1, "ball", 4, 3, 3.0)])
    assert s.v_max == .8
    s.step(6.0, (0, 0), 0.0, [obj(1, "ball", 4, 3, 6.0)])
    assert s.v_max > 2 and s.objects("ball")[0][:2] == (4, 3) and s.loose[0][3] == "ball"


def test_sensor():
    from sensor import Eyes
    e, n, h = Eyes("day"), Eyes("night"), Eyes("dusk")
    assert e.chance("person", 1.5, 0) > .9 and e.chance("person", 8, 0) > .85 and n.chance("person", 6.5, .45) < .7
    assert e.chance("ball", 1.5, 0) > .85 and e.chance("ball", 3, .6) < .35 and h.chance("ball", 5, 0) < e.chance("ball", 5, 0)
    free, q = lambda o, P, i: np.ones(len(P), bool), dict(id="b", cls="ball", z=0.0, size=(.22, .22, .22))
    k = finds = 0                                                                     # balls 3 m ahead, each seen once: as often as measured
    for i in range(400):
        e.t[1] = e.t[-1] = -9.0
        e.queue = []
        e.look(0.0, (0, 0), 0.0, 0.0, [dict(q, id=str(i), xy=(3.0, 0.0))], free)
        L = [f for _, p in e.queue for f in p["finds"] if f["true"]]
        k, finds = k + 1, finds + len(L)
    assert abs(finds / k - e.chance("ball", 2.74, 0)) < .08, (finds / k, e.chance("ball", 2.74, 0))
    wall, e.queue = (lambda o, P, i: np.zeros(len(P), bool)), []
    assert not [f for p in e.look(9.0, (0, 0), 0.0, 0.0, [dict(q, xy=(3.0, 0.0))], wall) + e.look(9.3, (0, 0), 0.0, 0.0, [], wall) for f in p["finds"] if f["true"]]


def test_classes():
    ids = [k for L in detect.CLASSES.values() for k in L]
    assert len(ids) == len(set(ids)) and detect.OF[0] == "person" and detect.OF[32] == "ball"
    B = np.array([[0, 0, 10, 10], [1, 0, 11, 10], [1, 0, 11, 10]], float)
    assert detect.nms(B, np.array([.9, .8, .7]), np.array([0, 0, 1])) == [0, 2]
    assert detect.crops(720, 720) == [(0, 0, 720)] == detect.crops(720, 1280)


def test_counting():
    import measure as M
    th = [dict(cls="person", box=[0, 0, 100, 200]), dict(cls="ball", box=[300, 300, 340, 340])]
    hit, wrong = M.judge([("person", .9, (0, 0, 100, 190)), ("person", .8, (0, 0, 45, 200)), ("ball", .7, (500, 500, 540, 540)), ("dog", .6, (300, 300, 340, 340))], th)
    assert hit[0][0] == .9 and hit[1][0] == 0                                        # the ball is missed
    assert sorted(w[0] for w in wrong) == ["ball", "dog"]                              # the second box on the person is a part of it, no false alarm
    assert next(w[3] for w in wrong if w[0] == "dog") == "ball"
    assert M.rate(0, 0) == "-" and M.rate(9, 10).startswith("90 %")


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f()
            print(n, "ok")
