"""python3 test_recognition.py : geometry, fusion and counting against cases whose answer is known (no network, no pictures; 2 s)."""
import math
import os
import sys

import numpy as np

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
