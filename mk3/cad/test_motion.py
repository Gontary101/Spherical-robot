"""Known-answer tests of sweep.py (clearance of moving parts) and sequence.py (taking apart).   python mk3/cad/test_motion.py"""
import sys

import numpy as np

import sequence as Q
import sweep as W
from base import *
from body import rot_y, sector
from tri import surface

bad = 0


def check(name, good, *info):
    global bad
    bad += not good
    print("PASS" if good else "FAIL", name + ":", *info)


def body(name, s):
    return W.Body(name, *surface(s, W.TOL))


# ---------------------------------------------------------------- sweep: a ball on the arm's circle passes a fixed ball at a known distance
q0 = math.radians(S.STOW_DEG)
at = lambda r, q: (S.PIVOT_X + r * math.cos(q), 45.0, S.PIVOT_Z + r * math.sin(q))
for sd in (1, -1):
    turn = lambda s: s if sd > 0 else s.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180)
    for true in (0.90, 0.99, 1.15, 2.5):
        a, b = body("moving ball", turn(sphere(5, at(400, q0)))), body("fixed ball", turn(sphere(5, at(410 + true, math.radians(37.3)))))
        e = a.err + b.err
        d, x, n, good = W.minimum(lambda q: W.dist(a, W.spin(sd, q), b), [(-90.0, 154.0)], [a.region((sd * S.PIVOT_X, 0, S.PIVOT_Z))[3] * W.DEG])
        gap_ = lambda q: math.sqrt((400 - (410 + true) * math.cos(math.radians(q - 37.3))) ** 2 + ((410 + true) * math.sin(math.radians(q - 37.3))) ** 2) - 10
        check(f"arm {sd:+d}, balls pass at {true} mm", good == (true > 1.1) and (d <= gap_(x[0]) + 1e-6 and d >= gap_(x[0]) - 2 * e if good else d < 1), f"smallest distance met {d:.2f} at {x[0]:.1f} deg, true there {gap_(x[0]):.2f}, {n} steps, proven {good}")

# a pair whose regions are apart must never be further apart in truth than region() says
a, b = body("a", box(100, 140, 0, 10, -10, 10)), body("b", box(-10, 10, 12, 20, 100, 150))
g = W.gap(a.region((0, 0, 0)), b.region((0, 0, 0)))
check("regions apart by 2 mm in y", 1.8 < g <= 2.0, f"{g:.2f}")

# envelope of what turns: corner of a block at r 100.4988 inside a ring of r 102; a skewed plate; the same for a large radius
for n, s, st, true in (("block in a ring", box(80, 100, 0, 20, -10, 10), tube(102, 110, (0, -5, 0), (0, 25, 0)), 102 - math.hypot(100, 10)),
                       ("block beside a plate", box(80, 100, 0, 20, -10, 10), box(60, 120, 21.3, 25, -60, 60), 1.3),
                       ("shell R 300 in a ring R 301.5", sphere(300, (0, 0, 0)).cut(sphere(290, (0, 0, 0))).intersect(box(200, 320, -40, 40, -80, 80)), tube(301.5, 310, (0, -50, 0), (0, 50, 0)), 1.5)):
    r = W.wheels({1: [("part_L", *surface(s, W.TOL))], -1: []}, [body("fixed", st)], set())
    d, e = r[0][0], W.ERR["part_L"] + W.ERR["fixed"]
    check(n, true - 2 * e - .1 <= d <= true + 1e-6, f"{d:.2f} mm, true {true:.2f}, mesh error {e:.2f}")

# ---------------------------------------------------------------- sequence
P = lambda n, s: Part(n, s, "base", "alu", rho="al")
UP, SIDE = (0, 0, 1), (1, 0, 0)
block = box(-20, 20, -20, 20, 0, 30)


def world(*parts, joints=(), links=()):
    return Q.World(list(parts), list(joints), list(links))


def free(w, n, d):
    return w.free([n], set(w.P), d)[0]


w = world(P("block", block.cut(cyl(5, (0, 0, 10), (0, 0, 31)))), P("pin", cyl(5, (0, 0, 10), (0, 0, 40))))
check("pin 10 in a blind hole 10", free(w, "pin", UP) and not free(w, "pin", SIDE) and not free(w, "pin", (0, 0, -1)), "leaves along its axis only")
for t in (0.3, 0.8, 2.0):
    w = world(P("piece", box(0, 5, 0, 5, 0, 5)), P("sheet", box(-50, 50, -50, 50, 203.7, 203.7 + t)))
    check(f"{t} mm sheet 200 mm away in the path", not free(w, "piece", UP) and free(w, "piece", SIDE), "is seen")
ball = sphere(300, (0, 0, 0)).intersect(box(250, 310, -60, 60, -60, 60))
for off in (-0.5, 0.0):                                             # a plate that reaches 0.5 mm into the ball's track, one that just touches it
    w = world(P("ball", ball), P("plate", box(300 + off, 310, 70, 90, -60, 60)))
    r = free(w, "ball", (0, 1, 0))
    check(f"round face R 300 slides past a plate {abs(off)} mm in its way", r == (off == 0.0), "free" if r else "blocked")
dove = lambda c: extrude_xz([(-6 - c, 30), (-9 - c, 22 - c), (9 + c, 22 - c), (6 + c, 30)], -20, 20)
w = world(P("block", block.cut(dove(0.0))), P("key", dove(0.0)))
check("dovetail", free(w, "key", (0, 1, 0)) and not free(w, "key", UP) and not free(w, "key", SIDE), "leaves along its groove only")

# parts that hold each other: a declared link excuses the overlap in the seat, not a way through the wall
house = cyl(20, (0, 0, 0), (0, 0, 40)).cut(cyl(17.48, (0, 0, -1), (0, 0, 41)))
ring = cyl(17.5, (0, 0, 10), (0, 0, 26)).cut(cyl(7.5, (0, 0, 9), (0, 0, 27)))
w = world(P("house", house), P("ring", ring), links=[("house", "ring", "press fit")])
check("bearing pressed into a housing", free(w, "ring", UP) and not free(w, "ring", SIDE), "leaves along the bore, not through the wall")
shaft = cyl(7.5, (0, 0, -30), (0, 0, 70)).fuse(cyl(11, (0, 0, 40.5), (0, 0, 52)), cyl(11, (0, 0, -12), (0, 0, -0.5)))
w = world(P("house", house), P("ring", ring), P("shaft", shaft), links=[("house", "ring", "bonded"), ("ring", "shaft", "slide fit")])
check("the same between two shoulders of its shaft", not any(free(w, "ring", d) for d in Q.AX), "can not leave")
far = block.cut(cyl(4.5, (0, 0, 10), (0, 0, 31))).fuse(box(-50, 50, -50, 50, 75, 78), box(-50, -45, -50, 50, 29, 78))
pin = cyl(5, (0, 0, 10), (0, 0, 40))
w = world(P("block", block.cut(cyl(4.5, (0, 0, 10), (0, 0, 31)))), P("far", far), P("pin", pin), links=[("block", "pin", "thread"), ("far", "pin", "thread")])
check("thread 10 in a hole 9", w.free(["pin"], {"block", "pin"}, UP)[0] and not w.free(["pin"], {"block", "pin"}, SIDE)[0], "leaves along its axis only")
check("the same under a roof 35 mm above it, on the part it is screwed into", not w.free(["pin"], {"far", "pin"}, UP)[0], "is seen")
w = world(P("block", block), P("pin", cyl(5, (0, 0, 27), (0, 0, 40))), links=[("block", "pin", "glued")])
check("part 3 mm deep in solid material", w.fit("pin", "block") is None and not free(w, "pin", UP), "no fit allows that")

lug = lambda t: world(P("block", block.cut(cyl(5, (0, 0, 10), (0, 0, 31)))), P("pin", cyl(5, (0, 0, 10), (0, 0, 40))), links=[("block", "pin", t)])
for t, n in (("bonded (epoxy)", 1), ("press fit", 2), ("bonded with neutral silicone, cut out to change it", 2)):
    w = lug(t)
    o, stuck = Q.take_apart(w, set(w.P))
    check(f"pin in a bore, {t}", not stuck and len(o) == n, "comes out" if n == 2 else "stays one piece")
w = lug("bonded (epoxy)")
check("the same bond before it is made", len(Q.take_apart(w, set(w.P), glue=True)[0]) == 2, "the pin goes in along its axis")
rail = lambda lip: box(-20, 20, -20, 20, 0, 5).fuse(box(10, 14, -20, 20, 5, 15), box(-14, -10, -20, 20, 5, 15), box(10 - lip, 14, -20, 20, 10, 15), box(-14, -10 + lip, -20, 20, 10, 15))
for z, up in ((10.0, False), (10.6, True)):                         # board 4.4 or 5 high under lips of 0.5 mm: free in its seat, or in the CAD already 0.6 into the lips
    w = world(P("clip", rail(0.5)), P("board", box(-10, 10, -10, 10, 5.6, z)), links=[("clip", "board", "snap pocket")])
    check(f"clip, {'drawn with its overlap' if up else 'free in its seat'}", free(w, "board", UP) == up and free(w, "board", (0, 1, 0)) and not free(w, "board", SIDE),
          "snaps out" if up else "does not pass the lips; slides out along them")

room = box(0, 60, 0, 40, 0, 60).cut(box(2, 58, -1, 41, 2, 61)).fuse(box(0, 20, 0, 40, 40, 44), box(0, 60, -3, 0, 0, 60), box(0, 60, 40, 43, 0, 60))
for gap in (True, False):                                           # a shelf above the piece: it has to come out from under it first; or a second one that closes the way
    w = world(P("room", room if gap else room.fuse(box(38, 60, 0, 40, 40, 44))), P("piece", box(2.5, 22, 5, 35, 4, 20)))
    o, stuck = Q.take_apart(w, {"piece", "room"})
    one = any(free(w, "piece", d) for d in Q.AX)
    check("piece under a shelf" + ("" if gap else ", gap 18 mm for a piece of 19.5"), not one and bool(stuck) != gap, f"out in two moves: {o[0]['first']}, then {o[0]['dir']}" if gap else "stuck")
for g, up in ((10, False), (3, False), (99, False)):                 # lips 5 high, board 4.4: engaged over 9.4 mm, more than a snap may have
    w = world(P("clip", rail(0.5)), P("board", box(-10, 10, -10, 10, 5.6, 10)), links=[("clip", "board", f"snap pocket, snaps over {g} mm")])
    check(f"the same clip, declared to snap over {g} mm", free(w, "board", UP) == up and not free(w, "board", SIDE), "stuck, 8 mm at most")
low = box(-20, 20, -20, 20, 0, 5).fuse(box(10, 14, -20, 20, 5, 12), box(-14, -10, -20, 20, 5, 12), box(9.5, 14, -20, 20, 10, 12), box(-14, -9.5, -20, 20, 10, 12))
for lid in (False, True):
    w = world(P("clip", low), P("board", box(-10, 10, -10, 10, 5.6, 10)), *([P("lid", box(-20, 20, -20, 20, 14, 15))] if lid else []), links=[("clip", "board", "snaps over 7 mm")])
    check("clip with lips of 2 mm, declared to snap over 7 mm" + (", under a lid" if lid else ""), free(w, "board", UP) != lid and not free(w, "board", SIDE), "stuck: other parts do not bend" if lid else "snaps out")
w = world(*[P(f"s{k}", rot_y(sector(100, 110, -30, 30, -10, 10, 8).fuse(rot_y(box(103, 107, -5, 5, -6, 1), 30)).cut(rot_y(box(102.8, 107.2, -5.2, 5.2, -6.2, 1), -30)), 60 * k)) for k in range(6)])
half = [("a", {"s0", "s1", "s2"}), ("b", {"s3", "s4", "s5"})]
one, two, each = Q.take_apart(w, set(w.P))[1], Q.take_apart(w, set(w.P), half)[1], Q.take_apart(w, half[0][1])[1]
check("ring of 6 with tongues", len(one) == 6 and not two and not each, "no segment comes out alone; the ring opens in two halves, a half in single segments")
tilt = lambda v: tuple(np.round((math.sin(math.radians(25)) * v, 0, math.cos(math.radians(25)) * v), 6))
ball = Part("ball", sphere(4.9, tilt(10)), "base", "alu", rho="al", spec=dict(way=tilt(1)))
w = world(P("wedge", box(-20, 20, -20, 20, -5, 20).cut(cyl(5.2, tilt(4), tilt(60)))), ball)
check("ball in a slanted hole", not any(free(w, "ball", d) for d in Q.AX) and any(free(w, "ball", d) for d in w.ways("ball")), "out only along the direction that its owner names")

hollow = box(0, 60, 0, 60, 0, 60).cut(box(10, 50, 10, 50, 10, 50))
o, stuck = Q.take_apart(world(P("box", hollow), P("ball", sphere(10, (30, 30, 30)))), {"box", "ball"}, [])
check("ball in a closed box", set(stuck) == {"box", "ball"}, "stuck")

D = {p.name: p for p in (P("base_plate", box(-20, 20, -20, 20, 0, 10)), P("top_plate", box(-20, 20, -20, 20, 10, 16)), P("cover", box(-20, 20, -20, 20, 40, 42)))}
J = [Joint("screw", 5, (0, 0, 16), (0, 0, -1), ["top_plate", "base_plate"], L=14)]
new = kernel.apply_joints(D, J)
o, stuck = Q.take_apart(world(*D.values(), *(new or []), joints=J), {p.name for p in [*D.values(), *(new or [])]}, [])
o = [m["what"] for m in o]
check("cover over a screw", not stuck and o.index("cover") < o.index("screw") < min(o.index("top_plate"), o.index("base_plate") if "base_plate" in o else 99), " -> ".join(o))
sys.exit(1 if bad else 0)
