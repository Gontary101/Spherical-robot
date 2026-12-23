"""The robot stands and the ground under it goes out of the map, as `ElevationMap.forget` did it to a stand on open ground (23 Dec, round without a map, 31.2 -22.2): from there no
sensor sees that ground again, and nothing may move onto ground nobody has seen. NOT PASSED: it does not get to its goal 5 m on within 15 s."""
import math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import navworlds
from simworld import KinSim
from stack import Autonomy, LATENCY

w = navworlds.World("open", navworlds._wall_specs([(0, 7, 7, .1, 3.2, 0), (0, -7, 7, .1, 3.2, 0)]), np.array([-4.0, 0.0]), 0.0, np.array([5.0, 0.0]), steps=[], mu=.8, seed=1, tmax=60.0)
sim = KinSim(w)
nav, cmd, stop, gone = Autonomy(prior=None, odometry=sim.odo), dict(v=0.0, w=0.0, hold=True, request=None), None, None
nav.go_to((5.0, 0.0))
Y, X = np.meshgrid(*[np.arange(-9, 10)] * 2, indexing="ij")
k = np.hypot(X, Y) < 9
while sim.t < 40.0:
    new, x = nav.step(sim.sense()), sim.plane_xy()[0]
    if gone is None and x > -1.0:
        stop = stop or sim.t
        new.update(v=0.0, w=0.0)
        if sim.t > stop + 1.5:
            m = nav.map
            i, j = m.idx(*nav.pos[:2])
            m.t_hit[i + Y[k], j + X[k]] = sim.t - 3.0               # once taken for a thing ...
            m.forget(nav.pos[:2], 2.0, sim.t - 1.0)                 # ... and forgotten as such (stack._stuck)
            gone = sim.t
            assert np.isnan(m.h[i + Y[k], j + X[k]]).all()
    sim.let(nav, new)
    for c, T in ((cmd, LATENCY), (new, 0.1 - LATENCY)):
        sim.advance(c["v"], c["w"], T, hold=c["hold"], request=c["request"])
    cmd = new
    if x > 4.6 or gone and sim.t > gone + 15.0:
        break
ok = x > 4.6
print(f"ground under it forgotten at {gone:.1f} s; {sim.t - gone:.1f} s later at x {x:.2f} of 5: {nav.why['why']}", "" if ok else "NOT PASSED")
sys.exit(not ok)
