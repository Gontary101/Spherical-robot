"""Passive kinematic audit, sampled after every nominal integration step."""
from math import cos, sin, hypot, remainder, tau
from planner import BALL, ARMS


class KinematicAir:
    def __init__(self, trial):
        self.trial = trial
        self.last = None
        self.summary = dict(samples=0, endpoint_m=1.e6, chord_bound_m=1.e6, per_person={})

    def __call__(self):
        tr, stat = self.trial, self.summary
        sim, actors = tr.sim, tr.stage.actors
        t, yaw = sim.t, float(sim.s["yaw"])
        x, y = map(float, sim.plane_xy())
        poses = {a["name"]: (float(o["p"][0]), float(o["p"][1]), float(a["size"][0]))
                 for a, o in zip(actors.specs, actors.dyn) if o["here"] and a["kind"] == "person"}
        first = self.last is None
        prev, old, r, s, q = (t, poses, x, y, yaw) if first else self.last
        if not first and (t <= prev or t - prev > .020001):
            raise ValueError(f"unobserved interval from {prev} to {t}")
        stat["samples"] += 1
        self.last = t, poses, x, y, yaw
        c, h, pc, ph = cos(yaw), sin(yaw), cos(q), sin(q)
        delta = remainder(yaw - q, tau)
        for name, (u, v, radius) in poses.items():
            a, b, _ = old.get(name, poses[name])
            for offset, size in ((0., BALL), *ARMS):
                # Signed separation at the endpoint in the planner's circles.
                ex, ey = u - x - offset*c, v - y - offset*h
                gap = hypot(ex, ey) - size - radius
                if gap < stat["endpoint_m"]:
                    stat.update(endpoint_m=gap, t=t, person=name, offset=offset)
                # For linearly interpolated actor, axle and unwrapped yaw,
                # the circular centre departs from its chord by at most
                # |offset| * delta^2 / 8. This bound does not certify dynamics.
                if name in old:
                    sx, sy = a - r - offset*pc, b - s - offset*ph
                    dx, dy = ex - sx, ey - sy
                    f = min(1., max(0., -(sx*dx + sy*dy)/max(1.e-20, dx*dx + dy*dy)))
                    bound = hypot(sx+f*dx, sy+f*dy) - size - radius - abs(offset)*delta**2/8
                else:
                    bound, f = gap, 1.
                if bound < stat["chord_bound_m"]:
                    stat.update(chord_bound_m=bound, bound_person=name,
                                bracket=[prev, t], chord_fraction=f, bound_offset=offset)
                stat["per_person"][name] = min(stat["per_person"].get(name, 1.e6), bound)
