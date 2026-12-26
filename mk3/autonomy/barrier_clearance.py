"""Optional market closure with pedestrian clearance of both barrier ends."""
import numpy as np


class BarrierGuard:
    """Defer placement on an occupied footprint. Queue for the open lane.

    The Stage event still supplies the trigger box, position, presence,
    timeout and removal. Only a clear placement is allowed. The actors
    retain their original routes and are never relocated to clear it.
    """
    STANDOFF = .05
    STRIDE = .35

    def __init__(self, stage):
        actors = stage.actors
        if not hasattr(actors, "lane_plan") or hasattr(actors, "barrier_guard"):
            raise ValueError("use barrier clearance on a fresh market survey")
        spec = next(a for a in actors.specs if a["name"] == "barrier")
        people = [s for s in actors.specs if s["kind"] == "person"]
        if spec["type"] != "box" or spec["v"] or actors.find("barrier")["here"]:
            raise ValueError("expected an undeployed stationary box")
        self.stage = stage
        self.box = actors.find("barrier")
        self.extent = np.array(spec["size"][:2]) + max(s["size"][0] for s in people) + self.STANDOFF
        self.people = [actors.find(s["name"]) for s in people]
        self.event = dict(event="barrier clearance", t=0., standoff_m=self.STANDOFF,
                          stride_m=self.STRIDE, delays=0, holds=0)
        actors.barrier_guard = self
        stage.way_blocked = self
        stage.log.append(self.event)

    def __call__(self, e, sim, nav, t):
        p = sim.plane_xy()
        if 18. < p[0] < 21.6 and any(
                o["here"] and np.all(np.abs(o["p"]-self.box["p"]) <= self.extent)
                for o in self.people):
            self.event["delays"] += 1
            return False
        return type(self.stage).way_blocked(self.stage, e, sim, nav, t)

    def intersects(self, p, toward):
        """Check the swept 35 cm stride against the radius-expanded box.

        An axis-aligned enclosure covers the whole straight step, including
        its ends. The guard deliberately waits instead of skirting the
        closure. Other walkers still see a person at the waiting position.
        """
        if not self.box["here"]:
            return False
        a = p-self.box["p"]
        b = a+self.STRIDE*toward
        if np.any(np.minimum(a, b) > self.extent) or np.any(np.maximum(a, b) < -self.extent):
            return False
        return True

    def hold(self, p, toward):
        if not self.intersects(p, toward):
            return False
        self.event["holds"] += 1
        return True
